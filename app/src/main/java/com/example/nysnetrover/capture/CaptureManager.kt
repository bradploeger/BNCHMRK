package com.example.nysnetrover.capture

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.view.Surface
import com.example.nysnetrover.engine.FloatRtkPositioningEngine
import com.example.nysnetrover.engine.RtkDynamicsMode
import com.example.nysnetrover.gnss.GnssCollector
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.ntrip.RtcmFrameHeader
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.sqrt

data class CaptureUiState(
    val recording: Boolean = false,
    val finishing: Boolean = false,
    val photoCount: Int = 0,
    val blurryCount: Int = 0,
    val lastBlurPx: Double? = null,
    val lastIso: Int = 0,
    val lastExposureNanos: Long = 0L,
    /** Name of the tripod station being occupied, or null when walking. */
    val stationName: String? = null,
    val stationSecondsLeft: Int = 0,
    val stationFixed: Boolean = false,
    val stationSigmaM: Double? = null,
    val stationPhotoCount: Int = 0,
    val lastFixElapsedNanos: Long = 0L,
    val clockWarning: Boolean = false,
    val message: String? = null,
    /** Both solvers' answers for the last station. Only in the build that runs two. */
    val comparison: String? = null,
)

/**
 * Ties camera, raw GNSS, corrections and motion sensors into one [CaptureSessionWriter] session,
 * then geotags every photo from the RTS-smoothed path when the walk ends.
 */
class CaptureManager(
    private val context: Context,
    private val engine: FloatRtkPositioningEngine,
    private val gnssCollector: GnssCollector,
    /** The original solver, run beside [engine] in the test build. Null otherwise. */
    private val originalEngine: FloatRtkPositioningEngine? = null,
) {
    private val engines = listOfNotNull(engine, originalEngine)
    val comparing: Boolean get() = originalEngine != null

    private val prefs = context.getSharedPreferences("mark_test", Context.MODE_PRIVATE)

    @Volatile
    var markSetup: MarkSetup = MarkSetup().let { blank ->
        MarkSetup(
            name = prefs.getString("name", null) ?: blank.name,
            antennaUpM = prefs.getString("up", null)?.toDoubleOrNull(),
            officialNorth = prefs.getString("north", null) ?: "",
            officialEast = prefs.getString("east", null) ?: "",
        )
    }
        private set

    fun updateMarkSetup(setup: MarkSetup) {
        markSetup = setup
        prefs.edit()
            .putString("name", setup.name)
            .putString("up", setup.antennaUpM?.toString())
            .putString("north", setup.officialNorth)
            .putString("east", setup.officialEast)
            .apply()
    }

    private fun setDynamics(mode: RtkDynamicsMode) = engines.forEach { it.dynamicsMode = mode }

    private fun resetFilters() = engines.forEach { it.resetFilter() }

    private val _state = MutableStateFlow(CaptureUiState())
    val state: StateFlow<CaptureUiState> = _state.asStateFlow()

    @Volatile
    private var writer: CaptureSessionWriter? = null

    @Volatile
    private var lastPoint: TrajectoryPoint? = null
    private var photoIndex = 0
    private var previousMode = RtkDynamicsMode.STATIC

    private var stationIndex = 0
    private var stationStartNanos = 0L
    private var stationJob: Job? = null

    @Volatile
    private var activeStation: String? = null

    /** Photo file name to the station it was taken from, resolved to a fix when the session ends. */
    private val photoStation = java.util.concurrent.ConcurrentHashMap<String, String>()
    private val stationFixes = java.util.concurrent.ConcurrentHashMap<String, PhotoPosition>()

    /** The smoothed path so far, gathered before each reset so no segment is lost. */
    private val smoothedPath = ArrayList<TrajectoryPoint>()

    /** Takes what the smoother currently holds, which the next [FloatRtkPositioningEngine.resetFilter] would discard. */
    private fun harvestSmoothed() = synchronized(smoothedPath) {
        TrajectoryAssembly.append(smoothedPath, engine.computeRtsTrajectory())
    }

    var camera: PhotogrammetryCamera? = null
        private set

    private var rawEnabled = false
    private var exposureLocked = false

    fun setRaw(enabled: Boolean) {
        rawEnabled = enabled
        camera?.captureRaw = enabled
    }

    fun setExposureLocked(locked: Boolean) {
        exposureLocked = locked
        camera?.setExposureLocked(locked)
    }

    fun openCamera(surface: Surface) {
        val cam = camera ?: try {
            PhotogrammetryCamera(
                context = context,
                onPhoto = ::savePhoto,
                onError = { msg -> _state.update { it.copy(message = msg) } },
            ).also { camera = it }
        } catch (e: Exception) {
            _state.update { it.copy(message = "Camera unavailable: ${e.message}") }
            return
        }
        _state.update { it.copy(clockWarning = !cam.clockMatchesGnss) }
        cam.captureRaw = rawEnabled
        cam.open(surface)
        cam.setExposureLocked(exposureLocked)
    }

    fun closeCamera() {
        camera?.close()
        camera = null
    }

    /**
     * Outlives the capture screen, so a session still finishes when the screen goes away.
     */
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    /**
     * Finishes the session from a caller that cannot suspend, such as the screen being disposed
     * because the app was backgrounded or the phone locked. True when a session was running.
     */
    fun stopFromBackground(): Boolean {
        if (writer == null) return false
        scope.launch {
            stop()
            closeCamera()
        }
        return true
    }

    /** Rescues sessions from earlier runs that were killed before they could finish. */
    fun recoverUnfinishedSessions() {
        val root = File(context.getExternalFilesDir(null) ?: return, "capture")
        val current = writer?.dir
        val rescued = root.listFiles().orEmpty().sorted()
            .filter { it.isDirectory && it != current }
            .mapNotNull { dir ->
                runCatching { CaptureSessionWriter.recoverSession(dir) }.getOrNull()
                    ?.let { (ok, total) -> "${dir.name} ($ok/$total)" }
            }
        if (rescued.isNotEmpty()) {
            _state.update { it.copy(message = "Recovered from live path: ${rescued.joinToString()}") }
        }
    }

    fun start() {
        val cam = camera ?: return
        if (writer != null) return
        val stamp = SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date())
        val root = context.getExternalFilesDir(null) ?: run {
            _state.update { it.copy(message = "Storage unavailable") }
            return
        }
        val w = try {
            CaptureSessionWriter(File(root, "capture/$stamp").apply { mkdirs() })
        } catch (e: Exception) {
            _state.update { it.copy(message = "Cannot create session: ${e.message}") }
            return
        }
        w.writeSession(
            JSONObject().apply {
                put("startedAtUtcMs", System.currentTimeMillis())
                put("device", "${Build.MANUFACTURER} ${Build.MODEL}")
                put("positionFrame", "NAD 83(2011) epoch 2010.00, ellipsoidal height (EPSG:6319)")
                put("positionPoint", "GNSS antenna. The antenna-to-lens offset is NOT applied.")
                put("clock", "SystemClock.elapsedRealtimeNanos")
                put("sigmaInflation", CaptureUncertainty.SIGMA_INFLATION)
                put("camera", cam.describe())
                if (comparing) put("solver", "carrier clock aligned, satellite vote on tripods, learned weights while walking")
            },
        )
        photoIndex = 0
        stationIndex = 0
        photoStation.clear()
        stationFixes.clear()
        synchronized(smoothedPath) { smoothedPath.clear() }
        previousMode = engine.dynamicsMode
        setDynamics(RtkDynamicsMode.KINEMATIC)
        engines.forEach { it.maxRtsHistory = CAPTURE_RTS_HISTORY }
        writer = w
        gnssCollector.rawEventListener = { w.logRawGnss(it) }
        startSensors()
        _state.update {
            CaptureUiState(
                recording = true,
                lastFixElapsedNanos = it.lastFixElapsedNanos,
                clockWarning = it.clockWarning,
            )
        }
    }

    /** Call once per solved GNSS epoch. */
    fun onEpochSolved() {
        val point = engine.latestTrajectoryPoint() ?: return
        if (point.elapsedRealtimeNanos == lastPoint?.elapsedRealtimeNanos) return
        lastPoint = point
        writer?.logPathPoint(point)
        _state.update { it.copy(lastFixElapsedNanos = point.elapsedRealtimeNanos) }
    }

    fun onRtcm(frame: RtcmFrameHeader) {
        writer?.logRtcm(frame)
    }

    fun takePhoto() {
        if (writer != null && !_state.value.finishing) camera?.takePhoto()
    }

    private fun savePhoto(photo: CapturedPhoto) {
        val w = writer ?: run {
            photo.close()
            return
        }
        val index = ++photoIndex
        val base = String.format(Locale.US, "IMG_%05d", index)
        val station = activeStation
        if (station != null) photoStation["$base.jpg"] = station
        val blurPx = estimateBlurPx(photo)
        val live = lastPoint?.takeIf {
            photo.midExposureNanos - it.elapsedRealtimeNanos in -FRESH_FIX_NANOS..FRESH_FIX_NANOS
        }
        w.submit {
            photo.use {
                File(w.imagesDir, "$base.jpg").writeBytes(photo.jpeg)
                photo.writeDng?.let { write ->
                    File(w.imagesDir, "$base.dng").outputStream().buffered().use(write)
                }
                val json = PhotogrammetryCamera.describe(photo).apply {
                    put("file", "$base.jpg")
                    put("hasDng", photo.writeDng != null)
                    put("estimatedBlurPx", blurPx)
                    live?.let {
                        put("liveEcef", JSONArray(listOf(it.x, it.y, it.z)))
                        put("liveMode", it.mode)
                    }
                    station?.let { put("station", it) }
                }
                w.recordPhoto(PhotoStamp("$base.jpg", photo.midExposureNanos), json)
            }
            val blurry = blurPx != null && blurPx > MAX_BLUR_PX
            _state.update {
                it.copy(
                    photoCount = it.photoCount + 1,
                    blurryCount = it.blurryCount + if (blurry) 1 else 0,
                    lastBlurPx = blurPx,
                    lastIso = photo.iso,
                    lastExposureNanos = photo.exposureNanos,
                    stationPhotoCount = if (station == null) it.stationPhotoCount
                    else it.stationPhotoCount + 1,
                )
            }
        }
    }

    /**
     * Begins a tripod occupation. The engine switches to STATIC dynamics and its filter is reset
     * so the stop converges on its own rather than dragging the walk in behind it, and after
     * [StationSolver.OCCUPATION_SECONDS] the converged fix is kept for every photo taken here.
     *
     * Photos may be taken during the countdown; they are tagged with the station and pick up its
     * fix when it lands, so there is no need to stand and wait before shooting.
     */
    fun startStation() {
        if (writer == null || _state.value.finishing) return
        if (activeStation != null) return
        val name = "S" + (++stationIndex)
        stationStartNanos = SystemClock.elapsedRealtimeNanos()
        activeStation = name
        harvestSmoothed()
        setDynamics(RtkDynamicsMode.STATIC)
        resetFilters()
        _state.update {
            it.copy(
                stationName = name,
                stationSecondsLeft = StationSolver.OCCUPATION_SECONDS,
                stationFixed = false,
                stationSigmaM = null,
                stationPhotoCount = 0,
            )
        }
        stationJob?.cancel()
        stationJob = scope.launch {
            for (left in StationSolver.OCCUPATION_SECONDS downTo 1) {
                _state.update { it.copy(stationSecondsLeft = left) }
                delay(1_000L)
            }
            if (activeStation != name) return@launch
            val endedAt = SystemClock.elapsedRealtimeNanos()
            // Position from the smoothed solution, scatter from the live epochs it was fitted to.
            val window = engine.computeLiveTrajectory()
                .filter { it.elapsedRealtimeNanos >= stationStartNanos }
            val smoothed = engine.computeRtsSmoothedEstimate()
            val fix = StationSolver.solve(name, smoothed, window, stationStartNanos, endedAt)
            val original = originalEngine?.let { compareStation(it, name, smoothed, endedAt) }
            if (fix == null) {
                _state.update {
                    it.copy(
                        stationSecondsLeft = 0,
                        message = "$name did not converge; its photos fall back to the walking path",
                    )
                }
                return@launch
            }
            stationFixes[name] = fix.position
            writer?.recordStation(fix.toJson().apply { original?.let { put("markTest", it) } })
            _state.update {
                it.copy(
                    stationSecondsLeft = 0,
                    stationFixed = true,
                    stationSigmaM = sqrt(
                        fix.position.sigmaEastM * fix.position.sigmaEastM +
                            fix.position.sigmaNorthM * fix.position.sigmaNorthM,
                    ),
                )
            }
        }
    }

    /** Puts the original solver's answer for this occupation beside the new one, on screen and in the log. */
    private fun compareStation(
        other: FloatRtkPositioningEngine,
        name: String,
        newEstimate: PositionEstimate?,
        endedAt: Long,
    ): JSONObject {
        val setup = markSetup
        val otherEstimate = other.computeRtsSmoothedEstimate()
        val otherFix = StationSolver.solve(
            name, otherEstimate,
            other.computeLiveTrajectory().filter { it.elapsedRealtimeNanos >= stationStartNanos },
            stationStartNanos, endedAt,
        )
        val newMark = MarkFix.of(newEstimate, setup)
        val oldMark = MarkFix.of(otherEstimate.takeIf { otherFix != null }, setup)
        _state.update { it.copy(comparison = MarkReport.describe(newMark, oldMark, setup)) }
        fun MarkFix.json() = JSONObject().apply {
            put("latitude", latDeg)
            put("longitude", lonDeg)
            heightM?.let { put("ellipsoidalHeightM", it) }
        }
        return JSONObject().apply {
            put("mark", setup.name)
            setup.antennaUpM?.let { put("antennaUpM", it) }
            put("officialNorth", setup.officialNorth)
            put("officialEast", setup.officialEast)
            newMark?.let { put("newMark", it.json()) }
            oldMark?.let { put("originalMark", it.json()) }
            otherFix?.let { put("originalStation", it.toJson()) }
            put("newMode", engine.diagnostics.mode)
            put("newPhasePairs", engine.diagnostics.ddPhasePairs)
            put("originalMode", other.diagnostics.mode)
            put("originalPhasePairs", other.diagnostics.ddPhasePairs)
        }
    }

    /** Leaves the station and hands the engine back to the walking filter. */
    fun endStation() {
        stationJob?.cancel()
        stationJob = null
        if (activeStation == null) return
        activeStation = null
        harvestSmoothed()
        setDynamics(RtkDynamicsMode.KINEMATIC)
        resetFilters()
        _state.update {
            it.copy(
                stationName = null, stationSecondsLeft = 0,
                stationFixed = false, stationSigmaM = null, stationPhotoCount = 0,
            )
        }
    }

    /** Stops the session, smooths the path, and writes the geotag table. */
    suspend fun stop() {
        val w = writer ?: return
        if (_state.value.finishing) return
        _state.update { it.copy(finishing = true, message = "Finishing...") }
        // Let in-flight photos land and one more GNSS epoch close the bracket around the last one.
        delay(2_200L)
        gnssCollector.rawEventListener = null
        stopSensors()
        endStation()
        harvestSmoothed()
        val fullPath = synchronized(smoothedPath) { smoothedPath.toList() }
        val byPhoto = photoStation.mapNotNull { (file, st) ->
            stationFixes[st]?.let { file to it }
        }.toMap()
        val (positioned, total) = withContext(Dispatchers.IO) { w.finish(fullPath, byPhoto) }
        writer = null
        setDynamics(previousMode)
        engines.forEach { it.maxRtsHistory = FloatRtkPositioningEngine.DEFAULT_RTS_HISTORY }
        val error = w.lastError?.let { " Write error: $it" } ?: ""
        _state.update {
            it.copy(
                recording = false,
                finishing = false,
                message = "Saved $total photos, $positioned with positions.$error\n${w.dir.path}",
            )
        }
    }

    // --- Motion sensors -------------------------------------------------------------------------

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private var sensorThread: HandlerThread? = null

    private class GyroSample(val timeNanos: Long, val rate: Double)

    private val gyroLock = Any()
    private val recentGyro = ArrayDeque<GyroSample>()

    private val sensorListener = object : SensorEventListener {
        override fun onSensorChanged(event: SensorEvent) {
            val name = when (event.sensor.type) {
                Sensor.TYPE_GYROSCOPE -> "gyro"
                Sensor.TYPE_ACCELEROMETER -> "accel"
                Sensor.TYPE_ROTATION_VECTOR -> "rotvec"
                Sensor.TYPE_GAME_ROTATION_VECTOR -> "gamerot"
                else -> return
            }
            val v = event.values
            if (event.sensor.type == Sensor.TYPE_GYROSCOPE) {
                val rate = sqrt((v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).toDouble())
                synchronized(gyroLock) {
                    recentGyro.addLast(GyroSample(event.timestamp, rate))
                    while (recentGyro.size > 1_000) recentGyro.removeFirst()
                }
            }
            writer?.logImu(event.timestamp, name, v.copyOf(minOf(4, v.size)))
        }

        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
    }

    private fun startSensors() {
        val thread = HandlerThread("capture-sensors").apply { start() }
        sensorThread = thread
        val handler = Handler(thread.looper)
        for (type in intArrayOf(
            Sensor.TYPE_GYROSCOPE,
            Sensor.TYPE_ACCELEROMETER,
            Sensor.TYPE_ROTATION_VECTOR,
            Sensor.TYPE_GAME_ROTATION_VECTOR,
        )) {
            // 200 Hz is the most Android allows without HIGH_SAMPLING_RATE_SENSORS.
            sensorManager.getDefaultSensor(type)?.let {
                sensorManager.registerListener(sensorListener, it, 5_000, handler)
            }
        }
    }

    private fun stopSensors() {
        sensorManager.unregisterListener(sensorListener)
        sensorThread?.quitSafely()
        sensorThread = null
        synchronized(gyroLock) { recentGyro.clear() }
    }

    /** Rotation-only motion blur in JPEG pixels. Null when no gyro sample covers the exposure. */
    private fun estimateBlurPx(photo: CapturedPhoto): Double? {
        val focalPx = camera?.focalLengthPx?.takeIf { it > 0.0 } ?: return null
        val margin = 10_000_000L
        val start = photo.midExposureNanos - photo.exposureNanos / 2 - margin
        val end = photo.midExposureNanos + photo.exposureNanos / 2 + margin
        val peak = synchronized(gyroLock) {
            recentGyro.filter { it.timeNanos in start..end }.maxOfOrNull { it.rate }
        } ?: return null
        return peak * photo.exposureNanos * 1e-9 * focalPx
    }

    fun fixAgeSec(): Double? = _state.value.lastFixElapsedNanos.takeIf { it > 0L }
        ?.let { (SystemClock.elapsedRealtimeNanos() - it) * 1e-9 }

    companion object {
        const val MAX_BLUR_PX = 2.0

        /** Two hours at 1 Hz. */
        private const val CAPTURE_RTS_HISTORY = 7_200
        private const val FRESH_FIX_NANOS = 3_000_000_000L
    }
}
