package com.example.nysnetrover

import android.Manifest
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.systemBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.FilterChip
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import com.example.nysnetrover.data.BroadcastEphemerisFetcher
import com.example.nysnetrover.data.MscloAtmosphereClient
import com.example.nysnetrover.data.MscloAtmosphereSnapshot
import com.example.nysnetrover.data.NgsDatasheetClient
import com.example.nysnetrover.data.NtripConfigStore
import com.example.nysnetrover.data.SurveyMarkStore
import com.example.nysnetrover.data.UnknownPointSurveyStore
import com.example.nysnetrover.engine.FloatRtkPositioningEngine
import com.example.nysnetrover.engine.MultipathModel
import com.example.nysnetrover.engine.RtkDynamicsMode
import com.example.nysnetrover.engine.RtkSolverDiagnostics
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.EphemerisStore
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.GnssCollector
import com.example.nysnetrover.gnss.GnssImuTimeSync
import com.example.nysnetrover.gnss.ImuCollector
import com.example.nysnetrover.gnss.MarkErrorMetrics
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.capture.CaptureManager
import com.example.nysnetrover.capture.CaptureScreen
import com.example.nysnetrover.gnss.SurveyMark
import com.example.nysnetrover.gnss.UnknownPointAnalyzer
import com.example.nysnetrover.gnss.UnknownPointSample
import com.example.nysnetrover.gnss.UnknownPointTest
import com.example.nysnetrover.ntrip.NtripClient
import com.example.nysnetrover.ntrip.Rtcm3Decoder
import com.example.nysnetrover.ui.ActiveMultiSampleState
import com.example.nysnetrover.ui.MultiSamplePhase
import com.example.nysnetrover.ui.SurveyMarkCard
import com.example.nysnetrover.ui.SurveyMarkPickerDialog
import com.example.nysnetrover.ui.UnknownPointDetailDialog
import com.example.nysnetrover.ui.UnknownPointHistoryDialog
import com.example.nysnetrover.ui.UnknownPointSurveyCard
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import org.json.JSONObject
import java.io.File
import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.util.Locale
import java.util.UUID

/**
 * Single-activity Compose UI orchestrating the BNCHMRK Float-RTK prototype:
 *
 * ### End-to-End Runtime Data Flow
 * 1. **Startup**:
 *    - Loads NTRIP credentials from [NtripConfigStore] (prefilled from gitignored `local.properties`
 *      on debug builds) and previously selected NOAA mark from [SurveyMarkStore].
 *    - Preloads the bundled 2,038-mark New York City catalog (`ngs_marks_nyc_27km.json`) offline via
 *      [NgsDatasheetClient.loadBundledLicMarks].
 *    - Downloads live zero-auth GPS + Galileo broadcast orbits via [BroadcastEphemerisFetcher] into
 *      [EphemerisStore] (backed up by on-device Android `GnssNavigationMessage` & RTCM 1019).
 * 2. **Live GNSS + NTRIP -> Float-RTK EKF**:
 *    - As soon as location permission is granted, [GnssCollector] streams 1 Hz `GPS_PROVIDER` fixes
 *      and raw dual-frequency (`L1/L5`, `E1/E5a`) pseudorange + ADR carrier-phase epochs.
 *    - While NTRIP is connected, [NtripClient] streams CRC-24Q validated RTCM3 frames ->
 *      [Rtcm3Decoder] -> [FloatRtkPositioningEngine.onRtcmMessage].
 *    - Each 1 Hz [com.example.nysnetrover.gnss.RoverEpochObservations] triggers
 *      [FloatRtkPositioningEngine.onRoverEpoch], producing a `NAD 83(2011)` [PositionEstimate]
 *      (or falling back to standalone `WGS84_ITRF` GPS when prerequisites aren't met yet).
 * 3. **Error Evaluation & Session Export**:
 *    - [GeodeticErrorCalculator.computeError] compares the active estimate against the selected
 *      NOAA NGS monument (applying `EPSG:10334` only when observed frame != datasheet datum).
 *    - **Start 60s Test** / **Stop & Export** writes non-secret session telemetry (reference mark,
 *      RTCM headers, per-epoch ENU errors, and solver stats) to `nysnet_session_<ts>.jsonl`.
 */
class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val configStore = NtripConfigStore(applicationContext)
        val markStore = SurveyMarkStore(applicationContext)
        val unknownPointStore = UnknownPointSurveyStore(applicationContext)
        val ngsClient = NgsDatasheetClient()
        val ephemerisStore = EphemerisStore()
        val ephemerisFetcher = BroadcastEphemerisFetcher()
        val mscloClient = MscloAtmosphereClient()
        val gnssCollector = GnssCollector(applicationContext, ephemerisStore)
        val imuCollector = ImuCollector(applicationContext)
        val gnssImuTimeSync = GnssImuTimeSync()
        val compare = BuildConfig.COMPARE_SOLVERS
        val rtkEngine = FloatRtkPositioningEngine(
            ephemerisStore,
            RtkDynamicsMode.STATIC,
            multipathModel = if (compare) MultipathModel.LEARNED else MultipathModel.HAND_SET,
            alignCarrierClock = compare,
            satelliteVote = compare,
        )
        // The solver as it was, fed the same data, so both can be judged on the same occupation
        val originalEngine =
            if (compare) FloatRtkPositioningEngine(ephemerisStore, RtkDynamicsMode.STATIC) else null
        val captureManager = CaptureManager(applicationContext, rtkEngine, gnssCollector, originalEngine)

        setContent {
            val scope = rememberCoroutineScope()
            var hasPermission by remember { mutableStateOf(false) }
            var config by remember { mutableStateOf(configStore.load()) }
            var selectedMark by remember { mutableStateOf(markStore.load()) }
            var dynamicsMode by remember { mutableStateOf(RtkDynamicsMode.STATIC) }
            var ntripActive by remember { mutableStateOf(false) }
            var sessionRunning by remember { mutableStateOf(false) }
            var elapsedSec by remember { mutableIntStateOf(0) }
            var ntripJob by remember { mutableStateOf<Job?>(null) }
            var lastExportPath by remember { mutableStateOf<String?>(null) }
            var ephemerisStatus by remember { mutableStateOf("Fetching IGS/NOAA ephemeris...") }
            var lastEphemerisRefreshMs by remember { mutableStateOf(0L) }
            var ephemerisRefreshing by remember { mutableStateOf(false) }
            var solverDiagnostics by remember { mutableStateOf(RtkSolverDiagnostics()) }
            var rtkEstimate by remember { mutableStateOf<PositionEstimate?>(null) }
            var mscloStatus by remember { mutableStateOf("MSCLO: Waiting for location...") }
            var prevRoverEpochElapsedNs by remember { mutableStateOf(0L) }
            var prevDopplerVelEnu by remember { mutableStateOf<Triple<Double, Double, Double>?>(null) }

            val sessionLog = remember { mutableListOf<String>() }
            val sessionErrorSamples = remember { mutableStateListOf<MarkErrorMetrics>() }

            // Unknown-point multi-sample survey state (default 5 samples per Queens mark)
            var unknownPointName by remember { mutableStateOf("") }
            var unknownPointNotes by remember { mutableStateOf("") }
            var unknownSettings by remember { mutableStateOf(unknownPointStore.loadSettings()) }
            var savedUnknownTests by remember { mutableStateOf(unknownPointStore.loadAll()) }
            var latestCompletedUnknownTest by remember {
                mutableStateOf<UnknownPointTest?>(savedUnknownTests.firstOrNull())
            }
            var showUnknownHistory by remember { mutableStateOf(false) }
            var inspectedUnknownTestId by remember { mutableStateOf<String?>(null) }
            var lastUnknownShareMsg by remember { mutableStateOf<String?>(null) }

            var multiSampleState by remember { mutableStateOf(ActiveMultiSampleState()) }
            var multiSampleRunId by remember { mutableStateOf("") }
            var multiSampleCreatedAtMs by remember { mutableStateOf(0L) }
            var multiSampleSampleStartedAtMs by remember { mutableStateOf(0L) }
            var multiSampleNotesSnapshot by remember { mutableStateOf("") }
            var multiSampleSettingsSnapshot by remember { mutableStateOf(unknownSettings) }
            var multiSampleDynamicsSnapshot by remember { mutableStateOf(RtkDynamicsMode.STATIC.name) }
            var multiSampleLastCapturedTsMs by remember { mutableStateOf<Long?>(null) }
            val multiSampleCurrentEpochs = remember {
                mutableListOf<UnknownPointAnalyzer.CapturedSampleEpoch>()
            }
            var sampleTriggerNonce by remember { mutableIntStateOf(0) }

            // Nearby NGS marks catalog state (bundled offline New York City + optional live NOAA refresh)
            var showMarkPicker by remember { mutableStateOf(false) }
            var showCapture by remember { mutableStateOf(false) }
            var catalogMarks by remember { mutableStateOf<List<SurveyMark>>(emptyList()) }
            var catalogLoading by remember { mutableStateOf(false) }
            var catalogError by remember { mutableStateOf<String?>(null) }
            var catalogSourceLabel by remember { mutableStateOf("Offline NYC 27km") }

            val location by gnssCollector.latestLocation.collectAsState()
            val obs by gnssCollector.latestObservations.collectAsState()
            val roverEpoch by gnssCollector.latestRoverEpoch.collectAsState()

            val ntripClient = remember {
                NtripClient(
                    ggaProvider = { gnssCollector.latestLocation.value },
                    onRtcmFrame = { frame ->
                        // Decode validated RTCM3 frames off the UI thread and feed into the EKF
                        val decoded = Rtcm3Decoder.decode(frame)
                        rtkEngine.onRtcmMessage(decoded)
                        originalEngine?.onRtcmMessage(decoded)
                        captureManager.onRtcm(frame)
                        if (sessionRunning) {
                            sessionLog.add(
                                JSONObject().apply {
                                    put("type", "rtcm_frame_header")
                                    put("tsMs", frame.receivedAtMs)
                                    put("msgType", frame.messageType)
                                    put("payloadLen", frame.payloadLengthBytes)
                                }.toString(),
                            )
                        }
                    },
                )
            }
            val ntripStatus by ntripClient.status.collectAsState()

            val permLauncher = rememberLauncherForActivityResult(
                ActivityResultContracts.RequestMultiplePermissions(),
            ) { result ->
                hasPermission = result[Manifest.permission.ACCESS_FINE_LOCATION] == true
            }

            LaunchedEffect(Unit) {
                permLauncher.launch(
                    arrayOf(
                        Manifest.permission.ACCESS_FINE_LOCATION,
                        Manifest.permission.ACCESS_COARSE_LOCATION,
                    ),
                )
            }

            // Keep live GNSS measurements, IMU sensors & nav messages active while permission is granted
            DisposableEffect(hasPermission) {
                if (hasPermission) {
                    gnssCollector.start()
                    imuCollector.start()
                }
                onDispose {
                    gnssCollector.stop()
                    imuCollector.stop()
                    ntripJob?.cancel()
                }
            }

            // Load bundled New York City recovered NGS marks from assets on startup
            LaunchedEffect(Unit) {
                catalogLoading = true
                runCatching {
                    ngsClient.loadBundledLicMarks(applicationContext)
                }.onSuccess { marks ->
                    catalogMarks = marks
                    catalogError = null
                    catalogSourceLabel = "Offline NYC 27km"
                }.onFailure { err ->
                    catalogError = err.message ?: "Failed to load bundled NGS marks."
                }
                catalogLoading = false
            }

            suspend fun refreshEphemeris() {
                if (ephemerisRefreshing) return
                ephemerisRefreshing = true
                runCatching {
                    ephemerisFetcher.fetchLatest()
                }.onSuccess { res ->
                    ephemerisStore.putAll(res.ephemerides)
                    val now = System.currentTimeMillis()
                    lastEphemerisRefreshMs = now
                    val hhmm = DateTimeFormatter.ofPattern("HH:mm", Locale.US)
                        .format(Instant.ofEpochMilli(now).atZone(ZoneId.systemDefault()))
                    ephemerisStatus = "${res.sourceLabel} " +
                        "(GPS:${ephemerisStore.satelliteCount(Constellation.GPS)}, " +
                        "GAL:${ephemerisStore.satelliteCount(Constellation.GALILEO)}) @ $hhmm"
                }.onFailure { err ->
                    ephemerisStatus = "HTTP fetch failed (${err.message}); using on-device GPS nav msgs"
                }
                ephemerisRefreshing = false
            }

            // Download fresh GPS + Galileo broadcast orbits on startup and auto-refresh every 30 min
            // so Galileo orbits never expire past the 4-hour validity window during multi-hour campaigns
            LaunchedEffect(Unit) {
                while (true) {
                    refreshEphemeris()
                    val waitMs = if (lastEphemerisRefreshMs == 0L) 2 * 60_000L else 30 * 60_000L
                    delay(waitMs)
                }
            }

            // Poll MSCLO (msclo.arkturis.com) for live QNH/temp barometric calibration (10 min)
            // and 30 nm 0.01° 3D MRMS radar mosaic (5 min) for convective satellite ray-weighting
            LaunchedEffect(Unit) {
                var lastWeatherMs = 0L
                var lastRadarMs = 0L
                var lastWeather = null as com.example.nysnetrover.data.MscloSurfaceWeather?
                var lastRadar = null as com.example.nysnetrover.data.MscloRadarVolume?

                while (true) {
                    val loc = gnssCollector.latestLocation.value
                    val lat = rtkEstimate?.latitudeDeg ?: loc?.latitude ?: selectedMark?.latitudeDeg
                    val lon = rtkEstimate?.longitudeDeg ?: loc?.longitude ?: selectedMark?.longitudeDeg
                    if (lat == null || lon == null) {
                        delay(5_000L)
                        continue
                    }

                    val now = System.currentTimeMillis()
                    if (lastWeather == null || (now - lastWeatherMs) >= 10 * 60_000L) {
                        val fetched = runCatching { mscloClient.fetchWeather(lat, lon) }.getOrNull()
                        if (fetched != null) {
                            lastWeather = fetched
                            lastWeatherMs = System.currentTimeMillis()
                            imuCollector.updateAtmosphereWeather(fetched)
                        }
                    }

                    val needRadar = lastRadar == null || (System.currentTimeMillis() - lastRadarMs) >= 5 * 60_000L
                    if (needRadar) {
                        val fetchedRadar = runCatching { mscloClient.fetchRadarVolume(lat, lon, 30) }.getOrNull()
                        if (fetchedRadar != null) {
                            lastRadar = fetchedRadar
                            lastRadarMs = System.currentTimeMillis()
                        }
                    }

                    if (lastWeather != null || lastRadar != null) {
                        val updatedAt = System.currentTimeMillis()
                        val snap = MscloAtmosphereSnapshot(lastWeather, lastRadar, updatedAt)
                        rtkEngine.updateAtmosphere(snap)
                        originalEngine?.updateAtmosphere(snap)
                        val hhmm = DateTimeFormatter.ofPattern("HH:mm", Locale.US)
                            .format(Instant.ofEpochMilli(updatedAt).atZone(ZoneId.systemDefault()))
                        val w = lastWeather
                        val maxDbz = maxOf(w?.maxColumnDbz ?: 0, lastRadar?.maxDbz ?: 0)
                        mscloStatus = if (w != null) {
                            val zwdCm = w.computeZenithTroposphereM(lat, 0.0).zwdM * 100.0
                            val tempF = w.tempC * 9.0 / 5.0 + 32.0
                            String.format(
                                Locale.US,
                                "MSCLO: %.1f hPa • %.0f°F • ZWD %.1f cm • MRMS %d dBZ @ %s (est.)",
                                w.seaLevelPressureHpa,
                                tempF,
                                zwdCm,
                                maxDbz,
                                hhmm,
                            )
                        } else {
                            "MSCLO Radar: MRMS $maxDbz dBZ @ $hhmm (est.)"
                        }
                    } else {
                        mscloStatus = "MSCLO: Offline / warming up (using GNSS self-cal baro)"
                    }

                    delay(if (lastWeather == null) 30_000L else 5 * 60_000L)
                }
            }

            // Step the Motooka tightly coupled GNSS/INS Float-RTK EKF on each 1 Hz rover epoch
            LaunchedEffect(roverEpoch?.receivedAtMs) {
                val epoch = roverEpoch ?: return@LaunchedEffect
                val currNs = epoch.elapsedRealtimeNanos
                val imuWindow = if (currNs > 0L && prevRoverEpochElapsedNs in 1L until currNs) {
                    imuCollector.getMotionWindow(
                        prevEpochNanos = prevRoverEpochElapsedNs,
                        currEpochNanos = currNs,
                        timeOffsetMs = gnssImuTimeSync.estimatedOffsetMs,
                    )
                } else {
                    null
                }
                prevRoverEpochElapsedNs = currNs

                val solved = rtkEngine.onRoverEpoch(
                    epoch = epoch,
                    approxLocation = gnssCollector.latestLocation.value,
                    imuWindow = imuWindow,
                )
                originalEngine?.onRoverEpoch(
                    epoch = epoch,
                    approxLocation = gnssCollector.latestLocation.value,
                    imuWindow = imuWindow,
                )
                rtkEstimate = solved
                solverDiagnostics = rtkEngine.diagnostics
                if (solved != null) captureManager.onEpochSolved()

                // Feed GNSS Doppler delta-velocity into Motooka's lightweight GNSS–IMU time sync
                val currVelEnu = rtkEngine.latestVelocityEnuMps()
                val prevVel = prevDopplerVelEnu
                if (currNs > 0L && currVelEnu != null && prevVel != null) {
                    val speed = kotlin.math.sqrt(
                        currVelEnu.first * currVelEnu.first +
                            currVelEnu.second * currVelEnu.second +
                            currVelEnu.third * currVelEnu.third,
                    )
                    gnssImuTimeSync.update(
                        sample = GnssImuTimeSync.GnssMotionSample(
                            elapsedRealtimeNanos = currNs,
                            deltaVelEastMps = currVelEnu.first - prevVel.first,
                            deltaVelNorthMps = currVelEnu.second - prevVel.second,
                            deltaVelUpMps = currVelEnu.third - prevVel.third,
                            speedMps = speed,
                        ),
                        imuSamples = imuCollector.snapshotSamples(),
                    )
                }
                if (currVelEnu != null) {
                    prevDopplerVelEnu = currVelEnu
                }
            }

            // 60-second timed benchmark occupation counter
            LaunchedEffect(sessionRunning) {
                if (sessionRunning) {
                    elapsedSec = 0
                    while (sessionRunning && elapsedSec < 60) {
                        delay(1000L)
                        elapsedSec++
                    }
                    if (elapsedSec >= 60) {
                        sessionRunning = false
                    }
                }
            }

            val rtcmAgeMs = ntripStatus.lastDataReceivedMs?.let { System.currentTimeMillis() - it }
            val estimate = rtkEstimate ?: rtkEngine.update(location, obs, rtcmAgeMs)
            val latestEstimate by rememberUpdatedState(estimate)
            val latestDiagnostics by rememberUpdatedState(solverDiagnostics)

            val liveError = remember(estimate, selectedMark) {
                val est = estimate ?: return@remember null
                val mark = selectedMark ?: return@remember null
                GeodeticErrorCalculator.computeError(est, mark)
            }
            val sessionErrorSummary = remember(sessionErrorSamples.size) {
                GeodeticErrorCalculator.summarizeSession(sessionErrorSamples)
            }

            fun beginMultiSampleStep(sampleIndex: Int, doReset: Boolean) {
                multiSampleCurrentEpochs.clear()
                multiSampleLastCapturedTsMs = latestEstimate?.timestampMs
                if (doReset) {
                    rtkEngine.resetFilter()
                    originalEngine?.resetFilter()
                    rtkEstimate = null
                    solverDiagnostics = rtkEngine.diagnostics
                    multiSampleState = multiSampleState.copy(
                        phase = MultiSamplePhase.SETTLING_RESET,
                        currentSampleIndex = sampleIndex,
                        sampleElapsedSec = 0,
                        currentSampleEpochCount = 0,
                        statusNote = "EKF reset — waiting for fresh RTK lock for Sample #$sampleIndex...",
                    )
                } else if (latestEstimate?.frame == PositionFrame.NAD83_2011) {
                    multiSampleSampleStartedAtMs = System.currentTimeMillis()
                    multiSampleState = multiSampleState.copy(
                        phase = MultiSamplePhase.RECORDING_SAMPLE,
                        currentSampleIndex = sampleIndex,
                        sampleElapsedSec = 0,
                        currentSampleEpochCount = 0,
                        statusNote = "Recording Sample #$sampleIndex...",
                    )
                } else {
                    multiSampleState = multiSampleState.copy(
                        phase = MultiSamplePhase.WAITING_FOR_RTK_LOCK,
                        currentSampleIndex = sampleIndex,
                        sampleElapsedSec = 0,
                        currentSampleEpochCount = 0,
                        statusNote = "Waiting for RTK lock before starting ${multiSampleState.sampleDurationSec}s timer...",
                    )
                }
                sampleTriggerNonce++
            }

            fun finalizeMultiSampleRun(samples: List<UnknownPointSample>) {
                if (samples.isNotEmpty()) {
                    val finishedTest = UnknownPointTest(
                        id = multiSampleRunId,
                        pointName = multiSampleState.pointName,
                        notes = multiSampleNotesSnapshot,
                        createdAtMs = multiSampleCreatedAtMs,
                        completedAtMs = System.currentTimeMillis(),
                        targetSampleCount = multiSampleSettingsSnapshot.targetSampleCount,
                        sampleDurationSec = multiSampleSettingsSnapshot.sampleDurationSec,
                        resetFilterBetweenSamples = multiSampleSettingsSnapshot.resetFilterBetweenSamples,
                        dynamicsMode = multiSampleDynamicsSnapshot,
                        antennaOffsetNorthM = multiSampleSettingsSnapshot.antennaOffsetNorthM,
                        antennaOffsetEastM = multiSampleSettingsSnapshot.antennaOffsetEastM,
                        antennaOffsetUpM = multiSampleSettingsSnapshot.antennaOffsetUpM,
                        samples = samples,
                    )
                    savedUnknownTests = unknownPointStore.upsert(finishedTest)
                    latestCompletedUnknownTest = finishedTest
                    lastUnknownShareMsg = "Saved '${finishedTest.pointName}' (${samples.size} samples)."
                }
                multiSampleCurrentEpochs.clear()
                multiSampleState = ActiveMultiSampleState()
            }

            fun finishCurrentSampleAndAdvance() {
                val nowMs = System.currentTimeMillis()
                val fallbackEst = latestEstimate
                val diag = latestDiagnostics
                val epochsToUse = if (multiSampleCurrentEpochs.isNotEmpty()) {
                    multiSampleCurrentEpochs.toList()
                } else if (fallbackEst != null) {
                    val mode = if (fallbackEst.frame == PositionFrame.NAD83_2011) diag.mode else "UNCORRECTED"
                    listOf(
                        UnknownPointAnalyzer.CapturedSampleEpoch(
                            estimate = fallbackEst,
                            solverMode = mode,
                            convergedEpochs = diag.convergedEpochs,
                            matchedSats = diag.matchedSats,
                            ddCodePairs = diag.ddCodePairs,
                            ddPhasePairs = diag.ddPhasePairs,
                            estimatedHzSigmaM = diag.estimatedHzSigmaM,
                        ),
                    )
                } else {
                    emptyList()
                }

                val rtsEstimate = rtkEngine.computeRtsSmoothedEstimate()
                val builtSample = UnknownPointAnalyzer.buildSampleFromEpochs(
                    sampleIndex = multiSampleState.currentSampleIndex,
                    startedAtMs = multiSampleSampleStartedAtMs.takeIf { it > 0L } ?: nowMs,
                    completedAtMs = nowMs,
                    epochs = epochsToUse,
                    antennaOffsetNorthM = multiSampleSettingsSnapshot.antennaOffsetNorthM,
                    antennaOffsetEastM = multiSampleSettingsSnapshot.antennaOffsetEastM,
                    antennaOffsetUpM = multiSampleSettingsSnapshot.antennaOffsetUpM,
                    rtsSmoothedEstimate = rtsEstimate,
                )
                if (builtSample == null) {
                    multiSampleState = multiSampleState.copy(
                        statusNote = "Waiting for at least 1 GPS/RTK fix before saving Sample #${multiSampleState.currentSampleIndex}...",
                    )
                    return
                }

                val updatedSamples = multiSampleState.completedSamples + builtSample
                if (updatedSamples.size >= multiSampleState.targetSampleCount) {
                    finalizeMultiSampleRun(updatedSamples)
                } else if (multiSampleSettingsSnapshot.autoAdvance) {
                    multiSampleState = multiSampleState.copy(completedSamples = updatedSamples)
                    beginMultiSampleStep(
                        sampleIndex = updatedSamples.size + 1,
                        doReset = multiSampleSettingsSnapshot.resetFilterBetweenSamples,
                    )
                } else {
                    multiSampleState = multiSampleState.copy(
                        phase = MultiSamplePhase.WAITING_FOR_NEXT,
                        completedSamples = updatedSamples,
                        currentSampleIndex = updatedSamples.size + 1,
                        sampleElapsedSec = 0,
                        currentSampleEpochCount = 0,
                        statusNote = "Sample #${builtSample.sampleIndex} saved (${builtSample.solverMode}). Re-center if desired, then tap Start Sample ${updatedSamples.size + 1}.",
                    )
                }
            }

            fun exportAndShare(file: File, mimeType: String, subject: String) {
                lastUnknownShareMsg = "Exported: ${file.name} (${file.absolutePath})"
                runCatching {
                    startActivity(unknownPointStore.createShareIntent(file, mimeType, subject))
                }
            }

            // Capture 1 Hz position epochs & trigger countdown only once post-reset RTK locks in
            LaunchedEffect(multiSampleState.phase, estimate?.timestampMs) {
                if (estimate == null) return@LaunchedEffect
                when (multiSampleState.phase) {
                    MultiSamplePhase.WAITING_FOR_RTK_LOCK -> {
                        if (
                            estimate.frame == PositionFrame.NAD83_2011 &&
                            estimate.timestampMs != multiSampleLastCapturedTsMs
                        ) {
                            multiSampleLastCapturedTsMs = estimate.timestampMs
                            multiSampleSampleStartedAtMs = System.currentTimeMillis()
                            val effectiveMode = solverDiagnostics.mode
                            multiSampleCurrentEpochs.clear()
                            multiSampleCurrentEpochs.add(
                                UnknownPointAnalyzer.CapturedSampleEpoch(
                                    estimate = estimate,
                                    solverMode = effectiveMode,
                                    convergedEpochs = solverDiagnostics.convergedEpochs,
                                    matchedSats = solverDiagnostics.matchedSats,
                                    ddCodePairs = solverDiagnostics.ddCodePairs,
                                    ddPhasePairs = solverDiagnostics.ddPhasePairs,
                                    estimatedHzSigmaM = solverDiagnostics.estimatedHzSigmaM,
                                ),
                            )
                            multiSampleState = multiSampleState.copy(
                                phase = MultiSamplePhase.RECORDING_SAMPLE,
                                sampleElapsedSec = 0,
                                currentSampleEpochCount = 1,
                                statusNote = "RTK locked ($effectiveMode) — Sats=${solverDiagnostics.matchedSats}, " +
                                    "DDΦ=${solverDiagnostics.ddPhasePairs}",
                            )
                        }
                    }
                    MultiSamplePhase.RECORDING_SAMPLE -> {
                        if (estimate.timestampMs != multiSampleLastCapturedTsMs) {
                            multiSampleLastCapturedTsMs = estimate.timestampMs
                            val effectiveMode = if (estimate.frame == PositionFrame.NAD83_2011) {
                                solverDiagnostics.mode
                            } else {
                                "UNCORRECTED"
                            }
                            multiSampleCurrentEpochs.add(
                                UnknownPointAnalyzer.CapturedSampleEpoch(
                                    estimate = estimate,
                                    solverMode = effectiveMode,
                                    convergedEpochs = solverDiagnostics.convergedEpochs,
                                    matchedSats = solverDiagnostics.matchedSats,
                                    ddCodePairs = solverDiagnostics.ddCodePairs,
                                    ddPhasePairs = solverDiagnostics.ddPhasePairs,
                                    estimatedHzSigmaM = solverDiagnostics.estimatedHzSigmaM,
                                ),
                            )
                            val rejTag = if (solverDiagnostics.rejectedCodeOutliers > 0) {
                                ", MP Rej=${solverDiagnostics.rejectedCodeOutliers}"
                            } else {
                                ""
                            }
                            multiSampleState = multiSampleState.copy(
                                currentSampleEpochCount = multiSampleCurrentEpochs.size,
                                statusNote = "Live: $effectiveMode | Sats=${solverDiagnostics.matchedSats}, " +
                                    "DDΦ=${solverDiagnostics.ddPhasePairs}$rejTag, Conv=${solverDiagnostics.convergedEpochs}",
                            )
                        }
                    }
                    else -> Unit
                }
            }

            // Drive per-sample reset settling, RTK-lock wait (max 20s), & full countdown timer
            LaunchedEffect(multiSampleState.phase, multiSampleState.currentSampleIndex, sampleTriggerNonce) {
                when (multiSampleState.phase) {
                    MultiSamplePhase.SETTLING_RESET -> {
                        delay(1000L)
                        if (multiSampleState.phase == MultiSamplePhase.SETTLING_RESET) {
                            multiSampleState = multiSampleState.copy(
                                phase = MultiSamplePhase.WAITING_FOR_RTK_LOCK,
                                sampleElapsedSec = 0,
                                currentSampleEpochCount = 0,
                                statusNote = "Waiting for RTK lock (0s / 20s) — timer starts on lock...",
                            )
                        }
                    }
                    MultiSamplePhase.WAITING_FOR_RTK_LOCK -> {
                        var waitedSec = 0
                        while (
                            multiSampleState.phase == MultiSamplePhase.WAITING_FOR_RTK_LOCK &&
                            waitedSec < 20
                        ) {
                            delay(1000L)
                            waitedSec++
                            if (multiSampleState.phase == MultiSamplePhase.WAITING_FOR_RTK_LOCK) {
                                multiSampleState = multiSampleState.copy(
                                    statusNote = "Waiting for RTK lock (${waitedSec}s / 20s) — timer starts on lock...",
                                )
                            }
                        }
                        if (multiSampleState.phase == MultiSamplePhase.WAITING_FOR_RTK_LOCK) {
                            multiSampleSampleStartedAtMs = System.currentTimeMillis()
                            multiSampleState = multiSampleState.copy(
                                phase = MultiSamplePhase.RECORDING_SAMPLE,
                                sampleElapsedSec = 0,
                                currentSampleEpochCount = 0,
                                statusNote = "RTK wait timed out — recording fallback fix for Sample #${multiSampleState.currentSampleIndex}...",
                            )
                        }
                    }
                    MultiSamplePhase.RECORDING_SAMPLE -> {
                        var sec = multiSampleState.sampleElapsedSec
                        while (
                            multiSampleState.phase == MultiSamplePhase.RECORDING_SAMPLE &&
                            sec < multiSampleState.sampleDurationSec
                        ) {
                            delay(1000L)
                            sec++
                            if (multiSampleState.phase == MultiSamplePhase.RECORDING_SAMPLE) {
                                multiSampleState = multiSampleState.copy(sampleElapsedSec = sec)
                            }
                        }
                        while (
                            multiSampleState.phase == MultiSamplePhase.RECORDING_SAMPLE &&
                            multiSampleCurrentEpochs.isEmpty() &&
                            latestEstimate == null
                        ) {
                            multiSampleState = multiSampleState.copy(
                                statusNote = "Time reached — waiting for GPS/RTK fix...",
                            )
                            delay(500L)
                        }
                        if (multiSampleState.phase == MultiSamplePhase.RECORDING_SAMPLE) {
                            finishCurrentSampleAndAdvance()
                        }
                    }
                    else -> Unit
                }
            }

            // Log one entry per distinct position epoch during a 60s test (keyed on estimate.timestampMs)
            LaunchedEffect(sessionRunning, estimate?.timestampMs, selectedMark?.pid) {
                if (sessionRunning && estimate != null) {
                    val err = selectedMark?.let { GeodeticErrorCalculator.computeError(estimate, it) }
                    if (err != null) {
                        sessionErrorSamples.add(err)
                    }
                    sessionLog.add(
                        JSONObject().apply {
                            put("type", "position_epoch")
                            put("tsMs", estimate.timestampMs)
                            put("state", estimate.state.name)
                            put("frame", estimate.frame.name)
                            put("solverMode", solverDiagnostics.mode)
                            put("matchedSats", solverDiagnostics.matchedSats)
                            put("ddCode", solverDiagnostics.ddCodePairs)
                            put("ddPhase", solverDiagnostics.ddPhasePairs)
                            put("lat", estimate.latitudeDeg)
                            put("lon", estimate.longitudeDeg)
                            estimate.altitudeEllipsoidalM?.let { put("ellipH", it) }
                            estimate.horizontalAccuracyM?.let { put("reportedAccM", it) }
                            if (selectedMark != null && err != null) {
                                put("markPid", selectedMark?.pid)
                                put("markDatum", selectedMark?.referenceFrame)
                                put("datumTransformApplied", err.datumTransformApplied)
                                put("datumConversion", err.datumConversionNote)
                                put("dNorthM", err.deltaNorthM)
                                put("dEastM", err.deltaEastM)
                                err.deltaUpM?.let { put("dUpM", it) }
                                put("hzErrorM", err.horizontalErrorM)
                                err.error3dM?.let { put("err3dM", it) }
                            }
                        }.toString(),
                    )
                }
            }

            // Dynamically re-sort the nearby mark catalog from current GPS fix (or the default anchor before a fix)
            val sortedCatalogMarks = remember(catalogMarks, location?.latitude, location?.longitude) {
                val originLat = location?.latitude ?: NgsDatasheetClient.DEFAULT_ANCHOR_LAT
                val originLon = location?.longitude ?: NgsDatasheetClient.DEFAULT_ANCHOR_LON
                catalogMarks.map { mark ->
                    val lat = mark.latitudeDeg
                    val lon = mark.longitudeDeg
                    val dist = if (lat != null && lon != null) {
                        GeodeticErrorCalculator.horizontalDistanceMeters(originLat, originLon, lat, lon)
                    } else {
                        mark.distanceFromSearchM
                    }
                    mark.copy(distanceFromSearchM = dist)
                }.sortedBy { it.distanceFromSearchM ?: Double.MAX_VALUE }
            }

            MaterialTheme {
                if (showCapture) {
                    CaptureScreen(
                        manager = captureManager,
                        solverMode = solverDiagnostics.mode,
                        reportedSigmaM = rtkEstimate?.horizontalAccuracyM?.toDouble(),
                        correctionsConnected = ntripActive && rtcmAgeMs != null && rtcmAgeMs < 10_000L,
                        onExit = { showCapture = false },
                    )
                    return@MaterialTheme
                }
                Column(
                    modifier = Modifier
                        .fillMaxSize()
                        .systemBarsPadding()
                        .verticalScroll(rememberScrollState())
                        .padding(16.dp),
                    verticalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    Text("BNCHMRK — Float-RTK", style = MaterialTheme.typography.headlineSmall)

                    // Live Float-RTK Solver Telemetry & Control Card
                    Card(
                        modifier = Modifier.fillMaxWidth(),
                        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.secondaryContainer),
                    ) {
                        Column(
                            modifier = Modifier.padding(12.dp),
                            verticalArrangement = Arrangement.spacedBy(4.dp),
                        ) {
                            val frameLabel = estimate?.frame?.name ?: "WGS84_ITRF"
                            Text(
                                "Solver: ${solverDiagnostics.mode} ($frameLabel) | Test: ${elapsedSec}s / 60s",
                                style = MaterialTheme.typography.titleSmall,
                                fontWeight = FontWeight.Bold,
                            )
                            Text(
                                solverDiagnostics.statusDetail,
                                style = MaterialTheme.typography.bodySmall,
                            )
                            Text(
                                "Ephemeris: $ephemerisStatus",
                                style = MaterialTheme.typography.bodySmall,
                            )
                            val baseInfo = solverDiagnostics.baseStationId?.let { id ->
                                val distStr = solverDiagnostics.baseDistanceKm?.let {
                                    String.format(Locale.US, "%.2f km", it)
                                } ?: "-"
                                val ageStr = solverDiagnostics.baseAgeSec?.let {
                                    String.format(Locale.US, "%.1fs", it)
                                } ?: "-"
                                "VRS Base #$id ($distStr, age $ageStr) | Epochs: ${solverDiagnostics.convergedEpochs}"
                            } ?: "VRS Base: Waiting for RTCM 1005/1006"
                            Text(baseInfo, style = MaterialTheme.typography.bodySmall)
                            val insLine = String.format(
                                Locale.US,
                                "GNSS/INS: ZUPT=%s | TDCP=%s | Baro=%s | Hatch=%d | α=%.2fx | Δt=%+.0fms",
                                if (solverDiagnostics.zuptActive) "LOCKED" else "MOVING",
                                if (solverDiagnostics.tdcpActive) "${solverDiagnostics.tdcpPairs}ch" else "OFF",
                                if (solverDiagnostics.baroAidingActive) "ON" else "CAL",
                                solverDiagnostics.hatchSmoothedChannels,
                                solverDiagnostics.adaptiveCodeScale,
                                gnssImuTimeSync.estimatedOffsetMs,
                            )
                            Text(insLine, style = MaterialTheme.typography.bodySmall)
                            val fastFixLine = String.format(
                                Locale.US,
                                "FastFix: %s | Vel=%s | RTS=%dep",
                                if (solverDiagnostics.fastFixReady) "READY (<30s)" else "CONVERGING",
                                solverDiagnostics.dopplerSpeedMps?.let {
                                    String.format(Locale.US, "%.2fm/s", it)
                                } ?: "-",
                                solverDiagnostics.rtsSmoothedEpochs,
                            )
                            Text(
                                fastFixLine,
                                style = MaterialTheme.typography.bodySmall,
                                color = if (solverDiagnostics.fastFixReady) {
                                    MaterialTheme.colorScheme.primary
                                } else {
                                    MaterialTheme.colorScheme.onSurfaceVariant
                                },
                                fontWeight = if (solverDiagnostics.fastFixReady) {
                                    FontWeight.SemiBold
                                } else {
                                    FontWeight.Normal
                                },
                            )
                            val radarTag = if (solverDiagnostics.radarImpactedSats > 0) {
                                " • ${solverDiagnostics.radarImpactedSats} sat ray(s) in storm"
                            } else {
                                ""
                            }
                            Text(
                                "$mscloStatus$radarTag",
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )

                            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                                RtkDynamicsMode.entries.forEach { mode ->
                                    FilterChip(
                                        selected = dynamicsMode == mode,
                                        onClick = {
                                            dynamicsMode = mode
                                            rtkEngine.dynamicsMode = mode
                                            originalEngine?.dynamicsMode = mode
                                        },
                                        label = { Text(mode.label) },
                                    )
                                }
                            }

                            Row(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .horizontalScroll(rememberScrollState()),
                                horizontalArrangement = Arrangement.spacedBy(8.dp),
                            ) {
                                Button(
                                    enabled = hasPermission,
                                    onClick = {
                                        if (ntripActive) {
                                            ntripActive = false
                                            ntripJob?.cancel()
                                            ntripJob = null
                                        } else {
                                            configStore.save(config)
                                            ntripActive = true
                                            ntripJob = scope.launch { ntripClient.run(config) }
                                        }
                                    },
                                ) { Text(if (ntripActive) "Disconnect NTRIP" else "Connect Live RTK") }

                                OutlinedButton(
                                    onClick = {
                                        rtkEngine.resetFilter()
                                        originalEngine?.resetFilter()
                                        rtkEstimate = null
                                        sessionErrorSamples.clear()
                                        solverDiagnostics = rtkEngine.diagnostics
                                    },
                                ) { Text("Reset Filter") }

                                OutlinedButton(
                                    enabled = !ephemerisRefreshing,
                                    onClick = { scope.launch { refreshEphemeris() } },
                                ) { Text(if (ephemerisRefreshing) "Refreshing..." else "Refresh Orbits") }

                                OutlinedButton(
                                    enabled = hasPermission && !sessionRunning && !multiSampleState.isActive,
                                    onClick = { showCapture = true },
                                ) { Text("Photo Capture") }
                            }
                        }
                    }

                    Text(
                        "Position: ${estimate?.let {
                            String.format(
                                Locale.US,
                                "%.8f, %.8f (h=%.2fm, σ=%.2fm)",
                                it.latitudeDeg,
                                it.longitudeDeg,
                                it.altitudeEllipsoidalM ?: Double.NaN,
                                it.horizontalAccuracyM ?: Float.NaN,
                            )
                        } ?: "Waiting..."}",
                        style = MaterialTheme.typography.bodySmall,
                    )
                    Text(
                        "Raw GNSS: Sats=${obs?.satelliteCount ?: 0}, " +
                            "ValidADR=${obs?.hasValidAdrCount ?: 0}, " +
                            "MultiBand=${obs?.hasMultiBand ?: false}, " +
                            "Constellations=${obs?.constellationsPresent?.joinToString() ?: "-"}",
                        style = MaterialTheme.typography.bodySmall,
                    )
                    Text(
                        "NTRIP: ${ntripStatus.state} | Bytes=${ntripStatus.bytesReceived} | " +
                            "Age=${rtcmAgeMs?.let { "${it}ms" } ?: "N/A"} | " +
                            "CRC Err=${ntripStatus.crcFailures} | " +
                            "RTCM=${ntripStatus.messageTypeCounts}",
                        style = MaterialTheme.typography.bodySmall,
                    )
                    ntripStatus.lastError?.let { Text("NTRIP Error: $it", color = MaterialTheme.colorScheme.error) }

                    UnknownPointSurveyCard(
                        pointName = unknownPointName,
                        pointNotes = unknownPointNotes,
                        settings = unknownSettings,
                        activeState = multiSampleState,
                        hasPermission = hasPermission,
                        otherSessionRunning = sessionRunning,
                        savedTestCount = savedUnknownTests.size,
                        latestCompletedTest = latestCompletedUnknownTest,
                        lastShareMessage = lastUnknownShareMsg,
                        onPointNameChange = { unknownPointName = it },
                        onPointNotesChange = { unknownPointNotes = it },
                        onSettingsChange = { updated ->
                            unknownSettings = updated
                            unknownPointStore.saveSettings(updated)
                        },
                        onStartRun = {
                            configStore.save(config)
                            unknownPointStore.saveSettings(unknownSettings)
                            val nowMs = System.currentTimeMillis()
                            val autoStamp = DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss", Locale.US)
                                .format(Instant.ofEpochMilli(nowMs).atZone(ZoneId.systemDefault()))
                            val customName = unknownPointName.trim()
                            val resolvedName = if (customName.isBlank() || customName.startsWith("QNS-PT-")) {
                                "QNS-PT-$autoStamp"
                            } else {
                                customName
                            }
                            if (customName.startsWith("QNS-PT-")) {
                                unknownPointName = ""
                            }
                            multiSampleRunId = UUID.randomUUID().toString()
                            multiSampleCreatedAtMs = nowMs
                            multiSampleNotesSnapshot = unknownPointNotes.trim()
                            multiSampleSettingsSnapshot = unknownSettings
                            multiSampleDynamicsSnapshot = dynamicsMode.name
                            lastUnknownShareMsg = null

                            if (!ntripActive) {
                                ntripActive = true
                                ntripJob = scope.launch { ntripClient.run(config) }
                            }
                            if (nowMs - lastEphemerisRefreshMs > 30 * 60_000L) {
                                scope.launch { refreshEphemeris() }
                            }

                            multiSampleState = ActiveMultiSampleState(
                                phase = MultiSamplePhase.IDLE,
                                pointName = resolvedName,
                                currentSampleIndex = 1,
                                targetSampleCount = unknownSettings.targetSampleCount,
                                sampleElapsedSec = 0,
                                sampleDurationSec = unknownSettings.sampleDurationSec,
                                currentSampleEpochCount = 0,
                                completedSamples = emptyList(),
                            )
                            beginMultiSampleStep(
                                sampleIndex = 1,
                                doReset = unknownSettings.resetFilterBetweenSamples,
                            )
                        },
                        onStartNextSample = {
                            if (multiSampleState.phase == MultiSamplePhase.WAITING_FOR_NEXT) {
                                beginMultiSampleStep(
                                    sampleIndex = multiSampleState.currentSampleIndex,
                                    doReset = multiSampleSettingsSnapshot.resetFilterBetweenSamples,
                                )
                            }
                        },
                        onForceStartRecording = {
                            if (multiSampleState.phase == MultiSamplePhase.WAITING_FOR_RTK_LOCK) {
                                multiSampleSampleStartedAtMs = System.currentTimeMillis()
                                multiSampleState = multiSampleState.copy(
                                    phase = MultiSamplePhase.RECORDING_SAMPLE,
                                    sampleElapsedSec = 0,
                                    currentSampleEpochCount = 0,
                                    statusNote = "Recording Sample #${multiSampleState.currentSampleIndex}...",
                                )
                            }
                        },
                        onCaptureSampleNow = {
                            if (multiSampleState.phase == MultiSamplePhase.RECORDING_SAMPLE) {
                                finishCurrentSampleAndAdvance()
                            }
                        },
                        onStopAndSaveRun = {
                            finalizeMultiSampleRun(multiSampleState.completedSamples)
                        },
                        onCancelRun = {
                            multiSampleCurrentEpochs.clear()
                            multiSampleState = ActiveMultiSampleState()
                        },
                        onOpenHistory = { showUnknownHistory = true },
                        onOpenTestDetail = { test -> inspectedUnknownTestId = test.id },
                        onShareTestCsv = { test ->
                            val file = unknownPointStore.writeCsvExport(
                                listOf(test),
                                "nysnet_${test.pointName}",
                            )
                            exportAndShare(file, "text/csv", "${test.pointName} Survey CSV")
                        },
                        onRetestPoint = { test ->
                            unknownPointName = test.pointName
                            unknownPointNotes = test.notes
                            val updated = unknownSettings.copy(
                                antennaOffsetNorthM = test.antennaOffsetNorthM,
                                antennaOffsetEastM = test.antennaOffsetEastM,
                                antennaOffsetUpM = test.antennaOffsetUpM,
                            )
                            unknownSettings = updated
                            unknownPointStore.saveSettings(updated)
                        },
                    )

                    SurveyMarkCard(
                        selectedMark = selectedMark,
                        errorMetrics = liveError,
                        sessionErrorSummary = sessionErrorSummary,
                        onOpenPicker = { showMarkPicker = true },
                        onClearMark = {
                            selectedMark = null
                            markStore.clear()
                            sessionErrorSamples.clear()
                        },
                        onUpdateAntennaOffset = { northM, eastM, upM ->
                            selectedMark = selectedMark?.copy(
                                antennaOffsetNorthM = northM,
                                antennaOffsetEastM = eastM,
                                antennaOffsetUpM = upM,
                            )?.also { markStore.save(it) }
                        },
                    )

                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            enabled = hasPermission && !sessionRunning && !multiSampleState.isActive,
                            onClick = {
                                configStore.save(config)
                                sessionLog.clear()
                                sessionErrorSamples.clear()
                                selectedMark?.let { mark ->
                                    sessionLog.add(
                                        JSONObject().apply {
                                            put("type", "reference_mark")
                                            put("pid", mark.pid)
                                            put("name", mark.name)
                                            put("lat", mark.latitudeDeg)
                                            put("lon", mark.longitudeDeg)
                                            mark.ellipsoidalHeightM?.let { put("ellipH", it) }
                                            put("datum", mark.referenceFrame)
                                            put("epoch", mark.epoch)
                                            put("posSource", mark.posSource)
                                            put("lastRecovered", mark.lastRecovered)
                                            put("antennaOffsetN", mark.antennaOffsetNorthM)
                                            put("antennaOffsetE", mark.antennaOffsetEastM)
                                            put("antennaOffsetU", mark.antennaOffsetUpM)
                                        }.toString(),
                                    )
                                }
                                sessionRunning = true
                                if (!ntripActive) {
                                    ntripActive = true
                                    ntripJob = scope.launch { ntripClient.run(config) }
                                }
                            },
                        ) { Text("Start 60s Test") }

                        OutlinedButton(
                            enabled = sessionRunning,
                            onClick = {
                                sessionRunning = false
                                val outFile = File(
                                    getExternalFilesDir(null),
                                    "nysnet_session_${System.currentTimeMillis()}.jsonl",
                                )
                                outFile.writeText(sessionLog.joinToString("\n"))
                                lastExportPath = outFile.absolutePath
                            },
                        ) { Text("Stop & Export") }
                    }
                    lastExportPath?.let { Text("Exported: $it", style = MaterialTheme.typography.bodySmall) }

                    HorizontalDivider()
                    Text("NYSNet Settings (Secrets not logged)", style = MaterialTheme.typography.titleSmall)
                    OutlinedTextField(
                        config.host,
                        { config = config.copy(host = it) },
                        label = { Text("Host") },
                        modifier = Modifier.fillMaxWidth(),
                    )
                    OutlinedTextField(
                        if (config.port == 0) "" else config.port.toString(),
                        { config = config.copy(port = it.toIntOrNull() ?: 0) },
                        label = { Text("Port (from NYSNet portal)") },
                        modifier = Modifier.fillMaxWidth(),
                    )
                    OutlinedTextField(
                        config.mountpoint,
                        { config = config.copy(mountpoint = it) },
                        label = { Text("Mountpoint (e.g. net_msm_vrs)") },
                        modifier = Modifier.fillMaxWidth(),
                    )
                    OutlinedTextField(
                        config.username,
                        { config = config.copy(username = it) },
                        label = { Text("NTRIP Username") },
                        modifier = Modifier.fillMaxWidth(),
                    )
                    OutlinedTextField(
                        config.password,
                        { config = config.copy(password = it) },
                        label = { Text("NTRIP Password") },
                        modifier = Modifier.fillMaxWidth(),
                    )
                }

                if (showMarkPicker) {
                    SurveyMarkPickerDialog(
                        marks = sortedCatalogMarks,
                        isLoading = catalogLoading,
                        sourceLabel = catalogSourceLabel,
                        sortedFromUserGps = location != null,
                        errorMessage = catalogError,
                        onDismiss = { showMarkPicker = false },
                        onRefreshFromNoaa = {
                            scope.launch {
                                catalogLoading = true
                                catalogError = null
                                runCatching {
                                    ngsClient.refreshAreaFromNoaa(
                                        originLatDeg = location?.latitude ?: NgsDatasheetClient.DEFAULT_ANCHOR_LAT,
                                        originLonDeg = location?.longitude ?: NgsDatasheetClient.DEFAULT_ANCHOR_LON,
                                    )
                                }.onSuccess { freshMarks ->
                                    catalogMarks = freshMarks
                                    catalogSourceLabel = "Live NOAA refresh"
                                }.onFailure { err ->
                                    catalogError = err.message ?: "Live NOAA refresh failed."
                                }
                                catalogLoading = false
                            }
                        },
                        onLookupPid = { pid ->
                            scope.launch {
                                catalogLoading = true
                                catalogError = null
                                runCatching {
                                    ngsClient.fetchMarkByPid(
                                        pid = pid,
                                        originLatDeg = location?.latitude ?: NgsDatasheetClient.DEFAULT_ANCHOR_LAT,
                                        originLonDeg = location?.longitude ?: NgsDatasheetClient.DEFAULT_ANCHOR_LON,
                                    )
                                }.onSuccess { found ->
                                    if (found != null) {
                                        selectedMark = found
                                        markStore.save(found)
                                        sessionErrorSamples.clear()
                                        showMarkPicker = false
                                    } else {
                                        catalogError = "No NOAA NGS mark found for PID '$pid'."
                                    }
                                }.onFailure { err ->
                                    catalogError = err.message ?: "PID lookup failed."
                                }
                                catalogLoading = false
                            }
                        },
                        onSelectMark = { mark ->
                            selectedMark = mark
                            markStore.save(mark)
                            sessionErrorSamples.clear()
                            showMarkPicker = false
                        },
                    )
                }

                if (showUnknownHistory) {
                    UnknownPointHistoryDialog(
                        tests = savedUnknownTests,
                        onDismiss = { showUnknownHistory = false },
                        onSelectTest = { test ->
                            inspectedUnknownTestId = test.id
                        },
                        onExportAllCsv = {
                            if (savedUnknownTests.isNotEmpty()) {
                                val file = unknownPointStore.writeCsvExport(
                                    savedUnknownTests,
                                    "nysnet_all_unknown_points",
                                )
                                exportAndShare(file, "text/csv", "All Unknown Point Tests CSV")
                            }
                        },
                        onExportAllJson = {
                            if (savedUnknownTests.isNotEmpty()) {
                                val file = unknownPointStore.writeJsonExport(
                                    savedUnknownTests,
                                    "nysnet_all_unknown_points",
                                )
                                exportAndShare(file, "application/json", "All Unknown Point Tests JSON")
                            }
                        },
                    )
                }

                val inspectedTest = inspectedUnknownTestId?.let { id ->
                    savedUnknownTests.find { it.id == id }
                }
                if (inspectedTest != null) {
                    UnknownPointDetailDialog(
                        test = inspectedTest,
                        onDismiss = { inspectedUnknownTestId = null },
                        onSaveKnownReference = { ref ->
                            val updatedTest = inspectedTest.copy(knownReference = ref)
                            savedUnknownTests = unknownPointStore.upsert(updatedTest)
                            if (latestCompletedUnknownTest?.id == updatedTest.id) {
                                latestCompletedUnknownTest = updatedTest
                            }
                        },
                        onShareCsv = {
                            val file = unknownPointStore.writeCsvExport(
                                listOf(inspectedTest),
                                "nysnet_${inspectedTest.pointName}",
                            )
                            exportAndShare(file, "text/csv", "${inspectedTest.pointName} Survey CSV")
                        },
                        onShareJson = {
                            val file = unknownPointStore.writeJsonExport(
                                listOf(inspectedTest),
                                "nysnet_${inspectedTest.pointName}",
                            )
                            exportAndShare(file, "application/json", "${inspectedTest.pointName} Survey JSON")
                        },
                        onRetestPoint = {
                            unknownPointName = inspectedTest.pointName
                            unknownPointNotes = inspectedTest.notes
                            val updated = unknownSettings.copy(
                                antennaOffsetNorthM = inspectedTest.antennaOffsetNorthM,
                                antennaOffsetEastM = inspectedTest.antennaOffsetEastM,
                                antennaOffsetUpM = inspectedTest.antennaOffsetUpM,
                            )
                            unknownSettings = updated
                            unknownPointStore.saveSettings(updated)
                            inspectedUnknownTestId = null
                            showUnknownHistory = false
                        },
                        onDeleteTest = {
                            savedUnknownTests = unknownPointStore.delete(inspectedTest.id)
                            if (latestCompletedUnknownTest?.id == inspectedTest.id) {
                                latestCompletedUnknownTest = savedUnknownTests.firstOrNull()
                            }
                            inspectedUnknownTestId = null
                        },
                    )
                }
            }
        }
    }
}
