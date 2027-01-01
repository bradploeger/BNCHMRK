package com.example.nysnetrover.capture

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.ImageFormat
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.hardware.camera2.CaptureFailure
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.DngCreator
import android.hardware.camera2.TotalCaptureResult
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Size
import android.view.Surface
import org.json.JSONObject
import java.io.OutputStream

/**
 * One finished exposure. [writeDng] is null when RAW is off. Call [close] when done with it,
 * because it holds a scarce camera buffer.
 */
class CapturedPhoto(
    val jpeg: ByteArray,
    private val raw: Image?,
    private val characteristics: CameraCharacteristics,
    val result: TotalCaptureResult,
    private val onClosed: () -> Unit,
) : AutoCloseable {
    val sensorTimestampNanos: Long = result.get(CaptureResult.SENSOR_TIMESTAMP) ?: 0L
    val exposureNanos: Long = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L
    val iso: Int = result.get(CaptureResult.SENSOR_SENSITIVITY) ?: 0
    val rollingShutterNanos: Long = result.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW) ?: 0L

    /** `SENSOR_TIMESTAMP` is the START of the first row, so shift to the middle row's mid-exposure. */
    val midExposureNanos: Long = midExposure(sensorTimestampNanos, exposureNanos, rollingShutterNanos)

    val writeDng: ((OutputStream) -> Unit)? = raw?.let { image ->
        { out -> DngCreator(characteristics, result).use { it.writeImage(out, image) } }
    }

    override fun close() {
        raw?.close()
        onClosed()
    }

    companion object {
        fun midExposure(startNanos: Long, exposureNanos: Long, skewNanos: Long): Long =
            startNanos + exposureNanos / 2 + skewNanos / 2
    }
}

/**
 * Camera2 controller configured for measurement rather than for pretty pictures: fixed focus,
 * optical and digital stabilization off, lens correction off, no zero-shutter-lag frames, and
 * pixels left in sensor orientation so they match the factory intrinsics.
 */
class PhotogrammetryCamera(
    context: Context,
    private val onPhoto: (CapturedPhoto) -> Unit,
    private val onError: (String) -> Unit,
) {
    private val manager = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager
    private val cameraId: String = manager.cameraIdList.first {
        manager.getCameraCharacteristics(it).get(CameraCharacteristics.LENS_FACING) ==
            CameraMetadata.LENS_FACING_BACK
    }
    val characteristics: CameraCharacteristics = manager.getCameraCharacteristics(cameraId)

    private val capabilities =
        characteristics.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES) ?: IntArray(0)
    val supportsRaw = CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_RAW in capabilities
    private val manualSensor =
        CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR in capabilities
    private val supportsManualFocus = manualSensor &&
            (characteristics.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f) > 0f

    /** True when photos and GNSS epochs share the `elapsedRealtimeNanos` clock. */
    val clockMatchesGnss = characteristics.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE) ==
        CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME

    private val streamMap = checkNotNull(characteristics.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP))
    val jpegSize: Size = streamMap.getOutputSizes(ImageFormat.JPEG).maxBy { it.width.toLong() * it.height }
    private val rawSize: Size? = if (supportsRaw) {
        streamMap.getOutputSizes(ImageFormat.RAW_SENSOR)?.maxByOrNull { it.width.toLong() * it.height }
    } else {
        null
    }

    /** Approximate focal length in JPEG pixels, used for the blur estimate. */
    val focalLengthPx: Double = run {
        val mm = characteristics.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull() ?: 0f
        val sensor = characteristics.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
        if (sensor == null || sensor.width <= 0f) 0.0 else mm.toDouble() / sensor.width * jpegSize.width
    }

    @Volatile
    var exposureLocked = false
        private set

    @Volatile
    var captureRaw = false

    private val thread = HandlerThread("photogrammetry-camera").apply { start() }
    private val handler = Handler(thread.looper)

    // Everything below is touched only on [handler]'s thread.
    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var previewSurface: Surface? = null
    private var closed = false

    private class Pending {
        var result: TotalCaptureResult? = null
        var jpeg: ByteArray? = null
        var raw: Image? = null
    }

    /** In-flight shots keyed by sensor timestamp, which image buffers and results share. */
    private val pending = HashMap<Long, Pending>()
    private var inFlight = 0

    private val jpegReader = ImageReader.newInstance(jpegSize.width, jpegSize.height, ImageFormat.JPEG, MAX_BUFFERS)
    private val rawReader = rawSize?.let {
        ImageReader.newInstance(it.width, it.height, ImageFormat.RAW_SENSOR, MAX_BUFFERS)
    }

    init {
        jpegReader.setOnImageAvailableListener({ reader ->
            reader.acquireNextImage()?.use { image ->
                val buffer = image.planes[0].buffer
                val bytes = ByteArray(buffer.remaining()).also { buffer.get(it) }
                pendingFor(image.timestamp).jpeg = bytes
                completeIfReady(image.timestamp)
            }
        }, handler)
        rawReader?.setOnImageAvailableListener({ reader ->
            reader.acquireNextImage()?.let { image ->
                pendingFor(image.timestamp).raw = image
                completeIfReady(image.timestamp)
            }
        }, handler)
    }

    private fun pendingFor(timestamp: Long) = pending.getOrPut(timestamp) { Pending() }

    private fun completeIfReady(timestamp: Long) {
        val p = pending[timestamp] ?: return
        val result = p.result ?: return
        val jpeg = p.jpeg ?: return
        val wantsRaw = (result.request.tag as? Boolean) == true
        if (wantsRaw && p.raw == null) return
        pending.remove(timestamp)
        // The slot frees only when the photo is saved, so slow storage cannot exhaust camera buffers.
        onPhoto(
            CapturedPhoto(jpeg, p.raw, characteristics, result) {
                handler.post { inFlight = (inFlight - 1).coerceAtLeast(0) }
            },
        )
    }

    @SuppressLint("MissingPermission")
    fun open(surface: Surface) = handler.post {
        if (closed) return@post
        previewSurface = surface
        if (device != null) return@post
        try {
            manager.openCamera(cameraId, object : CameraDevice.StateCallback() {
                override fun onOpened(camera: CameraDevice) {
                    if (closed) {
                        camera.close()
                        return
                    }
                    device = camera
                    createSession(camera, surface)
                }

                override fun onDisconnected(camera: CameraDevice) {
                    camera.close()
                    device = null
                    session = null
                    onError("Camera disconnected")
                }

                override fun onError(camera: CameraDevice, error: Int) {
                    camera.close()
                    device = null
                    session = null
                    onError("Camera error $error")
                }
            }, handler)
        } catch (e: Exception) {
            onError("Cannot open camera: ${e.message}")
        }
    }

    private fun createSession(camera: CameraDevice, surface: Surface) {
        val outputs = listOfNotNull(surface, jpegReader.surface, rawReader?.surface).map { OutputConfiguration(it) }
        val config = SessionConfiguration(
            SessionConfiguration.SESSION_REGULAR,
            outputs,
            { handler.post(it) },
            object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(configured: CameraCaptureSession) {
                    if (closed) return
                    session = configured
                    startPreview()
                }

                override fun onConfigureFailed(configured: CameraCaptureSession) {
                    onError("Camera rejected the capture configuration")
                }
            },
        )
        try {
            camera.createCaptureSession(config)
        } catch (e: Exception) {
            onError("Cannot start camera session: ${e.message}")
        }
    }

    fun setExposureLocked(locked: Boolean) = handler.post {
        exposureLocked = locked
        startPreview()
    }

    private fun startPreview() {
        val s = session ?: return
        val surface = previewSurface ?: return
        try {
            val request = s.device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW)
            request.addTarget(surface)
            applyMeasurementSettings(request)
            s.setRepeatingRequest(request.build(), meteringCallback, handler)
        } catch (e: Exception) {
            onError("Preview failed: ${e.message}")
        }
    }

    /**
     * Longest exposure a photo may use, in nanoseconds; 0 lets the camera choose freely.
     *
     * Auto-exposure on this phone lengthens the shutter instead of raising ISO, which on a
     * walking capture trades sharpness for noise exactly the wrong way round: a 4 ms frame at
     * ISO 27 smears about 10 px. Capping the shutter and spending the difference on gain keeps
     * the geometry, and feature matching tolerates noise far better than blur.
     */
    @Volatile
    var maxExposureNanos: Long = DEFAULT_MAX_EXPOSURE_NANOS

    /** What auto-exposure last asked for on the preview, which is never capped. */
    @Volatile
    private var meteredExposureNanos = 0L

    @Volatile
    private var meteredIso = 0

    /** Preview light at the moment the last still was requested, paired with that still's result. */
    @Volatile
    private var previewLightAtStill = 0L

    /**
     * Stills meter brighter than the preview, so the preview's exposure alone says nothing about
     * what a still will choose. Learn the ratio from a still that metered itself, then track the
     * changing scene through the preview and scale it by this. Zero until the first still lands.
     */
    @Volatile
    private var stillLightGain = 0.0

    private val meteringCallback = object : CameraCaptureSession.CaptureCallback() {
        override fun onCaptureCompleted(
            session: CameraCaptureSession,
            request: CaptureRequest,
            result: TotalCaptureResult,
        ) {
            val e = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: return
            val iso = result.get(CaptureResult.SENSOR_SENSITIVITY) ?: return
            if (e > 0L && iso > 0) {
                meteredExposureNanos = e
                meteredIso = iso
            }
        }
    }

    /**
     * Re-spends the metered exposure as gain so the shutter stays under [maxExposureNanos].
     * Does nothing when the camera is already fast enough, or cannot be driven manually.
     */
    private fun applyExposureCap(request: CaptureRequest.Builder) {
        val cap = maxExposureNanos
        val metered = meteredExposureNanos
        val iso = meteredIso
        if (cap <= 0L || metered <= 0L || iso <= 0) return
        if (!manualSensor) return
        val isoRange = characteristics.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE) ?: return
        val expRange = characteristics.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE) ?: return
        // Record what the preview wanted so the still's own choice can be compared against it.
        val previewLight = iso.toLong() * metered
        previewLightAtStill = previewLight
        val gain = stillLightGain
        // The first still of a camera session runs on auto-exposure purely to measure this ratio.
        if (gain <= 0.0) return
        // Hold the light a still would have chosen: ISO x time, as the preview sees it, scaled.
        val light = (previewLight * gain).toLong()
        if (light <= 0L) return
        val wantIso = ((light + cap - 1) / cap).coerceIn(
            isoRange.lower.toLong(), isoRange.upper.toLong(),
        ).toInt()
        // If the sensor runs out of gain, give the shortfall back as time rather than underexpose.
        val duration = (light / wantIso).coerceIn(expRange.lower, expRange.upper)
        request.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_OFF)
        request.set(CaptureRequest.SENSOR_EXPOSURE_TIME, duration)
        request.set(CaptureRequest.SENSOR_SENSITIVITY, wantIso)
        request.set(CaptureRequest.SENSOR_FRAME_DURATION, 0L)
    }

    /**
     * A still that metered itself tells us how much brighter stills run than the preview.
     * Read from `CONTROL_AE_MODE` on the result, so it cannot race the in-flight requests.
     */
    private fun learnStillLightGain(result: TotalCaptureResult) {
        if (result.get(CaptureResult.CONTROL_AE_MODE) != CameraMetadata.CONTROL_AE_MODE_ON) return
        val exposure = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: return
        val iso = result.get(CaptureResult.SENSOR_SENSITIVITY) ?: return
        val preview = previewLightAtStill
        if (exposure <= 0L || iso <= 0 || preview <= 0L) return
        // A wild ratio means the two streams metered different scenes, not a real offset.
        stillLightGain = ((iso.toDouble() * exposure) / preview).coerceIn(MIN_GAIN, MAX_GAIN)
    }

    /** Shots skipped because the pipeline was still busy; surfaced so losses are never silent. */
    @Volatile
    var droppedCount = 0
        private set

    /** Requests one photo. Dropped, and counted, while [MAX_IN_FLIGHT] shots are unfinished. */
    fun takePhoto() = handler.post {
        val s = session ?: return@post
        if (inFlight >= MAX_IN_FLIGHT) {
            droppedCount++
            return@post
        }
        val rawTarget = rawReader?.takeIf { captureRaw }
        try {
            val request = s.device.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE)
            request.addTarget(jpegReader.surface)
            rawTarget?.let { request.addTarget(it.surface) }
            request.setTag(rawTarget != null)
            applyMeasurementSettings(request)
            request.set(CaptureRequest.JPEG_QUALITY, 97.toByte())
            request.set(CaptureRequest.JPEG_ORIENTATION, 0)
            applyExposureCap(request)
            inFlight++
            s.capture(request.build(), object : CameraCaptureSession.CaptureCallback() {
                override fun onCaptureCompleted(
                    session: CameraCaptureSession,
                    request: CaptureRequest,
                    result: TotalCaptureResult,
                ) {
                    learnStillLightGain(result)
                    val timestamp = result.get(CaptureResult.SENSOR_TIMESTAMP)
                    if (timestamp == null) {
                        inFlight = (inFlight - 1).coerceAtLeast(0)
                        onError("Photo had no sensor timestamp")
                        return
                    }
                    pendingFor(timestamp).result = result
                    completeIfReady(timestamp)
                }

                override fun onCaptureFailed(
                    session: CameraCaptureSession,
                    request: CaptureRequest,
                    failure: CaptureFailure,
                ) {
                    inFlight = (inFlight - 1).coerceAtLeast(0)
                    onError("Photo failed (reason ${failure.reason})")
                }
            }, handler)
        } catch (e: Exception) {
            inFlight = (inFlight - 1).coerceAtLeast(0)
            onError("Photo failed: ${e.message}")
        }
    }

    private fun applyMeasurementSettings(request: CaptureRequest.Builder) {
        fun supports(key: CameraCharacteristics.Key<IntArray>, mode: Int) =
            characteristics.get(key)?.contains(mode) == true

        request.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
        request.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON)
        request.set(CaptureRequest.FLASH_MODE, CameraMetadata.FLASH_MODE_OFF)
        request.set(CaptureRequest.CONTROL_AE_LOCK, exposureLocked)
        request.set(CaptureRequest.CONTROL_AWB_LOCK, exposureLocked)
        // A capped still overrides CONTROL_AE_MODE below; the lock only governs the metering.
        request.set(CaptureRequest.CONTROL_ENABLE_ZSL, false)
        request.set(
            CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
            CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF,
        )
        if (supports(
                CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION,
                CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF,
            )
        ) {
            request.set(
                CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF,
            )
        }
        if (supports(
                CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES,
                CameraMetadata.DISTORTION_CORRECTION_MODE_OFF,
            )
        ) {
            request.set(CaptureRequest.DISTORTION_CORRECTION_MODE, CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
        }
        val hyperfocal = characteristics.get(CameraCharacteristics.LENS_INFO_HYPERFOCAL_DISTANCE)
        if (supportsManualFocus && hyperfocal != null) {
            request.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_OFF)
            request.set(CaptureRequest.LENS_FOCUS_DISTANCE, hyperfocal)
        }
    }

    fun close() = handler.post {
        closed = true
        runCatching { session?.close() }
        runCatching { device?.close() }
        session = null
        device = null
        pending.values.forEach { it.raw?.close() }
        pending.clear()
        jpegReader.close()
        rawReader?.close()
        thread.quitSafely()
    }

    /** Static calibration. Intrinsics are in pre-correction active-array pixels, not JPEG pixels. */
    fun describe(): JSONObject = JSONObject().apply {
        put("cameraId", cameraId)
        put("jpegWidth", jpegSize.width)
        put("jpegHeight", jpegSize.height)
        put("timestampSourceIsElapsedRealtime", clockMatchesGnss)
        put("sensorOrientationDeg", characteristics.get(CameraCharacteristics.SENSOR_ORIENTATION))
        put("fixedHyperfocalFocus", supportsManualFocus)
        characteristics.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE)?.let {
            put("preCorrectionActiveArrayWidth", it.width())
            put("preCorrectionActiveArrayHeight", it.height())
        }
        characteristics.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)?.let {
            put("sensorWidthMm", it.width.toDouble())
            put("sensorHeightMm", it.height.toDouble())
        }
        put("approxFocalLengthJpegPx", focalLengthPx)
        put(
            "intrinsics_fx_fy_cx_cy_s",
            CaptureSessionWriter.floats(characteristics.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)),
        )
        put(
            "distortion_k1_k2_k3_p1_p2",
            CaptureSessionWriter.floats(characteristics.get(CameraCharacteristics.LENS_DISTORTION)),
        )
        put(
            "lensPoseTranslationM",
            CaptureSessionWriter.floats(characteristics.get(CameraCharacteristics.LENS_POSE_TRANSLATION)),
        )
        put(
            "lensPoseRotationXyzw",
            CaptureSessionWriter.floats(characteristics.get(CameraCharacteristics.LENS_POSE_ROTATION)),
        )
    }

    companion object {
        private const val MAX_IN_FLIGHT = 2
        private const val MAX_BUFFERS = 4

        /**
         * 1/2000 s. Measured over a 448-photo walk, the shutter alone explained the blur: at
         * 4 ms the mean was 9.7 px, at under 1 ms it was 1.4 px, while ISO never left 22-27.
         * Held to this, 89% of that walk would have come in under 2 px.
         */
        const val DEFAULT_MAX_EXPOSURE_NANOS = 500_000L

        private const val MIN_GAIN = 0.25
        private const val MAX_GAIN = 64.0

        /** Per-shot settings the camera reports having ACTUALLY used. */
        fun describe(photo: CapturedPhoto): JSONObject = JSONObject().apply {
            val r = photo.result
            put("sensorTimestampNs", photo.sensorTimestampNanos)
            put("midExposureNs", photo.midExposureNanos)
            put("exposureNs", photo.exposureNanos)
            put("rollingShutterSkewNs", photo.rollingShutterNanos)
            put("iso", r.get(CaptureResult.SENSOR_SENSITIVITY))
            // CONTROL_AE_MODE_OFF means the shutter cap drove this shot; ON means it did not.
            put("aeMode", r.get(CaptureResult.CONTROL_AE_MODE))
            put("focalLengthMm", r.get(CaptureResult.LENS_FOCAL_LENGTH)?.toDouble())
            put("aperture", r.get(CaptureResult.LENS_APERTURE)?.toDouble())
            put("focusDistanceDiopters", r.get(CaptureResult.LENS_FOCUS_DISTANCE)?.toDouble())
            put("opticalStabilizationMode", r.get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE))
            put("distortionCorrectionMode", r.get(CaptureResult.DISTORTION_CORRECTION_MODE))
            put("activePhysicalCameraId", r.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID))
            put("cropRegion", r.get(CaptureResult.SCALER_CROP_REGION)?.flattenToString())
            put(
                "intrinsics_fx_fy_cx_cy_s",
                CaptureSessionWriter.floats(r.get(CaptureResult.LENS_INTRINSIC_CALIBRATION)),
            )
            put("distortion_k1_k2_k3_p1_p2", CaptureSessionWriter.floats(r.get(CaptureResult.LENS_DISTORTION)))
        }
    }
}
