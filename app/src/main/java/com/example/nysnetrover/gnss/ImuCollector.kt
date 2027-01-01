package com.example.nysnetrover.gnss

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import com.example.nysnetrover.data.MscloSurfaceWeather
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.pow
import kotlin.math.sqrt

/** Single timestamped 6-DOF + attitude smartphone IMU sample on the monotonic boot clock. */
data class ImuSample(
    val timestampNanos: Long,
    val accelX: Double,
    val accelY: Double,
    val accelZ: Double,
    val gyroX: Double,
    val gyroY: Double,
    val gyroZ: Double,
    val worldLinearAccelE: Double,
    val worldLinearAccelN: Double,
    val worldLinearAccelU: Double,
    val baroAltitudeM: Double? = null,
    val pressureHpa: Double? = null,
) {
    val accelMagnitude: Double get() = sqrt(accelX * accelX + accelY * accelY + accelZ * accelZ)
    val gyroNorm: Double get() = sqrt(gyroX * gyroX + gyroY * gyroY + gyroZ * gyroZ)
    val worldLinearAccelNorm: Double get() = sqrt(
        worldLinearAccelE * worldLinearAccelE +
            worldLinearAccelN * worldLinearAccelN +
            worldLinearAccelU * worldLinearAccelU,
    )
}

/**
 * Aggregated IMU motion, ZUPT, and barometric altitude summary over a GNSS epoch interval
 * `[prevEpochNs, currEpochNs]` after applying Motooka's GNSS–IMU time-synchronization offset.
 */
data class ImuMotionWindow(
    val sampleCount: Int,
    val durationSec: Double,
    val isStationary: Boolean,
    val accelStdMps2: Double,
    val gyroNormMeanRadSec: Double,
    val linearAccelMeanNormMps2: Double,
    val deltaVelEastMps: Double,
    val deltaVelNorthMps: Double,
    val deltaVelUpMps: Double,
    val appliedTimeOffsetMs: Double,
    val baroAltitudeM: Double? = null,
    val deltaBaroAltitudeM: Double? = null,
    val pressureHpa: Double? = null,
)

/**
 * Motooka-style lightweight GNSS–IMU time synchronization estimator:
 *
 * Consumer smartphones experience a per-session hardware/driver latency offset `deltaT` between
 * `SensorEvent.timestamp` (IMU) and `GnssClock.elapsedRealtimeNanos` (GNSS). When dynamic motion
 * occurs, this synchronizer sweeps candidate offsets `[-200 ms .. +200 ms]` (in 10 ms increments)
 * and selects the `deltaT` minimizing the RMS mismatch between IMU-integrated velocity changes
 * and GNSS Doppler/TDCP velocity changes.
 */
class GnssImuTimeSync {

    data class GnssMotionSample(
        val elapsedRealtimeNanos: Long,
        val deltaVelEastMps: Double,
        val deltaVelNorthMps: Double,
        val deltaVelUpMps: Double,
        val speedMps: Double,
    )

    private val lock = Any()
    private val gnssHistory = ArrayDeque<GnssMotionSample>()

    @Volatile
    var estimatedOffsetMs: Double = 0.0
        private set

    @Volatile
    var syncSampleCount: Int = 0
        private set

    /** Records a GNSS Doppler/TDCP velocity-change sample and updates [estimatedOffsetMs] when moving. */
    fun update(
        sample: GnssMotionSample,
        imuSamples: List<ImuSample>,
    ): Double {
        synchronized(lock) {
            if (sample.speedMps < MIN_MOTION_SPEED_MPS &&
                sqrt(
                    sample.deltaVelEastMps * sample.deltaVelEastMps +
                        sample.deltaVelNorthMps * sample.deltaVelNorthMps +
                        sample.deltaVelUpMps * sample.deltaVelUpMps,
                ) < MIN_DELTA_VEL_MPS
            ) {
                return estimatedOffsetMs
            }

            gnssHistory.addLast(sample)
            while (gnssHistory.size > MAX_HISTORY) {
                gnssHistory.removeFirst()
            }
            syncSampleCount = gnssHistory.size

            if (gnssHistory.size >= MIN_CALIBRATION_EPOCHS && imuSamples.size >= 20) {
                val solved = optimizeOffsetMs(gnssHistory.toList(), imuSamples)
                if (solved != null) {
                    // Exponential blend prevents single-epoch jitter while tracking true offset
                    estimatedOffsetMs = 0.35 * solved + 0.65 * estimatedOffsetMs
                }
            }
            return estimatedOffsetMs
        }
    }

    /** Direct batch optimization of constant time offset `deltaT` (ms) over a motion trace (also unit-tested). */
    fun optimizeOffsetMs(
        gnssSamples: List<GnssMotionSample>,
        imuSamples: List<ImuSample>,
    ): Double? {
        if (gnssSamples.size < 3 || imuSamples.size < 10) return null

        var bestOffsetMs = 0.0
        var bestRms = Double.POSITIVE_INFINITY
        var validCandidates = 0

        for (offsetMs in -MAX_SEARCH_OFFSET_MS..MAX_SEARCH_OFFSET_MS step SEARCH_STEP_MS) {
            val offsetNs = offsetMs * 1_000_000L
            var sumSqErr = 0.0
            var matched = 0

            for (i in 1 until gnssSamples.size) {
                val prev = gnssSamples[i - 1]
                val curr = gnssSamples[i]
                val dtSec = (curr.elapsedRealtimeNanos - prev.elapsedRealtimeNanos) * 1e-9
                if (dtSec !in 0.2..3.0) continue

                val win = summarizeImuInterval(
                    samples = imuSamples,
                    startNanos = prev.elapsedRealtimeNanos - offsetNs,
                    endNanos = curr.elapsedRealtimeNanos - offsetNs,
                    appliedOffsetMs = offsetMs.toDouble(),
                ) ?: continue

                val errE = curr.deltaVelEastMps - win.deltaVelEastMps
                val errN = curr.deltaVelNorthMps - win.deltaVelNorthMps
                val errU = curr.deltaVelUpMps - win.deltaVelUpMps
                sumSqErr += errE * errE + errN * errN + errU * errU
                matched++
            }

            if (matched >= 3) {
                val rms = sqrt(sumSqErr / matched)
                validCandidates++
                if (rms < bestRms) {
                    bestRms = rms
                    bestOffsetMs = offsetMs.toDouble()
                }
            }
        }
        return if (validCandidates > 0) bestOffsetMs else null
    }

    fun reset() {
        synchronized(lock) {
            gnssHistory.clear()
            estimatedOffsetMs = 0.0
            syncSampleCount = 0
        }
    }

    companion object {
        private const val MAX_HISTORY = 45
        private const val MIN_CALIBRATION_EPOCHS = 5
        private const val MIN_MOTION_SPEED_MPS = 0.25
        private const val MIN_DELTA_VEL_MPS = 0.15
        private const val MAX_SEARCH_OFFSET_MS = 200
        private const val SEARCH_STEP_MS = 10

        /**
         * Summarizes IMU motion & ZUPT status across `[startNanos, endNanos]` using trapezoidal
         * integration of world-frame ENU linear acceleration. Pure function for direct unit testing.
         */
        fun summarizeImuInterval(
            samples: List<ImuSample>,
            startNanos: Long,
            endNanos: Long,
            appliedOffsetMs: Double = 0.0,
        ): ImuMotionWindow? {
            if (samples.isEmpty() || endNanos <= startNanos) return null
            val window = samples.filter { it.timestampNanos in startNanos..endNanos }
            if (window.size < 2) return null

            val accelMags = window.map { it.accelMagnitude }
            val meanAccMag = accelMags.average()
            val accelVar = accelMags.sumOf { (it - meanAccMag) * (it - meanAccMag) } / window.size
            val accelStd = sqrt(accelVar)

            val gyroNormMean = window.map { it.gyroNorm }.average()
            val linNormMean = window.map { it.worldLinearAccelNorm }.average()

            var dvE = 0.0
            var dvN = 0.0
            var dvU = 0.0
            for (i in 1 until window.size) {
                val a = window[i - 1]
                val b = window[i]
                val dt = (b.timestampNanos - a.timestampNanos) * 1e-9
                if (dt <= 0.0 || dt > 0.25) continue
                dvE += 0.5 * (a.worldLinearAccelE + b.worldLinearAccelE) * dt
                dvN += 0.5 * (a.worldLinearAccelN + b.worldLinearAccelN) * dt
                dvU += 0.5 * (a.worldLinearAccelU + b.worldLinearAccelU) * dt
            }

            // ZUPT (Zero-Velocity Update) detector: phone is stationary when accelerometer std,
            // gyro rotation rate, and gravity-subtracted linear acceleration are all quiescent.
            val isStationary = accelStd < ZUPT_ACCEL_STD_THRESHOLD_MPS2 &&
                gyroNormMean < ZUPT_GYRO_NORM_THRESHOLD_RADS &&
                linNormMean < ZUPT_LINEAR_ACCEL_THRESHOLD_MPS2 &&
                abs(meanAccMag - STANDARD_GRAVITY_MPS2) < 0.8

            val baroReadings = window.mapNotNull { it.baroAltitudeM }
            val pressureReadings = window.mapNotNull { it.pressureHpa }
            val meanBaroAlt = if (baroReadings.isNotEmpty()) baroReadings.average() else null
            val meanPressureHpa = if (pressureReadings.isNotEmpty()) pressureReadings.average() else null
            val deltaBaroAlt = if (baroReadings.size >= 4) {
                val quarter = (baroReadings.size / 4).coerceAtLeast(1)
                baroReadings.takeLast(quarter).average() - baroReadings.take(quarter).average()
            } else {
                null
            }

            return ImuMotionWindow(
                sampleCount = window.size,
                durationSec = (endNanos - startNanos) * 1e-9,
                isStationary = isStationary,
                accelStdMps2 = accelStd,
                gyroNormMeanRadSec = gyroNormMean,
                linearAccelMeanNormMps2 = linNormMean,
                deltaVelEastMps = dvE,
                deltaVelNorthMps = dvN,
                deltaVelUpMps = dvU,
                appliedTimeOffsetMs = appliedOffsetMs,
                baroAltitudeM = meanBaroAlt,
                deltaBaroAltitudeM = deltaBaroAlt,
                pressureHpa = meanPressureHpa,
            )
        }

        /** Standard ISA barometric altitude (m) from atmospheric pressure in hPa/mbar. */
        fun pressureHpaToAltitudeM(pressureHpa: Double): Double =
            44330.0 * (1.0 - (pressureHpa / 1013.25).pow(0.190294957))

        private const val STANDARD_GRAVITY_MPS2 = 9.80665
        private const val ZUPT_ACCEL_STD_THRESHOLD_MPS2 = 0.14
        private const val ZUPT_GYRO_NORM_THRESHOLD_RADS = 0.07
        private const val ZUPT_LINEAR_ACCEL_THRESHOLD_MPS2 = 0.25
    }
}

/**
 * Streams ~50 Hz smartphone accelerometer, gyroscope, rotation-vector, and barometric pressure
 * data into a bounded ring buffer for tightly coupled GNSS/INS/Baro integration.
 */
class ImuCollector(context: Context) {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val accelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val linearAccelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION)
    private val gyroSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val rotVecSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
    private val pressureSensor = sensorManager.getDefaultSensor(Sensor.TYPE_PRESSURE)

    private val lock = Any()
    private val ringBuffer = ArrayDeque<ImuSample>(MAX_SAMPLES)

    // Latest auxiliary readings for combining into each accelerometer tick
    private var lastGyro = DoubleArray(3)
    private var lastLinAccelBody = DoubleArray(3)
    private var hasLinearAccel = false
    private var lastBaroAltM: Double? = null
    private var lastPressureHpa: Double? = null
    @Volatile
    private var mscloWeather: MscloSurfaceWeather? = null

    /** Updates live MSCLO sea-level pressure & surface temperature for hypsometric baro calibration. */
    fun updateAtmosphereWeather(weather: MscloSurfaceWeather?) {
        mscloWeather = weather
        synchronized(lock) {
            val hpa = lastPressureHpa
            if (hpa != null) {
                lastBaroAltM = weather?.pressureToOrthometricAltitudeM(hpa)
                    ?: GnssImuTimeSync.pressureHpaToAltitudeM(hpa)
            }
        }
    }
    private val rotMatrix = FloatArray(9).apply {
        this[0] = 1f
        this[4] = 1f
        this[8] = 1f
    }
    private var hasRotation = false

    private val listener = object : SensorEventListener {
        override fun onSensorChanged(event: SensorEvent) {
            synchronized(lock) {
                when (event.sensor.type) {
                    Sensor.TYPE_GYROSCOPE -> {
                        lastGyro[0] = event.values[0].toDouble()
                        lastGyro[1] = event.values[1].toDouble()
                        lastGyro[2] = event.values[2].toDouble()
                    }
                    Sensor.TYPE_LINEAR_ACCELERATION -> {
                        lastLinAccelBody[0] = event.values[0].toDouble()
                        lastLinAccelBody[1] = event.values[1].toDouble()
                        lastLinAccelBody[2] = event.values[2].toDouble()
                        hasLinearAccel = true
                    }
                    Sensor.TYPE_ROTATION_VECTOR -> {
                        SensorManager.getRotationMatrixFromVector(rotMatrix, event.values)
                        hasRotation = true
                    }
                    Sensor.TYPE_PRESSURE -> {
                        val hpa = event.values[0].toDouble()
                        if (hpa in 300.0..1150.0) {
                            lastPressureHpa = hpa
                            lastBaroAltM = mscloWeather?.pressureToOrthometricAltitudeM(hpa)
                                ?: GnssImuTimeSync.pressureHpaToAltitudeM(hpa)
                        }
                    }
                    Sensor.TYPE_ACCELEROMETER -> {
                        val ax = event.values[0].toDouble()
                        val ay = event.values[1].toDouble()
                        val az = event.values[2].toDouble()

                        // Rotate body linear acceleration into Android world ENU frame (X=E, Y=N, Z=U)
                        val (wE, wN, wU) = if (hasRotation && hasLinearAccel) {
                            val lx = lastLinAccelBody[0]
                            val ly = lastLinAccelBody[1]
                            val lz = lastLinAccelBody[2]
                            Triple(
                                rotMatrix[0] * lx + rotMatrix[1] * ly + rotMatrix[2] * lz,
                                rotMatrix[3] * lx + rotMatrix[4] * ly + rotMatrix[5] * lz,
                                rotMatrix[6] * lx + rotMatrix[7] * ly + rotMatrix[8] * lz,
                            )
                        } else if (hasRotation) {
                            val gx = rotMatrix[0] * ax + rotMatrix[1] * ay + rotMatrix[2] * az
                            val gy = rotMatrix[3] * ax + rotMatrix[4] * ay + rotMatrix[5] * az
                            val gz = rotMatrix[6] * ax + rotMatrix[7] * ay + rotMatrix[8] * az - 9.80665
                            Triple(gx, gy, gz)
                        } else {
                            val mag = hypot(hypot(ax, ay), az)
                            val residual = mag - 9.80665
                            Triple(0.0, 0.0, residual)
                        }

                        ringBuffer.addLast(
                            ImuSample(
                                timestampNanos = event.timestamp,
                                accelX = ax,
                                accelY = ay,
                                accelZ = az,
                                gyroX = lastGyro[0],
                                gyroY = lastGyro[1],
                                gyroZ = lastGyro[2],
                                worldLinearAccelE = wE,
                                worldLinearAccelN = wN,
                                worldLinearAccelU = wU,
                                baroAltitudeM = lastBaroAltM,
                                pressureHpa = lastPressureHpa,
                            ),
                        )
                        while (ringBuffer.size > MAX_SAMPLES) {
                            ringBuffer.removeFirst()
                        }
                    }
                }
            }
        }

        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
    }

    fun start() {
        accelSensor?.let { sensorManager.registerListener(listener, it, SensorManager.SENSOR_DELAY_GAME) }
        linearAccelSensor?.let { sensorManager.registerListener(listener, it, SensorManager.SENSOR_DELAY_GAME) }
        gyroSensor?.let { sensorManager.registerListener(listener, it, SensorManager.SENSOR_DELAY_GAME) }
        rotVecSensor?.let { sensorManager.registerListener(listener, it, SensorManager.SENSOR_DELAY_GAME) }
        pressureSensor?.let { sensorManager.registerListener(listener, it, SensorManager.SENSOR_DELAY_GAME) }
    }

    fun stop() {
        sensorManager.unregisterListener(listener)
    }

    /** Returns an immutable snapshot of recent IMU samples (~60 s at 50 Hz). */
    fun snapshotSamples(): List<ImuSample> = synchronized(lock) { ringBuffer.toList() }

    /**
     * Extracts a time-synchronized [ImuMotionWindow] covering `[prevEpochNanos, currEpochNanos]`
     * shifted by [timeOffsetMs] (Motooka GNSS–IMU synchronization offset).
     */
    fun getMotionWindow(
        prevEpochNanos: Long,
        currEpochNanos: Long,
        timeOffsetMs: Double,
    ): ImuMotionWindow? {
        val offsetNs = (timeOffsetMs * 1_000_000.0).toLong()
        val samples = snapshotSamples()
        return GnssImuTimeSync.summarizeImuInterval(
            samples = samples,
            startNanos = prevEpochNanos - offsetNs,
            endNanos = currEpochNanos - offsetNs,
            appliedOffsetMs = timeOffsetMs,
        )
    }

    companion object {
        // ~60 seconds at 50 Hz
        private const val MAX_SAMPLES = 3000
    }
}
