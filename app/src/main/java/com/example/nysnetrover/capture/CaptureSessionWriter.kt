package com.example.nysnetrover.capture

import android.location.GnssMeasurementsEvent
import com.example.nysnetrover.ntrip.Rtcm3Framer
import com.example.nysnetrover.ntrip.RtcmFrameHeader
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedOutputStream
import java.io.BufferedWriter
import java.io.File
import java.io.FileOutputStream
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/** Identifies one saved photo well enough to geotag it after the session. */
data class PhotoStamp(val fileName: String, val midExposureNanos: Long)

/**
 * Owns one capture session folder. All disk work runs on a single background thread, so callers
 * on camera, sensor, GNSS and network threads never block.
 *
 * ```
 * session.json               camera calibration, clock source, conventions
 * images/IMG_00001.jpg|.dng  unrotated sensor-orientation pixels
 * photos.jsonl               per-photo camera metadata + live position
 * gnss_raw.txt               GnssLogger-format raw measurements (for reprocessing)
 * base.rtcm3                 correction stream as received (for reprocessing)
 * imu.csv                    gyro / accel / rotation vector, boot clock
 * path_live.csv, path_smoothed.csv
 * photos_reference.csv       label, lon, lat, height, sigmas (written on finish)
 * ```
 */
class CaptureSessionWriter(val dir: File) {
    private val io = Executors.newSingleThreadExecutor()
    val imagesDir = File(dir, "images").apply { mkdirs() }

    private val photosOut = text("photos.jsonl")
    private val gnssOut = text("gnss_raw.txt").apply { write(GNSS_LOGGER_HEADER) }
    private val imuOut = text("imu.csv").apply { write("elapsedRealtimeNanos,sensor,v0,v1,v2,v3\n") }
    private val pathOut = text("path_live.csv").apply { write(PATH_HEADER) }
    private val rtcmOut = BufferedOutputStream(FileOutputStream(File(dir, "base.rtcm3")), 1 shl 16)
    private val stamps = ArrayList<PhotoStamp>()
    private val stations = ArrayList<JSONObject>()

    @Volatile
    var lastError: String? = null
        private set

    private fun text(name: String): BufferedWriter = File(dir, name).bufferedWriter(bufferSize = 1 shl 16)

    /** Runs [block] on the I/O thread. Failures are surfaced through [lastError], never swallowed. */
    fun submit(block: () -> Unit) {
        try {
            io.execute {
                try {
                    block()
                } catch (e: Exception) {
                    lastError = "${e.javaClass.simpleName}: ${e.message}"
                }
            }
        } catch (_: java.util.concurrent.RejectedExecutionException) {
            // Session already finished. A late sensor or network callback has nowhere to go.
        }
    }

    fun writeSession(json: JSONObject) = submit { File(dir, "session.json").writeText(json.toString(2)) }

    /** Must be called on the I/O thread (inside [submit]) after the image files are on disk. */
    fun recordPhoto(stamp: PhotoStamp, json: JSONObject) {
        stamps.add(stamp)
        photosOut.write(json.toString())
        photosOut.write("\n")
        photosOut.flush()
    }

    fun logImu(timeNanos: Long, sensor: String, values: FloatArray) {
        val line = buildString(80) {
            append(timeNanos).append(',').append(sensor)
            for (i in 0..3) {
                append(',')
                if (i < values.size) append(values[i])
            }
            append('\n')
        }
        submit { imuOut.write(line) }
    }

    fun logRtcm(frame: RtcmFrameHeader) {
        val bytes = Rtcm3Framer.wrapFrame(frame.payload)
        submit { rtcmOut.write(bytes) }
    }

    fun logPathPoint(p: TrajectoryPoint) = submit {
        pathOut.write(pathLine(p))
        // Once a second, so a crash or dead battery loses at most the last moments of a walk.
        pathOut.flush()
        gnssOut.flush()
        imuOut.flush()
        rtcmOut.flush()
    }

    fun logRawGnss(event: GnssMeasurementsEvent) {
        val c = event.clock
        val utcMs = System.currentTimeMillis()
        val lines = StringBuilder()
        for (m in event.measurements) {
            val f = arrayOf<Any?>(
                "Raw",
                utcMs,
                c.timeNanos,
                if (c.hasLeapSecond()) c.leapSecond else null,
                if (c.hasTimeUncertaintyNanos()) c.timeUncertaintyNanos else null,
                if (c.hasFullBiasNanos()) c.fullBiasNanos else null,
                if (c.hasBiasNanos()) c.biasNanos else null,
                if (c.hasBiasUncertaintyNanos()) c.biasUncertaintyNanos else null,
                if (c.hasDriftNanosPerSecond()) c.driftNanosPerSecond else null,
                if (c.hasDriftUncertaintyNanosPerSecond()) c.driftUncertaintyNanosPerSecond else null,
                c.hardwareClockDiscontinuityCount,
                m.svid,
                m.timeOffsetNanos,
                m.state,
                m.receivedSvTimeNanos,
                m.receivedSvTimeUncertaintyNanos,
                m.cn0DbHz,
                m.pseudorangeRateMetersPerSecond,
                m.pseudorangeRateUncertaintyMetersPerSecond,
                m.accumulatedDeltaRangeState,
                m.accumulatedDeltaRangeMeters,
                m.accumulatedDeltaRangeUncertaintyMeters,
                if (m.hasCarrierFrequencyHz()) m.carrierFrequencyHz else null,
                null,
                null,
                null,
                m.multipathIndicator,
                if (m.hasSnrInDb()) m.snrInDb else null,
                m.constellationType,
                null,
                if (m.hasBasebandCn0DbHz()) m.basebandCn0DbHz else null,
                if (m.hasFullInterSignalBiasNanos()) m.fullInterSignalBiasNanos else null,
                if (m.hasFullInterSignalBiasUncertaintyNanos()) m.fullInterSignalBiasUncertaintyNanos else null,
                if (m.hasSatelliteInterSignalBiasNanos()) m.satelliteInterSignalBiasNanos else null,
                if (m.hasSatelliteInterSignalBiasUncertaintyNanos()) {
                    m.satelliteInterSignalBiasUncertaintyNanos
                } else {
                    null
                },
                if (m.hasCodeType()) m.codeType else null,
                if (c.hasElapsedRealtimeNanos()) c.elapsedRealtimeNanos else null,
            )
            f.joinTo(lines, ",") { it?.toString() ?: "" }
            lines.append('\n')
        }
        submit { gnssOut.write(lines.toString()) }
    }

    /**
     * Writes the smoothed path and geotag table, then closes the session.
     * Blocking: call from a background dispatcher.
     *
     * @return `(photos positioned, photos total)`
     */
    fun recordStation(json: JSONObject) = submit { stations.add(json) }

    /**
     * @param stationFor photos taken from a tripod, mapped to that station's converged fix. A
     *   station occupation is a far better position than any one second of the walking path, so
     *   it wins over the smoothed trajectory for those photos.
     */
    fun finish(
        smoothed: List<TrajectoryPoint>,
        stationFor: Map<String, PhotoPosition> = emptyMap(),
    ): Pair<Int, Int> {
        var positioned = 0
        submit {
            if (stations.isNotEmpty()) {
                File(dir, "stations.jsonl").bufferedWriter().use { w ->
                    stations.forEach { w.write(it.toString()); w.write("\n") }
                }
            }
            File(dir, "path_smoothed.csv").bufferedWriter().use { w ->
                w.write(PATH_HEADER)
                smoothed.forEach { w.write(pathLine(it)) }
            }
            File(dir, "photos_reference.csv").bufferedWriter().use { w ->
                w.write(REFERENCE_HEADER)
                for (s in stamps) {
                    val p = stationFor[s.fileName]
                        ?: PhotoGeotagger.positionAt(smoothed, s.midExposureNanos)
                    if (p != null) positioned++
                    w.write(referenceLine(s.fileName, p))
                }
            }
        }
        listOf(photosOut, gnssOut, imuOut, pathOut, rtcmOut).forEach { out -> submit { out.close() } }
        io.shutdown()
        if (!io.awaitTermination(60, TimeUnit.SECONDS)) {
            lastError = "Timed out writing the session to storage"
        }
        return positioned to stamps.size
    }

    companion object {
        const val PATH_HEADER =
            "elapsedRealtimeNanos,utcMs,ecefX,ecefY,ecefZ,cxx,cxy,cxz,cyy,cyz,czz,mode\n"

        /** Unpositioned photos keep their row with blank fields, so gaps are visible downstream. */
        const val REFERENCE_HEADER =
            "label,longitude,latitude,ellipsoidal_height_m,sigma_e_m,sigma_n_m,sigma_u_m,mode\n"

        fun pathLine(p: TrajectoryPoint): String = String.format(
            Locale.US,
            "%d,%d,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n",
            p.elapsedRealtimeNanos, p.timestampMs, p.x, p.y, p.z,
            p.cov[0][0], p.cov[0][1], p.cov[0][2], p.cov[1][1], p.cov[1][2], p.cov[2][2], p.mode,
        )

        fun referenceLine(label: String, p: PhotoPosition?): String =
            if (p == null) {
                "$label,,,,,,,NO_POSITION\n"
            } else {
                String.format(
                    Locale.US,
                    "%s,%.9f,%.9f,%.4f,%.3f,%.3f,%.3f,%s\n",
                    label, p.longitudeDeg, p.latitudeDeg, p.ellipsoidalHeightM,
                    p.sigmaEastM, p.sigmaNorthM, p.sigmaUpM, p.mode,
                )
            }

        /** Name for a session rescued after the fact; its path was never smoothed. */
        const val RECOVERED_REFERENCE = "photos_reference_live.csv"

        private val FILE_FIELD = Regex("\"file\"\\s*:\\s*\"([^\"]+)\"")
        private val MID_FIELD = Regex("\"midExposureNs\"\\s*:\\s*(-?\\d+)")

        /** Reads back a path written by [pathLine]. */
        fun readPath(file: File): List<TrajectoryPoint> = file.useLines { lines ->
            lines.drop(1).mapNotNull { line ->
                val f = line.split(',')
                if (f.size < 12) return@mapNotNull null
                val t = f[0].toLongOrNull() ?: return@mapNotNull null
                val x = f[2].toDoubleOrNull() ?: return@mapNotNull null
                val y = f[3].toDoubleOrNull() ?: return@mapNotNull null
                val z = f[4].toDoubleOrNull() ?: return@mapNotNull null
                val c = (5..10).map { f[it].toDoubleOrNull() ?: 0.0 }
                TrajectoryPoint(
                    elapsedRealtimeNanos = t,
                    timestampMs = f[1].toLongOrNull() ?: 0L,
                    x = x,
                    y = y,
                    z = z,
                    cov = arrayOf(
                        doubleArrayOf(c[0], c[1], c[2]),
                        doubleArrayOf(c[1], c[3], c[4]),
                        doubleArrayOf(c[2], c[4], c[5]),
                    ),
                    mode = f[11].trim(),
                )
            }.toList()
        }

        /** Reads back the photo stamps written by [recordPhoto]. */
        fun readStamps(file: File): List<PhotoStamp> = file.useLines { lines ->
            lines.mapNotNull { line ->
                val name = FILE_FIELD.find(line)?.groupValues?.get(1)
                val mid = MID_FIELD.find(line)?.groupValues?.get(1)?.toLongOrNull()
                if (name == null || mid == null) null else PhotoStamp(name, mid)
            }.toList()
        }

        /**
         * Writes a geotag table for a session that never reached [finish], using its live path
         * instead of a smoothed one. Returns `(positioned, total)`, or null when there is
         * nothing to rescue or the session already has a table.
         */
        fun recoverSession(dir: File): Pair<Int, Int>? {
            val photos = File(dir, "photos.jsonl")
            val path = File(dir, "path_live.csv")
            if (!photos.isFile || !path.isFile) return null
            if (File(dir, "photos_reference.csv").isFile) return null
            if (File(dir, RECOVERED_REFERENCE).isFile) return null
            val stamps = readStamps(photos)
            if (stamps.isEmpty()) return null
            val pts = readPath(path)
            var positioned = 0
            File(dir, RECOVERED_REFERENCE).bufferedWriter().use { w ->
                w.write(REFERENCE_HEADER)
                for (s in stamps) {
                    val p = PhotoGeotagger.positionAt(pts, s.midExposureNanos)
                    if (p != null) positioned++
                    w.write(referenceLine(s.fileName, p))
                }
            }
            return positioned to stamps.size
        }

        fun floats(values: FloatArray?): JSONArray? =
            values?.let { v -> JSONArray().apply { v.forEach { put(it.toDouble()) } } }

        private const val GNSS_LOGGER_HEADER =
            "# Header Description:\n# Version: v3.0.0.1 Platform: Android\n#\n" +
                "# Raw,utcTimeMillis,TimeNanos,LeapSecond,TimeUncertaintyNanos,FullBiasNanos,BiasNanos," +
                "BiasUncertaintyNanos,DriftNanosPerSecond,DriftUncertaintyNanosPerSecond," +
                "HardwareClockDiscontinuityCount,Svid,TimeOffsetNanos,State,ReceivedSvTimeNanos," +
                "ReceivedSvTimeUncertaintyNanos,Cn0DbHz,PseudorangeRateMetersPerSecond," +
                "PseudorangeRateUncertaintyMetersPerSecond,AccumulatedDeltaRangeState," +
                "AccumulatedDeltaRangeMeters,AccumulatedDeltaRangeUncertaintyMeters,CarrierFrequencyHz," +
                "CarrierCycles,CarrierPhase,CarrierPhaseUncertainty,MultipathIndicator,SnrInDb," +
                "ConstellationType,AgcDb,BasebandCn0DbHz,FullInterSignalBiasNanos," +
                "FullInterSignalBiasUncertaintyNanos,SatelliteInterSignalBiasNanos," +
                "SatelliteInterSignalBiasUncertaintyNanos,CodeType,ChipsetElapsedRealtimeNanos\n#\n"
    }
}
