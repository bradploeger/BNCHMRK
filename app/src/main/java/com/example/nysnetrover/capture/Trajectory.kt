package com.example.nysnetrover.capture

import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * One antenna position on the capture path, in `NAD 83(2011)` ECEF meters, on the same
 * `elapsedRealtimeNanos` clock the camera uses.
 *
 * @property cov 3x3 ECEF position covariance as reported by the EKF (m^2, NOT inflated).
 */
class TrajectoryPoint(
    val elapsedRealtimeNanos: Long,
    val timestampMs: Long,
    val x: Double,
    val y: Double,
    val z: Double,
    val cov: Array<DoubleArray>,
    val mode: String,
)

/** Antenna position resolved at one photo's mid-exposure instant. */
data class PhotoPosition(
    val latitudeDeg: Double,
    val longitudeDeg: Double,
    val ellipsoidalHeightM: Double,
    /** Per-axis 1-sigma after [CaptureUncertainty] inflation (m). */
    val sigmaEastM: Double,
    val sigmaNorthM: Double,
    val sigmaUpM: Double,
    val mode: String,
    /** Distance in time to the nearest bracketing GNSS epoch (s). */
    val nearestEpochSec: Double,
)

/**
 * Converts the EKF's formal sigma into one that matches observed repeatability.
 *
 * Basis: 114 one-minute static samples at six Queens marks, each visited three times on
 * 2026-12-29/30. Horizontal distance from the three-visit consensus averaged 3.4x the reported
 * sigma (RMS), and visit averages scattered 1.3 m horizontally and 1.6 m vertically. This is
 * repeatability only. Revisit once official mark coordinates are available.
 */
object CaptureUncertainty {
    const val SIGMA_INFLATION = 3.5

    /** Per-axis floors. 1.3 m of 2D scatter is about 0.9 m on each horizontal axis. */
    const val MIN_SIGMA_HORIZONTAL_AXIS_M = 0.9
    const val MIN_SIGMA_UP_M = 1.6

    fun horizontalAxis(formalSigmaM: Double): Double =
        max(formalSigmaM * SIGMA_INFLATION, MIN_SIGMA_HORIZONTAL_AXIS_M)

    fun up(formalSigmaM: Double): Double = max(formalSigmaM * SIGMA_INFLATION, MIN_SIGMA_UP_M)
}

object PhotoGeotagger {
    /** GNSS runs at 1 Hz. Allow one missed epoch, but never bridge a longer outage. */
    const val MAX_BRACKET_GAP_NANOS = 2_500_000_000L

    /**
     * Linearly interpolates the antenna path at [timeNanos]. Returns null instead of extrapolating
     * when the photo is outside the path or falls inside a GNSS outage.
     *
     * @param path points sorted by increasing [TrajectoryPoint.elapsedRealtimeNanos].
     */
    fun positionAt(path: List<TrajectoryPoint>, timeNanos: Long): PhotoPosition? {
        if (path.isEmpty()) return null
        val found = path.binarySearch { it.elapsedRealtimeNanos.compareTo(timeNanos) }
        if (found >= 0) return resolve(path[found], path[found], 0.0, 0.0)

        val after = -found - 1
        if (after == 0 || after == path.size) return null
        val a = path[after - 1]
        val b = path[after]
        val gap = b.elapsedRealtimeNanos - a.elapsedRealtimeNanos
        if (gap > MAX_BRACKET_GAP_NANOS) return null

        val f = (timeNanos - a.elapsedRealtimeNanos).toDouble() / gap
        val nearest = minOf(timeNanos - a.elapsedRealtimeNanos, b.elapsedRealtimeNanos - timeNanos)
        return resolve(a, b, f, nearest * 1e-9)
    }

    private fun resolve(a: TrajectoryPoint, b: TrajectoryPoint, f: Double, nearestSec: Double): PhotoPosition {
        fun mix(p: Double, q: Double) = p + (q - p) * f
        val ecef = GeodeticErrorCalculator.Ecef(mix(a.x, b.x), mix(a.y, b.y), mix(a.z, b.z))
        val (latDeg, lonDeg, height) = GeodeticErrorCalculator.ecefToGeodetic(ecef)
        val cov = Array(3) { r -> DoubleArray(3) { c -> mix(a.cov[r][c], b.cov[r][c]) } }

        val lat = Math.toRadians(latDeg)
        val lon = Math.toRadians(lonDeg)
        val east = doubleArrayOf(-sin(lon), cos(lon), 0.0)
        val north = doubleArrayOf(-sin(lat) * cos(lon), -sin(lat) * sin(lon), cos(lat))
        val up = doubleArrayOf(cos(lat) * cos(lon), cos(lat) * sin(lon), sin(lat))
        fun sigma(v: DoubleArray): Double {
            var variance = 0.0
            for (i in 0..2) for (j in 0..2) variance += v[i] * cov[i][j] * v[j]
            return sqrt(variance.coerceAtLeast(0.0))
        }
        return PhotoPosition(
            latitudeDeg = latDeg,
            longitudeDeg = lonDeg,
            ellipsoidalHeightM = height,
            sigmaEastM = CaptureUncertainty.horizontalAxis(sigma(east)),
            sigmaNorthM = CaptureUncertainty.horizontalAxis(sigma(north)),
            sigmaUpM = CaptureUncertainty.up(sigma(up)),
            mode = if (a.mode == b.mode) a.mode else "${a.mode}/${b.mode}",
            nearestEpochSec = nearestSec,
        )
    }
}
