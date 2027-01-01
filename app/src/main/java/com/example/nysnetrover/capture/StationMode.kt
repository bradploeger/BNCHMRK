package com.example.nysnetrover.capture

import com.example.nysnetrover.gnss.PositionEstimate
import org.json.JSONObject
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * One tripod occupation: the camera stands still long enough for the filter to converge, and
 * every photo taken from that stop shares the single converged fix.
 *
 * Walking samples a kinematic path, so each photo inherits whatever that second of GNSS happened
 * to give; over the first 448-photo walk that was metre-level wander, which is why model scale
 * came out to only +/-7%. Standing still lets the engine run in STATIC dynamics, where its RTS
 * smoother combines the converged span by Huber-weighted consensus instead of trusting one epoch.
 */
data class StationFix(
    val name: String,
    val startedAtNanos: Long,
    val endedAtNanos: Long,
    val epochs: Int,
    val position: PhotoPosition,
    /** Observed scatter of the occupation about its own mean, per axis (m). */
    val scatterEastM: Double,
    val scatterNorthM: Double,
    val scatterUpM: Double,
) {
    fun toJson(): JSONObject = JSONObject().apply {
        put("name", name)
        put("startedAtNanos", startedAtNanos)
        put("endedAtNanos", endedAtNanos)
        put("occupationSec", (endedAtNanos - startedAtNanos) / 1e9)
        put("epochs", epochs)
        put("latitude", position.latitudeDeg)
        put("longitude", position.longitudeDeg)
        put("ellipsoidalHeightM", position.ellipsoidalHeightM)
        put("sigmaEastM", position.sigmaEastM)
        put("sigmaNorthM", position.sigmaNorthM)
        put("sigmaUpM", position.sigmaUpM)
        put("scatterEastM", scatterEastM)
        put("scatterNorthM", scatterNorthM)
        put("scatterUpM", scatterUpM)
        put("mode", position.mode)
    }
}

/**
 * Keeps the smoothed path across the filter resets that stations require.
 *
 * Resetting is what lets a station converge on its own instead of dragging the walk in behind
 * it, but it also empties the smoother's history, so whatever was smoothed before the reset is
 * gone. Each segment is therefore harvested before its reset and kept, rather than recomputed
 * from a history that no longer holds it.
 */
object TrajectoryAssembly {
    /** Appends [segment], keeping only epochs later than everything already held. */
    fun append(into: MutableList<TrajectoryPoint>, segment: List<TrajectoryPoint>) {
        val last = into.lastOrNull()?.elapsedRealtimeNanos ?: Long.MIN_VALUE
        segment.asSequence()
            .filter { it.elapsedRealtimeNanos > last }
            .sortedBy { it.elapsedRealtimeNanos }
            .forEach(into::add)
    }
}

object StationSolver {
    /** Seconds the tripod must stand still before the fix is taken. */
    const val OCCUPATION_SECONDS = 60

    /**
     * Ignores the first quarter of the occupation, which is the filter still pulling in. The
     * engine's own STATIC consensus does the same thing to its RTS history.
     */
    const val SETTLE_FRACTION = 0.25

    /**
     * Floor on what a single occupation may claim, whatever its internal scatter says.
     *
     * A tripod that holds still produces a tight cluster, but a tight cluster is precision, not
     * accuracy: the 114 Queens samples sat a typical 1.36 m from their own consensus while
     * reporting sigmas about 3.4x smaller. Standing still removes the walking error, not the
     * multipath and atmosphere that caused that gap, so a station is allowed to claim roughly a
     * third of the walking floor and no better. Revisit when the official mark coordinates land
     * and absolute accuracy can finally be measured instead of guessed.
     */
    const val MIN_SIGMA_HORIZONTAL_M = 0.30
    const val MIN_SIGMA_UP_M = 0.55

    /**
     * Builds the fix for one occupation.
     *
     * Sigma comes from how much the occupation actually moved about its own mean, not from the
     * filter's formal covariance: 114 static samples over six Queens marks showed the formal
     * value optimistic by about 3.4x, and scatter measured in place needs no such correction.
     *
     * The window must be live, forward-filtered epochs. Fed the RTS-smoothed path instead, the
     * three Hunters Point stations reported scatter of 0.006 to 0.08 m while their live epochs
     * over the same minute moved 0.6 to 0.9 m, so every station fell back on the floors below and
     * a clean occupation claimed the same accuracy as one sitting in a multipath trap.
     * Returns null when too little of the occupation converged to mean anything.
     */
    fun solve(
        name: String,
        estimate: PositionEstimate?,
        window: List<TrajectoryPoint>,
        startedAtNanos: Long,
        endedAtNanos: Long,
    ): StationFix? {
        if (estimate == null) return null
        val height = estimate.altitudeEllipsoidalM ?: return null
        val settled = window.drop((window.size * SETTLE_FRACTION).toInt())
        if (settled.size < 8) return null

        val lat = Math.toRadians(estimate.latitudeDeg)
        val lon = Math.toRadians(estimate.longitudeDeg)
        val east = doubleArrayOf(-sin(lon), cos(lon), 0.0)
        val north = doubleArrayOf(-sin(lat) * cos(lon), -sin(lat) * sin(lon), cos(lat))
        val up = doubleArrayOf(cos(lat) * cos(lon), cos(lat) * sin(lon), sin(lat))

        val mx = settled.sumOf { it.x } / settled.size
        val my = settled.sumOf { it.y } / settled.size
        val mz = settled.sumOf { it.z } / settled.size
        fun scatter(axis: DoubleArray): Double {
            val s = settled.sumOf { p ->
                val d = (p.x - mx) * axis[0] + (p.y - my) * axis[1] + (p.z - mz) * axis[2]
                d * d
            }
            return sqrt(s / (settled.size - 1))
        }

        val sE = scatter(east)
        val sN = scatter(north)
        val sU = scatter(up)
        val formal = (estimate.horizontalAccuracyM ?: 0f).toDouble()
        return StationFix(
            name = name,
            startedAtNanos = startedAtNanos,
            endedAtNanos = endedAtNanos,
            epochs = settled.size,
            position = PhotoPosition(
                latitudeDeg = estimate.latitudeDeg,
                longitudeDeg = estimate.longitudeDeg,
                ellipsoidalHeightM = height,
                sigmaEastM = max(max(sE, formal), MIN_SIGMA_HORIZONTAL_M),
                sigmaNorthM = max(max(sN, formal), MIN_SIGMA_HORIZONTAL_M),
                sigmaUpM = max(max(sU, formal), MIN_SIGMA_UP_M),
                mode = "STATION/" + estimate.state.name,
                nearestEpochSec = 0.0,
            ),
            scatterEastM = sE,
            scatterNorthM = sN,
            scatterUpM = sU,
        )
    }
}
