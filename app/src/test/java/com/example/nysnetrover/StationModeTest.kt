package com.example.nysnetrover

import com.example.nysnetrover.capture.StationSolver
import com.example.nysnetrover.capture.TrajectoryAssembly
import com.example.nysnetrover.capture.TrajectoryPoint
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.SolutionState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

/** Hunters Point, where the stations on the map are. */
private const val LAT = 40.7447
private const val LON = -73.9485
private const val H = 20.0

class StationModeTest {

    private val centre = GeodeticErrorCalculator.geodeticToEcef(LAT, LON, H)
    private val la = Math.toRadians(LAT)
    private val lo = Math.toRadians(LON)
    private val east = doubleArrayOf(-sin(lo), cos(lo), 0.0)
    private val north = doubleArrayOf(-sin(la) * cos(lo), -sin(la) * sin(lo), cos(la))
    private val up = doubleArrayOf(cos(la) * cos(lo), cos(la) * sin(lo), sin(la))

    private fun point(i: Int, e: Double, n: Double, u: Double) = TrajectoryPoint(
        elapsedRealtimeNanos = i * 1_000_000_000L,
        timestampMs = 1_700_000_000_000L + i * 1000L,
        x = centre.x + e * east[0] + n * north[0] + u * up[0],
        y = centre.y + e * east[1] + n * north[1] + u * up[1],
        z = centre.z + e * east[2] + n * north[2] + u * up[2],
        cov = arrayOf(
            doubleArrayOf(0.01, 0.0, 0.0),
            doubleArrayOf(0.0, 0.01, 0.0),
            doubleArrayOf(0.0, 0.0, 0.04),
        ),
        mode = "FLOAT_RTK",
    )

    private val estimate = PositionEstimate(
        state = SolutionState.SOLUTION_AVAILABLE,
        timestampMs = 1_700_000_060_000L,
        latitudeDeg = LAT,
        longitudeDeg = LON,
        altitudeEllipsoidalM = H,
        horizontalAccuracyM = 0.05f,
        note = "test",
        frame = PositionFrame.NAD83_2011,
    )

    /** Alternating offsets of +/-d about the mean give a sample standard deviation of d. */
    private fun occupation(n: Int, d: Double, dUp: Double) = (0 until n).map {
        val s = if (it % 2 == 0) d else -d
        point(it, s, -s, if (it % 2 == 0) dUp else -dUp)
    }

    @Test
    fun sigmaComesFromHowMuchTheTripodActuallyMoved() {
        val fix = StationSolver.solve(
            "S1", estimate, occupation(60, 0.10, 0.25), 0L, 60_000_000_000L,
        )!!
        assertEquals("S1", fix.name)
        assertEquals(0.10, fix.scatterEastM, 0.005)
        assertEquals(0.10, fix.scatterNorthM, 0.005)
        assertEquals(0.25, fix.scatterUpM, 0.01)
        // Scatter this tight is precision, not accuracy, so the floor governs what is claimed.
        assertEquals(StationSolver.MIN_SIGMA_HORIZONTAL_M, fix.position.sigmaEastM, 1e-9)
        assertEquals(StationSolver.MIN_SIGMA_UP_M, fix.position.sigmaUpM, 1e-9)
        assertEquals(LAT, fix.position.latitudeDeg, 1e-12)
        assertEquals("STATION/SOLUTION_AVAILABLE", fix.position.mode)
        assertEquals(45, fix.epochs)
    }

    @Test
    fun theFilterPullingInAtTheStartIsNotCountedAgainstTheFix() {
        val settling = (0 until 15).map { point(it, 4.0, -3.0, 6.0) }
        val settled = (15 until 60).map {
            val s = if (it % 2 == 0) 0.08 else -0.08
            point(it, s, s, 0.0)
        }
        val fix = StationSolver.solve("S2", estimate, settling + settled, 0L, 60_000_000_000L)!!
        assertEquals("the first quarter must be dropped", 45, fix.epochs)
        assertEquals(0.08, fix.scatterEastM, 0.005)
        assertTrue("a 4 m lead-in must not leak into scatter", fix.scatterNorthM < 0.2)
        assertTrue("a 4 m lead-in must not drag the fix", fix.scatterUpM < 0.2)
    }

    @Test
    fun anOccupationTooShortToMeanAnythingIsRefused() {
        assertNull(StationSolver.solve("S3", estimate, occupation(8, 0.1, 0.1), 0L, 8_000_000_000L))
        assertNull(StationSolver.solve("S4", estimate, emptyList(), 0L, 0L))
        assertNull(StationSolver.solve("S5", null, occupation(60, 0.1, 0.1), 0L, 60_000_000_000L))
    }

    @Test
    fun realLiveScatterGovernsOnceItClearsTheFloor() {
        // What the live epochs did at Hunters Point: most of a metre of wander across a minute.
        // Given the RTS-smoothed path instead, scatter collapses to millimetres, every station
        // falls back on the floor, and a clean occupation becomes indistinguishable from one in
        // a multipath trap. S2 held 60 of 60 float epochs; S1 and S2 disagreed by 15 m.
        val noisy = StationSolver.solve(
            "S6", estimate, occupation(60, 0.70, 0.90), 0L, 60_000_000_000L,
        )!!
        assertEquals(0.70, noisy.scatterEastM, 0.02)
        assertEquals(0.70, noisy.position.sigmaEastM, 0.02)
        assertEquals(0.90, noisy.position.sigmaUpM, 0.02)

        val clean = StationSolver.solve(
            "S7", estimate, occupation(60, 0.04, 0.06), 0L, 60_000_000_000L,
        )!!
        assertTrue(
            "a quiet stop and a noisy one must not report the same accuracy",
            noisy.position.sigmaEastM > clean.position.sigmaEastM * 2,
        )
    }

    @Test
    fun segmentsFromEitherSideOfAResetJoinIntoOnePath() {
        val held = ArrayList<TrajectoryPoint>()
        TrajectoryAssembly.append(held, (0 until 20).map { point(it, 0.0, 0.0, 0.0) })
        // The smoother is reset here, so the next segment starts its history over.
        TrajectoryAssembly.append(held, (20 until 50).map { point(it, 0.0, 0.0, 0.0) })
        assertEquals(50, held.size)
        assertTrue(
            "the joined path must stay in time order",
            held.zipWithNext().all { (a, b) -> a.elapsedRealtimeNanos < b.elapsedRealtimeNanos },
        )
    }

    @Test
    fun aReSmoothedSegmentDoesNotDuplicateEpochsAlreadyHeld() {
        val held = ArrayList<TrajectoryPoint>()
        TrajectoryAssembly.append(held, (0 until 30).map { point(it, 0.0, 0.0, 0.0) })
        // Harvesting twice without a reset in between must add nothing the second time.
        TrajectoryAssembly.append(held, (0 until 30).map { point(it, 9.0, 9.0, 9.0) })
        assertEquals(30, held.size)
        TrajectoryAssembly.append(held, (25 until 40).map { point(it, 0.0, 0.0, 0.0) })
        assertEquals("only the genuinely newer epochs join", 40, held.size)
    }

    @Test
    fun aStationThatScattersWidelySaysSo() {
        val fix = StationSolver.solve(
            "S6", estimate, occupation(60, 1.40, 2.00), 0L, 60_000_000_000L,
        )!!
        // 2%: an odd-length alternating sequence biases the sample sd slightly above d.
        assertEquals(1.40, fix.position.sigmaEastM, 1.40 * 0.02)
        assertEquals(2.00, fix.position.sigmaUpM, 2.00 * 0.02)
    }
}
