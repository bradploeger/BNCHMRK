package com.example.nysnetrover

import com.example.nysnetrover.engine.FloatRtkPositioningEngine
import com.example.nysnetrover.engine.MultipathModel
import com.example.nysnetrover.engine.RtkDynamicsMode
import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.EphemerisStore
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.GnssBand
import com.example.nysnetrover.gnss.RoverEpochObservations
import com.example.nysnetrover.gnss.RoverSignalObservation
import com.example.nysnetrover.gnss.SPEED_OF_LIGHT_MPS
import com.example.nysnetrover.gnss.SatelliteKey
import com.example.nysnetrover.ntrip.BaseEpochObservations
import com.example.nysnetrover.ntrip.BaseSignalObservation
import com.example.nysnetrover.ntrip.BaseStationPosition
import com.example.nysnetrover.ntrip.DecodedRtcmMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * A Pixel 9's carrier runs on a free clock that parts from its code clock by about 770 m a second
 * (measured on the 2026-12-31 logs). These drive the engine with that drift and with satellites
 * that slip or rise part way through, which is when it used to lose carrier phase for good.
 */
class CarrierClockTest {
    private val orbits = listOf(
        Triple(1, -74.0, 35.0), Triple(3, -115.0, 60.0), Triple(8, -30.0, 30.0), Triple(14, -85.0, 85.0), Triple(21, -135.0, 120.0),
    )

    /** Runs 60 s over a fixed point and returns the engine and its horizontal error (m). */
    private fun run(model: MultipathModel, align: Boolean, driftMps: Double, vote: Boolean = false, seed: Long = 7): Pair<FloatRtkPositioningEngine, Double> {
        val base = GeodeticErrorCalculator.geodeticToEcef(40.7484, -73.9857, 10.0)
        val truth = Triple(40.7484 + 20.0 / 111_050.0, -73.9857 - 15.0 / 84_500.0, 11.5)
        val rover = GeodeticErrorCalculator.geodeticToEcef(truth.first, truth.second, truth.third)
        val t0 = 100_000.0
        val sats = orbits.map { createVisibleOrbit(Constellation.GPS, it.first, t0, it.second, it.third, 55.0) } +
            listOf(2 to (-60.0 to 45.0), 7 to (-100.0 to 70.0))
                .map { createVisibleOrbit(Constellation.GALILEO, it.first, t0, it.second.first, it.second.second, 56.0) }
        val store = EphemerisStore().apply { putAll(sats) }
        val engine = FloatRtkPositioningEngine(store, RtkDynamicsMode.STATIC, model, align, vote)
        engine.onRtcmMessage(DecodedRtcmMessage.StationArp(BaseStationPosition(1, base.x, base.y, base.z)))
        val rng = Random(seed)
        var error = Double.NaN
        for (k in 0 until 60) {
            val t = t0 + k
            val nowMs = 1_798_500_000_000L + k * 1_000L
            val atBase = HashMap<Constellation, MutableList<BaseSignalObservation>>()
            val atRover = ArrayList<RoverSignalObservation>()
            for ((i, eph) in sats.withIndex()) {
                fun measure(x: Double, y: Double, z: Double): Double {
                    val first = eph.computeSatelliteState(t - 0.075, 0.075)
                    val flight = dist(first.ecefX, first.ecefY, first.ecefZ, x, y, z) / SPEED_OF_LIGHT_MPS
                    val s = eph.computeSatelliteState(t - flight, flight)
                    return dist(s.ecefX, s.ecefY, s.ecefZ, x, y, z) - s.clockBiasSec * SPEED_OF_LIGHT_MPS
                }
                val rangeB = measure(base.x, base.y, base.z)
                val rangeR = measure(rover.x, rover.y, rover.z)
                for (band in GnssBand.entries) {
                    atBase.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            eph.sat, band, 2, rangeB, rangeB / band.wavelengthM + 1_000 * i, 10, false, 45.0,
                        ),
                    )
                    if (i == 1 && k < 15) continue                  // rises late
                    val slipped = k >= 12 + 5 * i                    // every satellite slips once, in turn
                    val cycles = 5_000.0 * i + if (slipped) 37.0 else 0.0
                    atRover.add(
                        RoverSignalObservation(
                            sat = eph.sat, band = band,
                            pseudorangeM = rangeR + 80_000.0 + rng.nextGaussian() * 1.0,
                            pseudorangeUncertaintyM = 1.0,
                            carrierPhaseCycles = (rangeR + driftMps * k + rng.nextGaussian() * 0.005) / band.wavelengthM + cycles,
                            carrierPhaseUncertaintyCycles = 0.05,
                            cycleSlipOrReset = k == 12 + 5 * i,
                            cn0DbHz = 42.0, multipathIndicator = 0,
                        ),
                    )
                }
            }
            for ((c, list) in atBase) {
                engine.onRtcmMessage(DecodedRtcmMessage.MsmEpoch(BaseEpochObservations(1, c, t, false, nowMs, list)))
            }
            val est = engine.onRoverEpoch(RoverEpochObservations(nowMs, 2451, t, atRover), null) ?: continue
            val (e, n, _) = GeodeticErrorCalculator.enuDeltaMeters(
                truth.first, truth.second, truth.third, est.latitudeDeg, est.longitudeDeg, est.altitudeEllipsoidalM!!,
            )
            error = hypot(e, n)
        }
        return engine to error
    }

    @Test
    fun driftingCarrierKeepsItsPhaseOnceAligned() {
        for (model in MultipathModel.entries) {
            val (engine, error) = run(model, align = true, driftMps = -770.0)
            assertEquals("$model", "FLOAT_RTK", engine.diagnostics.mode)
            assertTrue("$model kept ${engine.diagnostics.ddPhasePairs} pairs", engine.diagnostics.ddPhasePairs >= 8)
            // As good as the same minute with no drift at all: what's left is this sky's code noise
            val (_, ideal) = run(model, align = false, driftMps = 0.0)
            assertEquals("$model", ideal, error, 0.5)
        }
    }

    @Test
    fun votingKeepsTheFixWhenEverySatelliteIsHonest() {
        val (engine, _) = run(MultipathModel.HAND_SET, align = true, driftMps = -770.0, vote = true)
        assertEquals("FLOAT_RTK", engine.diagnostics.mode)
        assertEquals(0, engine.diagnostics.outvotedSats)
        // Seven badly spread satellites leave a lot to luck, so judge it over many runs
        fun typical(vote: Boolean) = sqrt(
            (1L..40L).map { run(MultipathModel.HAND_SET, align = true, driftMps = -770.0, vote = vote, seed = it).second }
                .sumOf { it * it } / 40,
        )
        val voted = typical(true)
        val bestFit = typical(false)
        assertTrue("vote $voted m, best fit $bestFit m", voted < 0.5 * bestFit)
    }

    @Test
    fun withoutAlignmentTheDriftCostsThePhase() {
        val (engine, _) = run(MultipathModel.HAND_SET, align = false, driftMps = -770.0)
        assertEquals("DGNSS_CODE", engine.diagnostics.mode)
    }

    @Test
    fun alignmentDoesNoHarmWithoutDrift() {
        val (engine, error) = run(MultipathModel.HAND_SET, align = true, driftMps = 0.0)
        assertEquals("FLOAT_RTK", engine.diagnostics.mode)
        assertEquals(run(MultipathModel.HAND_SET, align = false, driftMps = 0.0).second, error, 0.5)
    }

    private fun createVisibleOrbit(
        constellation: Constellation,
        svid: Int,
        toe: Double,
        omega0Deg: Double,
        m0Deg: Double,
        incDeg: Double,
    ): BroadcastEphemeris {
        // Choose omega0 so that at t = toe, omegaK = omega0 - OMEGA_E * toe places the orbital plane over NYC
        val omegaEarth = 7.2921151467e-5
        val targetOmegaK = Math.toRadians(omega0Deg)
        val omega0 = targetOmegaK + omegaEarth * toe
        return BroadcastEphemeris(
            sat = SatelliteKey(constellation, svid),
            week = 2451,
            toe = toe,
            toc = toe,
            iode = 1,
            iodc = 1,
            health = 0,
            uraIndex = 2,
            sqrtA = if (constellation == Constellation.GALILEO) 5440.6 else 5153.7,
            e = 0.002,
            i0 = Math.toRadians(incDeg),
            omega0 = omega0,
            omega = 0.0,
            m0 = Math.toRadians(m0Deg),
            deltaN = 4.5e-9,
            omegaDot = -8.0e-9,
            iDot = 0.0,
            cuc = 0.0,
            cus = 0.0,
            crc = 0.0,
            crs = 0.0,
            cic = 0.0,
            cis = 0.0,
            af0 = 1.2e-4,
            af1 = -5.0e-12,
            af2 = 0.0,
            tgd = 0.0,
        )
    }

    private fun dist(x1: Double, y1: Double, z1: Double, x2: Double, y2: Double, z2: Double): Double {
        val dx = x1 - x2
        val dy = y1 - y2
        val dz = z1 - z2
        return sqrt(dx * dx + dy * dy + dz * dz)
    }
}
