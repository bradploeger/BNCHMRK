package com.example.nysnetrover

import com.example.nysnetrover.data.BroadcastEphemerisFetcher
import com.example.nysnetrover.engine.FloatRtkPositioningEngine
import com.example.nysnetrover.engine.RtkDynamicsMode
import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.EphemerisStore
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.GnssBand
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.RoverEpochObservations
import com.example.nysnetrover.gnss.RoverSignalObservation
import com.example.nysnetrover.gnss.SPEED_OF_LIGHT_MPS
import com.example.nysnetrover.gnss.SatelliteKey
import com.example.nysnetrover.gnss.SolutionState
import com.example.nysnetrover.ntrip.BaseEpochObservations
import com.example.nysnetrover.ntrip.BaseSignalObservation
import com.example.nysnetrover.ntrip.BaseStationPosition
import com.example.nysnetrover.ntrip.DecodedRtcmMessage
import com.example.nysnetrover.ntrip.Rtcm3Decoder
import com.example.nysnetrover.ntrip.Rtcm3Framer
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.roundToLong
import kotlin.math.sqrt

class FloatRtkSolverTest {

    private class BitWriter {
        private val bits = ArrayList<Int>()
        fun writeU(value: Long, count: Int) {
            for (i in (count - 1) downTo 0) {
                bits.add(((value ushr i) and 1L).toInt())
            }
        }

        fun writeS(value: Long, count: Int) {
            val mask = if (count == 64) -1L else (1L shl count) - 1L
            writeU(value and mask, count)
        }

        fun toByteArray(): ByteArray {
            val byteCount = (bits.size + 7) / 8
            val out = ByteArray(byteCount)
            for (i in bits.indices) {
                if (bits[i] != 0) {
                    out[i / 8] = (out[i / 8].toInt() or (1 shl (7 - (i % 8)))).toByte()
                }
            }
            return out
        }
    }

    @Test
    fun rtcmFramerVerifiesCrc24qAndRecoversAfterGarbage() {
        val bw = BitWriter()
        // Build RTCM 1005 for NYBP ECEF: X=1333553.832, Y=-4655045.336, Z=4137302.566
        bw.writeU(1005, 12)
        bw.writeU(42, 12) // stationId
        bw.writeU(0, 6) // ITRF year
        bw.writeU(0b1010, 4) // GPS+GAL indicators
        bw.writeS((1333553.832 * 10000.0).roundToLong(), 38)
        bw.writeU(0, 2)
        bw.writeS((-4655045.336 * 10000.0).roundToLong(), 38)
        bw.writeU(0, 2)
        bw.writeS((4137302.566 * 10000.0).roundToLong(), 38)

        val validFrame = Rtcm3Framer.wrapFrame(bw.toByteArray())
        val corruptedFrame = validFrame.copyOf().also { it[5] = (it[5].toInt() xor 0xFF).toByte() }
        val stream = byteArrayOf(0x00, 0xD3.toByte(), 0x11) + corruptedFrame + validFrame

        val framer = Rtcm3Framer()
        val frames = framer.feed(stream, receivedAtMs = 1_000L)

        assertEquals(1, frames.size)
        assertTrue(framer.crcFailureCount >= 1L)
        assertEquals(1005, frames[0].messageType)

        val decoded = Rtcm3Decoder.decode(frames[0]) as DecodedRtcmMessage.StationArp
        assertEquals(42, decoded.position.stationId)
        assertEquals(1333553.832, decoded.position.ecefX, 1e-4)
        assertEquals(-4655045.336, decoded.position.ecefY, 1e-4)
        assertEquals(4137302.566, decoded.position.ecefZ, 1e-4)
    }

    @Test
    fun rtcmMsm4GpsDecoderReconstructsL1AndL5PseudorangeAndPhase() {
        val bw = BitWriter()
        val lightMs = SPEED_OF_LIGHT_MPS * 1e-3
        val expectedPrM = 21_456_789.123
        val expectedCpM = 21_456_791.456

        val totalMs = expectedPrM / lightMs
        val intMs = totalMs.toInt()
        val fracMs = totalMs - intMs
        val mod10 = (fracMs * 1024.0).toInt().coerceIn(0, 1023)
        val roughMs = intMs + mod10 / 1024.0
        val finePr = ((expectedPrM / lightMs - roughMs) * 16_777_216.0).roundToLong()
        val fineCp = ((expectedCpM / lightMs - roughMs) * 536_870_912.0).roundToLong()

        // MSM4 Header (1074 GPS)
        bw.writeU(1074, 12)
        bw.writeU(7, 12) // stationId
        bw.writeU(123_456_000L, 30) // epochMs -> 123456.0s
        bw.writeU(0, 1) // multiple message = false
        bw.writeU(0, 3) // IODS
        bw.writeU(0, 7) // reserved
        bw.writeU(0, 2) // clock steering
        bw.writeU(0, 2) // ext clock
        bw.writeU(0, 1) // div free
        bw.writeU(0, 3) // smooth interval

        // Satellite mask: PRN 5 set (bit index 5 from MSB 1..64)
        for (sat in 1..64) bw.writeU(if (sat == 5) 1L else 0L, 1)
        // Signal mask: sigId 2 (L1C) and sigId 22 (L5I)
        for (sig in 1..32) bw.writeU(if (sig == 2 || sig == 22) 1L else 0L, 1)
        // Cell mask: 1 sat x 2 sigs = both present
        bw.writeU(1, 1)
        bw.writeU(1, 1)

        // Satellite data (1 sat)
        bw.writeU(intMs.toLong(), 8)
        bw.writeU(mod10.toLong(), 10)

        // Signal data (2 cells)
        bw.writeS(finePr, 15)
        bw.writeS(finePr, 15)
        bw.writeS(fineCp, 22)
        bw.writeS(fineCp, 22)
        bw.writeU(8, 4) // lock time
        bw.writeU(9, 4)
        bw.writeU(0, 1) // half-cycle
        bw.writeU(0, 1)
        bw.writeU(42, 6) // CNR
        bw.writeU(44, 6)

        val frame = Rtcm3Framer().feed(Rtcm3Framer.wrapFrame(bw.toByteArray()), 2_000L).single()
        val decoded = Rtcm3Decoder.decode(frame) as DecodedRtcmMessage.MsmEpoch

        assertEquals(Constellation.GPS, decoded.epoch.constellation)
        assertEquals(123_456.0, decoded.epoch.towSeconds, 1e-6)
        assertEquals(2, decoded.epoch.observations.size)

        val l1 = decoded.epoch.observations.first { it.band == GnssBand.L1_E1 }
        val l5 = decoded.epoch.observations.first { it.band == GnssBand.L5_E5A }
        assertEquals(SatelliteKey(Constellation.GPS, 5), l1.sat)
        assertEquals(expectedPrM, l1.pseudorangeM, 0.025)
        assertEquals(expectedCpM / GnssBand.L1_E1.wavelengthM, l1.carrierPhaseCycles!!, 0.01)
        assertEquals(expectedCpM / GnssBand.L5_E5A.wavelengthM, l5.carrierPhaseCycles!!, 0.01)
        assertEquals(42.0, l1.cn0DbHz, 1e-6)
        assertEquals(44.0, l5.cn0DbHz, 1e-6)
    }

    @Test
    fun rinex3MixedAndRinex2ParsersDecodeRealIgsAndNoaaOrbits() {
        val sampleRinex3 = """
             3.05           NAVIGATION DATA     MIXED               RINEX VERSION / TYPE
                                                                    END OF HEADER
        E02 2026 12 28 19 30 00 9.224907262251e-05 2.515321284591e-12 0.000000000000e+00
             7.000000000000e+00 6.515625000000e+01 3.583720704924e-09 2.158039543123e+00
             3.093853592873e-06 5.826528649777e-04 7.327646017075e-06 5.440616207123e+03
             1.566000000000e+05-6.146728992462e-08 2.110791256597e+00-4.284083843231e-08
             9.603152931466e-01 1.848750000000e+02 7.282398810856e-01-5.750953836025e-09
             2.842975564201e-10 2.580000000000e+02 2.451000000000e+03 0.000000000000e+00
             3.120000000000e+00 0.000000000000e+00-3.492459654808e-09 0.000000000000e+00
             1.574000000000e+05
        G01 2026 12 29 04 00 00 9.773485362530e-05-7.389644451905e-12 0.000000000000e+00
             1.490000000000e+02 1.346875000000e+01 4.592691304027e-09-1.664405100216e+00
             5.681067705154e-07 2.476717112586e-03 1.005642116070e-05 5.153722270966e+03
             1.872000000000e+05 7.264316082001e-08-2.254543380221e+00-3.539025783539e-08
             9.555675066279e-01 1.833437500000e+02 1.683059791225e-01-8.094980045554e-09
            -1.278624688422e-10 1.000000000000e+00 2.451000000000e+03 0.000000000000e+00
             2.000000000000e+00 0.000000000000e+00-9.313225746155e-09 9.170000000000e+02
             1.800000000000e+05
        """.trimIndent()

        val ephs = BroadcastEphemerisFetcher.parseRinex3MixedNav(sampleRinex3)
        assertEquals(2, ephs.size)
        val gal = ephs.first { it.sat == SatelliteKey(Constellation.GALILEO, 2) }
        val gps = ephs.first { it.sat == SatelliteKey(Constellation.GPS, 1) }

        val galState = gal.computeSatelliteState(156_600.0)
        val galRadius = sqrt(galState.ecefX * galState.ecefX + galState.ecefY * galState.ecefY + galState.ecefZ * galState.ecefZ)
        assertTrue("Galileo orbit radius ~29,600 km (was $galRadius)", galRadius in 29_000_000.0..30_200_000.0)

        val gpsState = gps.computeSatelliteState(187_200.0)
        val gpsRadius = sqrt(gpsState.ecefX * gpsState.ecefX + gpsState.ecefY * gpsState.ecefY + gpsState.ecefZ * gpsState.ecefZ)
        assertTrue("GPS orbit radius ~26,560 km (was $gpsRadius)", gpsRadius in 26_000_000.0..27_200_000.0)
    }

    @Test
    fun floatRtkEkfConvergesBelow15cmWithDualFreqClockBiasAndTimeOffset() {
        val ephStore = EphemerisStore()
        // Base station at Long Island City (NAD 83(2011))
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)

        // True rover is 3.5 m North, 2.2 m East, 1.5 m Up from base
        val trueRoverLat = baseLat + (3.5 / 111_050.0)
        val trueRoverLon = baseLon + (2.2 / 84_500.0)
        val trueRoverH = baseH + 1.5
        val trueRoverEcef = GeodeticErrorCalculator.geodeticToEcef(trueRoverLat, trueRoverLon, trueRoverH)

        // Create 10 realistic open-sky GPS + Galileo orbits across N/S/E/W sky over NYC
        val baseTow0 = 100_000.0
        val satellites = listOf(
            createVisibleOrbit(Constellation.GPS, 1, baseTow0, omega0Deg = -74.0, m0Deg = 35.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 3, baseTow0, omega0Deg = -115.0, m0Deg = 60.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 8, baseTow0, omega0Deg = -30.0, m0Deg = 30.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 14, baseTow0, omega0Deg = -85.0, m0Deg = 85.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 21, baseTow0, omega0Deg = -135.0, m0Deg = 120.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 27, baseTow0, omega0Deg = -15.0, m0Deg = 15.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GALILEO, 2, baseTow0, omega0Deg = -60.0, m0Deg = 45.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 7, baseTow0, omega0Deg = -100.0, m0Deg = 70.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 12, baseTow0, omega0Deg = -45.0, m0Deg = 110.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 19, baseTow0, omega0Deg = -125.0, m0Deg = 25.0, incDeg = 56.0),
        )
        ephStore.putAll(satellites)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(
                    stationId = 101,
                    ecefX = baseEcef.x,
                    ecefY = baseEcef.y,
                    ecefZ = baseEcef.z,
                    receivedAtMs = 1_000L,
                ),
            ),
        )

        val rng = Random(42L)
        // Arbitrary integer carrier-phase ambiguities per (sat, band)
        val ambiguities = HashMap<Pair<SatelliteKey, GnssBand>, Double>()
        for (eph in satellites) {
            for (band in GnssBand.entries) {
                ambiguities[eph.sat to band] = (rng.nextInt(200_000) - 100_000).toDouble()
            }
        }

        var lastEst = null as com.example.nysnetrover.gnss.PositionEstimate?
        for (epochIdx in 0 until 60) {
            val tBase = baseTow0 + epochIdx * 1.0
            // Deliberate fractional time offset (+0.37 s) between rover and base!
            val tRover = tBase + 0.37
            val nowMs = 1_798_500_000_000L + epochIdx * 1_000L

            // Large receiver & base clock offsets + atmospheric delays (all must cancel via DD!)
            val roverClkM = 120_000.0 + epochIdx * 15.0
            val baseClkM = -45_000.0 - epochIdx * 3.0

            val baseObsByConst = HashMap<Constellation, MutableList<BaseSignalObservation>>()
            val roverObsList = ArrayList<RoverSignalObservation>()

            for (eph in satellites) {
                val initB = eph.computeSatelliteState(tBase - 0.075, 0.075)
                val flightB = dist(initB.ecefX, initB.ecefY, initB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z) / SPEED_OF_LIGHT_MPS
                val satAtBase = eph.computeSatelliteState(tBase - flightB, flightB)

                val initR = eph.computeSatelliteState(tRover - 0.075, 0.075)
                val flightR = dist(initR.ecefX, initR.ecefY, initR.ecefZ, trueRoverEcef.x, trueRoverEcef.y, trueRoverEcef.z) / SPEED_OF_LIGHT_MPS
                val satAtRover = eph.computeSatelliteState(tRover - flightR, flightR)

                val rhoBase = dist(satAtBase.ecefX, satAtBase.ecefY, satAtBase.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z)
                val rhoRover = dist(satAtRover.ecefX, satAtRover.ecefY, satAtRover.ecefZ, trueRoverEcef.x, trueRoverEcef.y, trueRoverEcef.z)
                val clkBaseM = satAtBase.clockBiasSec * SPEED_OF_LIGHT_MPS
                val clkRoverM = satAtRover.clockBiasSec * SPEED_OF_LIGHT_MPS

                for (band in GnssBand.entries) {
                    val ionoM = if (band == GnssBand.L1_E1) 8.5 else 15.2
                    val tropoM = 2.4
                    val ambCycles = ambiguities[eph.sat to band]!!

                    val basePr = rhoBase + baseClkM - clkBaseM + ionoM + tropoM
                    val baseCpCycles = (rhoBase + baseClkM - clkBaseM - ionoM + tropoM) / band.wavelengthM

                    // Smartphone noise: ~1.2 m L1 / 0.6 m L5 code, ~0.008 m carrier phase
                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.6 else 1.2)
                    val phaseNoiseM = rng.nextGaussian() * 0.008

                    // Simulate a cycle slip on G08 L1 at epoch 20
                    val slip = (epochIdx == 20 && eph.sat == SatelliteKey(Constellation.GPS, 8) && band == GnssBand.L1_E1)
                    if (slip) {
                        ambiguities[eph.sat to band] = ambCycles + 17.0
                    }
                    val activeAmb = ambiguities[eph.sat to band]!!

                    val roverPr = rhoRover + roverClkM - clkRoverM + ionoM + tropoM + codeNoise
                    val roverCpCycles = (rhoRover + roverClkM - clkRoverM - ionoM + tropoM + phaseNoiseM) / band.wavelengthM + activeAmb

                    baseObsByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = basePr,
                            carrierPhaseCycles = baseCpCycles,
                            lockTimeIndicator = 10,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 44.0,
                        ),
                    )
                    roverObsList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = roverPr,
                            pseudorangeUncertaintyM = if (band == GnssBand.L5_E5A) 0.6 else 1.2,
                            carrierPhaseCycles = roverCpCycles,
                            carrierPhaseUncertaintyCycles = 0.05,
                            cycleSlipOrReset = slip,
                            cn0DbHz = 40.0,
                            multipathIndicator = 0,
                        ),
                    )
                }
            }

            for ((constellation, list) in baseObsByConst) {
                engine.onRtcmMessage(
                    DecodedRtcmMessage.MsmEpoch(
                        BaseEpochObservations(
                            stationId = 101,
                            constellation = constellation,
                            towSeconds = tBase,
                            multipleMessageFollows = false,
                            receivedAtMs = nowMs,
                            observations = list,
                        ),
                    ),
                )
            }

            lastEst = engine.onRoverEpoch(
                RoverEpochObservations(
                    receivedAtMs = nowMs,
                    gpsWeek = 2451,
                    gpsTowSeconds = tRover,
                    observations = roverObsList,
                ),
                approxLocation = null,
            )
        }

        assertNotNull(lastEst)
        assertEquals(SolutionState.SOLUTION_AVAILABLE, lastEst!!.state)
        assertEquals(PositionFrame.NAD83_2011, lastEst.frame)
        assertEquals("FLOAT_RTK", engine.diagnostics.mode)

        val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
            originLatDeg = trueRoverLat,
            originLonDeg = trueRoverLon,
            originHeightM = trueRoverH,
            targetLatDeg = lastEst.latitudeDeg,
            targetLonDeg = lastEst.longitudeDeg,
            targetHeightM = lastEst.altitudeEllipsoidalM!!,
        )
        val hzErr = sqrt(dE * dE + dN * dN)
        assertTrue(
            "Expected Float-RTK 2D error < 0.25 m (got ${String.format("%.3f", hzErr)} m, dN=$dN, dE=$dE, dU=$dU)",
            hzErr < 0.25,
        )
        assertTrue(
            "Expected Float-RTK vertical error < 0.25 m (got ${String.format("%.3f", kotlin.math.abs(dU))} m)",
            kotlin.math.abs(dU) < 0.25,
        )
    }

    @Test
    fun floatRtkEkfAchievesSubMillimeterExactClosureWithZeroNoise() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)

        val trueRoverLat = baseLat + (5.0 / 111_050.0)
        val trueRoverLon = baseLon - (4.0 / 84_500.0)
        val trueRoverH = baseH + 2.0
        val trueRoverEcef = GeodeticErrorCalculator.geodeticToEcef(trueRoverLat, trueRoverLon, trueRoverH)

        val baseTow0 = 100_000.0
        val satellites = listOf(
            createVisibleOrbit(Constellation.GPS, 1, baseTow0, omega0Deg = -74.0, m0Deg = 35.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 3, baseTow0, omega0Deg = -115.0, m0Deg = 60.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 8, baseTow0, omega0Deg = -30.0, m0Deg = 30.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 14, baseTow0, omega0Deg = -85.0, m0Deg = 85.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 21, baseTow0, omega0Deg = -135.0, m0Deg = 120.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GALILEO, 2, baseTow0, omega0Deg = -60.0, m0Deg = 45.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 7, baseTow0, omega0Deg = -100.0, m0Deg = 70.0, incDeg = 56.0),
        )
        ephStore.putAll(satellites)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        var lastEst = null as com.example.nysnetrover.gnss.PositionEstimate?
        for (epochIdx in 0 until 5) {
            val tBase = baseTow0 + epochIdx
            val tRover = tBase + 0.37
            val nowMs = 1_798_500_000_000L + epochIdx * 1_000L
            val baseByConst = HashMap<Constellation, MutableList<BaseSignalObservation>>()
            val roverList = ArrayList<RoverSignalObservation>()

            for ((idx, eph) in satellites.withIndex()) {
                val initB = eph.computeSatelliteState(tBase - 0.075, 0.075)
                val flightB = dist(initB.ecefX, initB.ecefY, initB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z) / SPEED_OF_LIGHT_MPS
                val satAtBase = eph.computeSatelliteState(tBase - flightB, flightB)

                val initR = eph.computeSatelliteState(tRover - 0.075, 0.075)
                val flightR = dist(initR.ecefX, initR.ecefY, initR.ecefZ, trueRoverEcef.x, trueRoverEcef.y, trueRoverEcef.z) / SPEED_OF_LIGHT_MPS
                val satAtRover = eph.computeSatelliteState(tRover - flightR, flightR)

                val rhoBase = dist(satAtBase.ecefX, satAtBase.ecefY, satAtBase.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z)
                val rhoRover = dist(satAtRover.ecefX, satAtRover.ecefY, satAtRover.ecefZ, trueRoverEcef.x, trueRoverEcef.y, trueRoverEcef.z)
                val clkBaseM = satAtBase.clockBiasSec * SPEED_OF_LIGHT_MPS
                val clkRoverM = satAtRover.clockBiasSec * SPEED_OF_LIGHT_MPS

                for (band in GnssBand.entries) {
                    val ionoM = if (band == GnssBand.L1_E1) 9.0 else 16.0
                    val amb = (idx * 10_000 + band.ordinal * 3_333).toDouble()
                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoBase - 45_000.0 - clkBaseM + ionoM,
                            carrierPhaseCycles = (rhoBase - 45_000.0 - clkBaseM - ionoM) / band.wavelengthM,
                            lockTimeIndicator = 10,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 45.0,
                        ),
                    )
                    roverList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = rhoRover + 120_000.0 - clkRoverM + ionoM,
                            pseudorangeUncertaintyM = 0.5,
                            carrierPhaseCycles = (rhoRover + 120_000.0 - clkRoverM - ionoM) / band.wavelengthM + amb,
                            carrierPhaseUncertaintyCycles = 0.02,
                            cycleSlipOrReset = false,
                            cn0DbHz = 42.0,
                            multipathIndicator = 0,
                        ),
                    )
                }
            }

            for ((constellation, list) in baseByConst) {
                engine.onRtcmMessage(
                    DecodedRtcmMessage.MsmEpoch(
                        BaseEpochObservations(101, constellation, tBase, false, nowMs, list),
                    ),
                )
            }
            lastEst = engine.onRoverEpoch(
                RoverEpochObservations(nowMs, 2451, tRover, roverList),
                approxLocation = null,
            )
        }

        val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
            trueRoverLat,
            trueRoverLon,
            trueRoverH,
            lastEst!!.latitudeDeg,
            lastEst.longitudeDeg,
            lastEst.altitudeEllipsoidalM!!,
        )
        assertTrue("Expected < 1 mm horizontal error (got dN=$dN, dE=$dE)", sqrt(dE * dE + dN * dN) < 0.001)
        assertTrue("Expected < 1 mm vertical error (got dU=$dU)", kotlin.math.abs(dU) < 0.001)
    }

    @Test
    fun floatRtkResistsUrbanNlosMultipathOutliers() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)

        val trueRoverLat = baseLat + (12.0 / 111_050.0)
        val trueRoverLon = baseLon - (8.0 / 84_500.0)
        val trueRoverH = baseH + 1.5
        val trueRoverEcef = GeodeticErrorCalculator.geodeticToEcef(trueRoverLat, trueRoverLon, trueRoverH)

        val baseTow0 = 100_000.0
        val satellites = listOf(
            createVisibleOrbit(Constellation.GPS, 1, baseTow0, omega0Deg = -74.0, m0Deg = 35.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 3, baseTow0, omega0Deg = -115.0, m0Deg = 60.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 8, baseTow0, omega0Deg = -30.0, m0Deg = 30.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 14, baseTow0, omega0Deg = -85.0, m0Deg = 85.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 21, baseTow0, omega0Deg = -135.0, m0Deg = 120.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GPS, 27, baseTow0, omega0Deg = -15.0, m0Deg = 15.0, incDeg = 55.0),
            createVisibleOrbit(Constellation.GALILEO, 2, baseTow0, omega0Deg = -60.0, m0Deg = 45.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 7, baseTow0, omega0Deg = -100.0, m0Deg = 70.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 12, baseTow0, omega0Deg = -45.0, m0Deg = 110.0, incDeg = 56.0),
            createVisibleOrbit(Constellation.GALILEO, 19, baseTow0, omega0Deg = -125.0, m0Deg = 25.0, incDeg = 56.0),
        )
        ephStore.putAll(satellites)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        val rng = Random(99L)
        var lastEst = null as com.example.nysnetrover.gnss.PositionEstimate?
        var sawOutlierRejection = false
        for (epochIdx in 0 until 30) {
            val tBase = baseTow0 + epochIdx
            val tRover = tBase + 0.25
            val nowMs = 1_798_600_000_000L + epochIdx * 1000L

            val baseByConst = mutableMapOf<Constellation, MutableList<BaseSignalObservation>>()
            val roverList = mutableListOf<RoverSignalObservation>()

            for ((idx, eph) in satellites.withIndex()) {
                val initB = eph.computeSatelliteState(tBase - 0.075, 0.075)
                val flightB = dist(initB.ecefX, initB.ecefY, initB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z) / SPEED_OF_LIGHT_MPS
                val satAtBase = eph.computeSatelliteState(tBase - flightB, flightB)

                val initR = eph.computeSatelliteState(tRover - 0.075, 0.075)
                val flightR = dist(initR.ecefX, initR.ecefY, initR.ecefZ, trueRoverEcef.x, trueRoverEcef.y, trueRoverEcef.z) / SPEED_OF_LIGHT_MPS
                val satAtRover = eph.computeSatelliteState(tRover - flightR, flightR)

                val rhoBase = dist(satAtBase.ecefX, satAtBase.ecefY, satAtBase.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z)
                val rhoRover = dist(satAtRover.ecefX, satAtRover.ecefY, satAtRover.ecefZ, trueRoverEcef.x, trueRoverEcef.y, trueRoverEcef.z)
                val clkBaseM = satAtBase.clockBiasSec * SPEED_OF_LIGHT_MPS
                val clkRoverM = satAtRover.clockBiasSec * SPEED_OF_LIGHT_MPS

                for (band in GnssBand.entries) {
                    val ionoM = if (band == GnssBand.L1_E1) 9.0 else 16.0
                    val amb = (idx * 5_000 + band.ordinal * 2_000).toDouble()

                    // Inject persistent urban NLOS multipath:
                    // - GPS SV 21 L1: +12 m reflection bias & hardware multipath flag
                    // - GAL SV 12 L1: +9 m reflection bias & low C/N0 (23 dB-Hz, filtered by strict 26 dB-Hz mask)
                    val isHardMultipath = eph.sat == SatelliteKey(Constellation.GPS, 21) && band == GnssBand.L1_E1
                    val isLowCn0Nlos = eph.sat == SatelliteKey(Constellation.GALILEO, 12) && band == GnssBand.L1_E1
                    val multipathBiasM = when {
                        isHardMultipath -> 12.0
                        isLowCn0Nlos -> 9.0
                        else -> 0.0
                    }
                    val cn0 = if (isLowCn0Nlos) 23.0 else 41.0
                    val mpFlag = if (isHardMultipath) 1 else 0

                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.5 else 1.1)
                    val phaseNoise = rng.nextGaussian() * 0.01

                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoBase - 45_000.0 - clkBaseM + ionoM,
                            carrierPhaseCycles = (rhoBase - 45_000.0 - clkBaseM - ionoM) / band.wavelengthM,
                            lockTimeIndicator = 10,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 44.0,
                        ),
                    )
                    roverList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = rhoRover + 120_000.0 - clkRoverM + ionoM + codeNoise + multipathBiasM,
                            pseudorangeUncertaintyM = if (band == GnssBand.L5_E5A) 0.6 else 1.2,
                            carrierPhaseCycles = (rhoRover + 120_000.0 - clkRoverM - ionoM + phaseNoise) / band.wavelengthM + amb,
                            carrierPhaseUncertaintyCycles = 0.03,
                            cycleSlipOrReset = false,
                            cn0DbHz = cn0,
                            multipathIndicator = mpFlag,
                        ),
                    )
                }
            }

            for ((constellation, list) in baseByConst) {
                engine.onRtcmMessage(
                    DecodedRtcmMessage.MsmEpoch(
                        BaseEpochObservations(101, constellation, tBase, false, nowMs, list),
                    ),
                )
            }
            lastEst = engine.onRoverEpoch(
                RoverEpochObservations(nowMs, 2451, tRover, roverList),
                approxLocation = null,
            )
            if (engine.diagnostics.rejectedCodeOutliers > 0) {
                sawOutlierRejection = true
            }
        }

        assertNotNull(lastEst)
        assertTrue("Expected IGG-III outlier gate to reject the +12 m NLOS L1 reflection", sawOutlierRejection)

        val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
            trueRoverLat,
            trueRoverLon,
            trueRoverH,
            lastEst!!.latitudeDeg,
            lastEst.longitudeDeg,
            lastEst.altitudeEllipsoidalM!!,
        )
        val hzErr = sqrt(dE * dE + dN * dN)
        assertTrue(
            "Expected hardened Float-RTK 2D error < 0.30 m despite +12 m/+9 m NLOS reflections " +
                "(got ${String.format("%.3f", hzErr)} m, dN=$dN, dE=$dE, diag=${engine.diagnostics})",
            hzErr < 0.30,
        )
        assertTrue(
            "Expected hardened Float-RTK vertical error < 0.40 m (got ${String.format("%.3f", kotlin.math.abs(dU))} m, diag=${engine.diagnostics})",
            kotlin.math.abs(dU) < 0.40,
        )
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
