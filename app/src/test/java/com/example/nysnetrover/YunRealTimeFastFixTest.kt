package com.example.nysnetrover

import com.example.nysnetrover.engine.FloatRtkPositioningEngine
import com.example.nysnetrover.engine.RtkDynamicsMode
import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.EphemerisStore
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.GnssBand
import com.example.nysnetrover.gnss.GnssImuTimeSync
import com.example.nysnetrover.gnss.ImuMotionWindow
import com.example.nysnetrover.gnss.RoverEpochObservations
import com.example.nysnetrover.gnss.RoverSignalObservation
import com.example.nysnetrover.gnss.SPEED_OF_LIGHT_MPS
import com.example.nysnetrover.gnss.SatelliteKey
import com.example.nysnetrover.ntrip.BaseEpochObservations
import com.example.nysnetrover.ntrip.BaseSignalObservation
import com.example.nysnetrover.ntrip.BaseStationPosition
import com.example.nysnetrover.ntrip.DecodedRtcmMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.sqrt

class YunRealTimeFastFixTest {

    @Test
    fun baroPressureToAltitudeFormulaMatchesIsaStandard() {
        val seaLevel = GnssImuTimeSync.pressureHpaToAltitudeM(1013.25)
        assertEquals(0.0, seaLevel, 0.01)

        // ~8.43 m per hPa drop near sea level
        val climb1Hpa = GnssImuTimeSync.pressureHpaToAltitudeM(1012.25) - seaLevel
        assertEquals(8.43, climb1Hpa, 0.15)
    }

    @Test
    fun yunTwoStepTdcpTracksWalkingRoverAndRejectsCycleSlip() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)

        val tow0 = 150_000.0
        val sats = createOpenSkySats(tow0)
        ephStore.putAll(sats)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.KINEMATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        // Walking rover: +1.20 m/s East, +0.60 m/s North, 0.0 m/s Up
        val vxE = 1.20
        val vyN = 0.60
        val vzU = 0.0
        val velEcef = GeodeticErrorCalculator.enuToEcefDelta(baseLat, baseLon, vxE, vyN, vzU)
        val roverClkDriftMps = 35.0
        val rng = Random(77L)

        // Track cumulative cycle-slip offset for GPS 8 L1 (injected unflagged at epoch 6)
        var slipCyclesGps8L1 = 0.0
        var lastSolutionLat = 0.0
        var lastSolutionLon = 0.0
        var lastTrueLat = 0.0
        var lastTrueLon = 0.0

        val startOffset = GeodeticErrorCalculator.enuToEcefDelta(baseLat, baseLon, 5.0, 3.0, 1.0)
        val startEcef = GeodeticErrorCalculator.Ecef(
            baseEcef.x + startOffset.x,
            baseEcef.y + startOffset.y,
            baseEcef.z + startOffset.z,
        )

        // 20-second sub-30s walking run
        for (epochIdx in 0 until 20) {
            if (epochIdx == 6) {
                // Inject an unflagged +3.0 m carrier-phase cycle slip on GPS 8 L1
                slipCyclesGps8L1 += 3.0 / GnssBand.L1_E1.wavelengthM
            }
            val tBase = tow0 + epochIdx
            val tRover = tBase + 0.10
            val nowMs = 1_798_700_000_000L + epochIdx * 1000L

            val roverEcef = GeodeticErrorCalculator.Ecef(
                startEcef.x + velEcef.x * epochIdx,
                startEcef.y + velEcef.y * epochIdx,
                startEcef.z + velEcef.z * epochIdx,
            )
            val (tLat, tLon, _) = FloatRtkPositioningEngine.ecefToGeodeticGrs80(
                roverEcef.x,
                roverEcef.y,
                roverEcef.z,
            )
            lastTrueLat = tLat
            lastTrueLon = tLon

            val roverClkM = 120_000.0 + roverClkDriftMps * epochIdx
            val baseByConst = HashMap<Constellation, MutableList<BaseSignalObservation>>()
            val roverList = ArrayList<RoverSignalObservation>()

            for ((idx, eph) in sats.withIndex()) {
                val initB = eph.computeSatelliteState(tBase - 0.075, 0.075)
                val flightB = dist(initB.ecefX, initB.ecefY, initB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z) / SPEED_OF_LIGHT_MPS
                val satB = eph.computeSatelliteState(tBase - flightB, flightB)

                val initR = eph.computeSatelliteState(tRover - 0.075, 0.075)
                val flightR = dist(initR.ecefX, initR.ecefY, initR.ecefZ, roverEcef.x, roverEcef.y, roverEcef.z) / SPEED_OF_LIGHT_MPS
                val txR = tRover - flightR
                val satR = eph.computeSatelliteState(txR, flightR)
                val sPlus = eph.computeSatelliteState(txR + 0.05, flightR)
                val sMinus = eph.computeSatelliteState(txR - 0.05, flightR)
                val satVx = (sPlus.ecefX - sMinus.ecefX) / 0.10
                val satVy = (sPlus.ecefY - sMinus.ecefY) / 0.10
                val satVz = (sPlus.ecefZ - sMinus.ecefZ) / 0.10
                val satClkRateMps = ((sPlus.clockBiasSec - sMinus.clockBiasSec) / 0.10) * SPEED_OF_LIGHT_MPS

                val rhoB = dist(satB.ecefX, satB.ecefY, satB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z)
                val rhoR = dist(satR.ecefX, satR.ecefY, satR.ecefZ, roverEcef.x, roverEcef.y, roverEcef.z)
                val losX = (satR.ecefX - roverEcef.x) / rhoR
                val losY = (satR.ecefY - roverEcef.y) / rhoR
                val losZ = (satR.ecefZ - roverEcef.z) / rhoR
                val prRate = (losX * (satVx - velEcef.x) + losY * (satVy - velEcef.y) + losZ * (satVz - velEcef.z)) +
                    roverClkDriftMps - satClkRateMps + rng.nextGaussian() * 0.06

                val clkB = satB.clockBiasSec * SPEED_OF_LIGHT_MPS
                val clkR = satR.clockBiasSec * SPEED_OF_LIGHT_MPS

                for (band in GnssBand.entries) {
                    val iono = if (band == GnssBand.L1_E1) 8.0 else 14.0
                    val amb = (idx * 5_000 + band.ordinal * 1_900).toDouble()
                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.5 else 2.5)
                    val phaseNoise = rng.nextGaussian() * 0.005
                    val extraSlip = if (eph.sat == SatelliteKey(Constellation.GPS, 8) && band == GnssBand.L1_E1) {
                        slipCyclesGps8L1
                    } else {
                        0.0
                    }

                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoB - 45_000.0 - clkB + iono,
                            carrierPhaseCycles = (rhoB - 45_000.0 - clkB - iono) / band.wavelengthM,
                            lockTimeIndicator = 12,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 44.0,
                        ),
                    )
                    roverList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = rhoR + roverClkM - clkR + iono + codeNoise,
                            pseudorangeUncertaintyM = if (band == GnssBand.L5_E5A) 0.6 else 1.5,
                            carrierPhaseCycles = (rhoR + roverClkM - clkR - iono + phaseNoise) / band.wavelengthM + amb + extraSlip,
                            carrierPhaseUncertaintyCycles = 0.025,
                            cycleSlipOrReset = false,
                            cn0DbHz = 41.0,
                            multipathIndicator = 0,
                            pseudorangeRateMps = prRate,
                            pseudorangeRateUncertaintyMps = 0.15,
                        ),
                    )
                }
            }

            for ((c, list) in baseByConst) {
                engine.onRtcmMessage(DecodedRtcmMessage.MsmEpoch(BaseEpochObservations(101, c, tBase, false, nowMs, list)))
            }
            val movingImu = ImuMotionWindow(
                sampleCount = 50,
                durationSec = 1.0,
                isStationary = false,
                accelStdMps2 = 0.25,
                gyroNormMeanRadSec = 0.10,
                linearAccelMeanNormMps2 = 0.20,
                deltaVelEastMps = 0.0,
                deltaVelNorthMps = 0.0,
                deltaVelUpMps = 0.0,
                appliedTimeOffsetMs = 0.0,
                baroAltitudeM = -24.0 + rng.nextGaussian() * 0.08,
            )
            val sol = engine.onRoverEpoch(
                RoverEpochObservations(nowMs, 2451, tRover, roverList),
                approxLocation = null,
                imuWindow = movingImu,
            )
            assertNotNull(sol)
            lastSolutionLat = sol!!.latitudeDeg
            lastSolutionLon = sol.longitudeDeg

            if (epochIdx == 6) {
                // Even on the exact +3.0 m unflagged cycle-slip epoch, TDCP must stay active & accurate!
                assertTrue("Expected TDCP active on cycle-slip epoch", engine.diagnostics.tdcpActive)
                val vEnu = engine.latestVelocityEnuMps()!!
                assertEquals("TDCP East vel on slip epoch", vxE, vEnu.first, 0.04)
                assertEquals("TDCP North vel on slip epoch", vyN, vEnu.second, 0.04)
            }
        }

        val hzErr = GeodeticErrorCalculator.horizontalDistanceMeters(
            lastTrueLat,
            lastTrueLon,
            lastSolutionLat,
            lastSolutionLon,
        )
        assertTrue("Expected TDCP active in kinematic run", engine.diagnostics.tdcpActive)
        assertTrue("Expected >= 8 TDCP channels (got ${engine.diagnostics.tdcpPairs})", engine.diagnostics.tdcpPairs >= 8)
        assertTrue("Expected Hatch monitor active", engine.diagnostics.hatchSmoothedChannels >= 8)
        assertTrue("Expected Baro aiding active", engine.diagnostics.baroAidingActive)
        assertTrue("Expected FastFix READY in 20s walking run", engine.diagnostics.fastFixReady)
        assertTrue(
            "Expected walking 20s TDCP+Baro 2D error < 0.45 m (got ${String.format("%.3f", hzErr)} m)",
            hzErr < 0.45,
        )
    }

    @Test
    fun yunFastSub30sStaticFixReachesSub35CmIn20SecondsWithBaroAndRts() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)
        val trueLat = baseLat + (4.0 / 111_050.0)
        val trueLon = baseLon - (5.0 / 84_500.0)
        val trueH = baseH + 2.0
        val trueEcef = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)

        val tow0 = 200_000.0
        val sats = createOpenSkySats(tow0)
        ephStore.putAll(sats)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        val rng = Random(42L)

        // Sub-30s (20-second) static occupation with urban code noise + ZUPT + TDCP + Baro
        for (epochIdx in 0 until 20) {
            val tBase = tow0 + epochIdx
            val tRover = tBase + 0.15
            val nowMs = 1_798_750_000_000L + epochIdx * 1000L
            val baseByConst = HashMap<Constellation, MutableList<BaseSignalObservation>>()
            val roverList = ArrayList<RoverSignalObservation>()

            for ((idx, eph) in sats.withIndex()) {
                val initB = eph.computeSatelliteState(tBase - 0.075, 0.075)
                val flightB = dist(initB.ecefX, initB.ecefY, initB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z) / SPEED_OF_LIGHT_MPS
                val satB = eph.computeSatelliteState(tBase - flightB, flightB)

                val initR = eph.computeSatelliteState(tRover - 0.075, 0.075)
                val flightR = dist(initR.ecefX, initR.ecefY, initR.ecefZ, trueEcef.x, trueEcef.y, trueEcef.z) / SPEED_OF_LIGHT_MPS
                val satR = eph.computeSatelliteState(tRover - flightR, flightR)

                val rhoB = dist(satB.ecefX, satB.ecefY, satB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z)
                val rhoR = dist(satR.ecefX, satR.ecefY, satR.ecefZ, trueEcef.x, trueEcef.y, trueEcef.z)
                val clkB = satB.clockBiasSec * SPEED_OF_LIGHT_MPS
                val clkR = satR.clockBiasSec * SPEED_OF_LIGHT_MPS

                for (band in GnssBand.entries) {
                    val iono = if (band == GnssBand.L1_E1) 8.5 else 15.0
                    val amb = (idx * 6_000 + band.ordinal * 2_200).toDouble()
                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.55 else 3.0)
                    val phaseNoise = rng.nextGaussian() * 0.006

                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoB - 45_000.0 - clkB + iono,
                            carrierPhaseCycles = (rhoB - 45_000.0 - clkB - iono) / band.wavelengthM,
                            lockTimeIndicator = 12,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 44.0,
                        ),
                    )
                    roverList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = rhoR + 120_000.0 - clkR + iono + codeNoise,
                            pseudorangeUncertaintyM = if (band == GnssBand.L5_E5A) 0.6 else 1.5,
                            carrierPhaseCycles = (rhoR + 120_000.0 - clkR - iono + phaseNoise) / band.wavelengthM + amb,
                            carrierPhaseUncertaintyCycles = 0.03,
                            cycleSlipOrReset = false,
                            cn0DbHz = 40.0,
                            multipathIndicator = 0,
                        ),
                    )
                }
            }
            for ((c, list) in baseByConst) {
                engine.onRtcmMessage(DecodedRtcmMessage.MsmEpoch(BaseEpochObservations(101, c, tBase, false, nowMs, list)))
            }
            // Barometer reads constant ISA height -35.0 m (offset -47.0 m from trueH = +12.0 m)
            val zuptBaroWindow = ImuMotionWindow(
                sampleCount = 50,
                durationSec = 1.0,
                isStationary = true,
                accelStdMps2 = 0.015,
                gyroNormMeanRadSec = 0.004,
                linearAccelMeanNormMps2 = 0.015,
                deltaVelEastMps = 0.0,
                deltaVelNorthMps = 0.0,
                deltaVelUpMps = 0.0,
                appliedTimeOffsetMs = 0.0,
                baroAltitudeM = -35.0 + rng.nextGaussian() * 0.05,
                deltaBaroAltitudeM = 0.0,
            )
            val sol = engine.onRoverEpoch(
                RoverEpochObservations(nowMs, 2451, tRover, roverList),
                approxLocation = null,
                imuWindow = zuptBaroWindow,
            )
            assertNotNull(sol)
        }

        val rts = engine.computeRtsSmoothedEstimate()
        assertNotNull(rts)
        val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
            trueLat,
            trueLon,
            trueH,
            rts!!.latitudeDeg,
            rts.longitudeDeg,
            rts.altitudeEllipsoidalM!!,
        )
        val hzErr = hypot(dE, dN)
        assertTrue("Expected FastFix READY in 20s", engine.diagnostics.fastFixReady)
        assertTrue("Expected Baro aiding active", engine.diagnostics.baroAidingActive)
        assertTrue("Expected TDCP active", engine.diagnostics.tdcpActive)
        assertTrue("Expected Hatch active", engine.diagnostics.hatchSmoothedChannels >= 8)
        assertTrue(
            "Expected 20s fast-fix RTS 2D error < 0.35 m (got ${String.format("%.3f", hzErr)} m)",
            hzErr < 0.35,
        )
        assertTrue(
            "Expected 20s baro-aided vertical error < 0.60 m (got ${String.format("%.3f", abs(dU))} m)",
            abs(dU) < 0.60,
        )
    }

    @Test
    fun hatchCarrierSmoothingReducesCodeOnlyDgnssNoise() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)
        val trueLat = baseLat - (3.0 / 111_050.0)
        val trueLon = baseLon + (4.0 / 84_500.0)
        val trueH = baseH + 1.0
        val trueEcef = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)

        val tow0 = 250_000.0
        val sats = createOpenSkySats(tow0)
        ephStore.putAll(sats)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        val rng = Random(99L)
        var lastLat = 0.0
        var lastLon = 0.0

        // Base has NO carrier phase (code-only DGNSS), rover has clean carrier phase -> Hatch CSC engages!
        for (epochIdx in 0 until 20) {
            val tBase = tow0 + epochIdx
            val tRover = tBase + 0.10
            val nowMs = 1_798_800_000_000L + epochIdx * 1000L
            val baseByConst = HashMap<Constellation, MutableList<BaseSignalObservation>>()
            val roverList = ArrayList<RoverSignalObservation>()

            for ((idx, eph) in sats.withIndex()) {
                val initB = eph.computeSatelliteState(tBase - 0.075, 0.075)
                val flightB = dist(initB.ecefX, initB.ecefY, initB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z) / SPEED_OF_LIGHT_MPS
                val satB = eph.computeSatelliteState(tBase - flightB, flightB)

                val initR = eph.computeSatelliteState(tRover - 0.075, 0.075)
                val flightR = dist(initR.ecefX, initR.ecefY, initR.ecefZ, trueEcef.x, trueEcef.y, trueEcef.z) / SPEED_OF_LIGHT_MPS
                val satR = eph.computeSatelliteState(tRover - flightR, flightR)

                val rhoB = dist(satB.ecefX, satB.ecefY, satB.ecefZ, baseEcef.x, baseEcef.y, baseEcef.z)
                val rhoR = dist(satR.ecefX, satR.ecefY, satR.ecefZ, trueEcef.x, trueEcef.y, trueEcef.z)
                val clkB = satB.clockBiasSec * SPEED_OF_LIGHT_MPS
                val clkR = satR.clockBiasSec * SPEED_OF_LIGHT_MPS

                for (band in GnssBand.entries) {
                    val amb = (idx * 4_000 + band.ordinal * 1_500).toDouble()
                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.7 else 3.0)
                    val phaseNoise = rng.nextGaussian() * 0.005

                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoB - 45_000.0 - clkB,
                            carrierPhaseCycles = null, // code-only base -> triggers Hatch CSC
                            lockTimeIndicator = 0,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 44.0,
                        ),
                    )
                    roverList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = rhoR + 120_000.0 - clkR + codeNoise,
                            pseudorangeUncertaintyM = if (band == GnssBand.L5_E5A) 0.7 else 1.8,
                            carrierPhaseCycles = (rhoR + 120_000.0 - clkR + phaseNoise) / band.wavelengthM + amb,
                            carrierPhaseUncertaintyCycles = 0.03,
                            cycleSlipOrReset = false,
                            cn0DbHz = 40.0,
                            multipathIndicator = 0,
                        ),
                    )
                }
            }
            for ((c, list) in baseByConst) {
                engine.onRtcmMessage(DecodedRtcmMessage.MsmEpoch(BaseEpochObservations(101, c, tBase, false, nowMs, list)))
            }
            val sol = engine.onRoverEpoch(
                RoverEpochObservations(nowMs, 2451, tRover, roverList),
                approxLocation = null,
            )
            assertNotNull(sol)
            lastLat = sol!!.latitudeDeg
            lastLon = sol.longitudeDeg
        }

        val hzErr = GeodeticErrorCalculator.horizontalDistanceMeters(trueLat, trueLon, lastLat, lastLon)
        assertEquals("DGNSS_CODE", engine.diagnostics.mode)
        assertTrue("Expected Hatch smoothed channels >= 8", engine.diagnostics.hatchSmoothedChannels >= 8)
        assertTrue(
            "Expected Hatch code-only DGNSS 2D error < 0.75 m (got ${String.format("%.3f", hzErr)} m)",
            hzErr < 0.75,
        )
    }

    private fun createOpenSkySats(tow0: Double): List<BroadcastEphemeris> = listOf(
        createOrbit(Constellation.GPS, 1, tow0, -74.0, 35.0, 55.0),
        createOrbit(Constellation.GPS, 3, tow0, -115.0, 60.0, 55.0),
        createOrbit(Constellation.GPS, 8, tow0, -30.0, 30.0, 55.0),
        createOrbit(Constellation.GPS, 14, tow0, -85.0, 85.0, 55.0),
        createOrbit(Constellation.GPS, 21, tow0, -135.0, 120.0, 55.0),
        createOrbit(Constellation.GPS, 27, tow0, -15.0, 15.0, 55.0),
        createOrbit(Constellation.GALILEO, 2, tow0, -60.0, 45.0, 56.0),
        createOrbit(Constellation.GALILEO, 7, tow0, -100.0, 70.0, 56.0),
        createOrbit(Constellation.GALILEO, 12, tow0, -45.0, 110.0, 56.0),
        createOrbit(Constellation.GALILEO, 19, tow0, -125.0, 25.0, 56.0),
    )

    private fun createOrbit(
        constellation: Constellation,
        svid: Int,
        toe: Double,
        omega0Deg: Double,
        m0Deg: Double,
        incDeg: Double,
    ): BroadcastEphemeris {
        val omegaEarth = 7.2921151467e-5
        val omega0 = Math.toRadians(omega0Deg) + omegaEarth * toe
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

    private fun dist(x1: Double, y1: Double, z1: Double, x2: Double, y2: Double, z2: Double): Double =
        sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) + (z1 - z2) * (z1 - z2))
}
