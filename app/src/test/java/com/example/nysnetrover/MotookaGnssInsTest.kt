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
import com.example.nysnetrover.gnss.ImuSample
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.RoverEpochObservations
import com.example.nysnetrover.gnss.RoverSignalObservation
import com.example.nysnetrover.gnss.SPEED_OF_LIGHT_MPS
import com.example.nysnetrover.gnss.SatelliteKey
import com.example.nysnetrover.gnss.UnknownPointAnalyzer
import com.example.nysnetrover.gnss.UnknownPointSample
import com.example.nysnetrover.gnss.UnknownPointTest
import com.example.nysnetrover.ntrip.BaseEpochObservations
import com.example.nysnetrover.ntrip.BaseSignalObservation
import com.example.nysnetrover.ntrip.BaseStationPosition
import com.example.nysnetrover.ntrip.DecodedRtcmMessage
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.time.Instant
import java.util.Random
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

class MotookaGnssInsTest {

    @Test
    fun gnssImuTimeSyncRecovers70msClockOffset() {
        // True IMU lags GNSS timestamp by +70 ms (t_imu_recorded = t_true - 70 ms,
        // so subtracting offsetNs = +70 ms from GNSS epoch aligns the two streams).
        val trueOffsetMs = 70.0
        val trueOffsetSec = trueOffsetMs * 1e-3
        val t0Ns = 1_000_000_000_000L

        // Smooth dynamic velocity profile v(t) -> a(t) = dv/dt
        fun velE(t: Double): Double = 2.0 * sin(1.3 * t)
        fun velN(t: Double): Double = 1.6 * cos(1.1 * t)
        fun accE(t: Double): Double = 2.0 * 1.3 * cos(1.3 * t)
        fun accN(t: Double): Double = -1.6 * 1.1 * sin(1.1 * t)

        // Generate 50 Hz IMU samples over 0..16 s with clock offset applied to timestamp
        val imuSamples = ArrayList<ImuSample>()
        for (step in 0..800) {
            val tTrue = step * 0.02
            val recordedNs = t0Ns + ((tTrue - trueOffsetSec) * 1e9).toLong()
            imuSamples.add(
                ImuSample(
                    timestampNanos = recordedNs,
                    accelX = accE(tTrue),
                    accelY = accN(tTrue),
                    accelZ = 9.80665,
                    gyroX = 0.0,
                    gyroY = 0.0,
                    gyroZ = 0.1,
                    worldLinearAccelE = accE(tTrue),
                    worldLinearAccelN = accN(tTrue),
                    worldLinearAccelU = 0.0,
                ),
            )
        }

        // Generate 1 Hz GNSS Doppler delta-velocity observations at true seconds 1..14
        val gnssSamples = (1..14).map { sec ->
            val tPrev = (sec - 1).toDouble()
            val tCurr = sec.toDouble()
            val dvE = velE(tCurr) - velE(tPrev)
            val dvN = velN(tCurr) - velN(tPrev)
            GnssImuTimeSync.GnssMotionSample(
                elapsedRealtimeNanos = t0Ns + sec * 1_000_000_000L,
                deltaVelEastMps = dvE,
                deltaVelNorthMps = dvN,
                deltaVelUpMps = 0.0,
                speedMps = hypot(velE(tCurr), velN(tCurr)),
            )
        }

        val sync = GnssImuTimeSync()
        val recoveredMs = sync.optimizeOffsetMs(gnssSamples, imuSamples)
        assertNotNull(recoveredMs)
        assertEquals(
            "Expected recovered GNSS-IMU offset near +70 ms (got $recoveredMs ms)",
            trueOffsetMs,
            recoveredMs!!,
            10.5,
        )
    }

    @Test
    fun imuZuptDetectorDistinguishesStationaryVsMoving() {
        val t0 = 5_000_000_000L
        val stationarySamples = (0..50).map { i ->
            ImuSample(
                timestampNanos = t0 + i * 20_000_000L,
                accelX = 0.02 * sin(i.toDouble()),
                accelY = -0.01 * cos(i.toDouble()),
                accelZ = 9.80665 + 0.02 * cos(i.toDouble()),
                gyroX = 0.005,
                gyroY = -0.004,
                gyroZ = 0.003,
                worldLinearAccelE = 0.02,
                worldLinearAccelN = -0.01,
                worldLinearAccelU = 0.01,
            )
        }
        val zuptWin = GnssImuTimeSync.summarizeImuInterval(stationarySamples, t0, t0 + 1_000_000_000L)!!
        assertTrue("Expected ZUPT stationary=true", zuptWin.isStationary)

        val movingSamples = (0..50).map { i ->
            ImuSample(
                timestampNanos = t0 + i * 20_000_000L,
                accelX = 0.8,
                accelY = 0.4,
                accelZ = 9.80665 + 0.5 * sin(i.toDouble()),
                gyroX = 0.2,
                gyroY = 0.15,
                gyroZ = 0.25,
                worldLinearAccelE = 0.8,
                worldLinearAccelN = 0.4,
                worldLinearAccelU = 0.0,
            )
        }
        val moveWin = GnssImuTimeSync.summarizeImuInterval(movingSamples, t0, t0 + 1_000_000_000L)!!
        assertFalse("Expected ZUPT stationary=false while moving", moveWin.isStationary)
        assertEquals(0.8, moveWin.deltaVelEastMps, 0.05)
        assertEquals(0.4, moveWin.deltaVelNorthMps, 0.05)
    }

    @Test
    fun dopplerVelocitySolverRecovers3dWalkingVelocity() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)
        val roverLat = baseLat + (4.0 / 111_050.0)
        val roverLon = baseLon - (3.0 / 84_500.0)
        val roverH = baseH + 1.0
        val roverEcef = GeodeticErrorCalculator.geodeticToEcef(roverLat, roverLon, roverH)

        val tow0 = 100_000.0
        val sats = createOpenSkySats(tow0)
        ephStore.putAll(sats)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.KINEMATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        // True rover velocity in ENU: (+1.50 m/s East, -0.80 m/s North, +0.10 m/s Up) + clock drift +42.0 m/s
        val trueVelEcef = GeodeticErrorCalculator.enuToEcefDelta(roverLat, roverLon, 1.50, -0.80, 0.10)
        val roverClkDriftMps = 42.0

        val baseByConst = HashMap<Constellation, MutableList<BaseSignalObservation>>()
        val roverList = ArrayList<RoverSignalObservation>()
        val tBase = tow0
        val tRover = tow0 + 0.15
        val nowMs = 1_798_600_000_000L

        for (eph in sats) {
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

            // Exact physical Doppler: prRate = e · (v_sat - v_rover) + clkDrift_rover - clkDrift_sat
            val prRate = (losX * (satVx - trueVelEcef.x) + losY * (satVy - trueVelEcef.y) + losZ * (satVz - trueVelEcef.z)) +
                roverClkDriftMps - satClkRateMps

            val clkB = satB.clockBiasSec * SPEED_OF_LIGHT_MPS
            val clkR = satR.clockBiasSec * SPEED_OF_LIGHT_MPS
            baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                BaseSignalObservation(
                    sat = eph.sat,
                    band = GnssBand.L1_E1,
                    signalId = 2,
                    pseudorangeM = rhoB - 45_000.0 - clkB,
                    carrierPhaseCycles = (rhoB - 45_000.0 - clkB) / GnssBand.L1_E1.wavelengthM,
                    lockTimeIndicator = 10,
                    halfCycleAmbiguity = false,
                    cn0DbHz = 44.0,
                ),
            )
            roverList.add(
                RoverSignalObservation(
                    sat = eph.sat,
                    band = GnssBand.L1_E1,
                    pseudorangeM = rhoR + 120_000.0 - clkR,
                    pseudorangeUncertaintyM = 0.8,
                    carrierPhaseCycles = (rhoR + 120_000.0 - clkR) / GnssBand.L1_E1.wavelengthM + 10_000.0,
                    carrierPhaseUncertaintyCycles = 0.03,
                    cycleSlipOrReset = false,
                    cn0DbHz = 41.0,
                    multipathIndicator = 0,
                    pseudorangeRateMps = prRate,
                    pseudorangeRateUncertaintyMps = 0.15,
                ),
            )
        }

        for ((c, list) in baseByConst) {
            engine.onRtcmMessage(DecodedRtcmMessage.MsmEpoch(BaseEpochObservations(101, c, tBase, false, nowMs, list)))
        }
        engine.onRoverEpoch(RoverEpochObservations(nowMs, 2451, tRover, roverList), approxLocation = null)

        val velEnu = engine.latestVelocityEnuMps()
        assertNotNull(velEnu)
        assertEquals(1.50, velEnu!!.first, 0.05)
        assertEquals(-0.80, velEnu.second, 0.05)
        assertEquals(0.10, velEnu.third, 0.08)
    }

    @Test
    fun motookaAdaptiveWeightingZuptAndRtsSmootherTightenUrbanOccupation() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = 10.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)
        val trueLat = baseLat + (6.0 / 111_050.0)
        val trueLon = baseLon + (4.0 / 84_500.0)
        val trueH = baseH + 1.5
        val trueEcef = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)

        val tow0 = 100_000.0
        val sats = createOpenSkySats(tow0)
        ephStore.putAll(sats)

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        val zuptWindow = ImuMotionWindow(
            sampleCount = 50,
            durationSec = 1.0,
            isStationary = true,
            accelStdMps2 = 0.02,
            gyroNormMeanRadSec = 0.005,
            linearAccelMeanNormMps2 = 0.02,
            deltaVelEastMps = 0.0,
            deltaVelNorthMps = 0.0,
            deltaVelUpMps = 0.0,
            appliedTimeOffsetMs = 20.0,
        )

        val rng = Random(123L)
        for (epochIdx in 0 until 35) {
            val tBase = tow0 + epochIdx
            val tRover = tBase + 0.20
            val nowMs = 1_798_650_000_000L + epochIdx * 1000L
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
                    val iono = if (band == GnssBand.L1_E1) 9.0 else 16.0
                    val amb = (idx * 7_000 + band.ordinal * 2_500).toDouble()
                    // Heavy urban L1 code noise (3.5 m sigma) vs clean L5 (0.5 m sigma)
                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.5 else 3.5)
                    val phaseNoise = rng.nextGaussian() * 0.008

                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoB - 45_000.0 - clkB + iono,
                            carrierPhaseCycles = (rhoB - 45_000.0 - clkB - iono) / band.wavelengthM,
                            lockTimeIndicator = 10,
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
            engine.onRoverEpoch(
                RoverEpochObservations(nowMs, 2451, tRover, roverList),
                approxLocation = null,
                imuWindow = zuptWindow,
            )
        }

        assertTrue("Expected ZUPT active", engine.diagnostics.zuptActive)
        assertEquals(20.0, engine.diagnostics.imuTimeOffsetMs, 1e-6)
        assertEquals(35, engine.diagnostics.rtsSmoothedEpochs)

        val path = engine.computeRtsTrajectory()
        assertEquals(35, path.size)
        for (pt in path.drop(10)) {
            val truth = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)
            assertTrue("Smoothed path strayed", hypot(hypot(pt.x - truth.x, pt.y - truth.y), pt.z - truth.z) < 1.0)
        }

        val rtsEst = engine.computeRtsSmoothedEstimate()
        assertNotNull(rtsEst)
        assertEquals(PositionFrame.NAD83_2011, rtsEst!!.frame)

        val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
            trueLat,
            trueLon,
            trueH,
            rtsEst.latitudeDeg,
            rtsEst.longitudeDeg,
            rtsEst.altitudeEllipsoidalM!!,
        )
        val hzErr = hypot(dE, dN)
        assertTrue(
            "Expected RTS-smoothed + ZUPT + adaptive 2D error < 0.30 m (got ${String.format("%.3f", hzErr)} m, dU=$dU)",
            hzErr < 0.30,
        )
    }

    @Test
    fun inverseVarianceBftConsensusDownweightsHighSigmaSample() {
        val trueLat = 40.74839
        val trueLon = -73.98892
        val trueH = -25.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)
        val ts = Instant.parse("2026-12-30T12:00:00Z").toEpochMilli()

        // 4 tight low-sigma samples near (0,0) and 1 high-sigma sample shifted +0.60 m East
        val specs = listOf(
            Triple(0.05, 0.05, 0.35),
            Triple(-0.05, 0.04, 0.35),
            Triple(0.04, -0.05, 0.35),
            Triple(-0.04, -0.04, 0.35),
            Triple(0.60, 0.00, 2.00), // degraded high-sigma sample
        )
        val samples = specs.mapIndexed { idx, (dE, dN, sig) ->
            val delta = GeodeticErrorCalculator.enuToEcefDelta(trueLat, trueLon, dE, dN, 0.0)
            val (lat, lon, h) = GeodeticErrorCalculator.ecefToGeodetic(
                GeodeticErrorCalculator.Ecef(baseEcef.x + delta.x, baseEcef.y + delta.y, baseEcef.z + delta.z),
            )
            UnknownPointSample(
                sampleIndex = idx + 1,
                startedAtMs = ts + idx * 60_000L,
                completedAtMs = ts + (idx + 1) * 60_000L,
                durationSec = 60,
                epochCount = 60,
                solverMode = "FLOAT_RTK",
                originalFrame = PositionFrame.NAD83_2011,
                convergedEpochs = 60,
                matchedSats = 12,
                ddCodePairs = 14,
                ddPhasePairs = 12,
                estimatedHzSigmaM = sig,
                antennaLatDeg = lat,
                antennaLonDeg = lon,
                antennaEllipHeightM = h,
                monumentLatNad83Deg = lat,
                monumentLonNad83Deg = lon,
                monumentEllipHeightNad83M = h,
                datumTransformApplied = false,
            )
        }

        val test = UnknownPointTest(
            id = "inv-var-bft",
            pointName = "Mark-5",
            createdAtMs = ts,
            completedAtMs = ts + 300_000L,
            targetSampleCount = 5,
            sampleDurationSec = 60,
            resetFilterBetweenSamples = true,
            dynamicsMode = "STATIC",
            samples = samples,
        )
        val prec = UnknownPointAnalyzer.computePrecision(test)!!
        val bft = prec.bftConsensus!!

        val rawErr = GeodeticErrorCalculator.horizontalDistanceMeters(trueLat, trueLon, prec.meanLatNad83Deg, prec.meanLonNad83Deg)
        val bftErr = GeodeticErrorCalculator.horizontalDistanceMeters(trueLat, trueLon, bft.consensusLatNad83Deg, bft.consensusLonNad83Deg)
        assertTrue(
            "Expected inverse-variance BFT error ($bftErr m) << raw unweighted error ($rawErr m)",
            bftErr < 0.03 && rawErr > 0.10,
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

    private fun dist(x1: Double, y1: Double, z1: Double, x2: Double, y2: Double, z2: Double): Double {
        val dx = x1 - x2
        val dy = y1 - y2
        val dz = z1 - z2
        return sqrt(dx * dx + dy * dy + dz * dz)
    }
}
