package com.example.nysnetrover

import com.example.nysnetrover.data.MscloAtmosphereClient
import com.example.nysnetrover.data.MscloAtmosphereSnapshot
import com.example.nysnetrover.engine.FloatRtkPositioningEngine
import com.example.nysnetrover.engine.RtkDynamicsMode
import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.EphemerisStore
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.GnssBand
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
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.Random
import kotlin.math.hypot
import kotlin.math.sqrt

class MscloAtmosphereTest {

    @Test
    fun parseWeatherJsonExtractsQnhTempLapseRateAndComputesBaroAndTropo() {
        val sampleJson = """
            {
              "lat": 40.7,
              "lon": -74.0,
              "summary": "38 \u00b0F, feels like 33. Clear.",
              "notice": "Estimated conditions, extrapolated by a model from nearby data.",
              "surface": {
                "temp_f": 38,
                "dew_point_f": 19,
                "humidity_pct": 45,
                "pressure_mb": 1018.0
              },
              "sky": { "cover_pct": 12 },
              "radar": { "dbz": 0, "max_dbz": 18, "precip": "none" },
              "aloft": {
                "levels": [
                  { "ft_msl": 2500, "mb": 925, "temp_c": -2 },
                  { "ft_msl": 4800, "mb": 850, "temp_c": -4 },
                  { "ft_msl": 18300, "mb": 500, "temp_c": -25 }
                ]
              }
            }
        """.trimIndent()

        val w = MscloAtmosphereClient.parseWeatherJson(sampleJson, 1_798_681_928_000L)
        assertNotNull(w)
        assertEquals(1018.0, w!!.seaLevelPressureHpa, 1e-6)
        assertEquals(3.333, w.tempC, 0.01)
        assertEquals(-7.222, w.dewPointC!!, 0.01)
        assertEquals(45.0, w.humidityPct!!, 1e-6)
        assertEquals(12, w.cloudCoverPct)
        assertEquals(18, w.maxColumnDbz)
        assertTrue("Expected realistic GFS lapse rate (~0.0051 K/m)", w.lapseRateKPerM in 0.0045..0.0060)

        // At station pressure == QNH (1018.0 hPa), orthometric height must be 0.0 m MSL (not -39 m ISA!)
        assertEquals(0.0, w.pressureToOrthometricAltitudeM(1018.0), 1e-3)
        // At 3.3 °C (colder denser air), a 10 hPa drop is ~80 m rather than warm ISA's ~84 m
        val h1008 = w.pressureToOrthometricAltitudeM(1008.0)
        assertTrue("Expected cold-air hypsometric climb ~78..83 m (got $h1008)", h1008 in 78.0..83.0)

        // Live Saastamoinen troposphere at Queens sea level
        val tropo = w.computeZenithTroposphereM(40.7, 0.0)
        assertTrue("Expected ZHD ~2.30..2.34 m (got ${tropo.zhdM})", tropo.zhdM in 2.28..2.35)
        assertTrue("Expected cold/dry ZWD ~0.03..0.08 m (got ${tropo.zwdM})", tropo.zwdM in 0.03..0.08)

        // Elevation difference of +100 m should produce negative differential zenith/slant delay (~-2.7 cm zenith)
        val diffSlant = w.differentialSlantTropoM(40.7, 100.0, 0.0, Math.toRadians(30.0))
        assertTrue("Expected negative differential slant delay at +100 m (got $diffSlant m)", diffSlant in -0.08..-0.04)
    }

    @Test
    fun parseRadarBinaryAndRayMarcherDetectConvectiveCoreAlongEastRayOnly() {
        val roverLat = 40.74
        val roverLon = -73.96
        // 41x41 grid at 0.01° step centered on (40.74, -73.96), 10 vertical layers z=1..10 km
        val nx = 41
        val ny = 41
        val nz = 10
        val step = 0.01
        val north = roverLat + 20 * step
        val west = roverLon - 20 * step
        val z0 = 1.0
        val dz = 1.0

        val grid = ByteArray(nx * ny * nz)
        // Put a 52 dBZ convective storm cell ~10 km due East of rover (dx = +10..14 cells, dy = center ±2, z = 2..7 km)
        for (z in 1..6) {
            for (y in 18..22) {
                for (x in 30..34) {
                    grid[x + nx * (y + ny * z)] = 52.toByte()
                }
            }
        }

        val headerJson = """{"nx":$nx,"ny":$ny,"nz":$nz,"north":$north,"west":$west,"step":$step,"z0":$z0,"dz":$dz,"max_dbz":52,"time":"2026-12-31T01:45:00Z"}"""
        val headerBytes = headerJson.toByteArray(Charsets.UTF_8)
        val payload = ByteArray(4 + headerBytes.size + grid.size)
        ByteBuffer.wrap(payload, 0, 4).order(ByteOrder.LITTLE_ENDIAN).putInt(headerBytes.size)
        headerBytes.copyInto(payload, 4)
        grid.copyInto(payload, 4 + headerBytes.size)

        val vol = MscloAtmosphereClient.parseRadarBinary(payload, 1_798_681_928_000L)
        assertNotNull(vol)
        assertEquals(52, vol!!.maxDbz)

        // Satellite due East (az = 90°) at 22° elevation passes right through ~10 km East at 4 km altitude!
        val eastHit = vol.evaluateSatelliteRay(
            roverLatDeg = roverLat,
            roverLonDeg = roverLon,
            roverAltMslKm = 0.01,
            azRad = Math.toRadians(90.0),
            elRad = Math.toRadians(22.0),
        )
        assertEquals(52, eastHit.peakDbz)
        assertTrue("Expected East ray to be storm-impacted", eastHit.isStormImpacted)
        assertTrue(
            "Expected meaningful variance inflation for 52 dBZ core (got ${eastHit.varianceScale})",
            eastHit.varianceScale >= 1.8,
        )

        // Satellite due West (az = 270°) at 22° elevation is completely clear!
        val westClear = vol.evaluateSatelliteRay(
            roverLatDeg = roverLat,
            roverLonDeg = roverLon,
            roverAltMslKm = 0.01,
            azRad = Math.toRadians(-90.0),
            elRad = Math.toRadians(22.0),
        )
        assertEquals(0, westClear.peakDbz)
        assertFalse("Expected West ray to be clear", westClear.isStormImpacted)
        assertEquals(1.0, westClear.varianceScale, 1e-9)
    }

    @Test
    fun floatRtkEngineIntegratesMscloBaroAndRadarRayWeighting() {
        val ephStore = EphemerisStore()
        val baseLat = 40.74844
        val baseLon = -73.98566
        val baseH = -28.0
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(baseLat, baseLon, baseH)
        val trueLat = baseLat + (4.0 / 111_050.0)
        val trueLon = baseLon + (3.0 / 84_500.0)
        val trueH = baseH + 1.5
        val trueEcef = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)

        val tow0 = 300_000.0
        val sats = createOpenSkySats(tow0)
        ephStore.putAll(sats)

        val weather = MscloAtmosphereClient.parseWeatherJson(
            """{"lat":40.7,"lon":-74.0,"surface":{"temp_f":38,"dew_point_f":19,"humidity_pct":45,"pressure_mb":1018.0},"sky":{"cover_pct":80},"radar":{"dbz":25,"max_dbz":50,"precip":"rain"}}""",
            1_798_800_000_000L,
        )!!

        // Build 3D MRMS radar block with a 50 dBZ convective cell covering the entire Eastern sector
        val nx = 41
        val ny = 41
        val nz = 10
        val step = 0.02
        val north = baseLat + 20 * step
        val west = baseLon - 20 * step
        val grid = ByteArray(nx * ny * nz)
        for (z in 0 until nz) {
            for (y in 0 until ny) {
                for (x in 21 until nx) {
                    grid[x + nx * (y + ny * z)] = 50.toByte()
                }
            }
        }
        val headerJson = """{"nx":$nx,"ny":$ny,"nz":$nz,"north":$north,"west":$west,"step":$step,"z0":1.0,"dz":1.0,"max_dbz":50,"time":"2026-12-31T01:45:00Z"}"""
        val headerBytes = headerJson.toByteArray(Charsets.UTF_8)
        val radarPayload = ByteArray(4 + headerBytes.size + grid.size)
        ByteBuffer.wrap(radarPayload, 0, 4).order(ByteOrder.LITTLE_ENDIAN).putInt(headerBytes.size)
        headerBytes.copyInto(radarPayload, 4)
        grid.copyInto(radarPayload, 4 + headerBytes.size)
        val radar = MscloAtmosphereClient.parseRadarBinary(radarPayload, 1_798_800_000_000L)!!

        val engine = FloatRtkPositioningEngine(ephStore, RtkDynamicsMode.STATIC)
        engine.updateAtmosphere(MscloAtmosphereSnapshot(weather, radar, 1_798_800_000_000L))
        engine.onRtcmMessage(
            DecodedRtcmMessage.StationArp(
                BaseStationPosition(101, baseEcef.x, baseEcef.y, baseEcef.z, receivedAtMs = 1_000L),
            ),
        )

        val rng = Random(55L)
        for (epochIdx in 0 until 20) {
            val tBase = tow0 + epochIdx
            val tRover = tBase + 0.12
            val nowMs = 1_798_810_000_000L + epochIdx * 1000L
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
                    val amb = (idx * 5_000 + band.ordinal * 2_000).toDouble()
                    val codeNoise = rng.nextGaussian() * (if (band == GnssBand.L5_E5A) 0.5 else 2.5)
                    val phaseNoise = rng.nextGaussian() * 0.006

                    baseByConst.getOrPut(eph.sat.constellation) { mutableListOf() }.add(
                        BaseSignalObservation(
                            sat = eph.sat,
                            band = band,
                            signalId = if (band == GnssBand.L1_E1) 2 else 22,
                            pseudorangeM = rhoB - 45_000.0 - clkB,
                            carrierPhaseCycles = (rhoB - 45_000.0 - clkB) / band.wavelengthM,
                            lockTimeIndicator = 12,
                            halfCycleAmbiguity = false,
                            cn0DbHz = 44.0,
                        ),
                    )
                    roverList.add(
                        RoverSignalObservation(
                            sat = eph.sat,
                            band = band,
                            pseudorangeM = rhoR + 120_000.0 - clkR + codeNoise,
                            pseudorangeUncertaintyM = if (band == GnssBand.L5_E5A) 0.6 else 1.5,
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
            val imuWindow = ImuMotionWindow(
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
                pressureHpa = 1017.4 + rng.nextGaussian() * 0.01,
            )
            assertNotNull(
                engine.onRoverEpoch(
                    RoverEpochObservations(nowMs, 2451, tRover, roverList),
                    approxLocation = null,
                    imuWindow = imuWindow,
                ),
            )
        }

        val diag = engine.diagnostics
        assertEquals(1018.0, diag.mscloPressureHpa!!, 1e-6)
        assertEquals(50, diag.mscloMaxRadarDbz)
        assertTrue("Expected >= 1 Eastern satellite ray flagged by 3D MRMS storm", diag.radarImpactedSats >= 1)
        assertTrue("Expected MSCLO QNH-calibrated barometer aiding active", diag.baroAidingActive)
        assertTrue("Expected live ZWD telemetry populated", (diag.mscloZwdCm ?: 0.0) in 2.0..10.0)

        val rts = engine.computeRtsSmoothedEstimate()!!
        val (dE, dN, _) = GeodeticErrorCalculator.enuDeltaMeters(
            trueLat,
            trueLon,
            trueH,
            rts.latitudeDeg,
            rts.longitudeDeg,
            rts.altitudeEllipsoidalM!!,
        )
        val hzErr = hypot(dE, dN)
        assertTrue("Expected MSCLO-aided 20s 2D error < 0.35 m (got $hzErr m)", hzErr < 0.35)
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
