package com.example.nysnetrover

import com.example.nysnetrover.data.UnknownPointSurveyCodec
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.KnownMarkReference
import com.example.nysnetrover.gnss.NyspLongIslandProjection
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.ReferenceInputFormat
import com.example.nysnetrover.gnss.SolutionState
import com.example.nysnetrover.gnss.SurveyMark
import com.example.nysnetrover.gnss.UnknownPointAnalyzer
import com.example.nysnetrover.gnss.UnknownPointSample
import com.example.nysnetrover.gnss.UnknownPointTest
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.time.Instant
import kotlin.math.sqrt

class UnknownPointSurveyTest {

    @Test
    fun ecefToGeodeticRoundTripMatchesSubMillimeter() {
        val lat = 40.74215678
        val lon = -73.88421234
        val h = 14.325

        val ecef = GeodeticErrorCalculator.geodeticToEcef(lat, lon, h, useWgs84Ellipsoid = false)
        val (outLat, outLon, outH) = GeodeticErrorCalculator.ecefToGeodetic(ecef, useWgs84Ellipsoid = false)

        assertEquals(lat, outLat, 1e-9)
        assertEquals(lon, outLon, 1e-9)
        assertEquals(h, outH, 1e-4)
    }

    @Test
    fun monumentConversionMatchesDirectMarkErrorWithAntennaOffset() {
        val markLat = 40.74215678
        val markLon = -73.88421234
        val markH = 12.500
        val offN = 0.15
        val offE = -0.08
        val offU = 1.35

        // Place observed antenna at mark + antenna offset + true error (dN=+0.20, dE=-0.10, dU=+0.05)
        val markEcef = GeodeticErrorCalculator.geodeticToEcef(markLat, markLon, markH)
        val totalDelta = GeodeticErrorCalculator.enuToEcefDelta(
            originLatDeg = markLat,
            originLonDeg = markLon,
            eastM = offE - 0.10,
            northM = offN + 0.20,
            upM = offU + 0.05,
        )
        val (antLat, antLon, antH) = GeodeticErrorCalculator.ecefToGeodetic(
            GeodeticErrorCalculator.Ecef(
                markEcef.x + totalDelta.x,
                markEcef.y + totalDelta.y,
                markEcef.z + totalDelta.z,
            ),
        )

        val tsMs = Instant.parse("2026-12-29T18:00:00Z").toEpochMilli()
        val antennaEstimate = PositionEstimate(
            state = SolutionState.SOLUTION_AVAILABLE,
            timestampMs = tsMs,
            latitudeDeg = antLat,
            longitudeDeg = antLon,
            altitudeEllipsoidalM = antH,
            horizontalAccuracyM = 0.10f,
            note = "FLOAT_RTK",
            frame = PositionFrame.NAD83_2011,
        )

        val markWithOffset = SurveyMark(
            pid = "QNS1",
            name = "Queens Mark 1",
            latitudeDeg = markLat,
            longitudeDeg = markLon,
            ellipsoidalHeightM = markH,
            referenceFrame = "NAD 83(2011)",
            posSource = "ADJUSTED",
            condition = "GOOD",
            antennaOffsetNorthM = offN,
            antennaOffsetEastM = offE,
            antennaOffsetUpM = offU,
        )
        val directErr = GeodeticErrorCalculator.computeError(antennaEstimate, markWithOffset)!!

        // Convert to monument coordinate (removing antenna offset), then compare against zero-offset mark
        val monCoord = GeodeticErrorCalculator.toNad83MonumentCoordinate(
            estimate = antennaEstimate,
            antennaOffsetNorthM = offN,
            antennaOffsetEastM = offE,
            antennaOffsetUpM = offU,
        )
        assertFalse(monCoord.datumTransformApplied)

        val monEstimate = antennaEstimate.copy(
            latitudeDeg = monCoord.latitudeDeg,
            longitudeDeg = monCoord.longitudeDeg,
            altitudeEllipsoidalM = monCoord.ellipsoidalHeightM,
        )
        val zeroOffsetMark = markWithOffset.copy(
            antennaOffsetNorthM = 0.0,
            antennaOffsetEastM = 0.0,
            antennaOffsetUpM = 0.0,
        )
        val monErr = GeodeticErrorCalculator.computeError(monEstimate, zeroOffsetMark)!!

        assertEquals(0.20, monErr.deltaNorthM, 1e-3)
        assertEquals(-0.10, monErr.deltaEastM, 1e-3)
        assertEquals(0.05, monErr.deltaUpM!!, 1e-3)
        assertEquals(directErr.deltaNorthM, monErr.deltaNorthM, 1e-3)
        assertEquals(directErr.deltaEastM, monErr.deltaEastM, 1e-3)
        assertEquals(directErr.deltaUpM!!, monErr.deltaUpM, 1e-3)
    }

    @Test
    fun nyspLongIslandProjectionOriginAndQueensRoundTrip() {
        // Projection origin: 40°10'00" N, 74°00'00" W -> E = 300,000 m (984,250 ftUS), N = 0
        val originM = NyspLongIslandProjection.geodeticToMeters(40.0 + 10.0 / 60.0, -74.0)
        assertEquals(300_000.0, originM.easting, 1e-6)
        assertEquals(0.0, originM.northing, 1e-6)

        val originFt = NyspLongIslandProjection.geodeticToUsFeet(40.0 + 10.0 / 60.0, -74.0)
        assertEquals(984_250.0, originFt.easting, 1e-5)
        assertEquals(0.0, originFt.northing, 1e-5)

        // Empire State Building coordinate round-trip
        val nycLat = 40.74844
        val nycLon = -73.98566
        val nycFt = NyspLongIslandProjection.geodeticToUsFeet(nycLat, nycLon)
        // It sits around E ~ 988,200 ftUS, N ~ 212,000 ftUS in EPSG:2263
        assertTrue("Unexpected easting: ${nycFt.easting}", nycFt.easting in 987_500.0..989_000.0)
        assertTrue("Unexpected northing: ${nycFt.northing}", nycFt.northing in 211_000.0..213_000.0)

        val (invLat, invLon) = NyspLongIslandProjection.usFeetToGeodetic(nycFt.easting, nycFt.northing)
        assertEquals(nycLat, invLat, 1e-9)
        assertEquals(nycLon, invLon, 1e-9)
    }

    @Test
    fun angleParserHandlesDecimalDegreesAndDms() {
        assertEquals(40.74215678, NyspLongIslandProjection.parseAngleDegrees("40.74215678", false)!!, 1e-8)
        assertEquals(-73.88421234, NyspLongIslandProjection.parseAngleDegrees("-73.88421234", true)!!, 1e-8)
        assertEquals(
            40.0 + 44.0 / 60.0 + 31.764 / 3600.0,
            NyspLongIslandProjection.parseAngleDegrees("40°44'31.764\"N", false)!!,
            1e-9,
        )
        assertEquals(
            -(73.0 + 53.0 / 60.0 + 3.164 / 3600.0),
            NyspLongIslandProjection.parseAngleDegrees("73 53 03.164 W", true)!!,
            1e-9,
        )
        assertEquals(
            -(73.0 + 53.0 / 60.0 + 3.164 / 3600.0),
            NyspLongIslandProjection.parseAngleDegrees("-73 53 03.164", true)!!,
            1e-9,
        )
        assertNull(NyspLongIslandProjection.parseAngleDegrees("73 53 03 W", false))
        assertNull(NyspLongIslandProjection.parseAngleDegrees("40 65 00 N", false))
    }

    @Test
    fun fiveSamplePrecisionAndPostHocAccuracyComputation() {
        val centerLat = 40.74215678
        val centerLon = -73.88421234
        val centerH = 15.000

        // Construct 5 samples symmetrically around the center:
        // (0,0,0), (+0.10 N, 0, +0.05 U), (-0.10 N, 0, -0.05 U), (0, +0.10 E, 0), (0, -0.10 E, 0)
        val offsets = listOf(
            Triple(0.0, 0.0, 0.0),
            Triple(0.0, 0.10, 0.05),
            Triple(0.0, -0.10, -0.05),
            Triple(0.10, 0.0, 0.0),
            Triple(-0.10, 0.0, 0.0),
        )
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(centerLat, centerLon, centerH)
        val baseTs = Instant.parse("2026-12-29T18:00:00Z").toEpochMilli()

        val samples = offsets.mapIndexed { idx, (dE, dN, dU) ->
            val delta = GeodeticErrorCalculator.enuToEcefDelta(centerLat, centerLon, dE, dN, dU)
            val (lat, lon, h) = GeodeticErrorCalculator.ecefToGeodetic(
                GeodeticErrorCalculator.Ecef(baseEcef.x + delta.x, baseEcef.y + delta.y, baseEcef.z + delta.z),
            )
            UnknownPointSample(
                sampleIndex = idx + 1,
                startedAtMs = baseTs + idx * 35_000L,
                completedAtMs = baseTs + idx * 35_000L + 30_000L,
                durationSec = 30,
                epochCount = 30,
                solverMode = "FLOAT_RTK",
                originalFrame = PositionFrame.NAD83_2011,
                convergedEpochs = 30,
                matchedSats = 12,
                ddCodePairs = 18,
                ddPhasePairs = 16,
                estimatedHzSigmaM = 0.08,
                antennaLatDeg = lat,
                antennaLonDeg = lon,
                antennaEllipHeightM = h,
                monumentLatNad83Deg = lat,
                monumentLonNad83Deg = lon,
                monumentEllipHeightNad83M = h,
                datumTransformApplied = false,
            )
        }

        val testNoRef = UnknownPointTest(
            id = "test-qns-1",
            pointName = "QNS-MON-104",
            notes = "Queens Blvd & 43rd St",
            createdAtMs = baseTs,
            completedAtMs = baseTs + 170_000L,
            targetSampleCount = 5,
            sampleDurationSec = 30,
            resetFilterBetweenSamples = true,
            dynamicsMode = "STATIC",
            antennaOffsetUpM = 1.30,
            samples = samples,
        )

        val precision = UnknownPointAnalyzer.computePrecision(testNoRef)
        assertNotNull(precision)
        assertEquals(5, precision!!.sampleCount)
        assertEquals(centerLat, precision.meanLatNad83Deg, 1e-8)
        assertEquals(centerLon, precision.meanLonNad83Deg, 1e-8)
        assertEquals(centerH, precision.meanEllipHeightNad83M!!, 1e-4)

        // Expected stdN = stdE = sqrt((0.10^2 + 0.10^2) / 4) = sqrt(0.005)
        val expectedStd = sqrt(0.005)
        assertEquals(expectedStd, precision.stdDevNorthM!!, 1e-4)
        assertEquals(expectedStd, precision.stdDevEastM!!, 1e-4)
        assertEquals(0.10, precision.drms2dM!!, 1e-4)
        assertEquals(0.20, precision.twoDrms95M!!, 1e-4)
        assertEquals(0.10, precision.maxOffsetFromMean2dM, 1e-4)
        assertEquals(0.20, precision.maxPairwiseSpread2dM, 1e-4)
        assertEquals(5, precision.floatRtkCount)
        assertNull(UnknownPointAnalyzer.computeAccuracy(testNoRef))

        // Now simulate Queens Topographical Office providing official coordinates in NYSP LI US ft
        // shifted so our mean is +0.12 m North, -0.05 m East, +0.08 m Up relative to the official mark.
        val truthDelta = GeodeticErrorCalculator.enuToEcefDelta(centerLat, centerLon, 0.05, -0.12, -0.08)
        val (truthLat, truthLon, truthH) = GeodeticErrorCalculator.ecefToGeodetic(
            GeodeticErrorCalculator.Ecef(
                baseEcef.x + truthDelta.x,
                baseEcef.y + truthDelta.y,
                baseEcef.z + truthDelta.z,
            ),
        )
        // Round-trip truth through NYSP Long Island US Survey Feet (EPSG:2263)
        val truthFt = NyspLongIslandProjection.geodeticToUsFeet(truthLat, truthLon)
        val (refLatFromNysp, refLonFromNysp) = NyspLongIslandProjection.usFeetToGeodetic(
            truthFt.easting,
            truthFt.northing,
        )

        val verifiedTest = testNoRef.copy(
            knownReference = KnownMarkReference(
                officialMarkId = "QNS-TOPO-412",
                sourceNote = "Queens County Topographical Bureau",
                referenceFrame = "NAD 83(2011)",
                latitudeDeg = refLatFromNysp,
                longitudeDeg = refLonFromNysp,
                ellipsoidalHeightM = truthH,
                inputFormat = ReferenceInputFormat.NYSP_LI_US_FEET,
                originalInputSummary = "NYSP LI ftUS",
            ),
        )

        val accuracy = UnknownPointAnalyzer.computeAccuracy(verifiedTest)
        assertNotNull(accuracy)
        assertEquals(0.12, accuracy!!.meanMetrics.deltaNorthM, 1e-3)
        assertEquals(-0.05, accuracy.meanMetrics.deltaEastM, 1e-3)
        assertEquals(0.08, accuracy.meanMetrics.deltaUpM!!, 1e-3)
        assertEquals(0.13, accuracy.meanMetrics.horizontalErrorM, 1e-3)
        assertEquals(5, accuracy.sampleErrors.size)
        // True 2D RMSE across the 5 samples: sqrt((0.13^2 + (0.22^2+0.05^2) + (0.02^2+0.05^2) + (0.12^2+0.05^2) + (0.12^2+0.15^2)) / 5)
        // = sqrt(0.0169 + 0.0080) = sqrt(0.0249) ~ 0.1578 m
        assertEquals(sqrt(0.0249), accuracy.trueHorizontalRmseM, 1e-3)

        // Tight symmetric 5-sample cluster should discard 0 samples under BFT quorum
        assertNotNull(precision.bftConsensus)
        assertFalse(precision.bftConsensus!!.hasDiscardedOutliers)
        assertEquals(5, precision.bftConsensus.quorumCount)

        // Verify CSV export contains header + 5 SAMPLE rows + 1 SUMMARY row + 1 BFT_SUMMARY row
        val csv = UnknownPointSurveyCodec.exportTestsToCsv(listOf(verifiedTest))
        val lines = csv.trim().lines()
        assertEquals(8, lines.size)
        assertTrue(lines[0].startsWith("row_type,test_id,point_name,"))
        assertEquals(5, lines.count { it.startsWith("SAMPLE,") })
        assertEquals(1, lines.count { it.startsWith("SUMMARY,") })
        assertEquals(1, lines.count { it.startsWith("BFT_SUMMARY,") })
        assertTrue(lines.last().contains("QNS-TOPO-412"))
    }

    @Test
    fun bftSpatialConsensusDiscardsMultipathSpikeAndImprovesAccuracy() {
        // Reproduces real LIC field scenario (QNS-PT-1836): 4 clustered samples + 1 Byzantine 3.55 m spike on Sample #3
        val trueLat = 40.741046948
        val trueLon = -73.960856595
        val trueH = -26.5
        val baseEcef = GeodeticErrorCalculator.geodeticToEcef(trueLat, trueLon, trueH)
        val baseTs = Instant.parse("2026-12-29T18:36:00Z").toEpochMilli()

        // 4 clean samples clustered near (-0.15..+0.25 m) and Sample #3 spiked by (+3.2 m N, +3.0 m E)
        val offsets = listOf(
            Triple(-0.20, -0.35, -0.40),
            Triple(-0.45, -0.25, 0.30),
            Triple(3.00, 3.20, 0.10), // Byzantine multipath spike (Sample #3)
            Triple(0.15, 0.25, 0.10),
            Triple(0.20, 0.15, 0.20),
        )

        val samples = offsets.mapIndexed { idx, (dE, dN, dU) ->
            val delta = GeodeticErrorCalculator.enuToEcefDelta(trueLat, trueLon, dE, dN, dU)
            val (lat, lon, h) = GeodeticErrorCalculator.ecefToGeodetic(
                GeodeticErrorCalculator.Ecef(baseEcef.x + delta.x, baseEcef.y + delta.y, baseEcef.z + delta.z),
            )
            UnknownPointSample(
                sampleIndex = idx + 1,
                startedAtMs = baseTs + idx * 65_000L,
                completedAtMs = baseTs + idx * 65_000L + 60_000L,
                durationSec = 60,
                epochCount = 60,
                solverMode = "FLOAT_RTK",
                originalFrame = PositionFrame.NAD83_2011,
                convergedEpochs = 60,
                matchedSats = 12,
                ddCodePairs = 16,
                ddPhasePairs = 12,
                estimatedHzSigmaM = 0.45,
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
            id = "bft-qns-1836",
            pointName = "QNS-PT-1836",
            createdAtMs = baseTs,
            completedAtMs = baseTs + 325_000L,
            targetSampleCount = 5,
            sampleDurationSec = 60,
            resetFilterBetweenSamples = true,
            dynamicsMode = "STATIC",
            samples = samples,
            knownReference = KnownMarkReference(
                officialMarkId = "QNS-OFFICIAL",
                referenceFrame = "NAD 83(2011)",
                latitudeDeg = trueLat,
                longitudeDeg = trueLon,
                ellipsoidalHeightM = trueH,
            ),
        )

        val precision = UnknownPointAnalyzer.computePrecision(test)!!
        val bft = precision.bftConsensus
        assertNotNull(bft)
        assertTrue(bft!!.hasDiscardedOutliers)
        assertEquals(listOf(3), bft.discardedSampleIndices)
        assertEquals(4, bft.quorumCount)
        assertEquals(1, bft.maxFaultsTolerated)
        assertTrue(precision.sampleResiduals.first { it.sampleIndex == 3 }.isBftOutlier)
        assertFalse(precision.sampleResiduals.first { it.sampleIndex == 4 }.isBftOutlier)

        // Precision DRMS should tighten dramatically after discarding Sample #3
        assertTrue(
            "Expected BFT DRMS (${bft.drms2dM}) << raw DRMS (${precision.drms2dM})",
            bft.drms2dM!! < 0.50 && precision.drms2dM!! > 1.80,
        )

        // True accuracy vs official mark should improve from ~0.82 m (raw) to < 0.15 m (BFT consensus)
        val accuracy = UnknownPointAnalyzer.computeAccuracy(test)!!
        assertNotNull(accuracy.consensusMetrics)
        assertTrue(
            "Expected raw mean error > 0.70 m (got ${accuracy.meanMetrics.horizontalErrorM})",
            accuracy.meanMetrics.horizontalErrorM > 0.70,
        )
        assertTrue(
            "Expected BFT consensus error < 0.15 m (got ${accuracy.consensusMetrics!!.horizontalErrorM})",
            accuracy.consensusMetrics.horizontalErrorM < 0.15,
        )
    }

    @Test
    fun buildSampleFromEpochsPrefersFinalConvergedFloatRtkAndAveragesUncorrected() {
        val baseTs = Instant.parse("2026-12-29T18:00:00Z").toEpochMilli()
        val mixed = listOf(
            UnknownPointAnalyzer.CapturedSampleEpoch(
                estimate = PositionEstimate(
                    state = SolutionState.UNCORRECTED,
                    timestampMs = baseTs,
                    latitudeDeg = 40.74000,
                    longitudeDeg = -73.88000,
                    altitudeEllipsoidalM = 10.0,
                    horizontalAccuracyM = 5.0f,
                    note = "Raw",
                    frame = PositionFrame.WGS84_ITRF,
                ),
                solverMode = "UNCORRECTED",
                convergedEpochs = 0,
                matchedSats = 0,
                ddCodePairs = 0,
                ddPhasePairs = 0,
                estimatedHzSigmaM = 5.0,
            ),
            UnknownPointAnalyzer.CapturedSampleEpoch(
                estimate = PositionEstimate(
                    state = SolutionState.SOLUTION_AVAILABLE,
                    timestampMs = baseTs + 10_000L,
                    latitudeDeg = 40.74210,
                    longitudeDeg = -73.88420,
                    altitudeEllipsoidalM = 15.0,
                    horizontalAccuracyM = 0.40f,
                    note = "Float early",
                    frame = PositionFrame.NAD83_2011,
                ),
                solverMode = "FLOAT_RTK",
                convergedEpochs = 10,
                matchedSats = 10,
                ddCodePairs = 14,
                ddPhasePairs = 12,
                estimatedHzSigmaM = 0.40,
            ),
            UnknownPointAnalyzer.CapturedSampleEpoch(
                estimate = PositionEstimate(
                    state = SolutionState.SOLUTION_AVAILABLE,
                    timestampMs = baseTs + 30_000L,
                    latitudeDeg = 40.74215,
                    longitudeDeg = -73.88425,
                    altitudeEllipsoidalM = 15.2,
                    horizontalAccuracyM = 0.09f,
                    note = "Float converged",
                    frame = PositionFrame.NAD83_2011,
                ),
                solverMode = "FLOAT_RTK",
                convergedEpochs = 30,
                matchedSats = 11,
                ddCodePairs = 16,
                ddPhasePairs = 15,
                estimatedHzSigmaM = 0.09,
            ),
        )

        val sample = UnknownPointAnalyzer.buildSampleFromEpochs(
            sampleIndex = 1,
            startedAtMs = baseTs,
            completedAtMs = baseTs + 30_000L,
            epochs = mixed,
        )!!
        assertEquals("FLOAT_RTK", sample.solverMode)
        assertEquals(2, sample.epochCount)
        // Primary coordinate should be the final converged FLOAT_RTK epoch
        assertEquals(40.74215, sample.monumentLatNad83Deg, 1e-8)
        assertEquals(-73.88425, sample.monumentLonNad83Deg, 1e-8)
        // Epoch mean should be midpoint between early and converged FLOAT_RTK epochs
        assertEquals(40.742125, sample.epochMeanLatNad83Deg!!, 1e-6)
        assertEquals(-73.884225, sample.epochMeanLonNad83Deg!!, 1e-6)
    }
}
