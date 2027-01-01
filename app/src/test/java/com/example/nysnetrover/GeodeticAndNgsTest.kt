package com.example.nysnetrover

import com.example.nysnetrover.data.NgsDatasheetClient
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.SolutionState
import com.example.nysnetrover.gnss.SurveyDatum
import com.example.nysnetrover.gnss.SurveyMark
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.time.Instant

class GeodeticAndNgsTest {

    @Test
    fun zeroOffsetInMatchingNad83FrameProducesZeroError() {
        val mark = SurveyMark(
            pid = "KU4574",
            name = "02E 17N",
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            ellipsoidalHeightM = 12.500,
            referenceFrame = "NAD 83(2011)",
            posSource = "ADJUSTED",
            condition = "GOOD",
            satUse = true,
        )
        val estimate = PositionEstimate(
            state = SolutionState.SOLUTION_AVAILABLE,
            timestampMs = Instant.parse("2026-12-29T12:00:00Z").toEpochMilli(),
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            altitudeEllipsoidalM = 12.500,
            horizontalAccuracyM = 0.02f,
            note = "RTK",
            frame = PositionFrame.NAD83_2011,
        )

        val err = GeodeticErrorCalculator.computeError(estimate, mark)
        assertNotNull(err)
        assertFalse(err!!.datumTransformApplied)
        assertEquals(0.0, err.deltaNorthM, 1e-6)
        assertEquals(0.0, err.deltaEastM, 1e-6)
        assertEquals(0.0, err.deltaUpM!!, 1e-6)
        assertEquals(0.0, err.horizontalErrorM, 1e-6)
        assertEquals(0.0, err.error3dM!!, 1e-6)
    }

    @Test
    fun noaaNybpOfficialItrfToNad83TransformRemovesDatumShift() {
        // Official NOAA CORS Battery Park (NYBP, PID DM4134) coordinates:
        // NAD 83(2011) epoch 2010.0: 40 42 03.81689 N, 74 00 51.54899 W, h = -14.432 m
        // ITRF2014     epoch 2010.0: 40 42 03.84919 N, 74 00 51.56347 W, h = -15.685 m
        val nybpMark = SurveyMark(
            pid = "DM4134",
            name = "BATTERY PARK CORS ARP",
            latitudeDeg = 40.0 + (42.0 / 60.0) + (3.81689 / 3600.0),
            longitudeDeg = -(74.0 + (0.0 / 60.0) + (51.54899 / 3600.0)),
            ellipsoidalHeightM = -14.432,
            referenceFrame = "NAD 83(2011)",
            epoch = "2010.00",
            posSource = "ADJUSTED",
            condition = "GOOD",
            satUse = true,
        )
        val observedAt2010Itrf = PositionEstimate(
            state = SolutionState.UNCORRECTED,
            timestampMs = Instant.parse("2010-01-01T00:00:00Z").toEpochMilli(),
            latitudeDeg = 40.0 + (42.0 / 60.0) + (3.84919 / 3600.0),
            longitudeDeg = -(74.0 + (0.0 / 60.0) + (51.56347 / 3600.0)),
            altitudeEllipsoidalM = -15.685,
            horizontalAccuracyM = 0.01f,
            note = "Official ITRF2014",
            frame = PositionFrame.WGS84_ITRF,
        )

        val err = GeodeticErrorCalculator.computeError(observedAt2010Itrf, nybpMark)!!
        assertTrue(err.datumTransformApplied)
        // Without transform this is ~1.05 m horizontal & -1.25 m vertical;
        // with EPSG:10334 transform residual vs official ITRF2014 is < 5 mm!
        assertEquals(0.0, err.horizontalErrorM, 0.005)
        assertEquals(0.0, err.deltaUpM!!, 0.005)
    }

    @Test
    fun nyc2026Wgs84TransformAppliesExpected126cmShift() {
        val mark = SurveyMark(
            pid = "KU4574",
            name = "02E 17N",
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            ellipsoidalHeightM = 10.000,
            referenceFrame = "NAD 83(2011)",
            posSource = "ADJUSTED",
            condition = "GOOD",
        )
        // If phone reports identical numeric lat/lon/h in WGS84 at late 2026,
        // transforming WGS84 -> NAD 83(2011) shifts it ~1.10 m South, ~0.62 m East, ~1.24 m Up
        val sameNumbersInWgs84 = PositionEstimate(
            state = SolutionState.UNCORRECTED,
            timestampMs = Instant.parse("2026-12-28T00:00:00Z").toEpochMilli(),
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            altitudeEllipsoidalM = 10.000,
            horizontalAccuracyM = 1.0f,
            note = "Test",
            frame = PositionFrame.WGS84_ITRF,
        )
        val err = GeodeticErrorCalculator.computeError(sameNumbersInWgs84, mark)!!
        assertTrue(err.datumTransformApplied)
        assertEquals(-1.10, err.deltaNorthM, 0.03)
        assertEquals(+0.62, err.deltaEastM, 0.03)
        assertEquals(+1.24, err.deltaUpM!!, 0.03)
        assertEquals(1.26, err.horizontalErrorM, 0.03)
    }

    @Test
    fun antennaUpOffsetIsCompensatedInVerticalError() {
        val mark = SurveyMark(
            pid = "KU4574",
            name = "02E 17N",
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            ellipsoidalHeightM = 10.000,
            antennaOffsetUpM = 1.500, // Phone held 1.5 m above the brass disk
            referenceFrame = "NAD 83(2011)",
            posSource = "ADJUSTED",
            condition = "GOOD",
        )
        val estimate = PositionEstimate(
            state = SolutionState.SOLUTION_AVAILABLE,
            timestampMs = Instant.parse("2026-12-29T12:00:00Z").toEpochMilli(),
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            altitudeEllipsoidalM = 11.520, // +0.02 m vertical error after 1.5 m antenna height
            horizontalAccuracyM = 0.02f,
            note = "Test",
            frame = PositionFrame.NAD83_2011,
        )

        val err = GeodeticErrorCalculator.computeError(estimate, mark)!!
        assertEquals(0.020, err.deltaUpM!!, 1e-3)
        assertEquals(0.0, err.horizontalErrorM, 1e-3)
        assertEquals(0.020, err.error3dM!!, 1e-3)
    }

    @Test
    fun datasheetDatumClassificationAndWarningsWorkCorrectly() {
        assertEquals(SurveyDatum.NAD83_2011, SurveyDatum.fromDatasheet("NAD 83(2011)"))
        assertEquals(SurveyDatum.NAD83_HARN_OR_NSRS, SurveyDatum.fromDatasheet("NAD 83(1996)"))
        assertEquals(SurveyDatum.NAD83_1986, SurveyDatum.fromDatasheet("NAD 83(1986)"))
        assertEquals(SurveyDatum.WGS84_OR_ITRF, SurveyDatum.fromDatasheet("ITRF2014"))
        assertEquals(SurveyDatum.WGS84_OR_ITRF, SurveyDatum.fromDatasheet("WGS 84"))
        assertEquals(SurveyDatum.NAD27, SurveyDatum.fromDatasheet("NAD 27"))
        assertEquals(SurveyDatum.UNKNOWN, SurveyDatum.fromDatasheet(""))

        // NAD 27 must NOT apply the NAD 83 Helmert transform
        val nad27Mark = SurveyMark(
            pid = "OLD001",
            name = "OLD",
            latitudeDeg = 40.74,
            longitudeDeg = -73.95,
            referenceFrame = "NAD 27",
            posSource = "ADJUSTED",
        )
        val obs = PositionEstimate(
            state = SolutionState.UNCORRECTED,
            timestampMs = Instant.parse("2026-12-29T12:00:00Z").toEpochMilli(),
            latitudeDeg = 40.74,
            longitudeDeg = -73.95,
            altitudeEllipsoidalM = 15.0,
            horizontalAccuracyM = 2.0f,
            note = "Test",
            frame = PositionFrame.WGS84_ITRF,
        )
        val nad27Err = GeodeticErrorCalculator.computeError(obs, nad27Mark)!!
        assertFalse(nad27Err.datumTransformApplied)
        assertTrue(nad27Err.warnings.any { it.contains("NAD 27") })
    }

    @Test
    fun scaledMarkAddsQualityWarningAndHandlesMissingHeight() {
        val mark = SurveyMark(
            pid = "KU1046",
            name = "D 348",
            latitudeDeg = 40.74,
            longitudeDeg = -73.95,
            ellipsoidalHeightM = null,
            referenceFrame = "NAD 83(1986)",
            posSource = "SCALED",
            condition = "GOOD",
        )
        val estimate = PositionEstimate(
            state = SolutionState.UNCORRECTED,
            timestampMs = Instant.parse("2026-12-29T12:00:00Z").toEpochMilli(),
            latitudeDeg = 40.74,
            longitudeDeg = -73.95,
            altitudeEllipsoidalM = 15.0,
            horizontalAccuracyM = 3.0f,
            note = "Test",
            frame = PositionFrame.WGS84_ITRF,
        )

        val err = GeodeticErrorCalculator.computeError(estimate, mark)!!
        assertNull(err.deltaUpM)
        assertNull(err.error3dM)
        assertTrue(err.datumTransformApplied)
        assertTrue(err.warnings.any { it.contains("SCALED") })
        assertTrue(err.warnings.any { it.contains("NAD 83(1986)") })
    }

    @Test
    fun sessionSummaryComputesRmsAndMeans() {
        val mark = SurveyMark(
            pid = "TEST01",
            name = "TEST",
            latitudeDeg = 40.74844,
            longitudeDeg = -73.98566,
            ellipsoidalHeightM = 10.0,
            referenceFrame = "NAD 83(2011)",
            posSource = "ADJUSTED",
        )
        val e1 = GeodeticErrorCalculator.computeError(
            PositionEstimate(
                SolutionState.SOLUTION_AVAILABLE,
                1L,
                40.74844,
                -73.98566,
                10.0,
                0.1f,
                "",
                PositionFrame.NAD83_2011,
            ),
            mark.copy(antennaOffsetNorthM = -3.0, antennaOffsetEastM = -4.0), // => dN=+3, dE=+4, hz=5
        )!!
        val e2 = GeodeticErrorCalculator.computeError(
            PositionEstimate(
                SolutionState.SOLUTION_AVAILABLE,
                2L,
                40.74844,
                -73.98566,
                10.0,
                0.1f,
                "",
                PositionFrame.NAD83_2011,
            ),
            mark.copy(antennaOffsetNorthM = 0.0, antennaOffsetEastM = 0.0), // => dN=0, dE=0, hz=0
        )!!

        val summary = GeodeticErrorCalculator.summarizeSession(listOf(e1, e2))!!
        assertEquals(2, summary.sampleCount)
        assertEquals(1.5, summary.meanNorthM, 1e-6)
        assertEquals(2.0, summary.meanEastM, 1e-6)
        assertEquals(5.0, summary.maxHorizontalErrorM, 1e-6)
        assertEquals(0.0, summary.minHorizontalErrorM, 1e-6)
        assertEquals(3.5355339, summary.horizontalRmsM, 1e-4)
    }

    @Test
    fun recoveredAndFoundFilterAcceptsAnyRecoveryYearAndExcludesNotFound() {
        assertTrue(NgsDatasheetClient.isRecoveredAndFound("20260604", "GOOD"))
        assertTrue(NgsDatasheetClient.isRecoveredAndFound("1988", "GOOD"))
        assertTrue(NgsDatasheetClient.isRecoveredAndFound("1954", "MONUMENTED"))
        assertTrue(NgsDatasheetClient.isRecoveredAndFound("20100512", "POOR"))
        assertTrue(NgsDatasheetClient.isRecoveredAndFound("1999", "FIRST OBSERVED"))
        assertFalse(NgsDatasheetClient.isRecoveredAndFound("20230120", "MARK NOT FOUND"))
        assertFalse(NgsDatasheetClient.isRecoveredAndFound("20230120", "not found"))
        assertFalse(NgsDatasheetClient.isRecoveredAndFound("UNK", "GOOD"))
        assertFalse(NgsDatasheetClient.isRecoveredAndFound("", "GOOD"))
    }
}
