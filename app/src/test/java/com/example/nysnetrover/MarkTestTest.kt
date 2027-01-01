package com.example.nysnetrover

import com.example.nysnetrover.capture.MarkFix
import com.example.nysnetrover.capture.MarkReport
import com.example.nysnetrover.capture.MarkSetup
import com.example.nysnetrover.gnss.NyspLongIslandProjection
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.SolutionState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class MarkTestTest {
    private val lat = 40.74
    private val lon = -73.95

    private fun fix(height: Double) = PositionEstimate(
        SolutionState.SOLUTION_AVAILABLE, 0L, lat, lon, height, 1f, "", PositionFrame.NAD83_2011,
    )

    @Test
    fun tripodHeightComesOff() {
        val m = MarkFix.of(fix(-20.0), MarkSetup(antennaUpM = 1.523))!!
        assertEquals(-21.523, m.heightM!!, 1e-4)
        assertEquals(lat, m.latDeg, 1e-9)
    }

    @Test
    fun officialPositionReadsDegreesDmsAndGridFeet() {
        val feet = NyspLongIslandProjection.geodeticToUsFeet(lat, lon)
        val grid = MarkSetup(
            officialNorth = String.format("%,.3f", feet.northing), officialEast = String.format("%,.3f", feet.easting),
        ).officialLatLon()!!
        assertEquals(lat, grid.first, 1e-8)
        assertEquals(lon, grid.second, 1e-8)
        assertEquals(lon, MarkSetup(officialNorth = "40.74", officialEast = "73.95").officialLatLon()!!.second, 1e-12)
        assertEquals(lat, MarkSetup(officialNorth = "40 44 24", officialEast = "73 57 00 W").officialLatLon()!!.first, 1e-9)
        assertNull(MarkSetup(officialNorth = "73.95", officialEast = "40.74").officialLatLon())
        assertNull(MarkSetup(officialNorth = "40.74").officialLatLon())
    }

    @Test
    fun reportSaysWhichIsCloserOnlyWhenItCanTell() {
        val near = MarkFix(lat + 1.0 / 111_050, lon, 0.0)
        val far = MarkFix(lat + 5.0 / 111_050, lon, 0.0)
        val blank = MarkReport.describe(near, far, MarkSetup(antennaUpM = 1.5))
        assertTrue(blank, "4.0" in blank && "can't say which" in blank)
        val known = MarkReport.describe(near, far, MarkSetup(antennaUpM = 1.5, officialNorth = "40.74", officialEast = "-73.95"))
        assertTrue(known, "New model: 1.00 m" in known && "Original: 5.00 m" in known)
        assertTrue("no fix" in MarkReport.describe(near, null, MarkSetup(officialNorth = "40.74", officialEast = "-73.95")))
    }
}
