package com.example.nysnetrover

import com.example.nysnetrover.capture.CaptureSessionWriter
import com.example.nysnetrover.capture.CaptureUncertainty
import com.example.nysnetrover.capture.CapturedPhoto
import com.example.nysnetrover.capture.PhotoGeotagger
import com.example.nysnetrover.capture.TrajectoryPoint
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class CaptureGeotagTest {
    private val lat = 40.7046
    private val lon = -74.0104
    private val sec = 1_000_000_000L

    private fun point(tSec: Double, eastM: Double, sigmaM: Double = 0.5): TrajectoryPoint {
        val o = GeodeticErrorCalculator.geodeticToEcef(lat, lon, -25.0)
        val d = GeodeticErrorCalculator.enuToEcefDelta(lat, lon, eastM, 0.0, 0.0)
        val v = sigmaM * sigmaM
        return TrajectoryPoint(
            (tSec * sec).toLong(), 0L, o.x + d.x, o.y + d.y, o.z + d.z,
            Array(3) { r -> DoubleArray(3) { c -> if (r == c) v else 0.0 } }, "FLOAT_RTK",
        )
    }

    private fun eastOf(p: com.example.nysnetrover.capture.PhotoPosition): Double =
        GeodeticErrorCalculator.enuDeltaMeters(
            lat, lon, -25.0, p.latitudeDeg, p.longitudeDeg, p.ellipsoidalHeightM,
        ).first

    @Test
    fun interpolatesBetweenEpochsAtWalkingSpeed() {
        val path = listOf(point(10.0, 0.0), point(11.0, 1.4), point(12.0, 2.8))
        val p = PhotoGeotagger.positionAt(path, (11.25 * sec).toLong())
        assertNotNull(p)
        assertEquals(1.75, eastOf(p!!), 0.001)
        assertEquals(0.25, p.nearestEpochSec, 1e-6)
    }

    @Test
    fun exactEpochReturnsThatEpoch() {
        val path = listOf(point(10.0, 0.0), point(11.0, 1.4))
        assertEquals(1.4, eastOf(PhotoGeotagger.positionAt(path, 11 * sec)!!), 0.001)
    }

    @Test
    fun refusesToExtrapolateOrBridgeOutages() {
        val path = listOf(point(10.0, 0.0), point(11.0, 1.4), point(20.0, 9.0))
        assertNull(PhotoGeotagger.positionAt(path, 9 * sec))
        assertNull(PhotoGeotagger.positionAt(path, 21 * sec))
        assertNull(PhotoGeotagger.positionAt(path, 15 * sec))
        assertNull(PhotoGeotagger.positionAt(emptyList(), 15 * sec))
    }

    @Test
    fun sigmaIsInflatedAndFloored() {
        val loose = PhotoGeotagger.positionAt(listOf(point(1.0, 0.0, 0.5)), sec)!!
        assertEquals(0.5 * CaptureUncertainty.SIGMA_INFLATION, loose.sigmaEastM, 1e-6)
        assertEquals(0.5 * CaptureUncertainty.SIGMA_INFLATION, loose.sigmaNorthM, 1e-6)
        val overconfident = PhotoGeotagger.positionAt(listOf(point(1.0, 0.0, 0.05)), sec)!!
        assertEquals(CaptureUncertainty.MIN_SIGMA_HORIZONTAL_AXIS_M, overconfident.sigmaEastM, 1e-9)
        assertEquals(CaptureUncertainty.MIN_SIGMA_UP_M, overconfident.sigmaUpM, 1e-9)
    }

    @Test
    fun recoversAnUnfinishedSessionFromItsLivePath() {
        val dir = File.createTempFile("session", "").let { it.delete(); it.mkdirs(); it }
        File(dir, "path_live.csv").writeText(
            CaptureSessionWriter.PATH_HEADER +
                CaptureSessionWriter.pathLine(point(10.0, 0.0)) +
                CaptureSessionWriter.pathLine(point(11.0, 1.4)),
        )
        File(dir, "photos.jsonl").writeText(
            "{\"file\":\"IMG_00001.jpg\",\"midExposureNs\":${(10.5 * sec).toLong()}}\n" +
                "{\"file\":\"IMG_00002.jpg\",\"midExposureNs\":${99 * sec}}\n",
        )

        val (positioned, total) = CaptureSessionWriter.recoverSession(dir)!!
        assertEquals(1, positioned)
        assertEquals(2, total)
        val rows = File(dir, CaptureSessionWriter.RECOVERED_REFERENCE).readLines().filter { it.isNotBlank() }
        assertEquals(3, rows.size)
        assertEquals(0.7, eastOf(PhotoGeotagger.positionAt(CaptureSessionWriter.readPath(File(dir, "path_live.csv")), (10.5 * sec).toLong())!!), 0.001)
        assertTrue(rows[2].endsWith("NO_POSITION"))
        // A session already rescued is left alone.
        assertNull(CaptureSessionWriter.recoverSession(dir))
        dir.deleteRecursively()
    }

    @Test
    fun midExposureAccountsForExposureAndRollingShutter() {
        assertEquals(1_012_000L, CapturedPhoto.midExposure(1_000_000L, 4_000L, 20_000L))
    }

    @Test
    fun unpositionedPhotoKeepsItsRowWithTheSameColumnCount() {
        val header = CaptureSessionWriter.REFERENCE_HEADER.trim().split(",")
        val blank = CaptureSessionWriter.referenceLine("IMG_00001.jpg", null).trim().split(",")
        val filled = CaptureSessionWriter.referenceLine(
            "IMG_00002.jpg",
            PhotoGeotagger.positionAt(listOf(point(1.0, 0.0)), sec),
        ).trim().split(",")
        assertEquals(header.size, blank.size)
        assertEquals(header.size, filled.size)
        assertEquals("NO_POSITION", blank.last())
    }
}
