package com.example.nysnetrover.capture

import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.NyspLongIslandProjection
import com.example.nysnetrover.gnss.PositionEstimate
import java.util.Locale
import kotlin.math.abs
import kotlin.math.hypot

/** What the tripod is standing over, as typed in on the capture screen. */
data class MarkSetup(
    val name: String = "Queens 26741-2018",
    /** Measured from the top of the monument up to the phone's antenna (m). */
    val antennaUpM: Double? = null,
    /** Official position in NAD 83(2011), blank until the Topographical Bureau supplies it. */
    val officialNorth: String = "",
    val officialEast: String = "",
) {
    /**
     * Official latitude and longitude in degrees, or null while either field is blank or unreadable.
     * Numbers over 1,000 are read as New York Long Island grid feet (EPSG:2263), northing first.
     */
    fun officialLatLon(): Pair<Double, Double>? {
        val n = officialNorth.replace(",", "").trim()
        val e = officialEast.replace(",", "").trim()
        val north = n.toDoubleOrNull()
        val east = e.toDoubleOrNull()
        if (north != null && east != null && abs(north) > 1_000.0 && abs(east) > 1_000.0) {
            return NyspLongIslandProjection.usFeetToGeodetic(eastingFt = east, northingFt = north).takeIf(::nearNewYork)
        }
        val lat = NyspLongIslandProjection.parseAngleDegrees(n, isLongitude = false) ?: return null
        val lon = NyspLongIslandProjection.parseAngleDegrees(e, isLongitude = true) ?: return null
        // A longitude copied without its minus sign or W is still west here
        return (lat to -abs(lon)).takeIf(::nearNewYork)
    }

    /** Catches swapped fields and half-typed numbers before they turn into an error of many miles. */
    private fun nearNewYork(p: Pair<Double, Double>) = p.first in 40.4..41.4 && p.second in -74.4..-71.7
}

/** One solver's answer for the mark itself, with the tripod height taken off. */
data class MarkFix(val latDeg: Double, val lonDeg: Double, val heightM: Double?) {
    /** East, north and up (m) from another point to this one. */
    fun from(lat: Double, lon: Double, height: Double?): Triple<Double, Double, Double> =
        GeodeticErrorCalculator.enuDeltaMeters(
            originLatDeg = lat,
            originLonDeg = lon,
            originHeightM = height ?: heightM ?: 0.0,
            targetLatDeg = latDeg,
            targetLonDeg = lonDeg,
            targetHeightM = heightM ?: height ?: 0.0,
        )

    companion object {
        fun of(estimate: PositionEstimate?, setup: MarkSetup): MarkFix? = estimate?.let {
            val m = GeodeticErrorCalculator.toNad83MonumentCoordinate(it, antennaOffsetUpM = setup.antennaUpM ?: 0.0)
            MarkFix(m.latitudeDeg, m.longitudeDeg, m.ellipsoidalHeightM)
        }
    }
}

/** The two solvers' answers for one occupation, in words short enough to read off a tripod. */
object MarkReport {
    fun describe(new: MarkFix?, old: MarkFix?, setup: MarkSetup): String {
        val official = setup.officialLatLon()
        val lines = ArrayList<String>()
        if (official != null) {
            for ((label, fix) in listOf("New model" to new, "Original" to old)) {
                lines += if (fix == null) {
                    "$label: no fix"
                } else {
                    val (e, n, _) = fix.from(official.first, official.second, null)
                    String.format(Locale.US, "%s: %.2f m off (E %+.2f, N %+.2f)", label, hypot(e, n), e, n)
                }
            }
        } else if (new != null && old != null) {
            val (e, n, u) = new.from(old.latDeg, old.lonDeg, old.heightM)
            lines += String.format(
                Locale.US, "New is %.2f m from original (E %+.2f, N %+.2f, up %+.2f)", hypot(e, n), e, n, u,
            )
            lines += "No official position entered, so this can't say which is closer."
        } else {
            lines += if (new == null) "New model: no fix" else "Original: no fix"
        }
        if (setup.antennaUpM == null) lines += "Antenna height isn't set: heights are the phone's, not the mark's."
        return lines.joinToString("\n")
    }
}
