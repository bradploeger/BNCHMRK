package com.example.nysnetrover.gnss

import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Exact Lambert Conformal Conic (2-Standard-Parallel) projection for
 * **NAD 83 / New York Long Island (SPCS83 Zone 3104)**:
 * - **EPSG:2263**: US Survey Feet (`1 ftUS = 1200 / 3937 m`) — standard NYC / Queens County
 *   Topographical Bureau grid coordinates.
 * - **EPSG:32118**: Meters.
 *
 * Official NOAA NGS / EPSG defining parameters on GRS80:
 * - Standard parallels: `40°40'00" N`, `41°02'00" N`
 * - Origin: `40°10'00" N`, `74°00'00" W`
 * - False Easting: `300,000.0 m` (`984,250.0 ftUS`), False Northing: `0.0 m`
 */
object NyspLongIslandProjection {
    private const val A = 6378137.0
    private const val F = 1.0 / 298.257222101
    private val E2 = F * (2.0 - F)
    private val E = sqrt(E2)

    const val US_SURVEY_FOOT_TO_METERS = 1200.0 / 3937.0
    const val METERS_TO_US_SURVEY_FEET = 3937.0 / 1200.0

    private val PHI_0 = Math.toRadians(40.0 + 10.0 / 60.0)
    private val PHI_1 = Math.toRadians(40.0 + 40.0 / 60.0)
    private val PHI_2 = Math.toRadians(41.0 + 2.0 / 60.0)
    private val LAMBDA_0 = Math.toRadians(-74.0)

    private const val FALSE_EASTING_M = 300_000.0
    private const val FALSE_NORTHING_M = 0.0

    private val M1 = computeM(PHI_1)
    private val M2 = computeM(PHI_2)
    private val T0 = computeT(PHI_0)
    private val T1 = computeT(PHI_1)
    private val T2 = computeT(PHI_2)

    private val N = (ln(M1) - ln(M2)) / (ln(T1) - ln(T2))
    private val F_CONST = M1 / (N * T1.pow(N))
    private val R0 = A * F_CONST * T0.pow(N)

    data class GridPoint(val easting: Double, val northing: Double)

    private fun computeM(phi: Double): Double {
        val sinPhi = sin(phi)
        return cos(phi) / sqrt(1.0 - E2 * sinPhi * sinPhi)
    }

    private fun computeT(phi: Double): Double {
        val eSin = E * sin(phi)
        return tan(PI / 4.0 - phi / 2.0) / ((1.0 - eSin) / (1.0 + eSin)).pow(E / 2.0)
    }

    /** Forward projection: NAD83 geodetic `(latDeg, lonDeg)` -> NYSP Long Island meters (`EPSG:32118`). */
    fun geodeticToMeters(latDeg: Double, lonDeg: Double): GridPoint {
        val phi = Math.toRadians(latDeg)
        val lambda = Math.toRadians(lonDeg)
        val r = A * F_CONST * computeT(phi).pow(N)
        val theta = N * (lambda - LAMBDA_0)
        val easting = FALSE_EASTING_M + r * sin(theta)
        val northing = FALSE_NORTHING_M + R0 - r * cos(theta)
        return GridPoint(easting = easting, northing = northing)
    }

    /** Forward projection: NAD83 geodetic `(latDeg, lonDeg)` -> NYSP Long Island US Survey Feet (`EPSG:2263`). */
    fun geodeticToUsFeet(latDeg: Double, lonDeg: Double): GridPoint {
        val m = geodeticToMeters(latDeg, lonDeg)
        return GridPoint(
            easting = m.easting * METERS_TO_US_SURVEY_FEET,
            northing = m.northing * METERS_TO_US_SURVEY_FEET,
        )
    }

    /** Inverse projection: NYSP Long Island meters (`EPSG:32118`) -> NAD83 `(latDeg, lonDeg)`. */
    fun metersToGeodetic(eastingM: Double, northingM: Double): Pair<Double, Double> {
        val ePrime = eastingM - FALSE_EASTING_M
        val nPrime = R0 - (northingM - FALSE_NORTHING_M)
        val rPrime = hypot(ePrime, nPrime) * if (N >= 0.0) 1.0 else -1.0
        val thetaPrime = atan2(ePrime, nPrime)
        val lambda = LAMBDA_0 + thetaPrime / N

        val tPrime = (rPrime / (A * F_CONST)).pow(1.0 / N)
        var phi = PI / 2.0 - 2.0 * atan(tPrime)
        repeat(10) {
            val eSin = E * sin(phi)
            val nextPhi = PI / 2.0 - 2.0 * atan(tPrime * ((1.0 - eSin) / (1.0 + eSin)).pow(E / 2.0))
            if (abs(nextPhi - phi) < 1e-13) {
                phi = nextPhi
                return@repeat
            }
            phi = nextPhi
        }
        return Math.toDegrees(phi) to Math.toDegrees(lambda)
    }

    /** Inverse projection: NYSP Long Island US Survey Feet (`EPSG:2263`) -> NAD83 `(latDeg, lonDeg)`. */
    fun usFeetToGeodetic(eastingFt: Double, northingFt: Double): Pair<Double, Double> =
        metersToGeodetic(
            eastingM = eastingFt * US_SURVEY_FOOT_TO_METERS,
            northingM = northingFt * US_SURVEY_FOOT_TO_METERS,
        )

    /**
     * Parses a coordinate angle in either decimal degrees (`40.742156`, `-73.884212`) or
     * degrees-minutes-seconds (`40 44 31.76`, `40°44'31.76"N`, `73°53'03.16"W`).
     */
    fun parseAngleDegrees(raw: String, isLongitude: Boolean): Double? {
        val trimmed = raw.trim().uppercase(Locale.US)
        if (trimmed.isEmpty()) return null

        val hasNorth = trimmed.contains('N')
        val hasSouth = trimmed.contains('S')
        val hasEast = trimmed.contains('E')
        val hasWest = trimmed.contains('W')

        if (!isLongitude && (hasEast || hasWest)) return null
        if (isLongitude && (hasNorth || hasSouth)) return null

        val hemisphereSign = when {
            hasSouth || hasWest -> -1.0
            hasNorth || hasEast -> 1.0
            else -> null
        }

        val cleaned = trimmed
            .replace('°', ' ')
            .replace('\'', ' ')
            .replace('"', ' ')
            .replace('′', ' ')
            .replace('″', ' ')
            .replace("N", " ")
            .replace("S", " ")
            .replace("E", " ")
            .replace("W", " ")
            .replace(",", " ")
            .trim()

        val tokens = cleaned.split(Regex("\\s+")).filter { it.isNotEmpty() }
        if (tokens.isEmpty() || tokens.size > 3) return null

        val numbers = tokens.map { it.toDoubleOrNull() ?: return null }
        val explicitNegative = tokens[0].startsWith("-")
        val sign = hemisphereSign ?: if (explicitNegative) -1.0 else 1.0

        val deg = abs(numbers[0])
        val min = if (numbers.size >= 2) numbers[1] else 0.0
        val sec = if (numbers.size == 3) numbers[2] else 0.0
        if (min < 0.0 || min >= 60.0 || sec < 0.0 || sec >= 60.0) return null

        val value = sign * (deg + min / 60.0 + sec / 3600.0)
        val limit = if (isLongitude) 180.0 else 90.0
        return value.takeIf { abs(it) <= limit }
    }

    /** Formats decimal degrees into standard surveying DMS (`40°44'22.6320"N`). */
    fun formatDms(deg: Double, isLat: Boolean): String {
        val hemi = if (isLat) {
            if (deg >= 0.0) "N" else "S"
        } else {
            if (deg >= 0.0) "E" else "W"
        }
        val absDeg = abs(deg)
        val d = absDeg.toInt()
        val minFull = (absDeg - d) * 60.0
        val m = minFull.toInt()
        val s = (minFull - m) * 60.0
        return String.format(Locale.US, "%d°%02d'%07.4f\"%s", d, m, s, hemi)
    }
}
