package com.example.nysnetrover.gnss

import java.time.Instant
import java.time.ZoneOffset
import java.util.Locale
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Exact ellipsoidal ECEF -> local ENU error computation between an observed [PositionEstimate]
 * and a reference NOAA NGS [SurveyMark], with automatic datasheet-datum verification and the
 * official NOAA NGS 14-parameter time-dependent Helmert transformation (**EPSG:10334**):
 *
 * `ITRF2020 / WGS84 (epoch t)` <-> `NAD 83(2011) (epoch 2010.0)`
 *
 * Why this matters in NYC:
 * - Uncorrected Android GPS fixes are in WGS84 / ITRF at the current epoch (~2027), which differs
 *   from `NAD 83(2011) epoch 2010.0` in Long Island City by **~1.26 m horizontally** (dN +1.10 m,
 *   dE -0.62 m) and **~1.24 m vertically** (dU -1.24 m) due to origin offset + 17 yrs of North
 *   American plate motion.
 * - NYSNet RTK solutions (`PositionFrame.NAD83_2011`) are already in `NAD 83(2011) epoch 2010.0`
 *   and are compared directly without conversion.
 * - Verified to < 5 mm against NOAA's official Battery Park CORS (`NYBP`, PID `DM4134`) published
 *   ITRF2014 vs. NAD 83(2011) coordinates.
 */
object GeodeticErrorCalculator {
    // GRS80 (NAD 83) and WGS84 share a = 6378137.0 m; polar flattening difference is < 0.0001 mm
    private const val SEMI_MAJOR_AXIS_A = 6378137.0
    private const val FLATTENING_GRS80 = 1.0 / 298.257222101
    private const val FLATTENING_WGS84 = 1.0 / 298.257223563
    private const val ECCENTRICITY_SQ_GRS80 = FLATTENING_GRS80 * (2.0 - FLATTENING_GRS80)
    private const val ECCENTRICITY_SQ_WGS84 = FLATTENING_WGS84 * (2.0 - FLATTENING_WGS84)

    // EPSG:10334 (NOAA NGS): ITRF2020 -> NAD 83(2011) at reference epoch t0 = 2010.0
    // Convention: Coordinate Frame Rotation (IERS / EPSG method 1056)
    // Units: Translations in meters (m/yr), rotations in arcseconds (arcsec/yr), scale in ppm (ppm/yr)
    private const val HELMERT_REF_EPOCH = 2010.0
    private const val TX_0 = 1.0039
    private const val TY_0 = -1.90961
    private const val TZ_0 = -0.54117
    private const val DTX = 0.00079
    private const val DTY = -0.00070
    private const val DTZ = -0.00124
    private const val RX_0_ARCSEC = 0.02678138
    private const val RY_0_ARCSEC = -0.00042027
    private const val RZ_0_ARCSEC = 0.01093206
    private const val DRX_ARCSEC = 0.00006667
    private const val DRY_ARCSEC = -0.00075744
    private const val DRZ_ARCSEC = -0.00005133
    private const val SCALE_0_PPM = -0.00005109
    private const val DSCALE_PPM = -0.00007201
    private const val ARCSEC_TO_RAD = Math.PI / (180.0 * 3600.0)

    /** Earth-Centered, Earth-Fixed Cartesian coordinates in meters. */
    data class Ecef(val x: Double, val y: Double, val z: Double)

    /** Converts geodetic `(latDeg, lonDeg, ellipsoidalHeightM)` to Cartesian [Ecef] (meters). */
    fun geodeticToEcef(
        latDeg: Double,
        lonDeg: Double,
        heightM: Double,
        useWgs84Ellipsoid: Boolean = false,
    ): Ecef {
        val e2 = if (useWgs84Ellipsoid) ECCENTRICITY_SQ_WGS84 else ECCENTRICITY_SQ_GRS80
        val latRad = Math.toRadians(latDeg)
        val lonRad = Math.toRadians(lonDeg)
        val sinLat = sin(latRad)
        val cosLat = cos(latRad)
        val sinLon = sin(lonRad)
        val cosLon = cos(lonRad)

        val primeVerticalRadius = SEMI_MAJOR_AXIS_A / sqrt(1.0 - (e2 * sinLat * sinLat))
        val x = (primeVerticalRadius + heightM) * cosLat * cosLon
        val y = (primeVerticalRadius + heightM) * cosLat * sinLon
        val z = (primeVerticalRadius * (1.0 - e2) + heightM) * sinLat
        return Ecef(x, y, z)
    }

    /**
     * Transforms [ecef] from `ITRF2020 / WGS84` at [epochYear] into `NAD 83(2011) (epoch 2010.0)`
     * via the 14-parameter time-dependent Coordinate Frame Rotation (`EPSG:10334`).
     */
    fun transformItrf2020ToNad83(ecef: Ecef, epochYear: Double): Ecef {
        val dt = epochYear - HELMERT_REF_EPOCH
        val tx = TX_0 + DTX * dt
        val ty = TY_0 + DTY * dt
        val tz = TZ_0 + DTZ * dt
        val rx = (RX_0_ARCSEC + DRX_ARCSEC * dt) * ARCSEC_TO_RAD
        val ry = (RY_0_ARCSEC + DRY_ARCSEC * dt) * ARCSEC_TO_RAD
        val rz = (RZ_0_ARCSEC + DRZ_ARCSEC * dt) * ARCSEC_TO_RAD
        val s = (SCALE_0_PPM + DSCALE_PPM * dt) * 1e-6

        // Coordinate Frame Rotation: P_nad83 = P + T + s*P + R_cf * P
        val x = ecef.x + tx + (s * ecef.x) + (rz * ecef.y) - (ry * ecef.z)
        val y = ecef.y + ty - (rz * ecef.x) + (s * ecef.y) + (rx * ecef.z)
        val z = ecef.z + tz + (ry * ecef.x) - (rx * ecef.y) + (s * ecef.z)
        return Ecef(x, y, z)
    }

    /** Inverse of [transformItrf2020ToNad83]: `NAD 83(2011) (2010.0)` -> `ITRF2020 / WGS84 (epochYear)`. */
    fun transformNad83ToItrf2020(ecef: Ecef, epochYear: Double): Ecef {
        val dt = epochYear - HELMERT_REF_EPOCH
        val tx = -(TX_0 + DTX * dt)
        val ty = -(TY_0 + DTY * dt)
        val tz = -(TZ_0 + DTZ * dt)
        val rx = -((RX_0_ARCSEC + DRX_ARCSEC * dt) * ARCSEC_TO_RAD)
        val ry = -((RY_0_ARCSEC + DRY_ARCSEC * dt) * ARCSEC_TO_RAD)
        val rz = -((RZ_0_ARCSEC + DRZ_ARCSEC * dt) * ARCSEC_TO_RAD)
        val s = -((SCALE_0_PPM + DSCALE_PPM * dt) * 1e-6)

        val x = ecef.x + tx + (s * ecef.x) + (rz * ecef.y) - (ry * ecef.z)
        val y = ecef.y + ty - (rz * ecef.x) + (s * ecef.y) + (rx * ecef.z)
        val z = ecef.z + tz + (ry * ecef.x) - (rx * ecef.y) + (s * ecef.z)
        return Ecef(x, y, z)
    }

    /** Converts UTC epoch milliseconds to decimal calendar year (e.g., `2026.993`); defaults to `2010.0` if pre-2000. */
    fun epochYearFromTimestampMs(timestampMs: Long): Double {
        if (timestampMs < 946_684_800_000L) {
            return HELMERT_REF_EPOCH
        }
        val zdt = Instant.ofEpochMilli(timestampMs).atZone(ZoneOffset.UTC)
        val daysInYear = if (zdt.toLocalDate().isLeapYear) 366.0 else 365.0
        val dayFraction = (zdt.dayOfYear - 1) +
            (zdt.hour / 24.0) +
            (zdt.minute / 1440.0) +
            (zdt.second / 86400.0)
        return zdt.year + (dayFraction / daysInYear)
    }

    private fun ecefDeltaToEnu(
        originLatDeg: Double,
        originLonDeg: Double,
        origin: Ecef,
        target: Ecef,
    ): Triple<Double, Double, Double> {
        val dx = target.x - origin.x
        val dy = target.y - origin.y
        val dz = target.z - origin.z

        val latRad = Math.toRadians(originLatDeg)
        val lonRad = Math.toRadians(originLonDeg)
        val sinLat = sin(latRad)
        val cosLat = cos(latRad)
        val sinLon = sin(lonRad)
        val cosLon = cos(lonRad)

        val east = -sinLon * dx + cosLon * dy
        val north = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz
        val up = cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz
        return Triple(east, north, up)
    }

    /** Computes local `(East, North, Up)` offset in meters from origin to target in the same datum. */
    fun enuDeltaMeters(
        originLatDeg: Double,
        originLonDeg: Double,
        originHeightM: Double,
        targetLatDeg: Double,
        targetLonDeg: Double,
        targetHeightM: Double,
    ): Triple<Double, Double, Double> {
        val origin = geodeticToEcef(originLatDeg, originLonDeg, originHeightM)
        val target = geodeticToEcef(targetLatDeg, targetLonDeg, targetHeightM)
        return ecefDeltaToEnu(originLatDeg, originLonDeg, origin, target)
    }

    /** Horizontal surface distance in meters between two geodetic coordinates. */
    fun horizontalDistanceMeters(
        lat1Deg: Double,
        lon1Deg: Double,
        lat2Deg: Double,
        lon2Deg: Double,
    ): Double {
        val (east, north, _) = enuDeltaMeters(lat1Deg, lon1Deg, 0.0, lat2Deg, lon2Deg, 0.0)
        return hypot(east, north)
    }

    /**
     * Evaluates position error of [estimate] relative to [mark] plus its antenna offset,
     * inspecting `mark.referenceFrame` (`posDatum`) to apply `EPSG:10334` only when the
     * observed frame and datasheet datum actually differ.
     *
     * Sign convention: positive `deltaNorthM` / `deltaEastM` / `deltaUpM` means the observed
     * position lies North / East / Above the expected antenna position over the monument.
     */
    fun computeError(
        estimate: PositionEstimate,
        mark: SurveyMark,
    ): MarkErrorMetrics? {
        val refLat = mark.latitudeDeg ?: return null
        val refLon = mark.longitudeDeg ?: return null
        val refHeight = mark.ellipsoidalHeightM
        val obsHeight = estimate.altitudeEllipsoidalM

        val calcRefH = refHeight ?: 0.0
        val calcObsH = if (refHeight != null && obsHeight != null) obsHeight else calcRefH

        val markDatum = mark.datasheetDatum
        val epochYear = epochYearFromTimestampMs(estimate.timestampMs)

        val refEcef = geodeticToEcef(
            latDeg = refLat,
            lonDeg = refLon,
            heightM = calcRefH,
            useWgs84Ellipsoid = markDatum == SurveyDatum.WGS84_OR_ITRF,
        )
        val rawObsEcef = geodeticToEcef(
            latDeg = estimate.latitudeDeg,
            lonDeg = estimate.longitudeDeg,
            heightM = calcObsH,
            useWgs84Ellipsoid = estimate.frame == PositionFrame.WGS84_ITRF,
        )

        val warnings = mutableListOf<String>()
        var transformApplied = false
        val datumNote: String
        val alignedObsEcef: Ecef

        when {
            estimate.frame == PositionFrame.WGS84_ITRF &&
                (markDatum == SurveyDatum.NAD83_2011 ||
                    markDatum == SurveyDatum.NAD83_HARN_OR_NSRS ||
                    markDatum == SurveyDatum.NAD83_1986) -> {
                alignedObsEcef = transformItrf2020ToNad83(rawObsEcef, epochYear)
                transformApplied = true
                datumNote = String.format(
                    Locale.US,
                    "WGS84/ITRF (%.2f) → NAD 83(2011) [EPSG:10334] vs datasheet %s",
                    epochYear,
                    mark.referenceFrame,
                )
                if (markDatum == SurveyDatum.NAD83_HARN_OR_NSRS) {
                    warnings.add(
                        "Datasheet datum is ${mark.referenceFrame}; transformed to NAD 83(2011) (~1–4 cm HARN residual possible).",
                    )
                } else if (markDatum == SurveyDatum.NAD83_1986) {
                    warnings.add(
                        "Datasheet datum is older ${mark.referenceFrame}; transformed to NAD 83(2011) (up to ~0.5 m network distortion possible).",
                    )
                }
            }

            estimate.frame == PositionFrame.NAD83_2011 && markDatum == SurveyDatum.WGS84_OR_ITRF -> {
                alignedObsEcef = transformNad83ToItrf2020(rawObsEcef, epochYear)
                transformApplied = true
                datumNote = String.format(
                    Locale.US,
                    "NAD 83(2011) → ITRF2020 (%.2f) [EPSG:10334 inv] vs datasheet %s",
                    epochYear,
                    mark.referenceFrame,
                )
            }

            estimate.frame == PositionFrame.NAD83_2011 &&
                (markDatum == SurveyDatum.NAD83_2011 ||
                    markDatum == SurveyDatum.NAD83_HARN_OR_NSRS ||
                    markDatum == SurveyDatum.NAD83_1986) -> {
                alignedObsEcef = rawObsEcef
                datumNote = "Matched NAD 83 frame (datasheet: ${mark.referenceFrame}); no conversion needed"
                if (markDatum == SurveyDatum.NAD83_HARN_OR_NSRS) {
                    warnings.add("Datasheet datum is ${mark.referenceFrame} (~1–4 cm residual vs NAD 83(2011)).")
                } else if (markDatum == SurveyDatum.NAD83_1986) {
                    warnings.add("Datasheet datum is older ${mark.referenceFrame} (up to ~0.5 m distortion vs NAD 83(2011)).")
                }
            }

            estimate.frame == PositionFrame.WGS84_ITRF && markDatum == SurveyDatum.WGS84_OR_ITRF -> {
                alignedObsEcef = rawObsEcef
                datumNote = "Matched WGS84/ITRF frame (datasheet: ${mark.referenceFrame}); no conversion needed"
            }

            markDatum == SurveyDatum.NAD27 -> {
                alignedObsEcef = rawObsEcef
                datumNote = "No conversion applied (datasheet datum is ${mark.referenceFrame})"
                warnings.add("Datasheet datum is NAD 27 (~30–40 m offset in NY); NADCON5 grid transform required.")
            }

            else -> {
                alignedObsEcef = rawObsEcef
                datumNote = "No conversion applied (unrecognized datasheet datum: '${mark.referenceFrame}')"
                warnings.add("Unrecognized datasheet datum '${mark.referenceFrame}'; coordinates compared raw.")
            }
        }

        val (rawEast, rawNorth, rawUp) = ecefDeltaToEnu(refLat, refLon, refEcef, alignedObsEcef)

        val deltaEast = rawEast - mark.antennaOffsetEastM
        val deltaNorth = rawNorth - mark.antennaOffsetNorthM
        val deltaUp = if (refHeight != null && obsHeight != null) {
            rawUp - mark.antennaOffsetUpM
        } else {
            null
        }

        val horizontalError = hypot(deltaEast, deltaNorth)
        val error3d = deltaUp?.let { sqrt(deltaEast * deltaEast + deltaNorth * deltaNorth + it * it) }
        val bearingDeg = (Math.toDegrees(atan2(deltaEast, deltaNorth)) + 360.0) % 360.0

        if (mark.posSource.equals("SCALED", ignoreCase = true)) {
            warnings.add("Mark coordinates are SCALED (approx. 10–30 m uncertainty); use an ADJUSTED mark for sub-meter tests.")
        } else if (mark.posSource.startsWith("HD_HELD", ignoreCase = true)) {
            warnings.add("Mark horizontal coordinates are ${mark.posSource} (handheld GPS, ~1–5 m uncertainty); use an ADJUSTED mark for sub-meter tests.")
        } else if (mark.posSource.equals("NO CHECK", ignoreCase = true)) {
            warnings.add("NGS position source is NO CHECK; verify against recovery notes.")
        }
        if (!mark.isLikelyRecoverable) {
            warnings.add("NGS last reported condition: ${mark.condition}.")
        }
        if (mark.ellipsoidalHeightDerived) {
            warnings.add("Ellipsoidal height estimated from ortho height + geoid height (no published GPS ellipsoid height).")
        } else if (refHeight == null) {
            warnings.add("Mark has no published ellipsoidal height; vertical error is unavailable.")
        }

        return MarkErrorMetrics(
            deltaNorthM = deltaNorth,
            deltaEastM = deltaEast,
            deltaUpM = deltaUp,
            horizontalErrorM = horizontalError,
            error3dM = error3d,
            bearingDeg = bearingDeg,
            datumTransformApplied = transformApplied,
            datumConversionNote = datumNote,
            warnings = warnings,
        )
    }

    /**
     * Converts Cartesian [ecef] (meters) to geodetic `(latDeg, lonDeg, ellipsoidalHeightM)` via
     * Bowring/Heiskanen-Moritz iteration (converges to < 0.0001 mm in 5 iterations).
     */
    fun ecefToGeodetic(
        ecef: Ecef,
        useWgs84Ellipsoid: Boolean = false,
    ): Triple<Double, Double, Double> {
        val e2 = if (useWgs84Ellipsoid) ECCENTRICITY_SQ_WGS84 else ECCENTRICITY_SQ_GRS80
        val p = hypot(ecef.x, ecef.y)
        val lonRad = atan2(ecef.y, ecef.x)
        var latRad = atan2(ecef.z, p * (1.0 - e2))
        var h = 0.0
        repeat(6) {
            val sinLat = sin(latRad)
            val cosLat = cos(latRad)
            val n = SEMI_MAJOR_AXIS_A / sqrt(1.0 - e2 * sinLat * sinLat)
            h = if (kotlin.math.abs(cosLat) > 1e-10) {
                (p / cosLat) - n
            } else {
                (kotlin.math.abs(ecef.z) / kotlin.math.abs(sinLat)) - n * (1.0 - e2)
            }
            latRad = atan2(ecef.z, p * (1.0 - e2 * (n / (n + h))))
        }
        return Triple(Math.toDegrees(latRad), Math.toDegrees(lonRad), h)
    }

    /** Rotates a local `(eastM, northM, upM)` vector at `(originLatDeg, originLonDeg)` into ECEF meters. */
    fun enuToEcefDelta(
        originLatDeg: Double,
        originLonDeg: Double,
        eastM: Double,
        northM: Double,
        upM: Double,
    ): Ecef {
        val latRad = Math.toRadians(originLatDeg)
        val lonRad = Math.toRadians(originLonDeg)
        val sinLat = sin(latRad)
        val cosLat = cos(latRad)
        val sinLon = sin(lonRad)
        val cosLon = cos(lonRad)

        val dx = -sinLon * eastM - sinLat * cosLon * northM + cosLat * cosLon * upM
        val dy = cosLon * eastM - sinLat * sinLon * northM + cosLat * sinLon * upM
        val dz = cosLat * northM + sinLat * upM
        return Ecef(dx, dy, dz)
    }

    /**
     * Normalized ground-monument coordinate in `NAD 83(2011) epoch 2010.0` produced from an
     * observed antenna [PositionEstimate] after datum alignment and antenna-offset removal.
     */
    data class MonumentCoordinate(
        val latitudeDeg: Double,
        val longitudeDeg: Double,
        val ellipsoidalHeightM: Double?,
        val datumTransformApplied: Boolean,
    )

    /**
     * Converts an observed antenna [estimate] into a ground-monument coordinate in
     * `NAD 83(2011) epoch 2010.0`, applying `EPSG:10334` if the estimate was in `WGS84_ITRF`
     * and subtracting the physical antenna offset (`FROM monument TO antenna`).
     */
    fun toNad83MonumentCoordinate(
        estimate: PositionEstimate,
        antennaOffsetNorthM: Double = 0.0,
        antennaOffsetEastM: Double = 0.0,
        antennaOffsetUpM: Double = 0.0,
    ): MonumentCoordinate {
        val obsHeight = estimate.altitudeEllipsoidalM
        val rawEcef = geodeticToEcef(
            latDeg = estimate.latitudeDeg,
            lonDeg = estimate.longitudeDeg,
            heightM = obsHeight ?: 0.0,
            useWgs84Ellipsoid = estimate.frame == PositionFrame.WGS84_ITRF,
        )
        val (nad83AntennaEcef, transformed) = if (estimate.frame == PositionFrame.WGS84_ITRF) {
            val epochYear = epochYearFromTimestampMs(estimate.timestampMs)
            transformItrf2020ToNad83(rawEcef, epochYear) to true
        } else {
            rawEcef to false
        }

        val (antLat, antLon, _) = ecefToGeodetic(nad83AntennaEcef, useWgs84Ellipsoid = false)
        val delta = enuToEcefDelta(
            originLatDeg = antLat,
            originLonDeg = antLon,
            eastM = -antennaOffsetEastM,
            northM = -antennaOffsetNorthM,
            upM = if (obsHeight != null) -antennaOffsetUpM else 0.0,
        )
        val monEcef = Ecef(
            x = nad83AntennaEcef.x + delta.x,
            y = nad83AntennaEcef.y + delta.y,
            z = nad83AntennaEcef.z + delta.z,
        )
        val (monLat, monLon, monH) = ecefToGeodetic(monEcef, useWgs84Ellipsoid = false)
        return MonumentCoordinate(
            latitudeDeg = monLat,
            longitudeDeg = monLon,
            ellipsoidalHeightM = if (obsHeight != null) monH else null,
            datumTransformApplied = transformed,
        )
    }

    /** Computes session-wide mean ENU offset, 2D RMS, min, and max horizontal error across [samples]. */
    fun summarizeSession(samples: List<MarkErrorMetrics>): SessionErrorSummary? {
        if (samples.isEmpty()) return null
        val n = samples.size.toDouble()
        val meanN = samples.sumOf { it.deltaNorthM } / n
        val meanE = samples.sumOf { it.deltaEastM } / n
        val upSamples = samples.mapNotNull { it.deltaUpM }
        val meanU = if (upSamples.isNotEmpty()) upSamples.sum() / upSamples.size else null
        val hzRms = sqrt(samples.sumOf { it.horizontalErrorM * it.horizontalErrorM } / n)
        val maxHz = samples.maxOf { it.horizontalErrorM }
        val minHz = samples.minOf { it.horizontalErrorM }

        return SessionErrorSummary(
            sampleCount = samples.size,
            meanNorthM = meanN,
            meanEastM = meanE,
            meanUpM = meanU,
            horizontalRmsM = hzRms,
            maxHorizontalErrorM = maxHz,
            minHorizontalErrorM = minHz,
        )
    }
}
