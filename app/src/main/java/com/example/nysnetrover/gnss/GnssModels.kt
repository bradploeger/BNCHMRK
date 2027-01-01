package com.example.nysnetrover.gnss

import java.util.Locale

/**
 * Overall differential positioning state exposed to the UI and session logger.
 * - [UNCORRECTED]: Standalone Android GPS fix (no RTCM3 corrections applied).
 * - [PROCESSING]: Reserved for transitional solver warmup states.
 * - [SOLUTION_AVAILABLE]: Differential solution active (`DGNSS_CODE` or `FLOAT_RTK`).
 */
enum class SolutionState {
    UNCORRECTED,
    PROCESSING,
    SOLUTION_AVAILABLE
}

/**
 * Geodetic reference frame of a [PositionEstimate].
 * - [WGS84_ITRF]: Raw Android GNSS fix (WGS84 / ITRF at current epoch). Requires `EPSG:10334`
 *   Helmert transformation (~1.26 m shift in NYC) before comparing against `NAD 83` marks.
 * - [NAD83_2011]: NYSNet differential / Float-RTK solution tied directly to NYSNet's RTCM
 *   1005/1006 base ARP in `NAD 83(2011) epoch 2010.00`. Matches `NAD 83(2011)` marks directly.
 */
enum class PositionFrame {
    WGS84_ITRF,
    NAD83_2011
}

/**
 * Classified horizontal datum parsed from a NOAA NGS datasheet's `posDatum` field.
 * Used by [GeodeticErrorCalculator] to decide whether `EPSG:10334` frame conversion applies
 * and what realization-specific caveat (if any) to surface to the user.
 */
enum class SurveyDatum {
    /** Modern NSRS realization (`NAD 83(2011) epoch 2010.00`); exact match for `EPSG:10334` and NYSNet. */
    NAD83_2011,

    /** Intermediate HARN/NSRS realizations (`NAD 83(1996)`, `1992`, `2007`); ~1–4 cm residual vs 2011. */
    NAD83_HARN_OR_NSRS,

    /** Original `NAD 83(1986)` realization; up to ~0.5 m network distortion vs `NAD 83(2011)`. */
    NAD83_1986,

    /** Global geocentric frames (`WGS 84`, `ITRF*`, `IGS*`); no ITRF->NAD83 shift for raw Android GPS. */
    WGS84_OR_ITRF,

    /** Legacy `NAD 27` datum (~30–40 m shift in NY; requires NADCON5 grid, never Helmert-converted). */
    NAD27,

    /** Blank or unrecognized datum string; coordinates are compared raw with an explicit warning. */
    UNKNOWN;

    companion object {
        /** Classifies a raw NOAA datasheet `posDatum` string into a [SurveyDatum]. */
        fun fromDatasheet(posDatum: String): SurveyDatum {
            val norm = posDatum.trim().uppercase(Locale.US)
            if (norm.isEmpty()) return UNKNOWN
            return when {
                norm.contains("NAD") && norm.contains("27") -> NAD27
                norm.contains("WGS") || norm.contains("ITRF") || norm.contains("IGS") -> WGS84_OR_ITRF
                norm.contains("NAD") && norm.contains("83") -> when {
                    norm.contains("2011") || norm.contains("MA11") || norm.contains("PA11") -> NAD83_2011
                    norm.contains("1996") || norm.contains("1992") || norm.contains("2007") ||
                        norm.contains("HARN") || norm.contains("NSRS") || norm.contains("CORS") -> NAD83_HARN_OR_NSRS
                    norm.contains("1986") -> NAD83_1986
                    else -> NAD83_1986
                }
                else -> UNKNOWN
            }
        }
    }
}

/**
 * Published metadata and coordinates for a NOAA NGS Geodetic Survey Mark, plus the user's
 * physical antenna offset from the brass disk to the phone's GNSS antenna phase center.
 *
 * @property pid 6-character NOAA Permanent Identifier (e.g., `KU4574`, `DM4134`).
 * @property ellipsoidalHeightM Published `ellipHeight` (meters), or `orthoHt + geoidHt` if [ellipsoidalHeightDerived].
 * @property referenceFrame Raw `posDatum` string from the NGS datasheet (e.g., `"NAD 83(2011)"`).
 * @property posSource Horizontal adjustment quality (`ADJUSTED`, `SCALED`, `HD_HELD1`, `HD_HELD2`, `NO CHECK`).
 * @property satUse True when NGS datasheet marks `satUse = "Y"` (suitable for GNSS occupation).
 * @property antennaOffsetNorthM Known North offset FROM survey mark TO phone antenna phase center (meters).
 * @property antennaOffsetEastM Known East offset FROM survey mark TO phone antenna phase center (meters).
 * @property antennaOffsetUpM Known vertical height FROM survey mark UP TO phone antenna phase center (meters).
 */
data class SurveyMark(
    val pid: String = "",
    val name: String = "",
    val latitudeDeg: Double? = null,
    val longitudeDeg: Double? = null,
    val ellipsoidalHeightM: Double? = null,
    val ellipsoidalHeightDerived: Boolean = false,
    val orthoHeightM: Double? = null,
    val geoidHeightM: Double? = null,
    val referenceFrame: String = "NAD 83(2011)",
    val epoch: String = "2010.00",
    val posSource: String = "",
    val posOrder: String = "",
    val condition: String = "",
    val stability: String = "",
    val monumentType: String = "",
    val stamping: String = "",
    val setting: String = "",
    val satUse: Boolean = false,
    val networkAccuracyHzCm: Double? = null,
    val networkAccuracyEhCm: Double? = null,
    val lastRecovered: String = "",
    val stateCounty: String = "",
    val distanceFromSearchM: Double? = null,
    val antennaOffsetNorthM: Double = 0.0,
    val antennaOffsetEastM: Double = 0.0,
    val antennaOffsetUpM: Double = 0.0,
) {
    val hasValidCoordinates: Boolean
        get() = latitudeDeg != null && longitudeDeg != null

    /** Parsed datum classification derived from [referenceFrame] (`posDatum`). */
    val datasheetDatum: SurveyDatum
        get() = SurveyDatum.fromDatasheet(referenceFrame)

    /** True for horizontally `ADJUSTED` marks with GNSS suitability or published GPS ellipsoid height. */
    val isHighPrecisionGnssControl: Boolean
        get() = posSource.equals("ADJUSTED", ignoreCase = true) &&
            (satUse || (ellipsoidalHeightM != null && !ellipsoidalHeightDerived))

    /** True unless NOAA's last reported condition marks the monument as destroyed or not found. */
    val isLikelyRecoverable: Boolean
        get() {
            val c = condition.uppercase(Locale.US)
            return c.isBlank() || (!c.contains("DESTROYED") && !c.contains("NOT FOUND"))
        }

    /** Direct URL to the full official NOAA text datasheet (includes "to reach" recovery notes). */
    val datasheetUrl: String?
        get() = pid.trim().takeIf { it.isNotEmpty() }
            ?.let { "https://geodesy.noaa.gov/cgi-bin/ds_mark.prl?PidBox=$it" }
}

/**
 * Instantaneous local ENU position error of an observed [PositionEstimate] relative to a [SurveyMark]
 * (after datum alignment and antenna-offset compensation).
 */
data class MarkErrorMetrics(
    val deltaNorthM: Double,
    val deltaEastM: Double,
    val deltaUpM: Double?,
    val horizontalErrorM: Double,
    val error3dM: Double?,
    val bearingDeg: Double,
    val datumTransformApplied: Boolean = false,
    val datumConversionNote: String = "",
    val warnings: List<String> = emptyList(),
)

/** Aggregate error statistics accumulated across all epochs of a logged test session. */
data class SessionErrorSummary(
    val sampleCount: Int,
    val meanNorthM: Double,
    val meanEastM: Double,
    val meanUpM: Double?,
    val horizontalRmsM: Double,
    val maxHorizontalErrorM: Double,
    val minHorizontalErrorM: Double,
)

/** Summary of a single Android `GnssMeasurementsEvent` epoch for UI telemetry and logging. */
data class GnssObservationSummary(
    val timestampMs: Long,
    val timeNanos: Long,
    val fullBiasNanos: Long?,
    val satelliteCount: Int,
    val constellationsPresent: Set<String>,
    val carrierFrequenciesHz: Set<Long>,
    val hasValidAdrCount: Int,
    val hasMultiBand: Boolean,
    val rawMeasurements: List<Map<String, Any?>>,
)

/** Unified position output produced by any [com.example.nysnetrover.engine.PositioningEngine]. */
data class PositionEstimate(
    val state: SolutionState,
    val timestampMs: Long,
    val latitudeDeg: Double,
    val longitudeDeg: Double,
    val altitudeEllipsoidalM: Double?,
    val horizontalAccuracyM: Float?,
    val note: String,
    val frame: PositionFrame = PositionFrame.WGS84_ITRF,
)
