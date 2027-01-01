package com.example.nysnetrover.engine

import android.location.Location
import com.example.nysnetrover.gnss.GnssObservationSummary
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.SolutionState

/**
 * Common positioning boundary implemented by both [UncorrectedPassThroughEngine] (standalone
 * Android GPS fallback) and [FloatRtkPositioningEngine] (Double-Differenced Float-RTK EKF).
 */
interface PositioningEngine {
    fun update(
        phoneLocation: Location?,
        observations: GnssObservationSummary?,
        rtcmAgeMs: Long?,
    ): PositionEstimate?
}

/**
 * Standalone fallback engine that passes through Android's `GPS_PROVIDER` fix unchanged,
 * explicitly tagged as [SolutionState.UNCORRECTED] and [PositionFrame.WGS84_ITRF] so
 * [com.example.nysnetrover.gnss.GeodeticErrorCalculator] applies `EPSG:10334` datum conversion
 * when comparing against `NAD 83` NOAA survey marks.
 */
class UncorrectedPassThroughEngine : PositioningEngine {
    override fun update(
        phoneLocation: Location?,
        observations: GnssObservationSummary?,
        rtcmAgeMs: Long?,
    ): PositionEstimate? {
        val loc = phoneLocation ?: return null
        return PositionEstimate(
            state = SolutionState.UNCORRECTED,
            timestampMs = loc.time.takeIf { it > 0L } ?: System.currentTimeMillis(),
            latitudeDeg = loc.latitude,
            longitudeDeg = loc.longitude,
            altitudeEllipsoidalM = if (loc.hasAltitude()) loc.altitude else null,
            horizontalAccuracyM = if (loc.hasAccuracy()) loc.accuracy else null,
            note = "Raw phone fix only; RTCM corrections not yet applied.",
            frame = PositionFrame.WGS84_ITRF,
        )
    }
}
