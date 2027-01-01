package com.example.nysnetrover.gnss

import android.annotation.SuppressLint
import android.content.Context
import android.location.GnssMeasurement
import android.location.GnssMeasurementsEvent
import android.location.GnssNavigationMessage
import android.location.GnssStatus
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.SystemClock
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.floor

/**
 * Reconstructed physical rover observation for a single `(Satellite, Band)` channel from Android's
 * raw `GnssMeasurement` API.
 *
 * Sign convention:
 * - [pseudorangeM] increases as range to satellite increases (`(tRx - tTx) * c`).
 * - [carrierPhaseCycles] is `accumulatedDeltaRangeMeters / wavelengthM`, which on Android ALSO
 *   increases with receiver-to-satellite range (matching RTCM3 MSM phase-range sign convention).
 * - [cycleSlipOrReset] is true whenever `ADR_STATE_RESET` or `ADR_STATE_CYCLE_SLIP` is raised so
 *   the Float-RTK EKF resets only this channel's ambiguity state.
 */
data class RoverSignalObservation(
    val sat: SatelliteKey,
    val band: GnssBand,
    val pseudorangeM: Double,
    val pseudorangeUncertaintyM: Double,
    val carrierPhaseCycles: Double?,
    val carrierPhaseUncertaintyCycles: Double?,
    val cycleSlipOrReset: Boolean,
    val cn0DbHz: Double,
    val multipathIndicator: Int,
    val pseudorangeRateMps: Double? = null,
    val pseudorangeRateUncertaintyMps: Double? = null,
)

/** One 1 Hz epoch of reconstructed GPS/Galileo dual-frequency rover observations. */
data class RoverEpochObservations(
    val receivedAtMs: Long,
    val gpsWeek: Int,
    val gpsTowSeconds: Double,
    val observations: List<RoverSignalObservation>,
    val elapsedRealtimeNanos: Long = 0L,
)

/**
 * Collects three Android GNSS streams simultaneously once `ACCESS_FINE_LOCATION` is granted:
 * 1. [latestLocation]: Standard `LocationManager.GPS_PROVIDER` fix (WGS84 / ITRF, used for NMEA GGA
 *    VRS cell requests, initial solver seed, and fallback when NTRIP is disconnected).
 * 2. [latestObservations] & [latestRoverEpoch]: Raw `GnssMeasurementsEvent` pseudorange and ADR
 *    carrier-phase data (requires **Developer Options → Force full GNSS measurements** on Pixel 9
 *    for continuous duty-cycle-free ADR lock).
 * 3. `GnssNavigationMessage`: Feeds [GpsL1CaNavAssembler] into [ephemerisStore] as an offline backup.
 */
class GnssCollector(
    context: Context,
    private val ephemerisStore: EphemerisStore? = null,
) {
    private val locationManager =
        context.getSystemService(Context.LOCATION_SERVICE) as LocationManager

    private val gpsNavAssembler = GpsL1CaNavAssembler()

    private val _latestLocation = MutableStateFlow<Location?>(null)
    val latestLocation: StateFlow<Location?> = _latestLocation.asStateFlow()

    private val _latestObservations = MutableStateFlow<GnssObservationSummary?>(null)
    val latestObservations: StateFlow<GnssObservationSummary?> = _latestObservations.asStateFlow()

    private val _latestRoverEpoch = MutableStateFlow<RoverEpochObservations?>(null)
    val latestRoverEpoch: StateFlow<RoverEpochObservations?> = _latestRoverEpoch.asStateFlow()

    /** Receives every raw measurement event unmodified while a capture session is recording. */
    @Volatile
    var rawEventListener: ((GnssMeasurementsEvent) -> Unit)? = null

    private val locationListener = LocationListener { location ->
        _latestLocation.value = location
    }

    private val navMessageCallback = object : GnssNavigationMessage.Callback() {
        override fun onGnssNavigationMessageReceived(event: GnssNavigationMessage) {
            if (event.type == GnssNavigationMessage.TYPE_GPS_L1CA &&
                (event.status == GnssNavigationMessage.STATUS_PARITY_PASSED ||
                    event.status == GnssNavigationMessage.STATUS_PARITY_REBUILT)
            ) {
                gpsNavAssembler.feed(event.svid, event.data)?.let { eph ->
                    ephemerisStore?.put(eph)
                }
            }
        }
    }

    private val measurementCallback = object : GnssMeasurementsEvent.Callback() {
        override fun onGnssMeasurementsReceived(event: GnssMeasurementsEvent) {
            rawEventListener?.invoke(event)
            val nowMs = System.currentTimeMillis()
            val clock = event.clock
            val constellations = mutableSetOf<String>()
            val freqs = mutableSetOf<Long>()
            var validAdrCount = 0

            // Compute receiver GPS time: tRx = timeNanos - (fullBiasNanos + biasNanos)
            val hasFullBias = clock.hasFullBiasNanos()
            val biasNanos = if (clock.hasBiasNanos()) clock.biasNanos else 0.0
            val fullGpsNanos = if (hasFullBias) {
                clock.timeNanos.toDouble() - (clock.fullBiasNanos.toDouble() + biasNanos)
            } else {
                null
            }
            val gpsWeek = fullGpsNanos?.let { floor(it / WEEK_NANOS).toInt() }
            val tRxWeekNanos = if (fullGpsNanos != null && gpsWeek != null) {
                fullGpsNanos - gpsWeek * WEEK_NANOS
            } else {
                null
            }

            val roverSignals = ArrayList<RoverSignalObservation>(event.measurements.size)

            val serialized = event.measurements.map { m ->
                val constName = constellationName(m.constellationType)
                constellations.add(constName)

                val freqHz = if (m.hasCarrierFrequencyHz()) {
                    m.carrierFrequencyHz.toLong().also { freqs.add(it) }
                } else {
                    null
                }

                val adrState = m.accumulatedDeltaRangeState
                val adrValid = (adrState and GnssMeasurement.ADR_STATE_VALID) != 0
                if (adrValid) validAdrCount++

                if (tRxWeekNanos != null) {
                    buildRoverSignal(m, tRxWeekNanos)?.let { roverSignals.add(it) }
                }

                mapOf(
                    "svid" to m.svid,
                    "constellation" to constName,
                    "cn0DbHz" to m.cn0DbHz,
                    "receivedSvTimeNanos" to m.receivedSvTimeNanos,
                    "receivedSvTimeUncertaintyNanos" to m.receivedSvTimeUncertaintyNanos,
                    "pseudorangeRateMps" to m.pseudorangeRateMetersPerSecond,
                    "carrierFreqHz" to freqHz,
                    "adrState" to adrState,
                    "adrValid" to adrValid,
                    "adrMeters" to if (adrValid) m.accumulatedDeltaRangeMeters else null,
                    "adrUncertaintyM" to if (adrValid) m.accumulatedDeltaRangeUncertaintyMeters else null,
                    "multipathIndicator" to m.multipathIndicator,
                )
            }

            _latestObservations.value = GnssObservationSummary(
                timestampMs = nowMs,
                timeNanos = clock.timeNanos,
                fullBiasNanos = if (hasFullBias) clock.fullBiasNanos else null,
                satelliteCount = event.measurements.size,
                constellationsPresent = constellations,
                carrierFrequenciesHz = freqs,
                hasValidAdrCount = validAdrCount,
                hasMultiBand = freqs.size > 1,
                rawMeasurements = serialized,
            )

            if (gpsWeek != null && tRxWeekNanos != null && roverSignals.isNotEmpty()) {
                val epochElapsedNs = if (clock.hasElapsedRealtimeNanos()) {
                    clock.elapsedRealtimeNanos
                } else {
                    SystemClock.elapsedRealtimeNanos()
                }
                _latestRoverEpoch.value = RoverEpochObservations(
                    receivedAtMs = nowMs,
                    gpsWeek = gpsWeek,
                    gpsTowSeconds = tRxWeekNanos * 1e-9,
                    observations = roverSignals,
                    elapsedRealtimeNanos = epochElapsedNs,
                )
            }
        }
    }

    /**
     * Converts a raw Android [GnssMeasurement] into a physical [RoverSignalObservation] if it is
     * GPS/Galileo on L1/E1 or L5/E5a with unambiguous TOW lock and valid flight time (`50..120 ms`).
     */
    private fun buildRoverSignal(
        m: GnssMeasurement,
        tRxWeekNanos: Double,
    ): RoverSignalObservation? {
        val constellation = when (m.constellationType) {
            GnssStatus.CONSTELLATION_GPS -> Constellation.GPS
            GnssStatus.CONSTELLATION_GALILEO -> Constellation.GALILEO
            else -> return null
        }

        val band = if (m.hasCarrierFrequencyHz()) {
            GnssBand.fromCarrierFrequencyHz(m.carrierFrequencyHz.toDouble()) ?: return null
        } else {
            GnssBand.L1_E1
        }

        // Require unambiguous full TOW lock so pseudorange has no 100 ms / 4 ms ambiguity
        val state = m.state
        val towValid = (state and GnssMeasurement.STATE_TOW_DECODED) != 0 ||
            (state and GnssMeasurement.STATE_TOW_KNOWN) != 0
        if (!towValid) return null

        // Reject severely weak or uncertain raw measurements before they reach the solver
        if (m.cn0DbHz < 18.0) return null
        if (m.receivedSvTimeUncertaintyNanos > 500L) return null

        val tTxNanos = m.receivedSvTimeNanos.toDouble()
        var deltaNanos = (tRxWeekNanos + m.timeOffsetNanos) - tTxNanos
        if (deltaNanos > HALF_WEEK_NANOS) deltaNanos -= WEEK_NANOS
        if (deltaNanos < -HALF_WEEK_NANOS) deltaNanos += WEEK_NANOS

        val deltaSec = deltaNanos * 1e-9
        // Physical MEO GPS/Galileo propagation time is ~60..100 ms (18,000..30,000 km)
        if (deltaSec < 0.050 || deltaSec > 0.120) return null

        val pseudorangeM = deltaSec * SPEED_OF_LIGHT_MPS
        val prUncM = (m.receivedSvTimeUncertaintyNanos * 1e-9 * SPEED_OF_LIGHT_MPS).coerceAtLeast(0.5)

        val adrState = m.accumulatedDeltaRangeState
        val adrValid = (adrState and GnssMeasurement.ADR_STATE_VALID) != 0
        val adrReset = (adrState and GnssMeasurement.ADR_STATE_RESET) != 0
        val adrCycleSlip = (adrState and GnssMeasurement.ADR_STATE_CYCLE_SLIP) != 0
        val halfCycleUnresolved =
            (adrState and GnssMeasurement.ADR_STATE_HALF_CYCLE_REPORTED) != 0 &&
                (adrState and GnssMeasurement.ADR_STATE_HALF_CYCLE_RESOLVED) == 0

        val usableAdr = adrValid && !halfCycleUnresolved &&
            m.accumulatedDeltaRangeUncertaintyMeters in 0.0..0.20

        val cpCycles = if (usableAdr) m.accumulatedDeltaRangeMeters / band.wavelengthM else null
        val cpUncCycles = if (usableAdr) {
            (m.accumulatedDeltaRangeUncertaintyMeters / band.wavelengthM).coerceAtLeast(0.02)
        } else {
            null
        }

        val prRateUnc = m.pseudorangeRateUncertaintyMetersPerSecond
        val prRate = m.pseudorangeRateMetersPerSecond.takeIf {
            !it.isNaN() && !it.isInfinite() && prRateUnc in 0.0..10.0
        }

        return RoverSignalObservation(
            sat = SatelliteKey(constellation, m.svid),
            band = band,
            pseudorangeM = pseudorangeM,
            pseudorangeUncertaintyM = prUncM,
            carrierPhaseCycles = cpCycles,
            carrierPhaseUncertaintyCycles = cpUncCycles,
            cycleSlipOrReset = adrReset || adrCycleSlip,
            cn0DbHz = m.cn0DbHz,
            multipathIndicator = m.multipathIndicator,
            pseudorangeRateMps = prRate,
            pseudorangeRateUncertaintyMps = prRateUnc.takeIf { prRate != null },
        )
    }

    /** Starts 1 Hz GPS location, raw GNSS measurements, and navigation message callbacks. */
    @SuppressLint("MissingPermission")
    fun start() {
        locationManager.requestLocationUpdates(
            LocationManager.GPS_PROVIDER,
            1000L,
            0f,
            locationListener,
        )
        locationManager.registerGnssMeasurementsCallback(measurementCallback)
        runCatching {
            locationManager.registerGnssNavigationMessageCallback(navMessageCallback)
        }
    }

    /** Unregisters all location and raw GNSS callbacks to release radio/CPU resources. */
    fun stop() {
        locationManager.removeUpdates(locationListener)
        locationManager.unregisterGnssMeasurementsCallback(measurementCallback)
        runCatching {
            locationManager.unregisterGnssNavigationMessageCallback(navMessageCallback)
        }
    }

    private fun constellationName(type: Int): String = when (type) {
        GnssStatus.CONSTELLATION_GPS -> "GPS"
        GnssStatus.CONSTELLATION_GLONASS -> "GLONASS"
        GnssStatus.CONSTELLATION_GALILEO -> "GALILEO"
        GnssStatus.CONSTELLATION_BEIDOU -> "BEIDOU"
        GnssStatus.CONSTELLATION_QZSS -> "QZSS"
        GnssStatus.CONSTELLATION_SBAS -> "SBAS"
        GnssStatus.CONSTELLATION_IRNSS -> "IRNSS"
        else -> "UNKNOWN($type)"
    }

    companion object {
        private const val WEEK_NANOS = 604_800_000_000_000.0
        private const val HALF_WEEK_NANOS = 302_400_000_000_000.0
    }
}
