package com.example.nysnetrover.engine

import android.location.Location
import com.example.nysnetrover.data.MscloAtmosphereSnapshot
import com.example.nysnetrover.capture.TrajectoryPoint
import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.EphemerisStore
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.GnssBand
import com.example.nysnetrover.gnss.GnssObservationSummary
import com.example.nysnetrover.gnss.ImuMotionWindow
import com.example.nysnetrover.gnss.PositionEstimate
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.RoverEpochObservations
import com.example.nysnetrover.gnss.RoverSignalObservation
import com.example.nysnetrover.gnss.SPEED_OF_LIGHT_MPS
import com.example.nysnetrover.gnss.SatelliteKey
import com.example.nysnetrover.gnss.SolutionState
import com.example.nysnetrover.ntrip.BaseEpochObservations
import com.example.nysnetrover.ntrip.BaseSignalObservation
import com.example.nysnetrover.ntrip.BaseStationPosition
import com.example.nysnetrover.ntrip.DecodedRtcmMessage
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * EKF position process-noise profile:
 * - [STATIC]: Tight (`4 mm/√s`) process noise for monument occupation so code noise averages out
 *   and carrier-phase ambiguities converge cleanly toward sub-0.30 m over 30–60 s.
 * - [KINEMATIC]: Relaxed (`2 m/√s`) process noise for walking while retaining carrier-phase smoothing.
 */
enum class RtkDynamicsMode(val label: String) {
    STATIC("Static (Monument)"),
    KINEMATIC("Kinematic (Moving)"),
}

/** How much each measurement is trusted. */
enum class MultipathModel(val label: String) {
    /** The original hand-set elevation and C/N0 weights. */
    HAND_SET("Hand-set weights"),

    /**
     * Weights fitted to one Hunters Point walk (2026-12-31) against its photogrammetric track, plus
     * a Doppler check that drops satellites whose range rate disagrees with the walk. The check
     * needs movement: on a still tripod a reflection has nearly the same Doppler as the direct signal.
     * Used in [RtkDynamicsMode.KINEMATIC] only; a tripod keeps the hand-set weights.
     */
    LEARNED("Learned multipath model"),
}

/** Snapshot of internal Float-RTK + Motooka GNSS/INS metrics rendered in UI and exported to logs. */
data class RtkSolverDiagnostics(
    val mode: String = "UNCORRECTED",
    val matchedSats: Int = 0,
    val ddCodePairs: Int = 0,
    val ddPhasePairs: Int = 0,
    val dualFreqPairs: Int = 0,
    val rejectedCodeOutliers: Int = 0,
    val dopplerRejected: Int = 0,
    val outvotedSats: Int = 0,
    val convergedEpochs: Int = 0,
    val baseStationId: Int? = null,
    val baseDistanceKm: Double? = null,
    val baseAgeSec: Double? = null,
    val ephemerisGpsCount: Int = 0,
    val ephemerisGalCount: Int = 0,
    val estimatedHzSigmaM: Double? = null,
    val zuptActive: Boolean = false,
    val adaptiveCodeScale: Double = 1.0,
    val imuTimeOffsetMs: Double = 0.0,
    val dopplerSpeedMps: Double? = null,
    val tdcpPairs: Int = 0,
    val tdcpActive: Boolean = false,
    val baroAidingActive: Boolean = false,
    val hatchSmoothedChannels: Int = 0,
    val fastFixReady: Boolean = false,
    val rtsSmoothedEpochs: Int = 0,
    val mscloPressureHpa: Double? = null,
    val mscloTempC: Double? = null,
    val mscloZwdCm: Double? = null,
    val mscloMaxRadarDbz: Int = 0,
    val radarImpactedSats: Int = 0,
    val statusDetail: String = "Waiting for RTCM3 & ephemeris...",
)

/**
 * Pure-Kotlin Double-Differenced Differential GNSS + Dual-Frequency Carrier-Phase Float-RTK EKF
 * (Path 1 architecture targeting sub-0.30 m / 1 ft accuracy on Pixel 9 with NYSNet VRS).
 *
 * ### Mathematical Summary
 * 1. **Frame**: Base ARP coordinates from RTCM 1005/1006 are in **NAD 83(2011) epoch 2010.00**,
 *    so the solved rover ECEF state `x[0..2]` is natively in **`PositionFrame.NAD83_2011`**.
 * 2. **Asynchronous epoch compensation (`t_rover != t_base`)**:
 *    Android GNSS epochs occur at fractional GPS seconds while RTCM MSM arrives at integer seconds.
 *    For each satellite, geometric light-time (`rho / c`, immune to large receiver clock bias!) is
 *    iterated separately at `t_rover` and `t_base` to compute exact satellite ECEF positions and
 *    clock drift `c * (dT_s(t_tx_r) - dT_s(t_tx_b))`, cancelling ~800 m/s satellite motion to < 1 mm.
 * 3. **Within-`(Constellation, Band)` Double Differencing**:
 *    Double differences are formed strictly inside `(GPS, L1)`, `(GPS, L5)`, `(GAL, E1)`, and
 *    `(GAL, E5a)` groups so receiver clocks, base clocks, inter-system biases (ISB), and smartphone
 *    inter-frequency biases (IFB) cancel identically.
 * 4. **Pivot-invariant EKF state vector**:
 *    State `x = [X, Y, Z, B_0, ..., B_{m-1}]` stores per-channel *single-difference* float
 *    ambiguities `B_k` (in meters), while double-difference rows place `+1` at `idx(sat)` and `-1`
 *    at `idx(pivot)`. This avoids resetting all ambiguities whenever the pivot satellite changes.
 * 5. **Numerical stability**:
 *    Uses exact block-correlated DD covariance `R` (off-diagonal `varPivot` within each pivot group)
 *    and Joseph-form covariance update `P = (I - K H) P (I - K H)^T + K R K^T` with symmetrization.
 */
class FloatRtkPositioningEngine(
    private val ephemerisStore: EphemerisStore,
    @Volatile var dynamicsMode: RtkDynamicsMode = RtkDynamicsMode.STATIC,
    private val multipathModel: MultipathModel = MultipathModel.HAND_SET,
    /** Removes the drift between the phone's carrier and code clocks. See [alignCarrierClock]. */
    private val alignCarrierClock: Boolean = false,
    /** Lets the satellites vote on each other's code ranges before the filter uses them. See [SatelliteVote]. */
    private val satelliteVote: Boolean = false,
) : PositioningEngine {

    private data class SignalKey(val sat: SatelliteKey, val band: GnssBand)

    private data class BaseChannelState(
        val obs: BaseSignalObservation,
        val towSeconds: Double,
        val receivedAtMs: Long,
    )

    private data class MatchedChannel(
        val key: SignalKey,
        val rover: RoverSignalObservation,
        val base: BaseChannelState,
        val satX: Double,
        val satY: Double,
        val satZ: Double,
        val satVx: Double = 0.0,
        val satVy: Double = 0.0,
        val satVz: Double = 0.0,
        val satClkRateMps: Double = 0.0,
        val hasSatVel: Boolean = false,
        val satClkRoverM: Double = 0.0,
        val rhoBaseM: Double,
        val satClkDiffM: Double,
        val elevationRad: Double,
        val azimuthRad: Double = 0.0,
        val tropoDiffM: Double = 0.0,
        val radarVarianceScale: Double = 1.0,
        val losX: Double,
        val losY: Double,
        val losZ: Double,
        val baseCycleSlip: Boolean,
    )

    /** Per-channel state for Yun's real-time carrier-smoothed code (Hatch) pre-filter. */
    private data class HatchChannelState(
        val smoothedPrM: Double,
        val prevPhaseM: Double,
        val prevTowSec: Double,
        val count: Int,
    )

    /** Previous-epoch carrier-phase snapshot for Yun's Step-2 TDCP 3D displacement solver. */
    private data class PrevTdcpChannel(
        val towSec: Double,
        val phaseM: Double,
        val satX: Double,
        val satY: Double,
        val satZ: Double,
        val satClkRoverM: Double,
    )

    /** 3D position snapshot recorded per epoch for Motooka fixed-interval RTS backward smoothing. */
    private class RtsEpochSnapshot(
        val timestampMs: Long,
        val elapsedRealtimeNanos: Long,
        val xPred: DoubleArray,
        val pPred: Array<DoubleArray>,
        val xUpd: DoubleArray,
        val pUpd: Array<DoubleArray>,
        val modeName: String,
    )

    private data class EkfUpdateResult(
        val ddCodeUsed: Int,
        val ddPhaseUsed: Int,
        val rejectedCodeOutliers: Int,
        val baroUsed: Boolean,
    )

    /** Epochs kept for backward smoothing. Raised during photo capture so a whole walk fits. */
    @Volatile
    var maxRtsHistory: Int = DEFAULT_RTS_HISTORY

    private val lock = Any()
    private val fallbackEngine = UncorrectedPassThroughEngine()

    private var baseArp: BaseStationPosition? = null
    private val baseChannels = HashMap<SignalKey, BaseChannelState>()
    private val prevBaseLockTime = HashMap<SignalKey, Int>()

    // EKF state: [X, Y, Z, B_0, B_1, ..., B_{m-1}] where B_k is float SD ambiguity in meters
    private var ekfInitialized = false
    private var ekfState = DoubleArray(3)
    private var ekfCov = Array(3) { DoubleArray(3) }
    private val ambiguityOrder = ArrayList<SignalKey>()
    private var lastEkfTowSec: Double? = null
    private var convergedEpochs: Int = 0
    private var latestRoverEpoch: RoverEpochObservations? = null

    // Carrier clock alignment: metres added to every rover carrier so it follows the code clock
    private var carrierOffsetM = 0.0
    private val prevCodeMinusCarrierM = HashMap<SignalKey, Double>()
    private var prevAlignTowSec: Double? = null
    private val dopplerRejectedKeys = HashSet<SignalKey>()
    private val ambiguityRateSigma = HashMap<SignalKey, Double>()

    /** Fitted on a walk. On tripods they made two of four test stops worse, so those keep the hand-set weights. */
    private val usesLearnedWeights: Boolean
        get() = multipathModel == MultipathModel.LEARNED && dynamicsMode == RtkDynamicsMode.KINEMATIC

    // Satellite vote: recent code ranges, and how far each satellite is from the majority
    private val voteWindow = ArrayDeque<List<MatchedChannel>>()
    private var disagreement: Map<SatelliteKey, Double> = emptyMap()
    private var votesHeld = 0
    private var latestSolution: PositionEstimate? = null

    // Motooka GNSS/INS + Yun Fast Real-Time (Hatch CSC, Two-Step Doppler->TDCP, Baro ECEF) state
    private val adaptiveGroupScale = HashMap<Pair<Constellation, GnssBand>, Double>()
    private val hatchStates = HashMap<SignalKey, HatchChannelState>()
    private val prevTdcpChannels = HashMap<SignalKey, PrevTdcpChannel>()
    private val rtsHistory = ArrayList<RtsEpochSnapshot>()
    private var lastDopplerVelEcef: DoubleArray? = null
    private var lastDopplerVelEnu: Triple<Double, Double, Double>? = null
    private var baroRefBiasM: Double? = null
    private var baroCalCount: Int = 0
    private var lastTdcpDeltaEcef: DoubleArray? = null
    private var lastTdcpPairsCount: Int = 0
    @Volatile
    private var atmosphereSnapshot: MscloAtmosphereSnapshot? = null

    /** Latest thread-safe solver telemetry snapshot for UI display and logging. */
    @Volatile
    var diagnostics: RtkSolverDiagnostics = RtkSolverDiagnostics()
        private set

    /**
     * Updates the live MSCLO atmospheric snapshot (QNH sea-level pressure, temperature,
     * Saastamoinen troposphere parameters, and 3D MRMS radar mosaic).
     */
    fun updateAtmosphere(snapshot: MscloAtmosphereSnapshot?) {
        synchronized(lock) {
            val prevP = atmosphereSnapshot?.weather?.seaLevelPressureHpa
            val nextP = snapshot?.weather?.seaLevelPressureHpa
            atmosphereSnapshot = snapshot
            // If MSCLO pressure reference newly arrives or shifts significantly, re-anchor baro bias cleanly
            if (nextP != null && (prevP == null || abs(nextP - prevP) > 0.4)) {
                baroRefBiasM = null
                baroCalCount = 0
            }
        }
    }

    /** Latest Doppler-derived rover ENU velocity `(vEast, vNorth, vUp)` in m/s (for GNSS–IMU time sync). */
    fun latestVelocityEnuMps(): Triple<Double, Double, Double>? = synchronized(lock) { lastDopplerVelEnu }

    /** Ingests a decoded RTCM3 message (`1005/1006`, `MSM4-7`, or `1019`) from the NTRIP thread. */
    fun onRtcmMessage(msg: DecodedRtcmMessage) {
        synchronized(lock) {
            when (msg) {
                is DecodedRtcmMessage.StationArp -> {
                    val prev = baseArp
                    baseArp = msg.position
                    // If the VRS virtual station re-anchors (> 50 m jump), reset ambiguities cleanly
                    if (prev != null) {
                        val jump = sqrt(
                            sq(prev.ecefX - msg.position.ecefX) +
                                sq(prev.ecefY - msg.position.ecefY) +
                                sq(prev.ecefZ - msg.position.ecefZ),
                        )
                        if (jump > 50.0) {
                            resetFilterInternal()
                        }
                    }
                }
                is DecodedRtcmMessage.MsmEpoch -> {
                    ingestBaseEpoch(msg.epoch)
                }
                is DecodedRtcmMessage.Ephemeris -> {
                    ephemerisStore.put(msg.ephemeris)
                }
                is DecodedRtcmMessage.Unhandled -> Unit
            }
        }
    }

    /**
     * Runs one tightly coupled GNSS/INS Float-RTK EKF cycle for an incoming raw rover GNSS epoch,
     * optionally fused with a time-synchronized [imuWindow] (ZUPT + dynamic process noise + velocity
     * aiding) and Motooka innovation-based adaptive measurement weighting.
     */
    fun onRoverEpoch(
        epoch: RoverEpochObservations,
        approxLocation: Location?,
        imuWindow: ImuMotionWindow? = null,
    ): PositionEstimate? {
        synchronized(lock) {
            latestRoverEpoch = epoch
            val aligned = if (alignCarrierClock) alignCarrierClock(epoch) else epoch
            val solved = solveEpochInternal(aligned, approxLocation, imuWindow)
            if (solved != null) {
                latestSolution = solved
            }
            return solved
        }
    }

    /**
     * Puts the carrier phase on the same clock as the pseudorange.
     *
     * A Pixel 9 steers the clock behind its pseudoranges but lets the one behind its accumulated
     * delta range run free, and they part by about 770 m every second. Double differencing hides
     * that only between channels that started together: an ambiguity created later, or carried
     * across a slip, starts out kilometres from the rest, fails the phase gate, and is reset
     * forever, so the engine drops to code alone within half a minute. It also makes every
     * code-minus-carrier comparison see a jump, so the Hatch filter restarts each epoch.
     *
     * The drift is the same on every satellite, so each epoch's median change in code minus
     * carrier measures it, and whatever is left on one channel is its own noise and multipath.
     */
    private fun alignCarrierClock(epoch: RoverEpochObservations): RoverEpochObservations {
        fun codeMinusCarrier(o: RoverSignalObservation) =
            o.pseudorangeM - o.carrierPhaseCycles!! * o.band.wavelengthM

        val withPhase = epoch.observations.filter { it.carrierPhaseCycles != null }
        val dt = prevAlignTowSec?.let { BroadcastEphemeris.wrapHalfWeek(epoch.gpsTowSeconds - it) }
        val steps = withPhase.filter { !it.cycleSlipOrReset }.mapNotNull { o ->
            prevCodeMinusCarrierM[SignalKey(o.sat, o.band)]?.let { codeMinusCarrier(o) - it }
        }
        // Nothing carried over, so the old ambiguities can't be tied to the new carrier
        val lost = prevAlignTowSec != null && (dt == null || dt !in 0.05..3.0 || steps.size < 3)
        if (!lost && steps.isNotEmpty()) carrierOffsetM += medianDouble(steps)

        prevAlignTowSec = epoch.gpsTowSeconds
        prevCodeMinusCarrierM.clear()
        for (o in withPhase) prevCodeMinusCarrierM[SignalKey(o.sat, o.band)] = codeMinusCarrier(o)
        return epoch.copy(
            observations = epoch.observations.map { o ->
                val cp = o.carrierPhaseCycles ?: return@map o
                o.copy(
                    carrierPhaseCycles = cp + carrierOffsetM / o.band.wavelengthM,
                    cycleSlipOrReset = o.cycleSlipOrReset || lost,
                )
            },
        )
    }

    /**
     * Runs a Motooka fixed-interval **Rauch–Tung–Striebel (RTS) backward smoother** over the
     * current occupation window's recorded EKF snapshots (`rtsHistory`), propagating end-of-window
     * converged information backward across all epochs to remove early-window and late-multipath
     * transients.
     */
    fun computeRtsSmoothedEstimate(): PositionEstimate? {
        synchronized(lock) {
            val n = rtsHistory.size
            if (n == 0) return latestSolution
            if (n == 1) return latestSolution

            val (xSmooth, pSmooth) = rtsBackwardPass()

            // In STATIC mode, combine the converged portion of the RTS-smoothed trajectory via
            // Huber-weighted inverse-trace consensus so a late multipath tug cannot skew the result.
            val (finalEcef, finalCov) = if (dynamicsMode == RtkDynamicsMode.STATIC && n >= 4) {
                val startIdx = if (n >= 12) n / 4 else 0
                val slice = (startIdx until n).toList()

                // Component-wise median anchor in ECEF for Huber robustness
                val medX = medianDouble(slice.map { xSmooth[it][0] })
                val medY = medianDouble(slice.map { xSmooth[it][1] })
                val medZ = medianDouble(slice.map { xSmooth[it][2] })

                var sumW = 0.0
                var accX = 0.0
                var accY = 0.0
                var accZ = 0.0
                for (idx in slice) {
                    val trace = (pSmooth[idx][0][0] + pSmooth[idx][1][1] + pSmooth[idx][2][2]).coerceAtLeast(1e-4)
                    val dist = sqrt(
                        sq(xSmooth[idx][0] - medX) + sq(xSmooth[idx][1] - medY) + sq(xSmooth[idx][2] - medZ),
                    )
                    val sigma3d = sqrt(trace)
                    val huber = if (dist > 1.5 * sigma3d) (1.5 * sigma3d) / dist else 1.0
                    val w = huber / trace
                    accX += w * xSmooth[idx][0]
                    accY += w * xSmooth[idx][1]
                    accZ += w * xSmooth[idx][2]
                    sumW += w
                }
                val consensus = if (sumW > 0.0) {
                    doubleArrayOf(accX / sumW, accY / sumW, accZ / sumW)
                } else {
                    xSmooth[n - 1]
                }
                consensus to pSmooth[n - 1]
            } else {
                xSmooth[n - 1] to pSmooth[n - 1]
            }

            val (latDeg, lonDeg, ellipH) = ecefToGeodeticGrs80(finalEcef[0], finalEcef[1], finalEcef[2])
            val hzSigma = computeHorizontalSigmaMetersFromCov(latDeg, lonDeg, finalCov)
            diagnostics = diagnostics.copy(
                estimatedHzSigmaM = hzSigma,
                rtsSmoothedEpochs = n,
            )
            return PositionEstimate(
                state = SolutionState.SOLUTION_AVAILABLE,
                timestampMs = rtsHistory.last().timestampMs,
                latitudeDeg = latDeg,
                longitudeDeg = lonDeg,
                altitudeEllipsoidalM = ellipH,
                horizontalAccuracyM = hzSigma.toFloat(),
                note = "RTS-smoothed (${n} ep) ${rtsHistory.last().modeName}",
                frame = PositionFrame.NAD83_2011,
            )
        }
    }

    /** Backward RTS recursion over [rtsHistory]. Caller must hold [lock]. */
    private fun rtsBackwardPass(): Pair<Array<DoubleArray>, Array<Array<DoubleArray>>> {
        val n = rtsHistory.size
        val xSmooth = Array(n) { rtsHistory[it].xUpd.copyOf() }
        val pSmooth = Array(n) { idx -> Array(3) { r -> rtsHistory[idx].pUpd[r].copyOf() } }

        // Exact 3D RTS backward recursion: k = n-2 down to 0
        for (k in (n - 2) downTo 0) {
            val pPredNextInv = invertSymmetric(rtsHistory[k + 1].pPred) ?: continue
            // C_k = P_{k|k} * P_{k+1|k}^{-1} (F_k = I_3 for position state)
            val cMat = multiply3x3(rtsHistory[k].pUpd, pPredNextInv)

            val dx = DoubleArray(3) { i -> xSmooth[k + 1][i] - rtsHistory[k + 1].xPred[i] }
            for (i in 0..2) {
                var corr = 0.0
                for (j in 0..2) corr += cMat[i][j] * dx[j]
                xSmooth[k][i] = rtsHistory[k].xUpd[i] + corr
            }

            val dp = Array(3) { r ->
                DoubleArray(3) { c -> pSmooth[k + 1][r][c] - rtsHistory[k + 1].pPred[r][c] }
            }
            val cDp = multiply3x3(cMat, dp)
            val cT = transpose3x3(cMat)
            val cDpCt = multiply3x3(cDp, cT)
            val pNew = Array(3) { r ->
                DoubleArray(3) { c -> rtsHistory[k].pUpd[r][c] + cDpCt[r][c] }
            }
            for (r in 0..2) {
                for (c in r + 1..2) {
                    val avg = 0.5 * (pNew[r][c] + pNew[c][r])
                    pNew[r][c] = avg
                    pNew[c][r] = avg
                }
            }
            pSmooth[k] = pNew
        }
        return xSmooth to pSmooth
    }

    /** Whole RTS-smoothed antenna path (NAD 83(2011) ECEF), oldest first, for photo geotagging. */
    fun computeRtsTrajectory(): List<TrajectoryPoint> = synchronized(lock) {
        val (xs, ps) = rtsBackwardPass()
        rtsHistory.mapIndexed { i, h ->
            TrajectoryPoint(
                h.elapsedRealtimeNanos, h.timestampMs, xs[i][0], xs[i][1], xs[i][2], ps[i], h.modeName,
            )
        }
    }

    /**
     * Forward-filtered antenna path, oldest first: what each epoch knew at the time.
     *
     * Scatter has to be measured on this, not on the smoothed path. RTS fits one consistent track
     * through a whole occupation, so the spread of the smoothed points reports how stiff the
     * filter is rather than how noisy the observations were: a tripod minute can smooth to a few
     * millimetres while its live epochs wander most of a metre.
     */
    fun computeLiveTrajectory(): List<TrajectoryPoint> = synchronized(lock) {
        rtsHistory.map { h ->
            TrajectoryPoint(
                h.elapsedRealtimeNanos, h.timestampMs, h.xUpd[0], h.xUpd[1], h.xUpd[2], h.pUpd, h.modeName,
            )
        }
    }

    /** Most recent forward-filtered epoch, or null before the first solution. */
    fun latestTrajectoryPoint(): TrajectoryPoint? = synchronized(lock) {
        rtsHistory.lastOrNull()?.let { h ->
            TrajectoryPoint(
                h.elapsedRealtimeNanos, h.timestampMs, h.xUpd[0], h.xUpd[1], h.xUpd[2], h.pUpd, h.modeName,
            )
        }
    }

    /** Clears EKF position covariance, float ambiguities, adaptive scales, and RTS history. */
    fun resetFilter() {
        synchronized(lock) {
            resetFilterInternal()
        }
    }

    private fun resetFilterInternal() {
        ekfInitialized = false
        ekfState = DoubleArray(3)
        ekfCov = Array(3) { DoubleArray(3) }
        ambiguityOrder.clear()
        adaptiveGroupScale.clear()
        hatchStates.clear()
        prevTdcpChannels.clear()
        rtsHistory.clear()
        lastDopplerVelEcef = null
        lastDopplerVelEnu = null
        lastTdcpDeltaEcef = null
        lastTdcpPairsCount = 0
        baroRefBiasM = null
        baroCalCount = 0
        lastEkfTowSec = null
        convergedEpochs = 0
        latestSolution = null
        voteWindow.clear()
        disagreement = emptyMap()
        votesHeld = 0
    }

    /** Returns the latest fresh Float-RTK solution (<= 5 s old), or falls back to standalone GPS. */
    override fun update(
        phoneLocation: Location?,
        observations: GnssObservationSummary?,
        rtcmAgeMs: Long?,
    ): PositionEstimate? {
        synchronized(lock) {
            val sol = latestSolution
            val nowMs = System.currentTimeMillis()
            if (sol != null && (nowMs - sol.timestampMs) <= 5_000L && (rtcmAgeMs == null || rtcmAgeMs <= 10_000L)) {
                return sol
            }
            return fallbackEngine.update(phoneLocation, observations, rtcmAgeMs)
        }
    }

    private fun ingestBaseEpoch(epoch: BaseEpochObservations) {
        for (obs in epoch.observations) {
            val key = SignalKey(obs.sat, obs.band)
            baseChannels[key] = BaseChannelState(
                obs = obs,
                towSeconds = epoch.towSeconds,
                receivedAtMs = epoch.receivedAtMs,
            )
        }
        val cutoff = epoch.receivedAtMs - 15_000L
        baseChannels.entries.removeAll { it.value.receivedAtMs < cutoff }
    }

    private fun solveEpochInternal(
        roverEpoch: RoverEpochObservations,
        approxLocation: Location?,
        imuWindow: ImuMotionWindow?,
    ): PositionEstimate? {
        val gpsEphCount = ephemerisStore.satelliteCount(Constellation.GPS)
        val galEphCount = ephemerisStore.satelliteCount(Constellation.GALILEO)

        val arp = baseArp
        if (arp == null) {
            diagnostics = RtkSolverDiagnostics(
                ephemerisGpsCount = gpsEphCount,
                ephemerisGalCount = galEphCount,
                zuptActive = imuWindow?.isStationary == true,
                imuTimeOffsetMs = imuWindow?.appliedTimeOffsetMs ?: 0.0,
                statusDetail = "Waiting for RTCM 1005/1006 base station ARP...",
            )
            return null
        }

        if (gpsEphCount + galEphCount == 0) {
            diagnostics = RtkSolverDiagnostics(
                baseStationId = arp.stationId,
                ephemerisGpsCount = 0,
                ephemerisGalCount = 0,
                zuptActive = imuWindow?.isStationary == true,
                imuTimeOffsetMs = imuWindow?.appliedTimeOffsetMs ?: 0.0,
                statusDetail = "Waiting for broadcast ephemeris (IGS/NOAA/Nav)...",
            )
            return null
        }

        val basePos = applyBaseAntennaHeight(arp)

        // Seed initial rover linearization point in NAD 83(2011) ECEF
        val seedEcef = when {
            ekfInitialized -> GeodeticErrorCalculator.Ecef(ekfState[0], ekfState[1], ekfState[2])
            approxLocation != null -> {
                val epochYr = GeodeticErrorCalculator.epochYearFromTimestampMs(roverEpoch.receivedAtMs)
                val wgs = GeodeticErrorCalculator.geodeticToEcef(
                    approxLocation.latitude,
                    approxLocation.longitude,
                    if (approxLocation.hasAltitude()) approxLocation.altitude else 0.0,
                    useWgs84Ellipsoid = true,
                )
                GeodeticErrorCalculator.transformItrf2020ToNad83(wgs, epochYr)
            }
            else -> basePos
        }

        val rawMatched = matchObservations(roverEpoch, basePos, seedEcef)
        // Yun real-time carrier-smoothed code (Hatch) pre-filter cuts cold-start code noise ~2-3x
        val (smoothed, hatchCount) = applyHatchCodeSmoothing(rawMatched, roverEpoch.gpsTowSeconds)

        // Yun Step 1: Solve GNSS Doppler 3D rover velocity (coarse FDE reference + time sync)
        val dopplerVelEcef = estimateRoverVelocityEcef(smoothed)
        // A carrier whose range rate disagrees with the walk is following a reflection: start it over
        val matched = if (dopplerRejectedKeys.isEmpty()) {
            smoothed
        } else {
            smoothed.map {
                if (it.key in dopplerRejectedKeys) it.copy(rover = it.rover.copy(cycleSlipOrReset = true)) else it
            }
        }

        val distinctSats = matched.map { it.key.sat }.toSet().size
        val minBaseAgeSec = matched.minOfOrNull {
            abs(BroadcastEphemeris.wrapHalfWeek(roverEpoch.gpsTowSeconds - it.base.towSeconds))
        }
        val baseDistKm = sqrt(
            sq(seedEcef.x - basePos.x) + sq(seedEcef.y - basePos.y) + sq(seedEcef.z - basePos.z),
        ) / 1000.0

        val zuptActive = imuWindow?.isStationary == true

        if (dopplerVelEcef != null) {
            lastDopplerVelEcef = dopplerVelEcef
            val (sLat, sLon, _) = ecefToGeodeticGrs80(seedEcef.x, seedEcef.y, seedEcef.z)
            lastDopplerVelEnu = ecefVecToEnu(sLat, sLon, dopplerVelEcef[0], dopplerVelEcef[1], dopplerVelEcef[2])
        }
        val dopplerSpeed = dopplerVelEcef?.let { sqrt(sq(it[0]) + sq(it[1]) + sq(it[2])) }

        // Group strictly within (Constellation, Band) to cancel ISB & IFB; need >= 2 sats per group
        val groups = matched.groupBy { it.key.sat.constellation to it.key.band }
            .filterValues { it.size >= 2 }

        val totalCodeDd = groups.values.sumOf { it.size - 1 }
        if (totalCodeDd < 4 || distinctSats < 4) {
            diagnostics = RtkSolverDiagnostics(
                mode = "UNCORRECTED",
                matchedSats = distinctSats,
                ddCodePairs = totalCodeDd,
                baseStationId = arp.stationId,
                baseDistanceKm = baseDistKm,
                baseAgeSec = minBaseAgeSec,
                ephemerisGpsCount = gpsEphCount,
                ephemerisGalCount = galEphCount,
                zuptActive = zuptActive,
                imuTimeOffsetMs = imuWindow?.appliedTimeOffsetMs ?: 0.0,
                dopplerSpeedMps = dopplerSpeed,
                hatchSmoothedChannels = hatchCount,
                statusDetail = "Need ≥4 common sats with fresh RTCM (have $distinctSats sats, $totalCodeDd DD pairs)",
            )
            return null
        }

        val voted = if (satelliteVote && dynamicsMode == RtkDynamicsMode.STATIC) {
            holdVote(matched, seedEcef)
        } else {
            voteWindow.clear()
            disagreement = emptyMap()
            null
        }
        // Started in the wrong place: past the code gate the filter throws out the good ranges and
        // never finds its way back, so start over from the vote. Only early on, before it has settled.
        if (voted != null && ekfInitialized && votesHeld in VOTE_RESTART_EPOCHS &&
            range(voted.x, voted.y, voted.z, ekfState[0], ekfState[1], ekfState[2]) > CODE_GATE_M
        ) {
            val window = ArrayList(voteWindow)
            val verdict = disagreement
            val held = votesHeld // a restart must not reopen its own window
            resetFilterInternal()
            voteWindow.addAll(window)
            disagreement = verdict
            votesHeld = held
        }

        var tdcpDeltaEcef: DoubleArray? = null
        var tdcpUsedPairs = 0

        if (!ekfInitialized) {
            val wlsPos = voted ?: solveDgnssCodeWls(seedEcef, groups) ?: run {
                diagnostics = RtkSolverDiagnostics(
                    mode = "UNCORRECTED",
                    matchedSats = distinctSats,
                    ddCodePairs = totalCodeDd,
                    baseStationId = arp.stationId,
                    baseDistanceKm = baseDistKm,
                    baseAgeSec = minBaseAgeSec,
                    ephemerisGpsCount = gpsEphCount,
                    ephemerisGalCount = galEphCount,
                    zuptActive = zuptActive,
                    imuTimeOffsetMs = imuWindow?.appliedTimeOffsetMs ?: 0.0,
                    dopplerSpeedMps = dopplerSpeed,
                    hatchSmoothedChannels = hatchCount,
                    statusDetail = "Initial DGNSS WLS failed to converge (poor geometry)",
                )
                return null
            }
            ekfState = doubleArrayOf(wlsPos.x, wlsPos.y, wlsPos.z)
            ekfCov = Array(3) { r -> DoubleArray(3) { c -> if (r == c) INITIAL_POS_VAR_M2 else 0.0 } }
            ambiguityOrder.clear()
            rtsHistory.clear()
            ekfInitialized = true
            lastEkfTowSec = roverEpoch.gpsTowSeconds
            convergedEpochs = 0
        } else {
            val dt = lastEkfTowSec?.let {
                BroadcastEphemeris.wrapHalfWeek(roverEpoch.gpsTowSeconds - it)
            } ?: 1.0
            if (dt > 15.0 || dt < -1.0) {
                resetFilterInternal()
                return solveEpochInternal(roverEpoch, approxLocation, imuWindow)
            }
            val dtClamped = dt.coerceIn(0.05, 15.0)
            // Yun Step 2: Doppler-screened TDCP centimeter-level 3D displacement solver
            val prevPosEcef = GeodeticErrorCalculator.Ecef(ekfState[0], ekfState[1], ekfState[2])
            val tdcpResult = estimateYunStep2TdcpDisplacement(
                matched = matched,
                currTowSec = roverEpoch.gpsTowSeconds,
                prevRoverPos = prevPosEcef,
                step1DopplerVelEcef = dopplerVelEcef,
                dtSec = dtClamped,
                zuptActive = zuptActive,
            )
            if (tdcpResult != null) {
                val tdcpDelta = tdcpResult.first
                tdcpDeltaEcef = tdcpDelta
                tdcpUsedPairs = tdcpResult.second
                lastTdcpDeltaEcef = tdcpDelta
                lastTdcpPairsCount = tdcpUsedPairs
                // Update ENU velocity with centimeter-accurate TDCP velocity for time sync
                val (pLat, pLon, _) = ecefToGeodeticGrs80(prevPosEcef.x, prevPosEcef.y, prevPosEcef.z)
                lastDopplerVelEnu = ecefVecToEnu(
                    pLat,
                    pLon,
                    tdcpDelta[0] / dtClamped,
                    tdcpDelta[1] / dtClamped,
                    tdcpDelta[2] / dtClamped,
                )
            } else {
                lastTdcpDeltaEcef = null
                lastTdcpPairsCount = 0
            }

            ambiguityRateSigma.clear()
            if (usesLearnedWeights) {
                for (ch in matched) {
                    val extra = learnedDopplerSigmaMps(ch) - 0.06
                    if (extra > 0.0) ambiguityRateSigma[ch.key] = extra
                }
            }
            predictEkf(dtClamped, imuWindow, dopplerVelEcef, tdcpDeltaEcef)
            lastEkfTowSec = roverEpoch.gpsTowSeconds
        }

        // Snapshot predicted 3D position + covariance for RTS backward smoother
        val xPredSnap = doubleArrayOf(ekfState[0], ekfState[1], ekfState[2])
        val pPredSnap = Array(3) { r -> DoubleArray(3) { c -> ekfCov[r][c] } }

        // Recompute line-of-sight unit vectors at the predicted EKF position
        val predPos = GeodeticErrorCalculator.Ecef(ekfState[0], ekfState[1], ekfState[2])
        val updatedGroups = groups.mapValues { (_, list) ->
            list.map { ch ->
                val dx = ch.satX - predPos.x
                val dy = ch.satY - predPos.y
                val dz = ch.satZ - predPos.z
                val rho = sqrt(dx * dx + dy * dy + dz * dz)
                ch.copy(losX = dx / rho, losY = dy / rho, losZ = dz / rho)
            }
        }

        // Yun Barometric Altitude ECEF target (prefers MSCLO QNH+Temp hypsometric height when available,
        // activated after unbiased multi-epoch warmup so noisy epoch-2 height never biases the EKF)
        val mscloAtmo = atmosphereSnapshot
        val mscloWeather = mscloAtmo?.weather
        val rawBaroAlt = when {
            imuWindow?.pressureHpa != null && mscloWeather != null ->
                mscloWeather.pressureToOrthometricAltitudeM(imuWindow.pressureHpa)
            else -> imuWindow?.baroAltitudeM
        }
        val calibratedBaroEllipH = if (
            rawBaroAlt != null &&
            baroRefBiasM != null &&
            baroCalCount >= BARO_MIN_CAL_EPOCHS
        ) {
            rawBaroAlt + baroRefBiasM!!
        } else {
            null
        }

        syncAmbiguityStates(updatedGroups)
        val (ddCodeUsed, ddPhaseUsed, rejectedCodeOutliers, baroUsed) = updateEkfWithDoubleDifferences(
            groups = updatedGroups,
            predPos = predPos,
            calibratedBaroEllipHM = calibratedBaroEllipH,
            zuptActive = zuptActive,
        )

        // Update previous-epoch TDCP and base lock-time caches
        for (ch in matched) {
            prevBaseLockTime[ch.key] = ch.base.obs.lockTimeIndicator
            val cp = ch.rover.carrierPhaseCycles
            if (cp != null && !ch.rover.cycleSlipOrReset) {
                prevTdcpChannels[ch.key] = PrevTdcpChannel(
                    towSec = roverEpoch.gpsTowSeconds,
                    phaseM = cp * ch.key.band.wavelengthM,
                    satX = ch.satX,
                    satY = ch.satY,
                    satZ = ch.satZ,
                    satClkRoverM = ch.satClkRoverM,
                )
            } else {
                prevTdcpChannels.remove(ch.key)
            }
        }

        val meanAdaptiveScale = if (adaptiveGroupScale.isNotEmpty()) {
            adaptiveGroupScale.values.average()
        } else {
            1.0
        }

        if (ddCodeUsed + ddPhaseUsed < 3) {
            diagnostics = RtkSolverDiagnostics(
                mode = "UNCORRECTED",
                matchedSats = distinctSats,
                ddCodePairs = ddCodeUsed,
                ddPhasePairs = ddPhaseUsed,
                rejectedCodeOutliers = rejectedCodeOutliers,
                baseStationId = arp.stationId,
                baseDistanceKm = baseDistKm,
                baseAgeSec = minBaseAgeSec,
                ephemerisGpsCount = gpsEphCount,
                ephemerisGalCount = galEphCount,
                zuptActive = zuptActive,
                adaptiveCodeScale = meanAdaptiveScale,
                imuTimeOffsetMs = imuWindow?.appliedTimeOffsetMs ?: 0.0,
                dopplerSpeedMps = dopplerSpeed,
                tdcpPairs = tdcpUsedPairs,
                tdcpActive = tdcpDeltaEcef != null,
                baroAidingActive = baroUsed,
                hatchSmoothedChannels = hatchCount,
                statusDetail = "Measurements rejected by outlier gate (multipath)",
            )
            return null
        }

        convergedEpochs++

        val modeName = if (ddPhaseUsed >= 3) "FLOAT_RTK" else "DGNSS_CODE"
        // Append epoch to RTS fixed-interval backward smoother buffer
        rtsHistory.add(
            RtsEpochSnapshot(
                timestampMs = roverEpoch.receivedAtMs,
                elapsedRealtimeNanos = roverEpoch.elapsedRealtimeNanos,
                xPred = xPredSnap,
                pPred = pPredSnap,
                xUpd = doubleArrayOf(ekfState[0], ekfState[1], ekfState[2]),
                pUpd = Array(3) { r -> DoubleArray(3) { c -> ekfCov[r][c] } },
                modeName = modeName,
            ),
        )
        while (rtsHistory.size > maxRtsHistory) {
            rtsHistory.removeAt(0)
        }

        val (latDeg, lonDeg, ellipH) = ecefToGeodeticGrs80(ekfState[0], ekfState[1], ekfState[2])
        val hzSigma = computeHorizontalSigmaMeters(latDeg, lonDeg)

        // Calibrate barometric height bias: exact running mean during warmup, then slow EMA
        if (rawBaroAlt != null && convergedEpochs >= 1) {
            val instantBias = ellipH - rawBaroAlt
            val prevBias = baroRefBiasM
            baroCalCount++
            baroRefBiasM = if (prevBias == null || baroCalCount <= 1) {
                instantBias
            } else if (baroCalCount <= BARO_MIN_CAL_EPOCHS) {
                prevBias + (instantBias - prevBias) / baroCalCount
            } else {
                (1.0 - BARO_BIAS_EMA_ALPHA) * prevBias + BARO_BIAS_EMA_ALPHA * instantBias
            }
        }

        val dualFreqCount = matched.groupBy { it.key.sat }.count { (_, s) ->
            s.any { it.key.band == GnssBand.L1_E1 } && s.any { it.key.band == GnssBand.L5_E5A }
        }
        val radarImpactedSats = matched
            .filter { it.radarVarianceScale > 1.01 }
            .map { it.key.sat }
            .toSet()
            .size
        val mscloZwdCm = mscloWeather?.computeZenithTroposphereM(latDeg, ellipH.coerceAtLeast(0.0))?.let {
            it.zwdM * 100.0
        }
        val mscloMaxDbz = maxOf(mscloWeather?.maxColumnDbz ?: 0, mscloAtmo?.radar?.maxDbz ?: 0)
        val tdcpActive = tdcpDeltaEcef != null
        val fastFixReady = modeName == "FLOAT_RTK" &&
            convergedEpochs >= 10 &&
            (tdcpActive || zuptActive) &&
            hzSigma <= 1.0
        val rejTag = if (rejectedCodeOutliers > 0) " • ${rejectedCodeOutliers} MP rej" else ""
        val zuptTag = if (zuptActive) " • ZUPT" else ""
        val tdcpTag = if (tdcpActive) " • TDCP:$tdcpUsedPairs" else ""

        diagnostics = RtkSolverDiagnostics(
            mode = modeName,
            matchedSats = distinctSats,
            ddCodePairs = ddCodeUsed,
            ddPhasePairs = ddPhaseUsed,
            dualFreqPairs = dualFreqCount,
            rejectedCodeOutliers = rejectedCodeOutliers,
            dopplerRejected = dopplerRejectedKeys.size,
            outvotedSats = disagreement.count { it.value > SatelliteVote.OUTVOTED },
            convergedEpochs = convergedEpochs,
            baseStationId = arp.stationId,
            baseDistanceKm = baseDistKm,
            baseAgeSec = minBaseAgeSec,
            ephemerisGpsCount = gpsEphCount,
            ephemerisGalCount = galEphCount,
            estimatedHzSigmaM = hzSigma,
            zuptActive = zuptActive,
            adaptiveCodeScale = meanAdaptiveScale,
            imuTimeOffsetMs = imuWindow?.appliedTimeOffsetMs ?: 0.0,
            dopplerSpeedMps = dopplerSpeed,
            tdcpPairs = tdcpUsedPairs,
            tdcpActive = tdcpActive,
            baroAidingActive = baroUsed,
            hatchSmoothedChannels = hatchCount,
            fastFixReady = fastFixReady,
            rtsSmoothedEpochs = rtsHistory.size,
            mscloPressureHpa = mscloWeather?.seaLevelPressureHpa,
            mscloTempC = mscloWeather?.tempC,
            mscloZwdCm = mscloZwdCm,
            mscloMaxRadarDbz = mscloMaxDbz,
            radarImpactedSats = radarImpactedSats,
            statusDetail = String.format(
                Locale.US,
                "%s (%s%s%s) • %d sats (%d L1+L5) • DD %d/%d%s • σHz %.2f m",
                modeName,
                dynamicsMode.name,
                zuptTag,
                tdcpTag,
                distinctSats,
                dualFreqCount,
                ddCodeUsed,
                ddPhaseUsed,
                rejTag,
                hzSigma,
            ),
        )

        return PositionEstimate(
            state = SolutionState.SOLUTION_AVAILABLE,
            timestampMs = roverEpoch.receivedAtMs,
            latitudeDeg = latDeg,
            longitudeDeg = lonDeg,
            altitudeEllipsoidalM = ellipH,
            horizontalAccuracyM = hzSigma.toFloat(),
            note = diagnostics.statusDetail,
            frame = PositionFrame.NAD83_2011,
        )
    }

    /**
     * Pairs rover and base observations on `(Satellite, Band)`, applying strict urban multipath
     * screening (`el >= 15°`, `C/N0 >= 26 dB-Hz` on L1/E1, `>= 22 dB-Hz` on L5/E5a, raw PR unc `<= 15 m`)
     * with automatic fallback to relaxed thresholds (`12° / 20 dB-Hz`) only if fewer than 4 distinct
     * satellites survive the strict screen.
     */
    private fun matchObservations(
        roverEpoch: RoverEpochObservations,
        basePos: GeodeticErrorCalculator.Ecef,
        approxRover: GeodeticErrorCalculator.Ecef,
    ): List<MatchedChannel> {
        val strict = matchObservationsWithThresholds(
            roverEpoch = roverEpoch,
            basePos = basePos,
            approxRover = approxRover,
            minElevationRad = MIN_ELEVATION_STRICT_RAD,
            minCn0L1 = MIN_CN0_L1_STRICT_DBHZ,
            minCn0L5 = MIN_CN0_L5_STRICT_DBHZ,
        )
        val strictDistinctSats = strict.map { it.key.sat }.toSet().size
        val strictDdCount = strict.groupBy { it.key.sat.constellation to it.key.band }
            .filterValues { it.size >= 2 }
            .values
            .sumOf { it.size - 1 }
        if (strictDistinctSats >= 4 && strictDdCount >= 4) {
            return strict
        }
        return matchObservationsWithThresholds(
            roverEpoch = roverEpoch,
            basePos = basePos,
            approxRover = approxRover,
            minElevationRad = MIN_ELEVATION_FALLBACK_RAD,
            minCn0L1 = MIN_CN0_FALLBACK_DBHZ,
            minCn0L5 = MIN_CN0_FALLBACK_DBHZ,
        )
    }

    private fun matchObservationsWithThresholds(
        roverEpoch: RoverEpochObservations,
        basePos: GeodeticErrorCalculator.Ecef,
        approxRover: GeodeticErrorCalculator.Ecef,
        minElevationRad: Double,
        minCn0L1: Double,
        minCn0L5: Double,
    ): List<MatchedChannel> {
        val (approxLat, approxLon, approxH) = ecefToGeodeticGrs80(approxRover.x, approxRover.y, approxRover.z)
        val (_, _, baseH) = ecefToGeodeticGrs80(basePos.x, basePos.y, basePos.z)
        val atmo = atmosphereSnapshot
        val weather = atmo?.weather
        val radar = atmo?.radar
        val roverAltMslKm = (approxH + 32.0).coerceAtLeast(0.0) / 1000.0
        val result = ArrayList<MatchedChannel>()

        for (rObs in roverEpoch.observations) {
            val minCn0 = if (rObs.band == GnssBand.L5_E5A) minCn0L5 else minCn0L1
            if (rObs.cn0DbHz < minCn0) continue
            if (rObs.pseudorangeUncertaintyM > MAX_PR_UNCERTAINTY_M) continue
            val key = SignalKey(rObs.sat, rObs.band)
            val bCh = baseChannels[key] ?: continue

            val ageSec = abs(BroadcastEphemeris.wrapHalfWeek(roverEpoch.gpsTowSeconds - bCh.towSeconds))
            if (ageSec > MAX_BASE_AGE_SEC) continue

            val eph = ephemerisStore.getBest(rObs.sat, roverEpoch.gpsTowSeconds) ?: continue

            // Geometric light-time iteration (never divide clock-biased pseudorange by c!)
            val initSatR = eph.computeSatelliteState(roverEpoch.gpsTowSeconds - 0.075, 0.075)
            val flightR = range(initSatR.ecefX, initSatR.ecefY, initSatR.ecefZ, approxRover.x, approxRover.y, approxRover.z) /
                SPEED_OF_LIGHT_MPS
            val txTowR = roverEpoch.gpsTowSeconds - flightR
            val satAtRover = eph.computeSatelliteState(txTowR, flightR)

            val initSatB = eph.computeSatelliteState(bCh.towSeconds - 0.075, 0.075)
            val flightB = range(initSatB.ecefX, initSatB.ecefY, initSatB.ecefZ, basePos.x, basePos.y, basePos.z) /
                SPEED_OF_LIGHT_MPS
            val txTowB = bCh.towSeconds - flightB
            val satAtBase = eph.computeSatelliteState(txTowB, flightB)

            val dxR = satAtRover.ecefX - approxRover.x
            val dyR = satAtRover.ecefY - approxRover.y
            val dzR = satAtRover.ecefZ - approxRover.z
            val rhoR = sqrt(dxR * dxR + dyR * dyR + dzR * dzR)
            if (rhoR < 15_000_000.0 || rhoR > 36_000_000.0) continue

            val (azRad, elRad) = computeAzElRad(approxLat, approxLon, dxR, dyR, dzR, rhoR)
            if (elRad < minElevationRad) continue

            val tropoDiffM = weather?.differentialSlantTropoM(
                latDeg = approxLat,
                roverHeightMslM = approxH,
                baseHeightMslM = baseH,
                elRad = elRad,
            ) ?: 0.0
            val radarScale = radar?.evaluateSatelliteRay(
                roverLatDeg = approxLat,
                roverLonDeg = approxLon,
                roverAltMslKm = roverAltMslKm,
                azRad = azRad,
                elRad = elRad,
            )?.varianceScale ?: 1.0

            val dxB = satAtBase.ecefX - basePos.x
            val dyB = satAtBase.ecefY - basePos.y
            val dzB = satAtBase.ecefZ - basePos.z
            val rhoB = sqrt(dxB * dxB + dyB * dyB + dzB * dzB)

            val satClkDiffM = (satAtRover.clockBiasSec - satAtBase.clockBiasSec) * SPEED_OF_LIGHT_MPS
            val prevLock = prevBaseLockTime[key]
            val baseSlip = bCh.obs.lockTimeIndicator == 0 ||
                (prevLock != null && bCh.obs.lockTimeIndicator < prevLock)

            // Compute exact satellite ECEF velocity + clock drift rate only when Doppler is present
            var satVx = 0.0
            var satVy = 0.0
            var satVz = 0.0
            var satClkRate = 0.0
            var hasSatVel = false
            if (rObs.pseudorangeRateMps != null) {
                val hStep = 0.05
                val sPlus = eph.computeSatelliteState(txTowR + hStep, flightR)
                val sMinus = eph.computeSatelliteState(txTowR - hStep, flightR)
                satVx = (sPlus.ecefX - sMinus.ecefX) / (2.0 * hStep)
                satVy = (sPlus.ecefY - sMinus.ecefY) / (2.0 * hStep)
                satVz = (sPlus.ecefZ - sMinus.ecefZ) / (2.0 * hStep)
                satClkRate = ((sPlus.clockBiasSec - sMinus.clockBiasSec) / (2.0 * hStep)) * SPEED_OF_LIGHT_MPS
                hasSatVel = true
            }

            result.add(
                MatchedChannel(
                    key = key,
                    rover = rObs,
                    base = bCh,
                    satX = satAtRover.ecefX,
                    satY = satAtRover.ecefY,
                    satZ = satAtRover.ecefZ,
                    satVx = satVx,
                    satVy = satVy,
                    satVz = satVz,
                    satClkRateMps = satClkRate,
                    hasSatVel = hasSatVel,
                    satClkRoverM = satAtRover.clockBiasSec * SPEED_OF_LIGHT_MPS,
                    rhoBaseM = rhoB,
                    satClkDiffM = satClkDiffM,
                    elevationRad = elRad,
                    azimuthRad = azRad,
                    tropoDiffM = tropoDiffM,
                    radarVarianceScale = radarScale,
                    losX = dxR / rhoR,
                    losY = dyR / rhoR,
                    losZ = dzR / rhoR,
                    baseCycleSlip = baseSlip,
                ),
            )
        }
        return result
    }

    /**
     * Solves instantaneous 3D rover ECEF velocity `[vx, vy, vz]` (m/s) + receiver clock drift
     * from GNSS Doppler (`pseudorangeRateMps`) using Huber IRLS WLS.
     *
     * Measurement model: `-e · v_rover + clkDrift = prRate - e · v_sat + satClkRate`.
     */
    private fun estimateRoverVelocityEcef(matched: List<MatchedChannel>): DoubleArray? {
        dopplerRejectedKeys.clear()
        val learned = usesLearnedWeights
        val dopplerObs = matched.filter { it.hasSatVel && it.rover.pseudorangeRateMps != null }
        if (dopplerObs.size < 4) return null

        var vx = 0.0
        var vy = 0.0
        var vz = 0.0
        var clkDrift = 0.0

        for (iter in 0 until 5) {
            val ata = Array(4) { DoubleArray(4) }
            val atb = DoubleArray(4)
            var count = 0

            for (ch in dopplerObs) {
                val prRate = ch.rover.pseudorangeRateMps ?: continue
                val unc = if (learned) learnedDopplerSigmaMps(ch) else {
                    (ch.rover.pseudorangeRateUncertaintyMps ?: 0.5).coerceAtLeast(0.1)
                }
                val satLosVel = ch.losX * ch.satVx + ch.losY * ch.satVy + ch.losZ * ch.satVz
                val meas = prRate - satLosVel + ch.satClkRateMps
                val pred = -(ch.losX * vx + ch.losY * vy + ch.losZ * vz) + clkDrift
                val residual = meas - pred

                val robust = if (iter >= 1) {
                    val z = abs(residual) / unc
                    when {
                        z > 5.0 -> 0.0
                        z > 2.5 -> 2.5 / z
                        else -> 1.0
                    }
                } else {
                    1.0
                }
                if (robust <= 0.0) continue

                val sinEl = if (learned) 1.0 else sin(ch.elevationRad).coerceAtLeast(0.25)
                val w = (robust * sinEl * sinEl) / (unc * unc)
                val h = doubleArrayOf(-ch.losX, -ch.losY, -ch.losZ, 1.0)
                for (r in 0..3) {
                    atb[r] += w * h[r] * residual
                    for (c in 0..3) {
                        ata[r][c] += w * h[r] * h[c]
                    }
                }
                count++
            }
            if (count < 4) return null
            val step = solveLinearSystem(ata, atb) ?: return null
            vx += step[0]
            vy += step[1]
            vz += step[2]
            clkDrift += step[3]
            if (sqrt(sq(step[0]) + sq(step[1]) + sq(step[2])) < 1e-3) break
        }

        val speed = sqrt(sq(vx) + sq(vy) + sq(vz))
        if (learned && dynamicsMode == RtkDynamicsMode.KINEMATIC && speed in 0.3..80.0) {
            for (ch in dopplerObs) {
                val satLosVel = ch.losX * ch.satVx + ch.losY * ch.satVy + ch.losZ * ch.satVz
                val residual = ch.rover.pseudorangeRateMps!! - satLosVel + ch.satClkRateMps +
                    (ch.losX * vx + ch.losY * vy + ch.losZ * vz) - clkDrift
                if (abs(residual) > maxOf(DOPPLER_GATE_MPS, 2.5 * learnedDopplerSigmaMps(ch))) {
                    dopplerRejectedKeys.add(ch.key)
                }
            }
        }
        return if (speed < 80.0) doubleArrayOf(vx, vy, vz) else null
    }

    /**
     * Yun real-time Carrier-Smoothed Code (Hatch) filter + code-carrier multipath monitor:
     * - Tracks per-channel Hatch carrier-smoothed code (`M = 20` L1/E1, `M = 30` L5/E5a).
     * - Applies smoothed pseudorange directly to **code-only** channels (where base carrier phase
     *   is missing or half-cycle flagged) for 2–3× noise reduction without double-counting phase.
     * - On full **DD carrier-phase** channels (where the EKF float ambiguity already performs
     *   statistically optimal unbiased carrier-smoothing), keeps raw unbiased code and uses
     *   the Hatch code-minus-carrier residual to instantly inflate `pseudorangeUncertaintyM`
     *   whenever a sudden urban multipath spike (`divergence > 2.5 m`) occurs.
     */
    private fun applyHatchCodeSmoothing(
        matched: List<MatchedChannel>,
        currTowSec: Double,
    ): Pair<List<MatchedChannel>, Int> {
        var activeHatchCount = 0
        val out = ArrayList<MatchedChannel>(matched.size)
        for (ch in matched) {
            val cpCycles = ch.rover.carrierPhaseCycles
            if (cpCycles == null || ch.rover.cycleSlipOrReset) {
                hatchStates.remove(ch.key)
                out.add(ch)
                continue
            }
            val currPhaseM = cpCycles * ch.key.band.wavelengthM
            val rawPrM = ch.rover.pseudorangeM
            val maxWindow = if (ch.key.band == GnssBand.L5_E5A) HATCH_MAX_WINDOW_L5 else HATCH_MAX_WINDOW_L1
            val prev = hatchStates[ch.key]
            val dt = prev?.let { BroadcastEphemeris.wrapHalfWeek(currTowSec - it.prevTowSec) }

            var spikeDivergenceM = 0.0
            val newState = if (prev != null && dt != null && dt in 0.2..3.0) {
                val dPhase = currPhaseM - prev.prevPhaseM
                val divergence = abs((rawPrM - prev.smoothedPrM) - dPhase)
                spikeDivergenceM = divergence
                if (divergence < 4.0) {
                    val n = (prev.count + 1).coerceAtMost(maxWindow)
                    val smoothedPr = (rawPrM / n) + ((n - 1.0) / n) * (prev.smoothedPrM + dPhase)
                    HatchChannelState(
                        smoothedPrM = smoothedPr,
                        prevPhaseM = currPhaseM,
                        prevTowSec = currTowSec,
                        count = n,
                    )
                } else {
                    HatchChannelState(
                        smoothedPrM = rawPrM,
                        prevPhaseM = currPhaseM,
                        prevTowSec = currTowSec,
                        count = 1,
                    )
                }
            } else {
                HatchChannelState(
                    smoothedPrM = rawPrM,
                    prevPhaseM = currPhaseM,
                    prevTowSec = currTowSec,
                    count = 1,
                )
            }
            hatchStates[ch.key] = newState
            if (newState.count >= 2) {
                activeHatchCount++
                if (!hasUsablePhase(ch)) {
                    // Code-only DGNSS channel: use Hatch carrier-smoothed pseudorange directly
                    out.add(ch.copy(rover = ch.rover.copy(pseudorangeM = newState.smoothedPrM)))
                } else if (spikeDivergenceM > 2.5) {
                    // DD phase channel with sudden code-carrier multipath spike: de-weight code immediately
                    val inflatedUnc = maxOf(ch.rover.pseudorangeUncertaintyM, spikeDivergenceM * 1.5)
                    out.add(ch.copy(rover = ch.rover.copy(pseudorangeUncertaintyM = inflatedUnc)))
                } else {
                    out.add(ch)
                }
            } else if (spikeDivergenceM >= 4.0) {
                val inflatedUnc = maxOf(ch.rover.pseudorangeUncertaintyM, spikeDivergenceM * 2.0)
                out.add(ch.copy(rover = ch.rover.copy(pseudorangeUncertaintyM = inflatedUnc)))
            } else {
                out.add(ch)
            }
        }
        return out to activeHatchCount
    }

    /**
     * Jeonghyeon Yun Two-Step Accurate Displacement Estimator (Step 2 — TDCP):
     * 1. Uses Step-1 Doppler velocity (or zero displacement under ZUPT) to screen carrier-phase
     *    time differences for cycle slips and multipath outliers via median clock-delta consensus.
     * 2. Solves 4-unknown Huber IRLS WLS `[dx, dy, dz, dClkR]` from clean Time-Differenced
     *    Carrier Phase (TDCP) observations across `>= 4` distinct satellites for centimeter-level
     *    3D inter-epoch displacement.
     *
     * Model: `(Φ_k - Φ_{k-1}) - (ρ(S_k, R_{k-1}) - ρ(S_{k-1}, R_{k-1})) + Δ(c·dt^s) = -e_k · ΔR + Δ(c·dt_r)`
     */
    private fun estimateYunStep2TdcpDisplacement(
        matched: List<MatchedChannel>,
        currTowSec: Double,
        prevRoverPos: GeodeticErrorCalculator.Ecef,
        step1DopplerVelEcef: DoubleArray?,
        dtSec: Double,
        zuptActive: Boolean,
    ): Pair<DoubleArray, Int>? {
        data class TdcpCandidate(
            val ch: MatchedChannel,
            val losX: Double,
            val losY: Double,
            val losZ: Double,
            val measM: Double,
            val weight: Double,
            val impliedClkM: Double,
        )

        val coarseDx = when {
            zuptActive -> doubleArrayOf(0.0, 0.0, 0.0)
            step1DopplerVelEcef != null -> doubleArrayOf(
                step1DopplerVelEcef[0] * dtSec,
                step1DopplerVelEcef[1] * dtSec,
                step1DopplerVelEcef[2] * dtSec,
            )
            else -> null
        }

        val candidates = ArrayList<TdcpCandidate>()
        for (ch in matched) {
            val cpCycles = ch.rover.carrierPhaseCycles ?: continue
            if (ch.rover.cycleSlipOrReset) continue
            val prev = prevTdcpChannels[ch.key] ?: continue
            val dt = BroadcastEphemeris.wrapHalfWeek(currTowSec - prev.towSec)
            if (dt !in 0.2..3.0) continue

            val currPhaseM = cpCycles * ch.key.band.wavelengthM
            val dxS = ch.satX - prevRoverPos.x
            val dyS = ch.satY - prevRoverPos.y
            val dzS = ch.satZ - prevRoverPos.z
            val rhoCurrAtPrev = sqrt(dxS * dxS + dyS * dyS + dzS * dzS)
            if (rhoCurrAtPrev < 15_000_000.0) continue
            val rhoPrevAtPrev = range(
                prev.satX,
                prev.satY,
                prev.satZ,
                prevRoverPos.x,
                prevRoverPos.y,
                prevRoverPos.z,
            )
            val deltaRhoSat = rhoCurrAtPrev - rhoPrevAtPrev
            val measM = (currPhaseM - prev.phaseM) - deltaRhoSat + (ch.satClkRoverM - prev.satClkRoverM)

            val losX = dxS / rhoCurrAtPrev
            val losY = dyS / rhoCurrAtPrev
            val losZ = dzS / rhoCurrAtPrev
            val impliedClk = if (coarseDx != null) {
                measM + (losX * coarseDx[0] + losY * coarseDx[1] + losZ * coarseDx[2])
            } else {
                measM
            }
            val weight = 1.0 / phaseVarianceM2(ch).coerceAtLeast(1e-4)
            candidates.add(TdcpCandidate(ch, losX, losY, losZ, measM, weight, impliedClk))
        }

        if (candidates.map { it.ch.key.sat }.toSet().size < 4) return null

        // Step 1 FDE screen: reject cycle slips relative to Step-1 Doppler / ZUPT predicted clock delta
        val screenGateM = if (zuptActive) 0.15 else 0.35
        val medClk = medianDouble(candidates.map { it.impliedClkM })
        val screened = if (coarseDx != null) {
            candidates.filter { abs(it.impliedClkM - medClk) <= screenGateM }
        } else {
            candidates
        }
        if (screened.map { it.ch.key.sat }.toSet().size < 4) return null

        // Step 2: 4-unknown Huber IRLS WLS for [dx, dy, dz, dClkR]
        var dx = coarseDx?.get(0) ?: 0.0
        var dy = coarseDx?.get(1) ?: 0.0
        var dz = coarseDx?.get(2) ?: 0.0
        var dClkR = medClk

        for (iter in 0 until 6) {
            val ata = Array(4) { DoubleArray(4) }
            val atb = DoubleArray(4)
            var count = 0

            for (c in screened) {
                val pred = -(c.losX * dx + c.losY * dy + c.losZ * dz) + dClkR
                val res = c.measM - pred
                val robust = if (iter >= 1) {
                    val z = abs(res) / 0.025
                    when {
                        z > 5.0 -> 0.0
                        z > 2.0 -> 2.0 / z
                        else -> 1.0
                    }
                } else {
                    1.0
                }
                if (robust <= 0.0) continue
                val w = c.weight * robust
                val h = doubleArrayOf(-c.losX, -c.losY, -c.losZ, 1.0)
                for (r in 0..3) {
                    atb[r] += w * h[r] * res
                    for (col in 0..3) {
                        ata[r][col] += w * h[r] * h[col]
                    }
                }
                count++
            }
            if (count < 4) return null
            val step = solveLinearSystem(ata, atb) ?: return null
            dx += step[0]
            dy += step[1]
            dz += step[2]
            dClkR += step[3]
            if (sqrt(sq(step[0]) + sq(step[1]) + sq(step[2])) < 1e-5) break
        }

        val stepNorm = sqrt(sq(dx) + sq(dy) + sq(dz))
        if (stepNorm > 50.0) return null

        // Post-fit inlier check guarantees centimeter integrity before tightening EKF prediction
        var inlierSqSum = 0.0
        var inlierCount = 0
        val inlierSats = HashSet<SatelliteKey>()
        for (c in screened) {
            val res = c.measM - (-(c.losX * dx + c.losY * dy + c.losZ * dz) + dClkR)
            if (abs(res) < 0.12) {
                inlierSqSum += res * res
                inlierCount++
                inlierSats.add(c.ch.key.sat)
            }
        }
        if (inlierCount < 4 || inlierSats.size < 4) return null
        val rms = sqrt(inlierSqSum / inlierCount)
        if (rms > 0.10) return null

        return doubleArrayOf(dx, dy, dz) to inlierCount
    }

    /**
     * Robust IRLS (Huber / IGG-III) Double-Differenced Pseudorange Weighted Least Squares
     * to compute a clean `NAD 83(2011)` EKF starting position resistant to NLOS urban reflections.
     */
    private fun solveDgnssCodeWls(
        seed: GeodeticErrorCalculator.Ecef,
        groups: Map<Pair<Constellation, GnssBand>, List<MatchedChannel>>,
    ): GeodeticErrorCalculator.Ecef? {
        var x = seed.x
        var y = seed.y
        var z = seed.z

        for (iter in 0 until 8) {
            val ata = Array(3) { DoubleArray(3) }
            val atb = DoubleArray(3)
            var count = 0

            for ((_, group) in groups) {
                val pivot = selectPivot(group)
                val rhoP = range(pivot.satX, pivot.satY, pivot.satZ, x, y, z)
                val sdP = (pivot.rover.pseudorangeM - pivot.base.obs.pseudorangeM) -
                    (rhoP - pivot.rhoBaseM) + pivot.satClkDiffM - pivot.tropoDiffM
                val losPx = (pivot.satX - x) / rhoP
                val losPy = (pivot.satY - y) / rhoP
                val losPz = (pivot.satZ - z) / rhoP
                val varP = codeVarianceM2(pivot)

                for (ch in group) {
                    if (ch.key == pivot.key) continue
                    val rhoI = range(ch.satX, ch.satY, ch.satZ, x, y, z)
                    val sdI = (ch.rover.pseudorangeM - ch.base.obs.pseudorangeM) -
                        (rhoI - ch.rhoBaseM) + ch.satClkDiffM - ch.tropoDiffM
                    val v = sdI - sdP
                    if (abs(v) > 120.0) continue

                    val varDd = varP + codeVarianceM2(ch)
                    val robustScale = if (iter >= 2) {
                        val stdRes = abs(v) / sqrt(varDd)
                        when {
                            stdRes > 6.0 -> 0.0
                            stdRes > 2.5 -> 2.5 / stdRes
                            else -> 1.0
                        }
                    } else {
                        1.0
                    }
                    if (robustScale <= 0.0) continue

                    // H_dd = (e_pivot - e_sat) because d(rho)/dX = -e
                    val hx = losPx - (ch.satX - x) / rhoI
                    val hy = losPy - (ch.satY - y) / rhoI
                    val hz = losPz - (ch.satZ - z) / rhoI
                    val w = robustScale / varDd

                    val h = doubleArrayOf(hx, hy, hz)
                    for (r in 0..2) {
                        atb[r] += w * h[r] * v
                        for (c in 0..2) {
                            ata[r][c] += w * h[r] * h[c]
                        }
                    }
                    count++
                }
            }

            if (count < 4) return if (iter > 0) GeodeticErrorCalculator.Ecef(x, y, z) else null
            val step = solveLinearSystem(ata, atb) ?: return null
            x += step[0]
            y += step[1]
            z += step[2]
            if (iter >= 2 && sqrt(sq(step[0]) + sq(step[1]) + sq(step[2])) < 1e-4) {
                return GeodeticErrorCalculator.Ecef(x, y, z)
            }
        }
        return GeodeticErrorCalculator.Ecef(x, y, z)
    }

    /**
     * Motooka + Yun tightly coupled GNSS/INS/TDCP EKF time-update:
     * - When IMU **ZUPT** detects stationarity, tightens position process noise to `0.001 m/√s`
     *   (even in `KINEMATIC` mode) and clamps velocity drift to zero.
     * - When moving in `KINEMATIC` mode with Yun **Step-2 TDCP** centimeter displacement, applies
     *   `ekfState[0..2] += tdcpDeltaEcef` and tightens process noise to `0.04 m/√s` (vs `0.10–2.0 m/√s`
     *   Doppler/random-walk) so fast sub-30s real-time fixes converge without static stops.
     * - Falls back to Doppler + IMU velocity propagation when TDCP is unavailable.
     * - In `STATIC` mode without ZUPT, tracks genuine bumps via TDCP or relaxes gently to `0.025 m/√s`.
     */
    private fun predictEkf(
        dtSec: Double,
        imuWindow: ImuMotionWindow?,
        dopplerVelEcef: DoubleArray?,
        tdcpDeltaEcef: DoubleArray? = null,
    ) {
        val posNoisePerSqrtSec = when {
            imuWindow != null && imuWindow.isStationary -> ZUPT_POS_NOISE_M_PER_SQRT_S
            dynamicsMode == RtkDynamicsMode.STATIC -> {
                val tdcpNorm = tdcpDeltaEcef?.let { sqrt(sq(it[0]) + sq(it[1]) + sq(it[2])) } ?: 0.0
                if (tdcpDeltaEcef != null && tdcpNorm > 0.04) {
                    ekfState[0] += tdcpDeltaEcef[0]
                    ekfState[1] += tdcpDeltaEcef[1]
                    ekfState[2] += tdcpDeltaEcef[2]
                    TDCP_KINEMATIC_POS_NOISE_M_PER_SQRT_S
                } else if (imuWindow != null && imuWindow.linearAccelMeanNormMps2 > 0.35) {
                    0.025
                } else {
                    0.004
                }
            }
            tdcpDeltaEcef != null -> {
                // Yun Step-2 TDCP kinematic propagation: centimeter inter-epoch displacement!
                ekfState[0] += tdcpDeltaEcef[0]
                ekfState[1] += tdcpDeltaEcef[1]
                ekfState[2] += tdcpDeltaEcef[2]
                TDCP_KINEMATIC_POS_NOISE_M_PER_SQRT_S
            }
            else -> {
                // KINEMATIC & moving fallback: propagate position with Doppler + IMU velocity
                val velEcef = dopplerVelEcef ?: lastDopplerVelEcef
                if (velEcef != null) {
                    val (lat, lon, _) = ecefToGeodeticGrs80(ekfState[0], ekfState[1], ekfState[2])
                    val imuDvEcef = if (imuWindow != null) {
                        GeodeticErrorCalculator.enuToEcefDelta(
                            originLatDeg = lat,
                            originLonDeg = lon,
                            eastM = 0.5 * imuWindow.deltaVelEastMps,
                            northM = 0.5 * imuWindow.deltaVelNorthMps,
                            upM = 0.5 * imuWindow.deltaVelUpMps,
                        )
                    } else {
                        GeodeticErrorCalculator.Ecef(0.0, 0.0, 0.0)
                    }
                    ekfState[0] += (velEcef[0] + imuDvEcef.x) * dtSec
                    ekfState[1] += (velEcef[1] + imuDvEcef.y) * dtSec
                    ekfState[2] += (velEcef[2] + imuDvEcef.z) * dtSec
                }
                if (imuWindow != null) {
                    (0.10 + 0.40 * imuWindow.linearAccelMeanNormMps2).coerceIn(0.10, 2.0)
                } else {
                    2.0
                }
            }
        }
        val qPos = posNoisePerSqrtSec * posNoisePerSqrtSec * dtSec
        for (i in 0..2) {
            ekfCov[i][i] += qPos
        }
        val qAmb = 1e-8 * dtSec
        for (i in 3 until ekfState.size) {
            ekfCov[i][i] += qAmb
            // A doubtful carrier may be drifting with a reflection, so let its ambiguity wander
            val rateSigma = ambiguityRateSigma[ambiguityOrder[i - 3]]
            if (rateSigma != null) ekfCov[i][i] += sq(rateSigma) * dtSec
        }
    }

    /**
     * Maintains EKF float-ambiguity state dimensions:
     * - Drops channels that lost lock or experienced a rover/base cycle slip.
     * - Appends newly tracked channels initialized from `B = SD(Phase) - SD(Code)` (meters)
     *   with `P_BB = (30 m)^2`.
     */
    private fun syncAmbiguityStates(
        groups: Map<Pair<Constellation, GnssBand>, List<MatchedChannel>>,
    ) {
        val activePhaseChannels = LinkedHashMap<SignalKey, MatchedChannel>()
        for ((_, group) in groups) {
            for (ch in group) {
                if (hasUsablePhase(ch)) {
                    activePhaseChannels[ch.key] = ch
                }
            }
        }

        // 1. Prune lost or slipped channels from state vector & covariance matrix
        val keepIndices = mutableListOf(0, 1, 2)
        val nextAmbiguities = ArrayList<SignalKey>()
        for (idx in ambiguityOrder.indices) {
            val key = ambiguityOrder[idx]
            val ch = activePhaseChannels[key]
            val slip = ch == null || ch.rover.cycleSlipOrReset || ch.baseCycleSlip
            if (!slip) {
                keepIndices.add(3 + idx)
                nextAmbiguities.add(key)
            }
        }
        if (keepIndices.size != ekfState.size) {
            val nNew = keepIndices.size
            val newState = DoubleArray(nNew) { ekfState[keepIndices[it]] }
            val newCov = Array(nNew) { r -> DoubleArray(nNew) { c -> ekfCov[keepIndices[r]][keepIndices[c]] } }
            ekfState = newState
            ekfCov = newCov
            ambiguityOrder.clear()
            ambiguityOrder.addAll(nextAmbiguities)
        }

        // 2. Append newly tracked or reset phase channels
        val toAdd = activePhaseChannels.values.filter { it.key !in ambiguityOrder }
        if (toAdd.isNotEmpty()) {
            val oldN = ekfState.size
            val newN = oldN + toAdd.size
            val newState = DoubleArray(newN)
            ekfState.copyInto(newState)
            val newCov = Array(newN) { r ->
                DoubleArray(newN) { c ->
                    if (r < oldN && c < oldN) ekfCov[r][c] else 0.0
                }
            }
            for ((offset, ch) in toAdd.withIndex()) {
                val idx = oldN + offset
                val lam = ch.key.band.wavelengthM
                val phiR = ch.rover.carrierPhaseCycles!! * lam
                val phiB = ch.base.obs.carrierPhaseCycles!! * lam
                val sdPhase = phiR - phiB
                val sdCode = ch.rover.pseudorangeM - ch.base.obs.pseudorangeM
                newState[idx] = sdPhase - sdCode
                newCov[idx][idx] = INITIAL_AMBIGUITY_VAR_M2
                ambiguityOrder.add(ch.key)
            }
            ekfState = newState
            ekfCov = newCov
        }
    }

    /**
     * EKF measurement update using all gated DD pseudorange (with Motooka adaptive weighting +
     * IGG-III robust multipath downweighting), DD carrier-phase innovations, optional Yun
     * Barometric Altitude ECEF vertical pseudo-measurement, exact block-correlated covariance `R`,
     * and Joseph-form covariance update.
     */
    private fun updateEkfWithDoubleDifferences(
        groups: Map<Pair<Constellation, GnssBand>, List<MatchedChannel>>,
        predPos: GeodeticErrorCalculator.Ecef,
        calibratedBaroEllipHM: Double? = null,
        zuptActive: Boolean = false,
    ): EkfUpdateResult {
        val stateDim = ekfState.size
        val ambIndexMap = HashMap<SignalKey, Int>(ambiguityOrder.size)
        for (i in ambiguityOrder.indices) {
            ambIndexMap[ambiguityOrder[i]] = 3 + i
        }

        val hRows = ArrayList<DoubleArray>()
        val innovations = ArrayList<Double>()
        val rowOwnVar = ArrayList<Double>()
        val rowPivotVar = ArrayList<Double>()
        val rowGroupTag = ArrayList<Int>()
        var codeCount = 0
        var phaseCount = 0
        var rejectedCodeCount = 0
        var nextGroupTag = 0

        for ((groupKey, group) in groups) {
            val pivot = selectPivot(group)
            val rhoP = range(pivot.satX, pivot.satY, pivot.satZ, predPos.x, predPos.y, predPos.z)
            val sdCodeP = (pivot.rover.pseudorangeM - pivot.base.obs.pseudorangeM) -
                (rhoP - pivot.rhoBaseM) + pivot.satClkDiffM - pivot.tropoDiffM
            val groupAdaptiveScale = adaptiveGroupScale[groupKey] ?: 1.0
            val nomVarCodeP = codeVarianceM2(pivot)
            val varCodeP = nomVarCodeP * groupAdaptiveScale
            val codeGroupTag = nextGroupTag++

            val pivotAmbIdx = ambIndexMap[pivot.key]
            val sdPhaseP = if (pivotAmbIdx != null && hasUsablePhase(pivot)) {
                val lam = pivot.key.band.wavelengthM
                ((pivot.rover.carrierPhaseCycles!! - pivot.base.obs.carrierPhaseCycles!!) * lam) -
                    (rhoP - pivot.rhoBaseM) + pivot.satClkDiffM - pivot.tropoDiffM
            } else {
                null
            }
            val varPhaseP = phaseVarianceM2(pivot)
            val phaseGroupTag = nextGroupTag++

            var groupNormInnovSum = 0.0
            var groupNormInnovCount = 0

            for (ch in group) {
                if (ch.key == pivot.key) continue
                val rhoI = range(ch.satX, ch.satY, ch.satZ, predPos.x, predPos.y, predPos.z)
                val hx = pivot.losX - ch.losX
                val hy = pivot.losY - ch.losY
                val hz = pivot.losZ - ch.losZ

                // 1. Double-Differenced Pseudorange innovation with Motooka adaptive weighting + IGG-III gating
                val sdCodeI = (ch.rover.pseudorangeM - ch.base.obs.pseudorangeM) -
                    (rhoI - ch.rhoBaseM) + ch.satClkDiffM - ch.tropoDiffM
                val vCode = sdCodeI - sdCodeP
                val nomVarCodeI = codeVarianceM2(ch)
                val varCodeI = nomVarCodeI * groupAdaptiveScale
                val codeRow = DoubleArray(stateDim)
                codeRow[0] = hx
                codeRow[1] = hy
                codeRow[2] = hz
                val hPh = quadForm(codeRow, ekfCov)
                val sNom = (hPh + nomVarCodeP + nomVarCodeI).coerceAtLeast(1e-6)
                val sCode = (hPh + varCodeP + varCodeI).coerceAtLeast(1e-6)
                val zCode = abs(vCode) / sqrt(sCode)
                val absMaxCode = if (convergedEpochs > 3) CODE_GATE_M else 25.0
                val rejectCode = abs(vCode) > absMaxCode || (convergedEpochs > 2 && zCode > 4.5)

                // Accumulate innovation variance ratio against nominal noise model (capped at 16x)
                val innovRatio = ((vCode * vCode) / sNom).coerceAtMost(16.0)
                groupNormInnovSum += innovRatio
                groupNormInnovCount++

                if (!rejectCode) {
                    val iggInflate = if (zCode > 2.0) sq(zCode / 2.0) else 1.0
                    hRows.add(codeRow)
                    innovations.add(vCode)
                    rowOwnVar.add(varCodeI * iggInflate)
                    rowPivotVar.add(varCodeP)
                    rowGroupTag.add(codeGroupTag)
                    codeCount++
                } else {
                    rejectedCodeCount++
                }

                // 2. Double-Differenced Carrier-Phase innovation
                val satAmbIdx = ambIndexMap[ch.key]
                if (sdPhaseP != null && pivotAmbIdx != null && satAmbIdx != null && hasUsablePhase(ch)) {
                    val lam = ch.key.band.wavelengthM
                    val sdPhaseI = ((ch.rover.carrierPhaseCycles!! - ch.base.obs.carrierPhaseCycles!!) * lam) -
                        (rhoI - ch.rhoBaseM) + ch.satClkDiffM - ch.tropoDiffM
                    val predDdAmb = ekfState[satAmbIdx] - ekfState[pivotAmbIdx]
                    val vPhase = (sdPhaseI - sdPhaseP) - predDdAmb
                    val varPhaseI = phaseVarianceM2(ch)

                    val row = DoubleArray(stateDim)
                    row[0] = hx
                    row[1] = hy
                    row[2] = hz
                    row[satAmbIdx] = 1.0
                    row[pivotAmbIdx] = -1.0

                    // Adaptive innovation gate catches undetected smartphone cycle slips
                    val sVal = quadForm(row, ekfCov) + varPhaseP + varPhaseI
                    val threshold = maxOf(0.20, 4.0 * sqrt(sVal))
                    if (abs(vPhase) < threshold) {
                        hRows.add(row)
                        innovations.add(vPhase)
                        rowOwnVar.add(varPhaseI)
                        rowPivotVar.add(varPhaseP)
                        rowGroupTag.add(phaseGroupTag)
                        phaseCount++
                    } else {
                        ekfCov[satAmbIdx][satAmbIdx] = INITIAL_AMBIGUITY_VAR_M2
                    }
                }
            }

            // Update Motooka innovation-based adaptive scale EMA for this (Constellation, Band)
            if (groupNormInnovCount > 0 && convergedEpochs >= 1) {
                val meanRatio = groupNormInnovSum / groupNormInnovCount
                val updatedScale = (
                    (1.0 - ADAPTIVE_EMA_ALPHA) * groupAdaptiveScale +
                        ADAPTIVE_EMA_ALPHA * meanRatio
                    ).coerceIn(ADAPTIVE_SCALE_MIN, ADAPTIVE_SCALE_MAX)
                adaptiveGroupScale[groupKey] = updatedScale
            }
        }

        // Yun Barometric Altitude ECEF vertical constraint (stabilizes VDOP & accelerates sub-30s lock)
        var baroUsed = false
        if (calibratedBaroEllipHM != null) {
            val (predLatDeg, predLonDeg, predEllipH) = ecefToGeodeticGrs80(predPos.x, predPos.y, predPos.z)
            val vBaro = calibratedBaroEllipHM - predEllipH
            if (abs(vBaro) < 6.0) {
                val latRad = Math.toRadians(predLatDeg)
                val lonRad = Math.toRadians(predLonDeg)
                val cosLat = cos(latRad)
                val baroRow = DoubleArray(stateDim)
                baroRow[0] = cosLat * cos(lonRad)
                baroRow[1] = cosLat * sin(lonRad)
                baroRow[2] = sin(latRad)
                hRows.add(baroRow)
                innovations.add(vBaro)
                val baroSigma = if (zuptActive) 0.75 else 0.95
                rowOwnVar.add(baroSigma * baroSigma)
                rowPivotVar.add(0.0)
                rowGroupTag.add(nextGroupTag)
                baroUsed = true
            }
        }

        val m = hRows.size
        if (m == 0) return EkfUpdateResult(0, 0, rejectedCodeCount, false)

        // Exact block-correlated DD covariance R (off-diagonal = varPivot within shared pivot group)
        val rMat = Array(m) { r ->
            DoubleArray(m) { c ->
                when {
                    r == c -> rowPivotVar[r] + rowOwnVar[r]
                    rowGroupTag[r] == rowGroupTag[c] -> rowPivotVar[r]
                    else -> 0.0
                }
            }
        }

        // EKF Kalman Gain: S = H P H^T + R, K = P H^T S^-1
        val n = stateDim
        val pHt = Array(n) { DoubleArray(m) }
        for (i in 0 until n) {
            for (j in 0 until m) {
                var sum = 0.0
                val hj = hRows[j]
                for (k in 0 until n) {
                    if (hj[k] != 0.0) sum += ekfCov[i][k] * hj[k]
                }
                pHt[i][j] = sum
            }
        }

        val sMat = Array(m) { r ->
            val hr = hRows[r]
            DoubleArray(m) { c ->
                var sum = 0.0
                for (k in 0 until n) {
                    if (hr[k] != 0.0) sum += hr[k] * pHt[k][c]
                }
                sum + rMat[r][c]
            }
        }

        val sInv = invertSymmetric(sMat) ?: return EkfUpdateResult(0, 0, rejectedCodeCount, false)

        val kMat = Array(n) { i ->
            DoubleArray(m) { j ->
                var sum = 0.0
                for (l in 0 until m) {
                    sum += pHt[i][l] * sInv[l][j]
                }
                sum
            }
        }

        // State update: x += K * v
        for (i in 0 until n) {
            var delta = 0.0
            for (j in 0 until m) {
                delta += kMat[i][j] * innovations[j]
            }
            ekfState[i] += delta
        }

        // Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T
        val iKh = Array(n) { i ->
            DoubleArray(n) { j ->
                var kh = 0.0
                for (l in 0 until m) {
                    val hlj = hRows[l][j]
                    if (hlj != 0.0) kh += kMat[i][l] * hlj
                }
                (if (i == j) 1.0 else 0.0) - kh
            }
        }

        val temp = Array(n) { i ->
            DoubleArray(n) { j ->
                var sum = 0.0
                for (l in 0 until n) {
                    sum += iKh[i][l] * ekfCov[l][j]
                }
                sum
            }
        }

        val kr = Array(n) { i ->
            DoubleArray(m) { j ->
                var sum = 0.0
                for (l in 0 until m) {
                    if (rMat[l][j] != 0.0) sum += kMat[i][l] * rMat[l][j]
                }
                sum
            }
        }

        val pNew = Array(n) { i ->
            DoubleArray(n) { j ->
                var sum = 0.0
                for (l in 0 until n) {
                    sum += temp[i][l] * iKh[j][l]
                }
                for (l in 0 until m) {
                    sum += kr[i][l] * kMat[j][l]
                }
                sum
            }
        }
        // Symmetrize to suppress floating-point asymmetry
        for (i in 0 until n) {
            for (j in i + 1 until n) {
                val avg = 0.5 * (pNew[i][j] + pNew[j][i])
                pNew[i][j] = avg
                pNew[j][i] = avg
            }
        }
        ekfCov = pNew
        return EkfUpdateResult(codeCount, phaseCount, rejectedCodeCount, baroUsed)
    }

    /** Chooses the highest-elevation, strongest-C/N0, non-multipath satellite with clean carrier phase as pivot. */
    private fun selectPivot(group: List<MatchedChannel>): MatchedChannel {
        val cleanPhase = group.filter {
            hasUsablePhase(it) &&
                !it.rover.cycleSlipOrReset &&
                !it.baseCycleSlip &&
                it.rover.multipathIndicator != MULTIPATH_DETECTED &&
                it.radarVarianceScale <= 1.05
        }
        val phaseCandidates = if (cleanPhase.isNotEmpty()) {
            cleanPhase
        } else {
            group.filter { hasUsablePhase(it) && !it.rover.cycleSlipOrReset && !it.baseCycleSlip }
        }
        val nonMultipath = group.filter { it.rover.multipathIndicator != MULTIPATH_DETECTED }
        val pool = when {
            phaseCandidates.isNotEmpty() -> phaseCandidates
            nonMultipath.isNotEmpty() -> nonMultipath
            else -> group
        }
        return pool.maxBy { it.elevationRad + (it.rover.cn0DbHz / 150.0) }
    }

    private fun hasUsablePhase(ch: MatchedChannel): Boolean =
        ch.rover.carrierPhaseCycles != null &&
            ch.base.obs.carrierPhaseCycles != null &&
            !ch.base.obs.halfCycleAmbiguity

    /**
     * Urban-hardened single-difference code variance:
     * - Prioritizes wide-bandwidth L5/E5a (`0.85 m`) over multipath-prone L1/E1 (`2.6 m`).
     * - Applies nonlinear C/N0 penalty below `38 dB-Hz` and 16× variance penalty when hardware
     *   `multipathIndicator == DETECTED`.
     * - Inflates variance in `STATIC` mode to reflect 1 Hz time-correlated urban multipath.
     */
    private fun codeVarianceM2(ch: MatchedChannel): Double =
        weightedCodeVarianceM2(ch) * (1.0 + sq((disagreement[ch.key.sat] ?: 0.0) / 2.0))

    private fun weightedCodeVarianceM2(ch: MatchedChannel): Double {
        if (usesLearnedWeights) {
            val sigma = maxOf(learnedCodeSigmaM(ch), ch.rover.pseudorangeUncertaintyM)
            return sigma * sigma * LEARNED_CODE_CORRELATION_INFLATION * ch.radarVarianceScale
        }
        val sinEl = sin(ch.elevationRad).coerceAtLeast(0.25)
        val baseSigma = if (ch.key.band == GnssBand.L5_E5A) 0.85 else 2.6
        val cn0Deficit = (38.0 - ch.rover.cn0DbHz).coerceAtLeast(0.0) / 8.0
        val cn0Scale = 1.0 + 0.65 * cn0Deficit + 0.25 * cn0Deficit * cn0Deficit
        val sigma = (baseSigma / sinEl) * cn0Scale
        var variance = maxOf(sigma * sigma, ch.rover.pseudorangeUncertaintyM * ch.rover.pseudorangeUncertaintyM)
        if (ch.rover.multipathIndicator == MULTIPATH_DETECTED) {
            variance *= MULTIPATH_CODE_VAR_FACTOR
        }
        if (dynamicsMode == RtkDynamicsMode.STATIC) {
            variance *= STATIC_CODE_CORRELATION_INFLATION
        }
        return variance * ch.radarVarianceScale
    }

    /**
     * Votes on the last few seconds of a still tripod. Trust comes from elevation and signal strength.
     * Returns the voted position, or null with too few satellites.
     */
    private fun holdVote(
        matched: List<MatchedChannel>,
        reference: GeodeticErrorCalculator.Ecef,
    ): GeodeticErrorCalculator.Ecef? {
        voteWindow.addLast(matched)
        while (voteWindow.size > VOTE_WINDOW_EPOCHS) voteWindow.removeFirst()
        val ballots = voteWindow.flatMapIndexed { epoch, channels ->
            channels.map { ch ->
                val rho = range(ch.satX, ch.satY, ch.satZ, reference.x, reference.y, reference.z)
                SatelliteVote.Ballot(
                    sat = ch.key.sat,
                    group = (if (ch.key.sat.constellation == Constellation.GPS) 0 else 2) +
                        (if (ch.key.band == GnssBand.L5_E5A) 0 else 1),
                    epoch = epoch,
                    losX = (ch.satX - reference.x) / rho,
                    losY = (ch.satY - reference.y) / rho,
                    losZ = (ch.satZ - reference.z) / rho,
                    residualM = (ch.rover.pseudorangeM - ch.base.obs.pseudorangeM) -
                        (rho - ch.rhoBaseM) + ch.satClkDiffM - ch.tropoDiffM,
                    sigmaM = learnedCodeSigmaM(ch),
                )
            }
        }
        val verdict = SatelliteVote.decide(ballots, voteWindow.size)
        disagreement = verdict?.disagreement ?: emptyMap()
        votesHeld++
        return verdict?.let {
            GeodeticErrorCalculator.Ecef(reference.x + it.dx, reference.y + it.dy, reference.z + it.dz)
        }
    }

    private fun lowSky(ch: MatchedChannel): Double = ln(1.0 / sin(ch.elevationRad).coerceAtLeast(0.17))

    private fun weakSignal(ch: MatchedChannel): Double = (42.0 - ch.rover.cn0DbHz).coerceAtLeast(0.0) / 10.0

    /** Typical code error (m) for a signal like this one, fitted to the 2026-12-31 walk. */
    private fun learnedCodeSigmaM(ch: MatchedChannel): Double {
        val gps = ch.key.sat.constellation == Constellation.GPS
        val base = when (ch.key.band) {
            GnssBand.L1_E1 -> if (gps) 0.75 else 0.16
            GnssBand.L5_E5A -> if (gps) -0.10 else -0.40
        }
        return exp(base + 0.92 * lowSky(ch) + 1.79 * weakSignal(ch)).coerceIn(0.3, 80.0)
    }

    /** Typical range-rate error (m/s) for a signal like this one, fitted to the same walk. */
    private fun learnedDopplerSigmaMps(ch: MatchedChannel): Double =
        exp(-2.18 + 0.28 * lowSky(ch) + 1.38 * weakSignal(ch)).coerceIn(0.04, 5.0)

    /** Elevation-, C/N0-, radar-, and ADR-uncertainty-weighted single-difference carrier-phase variance. */
    private fun phaseVarianceM2(ch: MatchedChannel): Double {
        val sinEl = sin(ch.elevationRad).coerceAtLeast(0.25)
        val cn0Deficit = (38.0 - ch.rover.cn0DbHz).coerceAtLeast(0.0) / 10.0
        val modelSigma = (0.015 / sinEl) * (1.0 + 0.25 * cn0Deficit)
        val reportedSigma = (ch.rover.carrierPhaseUncertaintyCycles ?: 0.0) * ch.key.band.wavelengthM
        val sigma = maxOf(modelSigma, reportedSigma)
        var variance = sigma * sigma
        if (ch.rover.multipathIndicator == MULTIPATH_DETECTED) {
            variance *= 4.0
        }
        return variance * ch.radarVarianceScale
    }

    /** Projects the 3×3 ECEF position covariance block onto local East/North to compute 2D σHz (m). */
    private fun computeHorizontalSigmaMeters(latDeg: Double, lonDeg: Double): Double =
        computeHorizontalSigmaMetersFromCov(latDeg, lonDeg, ekfCov)

    private fun computeHorizontalSigmaMetersFromCov(
        latDeg: Double,
        lonDeg: Double,
        cov: Array<DoubleArray>,
    ): Double {
        val lat = Math.toRadians(latDeg)
        val lon = Math.toRadians(lonDeg)
        val sinLat = sin(lat)
        val cosLat = cos(lat)
        val sinLon = sin(lon)
        val cosLon = cos(lon)

        val eVec = doubleArrayOf(-sinLon, cosLon, 0.0)
        val nVec = doubleArrayOf(-sinLat * cosLon, -sinLat * sinLon, cosLat)

        var varE = 0.0
        var varN = 0.0
        for (i in 0..2) {
            for (j in 0..2) {
                varE += eVec[i] * cov[i][j] * eVec[j]
                varN += nVec[i] * cov[i][j] * nVec[j]
            }
        }
        return sqrt((varE + varN).coerceAtLeast(0.0))
    }

    private fun applyBaseAntennaHeight(arp: BaseStationPosition): GeodeticErrorCalculator.Ecef {
        if (abs(arp.antennaHeightM) < 1e-5) {
            return GeodeticErrorCalculator.Ecef(arp.ecefX, arp.ecefY, arp.ecefZ)
        }
        val (lat, lon, h) = ecefToGeodeticGrs80(arp.ecefX, arp.ecefY, arp.ecefZ)
        return GeodeticErrorCalculator.geodeticToEcef(lat, lon, h + arp.antennaHeightM)
    }

    companion object {
        private const val MIN_ELEVATION_STRICT_RAD = 15.0 * PI / 180.0
        private const val MIN_ELEVATION_FALLBACK_RAD = 12.0 * PI / 180.0
        private const val MIN_CN0_L1_STRICT_DBHZ = 26.0
        private const val MIN_CN0_L5_STRICT_DBHZ = 22.0
        private const val MIN_CN0_FALLBACK_DBHZ = 20.0
        private const val MAX_PR_UNCERTAINTY_M = 15.0
        private const val MAX_BASE_AGE_SEC = 5.0
        private const val INITIAL_POS_VAR_M2 = 16.0 // (4 m)^2
        private const val INITIAL_AMBIGUITY_VAR_M2 = 900.0 // (30 m)^2
        private const val MULTIPATH_DETECTED = 1 // GnssMeasurement.MULTIPATH_INDICATOR_DETECTED
        private const val MULTIPATH_CODE_VAR_FACTOR = 16.0 // 4x sigma penalty for hardware-flagged multipath
        private const val STATIC_CODE_CORRELATION_INFLATION = 2.5

        /** Code errors last many seconds, so each 1 Hz sample counts as about a tenth of one. */
        private const val LEARNED_CODE_CORRELATION_INFLATION = 10.0
        private const val CODE_GATE_M = 8.0
        private const val VOTE_WINDOW_EPOCHS = 10
        private val VOTE_RESTART_EPOCHS = 5..20
        private const val DOPPLER_GATE_MPS = 0.3
        private const val ZUPT_POS_NOISE_M_PER_SQRT_S = 0.001
        private const val ADAPTIVE_EMA_ALPHA = 0.25
        private const val ADAPTIVE_SCALE_MIN = 0.85
        private const val ADAPTIVE_SCALE_MAX = 8.0
        const val DEFAULT_RTS_HISTORY = 600
        private const val BARO_BIAS_EMA_ALPHA = 0.03
        private const val BARO_MIN_CAL_EPOCHS = 8
        private const val HATCH_MAX_WINDOW_L1 = 20
        private const val HATCH_MAX_WINDOW_L5 = 30
        private const val TDCP_KINEMATIC_POS_NOISE_M_PER_SQRT_S = 0.025

        private const val GRS80_A = 6378137.0
        private const val GRS80_F = 1.0 / 298.257222101
        private const val GRS80_E2 = GRS80_F * (2.0 - GRS80_F)

        private fun sq(v: Double): Double = v * v

        private fun multiply3x3(a: Array<DoubleArray>, b: Array<DoubleArray>): Array<DoubleArray> =
            Array(3) { r ->
                DoubleArray(3) { c ->
                    a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c]
                }
            }

        private fun transpose3x3(a: Array<DoubleArray>): Array<DoubleArray> =
            Array(3) { r -> DoubleArray(3) { c -> a[c][r] } }

        private fun medianDouble(values: List<Double>): Double {
            if (values.isEmpty()) return 0.0
            val s = values.sorted()
            val mid = s.size / 2
            return if (s.size % 2 == 1) s[mid] else 0.5 * (s[mid - 1] + s[mid])
        }

        private fun ecefVecToEnu(
            latDeg: Double,
            lonDeg: Double,
            vx: Double,
            vy: Double,
            vz: Double,
        ): Triple<Double, Double, Double> {
            val lat = Math.toRadians(latDeg)
            val lon = Math.toRadians(lonDeg)
            val sinLat = sin(lat)
            val cosLat = cos(lat)
            val sinLon = sin(lon)
            val cosLon = cos(lon)
            val e = -sinLon * vx + cosLon * vy
            val n = -sinLat * cosLon * vx - sinLat * sinLon * vy + cosLat * vz
            val u = cosLat * cosLon * vx + cosLat * sinLon * vy + sinLat * vz
            return Triple(e, n, u)
        }

        private fun range(x1: Double, y1: Double, z1: Double, x2: Double, y2: Double, z2: Double): Double =
            sqrt(sq(x1 - x2) + sq(y1 - y2) + sq(z1 - z2))

        private fun computeAzElRad(
            latDeg: Double,
            lonDeg: Double,
            dx: Double,
            dy: Double,
            dz: Double,
            rho: Double,
        ): Pair<Double, Double> {
            val lat = Math.toRadians(latDeg)
            val lon = Math.toRadians(lonDeg)
            val sinLat = sin(lat)
            val cosLat = cos(lat)
            val sinLon = sin(lon)
            val cosLon = cos(lon)
            val east = -sinLon * dx + cosLon * dy
            val north = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz
            val up = cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz
            val el = asin((up / rho).coerceIn(-1.0, 1.0))
            val az = atan2(east, north)
            return az to el
        }

        private fun quadForm(v: DoubleArray, m: Array<DoubleArray>): Double {
            var sum = 0.0
            for (i in v.indices) {
                if (v[i] == 0.0) continue
                for (j in v.indices) {
                    if (v[j] != 0.0) sum += v[i] * m[i][j] * v[j]
                }
            }
            return sum
        }

        /** Exact iterative ECEF -> Geodetic `(latDeg, lonDeg, ellipsoidalHeightM)` on GRS80. */
        fun ecefToGeodeticGrs80(x: Double, y: Double, z: Double): Triple<Double, Double, Double> {
            val p = hypot(x, y)
            val lon = atan2(y, x)
            var lat = atan2(z, p * (1.0 - GRS80_E2))
            var h = 0.0
            repeat(8) {
                val sinLat = sin(lat)
                val n = GRS80_A / sqrt(1.0 - GRS80_E2 * sinLat * sinLat)
                h = if (abs(cos(lat)) > 1e-10) p / cos(lat) - n else abs(z) / abs(sinLat) - n * (1.0 - GRS80_E2)
                lat = atan2(z, p * (1.0 - GRS80_E2 * n / (n + h)))
            }
            return Triple(Math.toDegrees(lat), Math.toDegrees(lon), h)
        }

        /** Solves `A x = b` via Gauss-Jordan elimination with partial pivoting (returns null if singular). */
        private fun solveLinearSystem(a: Array<DoubleArray>, b: DoubleArray): DoubleArray? {
            val n = b.size
            val aug = Array(n) { r ->
                DoubleArray(n + 1) { c -> if (c < n) a[r][c] else b[r] }
            }
            for (col in 0 until n) {
                var pivotRow = col
                var maxVal = abs(aug[col][col])
                for (r in col + 1 until n) {
                    if (abs(aug[r][col]) > maxVal) {
                        maxVal = abs(aug[r][col])
                        pivotRow = r
                    }
                }
                if (maxVal < 1e-12) return null
                if (pivotRow != col) {
                    val tmp = aug[col]
                    aug[col] = aug[pivotRow]
                    aug[pivotRow] = tmp
                }
                val diag = aug[col][col]
                for (c in col..n) aug[col][c] /= diag
                for (r in 0 until n) {
                    if (r == col) continue
                    val factor = aug[r][col]
                    for (c in col..n) aug[r][c] -= factor * aug[col][c]
                }
            }
            return DoubleArray(n) { aug[it][n] }
        }

        /** Inverts a symmetric positive-definite innovation matrix `S` via Gauss-Jordan pivoting. */
        private fun invertSymmetric(mat: Array<DoubleArray>): Array<DoubleArray>? {
            val n = mat.size
            val aug = Array(n) { r ->
                DoubleArray(2 * n) { c ->
                    when {
                        c < n -> mat[r][c]
                        c - n == r -> 1.0
                        else -> 0.0
                    }
                }
            }
            for (col in 0 until n) {
                var pivotRow = col
                var maxVal = abs(aug[col][col])
                for (r in col + 1 until n) {
                    if (abs(aug[r][col]) > maxVal) {
                        maxVal = abs(aug[r][col])
                        pivotRow = r
                    }
                }
                if (maxVal < 1e-12) return null
                if (pivotRow != col) {
                    val tmp = aug[col]
                    aug[col] = aug[pivotRow]
                    aug[pivotRow] = tmp
                }
                val diag = aug[col][col]
                for (c in col until 2 * n) aug[col][c] /= diag
                for (r in 0 until n) {
                    if (r == col) continue
                    val factor = aug[r][col]
                    if (factor != 0.0) {
                        for (c in col until 2 * n) aug[r][c] -= factor * aug[col][c]
                    }
                }
            }
            return Array(n) { r -> DoubleArray(n) { c -> aug[r][n + c] } }
        }
    }
}
