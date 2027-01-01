package com.example.nysnetrover.gnss

import kotlin.math.hypot
import kotlin.math.sqrt

/** Input coordinate system used when entering official mark data from the Topographical Office. */
enum class ReferenceInputFormat(val label: String) {
    LAT_LON_DD_OR_DMS("Lat / Lon (DD or DMS)"),
    NYSP_LI_US_FEET("NYSP Long Island (US ft / EPSG:2263)"),
    NYSP_LI_METERS("NYSP Long Island (m / EPSG:32118)"),
}

/**
 * One completed occupation sample within a multi-sample test over an unknown survey mark.
 *
 * Stores BOTH the raw observed antenna coordinates (with original frame) AND the normalized
 * ground-monument coordinates in `NAD 83(2011) epoch 2010.0` (with antenna offset removed and
 * `EPSG:10334` applied if the sample fell back to standalone `WGS84_ITRF`).
 */
data class UnknownPointSample(
    val sampleIndex: Int,
    val startedAtMs: Long,
    val completedAtMs: Long,
    val durationSec: Int,
    val epochCount: Int,
    val solverMode: String,
    val originalFrame: PositionFrame,
    val convergedEpochs: Int,
    val matchedSats: Int,
    val ddCodePairs: Int,
    val ddPhasePairs: Int,
    val estimatedHzSigmaM: Double?,
    val antennaLatDeg: Double,
    val antennaLonDeg: Double,
    val antennaEllipHeightM: Double?,
    val monumentLatNad83Deg: Double,
    val monumentLonNad83Deg: Double,
    val monumentEllipHeightNad83M: Double?,
    val datumTransformApplied: Boolean,
    val epochMeanLatNad83Deg: Double? = null,
    val epochMeanLonNad83Deg: Double? = null,
    val epochMeanEllipHeightNad83M: Double? = null,
)

/**
 * Official published coordinates for a previously unknown mark, entered later once received from
 * the Queens County Topographical Bureau (or another agency) to evaluate absolute accuracy.
 */
data class KnownMarkReference(
    val officialMarkId: String = "",
    val sourceNote: String = "",
    val referenceFrame: String = "NAD 83(2011)",
    val latitudeDeg: Double,
    val longitudeDeg: Double,
    val ellipsoidalHeightM: Double? = null,
    val inputFormat: ReferenceInputFormat = ReferenceInputFormat.LAT_LON_DD_OR_DMS,
    val originalInputSummary: String = "",
    val enteredAtMs: Long = System.currentTimeMillis(),
) {
    /** Builds an equivalent [SurveyMark] with zero antenna offset (monument positions are already offset-corrected). */
    fun toZeroOffsetSurveyMark(fallbackName: String): SurveyMark = SurveyMark(
        pid = officialMarkId.ifBlank { fallbackName },
        name = officialMarkId.ifBlank { fallbackName },
        latitudeDeg = latitudeDeg,
        longitudeDeg = longitudeDeg,
        ellipsoidalHeightM = ellipsoidalHeightM,
        referenceFrame = referenceFrame,
        epoch = if (SurveyDatum.fromDatasheet(referenceFrame) == SurveyDatum.NAD83_2011) "2010.00" else "",
        posSource = "ADJUSTED",
        condition = "GOOD",
        satUse = true,
        antennaOffsetNorthM = 0.0,
        antennaOffsetEastM = 0.0,
        antennaOffsetUpM = 0.0,
    )
}

/**
 * Complete persisted record of a multi-sample occupation test (e.g., 5 samples) over an unknown
 * Queens County survey mark, along with optional post-hoc official coordinates for accuracy check.
 */
data class UnknownPointTest(
    val id: String,
    val pointName: String,
    val notes: String = "",
    val createdAtMs: Long,
    val completedAtMs: Long,
    val targetSampleCount: Int,
    val sampleDurationSec: Int,
    val resetFilterBetweenSamples: Boolean,
    val dynamicsMode: String,
    val antennaOffsetNorthM: Double = 0.0,
    val antennaOffsetEastM: Double = 0.0,
    val antennaOffsetUpM: Double = 0.0,
    val samples: List<UnknownPointSample>,
    val knownReference: KnownMarkReference? = null,
)

/** Per-sample residual relative to the multi-sample mean monument coordinate. */
data class SamplePrecisionResidual(
    val sampleIndex: Int,
    val deltaNorthM: Double,
    val deltaEastM: Double,
    val deltaUpM: Double?,
    val horizontalOffsetM: Double,
    val distanceFromGeometricMedianM: Double = horizontalOffsetM,
    val isBftOutlier: Boolean = false,
)

/**
 * Byzantine Fault Tolerant (BFT) spatial consensus summary across `N` samples (`N >= 3f + 1`):
 * uses the 2D Geometric Median (50% breakdown point) + 2D Rayleigh median-distance scaling
 * to reject up to `f_max = floor((N - 1) / 3)` multipath-corrupted outlier samples while
 * guaranteeing a >= 2/3 supermajority quorum.
 */
data class BftConsensusSummary(
    val quorumCount: Int,
    val totalSampleCount: Int,
    val maxFaultsTolerated: Int,
    val discardedSampleIndices: List<Int>,
    val consensusLatNad83Deg: Double,
    val consensusLonNad83Deg: Double,
    val consensusEllipHeightNad83M: Double?,
    val nyspEastingUsFt: Double,
    val nyspNorthingUsFt: Double,
    val nyspEastingM: Double,
    val nyspNorthingM: Double,
    val stdDevNorthM: Double?,
    val stdDevEastM: Double?,
    val stdDevUpM: Double?,
    val drms2dM: Double?,
    val twoDrms95M: Double?,
    val maxOffsetFromConsensus2dM: Double,
    val maxPairwiseSpread2dM: Double,
    val shiftFromRawMean2dM: Double,
    val robustScaleDrmsHatM: Double,
    val rejectionThresholdM: Double,
) {
    val hasDiscardedOutliers: Boolean get() = discardedSampleIndices.isNotEmpty()
}

/** Repeatability (precision) statistics computed across all samples of an [UnknownPointTest]. */
data class UnknownPointPrecisionSummary(
    val sampleCount: Int,
    val meanLatNad83Deg: Double,
    val meanLonNad83Deg: Double,
    val meanEllipHeightNad83M: Double?,
    val nyspEastingUsFt: Double,
    val nyspNorthingUsFt: Double,
    val nyspEastingM: Double,
    val nyspNorthingM: Double,
    val stdDevNorthM: Double?,
    val stdDevEastM: Double?,
    val stdDevUpM: Double?,
    val drms2dM: Double?,
    val twoDrms95M: Double?,
    val rmsFromMean2dM: Double,
    val maxOffsetFromMean2dM: Double,
    val maxPairwiseSpread2dM: Double,
    val floatRtkCount: Int,
    val dgnssCount: Int,
    val uncorrectedCount: Int,
    val sampleResiduals: List<SamplePrecisionResidual>,
    val bftConsensus: BftConsensusSummary? = null,
    val warnings: List<String>,
)

/** Per-sample accuracy residual relative to the entered [KnownMarkReference]. */
data class SampleAccuracyResidual(
    val sampleIndex: Int,
    val metrics: MarkErrorMetrics,
)

/** Absolute accuracy statistics comparing an [UnknownPointTest] against its [KnownMarkReference]. */
data class UnknownPointAccuracySummary(
    val reference: KnownMarkReference,
    val meanMetrics: MarkErrorMetrics,
    val consensusMetrics: MarkErrorMetrics? = null,
    val sampleErrors: List<SampleAccuracyResidual>,
    val trueHorizontalRmseM: Double,
    val trueVerticalRmseM: Double?,
    val minHorizontalErrorM: Double,
    val maxHorizontalErrorM: Double,
)

/**
 * Computes geodetic repeatability (precision), BFT spatial consensus, and post-hoc absolute
 * accuracy for multi-sample unknown-point tests in `NAD 83(2011)`.
 */
object UnknownPointAnalyzer {

    // For a 2D circular Gaussian (Rayleigh radial distance), median(r) = sqrt(ln 2) * DRMS ≈ 0.8326 * DRMS
    private const val RAYLEIGH_MEDIAN_TO_DRMS = 1.2011224087864498
    private const val BFT_OUTLIER_DRMS_MULTIPLIER = 2.0
    private const val BFT_MIN_REJECT_RADIUS_M = 0.35

    /** Computes mean NAD 83(2011) monument coordinate, NYSP Long Island coordinates, precision, and BFT consensus. */
    fun computePrecision(test: UnknownPointTest): UnknownPointPrecisionSummary? {
        return computePrecisionFromSamples(test.samples)
    }

    /** Computes precision & BFT spatial consensus statistics directly from completed [samples]. */
    fun computePrecisionFromSamples(samples: List<UnknownPointSample>): UnknownPointPrecisionSummary? {
        if (samples.isEmpty()) return null

        val (meanLat, meanLon, meanH) = computeMeanCoordinate(samples)
        val refHForEcef = meanH ?: 0.0

        val nyspM = NyspLongIslandProjection.geodeticToMeters(meanLat, meanLon)
        val nyspFt = NyspLongIslandProjection.geodeticToUsFeet(meanLat, meanLon)

        val rawEnu = samples.map { s ->
            val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
                originLatDeg = meanLat,
                originLonDeg = meanLon,
                originHeightM = refHForEcef,
                targetLatDeg = s.monumentLatNad83Deg,
                targetLonDeg = s.monumentLonNad83Deg,
                targetHeightM = s.monumentEllipHeightNad83M ?: refHForEcef,
            )
            Triple(dE, dN, if (s.monumentEllipHeightNad83M != null && meanH != null) dU else null)
        }

        // BFT Spatial Consensus (2D Weiszfeld Geometric Median + Rayleigh MAD quorum)
        val maxFaults = if (samples.size >= 4) (samples.size - 1) / 3 else 0
        val (gMedE, gMedN) = computeGeometricMedian2d(rawEnu.map { it.first to it.second })
        val distFromGMed = rawEnu.map { (dE, dN, _) -> hypot(dE - gMedE, dN - gMedN) }
        val medianDist = computeMedian(distFromGMed)
        val drmsHat = medianDist * RAYLEIGH_MEDIAN_TO_DRMS
        val rejectThresholdM = maxOf(BFT_OUTLIER_DRMS_MULTIPLIER * drmsHat, BFT_MIN_REJECT_RADIUS_M)

        val discardedSet: Set<Int> = if (maxFaults > 0) {
            samples.indices
                .filter { idx -> distFromGMed[idx] > rejectThresholdM }
                .sortedByDescending { idx -> distFromGMed[idx] }
                .take(maxFaults)
                .map { idx -> samples[idx].sampleIndex }
                .toSet()
        } else {
            emptySet()
        }

        val residuals = samples.mapIndexed { idx, s ->
            val (dE, dN, dU) = rawEnu[idx]
            SamplePrecisionResidual(
                sampleIndex = s.sampleIndex,
                deltaNorthM = dN,
                deltaEastM = dE,
                deltaUpM = dU,
                horizontalOffsetM = hypot(dE, dN),
                distanceFromGeometricMedianM = distFromGMed[idx],
                isBftOutlier = s.sampleIndex in discardedSet,
            )
        }

        val sumSqN = residuals.sumOf { it.deltaNorthM * it.deltaNorthM }
        val sumSqE = residuals.sumOf { it.deltaEastM * it.deltaEastM }
        val upResiduals = residuals.mapNotNull { it.deltaUpM }

        val stdN = if (samples.size >= 2) sqrt(sumSqN / (samples.size - 1)) else null
        val stdE = if (samples.size >= 2) sqrt(sumSqE / (samples.size - 1)) else null
        val stdU = if (upResiduals.size >= 2) {
            sqrt(upResiduals.sumOf { it * it } / (upResiduals.size - 1))
        } else {
            null
        }
        val drms = if (stdN != null && stdE != null) hypot(stdN, stdE) else null
        val twoDrms = drms?.let { it * 2.0 }
        val rmsFromMean = sqrt((sumSqN + sumSqE) / samples.size.toDouble())
        val maxFromMean = residuals.maxOf { it.horizontalOffsetM }
        val maxPairwise = computeMaxPairwiseSpread(samples)

        val bftSummary = if (samples.size >= 4) {
            val quorumSamples = samples.filterNot { it.sampleIndex in discardedSet }
            val (cLat, cLon, cH) = computeInverseVarianceMeanCoordinate(quorumSamples)
            val cRefH = cH ?: 0.0
            val cNyspM = NyspLongIslandProjection.geodeticToMeters(cLat, cLon)
            val cNyspFt = NyspLongIslandProjection.geodeticToUsFeet(cLat, cLon)
            val cEnu = quorumSamples.map { s ->
                val (dE, dN, dU) = GeodeticErrorCalculator.enuDeltaMeters(
                    originLatDeg = cLat,
                    originLonDeg = cLon,
                    originHeightM = cRefH,
                    targetLatDeg = s.monumentLatNad83Deg,
                    targetLonDeg = s.monumentLonNad83Deg,
                    targetHeightM = s.monumentEllipHeightNad83M ?: cRefH,
                )
                Triple(dE, dN, if (s.monumentEllipHeightNad83M != null && cH != null) dU else null)
            }
            val cSumSqN = cEnu.sumOf { it.second * it.second }
            val cSumSqE = cEnu.sumOf { it.first * it.first }
            val cUpRes = cEnu.mapNotNull { it.third }
            val cStdN = if (quorumSamples.size >= 2) sqrt(cSumSqN / (quorumSamples.size - 1)) else null
            val cStdE = if (quorumSamples.size >= 2) sqrt(cSumSqE / (quorumSamples.size - 1)) else null
            val cStdU = if (cUpRes.size >= 2) sqrt(cUpRes.sumOf { it * it } / (cUpRes.size - 1)) else null
            val cDrms = if (cStdN != null && cStdE != null) hypot(cStdN, cStdE) else null
            val cShift = GeodeticErrorCalculator.horizontalDistanceMeters(meanLat, meanLon, cLat, cLon)

            BftConsensusSummary(
                quorumCount = quorumSamples.size,
                totalSampleCount = samples.size,
                maxFaultsTolerated = maxFaults,
                discardedSampleIndices = discardedSet.sorted(),
                consensusLatNad83Deg = cLat,
                consensusLonNad83Deg = cLon,
                consensusEllipHeightNad83M = cH,
                nyspEastingUsFt = cNyspFt.easting,
                nyspNorthingUsFt = cNyspFt.northing,
                nyspEastingM = cNyspM.easting,
                nyspNorthingM = cNyspM.northing,
                stdDevNorthM = cStdN,
                stdDevEastM = cStdE,
                stdDevUpM = cStdU,
                drms2dM = cDrms,
                twoDrms95M = cDrms?.let { it * 2.0 },
                maxOffsetFromConsensus2dM = cEnu.maxOf { hypot(it.first, it.second) },
                maxPairwiseSpread2dM = computeMaxPairwiseSpread(quorumSamples),
                shiftFromRawMean2dM = cShift,
                robustScaleDrmsHatM = drmsHat,
                rejectionThresholdM = rejectThresholdM,
            )
        } else {
            null
        }

        val floatCount = samples.count { it.solverMode.equals("FLOAT_RTK", ignoreCase = true) }
        val dgnssCount = samples.count { it.solverMode.equals("DGNSS_CODE", ignoreCase = true) }
        val uncorrectedCount = samples.size - floatCount - dgnssCount

        val warnings = mutableListOf<String>()
        if (uncorrectedCount > 0) {
            warnings.add(
                "$uncorrectedCount of ${samples.size} sample(s) used UNCORRECTED GPS (transformed via EPSG:10334); precision may be degraded.",
            )
        }
        if (dgnssCount > 0 && floatCount > 0) {
            warnings.add("Mixed solver modes ($floatCount FLOAT_RTK, $dgnssCount DGNSS_CODE).")
        }
        if (samples.size < 2) {
            warnings.add("Need at least 2 samples to compute standard deviation / DRMS precision.")
        }

        return UnknownPointPrecisionSummary(
            sampleCount = samples.size,
            meanLatNad83Deg = meanLat,
            meanLonNad83Deg = meanLon,
            meanEllipHeightNad83M = meanH,
            nyspEastingUsFt = nyspFt.easting,
            nyspNorthingUsFt = nyspFt.northing,
            nyspEastingM = nyspM.easting,
            nyspNorthingM = nyspM.northing,
            stdDevNorthM = stdN,
            stdDevEastM = stdE,
            stdDevUpM = stdU,
            drms2dM = drms,
            twoDrms95M = twoDrms,
            rmsFromMean2dM = rmsFromMean,
            maxOffsetFromMean2dM = maxFromMean,
            maxPairwiseSpread2dM = maxPairwise,
            floatRtkCount = floatCount,
            dgnssCount = dgnssCount,
            uncorrectedCount = uncorrectedCount,
            sampleResiduals = residuals,
            bftConsensus = bftSummary,
            warnings = warnings,
        )
    }

    /**
     * Evaluates absolute accuracy of [test] against its attached [KnownMarkReference] for both
     * the raw multi-sample mean and the BFT consensus coordinate.
     */
    fun computeAccuracy(test: UnknownPointTest): UnknownPointAccuracySummary? {
        val ref = test.knownReference ?: return null
        val precision = computePrecision(test) ?: return null
        val refMark = ref.toZeroOffsetSurveyMark(test.pointName)

        val meanTimestamp = test.samples.map { it.completedAtMs }.average().toLong()
        val meanEstimate = PositionEstimate(
            state = SolutionState.SOLUTION_AVAILABLE,
            timestampMs = meanTimestamp,
            latitudeDeg = precision.meanLatNad83Deg,
            longitudeDeg = precision.meanLonNad83Deg,
            altitudeEllipsoidalM = precision.meanEllipHeightNad83M,
            horizontalAccuracyM = precision.drms2dM?.toFloat(),
            note = "Mean of ${test.samples.size} samples",
            frame = PositionFrame.NAD83_2011,
        )
        val meanMetrics = GeodeticErrorCalculator.computeError(meanEstimate, refMark) ?: return null

        val consensusMetrics = precision.bftConsensus?.let { bft ->
            val consensusEstimate = PositionEstimate(
                state = SolutionState.SOLUTION_AVAILABLE,
                timestampMs = meanTimestamp,
                latitudeDeg = bft.consensusLatNad83Deg,
                longitudeDeg = bft.consensusLonNad83Deg,
                altitudeEllipsoidalM = bft.consensusEllipHeightNad83M,
                horizontalAccuracyM = bft.drms2dM?.toFloat(),
                note = "BFT ${bft.quorumCount}/${bft.totalSampleCount} consensus",
                frame = PositionFrame.NAD83_2011,
            )
            GeodeticErrorCalculator.computeError(consensusEstimate, refMark)
        }

        val sampleErrors = test.samples.mapNotNull { s ->
            val est = PositionEstimate(
                state = if (s.solverMode.equals("UNCORRECTED", ignoreCase = true)) {
                    SolutionState.UNCORRECTED
                } else {
                    SolutionState.SOLUTION_AVAILABLE
                },
                timestampMs = s.completedAtMs,
                latitudeDeg = s.monumentLatNad83Deg,
                longitudeDeg = s.monumentLonNad83Deg,
                altitudeEllipsoidalM = s.monumentEllipHeightNad83M,
                horizontalAccuracyM = s.estimatedHzSigmaM?.toFloat(),
                note = "Sample ${s.sampleIndex}",
                frame = PositionFrame.NAD83_2011,
            )
            GeodeticErrorCalculator.computeError(est, refMark)?.let { metrics ->
                SampleAccuracyResidual(sampleIndex = s.sampleIndex, metrics = metrics)
            }
        }
        if (sampleErrors.isEmpty()) return null

        val hzRmse = sqrt(
            sampleErrors.sumOf { it.metrics.horizontalErrorM * it.metrics.horizontalErrorM } /
                sampleErrors.size,
        )
        val upErrs = sampleErrors.mapNotNull { it.metrics.deltaUpM }
        val vRmse = if (upErrs.isNotEmpty()) {
            sqrt(upErrs.sumOf { it * it } / upErrs.size)
        } else {
            null
        }

        return UnknownPointAccuracySummary(
            reference = ref,
            meanMetrics = meanMetrics,
            consensusMetrics = consensusMetrics,
            sampleErrors = sampleErrors,
            trueHorizontalRmseM = hzRmse,
            trueVerticalRmseM = vRmse,
            minHorizontalErrorM = sampleErrors.minOf { it.metrics.horizontalErrorM },
            maxHorizontalErrorM = sampleErrors.maxOf { it.metrics.horizontalErrorM },
        )
    }

    private fun computeMeanCoordinate(samples: List<UnknownPointSample>): Triple<Double, Double, Double?> {
        val heights = samples.mapNotNull { it.monumentEllipHeightNad83M }
        val meanH = if (heights.isNotEmpty()) heights.average() else null
        val refH = meanH ?: 0.0
        var sumX = 0.0
        var sumY = 0.0
        var sumZ = 0.0
        for (s in samples) {
            val ecef = GeodeticErrorCalculator.geodeticToEcef(
                latDeg = s.monumentLatNad83Deg,
                lonDeg = s.monumentLonNad83Deg,
                heightM = s.monumentEllipHeightNad83M ?: refH,
                useWgs84Ellipsoid = false,
            )
            sumX += ecef.x
            sumY += ecef.y
            sumZ += ecef.z
        }
        val k = samples.size.toDouble()
        val (lat, lon, _) = GeodeticErrorCalculator.ecefToGeodetic(
            GeodeticErrorCalculator.Ecef(sumX / k, sumY / k, sumZ / k),
            useWgs84Ellipsoid = false,
        )
        return Triple(lat, lon, meanH)
    }

    /**
     * Inverse-variance (`1 / σ²`) weighted ECEF mean across BFT quorum samples so clean, low-σ
     * samples carry higher authority than degraded high-σ samples (reduces identically to the
     * arithmetic mean when all samples share the same σ).
     */
    private fun computeInverseVarianceMeanCoordinate(
        samples: List<UnknownPointSample>,
    ): Triple<Double, Double, Double?> {
        val weights = samples.map { s ->
            val sigma = (s.estimatedHzSigmaM ?: 1.0).coerceIn(0.15, 5.0)
            1.0 / (sigma * sigma)
        }
        val totalW = weights.sum().coerceAtLeast(1e-9)

        var sumHW = 0.0
        var sumH = 0.0
        for (i in samples.indices) {
            val h = samples[i].monumentEllipHeightNad83M
            if (h != null) {
                sumH += weights[i] * h
                sumHW += weights[i]
            }
        }
        val meanH = if (sumHW > 0.0) sumH / sumHW else null
        val refH = meanH ?: 0.0

        var sumX = 0.0
        var sumY = 0.0
        var sumZ = 0.0
        for (i in samples.indices) {
            val s = samples[i]
            val ecef = GeodeticErrorCalculator.geodeticToEcef(
                latDeg = s.monumentLatNad83Deg,
                lonDeg = s.monumentLonNad83Deg,
                heightM = s.monumentEllipHeightNad83M ?: refH,
                useWgs84Ellipsoid = false,
            )
            sumX += weights[i] * ecef.x
            sumY += weights[i] * ecef.y
            sumZ += weights[i] * ecef.z
        }
        val (lat, lon, _) = GeodeticErrorCalculator.ecefToGeodetic(
            GeodeticErrorCalculator.Ecef(sumX / totalW, sumY / totalW, sumZ / totalW),
            useWgs84Ellipsoid = false,
        )
        return Triple(lat, lon, meanH)
    }

    private fun computeMaxPairwiseSpread(samples: List<UnknownPointSample>): Double {
        var maxPairwise = 0.0
        for (i in samples.indices) {
            for (j in (i + 1) until samples.size) {
                val dist = GeodeticErrorCalculator.horizontalDistanceMeters(
                    samples[i].monumentLatNad83Deg,
                    samples[i].monumentLonNad83Deg,
                    samples[j].monumentLatNad83Deg,
                    samples[j].monumentLonNad83Deg,
                )
                if (dist > maxPairwise) maxPairwise = dist
            }
        }
        return maxPairwise
    }

    /**
     * Weiszfeld's iterative algorithm for the 2D Euclidean Geometric Median (L1 median),
     * initialized at the component-wise median for robustness against extreme outliers.
     */
    private fun computeGeometricMedian2d(points: List<Pair<Double, Double>>): Pair<Double, Double> {
        if (points.isEmpty()) return 0.0 to 0.0
        if (points.size == 1) return points[0]
        var x = computeMedian(points.map { it.first })
        var y = computeMedian(points.map { it.second })

        repeat(40) {
            var numX = 0.0
            var numY = 0.0
            var den = 0.0
            for ((px, py) in points) {
                val d = hypot(px - x, py - y).coerceAtLeast(1e-6)
                val w = 1.0 / d
                numX += w * px
                numY += w * py
                den += w
            }
            if (den <= 0.0) return x to y
            val nextX = numX / den
            val nextY = numY / den
            if (hypot(nextX - x, nextY - y) < 1e-6) {
                return nextX to nextY
            }
            x = nextX
            y = nextY
        }
        return x to y
    }

    private fun computeMedian(values: List<Double>): Double {
        if (values.isEmpty()) return 0.0
        val sorted = values.sorted()
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 1) {
            sorted[mid]
        } else {
            0.5 * (sorted[mid - 1] + sorted[mid])
        }
    }

    /**
     * One 1 Hz position + solver telemetry snapshot recorded inside a single occupation sample.
     */
    data class CapturedSampleEpoch(
        val estimate: PositionEstimate,
        val solverMode: String,
        val convergedEpochs: Int,
        val matchedSats: Int,
        val ddCodePairs: Int,
        val ddPhasePairs: Int,
        val estimatedHzSigmaM: Double?,
    )

    /**
     * Collapses a sample window's 1 Hz [epochs] into one [UnknownPointSample] normalized to
     * `NAD 83(2011)` ground-monument coordinates:
     * - For `FLOAT_RTK` / `DGNSS_CODE`: selects the final converged EKF state (optimal recursive
     *   estimate over the window) while also storing the tier's epoch-mean coordinate.
     * - For `UNCORRECTED` standalone GPS: uses the multi-epoch ECEF mean (after `EPSG:10334`)
     *   to reduce standalone GPS scatter.
     */
    fun buildSampleFromEpochs(
        sampleIndex: Int,
        startedAtMs: Long,
        completedAtMs: Long,
        epochs: List<CapturedSampleEpoch>,
        antennaOffsetNorthM: Double = 0.0,
        antennaOffsetEastM: Double = 0.0,
        antennaOffsetUpM: Double = 0.0,
        rtsSmoothedEstimate: PositionEstimate? = null,
    ): UnknownPointSample? {
        if (epochs.isEmpty()) return null

        val floatEpochs = epochs.filter { it.solverMode.equals("FLOAT_RTK", ignoreCase = true) }
        val dgnssEpochs = epochs.filter { it.solverMode.equals("DGNSS_CODE", ignoreCase = true) }
        val (tierMode, tierEpochs) = when {
            floatEpochs.isNotEmpty() -> "FLOAT_RTK" to floatEpochs
            dgnssEpochs.isNotEmpty() -> "DGNSS_CODE" to dgnssEpochs
            else -> "UNCORRECTED" to epochs
        }

        val monumentCoords = tierEpochs.map { ep ->
            GeodeticErrorCalculator.toNad83MonumentCoordinate(
                estimate = ep.estimate,
                antennaOffsetNorthM = antennaOffsetNorthM,
                antennaOffsetEastM = antennaOffsetEastM,
                antennaOffsetUpM = antennaOffsetUpM,
            )
        }

        val heights = monumentCoords.mapNotNull { it.ellipsoidalHeightM }
        val meanH = if (heights.isNotEmpty()) heights.average() else null
        val refHForEcef = meanH ?: 0.0

        var sumX = 0.0
        var sumY = 0.0
        var sumZ = 0.0
        for (mc in monumentCoords) {
            val ecef = GeodeticErrorCalculator.geodeticToEcef(
                latDeg = mc.latitudeDeg,
                lonDeg = mc.longitudeDeg,
                heightM = mc.ellipsoidalHeightM ?: refHForEcef,
                useWgs84Ellipsoid = false,
            )
            sumX += ecef.x
            sumY += ecef.y
            sumZ += ecef.z
        }
        val k = monumentCoords.size.toDouble()
        val (meanLat, meanLon, _) = GeodeticErrorCalculator.ecefToGeodetic(
            GeodeticErrorCalculator.Ecef(sumX / k, sumY / k, sumZ / k),
            useWgs84Ellipsoid = false,
        )

        val repEpoch = tierEpochs.last()
        val repMonument = monumentCoords.last()
        val rtsMonument = if (tierMode != "UNCORRECTED" && rtsSmoothedEstimate != null) {
            GeodeticErrorCalculator.toNad83MonumentCoordinate(
                estimate = rtsSmoothedEstimate,
                antennaOffsetNorthM = antennaOffsetNorthM,
                antennaOffsetEastM = antennaOffsetEastM,
                antennaOffsetUpM = antennaOffsetUpM,
            )
        } else {
            null
        }

        val useEpochMeanAsPrimary = tierMode == "UNCORRECTED"
        val primaryLat = when {
            useEpochMeanAsPrimary -> meanLat
            rtsMonument != null -> rtsMonument.latitudeDeg
            else -> repMonument.latitudeDeg
        }
        val primaryLon = when {
            useEpochMeanAsPrimary -> meanLon
            rtsMonument != null -> rtsMonument.longitudeDeg
            else -> repMonument.longitudeDeg
        }
        val primaryH = when {
            useEpochMeanAsPrimary -> meanH
            rtsMonument != null -> rtsMonument.ellipsoidalHeightM
            else -> repMonument.ellipsoidalHeightM
        }
        val primaryAntennaEst = if (rtsMonument != null && rtsSmoothedEstimate != null) {
            rtsSmoothedEstimate
        } else {
            repEpoch.estimate
        }

        val durationSec = ((completedAtMs - startedAtMs) / 1000L).toInt().coerceAtLeast(1)

        return UnknownPointSample(
            sampleIndex = sampleIndex,
            startedAtMs = startedAtMs,
            completedAtMs = completedAtMs,
            durationSec = durationSec,
            epochCount = tierEpochs.size,
            solverMode = tierMode,
            originalFrame = repEpoch.estimate.frame,
            convergedEpochs = repEpoch.convergedEpochs,
            matchedSats = repEpoch.matchedSats,
            ddCodePairs = repEpoch.ddCodePairs,
            ddPhasePairs = repEpoch.ddPhasePairs,
            estimatedHzSigmaM = primaryAntennaEst.horizontalAccuracyM?.toDouble()
                ?: repEpoch.estimatedHzSigmaM,
            antennaLatDeg = primaryAntennaEst.latitudeDeg,
            antennaLonDeg = primaryAntennaEst.longitudeDeg,
            antennaEllipHeightM = primaryAntennaEst.altitudeEllipsoidalM,
            monumentLatNad83Deg = primaryLat,
            monumentLonNad83Deg = primaryLon,
            monumentEllipHeightNad83M = primaryH,
            datumTransformApplied = rtsMonument?.datumTransformApplied ?: repMonument.datumTransformApplied,
            epochMeanLatNad83Deg = meanLat,
            epochMeanLonNad83Deg = meanLon,
            epochMeanEllipHeightNad83M = meanH,
        )
    }
}
