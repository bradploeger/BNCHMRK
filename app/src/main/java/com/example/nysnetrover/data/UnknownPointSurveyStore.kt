package com.example.nysnetrover.data

import android.content.Context
import android.content.Intent
import androidx.core.content.FileProvider
import androidx.core.content.edit
import com.example.nysnetrover.gnss.KnownMarkReference
import com.example.nysnetrover.gnss.NyspLongIslandProjection
import com.example.nysnetrover.gnss.PositionFrame
import com.example.nysnetrover.gnss.ReferenceInputFormat
import com.example.nysnetrover.gnss.UnknownPointAnalyzer
import com.example.nysnetrover.gnss.UnknownPointSample
import com.example.nysnetrover.gnss.UnknownPointTest
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.util.Locale

/** Persisted user defaults for quick back-to-back unknown-point field runs. */
data class UnknownPointRunSettings(
    val targetSampleCount: Int = 5,
    val sampleDurationSec: Int = 30,
    val resetFilterBetweenSamples: Boolean = true,
    val autoAdvance: Boolean = true,
    val antennaOffsetNorthM: Double = 0.0,
    val antennaOffsetEastM: Double = 0.0,
    val antennaOffsetUpM: Double = 0.0,
)

/**
 * Pure-JVM JSON serialization and spreadsheet-ready CSV / JSON export formatting for
 * [UnknownPointTest] collections (separated from Android [Context] for unit testing).
 */
object UnknownPointSurveyCodec {

    private val isoFormatter = DateTimeFormatter.ISO_OFFSET_DATE_TIME

    fun encodeTestsToJson(tests: List<UnknownPointTest>): String {
        val root = JSONObject()
        root.put("schemaVersion", 1)
        root.put("exportedAtUtc", Instant.now().toString())
        val arr = JSONArray()
        tests.forEach { arr.put(encodeTest(it)) }
        root.put("tests", arr)
        return root.toString(2)
    }

    fun decodeTestsFromJson(raw: String): List<UnknownPointTest> {
        if (raw.isBlank()) return emptyList()
        val root = JSONObject(raw)
        val arr = root.optJSONArray("tests") ?: return emptyList()
        val out = ArrayList<UnknownPointTest>(arr.length())
        for (i in 0 until arr.length()) {
            val obj = arr.optJSONObject(i) ?: continue
            decodeTest(obj)?.let { out.add(it) }
        }
        return out
    }

    fun encodeTest(test: UnknownPointTest): JSONObject {
        val obj = JSONObject().apply {
            put("id", test.id)
            put("pointName", test.pointName)
            put("notes", test.notes)
            put("createdAtMs", test.createdAtMs)
            put("completedAtMs", test.completedAtMs)
            put("targetSampleCount", test.targetSampleCount)
            put("sampleDurationSec", test.sampleDurationSec)
            put("resetFilterBetweenSamples", test.resetFilterBetweenSamples)
            put("dynamicsMode", test.dynamicsMode)
            put("antennaOffsetNorthM", test.antennaOffsetNorthM)
            put("antennaOffsetEastM", test.antennaOffsetEastM)
            put("antennaOffsetUpM", test.antennaOffsetUpM)
            val samplesArr = JSONArray()
            test.samples.forEach { s -> samplesArr.put(encodeSample(s)) }
            put("samples", samplesArr)
            test.knownReference?.let { put("knownReference", encodeReference(it)) }
        }

        // Include computed precision & accuracy summaries in exported JSON for external tools
        UnknownPointAnalyzer.computePrecision(test)?.let { p ->
            obj.put(
                "precisionSummary",
                JSONObject().apply {
                    put("sampleCount", p.sampleCount)
                    put("meanLatNad83Deg", p.meanLatNad83Deg)
                    put("meanLonNad83Deg", p.meanLonNad83Deg)
                    p.meanEllipHeightNad83M?.let { put("meanEllipHeightNad83M", it) }
                    put("nyspEastingUsFt", p.nyspEastingUsFt)
                    put("nyspNorthingUsFt", p.nyspNorthingUsFt)
                    put("nyspEastingM", p.nyspEastingM)
                    put("nyspNorthingM", p.nyspNorthingM)
                    p.stdDevNorthM?.let { put("stdDevNorthM", it) }
                    p.stdDevEastM?.let { put("stdDevEastM", it) }
                    p.stdDevUpM?.let { put("stdDevUpM", it) }
                    p.drms2dM?.let { put("drms2dM", it) }
                    p.twoDrms95M?.let { put("twoDrms95M", it) }
                    put("rmsFromMean2dM", p.rmsFromMean2dM)
                    put("maxOffsetFromMean2dM", p.maxOffsetFromMean2dM)
                    put("maxPairwiseSpread2dM", p.maxPairwiseSpread2dM)
                    put("floatRtkCount", p.floatRtkCount)
                    put("dgnssCount", p.dgnssCount)
                    put("uncorrectedCount", p.uncorrectedCount)
                    p.bftConsensus?.let { bft ->
                        put(
                            "bftConsensus",
                            JSONObject().apply {
                                put("quorumCount", bft.quorumCount)
                                put("totalSampleCount", bft.totalSampleCount)
                                put("maxFaultsTolerated", bft.maxFaultsTolerated)
                                put("discardedSampleIndices", JSONArray(bft.discardedSampleIndices))
                                put("consensusLatNad83Deg", bft.consensusLatNad83Deg)
                                put("consensusLonNad83Deg", bft.consensusLonNad83Deg)
                                bft.consensusEllipHeightNad83M?.let { put("consensusEllipHeightNad83M", it) }
                                put("nyspEastingUsFt", bft.nyspEastingUsFt)
                                put("nyspNorthingUsFt", bft.nyspNorthingUsFt)
                                bft.stdDevNorthM?.let { put("stdDevNorthM", it) }
                                bft.stdDevEastM?.let { put("stdDevEastM", it) }
                                bft.stdDevUpM?.let { put("stdDevUpM", it) }
                                bft.drms2dM?.let { put("drms2dM", it) }
                                bft.twoDrms95M?.let { put("twoDrms95M", it) }
                                put("maxPairwiseSpread2dM", bft.maxPairwiseSpread2dM)
                                put("shiftFromRawMean2dM", bft.shiftFromRawMean2dM)
                                put("rejectionThresholdM", bft.rejectionThresholdM)
                            },
                        )
                    }
                },
            )
        }
        UnknownPointAnalyzer.computeAccuracy(test)?.let { acc ->
            obj.put(
                "accuracySummary",
                JSONObject().apply {
                    put("meanDeltaNorthM", acc.meanMetrics.deltaNorthM)
                    put("meanDeltaEastM", acc.meanMetrics.deltaEastM)
                    acc.meanMetrics.deltaUpM?.let { put("meanDeltaUpM", it) }
                    put("meanHorizontalErrorM", acc.meanMetrics.horizontalErrorM)
                    acc.meanMetrics.error3dM?.let { put("meanError3dM", it) }
                    acc.consensusMetrics?.let { cm ->
                        put("bftConsensusDeltaNorthM", cm.deltaNorthM)
                        put("bftConsensusDeltaEastM", cm.deltaEastM)
                        cm.deltaUpM?.let { put("bftConsensusDeltaUpM", it) }
                        put("bftConsensusHorizontalErrorM", cm.horizontalErrorM)
                        cm.error3dM?.let { put("bftConsensusError3dM", it) }
                    }
                    put("bearingDeg", acc.meanMetrics.bearingDeg)
                    put("trueHorizontalRmseM", acc.trueHorizontalRmseM)
                    acc.trueVerticalRmseM?.let { put("trueVerticalRmseM", it) }
                    put("minHorizontalErrorM", acc.minHorizontalErrorM)
                    put("maxHorizontalErrorM", acc.maxHorizontalErrorM)
                    put("datumConversionNote", acc.meanMetrics.datumConversionNote)
                },
            )
        }
        return obj
    }

    private fun encodeSample(s: UnknownPointSample): JSONObject = JSONObject().apply {
        put("sampleIndex", s.sampleIndex)
        put("startedAtMs", s.startedAtMs)
        put("completedAtMs", s.completedAtMs)
        put("durationSec", s.durationSec)
        put("epochCount", s.epochCount)
        put("solverMode", s.solverMode)
        put("originalFrame", s.originalFrame.name)
        put("convergedEpochs", s.convergedEpochs)
        put("matchedSats", s.matchedSats)
        put("ddCodePairs", s.ddCodePairs)
        put("ddPhasePairs", s.ddPhasePairs)
        s.estimatedHzSigmaM?.let { put("estimatedHzSigmaM", it) }
        put("antennaLatDeg", s.antennaLatDeg)
        put("antennaLonDeg", s.antennaLonDeg)
        s.antennaEllipHeightM?.let { put("antennaEllipHeightM", it) }
        put("monumentLatNad83Deg", s.monumentLatNad83Deg)
        put("monumentLonNad83Deg", s.monumentLonNad83Deg)
        s.monumentEllipHeightNad83M?.let { put("monumentEllipHeightNad83M", it) }
        put("datumTransformApplied", s.datumTransformApplied)
        s.epochMeanLatNad83Deg?.let { put("epochMeanLatNad83Deg", it) }
        s.epochMeanLonNad83Deg?.let { put("epochMeanLonNad83Deg", it) }
        s.epochMeanEllipHeightNad83M?.let { put("epochMeanEllipHeightNad83M", it) }
    }

    private fun encodeReference(r: KnownMarkReference): JSONObject = JSONObject().apply {
        put("officialMarkId", r.officialMarkId)
        put("sourceNote", r.sourceNote)
        put("referenceFrame", r.referenceFrame)
        put("latitudeDeg", r.latitudeDeg)
        put("longitudeDeg", r.longitudeDeg)
        r.ellipsoidalHeightM?.let { put("ellipsoidalHeightM", it) }
        put("inputFormat", r.inputFormat.name)
        put("originalInputSummary", r.originalInputSummary)
        put("enteredAtMs", r.enteredAtMs)
    }

    private fun decodeTest(obj: JSONObject): UnknownPointTest? {
        val id = obj.optString("id", "").ifBlank { return null }
        val samplesArr = obj.optJSONArray("samples") ?: JSONArray()
        val samples = ArrayList<UnknownPointSample>(samplesArr.length())
        for (i in 0 until samplesArr.length()) {
            val sObj = samplesArr.optJSONObject(i) ?: continue
            decodeSample(sObj)?.let { samples.add(it) }
        }
        val refObj = obj.optJSONObject("knownReference")
        val ref = refObj?.let { decodeReference(it) }
        return UnknownPointTest(
            id = id,
            pointName = obj.optString("pointName", "Unknown Point"),
            notes = obj.optString("notes", ""),
            createdAtMs = obj.optLong("createdAtMs", 0L),
            completedAtMs = obj.optLong("completedAtMs", 0L),
            targetSampleCount = obj.optInt("targetSampleCount", 5),
            sampleDurationSec = obj.optInt("sampleDurationSec", 30),
            resetFilterBetweenSamples = obj.optBoolean("resetFilterBetweenSamples", true),
            dynamicsMode = obj.optString("dynamicsMode", "STATIC"),
            antennaOffsetNorthM = obj.optDouble("antennaOffsetNorthM", 0.0),
            antennaOffsetEastM = obj.optDouble("antennaOffsetEastM", 0.0),
            antennaOffsetUpM = obj.optDouble("antennaOffsetUpM", 0.0),
            samples = samples,
            knownReference = ref,
        )
    }

    private fun decodeSample(obj: JSONObject): UnknownPointSample? {
        val monLat = obj.optDoubleOrNull("monumentLatNad83Deg") ?: return null
        val monLon = obj.optDoubleOrNull("monumentLonNad83Deg") ?: return null
        val frame = runCatching {
            PositionFrame.valueOf(obj.optString("originalFrame", PositionFrame.NAD83_2011.name))
        }.getOrDefault(PositionFrame.NAD83_2011)
        return UnknownPointSample(
            sampleIndex = obj.optInt("sampleIndex", 1),
            startedAtMs = obj.optLong("startedAtMs", 0L),
            completedAtMs = obj.optLong("completedAtMs", 0L),
            durationSec = obj.optInt("durationSec", 0),
            epochCount = obj.optInt("epochCount", 0),
            solverMode = obj.optString("solverMode", "UNCORRECTED"),
            originalFrame = frame,
            convergedEpochs = obj.optInt("convergedEpochs", 0),
            matchedSats = obj.optInt("matchedSats", 0),
            ddCodePairs = obj.optInt("ddCodePairs", 0),
            ddPhasePairs = obj.optInt("ddPhasePairs", 0),
            estimatedHzSigmaM = obj.optDoubleOrNull("estimatedHzSigmaM"),
            antennaLatDeg = obj.optDouble("antennaLatDeg", monLat),
            antennaLonDeg = obj.optDouble("antennaLonDeg", monLon),
            antennaEllipHeightM = obj.optDoubleOrNull("antennaEllipHeightM"),
            monumentLatNad83Deg = monLat,
            monumentLonNad83Deg = monLon,
            monumentEllipHeightNad83M = obj.optDoubleOrNull("monumentEllipHeightNad83M"),
            datumTransformApplied = obj.optBoolean("datumTransformApplied", false),
            epochMeanLatNad83Deg = obj.optDoubleOrNull("epochMeanLatNad83Deg"),
            epochMeanLonNad83Deg = obj.optDoubleOrNull("epochMeanLonNad83Deg"),
            epochMeanEllipHeightNad83M = obj.optDoubleOrNull("epochMeanEllipHeightNad83M"),
        )
    }

    private fun decodeReference(obj: JSONObject): KnownMarkReference? {
        val lat = obj.optDoubleOrNull("latitudeDeg") ?: return null
        val lon = obj.optDoubleOrNull("longitudeDeg") ?: return null
        val fmt = runCatching {
            ReferenceInputFormat.valueOf(
                obj.optString("inputFormat", ReferenceInputFormat.LAT_LON_DD_OR_DMS.name),
            )
        }.getOrDefault(ReferenceInputFormat.LAT_LON_DD_OR_DMS)
        return KnownMarkReference(
            officialMarkId = obj.optString("officialMarkId", ""),
            sourceNote = obj.optString("sourceNote", ""),
            referenceFrame = obj.optString("referenceFrame", "NAD 83(2011)"),
            latitudeDeg = lat,
            longitudeDeg = lon,
            ellipsoidalHeightM = obj.optDoubleOrNull("ellipsoidalHeightM"),
            inputFormat = fmt,
            originalInputSummary = obj.optString("originalInputSummary", ""),
            enteredAtMs = obj.optLong("enteredAtMs", 0L),
        )
    }

    /**
     * Formats one or more [UnknownPointTest]s into a single spreadsheet-ready CSV table with
     * both `SAMPLE` rows and a `SUMMARY` row per test (including precision & post-hoc accuracy).
     */
    fun exportTestsToCsv(tests: List<UnknownPointTest>): String {
        val sb = StringBuilder()
        sb.appendLine(
            listOf(
                "row_type",
                "test_id",
                "point_name",
                "notes",
                "timestamp",
                "sample_index",
                "duration_sec",
                "epochs",
                "solver_mode",
                "original_frame",
                "matched_sats",
                "dd_phase_pairs",
                "ekf_sigma_m",
                "ant_off_n_m",
                "ant_off_e_m",
                "ant_off_u_m",
                "mon_lat_nad83",
                "mon_lon_nad83",
                "mon_ellip_h_nad83_m",
                "nysp_li_easting_ftus",
                "nysp_li_northing_ftus",
                "prec_dN_from_mean_m",
                "prec_dE_from_mean_m",
                "prec_dU_from_mean_m",
                "prec_2d_from_mean_m",
                "prec_std_n_m",
                "prec_std_e_m",
                "prec_std_u_m",
                "prec_drms_2d_m",
                "prec_2drms_95_m",
                "prec_max_spread_m",
                "prec_max_pairwise_m",
                "bft_status",
                "ref_mark_id",
                "ref_datum",
                "ref_lat",
                "ref_lon",
                "ref_ellip_h_m",
                "acc_dN_m",
                "acc_dE_m",
                "acc_dU_m",
                "acc_2d_err_m",
                "acc_3d_err_m",
                "acc_true_2d_rmse_m",
            ).joinToString(","),
        )

        val zone = ZoneId.systemDefault()
        for (test in tests) {
            val precision = UnknownPointAnalyzer.computePrecision(test)
            val accuracy = UnknownPointAnalyzer.computeAccuracy(test)
            val precBySample = precision?.sampleResiduals?.associateBy { it.sampleIndex }.orEmpty()
            val accBySample = accuracy?.sampleErrors?.associateBy { it.sampleIndex }.orEmpty()
            val ref = test.knownReference

            for (s in test.samples) {
                val nysp = NyspLongIslandProjection.geodeticToUsFeet(
                    s.monumentLatNad83Deg,
                    s.monumentLonNad83Deg,
                )
                val pRes = precBySample[s.sampleIndex]
                val aRes = accBySample[s.sampleIndex]?.metrics
                val ts = isoFormatter.format(Instant.ofEpochMilli(s.completedAtMs).atZone(zone))
                val bftStatus = if (pRes?.isBftOutlier == true) "DISCARDED" else "QUORUM"

                sb.appendLine(
                    listOf(
                        "SAMPLE",
                        csv(test.id),
                        csv(test.pointName),
                        csv(test.notes),
                        csv(ts),
                        s.sampleIndex.toString(),
                        s.durationSec.toString(),
                        s.epochCount.toString(),
                        csv(s.solverMode),
                        csv(s.originalFrame.name),
                        s.matchedSats.toString(),
                        s.ddPhasePairs.toString(),
                        fmt(s.estimatedHzSigmaM, 4),
                        fmt(test.antennaOffsetNorthM, 4),
                        fmt(test.antennaOffsetEastM, 4),
                        fmt(test.antennaOffsetUpM, 4),
                        fmt(s.monumentLatNad83Deg, 9),
                        fmt(s.monumentLonNad83Deg, 9),
                        fmt(s.monumentEllipHeightNad83M, 4),
                        fmt(nysp.easting, 4),
                        fmt(nysp.northing, 4),
                        fmt(pRes?.deltaNorthM, 4),
                        fmt(pRes?.deltaEastM, 4),
                        fmt(pRes?.deltaUpM, 4),
                        fmt(pRes?.horizontalOffsetM, 4),
                        "",
                        "",
                        "",
                        "",
                        "",
                        "",
                        "",
                        bftStatus,
                        csv(ref?.officialMarkId ?: ""),
                        csv(ref?.referenceFrame ?: ""),
                        fmt(ref?.latitudeDeg, 9),
                        fmt(ref?.longitudeDeg, 9),
                        fmt(ref?.ellipsoidalHeightM, 4),
                        fmt(aRes?.deltaNorthM, 4),
                        fmt(aRes?.deltaEastM, 4),
                        fmt(aRes?.deltaUpM, 4),
                        fmt(aRes?.horizontalErrorM, 4),
                        fmt(aRes?.error3dM, 4),
                        "",
                    ).joinToString(","),
                )
            }

            if (precision != null) {
                val ts = isoFormatter.format(Instant.ofEpochMilli(test.completedAtMs).atZone(zone))
                val modeSummary = buildString {
                    append("${precision.floatRtkCount} RTK")
                    if (precision.dgnssCount > 0) append("/${precision.dgnssCount} DGNSS")
                    if (precision.uncorrectedCount > 0) append("/${precision.uncorrectedCount} UNCORR")
                }
                val meanAcc = accuracy?.meanMetrics
                sb.appendLine(
                    listOf(
                        "SUMMARY",
                        csv(test.id),
                        csv(test.pointName),
                        csv(test.notes),
                        csv(ts),
                        "${test.samples.size}/${test.targetSampleCount}",
                        test.sampleDurationSec.toString(),
                        test.samples.sumOf { it.epochCount }.toString(),
                        csv(modeSummary),
                        "NAD83_2011",
                        "",
                        "",
                        "",
                        fmt(test.antennaOffsetNorthM, 4),
                        fmt(test.antennaOffsetEastM, 4),
                        fmt(test.antennaOffsetUpM, 4),
                        fmt(precision.meanLatNad83Deg, 9),
                        fmt(precision.meanLonNad83Deg, 9),
                        fmt(precision.meanEllipHeightNad83M, 4),
                        fmt(precision.nyspEastingUsFt, 4),
                        fmt(precision.nyspNorthingUsFt, 4),
                        "",
                        "",
                        "",
                        "",
                        fmt(precision.stdDevNorthM, 4),
                        fmt(precision.stdDevEastM, 4),
                        fmt(precision.stdDevUpM, 4),
                        fmt(precision.drms2dM, 4),
                        fmt(precision.twoDrms95M, 4),
                        fmt(precision.maxOffsetFromMean2dM, 4),
                        fmt(precision.maxPairwiseSpread2dM, 4),
                        "ALL",
                        csv(ref?.officialMarkId ?: ""),
                        csv(ref?.referenceFrame ?: ""),
                        fmt(ref?.latitudeDeg, 9),
                        fmt(ref?.longitudeDeg, 9),
                        fmt(ref?.ellipsoidalHeightM, 4),
                        fmt(meanAcc?.deltaNorthM, 4),
                        fmt(meanAcc?.deltaEastM, 4),
                        fmt(meanAcc?.deltaUpM, 4),
                        fmt(meanAcc?.horizontalErrorM, 4),
                        fmt(meanAcc?.error3dM, 4),
                        fmt(accuracy?.trueHorizontalRmseM, 4),
                    ).joinToString(","),
                )

                precision.bftConsensus?.let { bft ->
                    val cAcc = accuracy?.consensusMetrics
                    val discardedTag = if (bft.hasDiscardedOutliers) {
                        "QUORUM ${bft.quorumCount}/${bft.totalSampleCount} (excl #${bft.discardedSampleIndices.joinToString("/#")})"
                    } else {
                        "QUORUM ${bft.quorumCount}/${bft.totalSampleCount} (0 excl)"
                    }
                    sb.appendLine(
                        listOf(
                            "BFT_SUMMARY",
                            csv(test.id),
                            csv(test.pointName),
                            csv(test.notes),
                            csv(ts),
                            "${bft.quorumCount}/${bft.totalSampleCount}",
                            test.sampleDurationSec.toString(),
                            "",
                            csv(modeSummary),
                            "NAD83_2011",
                            "",
                            "",
                            "",
                            fmt(test.antennaOffsetNorthM, 4),
                            fmt(test.antennaOffsetEastM, 4),
                            fmt(test.antennaOffsetUpM, 4),
                            fmt(bft.consensusLatNad83Deg, 9),
                            fmt(bft.consensusLonNad83Deg, 9),
                            fmt(bft.consensusEllipHeightNad83M, 4),
                            fmt(bft.nyspEastingUsFt, 4),
                            fmt(bft.nyspNorthingUsFt, 4),
                            "",
                            "",
                            "",
                            "",
                            fmt(bft.stdDevNorthM, 4),
                            fmt(bft.stdDevEastM, 4),
                            fmt(bft.stdDevUpM, 4),
                            fmt(bft.drms2dM, 4),
                            fmt(bft.twoDrms95M, 4),
                            fmt(bft.maxOffsetFromConsensus2dM, 4),
                            fmt(bft.maxPairwiseSpread2dM, 4),
                            csv(discardedTag),
                            csv(ref?.officialMarkId ?: ""),
                            csv(ref?.referenceFrame ?: ""),
                            fmt(ref?.latitudeDeg, 9),
                            fmt(ref?.longitudeDeg, 9),
                            fmt(ref?.ellipsoidalHeightM, 4),
                            fmt(cAcc?.deltaNorthM, 4),
                            fmt(cAcc?.deltaEastM, 4),
                            fmt(cAcc?.deltaUpM, 4),
                            fmt(cAcc?.horizontalErrorM, 4),
                            fmt(cAcc?.error3dM, 4),
                            "",
                        ).joinToString(","),
                    )
                }
            }
        }
        return sb.toString()
    }

    private fun csv(value: String): String {
        val escaped = value.replace("\"", "\"\"")
        return if (escaped.any { it == ',' || it == '"' || it == '\n' || it == '\r' }) {
            "\"$escaped\""
        } else {
            escaped
        }
    }

    private fun fmt(value: Double?, decimals: Int): String =
        value?.takeIf { !it.isNaN() && !it.isInfinite() }
            ?.let { String.format(Locale.US, "%.${decimals}f", it) }
            ?: ""

    private fun JSONObject.optDoubleOrNull(key: String): Double? =
        if (has(key) && !isNull(key)) optDouble(key).takeIf { !it.isNaN() } else null
}

/**
 * Local storage and file-export/share manager for multi-sample unknown-point tests.
 * Persists all saved Queens County mark tests in app-private storage (`unknown_point_surveys.json`)
 * and writes shareable `.csv` / `.json` reports to `getExternalFilesDir(null)`.
 */
class UnknownPointSurveyStore(private val context: Context) {

    private val storageFile = File(context.filesDir, "unknown_point_surveys.json")
    private val prefs = context.getSharedPreferences("nysnet_unknown_point_prefs", Context.MODE_PRIVATE)

    fun loadAll(): List<UnknownPointTest> {
        if (!storageFile.exists()) return emptyList()
        return runCatching {
            UnknownPointSurveyCodec.decodeTestsFromJson(storageFile.readText())
                .sortedByDescending { it.completedAtMs }
        }.getOrDefault(emptyList())
    }

    fun saveAll(tests: List<UnknownPointTest>) {
        val sorted = tests.sortedByDescending { it.completedAtMs }
        storageFile.writeText(UnknownPointSurveyCodec.encodeTestsToJson(sorted))
    }

    fun upsert(test: UnknownPointTest): List<UnknownPointTest> {
        val current = loadAll().toMutableList()
        val idx = current.indexOfFirst { it.id == test.id }
        if (idx >= 0) {
            current[idx] = test
        } else {
            current.add(0, test)
        }
        saveAll(current)
        return loadAll()
    }

    fun delete(testId: String): List<UnknownPointTest> {
        val updated = loadAll().filterNot { it.id == testId }
        saveAll(updated)
        return updated
    }

    fun loadSettings(): UnknownPointRunSettings = UnknownPointRunSettings(
        targetSampleCount = prefs.getInt(KEY_SAMPLE_COUNT, 5).coerceIn(2, 20),
        sampleDurationSec = prefs.getInt(KEY_SAMPLE_DURATION, 30).coerceIn(5, 300),
        resetFilterBetweenSamples = prefs.getBoolean(KEY_RESET_FILTER, true),
        autoAdvance = prefs.getBoolean(KEY_AUTO_ADVANCE, true),
        antennaOffsetNorthM = prefs.getString(KEY_ANT_N, "0")?.toDoubleOrNull() ?: 0.0,
        antennaOffsetEastM = prefs.getString(KEY_ANT_E, "0")?.toDoubleOrNull() ?: 0.0,
        antennaOffsetUpM = prefs.getString(KEY_ANT_U, "0")?.toDoubleOrNull() ?: 0.0,
    )

    fun saveSettings(settings: UnknownPointRunSettings) {
        prefs.edit {
            putInt(KEY_SAMPLE_COUNT, settings.targetSampleCount)
            putInt(KEY_SAMPLE_DURATION, settings.sampleDurationSec)
            putBoolean(KEY_RESET_FILTER, settings.resetFilterBetweenSamples)
            putBoolean(KEY_AUTO_ADVANCE, settings.autoAdvance)
            putString(KEY_ANT_N, settings.antennaOffsetNorthM.toString())
            putString(KEY_ANT_E, settings.antennaOffsetEastM.toString())
            putString(KEY_ANT_U, settings.antennaOffsetUpM.toString())
        }
    }

    /** Writes a `.csv` file for the given [tests] and returns the saved [File]. */
    fun writeCsvExport(tests: List<UnknownPointTest>, filePrefix: String): File {
        val safePrefix = sanitizeFileSegment(filePrefix)
        val dir = context.getExternalFilesDir(null) ?: context.filesDir
        val file = File(dir, "${safePrefix}_${System.currentTimeMillis()}.csv")
        file.writeText(UnknownPointSurveyCodec.exportTestsToCsv(tests))
        return file
    }

    /** Writes a structured `.json` report for the given [tests] and returns the saved [File]. */
    fun writeJsonExport(tests: List<UnknownPointTest>, filePrefix: String): File {
        val safePrefix = sanitizeFileSegment(filePrefix)
        val dir = context.getExternalFilesDir(null) ?: context.filesDir
        val file = File(dir, "${safePrefix}_${System.currentTimeMillis()}.json")
        file.writeText(UnknownPointSurveyCodec.encodeTestsToJson(tests))
        return file
    }

    /** Builds an Android share chooser [Intent] backed by `FileProvider` for [file]. */
    fun createShareIntent(file: File, mimeType: String, subject: String): Intent {
        val uri = FileProvider.getUriForFile(
            context,
            "${context.packageName}.fileprovider",
            file,
        )
        val sendIntent = Intent(Intent.ACTION_SEND).apply {
            type = mimeType
            putExtra(Intent.EXTRA_STREAM, uri)
            putExtra(Intent.EXTRA_SUBJECT, subject)
            addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        }
        return Intent.createChooser(sendIntent, "Share $subject")
    }

    private fun sanitizeFileSegment(raw: String): String =
        raw.trim()
            .replace(Regex("[^A-Za-z0-9_-]+"), "_")
            .trim('_')
            .ifBlank { "unknown_point" }
            .take(48)

    companion object {
        private const val KEY_SAMPLE_COUNT = "sample_count"
        private const val KEY_SAMPLE_DURATION = "sample_duration_sec"
        private const val KEY_RESET_FILTER = "reset_filter_between_samples"
        private const val KEY_AUTO_ADVANCE = "auto_advance"
        private const val KEY_ANT_N = "ant_offset_n"
        private const val KEY_ANT_E = "ant_offset_e"
        private const val KEY_ANT_U = "ant_offset_u"
    }
}
