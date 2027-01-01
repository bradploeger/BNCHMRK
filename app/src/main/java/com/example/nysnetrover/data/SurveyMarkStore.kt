package com.example.nysnetrover.data

import android.content.Context
import androidx.core.content.edit
import com.example.nysnetrover.gnss.SurveyMark
import org.json.JSONObject

/**
 * Lightweight `SharedPreferences` persistence for the user's currently selected NOAA NGS
 * [SurveyMark] and its configured antenna phase-center offset (`antennaOffsetNorthM/EastM/UpM`).
 *
 * Stored as a single JSON object because all NGS monument metadata is public non-secret data.
 */
class SurveyMarkStore(context: Context) {
    private val prefs = context.getSharedPreferences("nysnet_survey_mark_prefs", Context.MODE_PRIVATE)

    /** Serializes and stores the selected [SurveyMark] (including user-entered antenna offsets). */
    fun save(mark: SurveyMark) {
        val json = JSONObject().apply {
            put("pid", mark.pid)
            put("name", mark.name)
            mark.latitudeDeg?.let { put("latitudeDeg", it) }
            mark.longitudeDeg?.let { put("longitudeDeg", it) }
            mark.ellipsoidalHeightM?.let { put("ellipsoidalHeightM", it) }
            put("ellipsoidalHeightDerived", mark.ellipsoidalHeightDerived)
            mark.orthoHeightM?.let { put("orthoHeightM", it) }
            mark.geoidHeightM?.let { put("geoidHeightM", it) }
            put("referenceFrame", mark.referenceFrame)
            put("epoch", mark.epoch)
            put("posSource", mark.posSource)
            put("posOrder", mark.posOrder)
            put("condition", mark.condition)
            put("stability", mark.stability)
            put("monumentType", mark.monumentType)
            put("stamping", mark.stamping)
            put("setting", mark.setting)
            put("satUse", mark.satUse)
            mark.networkAccuracyHzCm?.let { put("networkAccuracyHzCm", it) }
            mark.networkAccuracyEhCm?.let { put("networkAccuracyEhCm", it) }
            put("lastRecovered", mark.lastRecovered)
            put("stateCounty", mark.stateCounty)
            put("antennaOffsetNorthM", mark.antennaOffsetNorthM)
            put("antennaOffsetEastM", mark.antennaOffsetEastM)
            put("antennaOffsetUpM", mark.antennaOffsetUpM)
        }
        prefs.edit { putString(KEY_SELECTED_MARK, json.toString()) }
    }

    /** Clears the stored survey mark selection. */
    fun clear() {
        prefs.edit { remove(KEY_SELECTED_MARK) }
    }

    /** Loads the previously selected [SurveyMark], or `null` if none is saved or coordinates are invalid. */
    fun load(): SurveyMark? {
        val raw = prefs.getString(KEY_SELECTED_MARK, null) ?: return null
        return runCatching {
            val obj = JSONObject(raw)
            SurveyMark(
                pid = obj.optString("pid", ""),
                name = obj.optString("name", ""),
                latitudeDeg = obj.optDoubleOrNull("latitudeDeg"),
                longitudeDeg = obj.optDoubleOrNull("longitudeDeg"),
                ellipsoidalHeightM = obj.optDoubleOrNull("ellipsoidalHeightM"),
                ellipsoidalHeightDerived = obj.optBoolean("ellipsoidalHeightDerived", false),
                orthoHeightM = obj.optDoubleOrNull("orthoHeightM"),
                geoidHeightM = obj.optDoubleOrNull("geoidHeightM"),
                referenceFrame = obj.optString("referenceFrame", "NAD 83(2011)"),
                epoch = obj.optString("epoch", ""),
                posSource = obj.optString("posSource", ""),
                posOrder = obj.optString("posOrder", ""),
                condition = obj.optString("condition", ""),
                stability = obj.optString("stability", ""),
                monumentType = obj.optString("monumentType", ""),
                stamping = obj.optString("stamping", ""),
                setting = obj.optString("setting", ""),
                satUse = obj.optBoolean("satUse", false),
                networkAccuracyHzCm = obj.optDoubleOrNull("networkAccuracyHzCm"),
                networkAccuracyEhCm = obj.optDoubleOrNull("networkAccuracyEhCm"),
                lastRecovered = obj.optString("lastRecovered", ""),
                stateCounty = obj.optString("stateCounty", ""),
                antennaOffsetNorthM = obj.optDouble("antennaOffsetNorthM", 0.0),
                antennaOffsetEastM = obj.optDouble("antennaOffsetEastM", 0.0),
                antennaOffsetUpM = obj.optDouble("antennaOffsetUpM", 0.0),
            ).takeIf { it.hasValidCoordinates }
        }.getOrNull()
    }

    private fun JSONObject.optDoubleOrNull(key: String): Double? =
        if (has(key) && !isNull(key)) optDouble(key).takeIf { !it.isNaN() } else null

    companion object {
        private const val KEY_SELECTED_MARK = "selected_mark_json"
    }
}
