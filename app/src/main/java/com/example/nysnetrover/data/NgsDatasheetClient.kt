package com.example.nysnetrover.data

import android.content.Context
import com.example.nysnetrover.gnss.GeodeticErrorCalculator
import com.example.nysnetrover.gnss.SurveyMark
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.net.HttpURLConnection
import java.net.URL
import java.net.URLEncoder
import java.util.Locale

/**
 * Loads NOAA National Geodetic Survey (NGS) control marks from two sources:
 *
 * 1. **Offline bundled asset** (`app/src/main/assets/ngs_marks_nyc_27km.json`):
 *    Pre-fetched snapshot of all recovered NGS marks within 27 km of the **Empire State Building**
 *    (`40.74844, -73.98566`) whose condition is not listed as `"NOT FOUND"` (2,038 marks).
 *    Bundling avoids network latency in the field and avoids NOAA's 500-mark per-request cap.
 *
 * 2. **Live NOAA NGS Data Explorer REST API** (`https://geodesy.noaa.gov/api/nde/`):
 *    - `bounds?minlat=...&maxlat=...&minlon=...&maxlon=...`: Used by [refreshAreaFromNoaa] with
 *      adaptive quadtree subdivision whenever a tile hits NOAA's 500-record cap.
 *    - `pid?pid=...`: Used by [fetchMarkByPid] to retrieve any specific 6-character NGS PID on demand.
 */
class NgsDatasheetClient {

    /**
     * Loads and parses the bundled offline New York City catalog, sorting results closest-first from
     * [originLatDeg]/[originLonDeg] and enforcing [isRecoveredAndFound].
     */
    suspend fun loadBundledLicMarks(
        context: Context,
        originLatDeg: Double = DEFAULT_ANCHOR_LAT,
        originLonDeg: Double = DEFAULT_ANCHOR_LON,
    ): List<SurveyMark> = withContext(Dispatchers.IO) {
        val json = context.assets.open(BUNDLED_ASSET_NAME)
            .bufferedReader(Charsets.UTF_8)
            .use { it.readText() }
        parseMarksJson(
            jsonText = json,
            originLatDeg = originLatDeg,
            originLonDeg = originLonDeg,
            anchorLatDeg = DEFAULT_ANCHOR_LAT,
            anchorLonDeg = DEFAULT_ANCHOR_LON,
            maxDistanceFromAnchorM = DEFAULT_RADIUS_METERS.toDouble(),
            requireRecoveredAndFound = true,
        )
    }

    /**
     * Queries live NOAA NGS `/api/nde/bounds` tiles covering a [radiusMeters] circle around
     * [anchorLatDeg]/[anchorLonDeg].
     *
     * NOAA truncates any single query at 500 marks, so dense urban areas like NYC (3,158+ total
     * marks within 30 km) are queried with a 4x4 grid that recursively subdivides any tile
     * returning >= 500 records. Results are deduplicated by PID, filtered to [radiusMeters] and
     * [isRecoveredAndFound], and sorted by distance from [originLatDeg]/[originLonDeg].
     */
    suspend fun refreshAreaFromNoaa(
        anchorLatDeg: Double = DEFAULT_ANCHOR_LAT,
        anchorLonDeg: Double = DEFAULT_ANCHOR_LON,
        radiusMeters: Int = DEFAULT_RADIUS_METERS,
        originLatDeg: Double = anchorLatDeg,
        originLonDeg: Double = anchorLonDeg,
    ): List<SurveyMark> = withContext(Dispatchers.IO) {
        val radiusM = radiusMeters.coerceIn(100, 50_000).toDouble()
        val dLat = (radiusM / 111_000.0) * 1.03
        val cosLat = kotlin.math.cos(Math.toRadians(anchorLatDeg)).coerceAtLeast(0.1)
        val dLon = (radiusM / (111_000.0 * cosLat)) * 1.03

        val byPid = LinkedHashMap<String, SurveyMark>()

        fun fetchTile(minLat: Double, maxLat: Double, minLon: Double, maxLon: Double, depth: Int) {
            val url = String.format(
                Locale.US,
                "%s/bounds?minlat=%.6f&maxlat=%.6f&minlon=%.6f&maxlon=%.6f",
                BASE_URL,
                minLat,
                maxLat,
                minLon,
                maxLon,
            )
            val body = httpGet(url)
            val rawMarks = parseMarksJson(body)
            if ((rawMarks.size >= 500) && (depth < 4)) {
                val midLat = (minLat + maxLat) / 2.0
                val midLon = (minLon + maxLon) / 2.0
                fetchTile(minLat, midLat, minLon, midLon, depth + 1)
                fetchTile(minLat, midLat, midLon, maxLon, depth + 1)
                fetchTile(midLat, maxLat, minLon, midLon, depth + 1)
                fetchTile(midLat, maxLat, midLon, maxLon, depth + 1)
            } else {
                for (mark in rawMarks) {
                    byPid[mark.pid] = mark
                }
            }
        }

        val gridSteps = 4
        for (i in 0 until gridSteps) {
            val latA = (anchorLatDeg - dLat) + (i * 2.0 * dLat / gridSteps)
            val latB = (anchorLatDeg - dLat) + ((i + 1) * 2.0 * dLat / gridSteps)
            for (j in 0 until gridSteps) {
                val lonA = (anchorLonDeg - dLon) + (j * 2.0 * dLon / gridSteps)
                val lonB = (anchorLonDeg - dLon) + ((j + 1) * 2.0 * dLon / gridSteps)
                fetchTile(latA, latB, lonA, lonB, 0)
            }
        }

        byPid.values
            .asSequence()
            .filter { mark ->
                val lat = mark.latitudeDeg ?: return@filter false
                val lon = mark.longitudeDeg ?: return@filter false
                val distAnchor = GeodeticErrorCalculator.horizontalDistanceMeters(
                    anchorLatDeg,
                    anchorLonDeg,
                    lat,
                    lon,
                )
                distAnchor <= radiusM && isRecoveredAndFound(mark.lastRecovered, mark.condition)
            }
            .map { mark ->
                val distOrigin = GeodeticErrorCalculator.horizontalDistanceMeters(
                    originLatDeg,
                    originLonDeg,
                    mark.latitudeDeg!!,
                    mark.longitudeDeg!!,
                )
                mark.copy(distanceFromSearchM = distOrigin)
            }
            .sortedBy { it.distanceFromSearchM ?: Double.MAX_VALUE }
            .toList()
    }

    /** Looks up a single NGS monument directly by its 6-character Permanent Identifier (PID). */
    suspend fun fetchMarkByPid(
        pid: String,
        originLatDeg: Double = DEFAULT_ANCHOR_LAT,
        originLonDeg: Double = DEFAULT_ANCHOR_LON,
    ): SurveyMark? = withContext(Dispatchers.IO) {
        val cleanedPid = pid.trim().uppercase(Locale.US)
        require(cleanedPid.isNotEmpty()) { "Enter a valid NGS PID (e.g. KU1046)." }
        val encoded = URLEncoder.encode(cleanedPid, "UTF-8")
        val url = "$BASE_URL/pid?pid=$encoded"
        val body = httpGet(url)
        parseMarksJson(body, originLatDeg = originLatDeg, originLonDeg = originLonDeg).firstOrNull()
    }

    private fun httpGet(urlString: String): String {
        val conn = (URL(urlString).openConnection() as HttpURLConnection).apply {
            requestMethod = "GET"
            connectTimeout = 10_000
            readTimeout = 20_000
            setRequestProperty("Accept", "application/json")
            setRequestProperty("User-Agent", "AndroidNYSNetRover/0.1")
        }
        return try {
            val code = conn.responseCode
            val stream = if (code in 200..299) conn.inputStream else conn.errorStream
            val text = stream?.bufferedReader(Charsets.UTF_8)?.use { it.readText() }.orEmpty()
            if (code !in 200..299) {
                throw IllegalStateException("NGS API error (HTTP $code): ${text.take(200)}")
            }
            text
        } finally {
            conn.disconnect()
        }
    }

    companion object {
        private const val BASE_URL = "https://geodesy.noaa.gov/api/nde"
        const val BUNDLED_ASSET_NAME = "ngs_marks_nyc_27km.json"

        /** Default geographic anchor: Empire State Building. */
        const val DEFAULT_ANCHOR_LABEL = "Empire State Building"
        const val DEFAULT_ANCHOR_LAT = 40.74844
        const val DEFAULT_ANCHOR_LON = -73.98566
        const val DEFAULT_RADIUS_METERS = 30_000

        /**
         * Returns true if the mark has a recorded recovery (`lastRecovered` present and not `"UNK"`,
         * regardless of age) and its condition is not listed as `"NOT FOUND"` (e.g. `"MARK NOT FOUND"`).
         */
        fun isRecoveredAndFound(lastRecovered: String, condition: String): Boolean {
            val rec = lastRecovered.trim()
            if (rec.isEmpty() || rec.equals("UNK", ignoreCase = true)) return false
            return !condition.trim().uppercase(Locale.US).contains("NOT FOUND")
        }

        /**
         * Parses JSON returned by the NGS Data Explorer API or the bundled offline asset.
         *
         * Ellipsoidal height handling:
         * - Uses published `ellipHeight` directly whenever available.
         * - Otherwise derives an approximate ellipsoidal height `h = orthoHt + geoidHt` and sets
         *   `ellipsoidalHeightDerived = true` so the UI flags it transparently.
         */
        fun parseMarksJson(
            jsonText: String,
            originLatDeg: Double? = null,
            originLonDeg: Double? = null,
            anchorLatDeg: Double? = null,
            anchorLonDeg: Double? = null,
            maxDistanceFromAnchorM: Double? = null,
            requireRecoveredAndFound: Boolean = false,
        ): List<SurveyMark> {
            val trimmed = jsonText.removePrefix("\uFEFF").trim()
            if (trimmed.isEmpty()) return emptyList()

            if (!trimmed.startsWith("[") && !trimmed.startsWith("{")) {
                throw IllegalStateException("Unexpected NGS response: ${trimmed.take(200)}")
            }

            val array = if (trimmed.startsWith("[")) {
                JSONArray(trimmed)
            } else {
                val obj = JSONObject(trimmed)
                if (obj.has("message") && !obj.has("pid")) {
                    throw IllegalStateException(obj.optString("message", "NGS query returned an error."))
                }
                JSONArray().put(obj)
            }

            val results = ArrayList<SurveyMark>(array.length())
            for (i in 0 until array.length()) {
                val obj = array.optJSONObject(i) ?: continue
                val pid = obj.trimmedString("pid")
                val lat = obj.trimmedDouble("lat")
                val lon = obj.trimmedDouble("lon")
                if (pid.isEmpty() || lat == null || lon == null) continue

                val lastRecovered = obj.trimmedString("lastRecovered")
                val condition = obj.trimmedString("condition")
                if (requireRecoveredAndFound && !isRecoveredAndFound(lastRecovered, condition)) {
                    continue
                }

                if (anchorLatDeg != null && anchorLonDeg != null && maxDistanceFromAnchorM != null) {
                    val distAnchor = GeodeticErrorCalculator.horizontalDistanceMeters(
                        lat1Deg = anchorLatDeg,
                        lon1Deg = anchorLonDeg,
                        lat2Deg = lat,
                        lon2Deg = lon,
                    )
                    if (distAnchor > maxDistanceFromAnchorM) continue
                }

                val publishedEllip = obj.trimmedDouble("ellipHeight")
                val orthoHt = obj.trimmedDouble("orthoHt")
                val geoidHt = obj.trimmedDouble("geoidHt")
                val derivedEllip = if (publishedEllip == null && orthoHt != null && geoidHt != null) {
                    orthoHt + geoidHt
                } else {
                    null
                }

                val distanceM = if (originLatDeg != null && originLonDeg != null) {
                    GeodeticErrorCalculator.horizontalDistanceMeters(
                        lat1Deg = originLatDeg,
                        lon1Deg = originLonDeg,
                        lat2Deg = lat,
                        lon2Deg = lon,
                    )
                } else {
                    null
                }

                results.add(
                    SurveyMark(
                        pid = pid,
                        name = obj.trimmedString("name").ifEmpty { pid },
                        latitudeDeg = lat,
                        longitudeDeg = lon,
                        ellipsoidalHeightM = publishedEllip ?: derivedEllip,
                        ellipsoidalHeightDerived = publishedEllip == null && derivedEllip != null,
                        orthoHeightM = orthoHt,
                        geoidHeightM = geoidHt,
                        referenceFrame = obj.trimmedString("posDatum").ifEmpty { "Unknown" },
                        epoch = obj.trimmedString("epoch"),
                        posSource = obj.trimmedString("posSource"),
                        posOrder = obj.trimmedString("posOrder"),
                        condition = condition,
                        stability = obj.trimmedString("stability"),
                        monumentType = obj.trimmedString("monumentType"),
                        stamping = obj.trimmedString("stamping"),
                        setting = obj.trimmedString("setting"),
                        satUse = obj.trimmedString("satUse").equals("Y", ignoreCase = true),
                        networkAccuracyHzCm = obj.trimmedDouble("netAccHz"),
                        networkAccuracyEhCm = obj.trimmedDouble("netAccEh"),
                        lastRecovered = lastRecovered,
                        stateCounty = obj.trimmedString("stCounty"),
                        distanceFromSearchM = distanceM,
                    ),
                )
            }

            return if (originLatDeg != null && originLonDeg != null) {
                results.sortedBy { it.distanceFromSearchM ?: Double.MAX_VALUE }
            } else {
                results
            }
        }

        private fun JSONObject.trimmedString(key: String): String =
            if (isNull(key)) "" else optString(key, "").trim()

        private fun JSONObject.trimmedDouble(key: String): Double? =
            trimmedString(key).takeIf { it.isNotEmpty() }?.toDoubleOrNull()
    }
}
