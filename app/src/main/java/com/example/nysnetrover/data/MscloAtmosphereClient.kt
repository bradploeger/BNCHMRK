package com.example.nysnetrover.data

import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext
import java.io.ByteArrayOutputStream
import java.io.InputStream
import java.net.HttpURLConnection
import java.net.URL
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.Locale
import java.util.zip.GZIPInputStream
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.pow
import kotlin.math.roundToInt
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/** Zenith hydrostatic & wet tropospheric delay components (meters) computed from live MSCLO data. */
data class ZenithTropoDelay(
    val zhdM: Double,
    val zwdM: Double,
) {
    val totalM: Double get() = zhdM + zwdM
}

/**
 * Live surface & vertical atmospheric profile parsed from `https://msclo.arkturis.com/v2/weather/{lat}/{lon}`.
 * Provides QNH sea-level pressure, actual surface temperature, humidity, GFS lapse rate, and
 * overhead radar reflectivity for barometric calibration and differential troposphere modeling.
 */
data class MscloSurfaceWeather(
    val fetchedAtMs: Long,
    val latDeg: Double,
    val lonDeg: Double,
    val seaLevelPressureHpa: Double,
    val tempC: Double,
    val dewPointC: Double? = null,
    val humidityPct: Double? = null,
    val lapseRateKPerM: Double = STANDARD_LAPSE_RATE_K_PER_M,
    val surfaceDbz: Int = 0,
    val maxColumnDbz: Int = 0,
    val precipKind: String = "none",
    val cloudCoverPct: Int = 0,
    val summary: String = "",
    val notice: String = "",
) {
    /**
     * Exact polytropic hypsometric orthometric height (m MSL) from phone station pressure (hPa),
     * calibrated using MSCLO's live sea-level pressure (`QNH`), live surface temperature `T0`,
     * and GFS vertical temperature lapse rate `L`.
     *
     * Eliminates multi-hour barometric weather-front drift and cold/hot temperature scale errors.
     */
    fun pressureToOrthometricAltitudeM(stationPressureHpa: Double): Double {
        if (stationPressureHpa !in 300.0..1150.0 || seaLevelPressureHpa !in 850.0..1080.0) {
            return 44330.0 * (1.0 - (stationPressureHpa / 1013.25).pow(0.190294957))
        }
        val t0K = (tempC + 273.15).coerceIn(210.0, 335.0)
        val lapse = lapseRateKPerM.coerceIn(0.0035, 0.0098)
        val exponent = (DRY_AIR_GAS_CONSTANT * lapse) / STANDARD_GRAVITY
        return (t0K / lapse) * (1.0 - (stationPressureHpa / seaLevelPressureHpa).pow(exponent))
    }

    /**
     * Computes live Saastamoinen hydrostatic (`ZHD`) and wet (`ZWD`) zenith tropospheric delays
     * (meters) at the given latitude and orthometric height `heightMslM`.
     */
    fun computeZenithTroposphereM(latDeg: Double, heightMslM: Double): ZenithTropoDelay {
        val h = heightMslM.coerceIn(-200.0, 9000.0)
        val t0K = (tempC + 273.15).coerceIn(210.0, 335.0)
        val lapse = lapseRateKPerM.coerceIn(0.0035, 0.0098)
        val tK = (t0K - lapse * h).coerceAtLeast(180.0)
        val pStation = seaLevelPressureHpa * (tK / t0K).pow(STANDARD_GRAVITY / (DRY_AIR_GAS_CONSTANT * lapse))

        // Water vapor partial pressure e (hPa) via Tetens/Magnus formula
        val eHpa = when {
            dewPointC != null -> {
                // Adjust dew point lightly with height (~2 K/km)
                val tdH = (dewPointC - 0.002 * h).coerceAtMost(tK - 273.15)
                saturationVaporPressureHpa(tdH)
            }
            humidityPct != null -> {
                val rh = (humidityPct / 100.0).coerceIn(0.0, 1.0)
                rh * saturationVaporPressureHpa(tK - 273.15)
            }
            else -> 0.5 * saturationVaporPressureHpa(tK - 273.15)
        }

        val latRad = Math.toRadians(latDeg)
        val fGeo = 1.0 - 0.00266 * cos(2.0 * latRad) - 0.00028 * (h / 1000.0)
        val zhd = (0.0022768 * pStation) / fGeo
        val zwd = (0.002277 / fGeo) * ((1255.0 / tK) + 0.05) * eHpa
        return ZenithTropoDelay(zhdM = zhd, zwdM = zwd)
    }

    /**
     * Differential slant tropospheric delay `(rover - base)` in meters caused by elevation difference
     * between the rover and VRS base ARP, mapped to satellite elevation `elRad`.
     */
    fun differentialSlantTropoM(
        latDeg: Double,
        roverHeightMslM: Double,
        baseHeightMslM: Double,
        elRad: Double,
    ): Double {
        if (kotlin.math.abs(roverHeightMslM - baseHeightMslM) < 0.25) return 0.0
        val roverZtd = computeZenithTroposphereM(latDeg, roverHeightMslM).totalM
        val baseZtd = computeZenithTroposphereM(latDeg, baseHeightMslM).totalM
        val sinEl = sin(elRad).coerceAtLeast(0.15)
        val mapping = 1.001 / sqrt(0.002001 + sinEl * sinEl)
        return (roverZtd - baseZtd) * mapping
    }

    companion object {
        const val STANDARD_LAPSE_RATE_K_PER_M = 0.0065
        private const val DRY_AIR_GAS_CONSTANT = 287.058
        private const val STANDARD_GRAVITY = 9.80665

        fun saturationVaporPressureHpa(tempC: Double): Double =
            6.1094 * exp((17.625 * tempC) / (tempC + 243.04))
    }
}

/** Result of marching a GNSS satellite's 3D line-of-sight ray through MSCLO's 3D MRMS radar block. */
data class RadarRayImpact(
    val peakDbz: Int,
    val wetLayerCount: Int,
    val integratedPathScore: Double,
    val varianceScale: Double,
) {
    val isStormImpacted: Boolean get() = varianceScale > 1.01

    companion object {
        val CLEAR = RadarRayImpact(
            peakDbz = 0,
            wetLayerCount = 0,
            integratedPathScore = 0.0,
            varianceScale = 1.0,
        )
    }
}

/**
 * 3D NWS MRMS radar reflectivity block from `https://msclo.arkturis.com/v2/storms/{lat}/{lon}/30`
 * (`0.01°` ≈ 1.1 km horizontal cells, `z0 + k * dz` km MSL vertical slices).
 */
class MscloRadarVolume(
    val fetchedAtMs: Long,
    val nx: Int,
    val ny: Int,
    val nz: Int,
    val northDeg: Double,
    val westDeg: Double,
    val stepDeg: Double,
    val z0Km: Double,
    val dzKm: Double,
    val maxDbz: Int,
    val scanTimeIso: String,
    val dbzGrid: ByteArray,
) {
    /**
     * Ray-marches a satellite's exact 3D line-of-sight `(azRad, elRad)` from the rover through all
     * radar altitude layers up to 60 km horizontal range (`~32 nm`).
     *
     * Short-circuits in O(1) on clear days (`maxDbz == 0`). When a ray pierces an active localized
     * convective core (`>= 35 dBZ`), returns a smooth variance scale factor (`1.0 .. 4.0`) to
     * downweight asymmetric wet-tropospheric slant-delay / turbulence perturbations in the EKF.
     */
    fun evaluateSatelliteRay(
        roverLatDeg: Double,
        roverLonDeg: Double,
        roverAltMslKm: Double,
        azRad: Double,
        elRad: Double,
    ): RadarRayImpact {
        if (maxDbz < 20 || nz <= 0 || nx <= 0 || ny <= 0 || stepDeg <= 0.0) {
            return RadarRayImpact.CLEAR
        }
        val sinEl = sin(elRad).coerceAtLeast(0.10)
        val tanEl = tan(elRad).coerceAtLeast(0.10)
        val cosLat = cos(Math.toRadians(roverLatDeg)).coerceAtLeast(0.15)
        val cosAz = cos(azRad)
        val sinAz = sin(azRad)
        val slantStepKm = dzKm / sinEl

        var peakDbz = 0
        var wetLayers = 0
        var integratedScore = 0.0

        for (zIdx in 0 until nz) {
            val zKm = z0Km + zIdx * dzKm
            val dZKm = zKm - roverAltMslKm
            if (dZKm <= 0.0) continue

            val horizKm = dZKm / tanEl
            if (horizKm > 60.0) break

            val rayLat = roverLatDeg + (horizKm * cosAz) / 111.132
            val rayLon = roverLonDeg + (horizKm * sinAz) / (111.320 * cosLat)
            val ix = ((rayLon - westDeg) / stepDeg).roundToInt()
            val iy = ((northDeg - rayLat) / stepDeg).roundToInt()
            if (ix !in 0 until nx || iy !in 0 until ny) break

            val cellIdx = ix + nx * (iy + ny * zIdx)
            if (cellIdx !in dbzGrid.indices) break
            val dbz = dbzGrid[cellIdx].toInt() and 0xFF
            if (dbz > peakDbz) peakDbz = dbz
            if (dbz >= 20) {
                wetLayers++
                // Marshall-Palmer convective water-content proxy scaled by slant thickness
                integratedScore += slantStepKm * 10.0.pow(0.057 * (dbz - 20.0))
            }
        }

        if (peakDbz < 30 && integratedScore < 8.0) {
            return RadarRayImpact(peakDbz, wetLayers, integratedScore, 1.0)
        }

        // Smooth conservative de-weighting for convective cores (>= 35 dBZ) / dense slant rain columns
        val corePenalty = if (peakDbz >= 30) {
            val excess = (peakDbz - 30.0) / 15.0 // 0 at 30 dBZ, 1.0 at 45 dBZ, 1.67 at 55 dBZ
            excess * excess * 0.85
        } else {
            0.0
        }
        val pathPenalty = (integratedScore / 60.0).coerceAtMost(1.2)
        val elBoost = (0.5 / sinEl).coerceIn(0.8, 1.8)
        val scale = (1.0 + (corePenalty + pathPenalty) * elBoost).coerceIn(1.0, 4.0)
        return RadarRayImpact(peakDbz, wetLayers, integratedScore, scale)
    }
}

/** Combined immutable MSCLO atmospheric snapshot consumed by the barometer and Float-RTK EKF. */
data class MscloAtmosphereSnapshot(
    val weather: MscloSurfaceWeather?,
    val radar: MscloRadarVolume?,
    val updatedAtMs: Long,
) {
    val hasLivePressure: Boolean get() = weather != null
    val hasActiveRadarEcho: Boolean get() = (radar?.maxDbz ?: 0) >= 20
}

/**
 * Lightweight, respectful client for `https://msclo.arkturis.com` (`/v2/weather` and `/v2/storms`).
 *
 * Follows all `/apidocs` guidelines:
 * - Rounds coordinates client-side to `0.1°` (matching server privacy rounding).
 * - Sends `User-Agent: nysnet-rover/1.0` and `Accept-Encoding: gzip`.
 * - Handles `503 {"loading": true}` with polite retry backoff and never blocks GNSS solving offline.
 */
class MscloAtmosphereClient(
    private val baseUrl: String = DEFAULT_BASE_URL,
) {
    /** Fetches `/v2/weather/{lat}/{lon}` (rounded to 0.1°) with gzip and polite 503-loading retry. */
    suspend fun fetchWeather(latDeg: Double, lonDeg: Double): MscloSurfaceWeather? =
        withContext(Dispatchers.IO) {
            val rLat = roundTenthDeg(latDeg)
            val rLon = roundTenthDeg(lonDeg)
            val endpoint = String.format(Locale.US, "%s/v2/weather/%.1f/%.1f", baseUrl, rLat, rLon)
            val body = fetchWithRetry(endpoint) ?: return@withContext null
            parseWeatherJson(body.toString(Charsets.UTF_8), System.currentTimeMillis())
        }

    /** Fetches `/v2/storms/{lat}/{lon}/30` (30 nm, 0.01° MRMS 3D radar mosaic) with gzip & retry. */
    suspend fun fetchRadarVolume(
        latDeg: Double,
        lonDeg: Double,
        radiusNm: Int = 30,
    ): MscloRadarVolume? = withContext(Dispatchers.IO) {
        val rLat = roundTenthDeg(latDeg)
        val rLon = roundTenthDeg(lonDeg)
        val endpoint = String.format(Locale.US, "%s/v2/storms/%.1f/%.1f/%d", baseUrl, rLat, rLon, radiusNm)
        val bytes = fetchWithRetry(endpoint) ?: return@withContext null
        parseRadarBinary(bytes, System.currentTimeMillis())
    }

    private suspend fun fetchWithRetry(urlString: String): ByteArray? {
        repeat(MAX_ATTEMPTS) { attempt ->
            val result = performGet(urlString)
            when (result) {
                is HttpResult.Ok -> return result.bytes
                is HttpResult.Loading503 -> {
                    if (attempt < MAX_ATTEMPTS - 1) {
                        delay(RETRY_LOADING_DELAY_MS)
                    }
                }
                HttpResult.Failed -> return null
            }
        }
        return null
    }

    private sealed class HttpResult {
        class Ok(val bytes: ByteArray) : HttpResult()
        data object Loading503 : HttpResult()
        data object Failed : HttpResult()
    }

    private fun performGet(urlString: String): HttpResult {
        var conn: HttpURLConnection? = null
        return try {
            conn = (URL(urlString).openConnection() as HttpURLConnection).apply {
                requestMethod = "GET"
                connectTimeout = CONNECT_TIMEOUT_MS
                readTimeout = READ_TIMEOUT_MS
                setRequestProperty("User-Agent", USER_AGENT)
                setRequestProperty("Accept-Encoding", "gzip")
                setRequestProperty("Accept", "application/json, application/octet-stream")
            }
            val code = conn.responseCode
            when (code) {
                HttpURLConnection.HTTP_OK -> {
                    val rawStream = conn.inputStream
                    val stream = if ("gzip".equals(conn.contentEncoding, ignoreCase = true)) {
                        GZIPInputStream(rawStream)
                    } else {
                        rawStream
                    }
                    HttpResult.Ok(readAllBytes(stream))
                }
                HttpURLConnection.HTTP_UNAVAILABLE -> {
                    val errText = conn.errorStream?.use { readAllBytes(it).toString(Charsets.UTF_8) }.orEmpty()
                    if (errText.contains("\"loading\":true") || errText.contains("\"loading\": true")) {
                        HttpResult.Loading503
                    } else {
                        HttpResult.Failed
                    }
                }
                else -> HttpResult.Failed
            }
        } catch (_: Exception) {
            HttpResult.Failed
        } finally {
            conn?.disconnect()
        }
    }

    companion object {
        const val DEFAULT_BASE_URL = "https://msclo.arkturis.com"
        const val USER_AGENT = "nysnet-rover/1.0"
        private const val CONNECT_TIMEOUT_MS = 8_000
        private const val READ_TIMEOUT_MS = 15_000
        private const val MAX_ATTEMPTS = 3
        private const val RETRY_LOADING_DELAY_MS = 3_500L

        fun roundTenthDeg(deg: Double): Double = (deg * 10.0).roundToInt() / 10.0

        private fun readAllBytes(input: InputStream): ByteArray {
            val out = ByteArrayOutputStream()
            val buf = ByteArray(8192)
            input.use { stream ->
                while (true) {
                    val n = stream.read(buf)
                    if (n <= 0) break
                    out.write(buf, 0, n)
                }
            }
            return out.toByteArray()
        }

        /**
         * Pure-Kotlin parser for `https://msclo.arkturis.com/v2/weather/{lat}/{lon}` JSON.
         * Uses zero Android SDK JSON stubs so it runs identically on Android and pure JVM unit tests.
         */
        fun parseWeatherJson(json: String, fetchedAtMs: Long): MscloSurfaceWeather? {
            val surfaceBlock = extractJsonObject(json, "surface") ?: return null
            val pressureMb = extractNumber(surfaceBlock, "pressure_mb") ?: return null
            val tempF = extractNumber(surfaceBlock, "temp_f") ?: return null
            val tempC = (tempF - 32.0) * (5.0 / 9.0)
            val dewPointC = extractNumber(surfaceBlock, "dew_point_f")?.let { (it - 32.0) * (5.0 / 9.0) }
            val humidityPct = extractNumber(surfaceBlock, "humidity_pct")

            val lat = extractNumber(json, "lat") ?: 0.0
            val lon = extractNumber(json, "lon") ?: 0.0
            val summary = extractString(json, "summary").orEmpty()
            val notice = extractString(json, "notice").orEmpty()

            val radarBlock = extractJsonObject(json, "radar")
            val surfaceDbz = radarBlock?.let { extractNumber(it, "dbz")?.roundToInt() } ?: 0
            val maxColumnDbz = radarBlock?.let { extractNumber(it, "max_dbz")?.roundToInt() } ?: surfaceDbz
            val precipKind = radarBlock?.let { extractString(it, "precip") } ?: "none"

            val skyBlock = extractJsonObject(json, "sky")
            val cloudCoverPct = skyBlock?.let { extractNumber(it, "cover_pct")?.roundToInt() } ?: 0

            val lapseRate = estimateLapseRateFromAloft(json, tempC)

            return MscloSurfaceWeather(
                fetchedAtMs = fetchedAtMs,
                latDeg = lat,
                lonDeg = lon,
                seaLevelPressureHpa = pressureMb,
                tempC = tempC,
                dewPointC = dewPointC,
                humidityPct = humidityPct,
                lapseRateKPerM = lapseRate,
                surfaceDbz = surfaceDbz,
                maxColumnDbz = maxColumnDbz,
                precipKind = precipKind,
                cloudCoverPct = cloudCoverPct,
                summary = summary,
                notice = notice,
            )
        }

        /**
         * Pure-Kotlin binary parser for `https://msclo.arkturis.com/v2/storms/{lat}/{lon}/{nm}`:
         * `[4-byte LE uint32 headerLen][UTF-8 JSON header][nx * ny * nz unsigned dBZ bytes]`.
         */
        fun parseRadarBinary(bytes: ByteArray, fetchedAtMs: Long): MscloRadarVolume? {
            if (bytes.size < 8) return null
            val headerLen = ByteBuffer.wrap(bytes, 0, 4).order(ByteOrder.LITTLE_ENDIAN).int
            if (headerLen <= 2 || 4 + headerLen > bytes.size) return null

            val headerJson = String(bytes, 4, headerLen, Charsets.UTF_8)
            val nx = extractNumber(headerJson, "nx")?.roundToInt() ?: return null
            val ny = extractNumber(headerJson, "ny")?.roundToInt() ?: return null
            val nz = extractNumber(headerJson, "nz")?.roundToInt() ?: return null
            val north = extractNumber(headerJson, "north") ?: return null
            val west = extractNumber(headerJson, "west") ?: return null
            val step = extractNumber(headerJson, "step") ?: return null
            val z0 = extractNumber(headerJson, "z0") ?: return null
            val dz = extractNumber(headerJson, "dz") ?: return null
            val maxDbz = extractNumber(headerJson, "max_dbz")?.roundToInt() ?: 0
            val scanTime = extractString(headerJson, "time").orEmpty()

            if (nx < 0 || ny < 0 || nz < 0) return null
            val cellCount = nx.toLong() * ny.toLong() * nz.toLong()
            val payloadStart = 4 + headerLen
            if (cellCount < 0L || payloadStart + cellCount > bytes.size.toLong()) return null

            val grid = bytes.copyOfRange(payloadStart, payloadStart + cellCount.toInt())
            return MscloRadarVolume(
                fetchedAtMs = fetchedAtMs,
                nx = nx,
                ny = ny,
                nz = nz,
                northDeg = north,
                westDeg = west,
                stepDeg = step,
                z0Km = z0,
                dzKm = dz,
                maxDbz = maxDbz,
                scanTimeIso = scanTime,
                dbzGrid = grid,
            )
        }

        private fun estimateLapseRateFromAloft(json: String, surfaceTempC: Double): Double {
            val aloftBlock = extractJsonObject(json, "aloft") ?: return MscloSurfaceWeather.STANDARD_LAPSE_RATE_K_PER_M
            val levelRegex = Regex("""\{[^{}]*"ft_msl"\s*:\s*([0-9.+-]+)[^{}]*"temp_c"\s*:\s*([0-9.+-]+)[^{}]*\}""")
            val matches = levelRegex.findAll(aloftBlock).mapNotNull { m ->
                val ft = m.groupValues[1].toDoubleOrNull() ?: return@mapNotNull null
                val tc = m.groupValues[2].toDoubleOrNull() ?: return@mapNotNull null
                (ft * 0.3048) to tc
            }.filter { (altM, _) -> altM in 1200.0..6500.0 }.toList()

            if (matches.isEmpty()) return MscloSurfaceWeather.STANDARD_LAPSE_RATE_K_PER_M
            // Use the highest level up to ~500 mb (~5.6 km) to avoid shallow surface inversion bias
            val (topAltM, topTempC) = matches.maxBy { it.first }
            if (topAltM < 1500.0) return MscloSurfaceWeather.STANDARD_LAPSE_RATE_K_PER_M
            val lapse = (surfaceTempC - topTempC) / topAltM
            return lapse.coerceIn(0.0035, 0.0098)
        }

        private fun extractJsonObject(json: String, key: String): String? {
            val needle = "\"$key\""
            val keyIdx = json.indexOf(needle)
            if (keyIdx < 0) return null
            val braceStart = json.indexOf('{', keyIdx + needle.length)
            if (braceStart < 0) return null
            var depth = 0
            var inString = false
            var escape = false
            for (i in braceStart until json.length) {
                val ch = json[i]
                if (escape) {
                    escape = false
                    continue
                }
                if (ch == '\\' && inString) {
                    escape = true
                    continue
                }
                if (ch == '"') {
                    inString = !inString
                    continue
                }
                if (!inString) {
                    if (ch == '{') depth++
                    else if (ch == '}') {
                        depth--
                        if (depth == 0) return json.substring(braceStart, i + 1)
                    }
                }
            }
            return null
        }

        private fun extractNumber(json: String, key: String): Double? {
            val regex = Regex(""""${Regex.escape(key)}"\s*:\s*(-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)""")
            return regex.find(json)?.groupValues?.get(1)?.toDoubleOrNull()
        }

        private fun extractString(json: String, key: String): String? {
            val regex = Regex(""""${Regex.escape(key)}"\s*:\s*"((?:\\.|[^"\\])*)"""")
            val raw = regex.find(json)?.groupValues?.get(1) ?: return null
            return raw.replace("\\u00b0", "°").replace("\\\"", "\"").replace("\\\\", "\\")
        }
    }
}
