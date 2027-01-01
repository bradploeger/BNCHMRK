package com.example.nysnetrover.data

import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.SatelliteKey
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import java.io.BufferedReader
import java.io.InputStreamReader
import java.net.HttpURLConnection
import java.net.URL
import java.time.Duration
import java.time.Instant
import java.time.LocalDateTime
import java.time.ZoneOffset
import java.util.Locale
import java.util.zip.GZIPInputStream

/**
 * Result of a broadcast ephemeris HTTP download.
 *
 * @property ephemerides Parsed GPS/Galileo Keplerian broadcast ephemeris records.
 * @property sourceLabel Human-readable source description shown in the solver telemetry card.
 */
data class EphemerisFetchResult(
    val ephemerides: List<BroadcastEphemeris>,
    val sourceLabel: String,
)

/**
 * Downloads zero-authentication live broadcast ephemerides so the Float-RTK solver can compute
 * satellite ECEF positions immediately on startup without waiting 30+ seconds for on-device
 * navigation subframes:
 *
 * 1. **Primary**: IGS BKG Mixed Multi-GNSS RINEX 3.05 (`BRDC00WRD_R_YYYYDDD0000_01D_MN.rnx.gz`)
 *    — contains both **GPS (`G`)** and **Galileo (`E`)** orbits updated continuously.
 * 2. **Fallback**: NOAA CORS Public S3 RINEX 2.11 GPS Nav (`brdcDDD0.YYn.gz`)
 *    — official NOAA hourly-updated GPS broadcast orbits.
 *
 * Both endpoints try today's UTC day-of-year first, then yesterday's UTC day-of-year around
 * UTC midnight rollovers before the new day's file is published.
 */
class BroadcastEphemerisFetcher {

    /** Fetches the freshest available GPS/Galileo broadcast ephemeris file over HTTPS. */
    suspend fun fetchLatest(nowUtc: Instant = Instant.now()): EphemerisFetchResult = withContext(Dispatchers.IO) {
        val datesToTry = listOf(
            nowUtc.atZone(ZoneOffset.UTC).toLocalDate(),
            nowUtc.atZone(ZoneOffset.UTC).toLocalDate().minusDays(1),
        )

        // 1. Primary: IGS BKG Mixed Multi-GNSS RINEX 3 (GPS + Galileo)
        for (date in datesToTry) {
            val year = date.year
            val doy = String.format(Locale.US, "%03d", date.dayOfYear)
            val url = "https://igs.bkg.bund.de/root_ftp/IGS/BRDC/$year/$doy/BRDC00WRD_R_${year}${doy}0000_01D_MN.rnx.gz"
            val parsed = runCatching { downloadGzipText(url) }
                .mapCatching { parseRinex3MixedNav(it) }
                .getOrNull()
            if (!parsed.isNullOrEmpty()) {
                return@withContext EphemerisFetchResult(parsed, "IGS BRDC ($year/$doy GPS+GAL)")
            }
        }

        // 2. Fallback: NOAA CORS S3 RINEX 2.11 GPS Nav
        for (date in datesToTry) {
            val year = date.year
            val yy = String.format(Locale.US, "%02d", year % 100)
            val doy = String.format(Locale.US, "%03d", date.dayOfYear)
            val url = "https://noaa-cors-pds.s3.amazonaws.com/rinex/$year/$doy/brdc${doy}0.${yy}n.gz"
            val parsed = runCatching { downloadGzipText(url) }
                .mapCatching { parseRinex2GpsNav(it) }
                .getOrNull()
            if (!parsed.isNullOrEmpty()) {
                return@withContext EphemerisFetchResult(parsed, "NOAA BRDC ($year/$doy GPS)")
            }
        }

        throw IllegalStateException("Could not download broadcast ephemeris from IGS or NOAA.")
    }

    private fun downloadGzipText(urlString: String): String {
        val conn = (URL(urlString).openConnection() as HttpURLConnection).apply {
            requestMethod = "GET"
            connectTimeout = 10_000
            readTimeout = 20_000
            setRequestProperty("User-Agent", "AndroidNYSNetRover/0.1")
        }
        return try {
            val code = conn.responseCode
            if (code !in 200..299) {
                throw IllegalStateException("HTTP $code from $urlString")
            }
            GZIPInputStream(conn.inputStream).use { gz ->
                BufferedReader(InputStreamReader(gz, Charsets.US_ASCII)).readText()
            }
        } finally {
            conn.disconnect()
        }
    }

    companion object {
        private val GPS_EPOCH_UTC: Instant = Instant.parse("1980-01-06T00:00:00Z")

        /**
         * Parses RINEX 3.x mixed navigation text, extracting GPS (`G`) and Galileo (`E`)
         * 8-line Keplerian broadcast ephemeris blocks and skipping other constellations.
         *
         * Fixed-column RINEX 3 field widths:
         * - Header line: SV ID (`0..3`), epoch (`4..23`), `af0` (`23..42`), `af1` (`42..61`), `af2` (`61..80`).
         * - Orbit lines 1..7: 4-space indent followed by up to four 19-character scientific floats.
         */
        fun parseRinex3MixedNav(text: String): List<BroadcastEphemeris> {
            val lines = text.lineSequence().iterator()
            while (lines.hasNext()) {
                if (lines.next().contains("END OF HEADER")) break
            }

            val results = mutableListOf<BroadcastEphemeris>()
            var bufferedLine: String? = null
            while (bufferedLine != null || lines.hasNext()) {
                val head = bufferedLine ?: lines.next()
                bufferedLine = null
                if (head.length < 23) continue

                val sysChar = head[0]
                val constellation = when (sysChar) {
                    'G' -> Constellation.GPS
                    'E' -> Constellation.GALILEO
                    else -> continue // Skip GLONASS/SBAS/BeiDou/QZSS/IRNSS records
                }
                val svid = head.substring(1, 3).trim().toIntOrNull() ?: continue

                // Collect up to 7 continuation lines (all begin with leading whitespace in RINEX 3)
                val orbitLines = ArrayList<String>(7)
                while (orbitLines.size < 7 && lines.hasNext()) {
                    val next = lines.next()
                    if (next.isNotEmpty() && !next[0].isWhitespace()) {
                        bufferedLine = next
                        break
                    }
                    orbitLines.add(next)
                }
                if (orbitLines.size < 6) continue

                runCatching {
                    val year = head.substring(4, 8).trim().toInt()
                    val month = head.substring(9, 11).trim().toInt()
                    val day = head.substring(12, 14).trim().toInt()
                    val hour = head.substring(15, 17).trim().toInt()
                    val minute = head.substring(18, 20).trim().toInt()
                    val second = head.substring(21, 23).trim().toDouble()

                    val af0 = parseField(head, 23, 42)
                    val af1 = parseField(head, 42, 61)
                    val af2 = parseField(head, 61, 80)

                    val (tocWeek, tocSec) = toGpsWeekAndTow(year, month, day, hour, minute, second)

                    val iode = parseField(orbitLines[0], 4, 23).toInt()
                    val crs = parseField(orbitLines[0], 23, 42)
                    val deltaN = parseField(orbitLines[0], 42, 61)
                    val m0 = parseField(orbitLines[0], 61, 80)

                    val cuc = parseField(orbitLines[1], 4, 23)
                    val e = parseField(orbitLines[1], 23, 42)
                    val cus = parseField(orbitLines[1], 42, 61)
                    val sqrtA = parseField(orbitLines[1], 61, 80)

                    val toe = parseField(orbitLines[2], 4, 23)
                    val cic = parseField(orbitLines[2], 23, 42)
                    val omega0 = parseField(orbitLines[2], 42, 61)
                    val cis = parseField(orbitLines[2], 61, 80)

                    val i0 = parseField(orbitLines[3], 4, 23)
                    val crc = parseField(orbitLines[3], 23, 42)
                    val omega = parseField(orbitLines[3], 42, 61)
                    val omegaDot = parseField(orbitLines[3], 61, 80)

                    val iDot = parseField(orbitLines[4], 4, 23)
                    val dataSourcesOrL2 = parseField(orbitLines[4], 23, 42).toInt()
                    val weekRaw = parseField(orbitLines[4], 42, 61).toInt()

                    val ura = parseField(orbitLines[5], 4, 23).toInt()
                    val healthRaw = parseField(orbitLines[5], 23, 42).toInt()
                    val tgd = parseField(orbitLines[5], 42, 61)
                    val iodc = if (constellation == Constellation.GPS) parseField(orbitLines[5], 61, 80).toInt() else iode

                    // Galileo RINEX 3 data sources bitmask: bit 0 = I/NAV E1-B, bit 1 = F/NAV E5a.
                    // Accept only I/NAV or F/NAV orbits and inspect lower 3 health/DVS bits.
                    val health = if (constellation == Constellation.GALILEO) {
                        val isInav = (dataSourcesOrL2 and 0x01) != 0
                        val isFnav = (dataSourcesOrL2 and 0x02) != 0
                        if (!isInav && !isFnav) 1 else (healthRaw and 0x07)
                    } else {
                        healthRaw
                    }

                    results.add(
                        BroadcastEphemeris(
                            sat = SatelliteKey(constellation, svid),
                            week = if (weekRaw > 0) weekRaw else tocWeek,
                            toe = toe,
                            toc = tocSec,
                            iode = iode,
                            iodc = iodc,
                            health = health,
                            uraIndex = ura,
                            sqrtA = sqrtA,
                            e = e,
                            i0 = i0,
                            omega0 = omega0,
                            omega = omega,
                            m0 = m0,
                            deltaN = deltaN,
                            omegaDot = omegaDot,
                            iDot = iDot,
                            cuc = cuc,
                            cus = cus,
                            crc = crc,
                            crs = crs,
                            cic = cic,
                            cis = cis,
                            af0 = af0,
                            af1 = af1,
                            af2 = af2,
                            tgd = tgd,
                        ),
                    )
                }
            }
            return results
        }

        /**
         * Parses RINEX 2.11 GPS Navigation (`*.YYn`) text, such as NOAA CORS S3 `brdcDDD0.YYn.gz`.
         * Note: RINEX 2.11 uses Fortran `D` exponents (`1.234D-05`) and 3-space orbit indentation.
         */
        fun parseRinex2GpsNav(text: String): List<BroadcastEphemeris> {
            val lines = text.lineSequence().iterator()
            while (lines.hasNext()) {
                if (lines.next().contains("END OF HEADER")) break
            }

            val results = mutableListOf<BroadcastEphemeris>()
            while (lines.hasNext()) {
                val head = lines.next()
                if (head.length < 22 || head.isBlank()) continue
                val svid = head.substring(0, 2).trim().toIntOrNull() ?: continue

                val orbitLines = ArrayList<String>(7)
                while (orbitLines.size < 7 && lines.hasNext()) {
                    orbitLines.add(lines.next())
                }
                if (orbitLines.size < 6) continue

                runCatching {
                    val yy = head.substring(3, 5).trim().toInt()
                    val year = if (yy < 80) 2000 + yy else 1900 + yy
                    val month = head.substring(6, 8).trim().toInt()
                    val day = head.substring(9, 11).trim().toInt()
                    val hour = head.substring(12, 14).trim().toInt()
                    val minute = head.substring(15, 17).trim().toInt()
                    val second = head.substring(17, 22).trim().toDouble()

                    val af0 = parseField(head, 22, 41)
                    val af1 = parseField(head, 41, 60)
                    val af2 = parseField(head, 60, 79)

                    val (tocWeek, tocSec) = toGpsWeekAndTow(year, month, day, hour, minute, second)

                    val iode = parseField(orbitLines[0], 3, 22).toInt()
                    val crs = parseField(orbitLines[0], 22, 41)
                    val deltaN = parseField(orbitLines[0], 41, 60)
                    val m0 = parseField(orbitLines[0], 60, 79)

                    val cuc = parseField(orbitLines[1], 3, 22)
                    val e = parseField(orbitLines[1], 22, 41)
                    val cus = parseField(orbitLines[1], 41, 60)
                    val sqrtA = parseField(orbitLines[1], 60, 79)

                    val toe = parseField(orbitLines[2], 3, 22)
                    val cic = parseField(orbitLines[2], 22, 41)
                    val omega0 = parseField(orbitLines[2], 41, 60)
                    val cis = parseField(orbitLines[2], 60, 79)

                    val i0 = parseField(orbitLines[3], 3, 22)
                    val crc = parseField(orbitLines[3], 22, 41)
                    val omega = parseField(orbitLines[3], 41, 60)
                    val omegaDot = parseField(orbitLines[3], 60, 79)

                    val iDot = parseField(orbitLines[4], 3, 22)
                    val weekRaw = parseField(orbitLines[4], 41, 60).toInt()

                    val ura = parseField(orbitLines[5], 3, 22).toInt()
                    val health = parseField(orbitLines[5], 22, 41).toInt()
                    val tgd = parseField(orbitLines[5], 41, 60)
                    val iodc = parseField(orbitLines[5], 60, 79).toInt()

                    results.add(
                        BroadcastEphemeris(
                            sat = SatelliteKey(Constellation.GPS, svid),
                            week = if (weekRaw > 0) weekRaw else tocWeek,
                            toe = toe,
                            toc = tocSec,
                            iode = iode,
                            iodc = iodc,
                            health = health,
                            uraIndex = ura,
                            sqrtA = sqrtA,
                            e = e,
                            i0 = i0,
                            omega0 = omega0,
                            omega = omega,
                            m0 = m0,
                            deltaN = deltaN,
                            omegaDot = omegaDot,
                            iDot = iDot,
                            cuc = cuc,
                            cus = cus,
                            crc = crc,
                            crs = crs,
                            cic = cic,
                            cis = cis,
                            af0 = af0,
                            af1 = af1,
                            af2 = af2,
                            tgd = tgd,
                        ),
                    )
                }
            }
            return results
        }

        private fun parseField(line: String, start: Int, end: Int): Double {
            if (start >= line.length) return 0.0
            val slice = line.substring(start, minOf(end, line.length)).trim()
            if (slice.isEmpty()) return 0.0
            return slice.replace('D', 'E').replace('d', 'E').toDouble()
        }

        /** Converts a GPS/Galileo calendar epoch (no leap-second shift applied) into `(gpsWeek, towSeconds)`. */
        private fun toGpsWeekAndTow(
            year: Int,
            month: Int,
            day: Int,
            hour: Int,
            minute: Int,
            second: Double,
        ): Pair<Int, Double> {
            val wholeSec = second.toLong()
            val nanos = ((second - wholeSec) * 1e9).toLong()
            val instant = LocalDateTime.of(year, month, day, hour, minute, wholeSec.toInt(), nanos.toInt())
                .toInstant(ZoneOffset.UTC)
            val elapsedSec = Duration.between(GPS_EPOCH_UTC, instant).seconds + (instant.nano * 1e-9)
            val week = (elapsedSec / 604_800.0).toInt()
            val tow = elapsedSec - week * 604_800.0
            return week to tow
        }
    }
}
