package com.example.nysnetrover.ntrip

import android.location.Location
import android.util.Base64
import com.example.nysnetrover.data.NtripConfig
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.withContext
import java.io.BufferedInputStream
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.time.Instant
import java.time.ZoneOffset
import java.time.format.DateTimeFormatter
import java.util.Locale
import kotlin.coroutines.coroutineContext

/** Live NTRIP transport telemetry exposed to the UI. */
data class NtripStatus(
    val state: String = "Disconnected",
    val bytesReceived: Long = 0L,
    val lastDataReceivedMs: Long? = null,
    val messageTypeCounts: Map<Int, Int> = emptyMap(),
    val crcFailures: Long = 0L,
    val lastError: String? = null,
)

/**
 * Lightweight NTRIP v1/HTTP 1.1 TCP client tailored for NYSNet (`rtn.dot.ny.gov`).
 *
 * Responsibilities:
 * - Authenticates via HTTP Basic Auth (`username:password` Base64-encoded; never logged).
 * - Periodically transmits live-UTC NMEA `$GPGGA` sentences every 5 s when `config.sendGga` is
 *   enabled, allowing NYSNet VRS (`net_msm_vrs`) to synthesize a virtual reference station at the
 *   rover's approximate location.
 * - Feeds incoming bytes through [Rtcm3Framer] (CRC-24Q validated) and invokes [onRtcmFrame] for
 *   each valid frame.
 * - Automatically reconnects with linear backoff (3 s .. 30 s) until coroutine cancellation.
 */
class NtripClient(
    private val ggaProvider: () -> Location?,
    private val onRtcmFrame: (RtcmFrameHeader) -> Unit,
) {
    private val _status = MutableStateFlow(NtripStatus())
    val status: StateFlow<NtripStatus> = _status.asStateFlow()

    private val framer = Rtcm3Framer()

    /** Connects to the configured NTRIP mountpoint and streams RTCM3 frames until cancelled. */
    suspend fun run(config: NtripConfig) = withContext(Dispatchers.IO) {
        if (config.port <= 0 || config.mountpoint.isBlank()) {
            _status.value = NtripStatus(
                state = "Config incomplete",
                lastError = "Set port and mountpoint from NYSNet portal before connecting.",
            )
            return@withContext
        }

        var attempt = 0
        while (coroutineContext.isActive) {
            attempt++
            _status.value = _status.value.copy(state = "Connecting (attempt $attempt)...", lastError = null)
            var socket: Socket? = null
            try {
                socket = Socket()
                socket.connect(InetSocketAddress(config.host, config.port), 10_000)
                socket.soTimeout = 15_000

                val out = socket.getOutputStream()
                val authRaw = "${config.username}:${config.password}".toByteArray(Charsets.UTF_8)
                val authB64 = Base64.encodeToString(authRaw, Base64.NO_WRAP)

                val request = buildString {
                    append("GET /${config.mountpoint} HTTP/1.1\r\n")
                    append("Host: ${config.host}:${config.port}\r\n")
                    append("User-Agent: NTRIP AndroidNYSNetMVP/0.2\r\n")
                    append("Authorization: Basic $authB64\r\n")
                    append("Connection: close\r\n\r\n")
                }
                out.write(request.toByteArray(Charsets.US_ASCII))
                out.flush()

                val input = BufferedInputStream(socket.getInputStream())
                val headerLine = readLineAscii(input)
                if (!headerLine.contains("200 OK") && !headerLine.contains("ICY 200 OK")) {
                    throw IllegalStateException("Caster rejected request: $headerLine")
                }

                // Consume remaining HTTP response headers before reading binary RTCM3 stream
                while (true) {
                    val line = readLineAscii(input)
                    if (line.isBlank()) break
                }

                _status.value = _status.value.copy(state = "Connected (${config.mountpoint})")
                attempt = 0

                if (config.sendGga) sendGgaIfAvailable(out)
                var lastGgaSentMs = System.currentTimeMillis()
                val readBuf = ByteArray(2048)

                while (coroutineContext.isActive) {
                    val now = System.currentTimeMillis()
                    if (config.sendGga && now - lastGgaSentMs > 5_000) {
                        sendGgaIfAvailable(out)
                        lastGgaSentMs = now
                    }

                    val n = input.read(readBuf)
                    if (n == -1) throw IllegalStateException("Stream closed by caster")

                    val chunk = readBuf.copyOfRange(0, n)
                    val frames = framer.feed(chunk, now)
                    val counts = _status.value.messageTypeCounts.toMutableMap()
                    frames.forEach { frame ->
                        counts[frame.messageType] = (counts[frame.messageType] ?: 0) + 1
                        onRtcmFrame(frame)
                    }

                    _status.value = _status.value.copy(
                        bytesReceived = _status.value.bytesReceived + n,
                        lastDataReceivedMs = now,
                        messageTypeCounts = counts,
                        crcFailures = framer.crcFailureCount,
                    )
                }
            } catch (e: Exception) {
                if (!coroutineContext.isActive) break
                _status.value = _status.value.copy(
                    state = "Reconnecting...",
                    lastError = e.message,
                )
                delay(minOf(30_000L, attempt * 3_000L))
            } finally {
                runCatching { socket?.close() }
            }
        }
        _status.value = _status.value.copy(state = "Disconnected")
    }

    private fun readLineAscii(input: BufferedInputStream): String {
        val sb = StringBuilder()
        while (true) {
            val b = input.read()
            if (b == -1 || b == '\n'.code) break
            if (b != '\r'.code) sb.append(b.toChar())
        }
        return sb.toString()
    }

    private fun sendGgaIfAvailable(out: OutputStream) {
        val loc = ggaProvider() ?: return
        val sentence = formatNmeaGga(loc)
        out.write((sentence + "\r\n").toByteArray(Charsets.US_ASCII))
        out.flush()
    }

    /** Formats a valid NMEA-0183 `$GPGGA` sentence with live UTC time and XOR checksum. */
    private fun formatNmeaGga(loc: Location): String {
        val utcTime = UTC_GGA_FORMAT.format(Instant.now().atZone(ZoneOffset.UTC))
        val latAbs = kotlin.math.abs(loc.latitude)
        val latDeg = latAbs.toInt()
        val latMin = (latAbs - latDeg) * 60.0
        val latHem = if (loc.latitude >= 0) "N" else "S"

        val lonAbs = kotlin.math.abs(loc.longitude)
        val lonDeg = lonAbs.toInt()
        val lonMin = (lonAbs - lonDeg) * 60.0
        val lonHem = if (loc.longitude >= 0) "E" else "W"

        val body = String.format(
            Locale.US,
            "GPGGA,%s,%02d%07.4f,%s,%03d%07.4f,%s,1,08,1.0,%.2f,M,0.0,M,,",
            utcTime,
            latDeg,
            latMin,
            latHem,
            lonDeg,
            lonMin,
            lonHem,
            loc.altitude,
        )
        val checksum = body.fold(0) { acc, c -> acc xor c.code }
        return String.format(Locale.US, "$%s*%02X", body, checksum)
    }

    companion object {
        private val UTC_GGA_FORMAT: DateTimeFormatter = DateTimeFormatter.ofPattern("HHmmss.00", Locale.US)
    }
}
