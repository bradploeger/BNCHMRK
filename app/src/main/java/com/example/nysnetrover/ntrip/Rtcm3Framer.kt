package com.example.nysnetrover.ntrip

/**
 * Validated RTCM 3.x frame extracted from a raw TCP byte stream.
 *
 * Wire format: `[0xD3 (1B)] [6 zero bits + 10-bit payload length (2B)] [payload (len B)] [CRC-24Q (3B)]`.
 * Only frames whose CRC-24Q matches are emitted.
 */
data class RtcmFrameHeader(
    val messageType: Int,
    val payloadLengthBytes: Int,
    val receivedAtMs: Long,
    val payload: ByteArray = ByteArray(0),
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is RtcmFrameHeader) return false
        return messageType == other.messageType &&
            payloadLengthBytes == other.payloadLengthBytes &&
            receivedAtMs == other.receivedAtMs &&
            payload.contentEquals(other.payload)
    }

    override fun hashCode(): Int {
        var result = messageType
        result = 31 * result + payloadLengthBytes
        result = 31 * result + receivedAtMs.hashCode()
        result = 31 * result + payload.contentHashCode()
        return result
    }
}

/**
 * Streaming RTCM 3.x frame scanner with strict **CRC-24Q** verification (Qualcomm polynomial
 * `0x1864CFB`, initial value `0x000000`).
 *
 * Handles arbitrary TCP chunk boundaries, skips non-RTCM bytes or false `0xD3` occurrences inside
 * corrupted payloads, and caps residual buffer size to avoid unbounded memory growth.
 */
class Rtcm3Framer {
    private var buffer = ByteArray(0)

    /** Count of candidate `0xD3` frames rejected due to CRC-24Q mismatch. */
    var crcFailureCount: Long = 0L
        private set

    /** Appends [chunk] to the internal stream buffer and returns all complete, CRC-valid frames. */
    fun feed(chunk: ByteArray, receivedAtMs: Long): List<RtcmFrameHeader> {
        if (chunk.isEmpty()) return emptyList()
        buffer += chunk
        val frames = mutableListOf<RtcmFrameHeader>()
        var idx = 0

        while (idx + 6 <= buffer.size) {
            if ((buffer[idx].toInt() and 0xFF) != 0xD3) {
                idx++
                continue
            }
            // Top 6 reserved bits of byte 1 are always 0 in valid RTCM 3.x frames
            if ((buffer[idx + 1].toInt() and 0xFC) != 0) {
                idx++
                continue
            }

            val length = ((buffer[idx + 1].toInt() and 0x03) shl 8) or
                (buffer[idx + 2].toInt() and 0xFF)
            val totalFrameSize = 3 + length + 3 // 3B header + payload + 3B CRC-24Q

            if (idx + totalFrameSize > buffer.size) break

            val expectedCrc = ((buffer[idx + 3 + length].toInt() and 0xFF) shl 16) or
                ((buffer[idx + 4 + length].toInt() and 0xFF) shl 8) or
                (buffer[idx + 5 + length].toInt() and 0xFF)
            val computedCrc = crc24q(buffer, idx, 3 + length)

            if (computedCrc != expectedCrc) {
                crcFailureCount++
                idx++
                continue
            }

            if (length >= 2) {
                val payload = buffer.copyOfRange(idx + 3, idx + 3 + length)
                val msgType = ((payload[0].toInt() and 0xFF) shl 4) or
                    ((payload[1].toInt() and 0xF0) shr 4)
                frames.add(RtcmFrameHeader(msgType, length, receivedAtMs, payload))
            }
            idx += totalFrameSize
        }

        // Prevent unbounded buffer growth if stream contains non-RTCM garbage
        buffer = when {
            idx < buffer.size -> {
                val rem = buffer.copyOfRange(idx, buffer.size)
                if (rem.size > 16_384) rem.copyOfRange(rem.size - 4_096, rem.size) else rem
            }
            else -> ByteArray(0)
        }
        return frames
    }

    companion object {
        private val CRC24Q_TABLE = IntArray(256).apply {
            for (i in 0 until 256) {
                var crc = i shl 16
                repeat(8) {
                    crc = crc shl 1
                    if ((crc and 0x1000000) != 0) {
                        crc = crc xor 0x1864CFB
                    }
                }
                this[i] = crc and 0xFFFFFF
            }
        }

        /** Computes 24-bit RTCM3 CRC-24Q checksum over `data[offset ..< offset + length]`. */
        fun crc24q(data: ByteArray, offset: Int = 0, length: Int = data.size - offset): Int {
            var crc = 0
            for (i in offset until (offset + length)) {
                val idx = ((crc ushr 16) xor (data[i].toInt() and 0xFF)) and 0xFF
                crc = ((crc shl 8) xor CRC24Q_TABLE[idx]) and 0xFFFFFF
            }
            return crc
        }

        /** Wraps a raw RTCM3 payload in a valid `0xD3` header + CRC-24Q trailer (used in unit tests). */
        fun wrapFrame(payload: ByteArray): ByteArray {
            val len = payload.size
            require(len in 0..1023) { "RTCM3 payload length must be 0..1023" }
            val out = ByteArray(3 + len + 3)
            out[0] = 0xD3.toByte()
            out[1] = ((len shr 8) and 0x03).toByte()
            out[2] = (len and 0xFF).toByte()
            payload.copyInto(out, destinationOffset = 3)
            val crc = crc24q(out, 0, 3 + len)
            out[3 + len] = ((crc ushr 16) and 0xFF).toByte()
            out[4 + len] = ((crc ushr 8) and 0xFF).toByte()
            out[5 + len] = (crc and 0xFF).toByte()
            return out
        }
    }
}
