package com.example.nysnetrover.ntrip

import com.example.nysnetrover.gnss.BroadcastEphemeris
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.GnssBand
import com.example.nysnetrover.gnss.SatelliteKey
import kotlin.math.PI

/**
 * Decoded RTCM 1005 / 1006 Reference Station Antenna Reference Point (ARP) in ECEF meters.
 * For NYSNet RTN (`rtn.dot.ny.gov`), these coordinates are published in **NAD 83(2011) epoch 2010.00**.
 */
data class BaseStationPosition(
    val stationId: Int,
    val ecefX: Double,
    val ecefY: Double,
    val ecefZ: Double,
    val antennaHeightM: Double = 0.0,
    val receivedAtMs: Long = 0L,
)

/**
 * Single `(Satellite, Band)` base-station observation decoded from an RTCM3 MSM4/5/6/7 message.
 * Both [pseudorangeM] and [carrierPhaseCycles] follow the positive-with-range convention.
 */
data class BaseSignalObservation(
    val sat: SatelliteKey,
    val band: GnssBand,
    val signalId: Int,
    val pseudorangeM: Double,
    val carrierPhaseCycles: Double?,
    val lockTimeIndicator: Int,
    val halfCycleAmbiguity: Boolean,
    val cn0DbHz: Double,
    val dopplerMps: Double? = null,
)

/** One constellation's MSM observation epoch from a reference/VRS station. */
data class BaseEpochObservations(
    val stationId: Int,
    val constellation: Constellation,
    val towSeconds: Double,
    val multipleMessageFollows: Boolean,
    val receivedAtMs: Long,
    val observations: List<BaseSignalObservation>,
)

/** Typed result returned by [Rtcm3Decoder.decode]. */
sealed interface DecodedRtcmMessage {
    data class StationArp(val position: BaseStationPosition) : DecodedRtcmMessage
    data class MsmEpoch(val epoch: BaseEpochObservations) : DecodedRtcmMessage
    data class Ephemeris(val ephemeris: BroadcastEphemeris) : DecodedRtcmMessage
    data class Unhandled(val messageType: Int) : DecodedRtcmMessage
}

/**
 * MSB-first bit-stream reader for RTCM 3.3 binary payloads (supports unsigned & two's-complement
 * signed fields up to 56 bits wide, covering 38-bit ECEF ARP coordinates and 32-bit ephemeris fields).
 */
class RtcmBitReader(private val data: ByteArray) {
    var bitPos: Int = 0
        private set

    val totalBits: Int
        get() = data.size * 8

    val remainingBits: Int
        get() = totalBits - bitPos

    fun readU(count: Int): Long {
        require(count in 0..56) { "Unsupported unsigned bit count: $count" }
        require(bitPos + count <= totalBits) {
            "RTCM bit underflow: need $count bits at $bitPos of $totalBits"
        }
        var value = 0L
        var remaining = count
        while (remaining > 0) {
            val byteIdx = bitPos ushr 3
            val bitOffset = bitPos and 7
            val take = minOf(remaining, 8 - bitOffset)
            val shift = 8 - bitOffset - take
            val mask = (1 shl take) - 1
            val chunk = (data[byteIdx].toInt() ushr shift) and mask
            value = (value shl take) or chunk.toLong()
            bitPos += take
            remaining -= take
        }
        return value
    }

    fun readS(count: Int): Long {
        require(count in 1..56) { "Unsupported signed bit count: $count" }
        val raw = readU(count)
        val signBit = 1L shl (count - 1)
        return if ((raw and signBit) != 0L) raw - (1L shl count) else raw
    }

    fun skip(count: Int) {
        require(bitPos + count <= totalBits) {
            "RTCM skip underflow: need $count bits at $bitPos of $totalBits"
        }
        bitPos += count
    }
}

/**
 * Pure-Kotlin RTCM 3.3 binary message decoder supporting:
 * - **1005 / 1006**: Stationary RTK Reference Station ARP (`0.1 mm` resolution ECEF X/Y/Z + antenna height).
 * - **1074–1077**: GPS MSM4 / MSM5 / MSM6 / MSM7 observations.
 * - **1094–1097**: Galileo MSM4 / MSM5 / MSM6 / MSM7 observations.
 * - **1019**: GPS Broadcast Ephemeris (488-bit Keplerian elements).
 *
 * Unsupported or malformed frames return [DecodedRtcmMessage.Unhandled] rather than throwing so
 * the NTRIP receive loop never disconnects on unknown auxiliary RTCM messages (e.g. 1033, 1230, GLONASS).
 */
object Rtcm3Decoder {
    private const val SPEED_OF_LIGHT = 299_792_458.0
    private const val LIGHT_MS = SPEED_OF_LIGHT * 1e-3 // 299,792.458 m per millisecond
    private const val POW2_MINUS_10 = 1.0 / 1024.0
    private const val POW2_MINUS_24 = 1.0 / 16_777_216.0
    private const val POW2_MINUS_29 = 1.0 / 536_870_912.0
    private const val POW2_MINUS_31 = 1.0 / 2_147_483_648.0

    /** Decodes a CRC-validated [RtcmFrameHeader] into a strongly typed [DecodedRtcmMessage]. */
    fun decode(frame: RtcmFrameHeader): DecodedRtcmMessage {
        if (frame.payload.size < 2) return DecodedRtcmMessage.Unhandled(frame.messageType)
        return runCatching {
            when (frame.messageType) {
                1005 -> DecodedRtcmMessage.StationArp(decode1005Or1006(frame.payload, hasHeight = false, frame.receivedAtMs))
                1006 -> DecodedRtcmMessage.StationArp(decode1005Or1006(frame.payload, hasHeight = true, frame.receivedAtMs))
                1074 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GPS, msmLevel = 4, frame.receivedAtMs))
                1075 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GPS, msmLevel = 5, frame.receivedAtMs))
                1076 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GPS, msmLevel = 6, frame.receivedAtMs))
                1077 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GPS, msmLevel = 7, frame.receivedAtMs))
                1094 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GALILEO, msmLevel = 4, frame.receivedAtMs))
                1095 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GALILEO, msmLevel = 5, frame.receivedAtMs))
                1096 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GALILEO, msmLevel = 6, frame.receivedAtMs))
                1097 -> DecodedRtcmMessage.MsmEpoch(decodeMsm(frame.payload, Constellation.GALILEO, msmLevel = 7, frame.receivedAtMs))
                1019 -> DecodedRtcmMessage.Ephemeris(decode1019GpsEphemeris(frame.payload))
                else -> DecodedRtcmMessage.Unhandled(frame.messageType)
            }
        }.getOrElse {
            DecodedRtcmMessage.Unhandled(frame.messageType)
        }
    }

    /** Decodes RTCM 1005 (152 bits) or 1006 (168 bits) Stationary RTK Reference Station ARP. */
    private fun decode1005Or1006(
        payload: ByteArray,
        hasHeight: Boolean,
        receivedAtMs: Long,
    ): BaseStationPosition {
        val r = RtcmBitReader(payload)
        r.skip(12) // DF002 message number
        val stationId = r.readU(12).toInt()
        r.skip(6) // DF021 ITRF realization year
        r.skip(4) // DF022..DF141 constellation & ref-station indicators
        val x = r.readS(38) * 0.0001
        r.skip(2) // DF142 single receiver osc + DF001 reserved
        val y = r.readS(38) * 0.0001
        r.skip(2) // DF364 quarter-cycle indicator
        val z = r.readS(38) * 0.0001
        val antHeight = if (hasHeight && r.remainingBits >= 16) r.readU(16) * 0.0001 else 0.0
        return BaseStationPosition(
            stationId = stationId,
            ecefX = x,
            ecefY = y,
            ecefZ = z,
            antennaHeightM = antHeight,
            receivedAtMs = receivedAtMs,
        )
    }

    /**
     * Decodes RTCM 3.3 MSM4, MSM5, MSM6, or MSM7 observation blocks:
     * 1. Fixed 169-bit MSM header + `nSat * nSig` cell mask (DF394/DF395/DF396).
     * 2. Satellite-level rough ranges (DF397 integer ms + DF398 mod-1ms, plus DF399 rate for MSM5/7).
     * 3. Cell-level fine pseudoranges (DF400/405), fine phase-ranges (DF401/406), lock time
     *    (DF402/407), half-cycle flag (DF420), CNR (DF403/408), and fine Doppler (DF404 for MSM5/7).
     */
    private fun decodeMsm(
        payload: ByteArray,
        constellation: Constellation,
        msmLevel: Int,
        receivedAtMs: Long,
    ): BaseEpochObservations {
        val r = RtcmBitReader(payload)
        r.skip(12) // DF002 message number
        val stationId = r.readU(12).toInt()
        val epochMs = r.readU(30) // GPS or Galileo epoch ms of week
        val towSeconds = epochMs / 1000.0
        val multipleMessage = r.readU(1) == 1L
        r.skip(3) // DF409 IODS
        r.skip(7) // Reserved
        r.skip(2) // DF411 clock steering
        r.skip(2) // DF412 external clock
        r.skip(1) // DF417 divergence-free smoothing
        r.skip(3) // DF418 smoothing interval

        // DF394: 64-bit satellite mask (MSB = sat 1)
        val satIds = mutableListOf<Int>()
        for (sat in 1..64) {
            if (r.readU(1) == 1L) satIds.add(sat)
        }

        // DF395: 32-bit signal mask (MSB = sig 1)
        val sigIds = mutableListOf<Int>()
        for (sig in 1..32) {
            if (r.readU(1) == 1L) sigIds.add(sig)
        }

        val nSat = satIds.size
        val nSig = sigIds.size

        // DF396: nSat x nSig row-major cell mask
        val cells = mutableListOf<Pair<Int, Int>>()
        for (si in 0 until nSat) {
            for (gi in 0 until nSig) {
                if (r.readU(1) == 1L) {
                    cells.add(si to gi)
                }
            }
        }
        val nCell = cells.size

        val hasExtSatAndRate = msmLevel == 5 || msmLevel == 7
        val isHighRes = msmLevel == 6 || msmLevel == 7

        // Satellite data arrays
        val roughRangeIntMs = IntArray(nSat) { r.readU(8).toInt() }
        if (hasExtSatAndRate) {
            r.skip(4 * nSat) // Extended satellite info (4 bits per sat)
        }
        val roughRangeMod = IntArray(nSat) { r.readU(10).toInt() }
        val roughPhaseRate = if (hasExtSatAndRate) {
            IntArray(nSat) { r.readS(14).toInt() }
        } else {
            null
        }

        // Signal data arrays
        val finePr = LongArray(nCell) { if (isHighRes) r.readS(20) else r.readS(15) }
        val fineCp = LongArray(nCell) { if (isHighRes) r.readS(24) else r.readS(22) }
        val lockTime = IntArray(nCell) { if (isHighRes) r.readU(10).toInt() else r.readU(4).toInt() }
        val halfCycle = BooleanArray(nCell) { r.readU(1) == 1L }
        val cnr = DoubleArray(nCell) {
            if (isHighRes) r.readU(10) * 0.0625 else r.readU(6).toDouble()
        }
        val fineRate = if (hasExtSatAndRate) {
            IntArray(nCell) { r.readS(15).toInt() }
        } else {
            null
        }

        val invalidFinePr = if (isHighRes) -524_288L else -16_384L
        val invalidFineCp = if (isHighRes) -8_388_608L else -2_097_152L
        val prScale = if (isHighRes) POW2_MINUS_29 else POW2_MINUS_24
        val cpScale = if (isHighRes) POW2_MINUS_31 else POW2_MINUS_29

        val observations = ArrayList<BaseSignalObservation>(nCell)
        for (c in 0 until nCell) {
            val (satIdx, sigIdx) = cells[c]
            val svid = satIds[satIdx]
            val sigId = sigIds[sigIdx]
            val band = mapSignalToBand(constellation, sigId) ?: continue

            val intMs = roughRangeIntMs[satIdx]
            if (intMs == 255) continue // 0xFF sentinel = invalid rough range
            if (finePr[c] == invalidFinePr) continue

            val roughMs = intMs.toDouble() + (roughRangeMod[satIdx] * POW2_MINUS_10)
            val prMeters = (roughMs + finePr[c] * prScale) * LIGHT_MS

            val cpCycles = if (fineCp[c] != invalidFineCp) {
                val cpMeters = (roughMs + fineCp[c] * cpScale) * LIGHT_MS
                cpMeters / band.wavelengthM
            } else {
                null
            }

            val dopplerMps = if (roughPhaseRate != null && fineRate != null) {
                val rr = roughPhaseRate[satIdx]
                val fr = fineRate[c]
                if (rr != -8192 && fr != -16384) rr.toDouble() + fr * 0.0001 else null
            } else {
                null
            }

            observations.add(
                BaseSignalObservation(
                    sat = SatelliteKey(constellation, svid),
                    band = band,
                    signalId = sigId,
                    pseudorangeM = prMeters,
                    carrierPhaseCycles = cpCycles,
                    lockTimeIndicator = lockTime[c],
                    halfCycleAmbiguity = halfCycle[c],
                    cn0DbHz = cnr[c],
                    dopplerMps = dopplerMps,
                ),
            )
        }

        return BaseEpochObservations(
            stationId = stationId,
            constellation = constellation,
            towSeconds = towSeconds,
            multipleMessageFollows = multipleMessage,
            receivedAtMs = receivedAtMs,
            observations = observations,
        )
    }

    /**
     * Maps RTCM 3.3 MSM Signal IDs (Tables 3.5-91 & 3.5-99) to Pixel 9's supported L1/E1 & L5/E5a
     * bands; returns `null` for L2/E5b/E6 signals not tracked by Pixel 9 hardware.
     */
    fun mapSignalToBand(constellation: Constellation, signalId: Int): GnssBand? = when (constellation) {
        Constellation.GPS -> when (signalId) {
            2, 3, 4 -> GnssBand.L1_E1 // 1C, 1P, 1W (1575.42 MHz)
            22, 23, 24 -> GnssBand.L5_E5A // 5I, 5Q, 5X (1176.45 MHz)
            else -> null
        }
        Constellation.GALILEO -> when (signalId) {
            2, 3, 4, 5, 6 -> GnssBand.L1_E1 // 1C, 1A, 1B, 1X, 1Z (1575.42 MHz)
            22, 23, 24 -> GnssBand.L5_E5A // 5I, 5Q, 5X (1176.45 MHz)
            else -> null
        }
    }

    /** Decodes RTCM 1019 (GPS Broadcast Ephemeris, 488 bits) into [BroadcastEphemeris]. */
    private fun decode1019GpsEphemeris(payload: ByteArray): BroadcastEphemeris {
        val r = RtcmBitReader(payload)
        r.skip(12) // msgType = 1019
        val svid = r.readU(6).toInt()
        val week10 = r.readU(10).toInt()
        val ura = r.readU(4).toInt()
        r.skip(2) // code on L2
        val iDot = r.readS(14) * Math.scalb(1.0, -43) * PI
        val iode = r.readU(8).toInt()
        val toc = r.readU(16) * 16.0
        val af2 = r.readS(8) * Math.scalb(1.0, -55)
        val af1 = r.readS(16) * Math.scalb(1.0, -43)
        val af0 = r.readS(22) * Math.scalb(1.0, -31)
        val iodc = r.readU(10).toInt()
        val crs = r.readS(16) * Math.scalb(1.0, -5)
        val deltaN = r.readS(16) * Math.scalb(1.0, -43) * PI
        val m0 = r.readS(32) * Math.scalb(1.0, -31) * PI
        val cuc = r.readS(16) * Math.scalb(1.0, -29)
        val e = r.readU(32) * Math.scalb(1.0, -33)
        val cus = r.readS(16) * Math.scalb(1.0, -29)
        val sqrtA = r.readU(32) * Math.scalb(1.0, -19)
        val toe = r.readU(16) * 16.0
        val cic = r.readS(16) * Math.scalb(1.0, -29)
        val omega0 = r.readS(32) * Math.scalb(1.0, -31) * PI
        val cis = r.readS(16) * Math.scalb(1.0, -29)
        val i0 = r.readS(32) * Math.scalb(1.0, -31) * PI
        val crc = r.readS(16) * Math.scalb(1.0, -5)
        val omega = r.readS(32) * Math.scalb(1.0, -31) * PI
        val omegaDot = r.readS(24) * Math.scalb(1.0, -43) * PI
        val tgd = r.readS(8) * Math.scalb(1.0, -31)
        val health = r.readU(6).toInt()

        // Expand 10-bit GPS week to full week (2019..2038 rollover epoch = 2048)
        val fullWeek = 2048 + week10
        return BroadcastEphemeris(
            sat = SatelliteKey(Constellation.GPS, svid),
            week = fullWeek,
            toe = toe,
            toc = toc,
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
        )
    }
}
