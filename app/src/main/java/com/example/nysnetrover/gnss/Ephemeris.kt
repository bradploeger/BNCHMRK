package com.example.nysnetrover.gnss

import java.util.concurrent.ConcurrentHashMap
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/** Exact SI speed of light in vacuum (m/s). */
const val SPEED_OF_LIGHT_MPS = 299_792_458.0

/** GNSS constellations supported by the pure-Kotlin Float-RTK solver (both share GPS-compatible TOW). */
enum class Constellation(val prefix: Char) {
    GPS('G'),
    GALILEO('E'),
}

/**
 * Dual-frequency signal bands tracked by Pixel 9 and NYSNet MSM4/5 streams.
 * GPS L1 & Galileo E1 share 1575.42 MHz; GPS L5 & Galileo E5a share 1176.45 MHz.
 */
enum class GnssBand(val freqHz: Double, val label: String) {
    L1_E1(1_575_420_000.0, "L1/E1"),
    L5_E5A(1_176_450_000.0, "L5/E5a");

    /** Carrier wavelength in meters (`c / f`). */
    val wavelengthM: Double
        get() = SPEED_OF_LIGHT_MPS / freqHz

    companion object {
        /** Classifies Android's `GnssMeasurement.carrierFrequencyHz` into [L1_E1] or [L5_E5A]. */
        fun fromCarrierFrequencyHz(freqHz: Double): GnssBand? = when {
            abs(freqHz - L1_E1.freqHz) < 10_000_000.0 -> L1_E1
            abs(freqHz - L5_E5A.freqHz) < 10_000_000.0 -> L5_E5A
            else -> null
        }
    }
}

/** Unique identifier for a satellite (`G01`..`G32`, `E01`..`E36`). */
data class SatelliteKey(
    val constellation: Constellation,
    val svid: Int,
) {
    val label: String
        get() = "${constellation.prefix}${svid.toString().padStart(2, '0')}"
}

/** Computed satellite ECEF coordinates (meters) and relativistic clock offset (seconds). */
data class SatelliteState(
    val ecefX: Double,
    val ecefY: Double,
    val ecefZ: Double,
    val clockBiasSec: Double,
)

/**
 * Broadcast Keplerian ephemeris for GPS or Galileo satellites (IS-GPS-200 / Galileo OS-SIS-ICD).
 *
 * All angular elements (`i0`, `omega0`, `omega`, `m0`, `deltaN`, `omegaDot`, `iDot`) are stored
 * in **radians** (and rad/s); `toe` and `toc` are seconds of GPS/Galileo week (`0..604800`).
 */
data class BroadcastEphemeris(
    val sat: SatelliteKey,
    val week: Int,
    val toe: Double,
    val toc: Double,
    val iode: Int,
    val iodc: Int,
    val health: Int,
    val uraIndex: Int,
    val sqrtA: Double,
    val e: Double,
    val i0: Double,
    val omega0: Double,
    val omega: Double,
    val m0: Double,
    val deltaN: Double,
    val omegaDot: Double,
    val iDot: Double,
    val cuc: Double,
    val cus: Double,
    val crc: Double,
    val crs: Double,
    val cic: Double,
    val cis: Double,
    val af0: Double,
    val af1: Double,
    val af2: Double,
    val tgd: Double,
) {
    val isHealthy: Boolean
        get() = health == 0

    /**
     * Evaluates the satellite ECEF position at signal transmission epoch [txTowSeconds], rotated
     * into the reception-epoch ECEF frame via Sagnac Earth rotation over [flightTimeSec].
     *
     * Also returns the polynomial + relativistic satellite clock bias (`af0 + af1*dt + af2*dt^2 + dtr`)
     * so rover-vs-base fractional time offsets cancel satellite clock drift accurately.
     */
    fun computeSatelliteState(txTowSeconds: Double, flightTimeSec: Double = 0.075): SatelliteState {
        val mu = if (sat.constellation == Constellation.GALILEO) MU_GALILEO else MU_GPS
        val a = sqrtA * sqrtA
        val n0 = sqrt(mu / (a * a * a))
        val tk = wrapHalfWeek(txTowSeconds - toe)
        val n = n0 + deltaN
        val mk = m0 + n * tk

        // Solve Kepler's equation E - e*sin(E) = M via Newton-Raphson (converges < 1e-13 rad)
        var ek = mk
        repeat(8) {
            val f = ek - e * sin(ek) - mk
            val fp = 1.0 - e * cos(ek)
            ek -= f / fp
        }

        val sinE = sin(ek)
        val cosE = cos(ek)
        val vk = atan2(sqrt(1.0 - e * e) * sinE, cosE - e)
        val phiK = vk + omega

        val sin2Phi = sin(2.0 * phiK)
        val cos2Phi = cos(2.0 * phiK)

        // Second-harmonic orbital perturbations
        val uk = phiK + cus * sin2Phi + cuc * cos2Phi
        val rk = a * (1.0 - e * cosE) + crs * sin2Phi + crc * cos2Phi
        val ik = i0 + iDot * tk + cis * sin2Phi + cic * cos2Phi

        val xOrb = rk * cos(uk)
        val yOrb = rk * sin(uk)

        // Rotate ascending node for Earth rotation during both tk and signal flight time (Sagnac)
        val omegaK = omega0 + (omegaDot - OMEGA_EARTH) * tk - OMEGA_EARTH * toe - OMEGA_EARTH * flightTimeSec
        val cosOmega = cos(omegaK)
        val sinOmega = sin(omegaK)
        val cosI = cos(ik)
        val sinI = sin(ik)

        val x = xOrb * cosOmega - yOrb * cosI * sinOmega
        val y = xOrb * sinOmega + yOrb * cosI * cosOmega
        val z = yOrb * sinI

        val dtClock = wrapHalfWeek(txTowSeconds - toc)
        val relativisticSec = F_RELATIVISTIC * e * sqrtA * sinE
        val clockBiasSec = af0 + af1 * dtClock + af2 * dtClock * dtClock + relativisticSec

        return SatelliteState(x, y, z, clockBiasSec)
    }

    companion object {
        private const val MU_GPS = 3.986005e14
        private const val MU_GALILEO = 3.986004418e14
        private const val OMEGA_EARTH = 7.2921151467e-5
        private const val F_RELATIVISTIC = -4.442807633e-10
        private const val HALF_WEEK_SEC = 302_400.0
        private const val FULL_WEEK_SEC = 604_800.0

        /** Wraps a GPS/Galileo time difference into `[-302400, +302400]` seconds across week rollovers. */
        fun wrapHalfWeek(dtSec: Double): Double {
            var dt = dtSec
            while (dt > HALF_WEEK_SEC) dt -= FULL_WEEK_SEC
            while (dt < -HALF_WEEK_SEC) dt += FULL_WEEK_SEC
            return dt
        }
    }
}

/**
 * Thread-safe broadcast ephemeris repository populated concurrently by:
 * - [com.example.nysnetrover.data.BroadcastEphemerisFetcher] (IGS RINEX 3 / NOAA RINEX 2.11),
 * - [com.example.nysnetrover.ntrip.Rtcm3Decoder] (RTCM 1019 if broadcast by the caster), and
 * - [GpsL1CaNavAssembler] (on-device Android `GnssNavigationMessage` subframes).
 */
class EphemerisStore {
    private val map = ConcurrentHashMap<SatelliteKey, MutableList<BroadcastEphemeris>>()

    /** Inserts a healthy ephemeris record, replacing duplicates with the same `(iode, toe)`. */
    fun put(eph: BroadcastEphemeris) {
        if (!eph.isHealthy) return
        val list = map.computeIfAbsent(eph.sat) { mutableListOf() }
        synchronized(list) {
            list.removeAll { it.iode == eph.iode && abs(it.toe - eph.toe) < 60.0 }
            list.add(eph)
            if (list.size > 16) {
                list.sortByDescending { it.week * 604_800.0 + it.toe }
                while (list.size > 16) list.removeAt(list.lastIndex)
            }
        }
    }

    fun putAll(ephemerides: Iterable<BroadcastEphemeris>) {
        ephemerides.forEach { put(it) }
    }

    /** Returns the healthy ephemeris closest in time to [gpsTowSeconds] within [maxAgeSec] (default 4 h). */
    fun getBest(sat: SatelliteKey, gpsTowSeconds: Double, maxAgeSec: Double = 14_400.0): BroadcastEphemeris? {
        val list = map[sat] ?: return null
        synchronized(list) {
            return list
                .filter { it.isHealthy }
                .minByOrNull { abs(BroadcastEphemeris.wrapHalfWeek(gpsTowSeconds - it.toe)) }
                ?.takeIf { abs(BroadcastEphemeris.wrapHalfWeek(gpsTowSeconds - it.toe)) <= maxAgeSec }
        }
    }

    /** Counts distinct satellites with at least one healthy ephemeris stored. */
    fun satelliteCount(constellation: Constellation? = null): Int =
        if (constellation == null) {
            map.size
        } else {
            map.keys.count { it.constellation == constellation }
        }
}

/**
 * Offline fallback decoder that assembles GPS L1 C/A Subframes 1, 2, and 3 from Android
 * `GnssNavigationMessage` (`TYPE_GPS_L1CA`) 40-byte arrays (10 × 30-bit words packed big-endian
 * into 4-byte containers with 2 MSB padding bits) into [BroadcastEphemeris] records.
 */
class GpsL1CaNavAssembler {
    private class PendingSubframes {
        var sf1: IntArray? = null
        var sf2: IntArray? = null
        var sf3: IntArray? = null
    }

    private val pending = HashMap<Int, PendingSubframes>()

    /** Feeds one 40-byte subframe; returns a complete [BroadcastEphemeris] once SF1/2/3 match on IODE/IODC. */
    fun feed(svid: Int, data: ByteArray): BroadcastEphemeris? {
        if (svid !in 1..32 || data.size < 40) return null
        val words = IntArray(10) { i ->
            val o = i * 4
            val raw = ((data[o].toInt() and 0xFF) shl 24) or
                ((data[o + 1].toInt() and 0xFF) shl 16) or
                ((data[o + 2].toInt() and 0xFF) shl 8) or
                (data[o + 3].toInt() and 0xFF)
            raw and 0x3FFFFFFF
        }
        // Strip the 6 LSB GPS parity bits from each 30-bit word to leave the 24-bit payload
        val w = IntArray(10) { (words[it] ushr 6) and 0xFFFFFF }
        val sfId = (w[1] ushr 2) and 0x07
        if (sfId !in 1..3) return null

        val entry = pending.getOrPut(svid) { PendingSubframes() }
        when (sfId) {
            1 -> entry.sf1 = w
            2 -> entry.sf2 = w
            3 -> entry.sf3 = w
        }

        val s1 = entry.sf1 ?: return null
        val s2 = entry.sf2 ?: return null
        val s3 = entry.sf3 ?: return null

        // Verify Subframes 1, 2, and 3 belong to the same Issue of Data before emitting
        val iodcLow = (s1[7] ushr 16) and 0xFF
        val iode2 = (s2[2] ushr 16) and 0xFF
        val iode3 = (s3[9] ushr 16) and 0xFF
        if (iode2 != iode3 || iode2 != iodcLow) return null

        val week10 = (s1[2] ushr 14) and 0x3FF
        val ura = (s1[2] ushr 8) and 0x0F
        val health = (s1[2] ushr 2) and 0x3F
        val iodc = ((s1[2] and 0x03) shl 8) or iodcLow
        val tgd = signExtend(s1[6] and 0xFF, 8) * Math.scalb(1.0, -31)
        val toc = (s1[7] and 0xFFFF) * 16.0
        val af2 = signExtend((s1[8] ushr 16) and 0xFF, 8) * Math.scalb(1.0, -55)
        val af1 = signExtend(s1[8] and 0xFFFF, 16) * Math.scalb(1.0, -43)
        val af0 = signExtend((s1[9] ushr 2) and 0x3FFFFF, 22) * Math.scalb(1.0, -31)

        val crs = signExtend(s2[2] and 0xFFFF, 16) * Math.scalb(1.0, -5)
        val deltaN = signExtend((s2[3] ushr 8) and 0xFFFF, 16) * Math.scalb(1.0, -43) * PI
        val m0 = signExtend(((s2[3] and 0xFF) shl 24) or s2[4], 32) * Math.scalb(1.0, -31) * PI
        val cuc = signExtend((s2[5] ushr 8) and 0xFFFF, 16) * Math.scalb(1.0, -29)
        val e = (((s2[5] and 0xFF).toLong() shl 24) or (s2[6].toLong() and 0xFFFFFFL)) * Math.scalb(1.0, -33)
        val cus = signExtend((s2[7] ushr 8) and 0xFFFF, 16) * Math.scalb(1.0, -29)
        val sqrtA = (((s2[7] and 0xFF).toLong() shl 24) or (s2[8].toLong() and 0xFFFFFFL)) * Math.scalb(1.0, -19)
        val toe = ((s2[9] ushr 8) and 0xFFFF) * 16.0

        val cic = signExtend((s3[2] ushr 8) and 0xFFFF, 16) * Math.scalb(1.0, -29)
        val omega0 = signExtend(((s3[2] and 0xFF) shl 24) or s3[3], 32) * Math.scalb(1.0, -31) * PI
        val cis = signExtend((s3[4] ushr 8) and 0xFFFF, 16) * Math.scalb(1.0, -29)
        val i0 = signExtend(((s3[4] and 0xFF) shl 24) or s3[5], 32) * Math.scalb(1.0, -31) * PI
        val crc = signExtend((s3[6] ushr 8) and 0xFFFF, 16) * Math.scalb(1.0, -5)
        val omega = signExtend(((s3[6] and 0xFF) shl 24) or s3[7], 32) * Math.scalb(1.0, -31) * PI
        val omegaDot = signExtend(s3[8] and 0xFFFFFF, 24) * Math.scalb(1.0, -43) * PI
        val iDot = signExtend((s3[9] ushr 2) and 0x3FFF, 14) * Math.scalb(1.0, -43) * PI

        return BroadcastEphemeris(
            sat = SatelliteKey(Constellation.GPS, svid),
            week = 2048 + week10,
            toe = toe,
            toc = toc,
            iode = iode2,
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

    private fun signExtend(value: Int, bits: Int): Long {
        val signBit = 1L shl (bits - 1)
        val v = value.toLong() and ((1L shl bits) - 1L)
        return if ((v and signBit) != 0L) v - (1L shl bits) else v
    }
}
