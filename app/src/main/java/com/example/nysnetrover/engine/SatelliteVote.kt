package com.example.nysnetrover.engine

import com.example.nysnetrover.gnss.SatelliteKey
import java.util.Random
import kotlin.math.sqrt

/**
 * A weighted vote between satellites, in the spirit of Byzantine fault tolerance: some satellites are
 * reporting a reflection rather than the truth, and nothing in the signal says which.
 *
 * 1. Draw many small juries of satellites, favoring those with more trust (high and strong).
 * 2. Each jury works out a position by itself. Every satellite then votes on it, and its vote counts
 *    in proportion to its trust. A satellite that disagrees can cost a position only so much, so one
 *    wild range can't drag the result the way it drags a best fit.
 * 3. Starting from the winning position, refine with every satellite, trusting each less the more it disagrees.
 *
 * A best fit that drops its worst satellite and repeats can fail here: a bad satellite pulls the
 * first fit toward itself, and the good ones then look like the worst.
 */
internal object SatelliteVote {

    /** One code range. [residualM] is measured minus expected at the reference point; the unit vector points at the satellite. */
    class Ballot(
        val sat: SatelliteKey,
        /** Signals in one group share a receiver bias: 0 until [GROUPS]. */
        val group: Int,
        /** Which second this is from, 0 until the number of epochs. Each has its own receiver clock. */
        val epoch: Int,
        val losX: Double,
        val losY: Double,
        val losZ: Double,
        val residualM: Double,
        val sigmaM: Double,
    )

    class Verdict(
        /** Voted position minus the reference point, ECEF meters. */
        val dx: Double,
        val dy: Double,
        val dz: Double,
        /** How far each satellite is from agreeing, in its own expected errors. */
        val disagreement: Map<SatelliteKey, Double>,
    )

    const val GROUPS = 4
    const val MIN_SATELLITES = 6
    private const val JURY_SIZE = 6
    private const val JURIES = 120

    /** Further out than this, in its own expected errors, and a satellite has lost the vote. */
    const val OUTVOTED = 3.0
    private const val SOFT = 2.0
    private const val REFINEMENTS = 10

    /** Null with too few satellites to outvote anyone. */
    fun decide(ballots: List<Ballot>, epochs: Int): Verdict? {
        val sats = ballots.map { it.sat }.distinct().sortedWith(compareBy({ it.constellation }, { it.svid }))
        if (sats.size < MIN_SATELLITES) return null
        val satIndex = sats.withIndex().associate { it.value to it.index }
        val n = 3 + epochs + GROUPS - 1
        // The receiver clock can be hundreds of kilometers. Take most of it out, or the ridge in solve() leans on it
        val clock = DoubleArray(epochs) { e ->
            ballots.filter { it.epoch == e }.map { it.residualM }.sorted().let { if (it.isEmpty()) 0.0 else it[it.size / 2] }
        }
        val rows = ballots.map { b ->
            val w = 1.0 / b.sigmaM
            Row(satIndex.getValue(b.sat), b, w, (b.residualM - clock[b.epoch]) * w)
        }
        val trust = DoubleArray(sats.size)
        for (r in rows) trust[r.sat] += r.w * r.w
        for (i in trust.indices) trust[i] = sqrt(trust[i])
        val total = trust.sum()
        for (i in trust.indices) trust[i] /= total

        // The same data must give the same answer, live and in replay
        val random = Random(SEED)
        val seated = BooleanArray(sats.size)
        val sum = DoubleArray(sats.size)
        val count = IntArray(sats.size)
        for (r in rows) count[r.sat]++
        var best: DoubleArray? = null
        var bestCost = Double.MAX_VALUE
        repeat(JURIES) {
            seatJury(seated, trust, random)
            val x = solve(rows, n) { if (seated[it.sat]) 1.0 else 0.0 } ?: return@repeat
            sum.fill(0.0)
            for (r in rows) {
                val e = r.error(x)
                sum[r.sat] += (e * e).coerceAtMost(OUTVOTED * OUTVOTED)
            }
            var cost = 0.0
            for (i in sum.indices) cost += trust[i] * sum[i] / count[i]
            if (cost < bestCost) {
                bestCost = cost
                best = x
            }
        }
        var x = best ?: return null
        repeat(REFINEMENTS) {
            val from = x
            x = solve(rows, n) {
                val e = it.error(from) / SOFT
                1.0 / (1.0 + e * e)
            } ?: return null
        }
        sum.fill(0.0)
        for (r in rows) {
            val e = r.error(x)
            sum[r.sat] += e * e
        }
        return Verdict(x[0], x[1], x[2], sats.withIndex().associate { it.value to sqrt(sum[it.index] / count[it.index]) })
    }

    private const val SEED = 26741L

    private class Row(val sat: Int, val b: Ballot, val w: Double, val y: Double) {
        fun error(x: DoubleArray): Double {
            var p = -(b.losX * x[0] + b.losY * x[1] + b.losZ * x[2]) + x[3 + b.epoch]
            if (b.group > 0) p += x[x.size - GROUPS + b.group]
            return y - p * w
        }
    }

    private fun seatJury(seated: BooleanArray, trust: DoubleArray, random: Random) {
        seated.fill(false)
        var left = trust.sum()
        repeat(minOf(JURY_SIZE, trust.size)) {
            var pick = random.nextDouble() * left
            var chosen = -1
            for (i in trust.indices) {
                if (seated[i]) continue
                chosen = i
                pick -= trust[i]
                if (pick <= 0.0) break
            }
            seated[chosen] = true
            left -= trust[chosen]
        }
    }

    /** Weighted least squares by Cholesky. The tiny ridge covers clocks and biases no seated satellite sees. */
    private inline fun solve(rows: List<Row>, n: Int, weight: (Row) -> Double): DoubleArray? {
        val a = Array(n) { DoubleArray(n) }
        val v = DoubleArray(n)
        val idx = IntArray(5)
        val h = DoubleArray(5)
        for (r in rows) {
            val q = weight(r)
            if (q <= 0.0) continue
            idx[0] = 0; h[0] = -r.b.losX * r.w
            idx[1] = 1; h[1] = -r.b.losY * r.w
            idx[2] = 2; h[2] = -r.b.losZ * r.w
            idx[3] = 3 + r.b.epoch; h[3] = r.w
            val terms = if (r.b.group > 0) 5 else 4
            if (terms == 5) {
                idx[4] = n - GROUPS + r.b.group
                h[4] = r.w
            }
            for (i in 0 until terms) {
                v[idx[i]] += q * h[i] * r.y
                for (j in 0 until terms) a[idx[i]][idx[j]] += q * h[i] * h[j]
            }
        }
        for (i in 0 until n) a[i][i] += 1e-6
        for (j in 0 until n) {
            var d = a[j][j]
            for (k in 0 until j) d -= a[j][k] * a[j][k]
            if (d <= 0.0) return null
            val l = sqrt(d)
            a[j][j] = l
            for (i in j + 1 until n) {
                var s = a[i][j]
                for (k in 0 until j) s -= a[i][k] * a[j][k]
                a[i][j] = s / l
            }
        }
        for (i in 0 until n) {
            for (k in 0 until i) v[i] -= a[i][k] * v[k]
            v[i] /= a[i][i]
        }
        for (i in n - 1 downTo 0) {
            for (k in i + 1 until n) v[i] -= a[k][i] * v[k]
            v[i] /= a[i][i]
        }
        return v
    }
}
