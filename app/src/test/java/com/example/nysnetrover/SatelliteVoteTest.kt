package com.example.nysnetrover

import com.example.nysnetrover.engine.SatelliteVote
import com.example.nysnetrover.gnss.Constellation
import com.example.nysnetrover.gnss.SatelliteKey
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

class SatelliteVoteTest {
    private val truth = doubleArrayOf(6.0, -4.0, 9.0)

    /** Azimuth and elevation, degrees. Here x, y, z are just east, north, up. */
    private val sky = listOf(
        350.0 to 71.0, 200.0 to 69.0, 300.0 to 63.0, 50.0 to 50.0, 60.0 to 49.0, 270.0 to 49.0,
        240.0 to 41.0, 255.0 to 36.0, 130.0 to 33.0, 85.0 to 23.0, 135.0 to 16.0, 320.0 to 14.0,
    )

    private fun ballots(count: Int, epochs: Int, liars: Map<Int, Double>): List<SatelliteVote.Ballot> {
        val rng = Random(3)
        return (0 until epochs).flatMap { epoch ->
            sky.take(count).flatMapIndexed { i, (az, el) ->
                val a = Math.toRadians(az)
                val e = Math.toRadians(el)
                val u = doubleArrayOf(cos(e) * sin(a), cos(e) * cos(a), sin(e))
                val gps = i % 2 == 0
                (0..1).map { band ->
                    val group = (if (gps) 0 else 2) + band
                    val clock = 40.0 + 300.0 * epoch + listOf(0.0, 2.5, -4.0, 1.0)[group]
                    val sigma = 1.0 / sin(e)
                    val range = -(u[0] * truth[0] + u[1] * truth[1] + u[2] * truth[2]) + clock +
                        rng.nextGaussian() * 0.4 * sigma + (liars[i] ?: 0.0)
                    SatelliteVote.Ballot(sat(i), group, epoch, u[0], u[1], u[2], range, sigma)
                }
            }
        }
    }

    private fun sat(i: Int) = SatelliteKey(if (i % 2 == 0) Constellation.GPS else Constellation.GALILEO, i + 1)

    @Test
    fun agreesWhenEverySatelliteIsHonest() {
        val v = SatelliteVote.decide(ballots(12, 10, emptyMap()), 10)!!
        assertTrue(hypot(v.dx - truth[0], v.dy - truth[1]) < 0.5)
        assertEquals(truth[2], v.dz, 1.0)
        assertTrue(v.disagreement.values.all { it < SatelliteVote.OUTVOTED })
    }

    @Test
    fun outvotesReflectedSatellites() {
        // Different lies, like reflections off different walls, one of them from high in the sky
        val lies = mapOf(2 to 45.0, 7 to 27.0, 8 to 120.0, 10 to 60.0)
        val v = SatelliteVote.decide(ballots(12, 10, lies), 10)!!
        assertTrue("off by ${hypot(v.dx - truth[0], v.dy - truth[1])} m", hypot(v.dx - truth[0], v.dy - truth[1]) < 1.0)
        assertEquals(truth[2], v.dz, 2.0)
        assertEquals(lies.keys.map { sat(it) }.toSet(), v.disagreement.filterValues { it > SatelliteVote.OUTVOTED }.keys)
    }

    @Test
    fun givesTheSameAnswerForTheSameData() {
        val b = ballots(12, 5, mapOf(3 to 30.0))
        assertEquals(SatelliteVote.decide(b, 5)!!.dx, SatelliteVote.decide(b, 5)!!.dx, 0.0)
    }

    @Test
    fun aHugeReceiverClockChangesNothing() {
        val b = ballots(12, 5, mapOf(3 to 30.0))
        val shifted = b.map { SatelliteVote.Ballot(it.sat, it.group, it.epoch, it.losX, it.losY, it.losZ, it.residualM + 300_000.0, it.sigmaM) }
        assertEquals(SatelliteVote.decide(b, 5)!!.dz, SatelliteVote.decide(shifted, 5)!!.dz, 1e-3)
    }

    @Test
    fun abstainsWithTooFewSatellites() {
        assertNull(SatelliteVote.decide(ballots(5, 10, emptyMap()), 10))
    }
}
