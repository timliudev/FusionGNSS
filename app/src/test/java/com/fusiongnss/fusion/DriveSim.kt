package com.fusiongnss.fusion

import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/** What the simulation drives; lat/lon output only. */
interface SimTarget {
    fun imu(tNs: Long, a: DoubleArray, rot: FloatArray)
    fun gnss(fix: GnssFix, nowNs: Long)
    fun tick(nowNs: Long)
    fun output(): Pair<Double, Double>?
    val speed: Double
}

class CoreTarget(val core: FusionCore = FusionCore()) : SimTarget {
    init { core.declinationDeg = DriveSim.DECLINATION }
    override fun imu(tNs: Long, a: DoubleArray, rot: FloatArray) = core.onImu(tNs, a[0], a[1], a[2], rot)
    override fun gnss(fix: GnssFix, nowNs: Long) = core.onGnss(fix, nowNs)
    override fun tick(nowNs: Long) { core.tick(nowNs) }
    override fun output() = core.estimate()?.let { it.lat to it.lon }
    override val speed get() = core.estimate()?.speedMs ?: 0.0
}

/**
 * Deterministic drive: standstill, 3.5 m/s² to 28 m/s, straight, 90° right turn, straight,
 * brake to a stop, long standstill. IMU 100 Hz with a constant device-frame bias, GNSS
 * 1 Hz with noise, delivered 200 ms late.
 */
class DriveSim(
    private val bias: DoubleArray = doubleArrayOf(0.15, -0.2, 0.1),
    private val imuOn: (Double) -> Boolean = { true },
    /** Error of the reported orientation about the vertical (steel around the compass). */
    private val compassErrDeg: Double = 0.0,
    /** Alter or drop (null) the fix taken at time t. */
    private val alter: (Double, GnssFix) -> GnssFix? = { _, f -> f },
) {
    class Sample(
        val t: Double, val n: Double, val e: Double, val heading: Double,
        val outN: Double, val outE: Double, val speed: Double,
    ) {
        val error get() = hypot(outN - n, outE - e)
        val along get() = (outN - n) * cos(heading) + (outE - e) * sin(heading)
    }

    fun run(target: SimTarget): List<Sample> {
        val geo = Geo(24.0, 121.0, 50.0)
        val imuRnd = Random(1)
        val gnssRnd = Random(2)
        val mount = 30.0 * PI / 180
        val out = ArrayList<Sample>()
        var n = 0.0; var e = 0.0; var v = 0.0; var psi = 0.0
        var pending: Pair<Int, GnssFix>? = null
        for (i in 0 until (END * 100).toInt()) {
            val t = i / 100.0
            val now = T0 + i * 10_000_000L
            val along = when {
                t >= 10 && t < 18 -> 3.5
                t >= 76 && v > 0 -> -6.0
                else -> 0.0
            }
            val turnRate = if (t >= 48 && t < 56) PI / 2 / 8 else 0.0
            val lateral = v * turnRate
            if (i > 0) {
                val vNew = max(0.0, v + along * 0.01)
                val psiNew = psi + turnRate * 0.01
                n += (v + vNew) / 2 * cos((psi + psiNew) / 2) * 0.01
                e += (v + vNew) / 2 * sin((psi + psiNew) / 2) * 0.01
                v = vNew; psi = psiNew
            }
            if (i % 100 == 37) {
                // Draw all noise every time so dropped fixes don't shift the sequence
                val g = DoubleArray(5) { gnssRnd.nextGaussian() }
                val lla = geo.toLla(n + 1.5 * g[0], e + 1.5 * g[1], 0.0)
                val fix = GnssFix(
                    now, lla[0], lla[1], alt = geo.alt0 + 3 * g[2],
                    speed = max(0.0, v + 0.1 * g[3]),
                    bearing = if (v > 1) (Math.toDegrees(psi) + g[4] + 360) % 360 else null,
                    accH = 2.0, accV = 4.0, accSpeed = 0.3,
                )
                alter(t, fix)?.let { pending = i + 20 to it }
            }
            pending?.let { (due, fix) -> if (i >= due) { target.gnss(fix, now); pending = null } }

            // Vehicle acceleration in magnetic ENU, then into the mounted phone's frame
            val pm = psi - DECLINATION * PI / 180
            val fwd = doubleArrayOf(sin(pm), cos(pm))
            val right = doubleArrayOf(cos(pm), -sin(pm))
            val x = DoubleArray(2) { right[it] * cos(mount) + fwd[it] * sin(mount) }
            val y = DoubleArray(2) { -right[it] * sin(mount) + fwd[it] * cos(mount) }
            val aE = along * fwd[0] + lateral * right[0]
            val aN = along * fwd[1] + lateral * right[1]
            val noise = DoubleArray(3) { 0.05 * imuRnd.nextGaussian() }
            val acc = doubleArrayOf(
                x[0] * aE + x[1] * aN + bias[0] + noise[0],
                y[0] * aE + y[1] * aN + bias[1] + noise[1],
                bias[2] + noise[2],
            )
            val ce = cos(compassErrDeg * PI / 180); val se = sin(compassErrDeg * PI / 180)
            val rot = floatArrayOf(
                (ce * x[0] + se * x[1]).toFloat(), (ce * y[0] + se * y[1]).toFloat(), 0f,
                (ce * x[1] - se * x[0]).toFloat(), (ce * y[1] - se * y[0]).toFloat(), 0f,
                0f, 0f, 1f,
            )
            if (imuOn(t)) target.imu(now, acc, rot)
            if (i % 4 == 0) target.tick(now)

            val o = target.output() ?: continue
            val ned = geo.toNed(o.first, o.second, 0.0)
            out.add(Sample(t, n, e, psi, ned[0], ned[1], target.speed))
        }
        return out
    }

    companion object {
        const val DECLINATION = -4.5
        const val END = 140.0
        const val T0 = 1_000_000_000_000L

        fun rms(s: List<Sample>) = sqrt(s.sumOf { it.error * it.error } / s.size)

        /** Largest output movement in one 10 ms step beyond what the vehicle really did. */
        fun maxExtraStep(s: List<Sample>) = s.zipWithNext().maxOf { (a, b) ->
            hypot((b.outN - a.outN) - (b.n - a.n), (b.outE - a.outE) - (b.e - a.e))
        }

        fun span(s: List<Sample>, from: Double, to: Double) = s.filter { it.t >= from && it.t < to }

        fun summary(s: List<Sample>): String {
            val still = span(s, 95.0, END)
            val drift = still.maxOf { hypot(it.outN - still[0].outN, it.outE - still[0].outE) }
            return "lag(along)=%.2f m, standstill drift=%.2f m, final err=%.2f m, max extra step=%.3f m, RMS=%.2f m"
                .format(span(s, 30.0, 47.0).map { it.along }.average(), drift, still.last().error,
                    maxExtraStep(span(s, 5.0, END)), rms(span(s, 5.0, END)))
        }
    }
}
