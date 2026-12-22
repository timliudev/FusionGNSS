package com.fusiongnss.fusion

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/** One GNSS fix; null means the receiver did not report that field. */
data class GnssFix(
    val tNs: Long,               // time the fix was taken (elapsed-realtime nanos)
    val lat: Double,
    val lon: Double,
    val alt: Double? = null,     // above the WGS84 ellipsoid
    val speed: Double? = null,
    val bearing: Double? = null, // degrees from TRUE north
    val accH: Double? = null,
    val accV: Double? = null,
    val accSpeed: Double? = null,
)

/** Published position/velocity. */
data class Estimate(
    val lat: Double, val lon: Double, val altMsl: Double,
    val speedMs: Double, val courseDeg: Double, val posVarN: Double,
)

/**
 * The filtering logic, free of Android types so it can be simulated on the JVM.
 * All times are nanos on one monotonic clock. Not thread safe: call from one thread.
 */
class FusionCore {
    private val ukf = Ukf()
    private var geo: Geo? = null

    /** Magnetic declination (east positive): orientation is magnetic, GNSS is true north. */
    var declinationDeg = 0.0
    /** Geoid separation; 0 while unknown (altitude then stays ellipsoidal). */
    var geoidSep = 0.0
    var stationary = false
        private set

    private var stateNs = 0L   // time ukf.x refers to
    private var imuNs = 0L     // newest IMU sample
    // IMU loss is judged by ARRIVAL (ticks without a sample), not by timestamp age:
    // a device that delivers samples late must not be mistaken for one that stopped.
    private var silentTicks = SILENT_TICKS
    private val imuLost get() = silentTicks >= SILENT_TICKS
    private var fixNs = 0L     // newest accepted fix
    private var speedFixNs = 0L
    private var gnssSpeed = 0.0
    private var altKnown = false

    // Stationary detection and accel bias. The bias is a property of the sensor, so it
    // lives in the DEVICE frame and stays valid when the vehicle turns.
    private val bias = DoubleArray(3)
    private val accMean = DoubleArray(3)
    private var accPeak = 0.0     // decaying peak of bias-corrected magnitude
    private var jitterPeak = 0.0  // decaying peak of deviation from the recent mean
    private var stoppedSinceNs = 0L
    private var zuptNs = 0L

    // Recent states, to compare a late fix with where the filter was when it was taken
    private class Snap(val t: Long, val x: DoubleArray)
    private val history = ArrayDeque<Snap>()

    private var gated = 0 // consecutive fixes flagged as outliers

    // published = filter + offset; the offset absorbs corrections and decays to zero,
    // so there is no snap and no steady-state lag.
    private val offset = DoubleArray(3)
    private var outNs = 0L
    private var course = 0.0

    fun onImu(tNs: Long, ax: Double, ay: Double, az: Double, rot: FloatArray) {
        if (imuNs != 0L && tNs <= imuNs) return
        val dt = if (imuNs == 0L) 0.0 else min((tNs - imuNs) * 1e-9, 0.5)
        imuNs = tNs
        silentTicks = 0
        detectStationary(tNs, doubleArrayOf(ax, ay, az), dt)
        if (geo == null || tNs <= stateNs) return

        if (tNs - stateNs > MAX_IMU_STEP_NS) {
            coastTo(tNs) // IMU gap: this sample says nothing about the missing time
        } else {
            val acc = DoubleArray(3)
            if (!stationary) {
                val x = ax - bias[0]; val y = ay - bias[1]; val z = az - bias[2]
                // device -> magnetic ENU -> true NED
                val east = rot[0] * x + rot[1] * y + rot[2] * z
                val north = rot[3] * x + rot[4] * y + rot[5] * z
                val up = rot[6] * x + rot[7] * y + rot[8] * z
                val d = Math.toRadians(declinationDeg)
                acc[0] = north * cos(d) - east * sin(d)
                acc[1] = north * sin(d) + east * cos(d)
                acc[2] = -up
            }
            val step = (tNs - stateNs) * 1e-9
            // Per second, so trust in the IMU doesn't depend on its sample rate. Dead
            // reckoning during an outage must admit that it drifts.
            val q = (if (tNs - fixNs > FRESH_NS) OUTAGE_Q else IMU_Q) / step
            predict(acc, tNs, q)
        }
        if (stationary && tNs - zuptNs > 250_000_000L) {
            correct { ukf.zupt() } // pins velocity to zero
            zuptNs = tNs
        }
        advance(stateNs)
    }

    /**
     * Keeps the estimate moving at constant velocity when the IMU (or orientation) is
     * missing. Returns false, doing nothing, while IMU samples are arriving.
     */
    fun tick(nowNs: Long): Boolean {
        if (silentTicks < SILENT_TICKS) silentTicks++
        if (geo == null || !imuLost) return false
        stationary = false
        coastTo(nowNs)
        advance(stateNs)
        return true
    }

    fun onGnss(fix: GnssFix, nowNs: Long) {
        if (nowNs - fix.tNs > MAX_FIX_AGE_NS) return
        val t = min(fix.tNs, nowNs)
        if (fixNs != 0L && t <= fixNs) return // duplicate or out of order
        if (fix.speed != null) {
            speedFixNs = t
            gnssSpeed = fix.speed
            if (gnssSpeed >= STOP_SPEED) stationary = false
        }
        if (geo == null) {
            init(fix, t)
            coastTo(nowNs)
            advance(stateNs)
            return
        }
        if (imuLost) coastTo(nowNs)
        val g = geo!!
        if (!altKnown && fix.alt != null) initAltitude(g, fix)

        // Latency compensation: innovation = measurement - state AT FIX TIME, which is
        // the same as updating the current state with z + x_now - x_then.
        val then = stateAt(t)
        val z = DoubleArray(6) { then[it] }
        val r = DoubleArray(6) { UNMEASURED }
        val pos = g.toNed(fix.lat, fix.lon, fix.alt ?: 0.0)
        val rPos = posVar(fix)
        z[0] = pos[0]; r[0] = rPos
        z[1] = pos[1]; r[1] = rPos
        if (fix.alt != null) { z[2] = pos[2]; r[2] = altVar(fix) }
        velocity(fix)?.let { (vn, ve, rv) -> z[3] = vn; r[3] = rv; z[4] = ve; r[4] = rv }
        z[5] = 0.0; r[5] = VERT_VEL_VAR // not measured: loose, but bounds vertical drift
        for (i in 0..5) z[i] += ukf.x[i, 0] - then[i]

        gateOutliers(z, r)
        correct { ukf.update(z, r) }
        fixNs = t
        advance(stateNs)
    }

    fun estimate(): Estimate? {
        val g = geo ?: return null
        val x = ukf.x
        val lla = g.toLla(x[0, 0] + offset[0], x[1, 0] + offset[1], x[2, 0] + offset[2])
        return Estimate(
            lla[0], lla[1], if (altKnown) lla[2] - geoidSep else 0.0,
            if (stationary) 0.0 else horizontalSpeed(), course, ukf.p[0, 0],
        )
    }

    private fun horizontalSpeed() = sqrt(ukf.x[3, 0] * ukf.x[3, 0] + ukf.x[4, 0] * ukf.x[4, 0])

    private fun detectStationary(tNs: Long, a: DoubleArray, dt: Double) {
        // Slow mean, so the onset of a gentle launch stays visible for a few seconds
        val k = if (dt <= 0.0) 1.0 else min(dt / 3.0, 1.0)
        for (i in 0..2) accMean[i] += k * (a[i] - accMean[i])
        val corrected = norm(a[0] - bias[0], a[1] - bias[1], a[2] - bias[2])
        accPeak = max(corrected, accPeak * (1.0 - dt))
        jitterPeak = max(norm(a[0] - accMean[0], a[1] - accMean[1], a[2] - accMean[2]), jitterPeak * (1.0 - dt))

        // Only a RECENT fix with a speed can say we are stopped
        val stopped = speedFixNs != 0L && tNs - speedFixNs < FRESH_NS && gnssSpeed < STOP_SPEED
        if (!stopped) stoppedSinceNs = 0L else if (stoppedSinceNs == 0L) stoppedSinceNs = tNs
        stationary = stopped && accPeak < 0.4
        // Bootstrap: a bias above the threshold would otherwise never be learned. A long
        // GNSS-confirmed stop with a steady reading can only be bias.
        val bootstrap = stopped && tNs - stoppedSinceNs > 3_000_000_000L &&
            jitterPeak < 0.3 && corrected < 1.5
        if (stationary || bootstrap) {
            val g = min(dt / 2.0, 0.05) // ~2 s time constant
            for (i in 0..2) bias[i] += g * (a[i] - bias[i])
        }
    }

    private fun init(fix: GnssFix, t: Long) {
        val g = Geo(fix.lat, fix.lon, fix.alt ?: 0.0).also { geo = it }
        altKnown = fix.alt != null
        val v = velocity(fix)
        val speed = fix.speed ?: 10.0 // unknown: allow ~10 m/s
        ukf.reset(
            g.toNed(fix.lat, fix.lon, fix.alt ?: 0.0),
            doubleArrayOf(v?.first ?: 0.0, v?.second ?: 0.0, 0.0),
            posVar(fix),
            v?.third ?: max(speed * speed, 1.0),
        )
        ukf.p[2, 2] = altVar(fix)
        ukf.p[5, 5] = VERT_VEL_VAR
        stateNs = t
        fixNs = t
        snapshot()
    }

    private fun initAltitude(g: Geo, fix: GnssFix) {
        altKnown = true
        val d = -(fix.alt!! - g.alt0)
        for (s in history) s.x[2] = d
        ukf.x[2, 0] = d
        for (i in 0 until Ukf.N) { ukf.p[2, i] = 0.0; ukf.p[i, 2] = 0.0 }
        ukf.p[2, 2] = altVar(fix)
        offset[2] = 0.0
    }

    private fun posVar(fix: GnssFix): Double {
        val a = fix.accH ?: 10.0
        return max(a * a, 1.0)
    }

    private fun altVar(fix: GnssFix): Double {
        val a = fix.accV ?: (2.0 * (fix.accH ?: 10.0))
        return max(a * a, 1.0)
    }

    /** (vN, vE, variance), or null when the fix says nothing usable about velocity. */
    private fun velocity(fix: GnssFix): Triple<Double, Double, Double>? {
        val s = fix.speed ?: return null
        val rv = fix.accSpeed?.let { max(it * it, 0.01) } ?: 1.0
        val b = fix.bearing?.let { Math.toRadians(it) }
        return when {
            b != null -> Triple(s * cos(b), s * sin(b), rv)
            s < 1.0 -> Triple(0.0, 0.0, max(rv, s * s)) // stopped receivers omit bearing
            else -> null
        }
    }

    /**
     * Huber-style: a fix far outside the expected spread gets its variance inflated.
     * The third such fix in a row means the filter is wrong, not the receiver (a real
     * offset, or bad IMU orientation), so the filter is opened up to take it fully.
     */
    private fun gateOutliers(z: DoubleArray, r: DoubleArray) {
        val inn = DoubleArray(6) { z[it] - ukf.x[it, 0] }
        fun nis(i: Int, floor: Double) =
            if (r[i] >= UNMEASURED) 0.0 else inn[i] * inn[i] / (ukf.p[i, i] + r[i] + floor)
        val score = max(nis(0, 9.0) + nis(1, 9.0), nis(3, 1.0) + nis(4, 1.0))
        if (score <= GATE) {
            gated = 0
            return
        }
        if (++gated >= 3) {
            for (i in intArrayOf(0, 1, 3, 4)) if (r[i] < UNMEASURED) ukf.p[i, i] += inn[i] * inn[i]
            gated = 0
        } else {
            for (i in 0..4) if (r[i] < UNMEASURED) r[i] *= score / GATE
        }
    }

    private fun predict(acc: DoubleArray, toNs: Long, noise: Double) {
        ukf.predict(acc, (toNs - stateNs) * 1e-9, noise)
        stateNs = toNs
        snapshot()
    }

    private fun coastTo(toNs: Long) {
        if (toNs - stateNs > MAX_COAST_NS) stateNs = toNs - MAX_COAST_NS
        while (stateNs < toNs) {
            // Long without any fix: stop extrapolating instead of running off forever
            if (stateNs - fixNs > HOLD_AFTER_NS && horizontalSpeed() > 0.0) {
                correct { for (i in 3..5) { ukf.p[i, i] += ukf.x[i, 0] * ukf.x[i, 0]; ukf.x[i, 0] = 0.0 } }
            }
            val next = min(toNs, stateNs + MAX_IMU_STEP_NS)
            predict(DoubleArray(3), next, COAST_Q / ((next - stateNs) * 1e-9))
        }
    }

    /** Runs a measurement update, keeping the published output and the history consistent. */
    private inline fun correct(update: () -> Unit) {
        val before = DoubleArray(6) { ukf.x[it, 0] }
        update()
        val dx = DoubleArray(6) { ukf.x[it, 0] - before[it] }
        for (k in 0..2) offset[k] -= dx[k]
        for (s in history) {
            val age = (stateNs - s.t) * 1e-9
            for (k in 0..2) {
                s.x[k] += dx[k] - dx[k + 3] * age
                s.x[k + 3] += dx[k + 3]
            }
        }
    }

    private fun snapshot() {
        if (history.isEmpty() || stateNs - history.last().t >= 20_000_000L) {
            history.addLast(Snap(stateNs, DoubleArray(6) { ukf.x[it, 0] }))
        }
        while (history.first().t < stateNs - MAX_FIX_AGE_NS - 1_000_000_000L) history.removeFirst()
    }

    /** State at time [t]: interpolated from history, extrapolated outside it. */
    private fun stateAt(t: Long): DoubleArray {
        var hiT = stateNs
        var hi = DoubleArray(6) { ukf.x[it, 0] }
        if (t < stateNs) {
            for (i in history.indices.reversed()) {
                val s = history[i]
                if (s.t <= t) {
                    val f = (t - s.t).toDouble() / (hiT - s.t)
                    return DoubleArray(6) { s.x[it] + f * (hi[it] - s.x[it]) }
                }
                hiT = s.t
                hi = s.x
            }
        }
        val dt = (t - hiT) * 1e-9
        return DoubleArray(6) { if (it < 3) hi[it] + hi[it + 3] * dt else hi[it] }
    }

    /** Decays the output offset and slews the course up to time [t]. */
    private fun advance(t: Long) {
        if (outNs == 0L) outNs = t
        val dt = min((t - outNs) * 1e-9, 0.5)
        if (dt <= 0.0) return
        outNs = t

        val m = norm(offset[0], offset[1], offset[2])
        if (m > 1e-4) {
            // Gentle when stopped; a large offset still converges in bounded time
            val tau = if (stationary) 1.5 else 0.5
            val cap = if (stationary) max(0.5, m / 4.0) else max(3.0, m / 2.0)
            val step = min(m * (1.0 - exp(-dt / tau)), cap * dt)
            for (k in 0..2) offset[k] *= 1.0 - step / m
        }

        // Course: only trust the velocity direction when actually moving, and slew
        // toward it instead of jumping (low-speed atan2 noise made headings spin).
        val speed = horizontalSpeed()
        if (!stationary && speed > 1.5) {
            val target = (Math.toDegrees(atan2(ukf.x[4, 0], ukf.x[3, 0])) + 360.0) % 360.0
            val diff = ((target - course + 540.0) % 360.0) - 180.0
            val blend = (speed / 8.0).coerceIn(0.2, 1.0) * 0.5
            course = (course + blend * diff + 360.0) % 360.0
        }
    }

    private fun norm(a: Double, b: Double, c: Double) = sqrt(a * a + b * b + c * c)

    companion object {
        private const val STOP_SPEED = 0.7
        private const val FRESH_NS = 2_500_000_000L      // fix recent enough to trust
        private const val SILENT_TICKS = 2
        private const val MAX_IMU_STEP_NS = 100_000_000L
        private const val MAX_FIX_AGE_NS = 5_000_000_000L
        private const val MAX_COAST_NS = 30_000_000_000L
        private const val HOLD_AFTER_NS = 10_000_000_000L
        private const val COAST_Q = 4.0    // velocity variance per second, no IMU
        private const val IMU_Q = 0.1      // same, IMU with GNSS; covers compass error in a car
        private const val OUTAGE_Q = 0.5   // velocity variance per second, IMU without GNSS
        private const val VERT_VEL_VAR = 4.0
        private const val UNMEASURED = 1e8
        private const val GATE = 12.0      // chi-square 2 dof, ~99.75 %
    }
}
