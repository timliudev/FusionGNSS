package com.fusiongnss.fusion

import kotlin.math.sqrt

/**
 * Unscented Kalman Filter, 6 states: [pN, pE, pD, vN, vE, vD] (meters, m/s, NED,
 * relative to a reference origin).
 *
 * Predict step is driven by NED linear acceleration (gravity removed) from the IMU at
 * sensor rate; update step consumes GNSS position/velocity at ~1 Hz. Between GNSS fixes
 * the state keeps integrating IMU, which is what lets us output 1-25 Hz positions.
 */
class Ukf {
    companion object {
        const val N = 6
        private const val ALPHA = 0.5
        private const val BETA = 2.0
        private const val KAPPA = 0.0
        private val LAMBDA = ALPHA * ALPHA * (N + KAPPA) - N
    }

    var x = Mat(N, 1)          // state
        private set
    var p = Mat.eye(N, 100.0)  // covariance
        private set

    // Process noise: accel white noise density (m/s^2)^2; tuned for racing dynamics.
    var accelNoise = 0.5

    private val wm = DoubleArray(2 * N + 1)
    private val wc = DoubleArray(2 * N + 1)

    init {
        wm[0] = LAMBDA / (N + LAMBDA)
        wc[0] = wm[0] + (1 - ALPHA * ALPHA + BETA)
        for (i in 1..2 * N) {
            wm[i] = 1.0 / (2 * (N + LAMBDA))
            wc[i] = wm[i]
        }
    }

    fun reset(pos: DoubleArray, vel: DoubleArray, posVar: Double, velVar: Double) {
        x = Mat.col(pos[0], pos[1], pos[2], vel[0], vel[1], vel[2])
        p = Mat(N, N)
        for (i in 0..2) p[i, i] = posVar
        for (i in 3..5) p[i, i] = velVar
    }

    private fun sigmaPoints(): Array<Mat> {
        val s = p.cholesky()
        val scale = sqrt(N + LAMBDA)
        val pts = Array(2 * N + 1) { x.copy() }
        for (i in 0 until N) {
            for (r in 0 until N) {
                pts[1 + i][r, 0] = x[r, 0] + scale * s[r, i]
                pts[1 + N + i][r, 0] = x[r, 0] - scale * s[r, i]
            }
        }
        return pts
    }

    /** Constant-acceleration propagation with NED accel [aN, aE, aD] over dt seconds. */
    fun predict(accNed: DoubleArray, dt: Double, noise: Double = accelNoise) {
        if (dt <= 0 || dt > 0.5) return
        val pts = sigmaPoints()
        for (sp in pts) {
            for (k in 0..2) {
                sp[k, 0] += sp[k + 3, 0] * dt + 0.5 * accNed[k] * dt * dt
                sp[k + 3, 0] += accNed[k] * dt
            }
        }
        recombine(pts, processNoise(dt, noise))
    }

    private fun processNoise(dt: Double, accelNoise: Double): Mat {
        val q = Mat(N, N)
        val q2 = accelNoise * dt * dt   // vel variance growth
        val q4 = 0.25 * accelNoise * dt * dt * dt * dt
        val q3 = 0.5 * accelNoise * dt * dt * dt
        for (k in 0..2) {
            q[k, k] = q4
            q[k + 3, k + 3] = q2
            q[k, k + 3] = q3
            q[k + 3, k] = q3
        }
        return q
    }

    private fun recombine(pts: Array<Mat>, q: Mat) {
        val xn = Mat(N, 1)
        for (i in pts.indices) for (r in 0 until N) xn[r, 0] += wm[i] * pts[i][r, 0]
        val pn = q.copy()
        for (i in pts.indices) {
            val d = pts[i] - xn
            val dd = d * d.t()
            for (k in 0 until N * N) pn.a[k] += wc[i] * dd.a[k]
        }
        x = xn
        p = pn
    }

    /**
     * Zero-velocity update (ZUPT): pseudo-measurement v = 0 while stationary, which
     * stops accelerometer bias from integrating into position drift at standstill.
     */
    fun zupt(rVel: Double = 0.01) {
        val pts = sigmaPoints()
        val m = 3
        val zPred = Mat(m, 1)
        for (i in pts.indices) for (r in 0 until m) zPred[r, 0] += wm[i] * pts[i][r + 3, 0]
        val r = Mat.eye(m, rVel)
        val pzz = r.copy()
        val pxz = Mat(N, m)
        for (i in pts.indices) {
            val dz = Mat(m, 1)
            for (k in 0 until m) dz[k, 0] = pts[i][k + 3, 0] - zPred[k, 0]
            val dx = pts[i] - x
            val dzz = dz * dz.t()
            val dxz = dx * dz.t()
            for (k in 0 until m * m) pzz.a[k] += wc[i] * dzz.a[k]
            for (k in 0 until N * m) pxz.a[k] += wc[i] * dxz.a[k]
        }
        val k = pzz.t().solve(pxz.t()).t()
        val innov = Mat(m, 1)
        for (i in 0 until m) innov[i, 0] = -zPred[i, 0]
        x = x + k * innov
        p = p - k * pzz * k.t()
        for (i in 0 until N) for (j in i + 1 until N) {
            val v = 0.5 * (p[i, j] + p[j, i]); p[i, j] = v; p[j, i] = v
        }
    }

    /**
     * GNSS update. Measurement z = [pN, pE, pD, vN, vE, vD]; rPos/rVel are variances.
     * Measurement model is identity over the state (loosely-coupled), run through the
     * unscented transform.
     */
    fun update(z: DoubleArray, rPos: Double, rVel: Double) =
        update(z, DoubleArray(N) { if (it < 3) rPos else rVel })

    /** As above with one variance per component; a huge value marks it as not measured. */
    fun update(z: DoubleArray, rDiag: DoubleArray) {
        val pts = sigmaPoints()
        val m = 6
        // Predicted measurement mean (h(x) = x here)
        val zPred = Mat(m, 1)
        for (i in pts.indices) for (r in 0 until m) zPred[r, 0] += wm[i] * pts[i][r, 0]

        val r = Mat(m, m)
        for (k in 0 until m) r[k, k] = rDiag[k]

        val pzz = r.copy()
        val pxz = Mat(N, m)
        for (i in pts.indices) {
            val dz = pts[i] - zPred
            val dx = pts[i] - x
            val dzz = dz * dz.t()
            val dxz = dx * dz.t()
            for (k in 0 until m * m) pzz.a[k] += wc[i] * dzz.a[k]
            for (k in 0 until N * m) pxz.a[k] += wc[i] * dxz.a[k]
        }
        // K = Pxz * Pzz^-1  =>  Pzz^T * K^T = Pxz^T
        val kT = pzz.t().solve(pxz.t())
        val k = kT.t()
        val innov = Mat.col(*z) - zPred
        x = x + k * innov
        p = p - k * pzz * k.t()
        // Symmetrize for numerical hygiene
        for (i in 0 until N) for (j in i + 1 until N) {
            val v = 0.5 * (p[i, j] + p[j, i]); p[i, j] = v; p[j, i] = v
        }
    }
}
