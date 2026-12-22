package com.fusiongnss.fusion

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * Automatic mount calibration: estimates the phone-to-vehicle rotation so vehicle-frame
 * G forces (longitudinal/lateral) and motorcycle lean angle can be reported no matter
 * how the phone is mounted.
 *
 *  - "Down" axis: from the orientation sensor, averaged over the calibration samples. The
 *    accelerometer alone can't provide it on the move: braking and cornering tilt what it
 *    reads, and in a balanced turn that always points straight along the bike's own axis.
 *    It is only used (low-passed) while no orientation is available.
 *  - "Forward" axis: when GNSS reports acceleration/braking above a threshold, the
 *    horizontal component of device acceleration is correlated with the sign of the
 *    speed change and accumulated. Driving one straight with one firm brake/accel is
 *    enough to converge.
 *
 * NOTE: the UKF itself does NOT need this — IMU accel is rotated to NED via the
 * orientation sensor. This is for display/telemetry only.
 */
class MountCalibrator {

    // Direction pointing UP (device frame); any length
    private val up = DoubleArray(3)
    private var upInit = false
    private var hasOrientation = false
    private val upSum = DoubleArray(3) // weighted sum over the calibration samples

    // Forward direction accumulator (device frame, horizontal plane)
    private val fwd = DoubleArray(3)
    private var fwdWeight = 0.0

    @Volatile var calibrated = false
        private set
    @Volatile var progress = 0f // 0..1
        private set

    /** Device->vehicle rotation, row-major: rows = vehicle X (fwd), Y (right), Z (down). */
    val r = DoubleArray(9).also { it[0] = 1.0; it[4] = 1.0; it[8] = 1.0 }

    /** World up in the device frame, from the orientation sensor (last row of device->ENU). */
    fun onUp(x: Double, y: Double, z: Double) {
        up[0] = x; up[1] = y; up[2] = z
        hasOrientation = true
    }

    /** Fallback for [onUp]: Android's accelerometer reads +g pointing up at rest. */
    fun onAccel(ax: Double, ay: Double, az: Double) {
        if (hasOrientation) return
        if (!upInit) {
            up[0] = ax; up[1] = ay; up[2] = az; upInit = true
        } else {
            val k = 0.02
            up[0] += k * (ax - up[0])
            up[1] += k * (ay - up[1])
            up[2] += k * (az - up[2])
        }
    }

    /**
     * Feed a GNSS-derived longitudinal acceleration (m/s^2, + = speeding up) together
     * with the concurrent gravity-removed device-frame acceleration. [gnssLateral] is the
     * GNSS-derived cornering acceleration: a leaned bike must not define "upright".
     */
    fun onLongitudinalSample(gnssAccel: Double, linDev: DoubleArray, gnssLateral: Double = 0.0) {
        if (abs(gnssAccel) < 1.5) return // need a firm accel/brake event
        if (abs(gnssLateral) > 1.0) return // ... in a straight line
        // Project device accel onto the plane perpendicular to gravity
        val g = norm(up) ?: return
        val dot = linDev[0] * g[0] + linDev[1] * g[1] + linDev[2] * g[2]
        val h = doubleArrayOf(linDev[0] - dot * g[0], linDev[1] - dot * g[1], linDev[2] - dot * g[2])
        val sign = if (gnssAccel > 0) 1.0 else -1.0
        val w = abs(gnssAccel)
        fwd[0] += sign * w * h[0]; fwd[1] += sign * w * h[1]; fwd[2] += sign * w * h[2]
        for (i in 0..2) upSum[i] += w * g[i]
        fwdWeight += w
        progress = (fwdWeight / 30.0).coerceAtMost(1.0).toFloat()
        if (fwdWeight > 30.0) rebuild()
    }

    private fun rebuild() {
        val down = norm(upSum)?.negated() ?: return // vehicle +Z (down) in device frame
        val f0 = norm(fwd) ?: return
        // Orthogonalize forward against down
        val d = f0[0] * down[0] + f0[1] * down[1] + f0[2] * down[2]
        val fx = doubleArrayOf(f0[0] - d * down[0], f0[1] - d * down[1], f0[2] - d * down[2])
        val f = norm(fx) ?: return                 // vehicle +X (forward)
        val rgt = cross(down, f)                   // vehicle +Y (right) = down x fwd
        r[0] = f[0]; r[1] = f[1]; r[2] = f[2]
        r[3] = rgt[0]; r[4] = rgt[1]; r[5] = rgt[2]
        r[6] = down[0]; r[7] = down[1]; r[8] = down[2]
        calibrated = true
    }

    fun resetForward() {
        fwd.fill(0.0); upSum.fill(0.0); fwdWeight = 0.0; calibrated = false; progress = 0f
    }

    /** Rotate a device-frame vector into the vehicle frame [fwd, right, down]. */
    fun toVehicle(v: DoubleArray) = doubleArrayOf(
        r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
        r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
        r[6] * v[0] + r[7] * v[1] + r[8] * v[2]
    )

    /**
     * Lean angle (deg) for motorcycles, + = right: roll of the true vertical about the
     * vehicle's forward axis, so braking dive and slopes (pitch) don't count as lean.
     */
    fun leanAngleDeg(): Double {
        if (!calibrated) return 0.0
        val down = toVehicle(norm(up)?.negated() ?: return 0.0)
        return Math.toDegrees(atan2(down[1], down[2]))
    }

    private fun DoubleArray.negated() = DoubleArray(size) { -this[it] }

    private fun norm(v: DoubleArray): DoubleArray? {
        val n = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        if (n < 1e-6) return null
        return doubleArrayOf(v[0] / n, v[1] / n, v[2] / n)
    }

    private fun cross(a: DoubleArray, b: DoubleArray) = doubleArrayOf(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    )
}
