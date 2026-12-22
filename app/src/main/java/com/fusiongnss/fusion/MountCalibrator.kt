package com.fusiongnss.fusion

import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * Automatic mount calibration: estimates the phone-to-vehicle rotation so vehicle-frame
 * G forces (longitudinal/lateral) and motorcycle lean angle can be reported no matter
 * how the phone is mounted.
 *
 *  - "Down" axis: negated low-pass filtered accelerometer (Android reports +g pointing UP
 *    at rest, so gravity points the opposite way).
 *  - "Forward" axis: when GNSS reports acceleration/braking above a threshold, the
 *    horizontal component of device acceleration is correlated with the sign of the
 *    speed change and accumulated. Driving one straight with one firm brake/accel is
 *    enough to converge.
 *
 * NOTE: the UKF itself does NOT need this — IMU accel is rotated to NED via the
 * orientation sensor. This is for display/telemetry only.
 */
class MountCalibrator {

    // Gravity low-pass (device frame)
    private val grav = DoubleArray(3)
    private var gravInit = false

    // Forward direction accumulator (device frame, horizontal plane)
    private val fwd = DoubleArray(3)
    private var fwdWeight = 0.0

    @Volatile var calibrated = false
        private set
    @Volatile var progress = 0f // 0..1
        private set

    /** Device->vehicle rotation, row-major: rows = vehicle X (fwd), Y (right), Z (down). */
    val r = DoubleArray(9).also { it[0] = 1.0; it[4] = 1.0; it[8] = 1.0 }

    fun onAccel(ax: Double, ay: Double, az: Double) {
        if (!gravInit) {
            grav[0] = ax; grav[1] = ay; grav[2] = az; gravInit = true
        } else {
            val k = 0.02
            grav[0] += k * (ax - grav[0])
            grav[1] += k * (ay - grav[1])
            grav[2] += k * (az - grav[2])
        }
    }

    /**
     * Feed a GNSS-derived longitudinal acceleration (m/s^2, + = speeding up) together
     * with the concurrent gravity-removed device-frame acceleration.
     */
    fun onLongitudinalSample(gnssAccel: Double, linDev: DoubleArray) {
        if (abs(gnssAccel) < 1.5) return // need a firm accel/brake event
        // Project device accel onto the plane perpendicular to gravity
        val g = norm(grav) ?: return
        val dot = linDev[0] * g[0] + linDev[1] * g[1] + linDev[2] * g[2]
        val h = doubleArrayOf(linDev[0] - dot * g[0], linDev[1] - dot * g[1], linDev[2] - dot * g[2])
        val sign = if (gnssAccel > 0) 1.0 else -1.0
        val w = abs(gnssAccel)
        fwd[0] += sign * w * h[0]; fwd[1] += sign * w * h[1]; fwd[2] += sign * w * h[2]
        fwdWeight += w
        progress = (fwdWeight / 30.0).coerceAtMost(1.0).toFloat()
        if (fwdWeight > 30.0) rebuild()
    }

    private fun rebuild() {
        val down = gravityDown() ?: return         // vehicle +Z (down) in device frame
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
        fwd.fill(0.0); fwdWeight = 0.0; calibrated = false; progress = 0f
    }

    /** Rotate a device-frame vector into the vehicle frame [fwd, right, down]. */
    fun toVehicle(v: DoubleArray) = doubleArrayOf(
        r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
        r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
        r[6] * v[0] + r[7] * v[1] + r[8] * v[2]
    )

    /**
     * Lean angle (deg) for motorcycles: angle between current gravity direction and the
     * calibrated vehicle "down" axis, signed by the lateral component (+ = right lean).
     */
    fun leanAngleDeg(): Double {
        if (!calibrated) return 0.0
        val g = gravityDown() ?: return 0.0
        val gv = toVehicle(g)
        val cosA = gv[2].coerceIn(-1.0, 1.0)
        val a = Math.toDegrees(acos(cosA))
        return if (atan2(gv[1], gv[2]) >= 0) a else -a
    }

    /** Unit gravity direction (towards the ground) in device frame. */
    private fun gravityDown() = norm(grav)?.let { doubleArrayOf(-it[0], -it[1], -it[2]) }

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
