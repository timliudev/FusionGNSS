package com.fusiongnss.fusion

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class OrientationTest {

    private fun rad(deg: Double) = Math.toRadians(deg).toFloat()

    private fun matrix(azimuth: Float, pitch: Float, roll: Float): FloatArray {
        val out = FloatArray(9)
        assertTrue(fsensorAnglesToMatrix(floatArrayOf(azimuth, pitch, roll), out))
        return out
    }

    @Test
    fun flatTopPointingEast() {
        // Columns are the device X, Y, Z axes expressed in East-North-Up
        assertArrayEquals(
            floatArrayOf(0f, 1f, 0f, -1f, 0f, 0f, 0f, 0f, 1f),
            matrix(rad(90.0), 0f, 0f), 1e-6f
        )
    }

    @Test
    fun uprightPortraitFacingNorth() {
        // pitch -90: device +Y is up, screen (+Z) faces south
        assertArrayEquals(
            floatArrayOf(1f, 0f, 0f, 0f, 0f, -1f, 0f, 1f, 0f),
            matrix(0f, rad(-90.0), rad(1e-3)), 1e-4f
        )
    }

    @Test
    fun rightEdgeDownHasNegativeFSensorRoll() {
        val c = cos(Math.toRadians(30.0)).toFloat()
        assertArrayEquals(
            floatArrayOf(c, 0f, 0.5f, 0f, 1f, 0f, -0.5f, 0f, c),
            matrix(0f, 0f, rad(-30.0)), 1e-6f
        )
    }

    @Test
    fun notReadyOrInvalidLeavesOutputUntouched() {
        val out = FloatArray(9) { 7f }
        assertFalse(fsensorAnglesToMatrix(floatArrayOf(0f, 0f, 0f), out))
        assertFalse(fsensorAnglesToMatrix(floatArrayOf(Float.NaN, 0f, 0f), out))
        assertArrayEquals(FloatArray(9) { 7f }, out, 0f)
    }

    @Test
    fun matchesQuaternionThroughLibraryAngleExtraction() {
        for (az in listOf(-150.0, -40.0, 25.0, 130.0)) {
            for (pitch in listOf(-70.0, -20.0, 35.0, 80.0)) {
                for (roll in listOf(-160.0, -45.0, 10.0, 100.0)) {
                    assertRoundTrip(az, pitch, roll, 1e-4f)
                }
            }
        }
    }

    @Test
    fun gimbalLockBranchKeepsHeading() {
        for (az in listOf(-150.0, -40.0, 25.0, 130.0)) {
            assertRoundTrip(az, -90.0, 0.0, 1e-4f)
            assertRoundTrip(az, 90.0, 0.0, 1e-4f)
        }
    }

    @Test
    fun rotationVectorWithoutScalarPartGetsItDerived() {
        val quat = floatArrayOf(9f, 9f, 9f, 9f)
        copyRotationVector(floatArrayOf(0f, 0f, 0.6f), quat)
        assertArrayEquals(floatArrayOf(0f, 0f, 0.6f, 0.8f), quat, 1e-6f)
        copyRotationVector(floatArrayOf(0.5f, 0.5f, 0.5f, -0.5f, 0.1f), quat)
        assertArrayEquals(floatArrayOf(0.5f, 0.5f, 0.5f, -0.5f), quat, 0f)
    }

    /** Pose (getOrientation convention, degrees) -> quaternion -> FSensor angles -> matrix. */
    private fun assertRoundTrip(azimuth: Double, pitch: Double, roll: Double, tol: Float) {
        val q = mul(
            mul(axis(2, -azimuth), axis(0, -pitch)),
            axis(1, roll)
        )
        val (w, x, y, z) = q
        val expected = doubleArrayOf(
            1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
            2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
            2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)
        )
        val out = FloatArray(9)
        assertTrue(fsensorAnglesToMatrix(libraryAngles(w, x, y, z), out))
        assertArrayEquals(
            "az=$azimuth pitch=$pitch roll=$roll",
            FloatArray(9) { expected[it].toFloat() }, out, tol
        )
    }

    /** Port of the FSensor v2.2 AngleUtils.getAngles bytecode. */
    private fun libraryAngles(w: Double, x: Double, y: Double, z: Double): FloatArray {
        val test = y * z + x * w
        val halfPi = Math.PI / 2
        if (test > 0.499) return floatArrayOf((2 * atan2(y, w)).toFloat(), (-halfPi).toFloat(), 0f)
        if (test < -0.499) return floatArrayOf((-2 * atan2(y, w)).toFloat(), halfPi.toFloat(), 0f)
        return floatArrayOf(
            (-atan2(2 * z * w - 2 * y * x, 1 - 2 * z * z - 2 * x * x)).toFloat(),
            (-asin(2 * test)).toFloat(),
            (-atan2(2 * y * w - 2 * z * x, 1 - 2 * y * y - 2 * x * x)).toFloat()
        )
    }

    private fun axis(i: Int, deg: Double): DoubleArray {
        val h = Math.toRadians(deg) / 2
        return DoubleArray(4).also { it[0] = cos(h); it[i + 1] = sin(h) }
    }

    private fun mul(a: DoubleArray, b: DoubleArray): DoubleArray {
        val r = doubleArrayOf(
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]
        )
        val n = sqrt(r.sumOf { it * it })
        return DoubleArray(4) { r[it] / n }
    }
}
