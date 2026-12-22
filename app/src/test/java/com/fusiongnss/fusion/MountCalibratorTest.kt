package com.fusiongnss.fusion

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

class MountCalibratorTest {

    private val g = 9.80665

    private fun vec(x: Double, y: Double, z: Double) = doubleArrayOf(x, y, z)

    /** [up] is what the accelerometer reads at rest, [fwd] is vehicle forward, both device frame. */
    private fun calibrate(up: DoubleArray, fwd: DoubleArray, gnssAccel: Double = 3.0): MountCalibrator {
        val c = MountCalibrator()
        c.onAccel(up[0] * g, up[1] * g, up[2] * g)
        val lin = DoubleArray(3) { fwd[it] * gnssAccel }
        repeat(15) { c.onLongitudinalSample(gnssAccel, lin) }
        assertTrue(c.calibrated)
        return c
    }

    private fun settle(c: MountCalibrator, x: Double, y: Double, z: Double) {
        repeat(2000) { c.onAccel(x, y, z) }
    }

    @Test
    fun flatPhoneTopForwardMapsDeviceAxesToVehicleAxes() {
        val c = calibrate(up = vec(0.0, 0.0, 1.0), fwd = vec(0.0, 1.0, 0.0))
        assertArrayEquals(vec(1.0, 0.0, 0.0), c.toVehicle(vec(0.0, 1.0, 0.0)), 1e-9)
        assertArrayEquals(vec(0.0, 1.0, 0.0), c.toVehicle(vec(1.0, 0.0, 0.0)), 1e-9)
        assertArrayEquals(vec(0.0, 0.0, -1.0), c.toVehicle(vec(0.0, 0.0, 1.0)), 1e-9)
    }

    @Test
    fun brakingGivesSameAxesAsAccelerating() {
        val c = calibrate(up = vec(0.0, 0.0, 1.0), fwd = vec(0.0, 1.0, 0.0), gnssAccel = -3.0)
        assertArrayEquals(vec(1.0, 0.0, 0.0), c.toVehicle(vec(0.0, 1.0, 0.0)), 1e-9)
        assertArrayEquals(vec(0.0, 1.0, 0.0), c.toVehicle(vec(1.0, 0.0, 0.0)), 1e-9)
    }

    @Test
    fun uprightPortraitMount() {
        // Screen faces the driver: device +Y up, -Z forward, +X right
        val c = calibrate(up = vec(0.0, 1.0, 0.0), fwd = vec(0.0, 0.0, -1.0))
        assertArrayEquals(vec(0.0, 1.0, 0.0), c.toVehicle(vec(1.0, 0.0, 0.0)), 1e-9)
        assertArrayEquals(vec(0.0, 0.0, 1.0), c.toVehicle(vec(0.0, -1.0, 0.0)), 1e-9)
    }

    /** World up in device axes for a flat, top-forward phone on a bike pitched then leaned. */
    private fun upWhen(leanDeg: Double, pitchDeg: Double = 0.0): DoubleArray {
        val l = Math.toRadians(leanDeg); val p = Math.toRadians(pitchDeg)
        return vec(-cos(p) * sin(l), sin(p), cos(p) * cos(l))
    }

    private fun MountCalibrator.up(v: DoubleArray) = onUp(v[0], v[1], v[2])

    private fun calibratedByOrientation(): MountCalibrator {
        val c = MountCalibrator()
        c.up(upWhen(0.0))
        repeat(15) { c.onLongitudinalSample(3.0, vec(0.0, 3.0, 0.0)) }
        assertTrue(c.calibrated)
        return c
    }

    @Test
    fun balancedTurnShowsRealLean() {
        val c = calibratedByOrientation()
        for (lean in listOf(45.0, -45.0)) {
            c.up(upWhen(lean))
            // Gravity + centripetal: the accelerometer reads along the bike's own vertical
            settle(c, 0.0, 0.0, g / cos(Math.toRadians(45.0)))
            assertEquals(lean, c.leanAngleDeg(), 1e-6)
        }
    }

    @Test
    fun pitchIsNotLean() {
        val c = calibratedByOrientation()
        c.up(upWhen(0.0, pitchDeg = 12.0))
        assertEquals(0.0, c.leanAngleDeg(), 1e-6)
        c.up(upWhen(-30.0, pitchDeg = -12.0))
        assertEquals(-30.0, c.leanAngleDeg(), 1e-6)
    }

    @Test
    fun brakingForceDoesNotTiltTheReference() {
        val c = MountCalibrator()
        c.up(upWhen(0.0))
        settle(c, 0.0, -8.0, g) // hard braking, as the raw accelerometer sees it
        repeat(5) { c.onLongitudinalSample(-8.0, vec(0.0, -8.0, 0.0)) }
        assertArrayEquals(vec(0.0, 0.0, 1.0), c.toVehicle(vec(0.0, 0.0, -1.0)), 1e-9)
    }

    @Test
    fun samplesTakenWhileCorneringAreIgnored() {
        val c = MountCalibrator()
        c.up(upWhen(40.0))
        repeat(50) { c.onLongitudinalSample(-3.0, vec(0.0, -3.0, 0.0), gnssLateral = 8.0) }
        assertFalse(c.calibrated)
        assertEquals(0f, c.progress, 0f)
    }

    @Test
    fun recalibrationForgetsTheOldMount() {
        val c = calibratedByOrientation()
        c.resetForward()
        c.onUp(0.0, 1.0, 0.0) // now upright, screen facing the rider
        repeat(15) { c.onLongitudinalSample(3.0, vec(0.0, 0.0, -3.0)) }
        assertEquals(0.0, c.leanAngleDeg(), 1e-6)
        assertArrayEquals(vec(0.0, 1.0, 0.0), c.toVehicle(vec(1.0, 0.0, 0.0)), 1e-9)
    }

    @Test
    fun leanAngleIsPositiveToTheRightAndNegativeToTheLeft() {
        val c = calibrate(up = vec(0.0, 0.0, 1.0), fwd = vec(0.0, 1.0, 0.0))
        assertEquals(0.0, c.leanAngleDeg(), 1e-6)
        val a = Math.toRadians(30.0)
        // Leaning right: world up shifts towards the device's left (-X)
        settle(c, -g * sin(a), 0.0, g * cos(a))
        assertEquals(30.0, c.leanAngleDeg(), 0.01)
        settle(c, g * sin(a), 0.0, g * cos(a))
        assertEquals(-30.0, c.leanAngleDeg(), 0.01)
    }
}
