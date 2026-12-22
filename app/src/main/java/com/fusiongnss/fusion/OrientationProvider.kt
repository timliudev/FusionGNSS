package com.fusiongnss.fusion

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import com.kircherelectronics.fsensor.observer.SensorSubject
import com.kircherelectronics.fsensor.sensor.gyroscope.KalmanGyroscopeSensor
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Supplies a device->world rotation (as a 3x3 row-major matrix) so accelerometer
 * samples can be rotated into the navigation frame regardless of how the phone is
 * mounted. Two implementations: Android ROTATION_VECTOR (default) and FSensor's
 * Kalman-fused gyro/accel/mag orientation (KalebKE/FSensor).
 */
interface OrientationProvider {
    fun start()
    fun stop()
    /** Fills [out] (length 9) with the device->world rotation matrix. False until ready. */
    fun getRotationMatrix(out: FloatArray): Boolean
}

class RotationVectorOrientation(context: Context) : OrientationProvider, SensorEventListener {
    private val sm = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val sensor = sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
    private val quat = FloatArray(4)
    @Volatile private var ready = false

    override fun start() {
        sensor?.let { sm.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST) }
    }

    override fun stop() = sm.unregisterListener(this)

    override fun onSensorChanged(e: SensorEvent) {
        synchronized(quat) {
            copyRotationVector(e.values, quat)
            ready = true
        }
    }

    override fun onAccuracyChanged(s: Sensor?, a: Int) {}

    override fun getRotationMatrix(out: FloatArray): Boolean {
        if (!ready) return false
        synchronized(quat) { SensorManager.getRotationMatrixFromVector(out, quat) }
        return true
    }
}

/**
 * Copies a TYPE_ROTATION_VECTOR event into [quat] as [x, y, z, w]. If the event omits w,
 * it is derived from the unit-quaternion constraint.
 */
internal fun copyRotationVector(values: FloatArray, quat: FloatArray) {
    System.arraycopy(values, 0, quat, 0, minOf(4, values.size))
    if (values.size < 4) {
        val ww = 1f - quat[0] * quat[0] - quat[1] * quat[1] - quat[2] * quat[2]
        quat[3] = if (ww > 0f) sqrt(ww) else 0f
    }
}

class FSensorOrientation(context: Context) : OrientationProvider {
    private val sensor = KalmanGyroscopeSensor(context)
    // FSensor v2.2 delivers [azimuth, pitch, roll, sensorFrequencyHz], not a quaternion
    private val angles = FloatArray(3)

    private val observer = SensorSubject.SensorObserver { values ->
        synchronized(angles) { System.arraycopy(values, 0, angles, 0, 3) }
    }

    override fun start() {
        sensor.register(observer)
        sensor.start()
    }

    override fun stop() {
        sensor.stop()
        sensor.unregister(observer)
    }

    override fun getRotationMatrix(out: FloatArray): Boolean {
        synchronized(angles) { return fsensorAnglesToMatrix(angles, out) }
    }
}

private val HALF_PI_F = (Math.PI / 2).toFloat()

/**
 * Builds the device->world (ENU) row-major matrix from the angles emitted by FSensor v2.2
 * (AngleUtils.getAngles), in radians. Relative to SensorManager.getOrientation:
 * azimuth and pitch match, roll is negated. In its gimbal-lock branch (pitch reported as
 * exactly +/-PI/2 with roll 0) the azimuth sign is inverted as well.
 *
 * Returns false, leaving [out] untouched, for non-finite values or the all-zero array the
 * library emits before its first fusion step.
 */
internal fun fsensorAnglesToMatrix(angles: FloatArray, out: FloatArray): Boolean {
    if ((0..2).any { !angles[it].isFinite() }) return false
    if ((0..2).all { angles[it] == 0f }) return false
    val gimbalLock = abs(angles[1]) == HALF_PI_F && angles[2] == 0f
    val azimuth = (if (gimbalLock) -angles[0] else angles[0]).toDouble()
    val pitch = angles[1].toDouble()
    val roll = -angles[2].toDouble()

    val sa = sin(azimuth); val ca = cos(azimuth)
    val sp = sin(pitch); val cp = cos(pitch)
    val sr = sin(roll); val cr = cos(roll)

    out[0] = (ca * cr - sa * sp * sr).toFloat()
    out[1] = (sa * cp).toFloat()
    out[2] = (ca * sr + sa * sp * cr).toFloat()
    out[3] = (-sa * cr - ca * sp * sr).toFloat()
    out[4] = (ca * cp).toFloat()
    out[5] = (-sa * sr + ca * sp * cr).toFloat()
    out[6] = (-cp * sr).toFloat()
    out[7] = (-sp).toFloat()
    out[8] = (cp * cr).toFloat()
    return true
}
