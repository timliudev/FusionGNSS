package com.fusiongnss.fusion

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import com.kircherelectronics.fsensor.observer.SensorSubject
import com.kircherelectronics.fsensor.sensor.gyroscope.KalmanGyroscopeSensor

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
            System.arraycopy(e.values, 0, quat, 0, minOf(4, e.values.size))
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

class FSensorOrientation(context: Context) : OrientationProvider {
    private val sensor = KalmanGyroscopeSensor(context)
    private val quat = FloatArray(4) // FSensor delivers [x, y, z, w]? -> values are azimuth/pitch/roll quaternion components
    @Volatile private var ready = false

    private val observer = SensorSubject.SensorObserver { values ->
        synchronized(quat) {
            System.arraycopy(values, 0, quat, 0, minOf(4, values.size))
            ready = true
        }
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
        if (!ready) return false
        synchronized(quat) { SensorManager.getRotationMatrixFromVector(out, quat) }
        return true
    }
}
