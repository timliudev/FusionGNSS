package com.fusiongnss.fusion

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.GnssStatus
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import com.google.android.gms.location.FusedLocationProviderClient
import com.google.android.gms.location.LocationCallback
import com.google.android.gms.location.LocationRequest
import com.google.android.gms.location.LocationResult
import com.google.android.gms.location.LocationServices
import com.google.android.gms.location.Priority
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlin.math.atan2
import kotlin.math.sqrt

data class FusionState(
    val hasFix: Boolean = false,
    val lat: Double = 0.0,
    val lon: Double = 0.0,
    val altMsl: Double = 0.0,
    val geoidSep: Double = 0.0,
    val speedMs: Double = 0.0,
    val courseDeg: Double = 0.0,
    val hdop: Double = 99.9,
    val satsUsed: Int = 0,
    val gForceLong: Double = 0.0,
    val gForceLat: Double = 0.0,
    val leanDeg: Double = 0.0,
    val mountCalibrated: Boolean = false,
    val mountProgress: Float = 0f,
    val imuRateHz: Double = 0.0,
    val gnssRateHz: Double = 0.0,
    val timeMs: Long = 0L,
)

/**
 * The fusion core: GNSS (FusedLocationProvider, ~1 Hz from the HAL) + IMU (100-200 Hz)
 * through a 6-state UKF. Call [snapshot] from the output ticker at any rate up to the
 * IMU rate — between GNSS fixes the position is IMU-propagated, not interpolated.
 */
class FusionEngine(
    private val context: Context,
    useFSensor: Boolean,
    private val useGpsProvider: Boolean, // raw LocationManager GPS_PROVIDER instead of Fused
) : SensorEventListener {

    private val sm = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val lm = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
    private val fused: FusedLocationProviderClient =
        LocationServices.getFusedLocationProviderClient(context)

    private val orientation: OrientationProvider =
        if (useFSensor) FSensorOrientation(context) else RotationVectorOrientation(context)

    private val ukf = Ukf()
    private val calibrator = MountCalibrator()
    private var geo: Geo? = null

    private val thread = HandlerThread("fusion").apply { start() }
    private val handler = Handler(thread.looper)

    private val _state = MutableStateFlow(FusionState())
    val state: StateFlow<FusionState> = _state

    private val rotMat = FloatArray(9)
    private var lastImuNs = 0L
    private var lastCourse = 0.0
    private var lastGnssSpeed = 0.0
    private var lastGnssTimeMs = 0L
    private var satsUsed = 0
    private var geoidSep = 0.0
    private var lastLinDev = DoubleArray(3)

    // rate measurement
    private var imuCount = 0; private var imuRate = 0.0; private var imuWindowStart = 0L
    private var gnssCount = 0; private var gnssRate = 0.0; private var gnssWindowStart = 0L

    private val gnssStatusCallback = object : GnssStatus.Callback() {
        override fun onSatelliteStatusChanged(status: GnssStatus) {
            var used = 0
            for (i in 0 until status.satelliteCount) if (status.usedInFix(i)) used++
            satsUsed = used
        }
    }

    private val locationCallback = object : LocationCallback() {
        override fun onLocationResult(result: LocationResult) {
            result.lastLocation?.let { onGnss(it) }
        }
    }

    private val gpsListener = LocationListener { loc -> onGnss(loc) }

    // GNSS time anchor: NMEA timestamps are GNSS UTC, extrapolated with the monotonic
    // clock between fixes (System.currentTimeMillis() can drift / be user-set).
    @Volatile private var gnssUtcAtFixMs = 0L
    @Volatile private var elapsedAtFixMs = 0L

    /** Current UTC time per the GNSS clock; falls back to system time before first fix. */
    fun utcNowMs(): Long =
        if (gnssUtcAtFixMs == 0L) System.currentTimeMillis()
        else gnssUtcAtFixMs + (SystemClock.elapsedRealtime() - elapsedAtFixMs)

    @SuppressLint("MissingPermission")
    fun start() {
        orientation.start()
        sm.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION)?.let {
            sm.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST, handler)
        }
        sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let {
            sm.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME, handler)
        }
        if (useGpsProvider) {
            // Raw chipset fixes, no Fused smoothing — lowest latency, exactly what the HAL gives
            lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 0L, 0f, gpsListener, thread.looper)
        } else {
            val req = LocationRequest.Builder(Priority.PRIORITY_HIGH_ACCURACY, 200L)
                .setMinUpdateIntervalMillis(0L)
                .build()
            fused.requestLocationUpdates(req, locationCallback, thread.looper)
        }
        lm.registerGnssStatusCallback(gnssStatusCallback, handler)
    }

    fun stop() {
        orientation.stop()
        sm.unregisterListener(this)
        if (useGpsProvider) lm.removeUpdates(gpsListener)
        else fused.removeLocationUpdates(locationCallback)
        lm.unregisterGnssStatusCallback(gnssStatusCallback)
        thread.quitSafely()
    }

    fun resetMountCalibration() = calibrator.resetForward()

    override fun onSensorChanged(e: SensorEvent) {
        when (e.sensor.type) {
            Sensor.TYPE_ACCELEROMETER ->
                calibrator.onAccel(e.values[0].toDouble(), e.values[1].toDouble(), e.values[2].toDouble())
            Sensor.TYPE_LINEAR_ACCELERATION -> onImu(e)
        }
    }

    override fun onAccuracyChanged(s: Sensor?, a: Int) {}

    private fun onImu(e: SensorEvent) {
        val now = e.timestamp
        if (lastImuNs != 0L && geo != null && orientation.getRotationMatrix(rotMat)) {
            val dt = (now - lastImuNs) * 1e-9
            // Device frame -> world ENU via rotation matrix, then ENU -> NED
            val ax = e.values[0]; val ay = e.values[1]; val az = e.values[2]
            val east = rotMat[0] * ax + rotMat[1] * ay + rotMat[2] * az
            val north = rotMat[3] * ax + rotMat[4] * ay + rotMat[5] * az
            val up = rotMat[6] * ax + rotMat[7] * ay + rotMat[8] * az
            ukf.predict(doubleArrayOf(north.toDouble(), east.toDouble(), -up.toDouble()), dt)
            publish()
        }
        lastLinDev = doubleArrayOf(e.values[0].toDouble(), e.values[1].toDouble(), e.values[2].toDouble())
        lastImuNs = now

        imuCount++
        val ms = System.currentTimeMillis()
        if (ms - imuWindowStart >= 1000) {
            imuRate = imuCount * 1000.0 / (ms - imuWindowStart).coerceAtLeast(1)
            imuCount = 0; imuWindowStart = ms
        }
    }

    private fun onGnss(loc: Location) {
        // Anchor NMEA time to the GNSS clock
        if (loc.time > 0) {
            gnssUtcAtFixMs = loc.time
            elapsedAtFixMs = loc.elapsedRealtimeNanos / 1_000_000
        }
        val g = geo ?: Geo(loc.latitude, loc.longitude, loc.altitude).also {
            geo = it
            ukf.reset(
                doubleArrayOf(0.0, 0.0, 0.0),
                velOf(loc),
                (loc.accuracy * loc.accuracy).toDouble().coerceAtLeast(1.0),
                4.0
            )
        }
        val pos = g.toNed(loc.latitude, loc.longitude, loc.altitude)
        val vel = velOf(loc)
        val rPos = (loc.accuracy * loc.accuracy).toDouble().coerceAtLeast(1.0)
        val rVel = if (loc.hasSpeedAccuracy())
            (loc.speedAccuracyMetersPerSecond * loc.speedAccuracyMetersPerSecond).toDouble().coerceAtLeast(0.01)
        else 1.0
        ukf.update(doubleArrayOf(pos[0], pos[1], pos[2], vel[0], vel[1], vel[2]), rPos, rVel)

        // Mount calibration: GNSS longitudinal accel vs device accel
        val tMs = loc.elapsedRealtimeNanos / 1_000_000
        if (lastGnssTimeMs != 0L) {
            val dts = (tMs - lastGnssTimeMs) / 1000.0
            if (dts in 0.05..3.0) {
                val gnssAcc = (loc.speed - lastGnssSpeed) / dts
                calibrator.onLongitudinalSample(gnssAcc, lastLinDev)
            }
        }
        lastGnssSpeed = loc.speed.toDouble()
        lastGnssTimeMs = tMs

        gnssCount++
        val ms = System.currentTimeMillis()
        if (ms - gnssWindowStart >= 2000) {
            gnssRate = gnssCount * 1000.0 / (ms - gnssWindowStart).coerceAtLeast(1)
            gnssCount = 0; gnssWindowStart = ms
        }
        publish()
    }

    private fun velOf(loc: Location): DoubleArray {
        val b = Math.toRadians(loc.bearing.toDouble())
        val s = loc.speed.toDouble()
        return doubleArrayOf(s * Math.cos(b), s * Math.sin(b), 0.0)
    }

    private fun publish() {
        val g = geo ?: return
        val x = ukf.x
        val lla = g.toLla(x[0, 0], x[1, 0], x[2, 0])
        val vn = x[3, 0]; val ve = x[4, 0]
        val speed = sqrt(vn * vn + ve * ve)
        if (speed > 1.0) lastCourse = (Math.toDegrees(atan2(ve, vn)) + 360.0) % 360.0
        val gVeh = calibrator.toVehicle(lastLinDev)
        _state.value = FusionState(
            hasFix = true,
            lat = lla[0], lon = lla[1], altMsl = lla[2],
            geoidSep = geoidSep,
            speedMs = speed, courseDeg = lastCourse,
            hdop = sqrt(ukf.p[0, 0].coerceAtLeast(0.0)) / 5.0 + 0.5,
            satsUsed = satsUsed,
            gForceLong = gVeh[0] / 9.80665,
            gForceLat = gVeh[1] / 9.80665,
            leanDeg = calibrator.leanAngleDeg(),
            mountCalibrated = calibrator.calibrated,
            mountProgress = calibrator.progress,
            imuRateHz = imuRate, gnssRateHz = gnssRate,
            timeMs = utcNowMs(),
        )
    }
}
