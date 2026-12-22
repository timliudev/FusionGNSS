package com.fusiongnss.fusion

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.GeomagneticField
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.GnssStatus
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.location.OnNmeaMessageListener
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
import kotlin.math.abs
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
 * Android side of the fusion: feeds GNSS (FusedLocationProvider, ~1 Hz from the HAL) and
 * IMU (100-200 Hz) into [FusionCore], a 6-state UKF. Read [state] from the output ticker at any rate up to the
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

    private val core = FusionCore() // only touched on the fusion handler thread
    private val calibrator = MountCalibrator()

    private val thread = HandlerThread("fusion").apply { start() }
    private val handler = Handler(thread.looper)

    private val _state = MutableStateFlow(FusionState())
    val state: StateFlow<FusionState> = _state

    private val rotMat = FloatArray(9)
    private var sensorClockSkewNs: Long? = null
    private var lastGnssSpeed: Double? = null
    private var lastBearing: Double? = null
    private var lastGnssTimeMs = 0L
    private var satsUsed = 0
    private var declinationSet = false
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

    // The receiver's own GGA sentences carry the geoid separation that Location lacks
    private val nmeaListener = OnNmeaMessageListener { message, _ ->
        parseGeoidSep(message)?.let { core.geoidSep = it }
    }

    // Keeps the output moving when there are no usable IMU samples
    private val coastTicker = object : Runnable {
        override fun run() {
            if (core.tick(SystemClock.elapsedRealtimeNanos())) publish()
            handler.postDelayed(this, 40L)
        }
    }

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
        lm.addNmeaListener(nmeaListener, handler)
        handler.post(coastTicker)
    }

    fun stop() {
        orientation.stop()
        sm.unregisterListener(this)
        if (useGpsProvider) lm.removeUpdates(gpsListener)
        else fused.removeLocationUpdates(locationCallback)
        lm.unregisterGnssStatusCallback(gnssStatusCallback)
        lm.removeNmeaListener(nmeaListener)
        handler.removeCallbacks(coastTicker)
        thread.quitSafely()
    }

    fun resetMountCalibration() { handler.post { calibrator.resetForward() } }

    override fun onSensorChanged(e: SensorEvent) {
        when (e.sensor.type) {
            Sensor.TYPE_ACCELEROMETER ->
                calibrator.onAccel(e.values[0].toDouble(), e.values[1].toDouble(), e.values[2].toDouble())
            Sensor.TYPE_LINEAR_ACCELERATION -> onImu(e)
        }
    }

    override fun onAccuracyChanged(s: Sensor?, a: Int) {}

    private fun onImu(e: SensorEvent) {
        // Sensor timestamps should share the elapsed-realtime base used by GNSS fixes;
        // correct for the rare device where they don't.
        val skew = sensorClockSkewNs
            ?: (SystemClock.elapsedRealtimeNanos() - e.timestamp)
                .let { if (abs(it) > 2_000_000_000L) it else 0L }
                .also { sensorClockSkewNs = it }
        lastLinDev = doubleArrayOf(e.values[0].toDouble(), e.values[1].toDouble(), e.values[2].toDouble())
        if (orientation.getRotationMatrix(rotMat)) {
            calibrator.onUp(rotMat[6].toDouble(), rotMat[7].toDouble(), rotMat[8].toDouble())
            core.onImu(e.timestamp + skew, lastLinDev[0], lastLinDev[1], lastLinDev[2], rotMat)
            publish()
        }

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
        if (!declinationSet) {
            core.declinationDeg = GeomagneticField(
                loc.latitude.toFloat(), loc.longitude.toFloat(), loc.altitude.toFloat(),
                utcNowMs()
            ).declination.toDouble()
            declinationSet = true
        }
        val speed = if (loc.hasSpeed()) loc.speed.toDouble() else null
        val bearing = if (loc.hasBearing()) loc.bearing.toDouble() else null
        core.onGnss(
            GnssFix(
                tNs = loc.elapsedRealtimeNanos,
                lat = loc.latitude, lon = loc.longitude,
                alt = if (loc.hasAltitude()) loc.altitude else null,
                speed = speed,
                bearing = bearing,
                accH = if (loc.hasAccuracy()) loc.accuracy.toDouble() else null,
                accV = if (loc.hasVerticalAccuracy()) loc.verticalAccuracyMeters.toDouble() else null,
                accSpeed = if (loc.hasSpeedAccuracy()) loc.speedAccuracyMetersPerSecond.toDouble() else null,
            ),
            SystemClock.elapsedRealtimeNanos()
        )

        // Mount calibration: GNSS longitudinal accel vs device accel
        val tMs = loc.elapsedRealtimeNanos / 1_000_000
        val prev = lastGnssSpeed
        if (speed != null && prev != null) {
            val dts = (tMs - lastGnssTimeMs) / 1000.0
            if (dts in 0.05..3.0) {
                val turn = if (bearing != null && lastBearing != null)
                    Math.toRadians((bearing - lastBearing!! + 540.0) % 360.0 - 180.0) else 0.0
                calibrator.onLongitudinalSample((speed - prev) / dts, lastLinDev, speed * turn / dts)
            }
        }
        lastGnssSpeed = speed
        lastBearing = bearing
        lastGnssTimeMs = tMs

        gnssCount++
        val ms = System.currentTimeMillis()
        if (ms - gnssWindowStart >= 2000) {
            gnssRate = gnssCount * 1000.0 / (ms - gnssWindowStart).coerceAtLeast(1)
            gnssCount = 0; gnssWindowStart = ms
        }
        publish()
    }

    private fun publish() {
        val est = core.estimate() ?: return
        val gVeh = calibrator.toVehicle(lastLinDev)
        _state.value = FusionState(
            hasFix = true,
            lat = est.lat, lon = est.lon, altMsl = est.altMsl,
            geoidSep = core.geoidSep,
            speedMs = est.speedMs, courseDeg = est.courseDeg,
            hdop = sqrt(est.posVarN.coerceAtLeast(0.0)) / 5.0 + 0.5,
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
