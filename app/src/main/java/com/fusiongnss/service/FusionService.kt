package com.fusiongnss.service

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.os.Binder
import android.os.Build
import android.os.IBinder
import android.os.PowerManager
import com.fusiongnss.MainActivity
import com.fusiongnss.data.AppSettings
import com.fusiongnss.data.SettingsRepository
import com.fusiongnss.fusion.FusionEngine
import com.fusiongnss.fusion.FusionState
import com.fusiongnss.nmea.NmeaEncoder
import com.fusiongnss.nmea.NmeaLogger
import com.fusiongnss.nmea.NmeaTcpServer
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.util.Locale

/**
 * Foreground (location-type) service hosting the fusion engine, the NMEA output ticker
 * and the TCP server, so RaceChrono keeps receiving data with the screen off or the
 * app in the background. The notification shows current rate and position.
 */
class FusionService : Service() {

    inner class LocalBinder : Binder() {
        val service get() = this@FusionService
    }

    private val binder = LocalBinder()
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)

    private var engine: FusionEngine? = null
    val tcpServer = NmeaTcpServer(scope)
    private val logger by lazy { NmeaLogger(this) }
    private var wakeLock: PowerManager.WakeLock? = null

    private val _fusionState = MutableStateFlow(FusionState())
    val fusionState: StateFlow<FusionState> = _fusionState
    private val _running = MutableStateFlow(false)
    val running: StateFlow<Boolean> = _running
    private val _outputRate = MutableStateFlow(0.0)
    val outputRate: StateFlow<Double> = _outputRate

    private var settings = AppSettings()

    // Touched on the main thread only
    private var startJob: Job? = null
    private var collectJob: Job? = null
    private var tickerJob: Job? = null
    private val tickLock = Any() // no tick runs once stopFusion() has returned

    override fun onBind(intent: Intent?): IBinder = binder

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent?.action == ACTION_STOP) {
            stopFusion()
            stopForeground(STOP_FOREGROUND_REMOVE) // stopSelf() alone keeps a still-bound service up
            stopSelf()
            return START_NOT_STICKY
        }
        startInForeground()
        // On Main, like stopFusion(): a stop while settings load cancels this before startFusion()
        startJob?.cancel()
        startJob = scope.launch(Dispatchers.Main) {
            settings = SettingsRepository(this@FusionService).settings.first()
            startFusion()
        }
        return START_STICKY
    }

    private fun startInForeground() {
        val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        nm.createNotificationChannel(
            NotificationChannel(CHANNEL_ID, "Fusion status", NotificationManager.IMPORTANCE_LOW)
        )
        startForeground(NOTIF_ID, buildNotification("Starting…"),
            ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION)
    }

    private fun buildNotification(text: String): Notification {
        val tap = PendingIntent.getActivity(
            this, 0, Intent(this, MainActivity::class.java),
            PendingIntent.FLAG_IMMUTABLE
        )
        val stop = PendingIntent.getService(
            this, 1, Intent(this, FusionService::class.java).setAction(ACTION_STOP),
            PendingIntent.FLAG_IMMUTABLE
        )
        return Notification.Builder(this, CHANNEL_ID)
            .setSmallIcon(android.R.drawable.ic_menu_mylocation)
            .setContentTitle("FusionGNSS running")
            .setContentText(text)
            .setContentIntent(tap)
            .setOngoing(true)
            .addAction(Notification.Action.Builder(null, "Stop", stop).build())
            .build()
    }

    private fun startFusion() {
        if (_running.value) return
        _running.value = true

        val pm = getSystemService(Context.POWER_SERVICE) as PowerManager
        wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "fusiongnss:fusion")
            .apply { acquire() }

        val eng = FusionEngine(this, settings.useFSensor, settings.useGpsProvider)
        engine = eng
        eng.start()
        tcpServer.start(settings.localhostOnly, settings.port)
        if (settings.logToFile) logger.start()

        // Forward engine state out for the UI
        collectJob = scope.launch { eng.state.collect { _fusionState.value = it } }

        // Output ticker: 1-25 Hz NMEA generation
        tickerJob = scope.launch {
            val periodMs = (1000L / settings.outputRateHz).coerceAtLeast(40L)
            var sent = 0
            var windowStart = System.currentTimeMillis()
            var lastNotif = 0L
            var nextTick = android.os.SystemClock.elapsedRealtime()
            while (isActive) {
                synchronized(tickLock) {
                    if (!isActive) return@synchronized
                    val s = eng.state.value
                    if (s.hasFix) {
                        // Stamp with GNSS UTC extrapolated by the monotonic clock, not system time
                        val t = eng.utcNowMs()
                        val sb = StringBuilder()
                        sb.append(NmeaEncoder.gga(s.copy(timeMs = t)))
                        sb.append(NmeaEncoder.rmc(s.copy(timeMs = t)))
                        if (settings.sendVtg) sb.append(NmeaEncoder.vtg(s))
                        if (settings.sendGsa) sb.append(NmeaEncoder.gsa(s))
                        val out = sb.toString()
                        tcpServer.broadcast(out)
                        if (settings.logToFile) logger.write(out)
                        sent++
                    }
                    val now = System.currentTimeMillis()
                    if (now - windowStart >= 2000) {
                        _outputRate.value = sent * 1000.0 / (now - windowStart)
                        sent = 0; windowStart = now
                    }
                    if (now - lastNotif >= 1000) {
                        lastNotif = now
                        updateNotification(s)
                    }
                }
                // Absolute-deadline scheduling: one late tick doesn't shift the cadence
                nextTick += periodMs
                val wait = nextTick - android.os.SystemClock.elapsedRealtime()
                if (wait > 0) delay(wait) else nextTick = android.os.SystemClock.elapsedRealtime()
            }
        }
    }

    private fun updateNotification(s: FusionState) {
        val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        val text = if (s.hasFix) {
            String.format(
                Locale.US, "%.1f Hz | %.6f, %.6f | %d sats",
                _outputRate.value, s.lat, s.lon, s.satsUsed
            )
        } else "Waiting for GNSS fix…"
        nm.notify(NOTIF_ID, buildNotification(text))
    }

    private fun stopFusion() {
        startJob?.cancel()
        startJob = null
        synchronized(tickLock) { tickerJob?.cancel() }
        tickerJob = null
        collectJob?.cancel()
        collectJob = null
        _running.value = false
        engine?.stop()
        engine = null
        tcpServer.stop()
        logger.stop()
        wakeLock?.let { if (it.isHeld) it.release() }
        wakeLock = null
    }

    fun resetMountCalibration() = engine?.resetMountCalibration()

    override fun onDestroy() {
        stopFusion()
        scope.cancel()
        super.onDestroy()
    }

    companion object {
        const val CHANNEL_ID = "fusion_status"
        const val NOTIF_ID = 1
        const val ACTION_STOP = "com.fusiongnss.STOP"

        fun start(context: Context) =
            context.startForegroundService(Intent(context, FusionService::class.java))

        fun stop(context: Context) =
            context.startService(Intent(context, FusionService::class.java).setAction(ACTION_STOP))
    }
}
