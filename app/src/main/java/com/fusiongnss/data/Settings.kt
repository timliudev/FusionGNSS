package com.fusiongnss.data

import android.content.Context
import androidx.datastore.preferences.core.booleanPreferencesKey
import androidx.datastore.preferences.core.edit
import androidx.datastore.preferences.core.intPreferencesKey
import androidx.datastore.preferences.preferencesDataStore
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.map

private val Context.dataStore by preferencesDataStore(name = "settings")

data class AppSettings(
    val port: Int = 5555,
    val localhostOnly: Boolean = true,
    val outputRateHz: Int = 10,        // 1..25
    val logToFile: Boolean = false,
    val useFSensor: Boolean = false,   // KalebKE/FSensor Kalman orientation instead of ROTATION_VECTOR
    val sendVtg: Boolean = false,
    val sendGsa: Boolean = false,
)

class SettingsRepository(private val context: Context) {
    private object K {
        val PORT = intPreferencesKey("port")
        val LOCALHOST = booleanPreferencesKey("localhost_only")
        val RATE = intPreferencesKey("rate_hz")
        val LOG = booleanPreferencesKey("log_to_file")
        val FSENSOR = booleanPreferencesKey("use_fsensor")
        val VTG = booleanPreferencesKey("send_vtg")
        val GSA = booleanPreferencesKey("send_gsa")
    }

    val settings: Flow<AppSettings> = context.dataStore.data.map { p ->
        AppSettings(
            port = p[K.PORT] ?: 5555,
            localhostOnly = p[K.LOCALHOST] ?: true,
            outputRateHz = (p[K.RATE] ?: 10).coerceIn(1, 25),
            logToFile = p[K.LOG] ?: false,
            useFSensor = p[K.FSENSOR] ?: false,
            sendVtg = p[K.VTG] ?: false,
            sendGsa = p[K.GSA] ?: false,
        )
    }

    suspend fun update(s: AppSettings) {
        context.dataStore.edit { p ->
            p[K.PORT] = s.port
            p[K.LOCALHOST] = s.localhostOnly
            p[K.RATE] = s.outputRateHz
            p[K.LOG] = s.logToFile
            p[K.FSENSOR] = s.useFSensor
            p[K.VTG] = s.sendVtg
            p[K.GSA] = s.sendGsa
        }
    }
}
