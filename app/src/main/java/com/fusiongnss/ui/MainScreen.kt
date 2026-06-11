package com.fusiongnss.ui

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CenterAlignedTopAppBar
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Slider
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import com.fusiongnss.data.AppSettings
import com.fusiongnss.data.SettingsRepository
import com.fusiongnss.fusion.FusionState
import com.fusiongnss.service.FusionService
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch
import java.util.Locale

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun MainScreen(
    service: FusionService?,
    onStart: () -> Unit,
    onStop: () -> Unit,
) {
    val context = LocalContext.current
    val repo = remember { SettingsRepository(context) }
    val scope = rememberCoroutineScope()

    var settings by remember { mutableStateOf(AppSettings()) }
    var settingsLoaded by remember { mutableStateOf(false) }
    LaunchedEffect(Unit) {
        repo.settings.collect {
            if (!settingsLoaded) { settings = it; settingsLoaded = true }
        }
    }
    fun save(s: AppSettings) {
        settings = s
        scope.launch { repo.update(s) }
    }

    val running by (service?.running ?: remember { MutableStateFlow(false) }).collectAsState()
    val state by (service?.fusionState ?: remember { MutableStateFlow(FusionState()) }).collectAsState()
    val outRate by (service?.outputRate ?: zeroFlow()).collectAsState()
    val clients by (service?.tcpServer?.clientCount ?: remember { MutableStateFlow(0) }).collectAsState()
    val tcpError by (service?.tcpServer?.error ?: remember { MutableStateFlow<String?>(null) }).collectAsState()

    Scaffold(
        topBar = { CenterAlignedTopAppBar(title = { Text("FusionGNSS") }) }
    ) { pad ->
        Column(
            Modifier
                .padding(pad)
                .padding(horizontal = 16.dp)
                .fillMaxSize()
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            StatusCard(state, running, outRate, clients, tcpError)
            CalibrationCard(state, onReset = { service?.resetMountCalibration() })
            SettingsCard(settings, enabled = !running, onChange = ::save)

            Button(
                onClick = { if (running) onStop() else onStart() },
                modifier = Modifier.fillMaxWidth()
            ) {
                Text(if (running) "Stop" else "Start")
            }
            Spacer(Modifier.height(16.dp))
        }
    }
}

@Composable
private fun zeroFlow(): StateFlow<Double> = remember { MutableStateFlow(0.0) }

@Composable
private fun StatusCard(
    s: FusionState, running: Boolean, outRate: Double, clients: Int, tcpError: String?,
) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("Status", style = MaterialTheme.typography.titleMedium)
            StatusRow("Service", if (running) "Running" else "Stopped")
            StatusRow("Fix", if (s.hasFix) "3D (${s.satsUsed} sats)" else "No fix")
            StatusRow("Position", if (s.hasFix)
                String.format(Locale.US, "%.6f, %.6f", s.lat, s.lon) else "—")
            StatusRow("Altitude", String.format(Locale.US, "%.1f m", s.altMsl))
            StatusRow("Speed", String.format(Locale.US, "%.1f km/h", s.speedMs * 3.6))
            StatusRow("Course", String.format(Locale.US, "%.1f°", s.courseDeg))
            HorizontalDivider()
            StatusRow("Output rate", String.format(Locale.US, "%.1f Hz", outRate))
            StatusRow("IMU rate", String.format(Locale.US, "%.0f Hz", s.imuRateHz))
            StatusRow("GNSS rate", String.format(Locale.US, "%.1f Hz", s.gnssRateHz))
            StatusRow("TCP clients", "$clients")
            if (tcpError != null) {
                Text(tcpError, color = MaterialTheme.colorScheme.error,
                    style = MaterialTheme.typography.bodySmall)
            }
        }
    }
}

@Composable
private fun CalibrationCard(s: FusionState, onReset: () -> Unit) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text("Mount calibration", style = MaterialTheme.typography.titleMedium,
                    modifier = Modifier.weight(1f))
                TextButton(onClick = onReset) { Text("Reset") }
            }
            if (s.mountCalibrated) {
                StatusRow("Status", "Calibrated ✓")
                StatusRow("Long G", String.format(Locale.US, "%+.2f g", s.gForceLong))
                StatusRow("Lat G", String.format(Locale.US, "%+.2f g", s.gForceLat))
                StatusRow("Lean angle", String.format(Locale.US, "%+.1f°", s.leanDeg))
            } else {
                Text(
                    "Drive straight and brake/accelerate firmly once to auto-calibrate phone orientation.",
                    style = MaterialTheme.typography.bodySmall
                )
                LinearProgressIndicator(
                    progress = { s.mountProgress },
                    modifier = Modifier.fillMaxWidth()
                )
            }
        }
    }
}

@Composable
private fun SettingsCard(s: AppSettings, enabled: Boolean, onChange: (AppSettings) -> Unit) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Settings", style = MaterialTheme.typography.titleMedium)
            if (!enabled) {
                Text("Stop the service to change settings.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant)
            }

            Text("Output rate: ${s.outputRateHz} Hz")
            Slider(
                value = s.outputRateHz.toFloat(),
                onValueChange = { onChange(s.copy(outputRateHz = it.toInt().coerceIn(1, 25))) },
                valueRange = 1f..25f, steps = 23, enabled = enabled
            )

            OutlinedTextField(
                value = s.port.toString(),
                onValueChange = { v -> v.toIntOrNull()?.let { onChange(s.copy(port = it.coerceIn(1024, 65535))) } },
                label = { Text("TCP port") },
                enabled = enabled,
                singleLine = true,
                modifier = Modifier.fillMaxWidth()
            )

            ToggleRow("Localhost only (127.0.0.1)", s.localhostOnly, enabled) {
                onChange(s.copy(localhostOnly = it))
            }
            ToggleRow("Log NMEA to file", s.logToFile, enabled) {
                onChange(s.copy(logToFile = it))
            }
            ToggleRow("Use FSensor Kalman orientation", s.useFSensor, enabled) {
                onChange(s.copy(useFSensor = it))
            }
            ToggleRow("Raw GPS provider (skip Fused)", s.useGpsProvider, enabled) {
                onChange(s.copy(useGpsProvider = it))
            }
            HorizontalDivider()
            Text("Sentences: GGA + RMC always", style = MaterialTheme.typography.bodySmall)
            ToggleRow("Send VTG", s.sendVtg, enabled) { onChange(s.copy(sendVtg = it)) }
            ToggleRow("Send GSA", s.sendGsa, enabled) { onChange(s.copy(sendGsa = it)) }
        }
    }
}

@Composable
private fun ToggleRow(label: String, checked: Boolean, enabled: Boolean, onChange: (Boolean) -> Unit) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text(label, Modifier.weight(1f))
        Switch(checked = checked, onCheckedChange = onChange, enabled = enabled)
    }
}

@Composable
private fun StatusRow(label: String, value: String) {
    Row {
        Text(label, Modifier.weight(1f), color = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(value)
    }
}
