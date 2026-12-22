package com.fusiongnss.nmea

import android.content.Context
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/** Writes NMEA sentences to Android/data/<pkg>/files/logs/nmea_yyyyMMdd_HHmmss.log */
class NmeaLogger(context: Context) {
    private val dir = File(context.getExternalFilesDir(null), "logs").apply { mkdirs() }
    private var writer: BufferedWriter? = null
    var currentFile: File? = null
        private set

    @Synchronized
    fun start() {
        if (writer != null) return
        val name = "nmea_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date()) + ".log"
        currentFile = File(dir, name)
        // Append: a stop/start within the same second reuses the name and must not truncate it.
        writer = BufferedWriter(FileWriter(currentFile, true))
    }

    @Synchronized
    fun write(data: String) {
        writer?.let {
            runCatching {
                it.write(data)
                it.flush()
            }
        }
    }

    @Synchronized
    fun stop() {
        runCatching { writer?.close() }
        writer = null
        currentFile = null
    }
}
