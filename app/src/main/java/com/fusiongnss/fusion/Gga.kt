package com.fusiongnss.fusion

import kotlin.math.abs

/**
 * Geoid separation (field 11, metres) from a receiver's raw GGA sentence, or null if the
 * sentence is something else, has no fix, or leaves the field empty.
 */
fun parseGeoidSep(sentence: String): Double? {
    val f = sentence.trim().split(',')
    if (f.size < 12 || !f[0].startsWith("$") || !f[0].endsWith("GGA")) return null
    if (f[6].isEmpty() || f[6] == "0") return null
    return f[11].toDoubleOrNull()?.takeIf { abs(it) < 150.0 }
}
