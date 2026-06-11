package com.fusiongnss.nmea

import com.fusiongnss.fusion.FusionState
import java.util.Calendar
import java.util.Locale
import java.util.TimeZone
import kotlin.math.abs

/** NMEA 0183 sentence generation: GGA + RMC always, VTG/GSA optional. */
object NmeaEncoder {

    private fun checksum(body: String): String {
        var c = 0
        for (ch in body) c = c xor ch.code
        return String.format(Locale.US, "%02X", c)
    }

    private fun sentence(body: String) = "\$$body*${checksum(body)}\r\n"

    private fun latStr(lat: Double): Pair<String, String> {
        val a = abs(lat)
        val deg = a.toInt()
        val min = (a - deg) * 60.0
        return String.format(Locale.US, "%02d%07.4f", deg, min) to if (lat >= 0) "N" else "S"
    }

    private fun lonStr(lon: Double): Pair<String, String> {
        val a = abs(lon)
        val deg = a.toInt()
        val min = (a - deg) * 60.0
        return String.format(Locale.US, "%03d%07.4f", deg, min) to if (lon >= 0) "E" else "W"
    }

    private fun timeStr(cal: Calendar) = String.format(
        Locale.US, "%02d%02d%02d.%02d",
        cal.get(Calendar.HOUR_OF_DAY), cal.get(Calendar.MINUTE), cal.get(Calendar.SECOND),
        cal.get(Calendar.MILLISECOND) / 10
    )

    fun gga(s: FusionState): String {
        val cal = Calendar.getInstance(TimeZone.getTimeZone("UTC")).apply { timeInMillis = s.timeMs }
        val (lat, ns) = latStr(s.lat)
        val (lon, ew) = lonStr(s.lon)
        val body = String.format(
            Locale.US,
            "GPGGA,%s,%s,%s,%s,%s,%d,%02d,%.1f,%.1f,M,%.1f,M,,",
            timeStr(cal), lat, ns, lon, ew,
            if (s.hasFix) 1 else 0, s.satsUsed, s.hdop, s.altMsl, s.geoidSep
        )
        return sentence(body)
    }

    fun rmc(s: FusionState): String {
        val cal = Calendar.getInstance(TimeZone.getTimeZone("UTC")).apply { timeInMillis = s.timeMs }
        val (lat, ns) = latStr(s.lat)
        val (lon, ew) = lonStr(s.lon)
        val date = String.format(
            Locale.US, "%02d%02d%02d",
            cal.get(Calendar.DAY_OF_MONTH), cal.get(Calendar.MONTH) + 1, cal.get(Calendar.YEAR) % 100
        )
        val body = String.format(
            Locale.US,
            "GPRMC,%s,%s,%s,%s,%s,%s,%.2f,%.1f,%s,,,A",
            timeStr(cal), if (s.hasFix) "A" else "V", lat, ns, lon, ew,
            s.speedMs * 1.943844, s.courseDeg, date
        )
        return sentence(body)
    }

    fun vtg(s: FusionState): String {
        val body = String.format(
            Locale.US,
            "GPVTG,%.1f,T,,M,%.2f,N,%.2f,K,A",
            s.courseDeg, s.speedMs * 1.943844, s.speedMs * 3.6
        )
        return sentence(body)
    }

    fun gsa(s: FusionState): String {
        val body = String.format(
            Locale.US,
            "GPGSA,A,%d,,,,,,,,,,,,,%.1f,%.1f,%.1f",
            if (s.hasFix) 3 else 1, s.hdop * 1.2, s.hdop, s.hdop * 1.5
        )
        return sentence(body)
    }
}
