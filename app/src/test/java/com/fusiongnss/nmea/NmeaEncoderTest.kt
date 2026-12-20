package com.fusiongnss.nmea

import com.fusiongnss.fusion.FusionState
import org.junit.Assert.*
import org.junit.Test

class NmeaEncoderTest {
    private val st = FusionState(
        hasFix = true, lat = 25.0330, lon = 121.5654, altMsl = 10.0, geoidSep = 19.0,
        speedMs = 10.0, courseDeg = 90.0, hdop = 1.0, satsUsed = 12,
        timeMs = 1_700_000_000_000L
    )

    private fun verify(s: String) {
        assertTrue(s.startsWith("$"))
        assertTrue(s.endsWith("\r\n"))
        val star = s.indexOf('*')
        val body = s.substring(1, star)
        var c = 0
        for (ch in body) c = c xor ch.code
        assertEquals("%02X".format(c), s.substring(star + 1, star + 3))
        assertEquals(star + 3 + 2, s.length)
    }

    @Test fun ggaChecksum() { verify(NmeaEncoder.gga(st)) }
    @Test fun rmcChecksum() { verify(NmeaEncoder.rmc(st)) }
    @Test fun vtgChecksum() { verify(NmeaEncoder.vtg(st)) }
    @Test fun gsaChecksum() { verify(NmeaEncoder.gsa(st)) }

    @Test fun ggaFields() {
        val f = NmeaEncoder.gga(st).substringBefore('*').split(',')
        assertEquals("\$GPGGA", f[0])
        assertEquals("2501.9800", f[2]); assertEquals("N", f[3])
        assertEquals("12133.9240", f[4]); assertEquals("E", f[5])
        assertEquals("1", f[6])
    }

    @Test fun rmcStatusAndHemisphere() {
        val f = NmeaEncoder.rmc(st.copy(hasFix = false, lat = -10.5, lon = -70.25)).substringBefore('*').split(',')
        assertEquals("V", f[2]); assertEquals("S", f[4]); assertEquals("W", f[6])
    }
}
