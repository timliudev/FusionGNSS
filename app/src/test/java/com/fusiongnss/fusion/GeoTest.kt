package com.fusiongnss.fusion

import org.junit.Assert.*
import org.junit.Test

class GeoTest {
    @Test fun roundTrip() {
        val g = Geo(25.0, 121.5, 50.0)
        val lla = doubleArrayOf(25.001234, 121.504321, 63.5)
        val ned = g.toNed(lla[0], lla[1], lla[2])
        val back = g.toLla(ned[0], ned[1], ned[2])
        assertEquals(lla[0], back[0], 1e-6)
        assertEquals(lla[1], back[1], 1e-6)
        assertEquals(lla[2], back[2], 1e-6)
    }

    @Test fun originIsZero() {
        val g = Geo(25.0, 121.5, 50.0)
        val n = g.toNed(25.0, 121.5, 50.0)
        n.forEach { assertEquals(0.0, it, 1e-9) }
    }

    @Test fun northIsPositiveDownIsNegativeAlt() {
        val g = Geo(0.0, 0.0, 0.0)
        val n = g.toNed(0.001, 0.0, 10.0)
        assertTrue(n[0] > 100 && n[0] < 112)
        assertEquals(-10.0, n[2], 1e-9)
    }
}
