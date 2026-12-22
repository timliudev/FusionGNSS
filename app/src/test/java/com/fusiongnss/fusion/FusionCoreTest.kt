package com.fusiongnss.fusion

import com.fusiongnss.fusion.DriveSim.Companion.END
import com.fusiongnss.fusion.DriveSim.Companion.maxExtraStep
import com.fusiongnss.fusion.DriveSim.Companion.rms
import com.fusiongnss.fusion.DriveSim.Companion.span
import org.junit.Assert.*
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

class FusionCoreTest {
    private val nominal by lazy { DriveSim().run(CoreTarget()) }
    private fun east(f: GnssFix, m: Double) =
        f.copy(lon = f.lon + Geo(f.lat, f.lon, 0.0).toLla(0.0, m, 0.0)[1] - f.lon)
    private fun lag(s: List<DriveSim.Sample>) = span(s, 30.0, 47.0).map { it.along }.average()

    @Test fun steadySpeedHasNoLag() {
        println("NOMINAL " + DriveSim.summary(nominal))
        assertEquals(0.0, lag(nominal), 1.0)
    }

    @Test fun positionRmsIsWithinGnssNoise() = assertTrue(rms(span(nominal, 5.0, END)) < 2.0)

    @Test fun outputNeverJumps() = assertTrue(maxExtraStep(span(nominal, 5.0, END)) < 0.15)

    @Test fun standstillSettlesAndStaysPut() {
        val still = span(nominal, 95.0, END)
        assertTrue(still.all { it.speed == 0.0 })
        assertTrue(still.all { hypot(it.outN - still[0].outN, it.outE - still[0].outE) < 1.5 })
        assertTrue(still.last().error < 1.5)
        assertTrue(maxExtraStep(still) < 0.02) // no GNSS wander passed through as jumps
    }

    @Test fun leavesStationaryPromptly() {
        val t = CoreTarget()
        var at = 0.0
        var i = 0
        val spy = object : SimTarget by t {
            override fun imu(tNs: Long, a: DoubleArray, rot: FloatArray) {
                t.imu(tNs, a, rot)
                val s = i++ / 100.0
                if (s > 10.0 && at == 0.0 && !t.core.stationary) at = s
                if (s == 9.0) assertTrue(t.core.stationary)
            }
        }
        DriveSim().run(spy)
        assertTrue("left at $at", at in 10.0..10.1)
    }

    @Test fun singleOutlierIsSuppressed() {
        val s = DriveSim(alter = { t, f -> if (t > 35.0 && t < 36.0) east(f, 50.0) else f }).run(CoreTarget())
        val worst = span(s, 35.0, 42.0).maxOf { it.error }
        println("OUTLIER worst err=%.2f m".format(worst))
        assertTrue(worst < 3.0)
    }

    @Test fun genuineOffsetIsAcceptedWithinAFewFixes() {
        val s = DriveSim(alter = { t, f -> if (t > 25.0) east(f, 40.0) else f }).run(CoreTarget())
        // truth as the receiver now sees it is 40 m further east
        val err = span(s, 34.0, 47.0).maxOf { hypot(it.outN - it.n, it.outE - it.e - 40.0) }
        println("OFFSET err 9 s after the step=%.2f m, max extra step=%.2f m".format(err, maxExtraStep(span(s, 24.0, 47.0))))
        assertTrue(err < 4.0)
        assertTrue(maxExtraStep(span(s, 24.0, 47.0)) < 0.4)
    }

    @Test fun recoversFromOutage() {
        val s = DriveSim(alter = { t, f -> if (t > 40.0 && t < 60.0) null else f }).run(CoreTarget())
        val worst = span(s, 40.0, 61.0).maxOf { it.error }
        val after = span(s, 66.0, 76.0).maxOf { it.error }
        println("OUTAGE worst=%.1f m, 6 s after=%.2f m, max extra step=%.2f m".format(worst, after, maxExtraStep(span(s, 40.0, 76.0))))
        assertTrue(after < 3.0)
        assertTrue(maxExtraStep(span(s, 40.0, 76.0)) < 1.0)
    }

    @Test fun missingFieldsDoNotCorruptTheEstimate() {
        var k = 0
        val t = CoreTarget()
        var worstAlt = 0.0
        val spy = object : SimTarget by t {
            override fun output() = t.output().also {
                t.core.estimate()?.let { e -> if (e.altMsl != 0.0) worstAlt = maxOf(worstAlt, abs(e.altMsl - 50.0)) }
            }
        }
        val s = DriveSim(alter = { _, f ->
            when (k++ % 4) {
                0 -> f.copy(alt = null, accV = null) // includes the very first fix
                1 -> f.copy(bearing = null)
                2 -> f.copy(speed = null, bearing = null, accSpeed = null)
                else -> f
            }
        }).run(spy)
        println("MISSING " + DriveSim.summary(s) + ", worst alt err=%.1f m".format(worstAlt))
        assertEquals(0.0, lag(s), 1.5)
        assertTrue(rms(span(s, 5.0, END)) < 2.5)
        assertTrue(worstAlt in 0.001..12.0)
        assertEquals(50.0, t.core.estimate()!!.altMsl, 4.0)
    }

    @Test fun followsGnssWithoutImu() {
        val s = DriveSim(imuOn = { false }).run(CoreTarget())
        println("NOIMU " + DriveSim.summary(s))
        assertEquals(0.0, lag(s), 1.5)
        assertTrue(rms(span(s, 20.0, 47.0)) < 2.5)
        assertTrue(s.last().error < 3.0)
    }

    @Test fun survivesImuGap() {
        val s = DriveSim(imuOn = { it < 30.0 || it > 45.0 }).run(CoreTarget())
        val worst = span(s, 30.0, 46.0).maxOf { it.error }
        println("IMUGAP worst err=%.2f m, max extra step=%.2f m".format(worst, maxExtraStep(span(s, 29.0, 47.0))))
        assertTrue(worst < 4.0)
    }

    @Test fun learnsBiasLargerThanTheStationaryThreshold() {
        val t = CoreTarget()
        val s = DriveSim(bias = doubleArrayOf(0.6, -0.4, 0.1)).run(t)
        println("BIGBIAS " + DriveSim.summary(s))
        assertTrue(t.core.stationary)
        assertEquals(0.0, lag(s), 1.0)
    }

    @Test fun compassErrorStaysBounded() {
        for ((deg, limit) in listOf(10.0 to 5.0, -10.0 to 5.0, 30.0 to 12.0, -30.0 to 12.0)) {
            val s = DriveSim(compassErrDeg = deg).run(CoreTarget())
            val worst = span(s, 5.0, END).maxOf { it.error }
            println("COMPASS %.0f deg worst err=%.2f m, RMS=%.2f m".format(deg, worst, rms(span(s, 5.0, END))))
            assertTrue("$deg deg: $worst", worst < limit)
        }
    }

    private fun parked(core: FusionCore, seconds: IntRange, fixes: Boolean) {
        val rot = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f)
        for (i in seconds.first * 100 until seconds.last * 100) {
            val now = DriveSim.T0 + i * 10_000_000L
            if (fixes && i % 100 == 0) core.onGnss(GnssFix(now, 24.0, 121.0, 50.0, 0.0, accH = 3.0), now)
            core.onImu(now, 0.0, 0.0, 0.0, rot)
        }
    }

    @Test fun stationaryNeedsARecentFix() {
        val core = FusionCore()
        parked(core, 0..10, fixes = true)
        assertTrue(core.stationary)
        parked(core, 10..14, fixes = false)
        assertFalse(core.stationary)
    }

    @Test fun duplicateOutOfOrderAndStaleFixesAreIgnored() {
        val core = FusionCore()
        parked(core, 0..10, fixes = true)
        val before = core.estimate()
        val now = DriveSim.T0 + 9_990_000_000L
        for (age in longArrayOf(990_000_000L, 3_000_000_000L, 8_000_000_000L)) {
            core.onGnss(GnssFix(now - age, 24.01, 121.01, 50.0, 30.0, 0.0, 3.0), now)
        }
        assertEquals(before, core.estimate())
    }

    @Test fun fixNewerThanTheLastImuSampleIsAccepted() {
        val core = FusionCore()
        parked(core, 0..10, fixes = true)
        val now = DriveSim.T0 + 10_100_000_000L
        core.onGnss(GnssFix(now, 24.0, 121.0, 50.0, 0.0, accH = 3.0), now)
        assertEquals(24.0, core.estimate()!!.lat, 1e-6)
    }

    @Test fun declinationRotatesImuAccelerationToTrueNorth() {
        val core = FusionCore().apply { declinationDeg = 10.0 }
        core.onGnss(GnssFix(DriveSim.T0, 24.0, 121.0, 50.0), DriveSim.T0)
        val rot = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f) // device y = magnetic north
        for (i in 1..200) core.onImu(DriveSim.T0 + i * 10_000_000L, 0.0, 2.0, 0.0, rot)
        assertEquals(10.0, core.estimate()!!.courseDeg, 0.5)
    }

    @Test fun lateDeliveredImuSamplesAreStillUsed() {
        val core = FusionCore()
        core.onGnss(GnssFix(DriveSim.T0, 24.0, 121.0, 50.0), DriveSim.T0)
        val rot = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f)
        for (i in 1..200) {
            val t = DriveSim.T0 + i * 10_000_000L
            core.onImu(t, 0.0, 2.0, 0.0, rot)
            if (i % 4 == 0) assertFalse(core.tick(t + 80_000_000L)) // 80 ms delivery latency
        }
        assertEquals(4.0, core.estimate()!!.speedMs, 0.2)
    }

    @Test fun parsesGeoidSeparationFromGga() {
        assertEquals(17.8, parseGeoidSep("\$GNGGA,061000.00,2400.0,N,12100.0,E,1,12,0.7,32.1,M,17.8,M,,*4A\r\n")!!, 1e-9)
        assertEquals(-29.5, parseGeoidSep("\$GPGGA,1,2,N,3,E,2,08,1.0,5.0,M,-29.5,M,,*00")!!, 1e-9)
        assertNull(parseGeoidSep("\$GPGGA,061000.00,,,,,0,00,99.9,,M,,M,,*66"))
        assertNull(parseGeoidSep("\$GPGGA,1,2,N,3,E,1,08,1.0,5.0,M,,M,,*00"))
        assertNull(parseGeoidSep("\$GPRMC,061000.00,A,2400.0,N,12100.0,E,0.0,0.0,221226,,,A*00"))
        assertNull(parseGeoidSep("garbage"))
    }
}
