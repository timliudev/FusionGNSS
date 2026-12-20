package com.fusiongnss.fusion

import org.junit.Assert.*
import org.junit.Test

class UkfTest {
    private fun trace(u: Ukf) = (0 until Ukf.N).sumOf { u.p[it, it] }

    @Test fun updateConvergesToMeasurement() {
        val u = Ukf()
        u.reset(doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(0.0, 0.0, 0.0), 100.0, 1.0)
        val z = doubleArrayOf(10.0, -5.0, 2.0, 0.0, 0.0, 0.0)
        repeat(20) { u.update(z, 1.0, 0.1) }
        assertEquals(10.0, u.x[0, 0], 0.05)
        assertEquals(-5.0, u.x[1, 0], 0.05)
        assertEquals(2.0, u.x[2, 0], 0.05)
    }

    @Test fun updateReducesCovariance() {
        val u = Ukf()
        u.reset(doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(0.0, 0.0, 0.0), 100.0, 1.0)
        val before = trace(u)
        u.update(DoubleArray(6), 1.0, 0.1)
        assertTrue(trace(u) < before)
    }

    @Test fun predictGrowsCovarianceAndMovesWithVelocity() {
        val u = Ukf()
        u.reset(doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(10.0, 0.0, 0.0), 1.0, 1.0)
        val before = trace(u)
        repeat(10) { u.predict(DoubleArray(3), 0.1) }
        assertEquals(10.0, u.x[0, 0], 1e-6)
        assertTrue(trace(u) > before)
    }

    @Test fun zuptDrivesVelocityToZero() {
        val u = Ukf()
        u.reset(doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(1.0, 1.0, 0.0), 1.0, 1.0)
        repeat(10) { u.zupt() }
        assertEquals(0.0, u.x[3, 0], 0.01)
        assertEquals(0.0, u.x[4, 0], 0.01)
    }
}
