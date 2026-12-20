package com.fusiongnss.fusion

import org.junit.Assert.*
import org.junit.Test

class MatTest {
    private fun m(r: Int, c: Int, vararg v: Double) = Mat(r, c, v.copyOf())

    @Test fun multiply() {
        val p = m(2, 2, 1.0, 2.0, 3.0, 4.0) * m(2, 2, 5.0, 6.0, 7.0, 8.0)
        assertArrayEquals(doubleArrayOf(19.0, 22.0, 43.0, 50.0), p.a, 1e-12)
    }

    @Test fun transpose() {
        val t = m(2, 3, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0).t()
        assertEquals(3, t.rows); assertEquals(2, t.cols)
        assertEquals(4.0, t[0, 1], 0.0)
    }

    @Test fun choleskyReconstructs() {
        val a = m(3, 3, 4.0, 2.0, 0.6, 2.0, 5.0, 1.0, 0.6, 1.0, 3.0)
        val l = a.cholesky()
        val r = l * l.t()
        for (i in 0 until 9) assertEquals(a.a[i], r.a[i], 1e-9)
        assertEquals(0.0, l[0, 2], 0.0)
    }

    @Test fun solveRecoversX() {
        val a = m(3, 3, 2.0, 1.0, 0.0, 1.0, 3.0, 1.0, 0.0, 1.0, 4.0)
        val x = Mat.col(1.0, -2.0, 3.0)
        val xs = a.solve(a * x)
        for (i in 0 until 3) assertEquals(x[i, 0], xs[i, 0], 1e-9)
    }
}
