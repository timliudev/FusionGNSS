package com.fusiongnss.fusion

/** Minimal dense matrix math for the UKF. Row-major DoubleArray-backed. */
class Mat(val rows: Int, val cols: Int, val a: DoubleArray = DoubleArray(rows * cols)) {

    operator fun get(r: Int, c: Int) = a[r * cols + c]
    operator fun set(r: Int, c: Int, v: Double) { a[r * cols + c] = v }

    operator fun plus(o: Mat) = Mat(rows, cols, DoubleArray(a.size) { a[it] + o.a[it] })
    operator fun minus(o: Mat) = Mat(rows, cols, DoubleArray(a.size) { a[it] - o.a[it] })
    operator fun times(s: Double) = Mat(rows, cols, DoubleArray(a.size) { a[it] * s })

    operator fun times(o: Mat): Mat {
        val r = Mat(rows, o.cols)
        for (i in 0 until rows) for (k in 0 until cols) {
            val v = this[i, k]
            if (v == 0.0) continue
            for (j in 0 until o.cols) r[i, j] += v * o[k, j]
        }
        return r
    }

    fun t(): Mat {
        val r = Mat(cols, rows)
        for (i in 0 until rows) for (j in 0 until cols) r[j, i] = this[i, j]
        return r
    }

    fun copy() = Mat(rows, cols, a.copyOf())

    /** Lower-triangular Cholesky factor; adds jitter on failure to keep P positive-definite. */
    fun cholesky(): Mat {
        val n = rows
        val l = Mat(n, n)
        for (i in 0 until n) for (j in 0..i) {
            var s = this[i, j]
            for (k in 0 until j) s -= l[i, k] * l[j, k]
            if (i == j) {
                l[i, i] = kotlin.math.sqrt(if (s > 1e-12) s else 1e-12)
            } else {
                l[i, j] = s / l[j, j]
            }
        }
        return l
    }

    /** Solve A * X = B for square A via Gauss-Jordan (small n only). */
    fun solve(b: Mat): Mat {
        val n = rows
        val aug = Mat(n, n + b.cols)
        for (i in 0 until n) {
            for (j in 0 until n) aug[i, j] = this[i, j]
            for (j in 0 until b.cols) aug[i, n + j] = b[i, j]
        }
        for (col in 0 until n) {
            var p = col
            for (r in col + 1 until n) if (kotlin.math.abs(aug[r, col]) > kotlin.math.abs(aug[p, col])) p = r
            if (p != col) for (j in 0 until aug.cols) {
                val tmp = aug[col, j]; aug[col, j] = aug[p, j]; aug[p, j] = tmp
            }
            val piv = aug[col, col].let { if (kotlin.math.abs(it) < 1e-12) 1e-12 else it }
            for (j in 0 until aug.cols) aug[col, j] /= piv
            for (r in 0 until n) {
                if (r == col) continue
                val f = aug[r, col]
                if (f == 0.0) continue
                for (j in 0 until aug.cols) aug[r, j] -= f * aug[col, j]
            }
        }
        val x = Mat(n, b.cols)
        for (i in 0 until n) for (j in 0 until b.cols) x[i, j] = aug[i, n + j]
        return x
    }

    companion object {
        fun eye(n: Int, s: Double = 1.0): Mat {
            val m = Mat(n, n)
            for (i in 0 until n) m[i, i] = s
            return m
        }
        fun col(vararg v: Double) = Mat(v.size, 1, v.copyOf())
    }
}
