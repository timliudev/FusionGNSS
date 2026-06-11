package com.fusiongnss.fusion

import kotlin.math.cos

/** Local tangent-plane (NED) <-> WGS84 conversion around a reference origin. */
class Geo(val lat0: Double, val lon0: Double, val alt0: Double) {
    companion object {
        const val R_EARTH = 6378137.0
        const val DEG = Math.PI / 180.0
    }

    private val cosLat0 = cos(lat0 * DEG)

    fun toNed(lat: Double, lon: Double, alt: Double) = doubleArrayOf(
        (lat - lat0) * DEG * R_EARTH,
        (lon - lon0) * DEG * R_EARTH * cosLat0,
        -(alt - alt0)
    )

    fun toLla(n: Double, e: Double, d: Double) = doubleArrayOf(
        lat0 + n / R_EARTH / DEG,
        lon0 + e / (R_EARTH * cosLat0) / DEG,
        alt0 - d
    )
}
