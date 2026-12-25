package com.robotics.textbook.math

import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.roundToInt
import kotlin.math.sqrt

/** Single cluster-time evaluation of the overlapping Allan deviation across X, Y, Z axes. */
data class AllanPoint(
    val tauSec: Double,
    val adevX: Double,
    val adevY: Double,
    val adevZ: Double
) {
    fun meanAdev(): Double = (adevX + adevY + adevZ) / 3.0
}

/**
 * Full Allan deviation analysis of a static 3-axis IMU capture.
 *
 * - [whiteNoiseDensity]: continuous white noise density N (Angle Random Walk for gyro in rad/sqrt(s),
 *   or Velocity Random Walk for accel in (m/s^2)/sqrt(Hz)), estimated from the -1/2 slope region
 *   via N = sigma_A(tau) * sqrt(tau).
 * - [biasInstability]: minimum of the Allan deviation curve divided by sqrt(2 ln(2) / pi) ≈ 0.664.
 */
data class AllanAnalysisResult(
    val points: List<AllanPoint>,
    val sampleRateHz: Double,
    val sampleCount: Int,
    val durationSec: Double,
    val meanBias: Vec3,
    val whiteNoiseDensity: Vec3,
    val biasInstability: Vec3
)

object AllanVarianceCalculator {

    private const val BIAS_INSTABILITY_FACTOR = 0.6642824703 // sqrt(2 ln 2 / pi)

    /**
     * Computes IEEE Std 952 overlapping Allan deviation for 3-axis stationary time-series data
     * using O(N) prefix-sum integration per cluster size m.
     */
    fun compute(
        samples: List<Vec3>,
        sampleRateHz: Double,
        maxPoints: Int = 26
    ): AllanAnalysisResult? {
        val n = samples.size
        if (n < 30 || sampleRateHz <= 0.0) return null

        val tau0 = 1.0 / sampleRateHz

        // Cumulative integral theta[k] = tau0 * sum_{j=0}^{k-1} y_j
        val thetaX = DoubleArray(n + 1)
        val thetaY = DoubleArray(n + 1)
        val thetaZ = DoubleArray(n + 1)
        var sumX = 0.0
        var sumY = 0.0
        var sumZ = 0.0
        for (i in 0 until n) {
            val s = samples[i]
            sumX += s.x
            sumY += s.y
            sumZ += s.z
            thetaX[i + 1] = sumX * tau0
            thetaY[i + 1] = sumY * tau0
            thetaZ[i + 1] = sumZ * tau0
        }
        val meanBias = Vec3(sumX / n, sumY / n, sumZ / n)

        val maxM = (n / 3).coerceAtLeast(1)
        val maxBiasM = (n / 5).coerceAtLeast(1)
        val clusterSizes = logSpacedIntegers(1, maxM, maxPoints)

        val points = ArrayList<AllanPoint>(clusterSizes.size)
        val biasCandidates = ArrayList<AllanPoint>(clusterSizes.size)
        for (m in clusterSizes) {
            // IEEE Std 952 overlapping Allan variance uses all (N - 2m + 1) second differences
            // across cumulative phase samples theta[0..N].
            val count = n - 2 * m + 1
            if (count <= 0) continue
            val tau = m * tau0
            val denom = 2.0 * tau * tau * count

            var accX = 0.0
            var accY = 0.0
            var accZ = 0.0
            for (k in 0 until count) {
                val dx = thetaX[k + 2 * m] - 2.0 * thetaX[k + m] + thetaX[k]
                val dy = thetaY[k + 2 * m] - 2.0 * thetaY[k + m] + thetaY[k]
                val dz = thetaZ[k + 2 * m] - 2.0 * thetaZ[k + m] + thetaZ[k]
                accX += dx * dx
                accY += dy * dy
                accZ += dz * dz
            }
            val pt = AllanPoint(
                tauSec = tau,
                adevX = sqrt(accX / denom),
                adevY = sqrt(accY / denom),
                adevZ = sqrt(accZ / denom)
            )
            points.add(pt)
            if (m <= maxBiasM) {
                biasCandidates.add(pt)
            }
        }

        if (points.isEmpty()) return null

        // Estimate white noise density N = sigma_A(tau) * sqrt(tau) across early short-tau points
        val earlyPoints = points.take((points.size / 3).coerceIn(1, 6))
        var nx = 0.0
        var ny = 0.0
        var nz = 0.0
        for (pt in earlyPoints) {
            val sTau = sqrt(pt.tauSec)
            nx += pt.adevX * sTau
            ny += pt.adevY * sTau
            nz += pt.adevZ * sTau
        }
        val whiteNoise = Vec3(nx / earlyPoints.size, ny / earlyPoints.size, nz / earlyPoints.size)

        // Bias instability = min_tau(sigma_A(tau)) / 0.664 over clusters with >= 5 independent intervals
        val floorPool = biasCandidates.ifEmpty { points }
        val minX = floorPool.minOf { it.adevX } / BIAS_INSTABILITY_FACTOR
        val minY = floorPool.minOf { it.adevY } / BIAS_INSTABILITY_FACTOR
        val minZ = floorPool.minOf { it.adevZ } / BIAS_INSTABILITY_FACTOR

        return AllanAnalysisResult(
            points = points,
            sampleRateHz = sampleRateHz,
            sampleCount = n,
            durationSec = n * tau0,
            meanBias = meanBias,
            whiteNoiseDensity = whiteNoise,
            biasInstability = Vec3(minX, minY, minZ)
        )
    }

    private fun logSpacedIntegers(minVal: Int, maxVal: Int, count: Int): List<Int> {
        if (maxVal <= minVal) return listOf(minVal)
        val set = LinkedHashSet<Int>()
        val logMin = ln(minVal.toDouble())
        val logMax = ln(maxVal.toDouble())
        for (i in 0 until count) {
            val t = i.toDouble() / (count - 1).coerceAtLeast(1)
            val m = exp(logMin + t * (logMax - logMin)).roundToInt().coerceIn(minVal, maxVal)
            set.add(m)
        }
        return set.sorted()
    }
}
