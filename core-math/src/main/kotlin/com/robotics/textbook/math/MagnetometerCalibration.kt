package com.robotics.textbook.math

import kotlin.math.cbrt
import kotlin.math.sqrt

/**
 * Result of fitting a 3D ellipsoid (hard-iron offset + soft-iron matrix) or sphere
 * to raw 3-axis magnetometer measurements:
 *   B_cal = softIronMatrix * (B_raw - hardIronBias)
 */
data class MagnetometerCalibrationResult(
    val hardIronBias: Vec3 = Vec3.ZERO,
    val softIronMatrix: Mat3 = Mat3.IDENTITY,
    val referenceFieldNorm: Double = 50.0,
    val rawNormMean: Double = 0.0,
    val rawNormStd: Double = 0.0,
    val calNormMean: Double = 0.0,
    val calNormStd: Double = 0.0,
    val semiAxes: Vec3 = Vec3(50.0, 50.0, 50.0),
    val conditionRatio: Double = 1.0,
    val isFullEllipsoid: Boolean = false,
    val sampleCount: Int = 0,
    val occupiedOctants: Int = 0
) {
    fun apply(raw: Vec3): Vec3 = softIronMatrix * (raw - hardIronBias)
}

object MagnetometerCalibrator {

    /** Counts how many of the 8 3D octants around the sample mean contain at least one measurement. */
    fun countOccupiedOctants(samples: List<Vec3>): Int {
        if (samples.isEmpty()) return 0
        var mean = Vec3.ZERO
        for (s in samples) mean += s
        mean /= samples.size.toDouble()

        var mask = 0
        for (s in samples) {
            val d = s - mean
            val bit = (if (d.x >= 0.0) 1 else 0) or
                (if (d.y >= 0.0) 2 else 0) or
                (if (d.z >= 0.0) 4 else 0)
            mask = mask or (1 shl bit)
        }
        return Integer.bitCount(mask)
    }

    /**
     * Fits a 3D ellipsoid (y - b)^T Q (y - b) = 1 to raw magnetometer readings.
     *
     * Samples are centered and scale-normalized first so large hard-iron offsets never make
     * the quadric normalization degenerate. If the cloud does not yet span all 3D axes
     * (Q not positive definite), gracefully falls back to a 4-parameter hard-iron sphere fit.
     */
    fun fit(samples: List<Vec3>): MagnetometerCalibrationResult? {
        if (samples.size < 10) return null

        val octants = countOccupiedOctants(samples)

        // 1. Center and scale-normalize for numerical conditioning
        var mean = Vec3.ZERO
        for (s in samples) mean += s
        mean /= samples.size.toDouble()

        var sumSq = 0.0
        for (s in samples) sumSq += (s - mean).normSq()
        val scale = sqrt(sumSq / samples.size).coerceAtLeast(1e-3)

        val normPts = samples.map { (it - mean) / scale }

        // 2. Attempt full 9-parameter ellipsoid fit:
        //    v0 x^2 + v1 y^2 + v2 z^2 + 2 v3 xy + 2 v4 xz + 2 v5 yz + 2 v6 x + 2 v7 y + 2 v8 z = 1
        if (samples.size >= 20) {
            val full = tryEllipsoidFit(samples, normPts, mean, scale, octants)
            if (full != null) return full
        }

        // 3. Fallback: 4-parameter hard-iron sphere fit (A_soft = I)
        return trySphereFit(samples, normPts, mean, scale, octants)
    }

    private fun tryEllipsoidFit(
        rawSamples: List<Vec3>,
        normPts: List<Vec3>,
        mean: Vec3,
        scale: Double,
        octants: Int
    ): MagnetometerCalibrationResult? {
        val ata = Array(9) { DoubleArray(9) }
        val atb = DoubleArray(9)
        val row = DoubleArray(9)

        for (p in normPts) {
            row[0] = p.x * p.x
            row[1] = p.y * p.y
            row[2] = p.z * p.z
            row[3] = 2.0 * p.x * p.y
            row[4] = 2.0 * p.x * p.z
            row[5] = 2.0 * p.y * p.z
            row[6] = 2.0 * p.x
            row[7] = 2.0 * p.y
            row[8] = 2.0 * p.z

            for (i in 0 until 9) {
                atb[i] += row[i]
                for (j in i until 9) {
                    ata[i][j] += row[i] * row[j]
                }
            }
        }
        for (i in 0 until 9) {
            ata[i][i] += 1e-8 // tiny Tikhonov regularization
            for (j in 0 until i) ata[i][j] = ata[j][i]
        }

        val v = LinearAlgebra.solveLinearSystem(ata, atb) ?: return null

        val qNorm = Mat3(
            v[0], v[3], v[4],
            v[3], v[1], v[5],
            v[4], v[5], v[2]
        )
        val uNorm = Vec3(v[6], v[7], v[8])

        val eig = LinearAlgebra.jacobiSymmetricEigen3x3(qNorm)
        if (eig.l2 <= 1e-4) return null
        val condRatio = sqrt(eig.l0 / eig.l2) // ratio of longest to shortest semi-axis
        if (condRatio > 10.0) return null

        val qInv = LinearAlgebra.symmetricMatrixInverse(qNorm) ?: return null
        val centerNorm = -(qInv * uNorm)
        val kappa = 1.0 + (centerNorm dot (qNorm * centerNorm))
        if (kappa <= 1e-6) return null

        val hardIron = mean + centerNorm * scale
        val qPhys = qNorm * (1.0 / (kappa * scale * scale))
        val eigPhys = LinearAlgebra.jacobiSymmetricEigen3x3(qPhys)
        if (eigPhys.l2 <= 1e-12) return null

        // Semi-axes lengths a_i = 1 / sqrt(lambda_i(Q_phys))
        val axisMin = 1.0 / sqrt(eigPhys.l0)
        val axisMid = 1.0 / sqrt(eigPhys.l1)
        val axisMax = 1.0 / sqrt(eigPhys.l2)
        val b0 = cbrt(axisMin * axisMid * axisMax)

        val qSqrt = LinearAlgebra.symmetricMatrixSqrt(qPhys) ?: return null
        val softIron = qSqrt * b0

        return buildResult(
            rawSamples = rawSamples,
            hardIron = hardIron,
            softIron = softIron,
            refNorm = b0,
            semiAxes = Vec3(axisMax, axisMid, axisMin),
            condRatio = axisMax / axisMin,
            isFullEllipsoid = true,
            octants = octants
        )
    }

    private fun trySphereFit(
        rawSamples: List<Vec3>,
        normPts: List<Vec3>,
        mean: Vec3,
        scale: Double,
        octants: Int
    ): MagnetometerCalibrationResult? {
        // ||p - c||^2 = r^2  =>  2 p.x c.x + 2 p.y c.y + 2 p.z c.z + d = ||p||^2
        val ata = Array(4) { DoubleArray(4) }
        val atb = DoubleArray(4)
        val row = DoubleArray(4)

        for (p in normPts) {
            row[0] = 2.0 * p.x
            row[1] = 2.0 * p.y
            row[2] = 2.0 * p.z
            row[3] = 1.0
            val rhs = p.normSq()
            for (i in 0 until 4) {
                atb[i] += row[i] * rhs
                for (j in i until 4) ata[i][j] += row[i] * row[j]
            }
        }
        for (i in 0 until 4) {
            ata[i][i] += 1e-8
            for (j in 0 until i) ata[i][j] = ata[j][i]
        }

        val sol = LinearAlgebra.solveLinearSystem(ata, atb) ?: return null
        val centerNorm = Vec3(sol[0], sol[1], sol[2])
        val rSq = sol[3] + centerNorm.normSq()
        val radius = sqrt(rSq.coerceAtLeast(1e-6)) * scale
        val hardIron = mean + centerNorm * scale

        return buildResult(
            rawSamples = rawSamples,
            hardIron = hardIron,
            softIron = Mat3.IDENTITY,
            refNorm = radius,
            semiAxes = Vec3(radius, radius, radius),
            condRatio = 1.0,
            isFullEllipsoid = false,
            octants = octants
        )
    }

    private fun buildResult(
        rawSamples: List<Vec3>,
        hardIron: Vec3,
        softIron: Mat3,
        refNorm: Double,
        semiAxes: Vec3,
        condRatio: Double,
        isFullEllipsoid: Boolean,
        octants: Int
    ): MagnetometerCalibrationResult {
        val rawNorms = rawSamples.map { it.norm() }
        val calNorms = rawSamples.map { (softIron * (it - hardIron)).norm() }

        val (rawMean, rawStd) = meanAndStd(rawNorms)
        val (calMean, calStd) = meanAndStd(calNorms)

        return MagnetometerCalibrationResult(
            hardIronBias = hardIron,
            softIronMatrix = softIron,
            referenceFieldNorm = refNorm,
            rawNormMean = rawMean,
            rawNormStd = rawStd,
            calNormMean = calMean,
            calNormStd = calStd,
            semiAxes = semiAxes,
            conditionRatio = condRatio,
            isFullEllipsoid = isFullEllipsoid,
            sampleCount = rawSamples.size,
            occupiedOctants = octants
        )
    }

    private fun meanAndStd(values: List<Double>): Pair<Double, Double> {
        if (values.isEmpty()) return 0.0 to 0.0
        val mean = values.sum() / values.size
        var varSum = 0.0
        for (v in values) {
            val d = v - mean
            varSum += d * d
        }
        return mean to sqrt(varSum / values.size)
    }
}
