package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.ln
import kotlin.math.sin
import kotlin.math.sqrt

class CalibrationAndNoiseTest {

    @Test
    fun jacobiSymmetricEigenAndMatrixSqrtAreExact() {
        val q = Mat3(
            4.0, 1.2, -0.5,
            1.2, 3.0, 0.8,
            -0.5, 0.8, 2.5
        )
        val eig = LinearAlgebra.jacobiSymmetricEigen3x3(q)
        assertTrue(eig.l0 >= eig.l1 && eig.l1 >= eig.l2 && eig.l2 > 0.0)

        val d = Mat3(eig.l0, 0.0, 0.0, 0.0, eig.l1, 0.0, 0.0, 0.0, eig.l2)
        val recon = eig.eigenvectors * d * eig.eigenvectors.transpose()
        assertEquals(0.0, (recon - q).frobeniusNormSq(), 1e-12)

        val sqrtQ = LinearAlgebra.symmetricMatrixSqrt(q)!!
        assertEquals(0.0, (sqrtQ * sqrtQ - q).frobeniusNormSq(), 1e-12)
    }

    @Test
    fun magnetometerEllipsoidFitRecoversHardAndSoftIronDistortion() {
        val trueBias = Vec3(38.5, -24.0, 19.2)
        val trueSoftIron = Mat3(
            1.25, 0.12, -0.08,
            0.12, 0.82, 0.09,
            -0.08, 0.09, 1.08
        )
        val earthNorm = 48.0

        // Sample 120 points roughly uniformly over the sphere using a Fibonacci lattice
        val golden = PI * (3.0 - sqrt(5.0))
        val rawSamples = (0 until 120).map { i ->
            val y = 1.0 - (i / 119.0) * 2.0
            val r = sqrt((1.0 - y * y).coerceAtLeast(0.0))
            val theta = golden * i
            val unit = Vec3(cos(theta) * r, y, sin(theta) * r)
            trueSoftIron * (unit * earthNorm) + trueBias
        }

        val result = MagnetometerCalibrator.fit(rawSamples)
        assertNotNull(result)
        result!!
        assertTrue("Expected full ellipsoid fit", result.isFullEllipsoid)
        assertEquals(8, result.occupiedOctants)
        assertEquals(0.0, (result.hardIronBias - trueBias).norm(), 1e-6)
        assertTrue(
            "Expected calibrated sphericity std < 1e-4, got ${result.calNormStd}",
            result.calNormStd < 1e-4
        )
        assertTrue("Expected raw std >> cal std", result.rawNormStd > 10.0)
    }

    @Test
    fun allanVarianceMatchesWhiteNoiseMinusHalfSlopeAndDensity() {
        val rng = Random(42L)
        val fs = 200.0
        val trueN = 0.004 // rad / sqrt(s) continuous white noise density
        val discreteSigma = trueN * sqrt(fs) // rad / s per sample
        val constantBias = Vec3(0.02, -0.015, 0.008)

        val samples = List(8000) { // 40 seconds at 200 Hz
            Vec3(
                constantBias.x + rng.nextGaussian() * discreteSigma,
                constantBias.y + rng.nextGaussian() * discreteSigma,
                constantBias.z + rng.nextGaussian() * discreteSigma
            )
        }

        val analysis = AllanVarianceCalculator.compute(samples, sampleRateHz = fs)
        assertNotNull(analysis)
        analysis!!

        // Static mean bias recovered cleanly
        assertEquals(0.0, (analysis.meanBias - constantBias).norm(), 0.003)

        // Recovered white noise density N within 15% of ground truth
        val estN = (analysis.whiteNoiseDensity.x + analysis.whiteNoiseDensity.y + analysis.whiteNoiseDensity.z) / 3.0
        assertEquals(trueN, estN, trueN * 0.15)

        // Verify log-log slope between early and mid cluster times is close to -0.5
        val p0 = analysis.points.first()
        val pMid = analysis.points[analysis.points.size / 2]
        val slope = (ln(pMid.meanAdev()) - ln(p0.meanAdev())) / (ln(pMid.tauSec) - ln(p0.tauSec))
        assertEquals(-0.5, slope, 0.12)
    }
}
