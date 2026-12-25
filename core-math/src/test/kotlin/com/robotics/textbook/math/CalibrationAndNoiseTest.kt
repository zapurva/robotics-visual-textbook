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

    @Test
    fun allanVarianceUsesExactIeee952CountAndIsInvariantToHugeConstantBias() {
        val fs = 100.0
        // Deterministic 30-sample alternating sequence: y_k = (-1)^k
        val base = List(30) { k ->
            val v = if (k % 2 == 0) 1.0 else -1.0
            Vec3(v, 2.0 * v, -0.5 * v)
        }
        val shifted = base.map { it + Vec3(1000.0, -500.0, 250.0) }

        val resBase = AllanVarianceCalculator.compute(base, sampleRateHz = fs)!!
        val resShifted = AllanVarianceCalculator.compute(shifted, sampleRateHz = fs)!!

        // At m = 1: for y = (+1, -1, +1, ...), every difference y_{k+1} - y_k has magnitude 2,
        // so sigma_A(tau_0) = sqrt(4 / 2) = sqrt(2) identically across all N - 2*1 + 1 = 29 terms.
        assertEquals(sqrt(2.0), resBase.points.first().adevX, 1e-12)
        // Adding a massive constant bias must leave Allan deviation invariant
        for (i in resBase.points.indices) {
            assertEquals(resBase.points[i].adevX, resShifted.points[i].adevX, 1e-9)
            assertEquals(resBase.points[i].adevY, resShifted.points[i].adevY, 1e-9)
            assertEquals(resBase.points[i].adevZ, resShifted.points[i].adevZ, 1e-9)
        }
    }

    @Test
    fun magnetometerSphereFallbackAndLinearAlgebraFailurePathsWorkCleanly() {
        // Pure hard-iron shifted sphere with partial/hemisphere coverage (poor ellipsoid conditioning)
        val trueBias = Vec3(-18.0, 27.5, -11.0)
        val earthNorm = 45.0
        // Points on a single cap / 4 non-coplanar directions duplicated -> test sphere fallback / hard-iron recovery
        val sparseCap = (0 until 40).map { i ->
            val az = 2.0 * PI * i / 40.0
            val el = 0.25 + 0.15 * sin(3.0 * az)
            val u = Vec3(cos(el) * cos(az), cos(el) * sin(az), sin(el))
            u * earthNorm + trueBias
        }
        val fit = MagnetometerCalibrator.fit(sparseCap)
        assertNotNull(fit)
        assertEquals(0.0, (fit!!.hardIronBias - trueBias).norm(), 1e-3)

        // LinearAlgebra failure paths: singular system and non-SPD matrix
        val singular = arrayOf(
            doubleArrayOf(1.0, 2.0, 3.0),
            doubleArrayOf(2.0, 4.0, 6.0),
            doubleArrayOf(1.0, 1.0, 1.0)
        )
        assertTrue(LinearAlgebra.solveLinearSystem(singular, doubleArrayOf(1.0, 2.0, 3.0)) == null)

        val indefinite = Mat3(1.0, 0.0, 0.0, 0.0, -2.0, 0.0, 0.0, 0.0, 3.0)
        assertTrue(LinearAlgebra.symmetricMatrixSqrt(indefinite) == null)
    }

    @Test
    fun jacobiSvd3x3HandlesIllConditionedRankDeficientAndNegativeDetMatrices() {
        val uTrue = SO3.exp(Vec3(0.7, -0.4, 1.2)).matrix
        val vTrue = SO3.exp(Vec3(-0.9, 0.5, 0.3)).matrix

        // 1. Severely ill-conditioned matrix (kappa = 1e9) where normal equations B^T B lose s2 completely
        val sIll = Mat3(1.0, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-9)
        val bIll = uTrue * sIll * vTrue.transpose()
        val svdIll = LinearAlgebra.svd3x3(bIll)
        val reconIll = svdIll.u * Mat3(
            svdIll.singularValues.x, 0.0, 0.0,
            0.0, svdIll.singularValues.y, 0.0,
            0.0, 0.0, svdIll.singularValues.z
        ) * svdIll.v.transpose()

        assertEquals(0.0, (reconIll - bIll).frobeniusNormSq(), 1e-24)
        assertEquals(0.0, (svdIll.u.transpose() * svdIll.u - Mat3.IDENTITY).frobeniusNormSq(), 1e-24)
        assertEquals(0.0, (svdIll.v.transpose() * svdIll.v - Mat3.IDENTITY).frobeniusNormSq(), 1e-24)
        assertEquals(1.0, svdIll.v.det(), 1e-12)
        assertEquals(1.0, svdIll.singularValues.x, 1e-12)
        assertEquals(1e-4, svdIll.singularValues.y, 1e-12)
        // Smallest singular value 1e-9 recovered to < 1e-6 relative error (impossible with B^T B!)
        assertEquals(1e-9, svdIll.singularValues.z, 1e-14)

        // 2. Negative-determinant ill-conditioned matrix (reflection)
        val reflect = Mat3(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0)
        val bRef = (uTrue * reflect) * Mat3(5.0, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 2e-9) * vTrue.transpose()
        val svdRef = LinearAlgebra.svd3x3(bRef)
        val reconRef = svdRef.u * Mat3(
            svdRef.singularValues.x, 0.0, 0.0,
            0.0, svdRef.singularValues.y, 0.0,
            0.0, 0.0, svdRef.singularValues.z
        ) * svdRef.v.transpose()
        assertEquals(0.0, (reconRef - bRef).frobeniusNormSq(), 1e-22)
        assertEquals(1.0, svdRef.v.det(), 1e-12)
        assertEquals(-1.0, svdRef.u.det(), 1e-12)
        assertEquals(2e-9, svdRef.singularValues.z, 1e-14)

        // 3. Rank-1 and Zero matrices
        val rank1 = Mat3(1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 3.0, 6.0, 9.0)
        val svdR1 = LinearAlgebra.svd3x3(rank1)
        val reconR1 = svdR1.u * Mat3(
            svdR1.singularValues.x, 0.0, 0.0,
            0.0, svdR1.singularValues.y, 0.0,
            0.0, 0.0, svdR1.singularValues.z
        ) * svdR1.v.transpose()
        assertEquals(0.0, (reconR1 - rank1).frobeniusNormSq(), 1e-22)
        assertEquals(14.0, svdR1.singularValues.x, 1e-12)
        assertEquals(0.0, svdR1.singularValues.y, 1e-12)
        assertEquals(0.0, svdR1.singularValues.z, 1e-12)

        val svdZero = LinearAlgebra.svd3x3(Mat3.ZERO)
        assertEquals(0.0, svdZero.singularValues.norm(), 1e-15)
        assertEquals(1.0, svdZero.v.det(), 1e-12)
    }
}
