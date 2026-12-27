package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.sqrt

class LinearAlgebraTest {

    @Test
    fun jacobiSymmetricEigenReturnsAscendingOrderOrthonormalVectorsAndExactReconstruction() {
        // Symmetric 4x4 matrix with negative, zero-adjacent, and repeated-spectrum-like spread
        val a = arrayOf(
            doubleArrayOf(2.0, -1.0, 0.5, 0.0),
            doubleArrayOf(-1.0, -3.0, 1.2, -0.8),
            doubleArrayOf(0.5, 1.2, 4.0, 1.5),
            doubleArrayOf(0.0, -0.8, 1.5, -1.0)
        )
        val eig = LinearAlgebra.jacobiSymmetricEigen(a)
        val n = a.size

        // Ascending eigenvalue order
        for (i in 1 until n) {
            assertTrue(
                "Eigenvalues must be ascending: ${eig.eigenvalues[i - 1]} <= ${eig.eigenvalues[i]}",
                eig.eigenvalues[i - 1] <= eig.eigenvalues[i] + 1e-12
            )
        }
        assertTrue("Expected at least one negative eigenvalue", eig.eigenvalues[0] < 0.0)

        // Orthonormality V^T V = I
        for (i in 0 until n) {
            for (j in 0 until n) {
                var dot = 0.0
                for (r in 0 until n) dot += eig.eigenvectors[i][r] * eig.eigenvectors[j][r]
                val expected = if (i == j) 1.0 else 0.0
                assertEquals("V^T V [$i,$j] must match identity", expected, dot, 1e-11)
            }
        }

        // Exact reconstruction V * Lambda * V^T = A
        for (r in 0 until n) {
            for (c in 0 until n) {
                var recon = 0.0
                for (k in 0 until n) {
                    recon += eig.eigenvectors[k][r] * eig.eigenvalues[k] * eig.eigenvectors[k][c]
                }
                assertEquals("Reconstruction mismatch at ($r,$c)", a[r][c], recon, 1e-10)
            }
        }
    }

    @Test
    fun jacobiSymmetricEigenHandlesRepeatedEigenvalues() {
        // Orthogonal similarity transform of diag(-2, 3, 3, 7)
        val q = arrayOf(
            doubleArrayOf(0.5, 0.5, 0.5, 0.5),
            doubleArrayOf(0.5, -0.5, 0.5, -0.5),
            doubleArrayOf(0.5, 0.5, -0.5, -0.5),
            doubleArrayOf(0.5, -0.5, -0.5, 0.5)
        )
        val d = doubleArrayOf(-2.0, 3.0, 3.0, 7.0)
        val a = Array(4) { r ->
            DoubleArray(4) { c ->
                var s = 0.0
                for (k in 0 until 4) s += q[r][k] * d[k] * q[c][k]
                s
            }
        }

        val eig = LinearAlgebra.jacobiSymmetricEigen(a)
        assertEquals(-2.0, eig.eigenvalues[0], 1e-11)
        assertEquals(3.0, eig.eigenvalues[1], 1e-11)
        assertEquals(3.0, eig.eigenvalues[2], 1e-11)
        assertEquals(7.0, eig.eigenvalues[3], 1e-11)
    }

    @Test
    fun solveLinearSystemIsScaleInvariantAndRejectsSingularMatrices() {
        val baseA = arrayOf(
            doubleArrayOf(3.0, -1.0, 2.0),
            doubleArrayOf(1.0, 4.0, -2.0),
            doubleArrayOf(-2.0, 1.0, 5.0)
        )
        val xTrue = doubleArrayOf(1.5, -2.25, 0.75)

        for (scale in listOf(1e-14, 1.0, 1e12)) {
            val aScaled = Array(3) { r -> DoubleArray(3) { c -> baseA[r][c] * scale } }
            val bScaled = DoubleArray(3) { r ->
                (baseA[r][0] * xTrue[0] + baseA[r][1] * xTrue[1] + baseA[r][2] * xTrue[2]) * scale
            }
            val sol = LinearAlgebra.solveLinearSystem(aScaled, bScaled)
            assertNotNull("Expected solution at scale $scale", sol)
            for (i in 0 until 3) {
                assertEquals("Solution[$i] mismatch at scale $scale", xTrue[i], sol!![i], 1e-9)
            }
        }

        val singular = arrayOf(
            doubleArrayOf(1.0, 2.0, 3.0),
            doubleArrayOf(2.0, 4.0, 6.0),
            doubleArrayOf(3.0, 6.0, 9.0)
        )
        assertNull(LinearAlgebra.solveLinearSystem(singular, doubleArrayOf(1.0, 2.0, 3.0)))
    }

    @Test
    fun svdThinHandlesWideMatrixNullspaceAndQrSolvesLeastSquares() {
        // 4 x 5 wide matrix with exact 1D nullspace [1, -2, 1, 0.5, -1]^T
        val nullVec = doubleArrayOf(1.0, -2.0, 1.0, 0.5, -1.0)
        val wide = arrayOf(
            doubleArrayOf(2.0, 1.0, 0.0, 0.0, 0.0),      // 2*1 + 1*(-2) = 0
            doubleArrayOf(0.0, 1.0, 2.0, 0.0, 0.0),      // 1*(-2) + 2*1 = 0
            doubleArrayOf(0.0, 0.0, 1.0, -2.0, 0.0),     // 1*1 - 2*0.5 = 0
            doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0)       // 1*1 + 1*(-1) = 0
        )
        val svd = LinearAlgebra.svdThin(wide)
        assertEquals(0.0, svd.minSingularValue(), 1e-12)
        val vNull = svd.smallestRightSingularVector()
        for (row in wide) {
            var dot = 0.0
            for (c in 0 until 5) dot += row[c] * vNull[c]
            assertEquals("A * v_null must equal 0", 0.0, abs(dot), 1e-11)
        }
        val nTrue = sqrt(nullVec.sumOf { it * it })
        val cosAngle = abs((0 until 5).sumOf { nullVec[it] * vNull[it] }) / nTrue
        assertEquals(1.0, cosAngle, 1e-11)

        // Overdetermined QR least squares: y = 2*x + 3 with symmetric zero-mean perturbations
        val aLs = arrayOf(
            doubleArrayOf(0.0, 1.0),
            doubleArrayOf(1.0, 1.0),
            doubleArrayOf(2.0, 1.0),
            doubleArrayOf(3.0, 1.0)
        )
        val bLs = doubleArrayOf(3.1, 4.9, 6.9, 9.1)
        val qr = LinearAlgebra.solveLeastSquaresQr(aLs, bLs)
        assertNotNull(qr.solution)
        assertEquals(2.0, qr.solution!![0], 0.1)
        assertEquals(3.0, qr.solution!![1], 0.1)
        assertTrue(qr.conditionNumber >= 1.0)
    }
}
