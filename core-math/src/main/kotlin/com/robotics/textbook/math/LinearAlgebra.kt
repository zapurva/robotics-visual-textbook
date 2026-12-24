package com.robotics.textbook.math

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Eigendecomposition of a real symmetric 3x3 matrix M = V * diag(l0, l1, l2) * V^T,
 * with eigenvalues sorted descending: l0 >= l1 >= l2.
 */
data class Eigen3x3(
    val l0: Double,
    val l1: Double,
    val l2: Double,
    val eigenvectors: Mat3
)

object LinearAlgebra {

    /**
     * Solves A * x = b for an n x n dense linear system via Gaussian elimination with partial pivoting.
     * Returns null if the system is singular or numerically ill-conditioned.
     */
    fun solveLinearSystem(a: Array<DoubleArray>, b: DoubleArray, eps: Double = 1e-12): DoubleArray? {
        val n = b.size
        require(a.size == n && a.all { it.size == n }) { "Matrix dimensions must match rhs length $n" }

        val m = Array(n) { r -> DoubleArray(n + 1) { c -> if (c < n) a[r][c] else b[r] } }

        for (col in 0 until n) {
            var pivotRow = col
            var maxVal = abs(m[col][col])
            for (r in col + 1 until n) {
                val v = abs(m[r][col])
                if (v > maxVal) {
                    maxVal = v
                    pivotRow = r
                }
            }
            if (maxVal < eps) return null

            if (pivotRow != col) {
                val tmp = m[col]
                m[col] = m[pivotRow]
                m[pivotRow] = tmp
            }

            val pivot = m[col][col]
            for (r in col + 1 until n) {
                val factor = m[r][col] / pivot
                m[r][col] = 0.0
                for (c in col + 1..n) {
                    m[r][c] -= factor * m[col][c]
                }
            }
        }

        val x = DoubleArray(n)
        for (r in n - 1 downTo 0) {
            var sum = m[r][n]
            for (c in r + 1 until n) {
                sum -= m[r][c] * x[c]
            }
            x[r] = sum / m[r][r]
        }
        return x
    }

    /**
     * Computes exact eigenvalues and orthonormal eigenvectors of a symmetric 3x3 matrix
     * via classical Jacobi rotations.
     */
    fun jacobiSymmetricEigen3x3(m: Mat3, maxSweeps: Int = 30): Eigen3x3 {
        // Symmetrize input defensively
        val a = arrayOf(
            doubleArrayOf(m.m00, 0.5 * (m.m01 + m.m10), 0.5 * (m.m02 + m.m20)),
            doubleArrayOf(0.5 * (m.m01 + m.m10), m.m11, 0.5 * (m.m12 + m.m21)),
            doubleArrayOf(0.5 * (m.m02 + m.m20), 0.5 * (m.m12 + m.m21), m.m22)
        )
        val v = arrayOf(
            doubleArrayOf(1.0, 0.0, 0.0),
            doubleArrayOf(0.0, 1.0, 0.0),
            doubleArrayOf(0.0, 0.0, 1.0)
        )

        val pairs = arrayOf(0 to 1, 0 to 2, 1 to 2)
        for (sweep in 0 until maxSweeps) {
            var maxOff = 0.0
            for ((p, q) in pairs) {
                maxOff = maxOf(maxOff, abs(a[p][q]))
            }
            if (maxOff < 1e-14) break

            for ((p, q) in pairs) {
                val apq = a[p][q]
                if (abs(apq) < 1e-15) continue

                val phi = 0.5 * atan2(2.0 * apq, a[q][q] - a[p][p])
                val c = cos(phi)
                val s = sin(phi)

                val app = a[p][p]
                val aqq = a[q][q]
                a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
                a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
                a[p][q] = 0.0
                a[q][p] = 0.0

                for (r in 0 until 3) {
                    if (r != p && r != q) {
                        val arp = a[r][p]
                        val arq = a[r][q]
                        a[r][p] = c * arp - s * arq
                        a[p][r] = a[r][p]
                        a[r][q] = s * arp + c * arq
                        a[q][r] = a[r][q]
                    }
                    val vrp = v[r][p]
                    val vrq = v[r][q]
                    v[r][p] = c * vrp - s * vrq
                    v[r][q] = s * vrp + c * vrq
                }
            }
        }

        // Sort eigenvalues descending: l0 >= l1 >= l2
        val order = listOf(0, 1, 2).sortedByDescending { a[it][it] }
        val c0 = Vec3(v[0][order[0]], v[1][order[0]], v[2][order[0]]).normalized()
        val c1 = Vec3(v[0][order[1]], v[1][order[1]], v[2][order[1]]).normalized()
        // Enforce right-handed orthogonal basis (det(V) = +1)
        val c2 = c0 cross c1

        return Eigen3x3(
            l0 = a[order[0]][order[0]],
            l1 = a[order[1]][order[1]],
            l2 = a[order[2]][order[2]],
            eigenvectors = Mat3.fromColumns(c0, c1, c2)
        )
    }

    /**
     * Unique symmetric positive-definite square root M^(1/2) = V * diag(sqrt(l)) * V^T.
     * Returns null if M is not strictly positive definite.
     */
    fun symmetricMatrixSqrt(m: Mat3, minEigen: Double = 1e-12): Mat3? {
        val eig = jacobiSymmetricEigen3x3(m)
        if (eig.l2 <= minEigen) return null
        val d = Mat3(
            sqrt(eig.l0), 0.0, 0.0,
            0.0, sqrt(eig.l1), 0.0,
            0.0, 0.0, sqrt(eig.l2)
        )
        return eig.eigenvectors * d * eig.eigenvectors.transpose()
    }

    /** Inverse of a symmetric positive-definite 3x3 matrix via eigendecomposition. */
    fun symmetricMatrixInverse(m: Mat3, minEigen: Double = 1e-12): Mat3? {
        val eig = jacobiSymmetricEigen3x3(m)
        if (eig.l2 <= minEigen) return null
        val dInv = Mat3(
            1.0 / eig.l0, 0.0, 0.0,
            0.0, 1.0 / eig.l1, 0.0,
            0.0, 0.0, 1.0 / eig.l2
        )
        return eig.eigenvectors * dInv * eig.eigenvectors.transpose()
    }

    /**
     * Exact Singular Value Decomposition B = U * diag(s0, s1, s2) * V^T
     * with s0 >= s1 >= s2 >= 0, orthogonal U, V in O(3), and det(V) = +1.
     */
    fun svd3x3(b: Mat3): Svd3x3 {
        val eig = jacobiSymmetricEigen3x3(b.transpose() * b)
        val s0 = sqrt(eig.l0.coerceAtLeast(0.0))
        val s1 = sqrt(eig.l1.coerceAtLeast(0.0))
        val s2 = sqrt(eig.l2.coerceAtLeast(0.0))

        val v0 = eig.eigenvectors.col0()
        val v1 = eig.eigenvectors.col1()
        val v2 = eig.eigenvectors.col2()

        if (s0 < 1e-12) {
            return Svd3x3(Mat3.IDENTITY, Vec3.ZERO, Mat3.IDENTITY)
        }

        val u0 = (b * v0).normalized()

        val u1 = if (s1 > 1e-12) {
            val raw1 = b * v1
            val orth1 = raw1 - u0 * (u0 dot raw1)
            if (orth1.norm() > 1e-12) orth1.normalized() else arbitraryOrthogonal(u0)
        } else {
            arbitraryOrthogonal(u0)
        }

        val u2Rh = (u0 cross u1).normalized()
        val u2 = if (s2 > 1e-12 && (u2Rh dot (b * v2)) < 0.0) -u2Rh else u2Rh

        val u = Mat3.fromColumns(u0, u1, u2)
        return Svd3x3(u = u, singularValues = Vec3(s0, s1, s2), v = eig.eigenvectors)
    }

    /**
     * Finds the optimal proper rotation R* in SO(3) maximizing tr(R^T * B)
     * (Markley's SVD solution to Wahba's problem / Kabsch-Umeyama projection):
     *   R* = U * diag(1, 1, det(U) * det(V)) * V^T
     */
    fun closestRotationSO3(b: Mat3): SO3 {
        val svd = svd3x3(b)
        val d = if (svd.u.det() * svd.v.det() < 0.0) -1.0 else 1.0
        val diag = Mat3(
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, d
        )
        return SO3(svd.u * diag * svd.v.transpose()).reorthogonalize()
    }

    private fun arbitraryOrthogonal(u: Vec3): Vec3 {
        val ref = if (abs(u.z) < 0.9) Vec3.UNIT_Z else Vec3.UNIT_X
        return (u cross ref).normalized()
    }
}

/** Singular Value Decomposition B = U * diag(singularValues) * V^T with s0 >= s1 >= s2 >= 0. */
data class Svd3x3(
    val u: Mat3,
    val singularValues: Vec3,
    val v: Mat3
)

