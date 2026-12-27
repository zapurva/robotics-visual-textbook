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
        var matScale = 0.0
        for (r in 0 until n) {
            for (c in 0 until n) {
                val v = abs(a[r][c])
                if (v > matScale) matScale = v
            }
        }
        if (matScale == 0.0 || !matScale.isFinite()) return null
        val pivotTol = eps * matScale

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
            if (maxVal < pivotTol) return null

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
     *
     * Uses one-sided Hestenes–Jacobi column orthogonalization directly on B (never forming B^T B),
     * preserving full relative accuracy on small singular values for ill-conditioned matrices
     * (homographies, essential/fundamental matrices, and Wahba matrices up to kappa ~ 1e12).
     */
    fun svd3x3(b: Mat3, maxSweeps: Int = 40): Svd3x3 {
        val rawCols = arrayOf(b.col0(), b.col1(), b.col2())
        val scale = maxOf(rawCols[0].norm(), rawCols[1].norm(), rawCols[2].norm())
        if (scale == 0.0) {
            return Svd3x3(Mat3.IDENTITY, Vec3.ZERO, Mat3.IDENTITY)
        }

        val invScale = 1.0 / scale
        val a = arrayOf(rawCols[0] * invScale, rawCols[1] * invScale, rawCols[2] * invScale)
        val v = arrayOf(Vec3.UNIT_X, Vec3.UNIT_Y, Vec3.UNIT_Z)

        val pairs = arrayOf(0 to 1, 0 to 2, 1 to 2)
        for (sweep in 0 until maxSweeps) {
            var converged = true
            for ((p, q) in pairs) {
                val ap = a[p]
                val aq = a[q]
                val app = ap dot ap
                val aqq = aq dot aq
                val apq = ap dot aq
                val denom = sqrt(app * aqq)
                if (denom == 0.0 || abs(apq) <= 1e-15 * denom) continue
                converged = false

                // Rutishauser Jacobi rotation angle maximizing numerical stability
                val tau = (aqq - app) / (2.0 * apq)
                val t = if (tau >= 0.0) {
                    1.0 / (tau + sqrt(1.0 + tau * tau))
                } else {
                    -1.0 / (-tau + sqrt(1.0 + tau * tau))
                }
                val c = 1.0 / sqrt(1.0 + t * t)
                val s = t * c

                a[p] = ap * c - aq * s
                a[q] = ap * s + aq * c
                val vp = v[p]
                val vq = v[q]
                v[p] = vp * c - vq * s
                v[q] = vp * s + vq * c
            }
            if (converged) break
        }

        val norms = doubleArrayOf(a[0].norm(), a[1].norm(), a[2].norm())
        val order = listOf(0, 1, 2).sortedByDescending { norms[it] }
        val s0 = norms[order[0]]
        val s1 = norms[order[1]]
        val s2 = norms[order[2]]

        val a0 = a[order[0]]
        val a1 = a[order[1]]
        var a2 = a[order[2]]

        val v0Raw = v[order[0]].normalized()
        val v1Raw = v[order[1]].normalized()
        val v2Raw = v[order[2]].normalized()

        // Enforce exact orthonormality and det(V) = +1; if v2 flips sign, flip a2 to keep B = U S V^T
        val v0 = v0Raw
        val v1Orth = v1Raw - v0 * (v0 dot v1Raw)
        val v1 = if (v1Orth.norm() > 1e-12) v1Orth.normalized() else arbitraryOrthogonal(v0)
        val v2 = (v0 cross v1).normalized()
        if ((v2 dot v2Raw) < 0.0) {
            a2 = -a2
        }

        val tol = 1e-15 * s0
        val u0 = a0 / s0
        val u1 = if (s1 > tol) {
            val raw1 = a1 / s1
            val orth1 = raw1 - u0 * (u0 dot raw1)
            if (orth1.norm() > 1e-12) orth1.normalized() else arbitraryOrthogonal(u0)
        } else {
            arbitraryOrthogonal(u0)
        }
        val u2Rh = (u0 cross u1).normalized()
        val u2 = if (s2 > 0.0 && (u2Rh dot a2) < 0.0) -u2Rh else u2Rh

        return Svd3x3(
            u = Mat3.fromColumns(u0, u1, u2),
            singularValues = Vec3(s0 * scale, s1 * scale, s2 * scale),
            v = Mat3.fromColumns(v0, v1, v2)
        )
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

    /**
     * Exact inverse of a general invertible 3x3 matrix via cofactors.
     * Returns null if |det(m)| <= eps.
     */
    fun invert3x3(m: Mat3, eps: Double = 1e-14): Mat3? {
        val c00 = m.m11 * m.m22 - m.m12 * m.m21
        val c01 = -(m.m10 * m.m22 - m.m12 * m.m20)
        val c02 = m.m10 * m.m21 - m.m11 * m.m20

        val det = m.m00 * c00 + m.m01 * c01 + m.m02 * c02
        if (abs(det) <= eps) return null
        val invDet = 1.0 / det

        val c10 = -(m.m01 * m.m22 - m.m02 * m.m21)
        val c11 = m.m00 * m.m22 - m.m02 * m.m20
        val c12 = -(m.m00 * m.m21 - m.m01 * m.m20)

        val c20 = m.m01 * m.m12 - m.m02 * m.m11
        val c21 = -(m.m00 * m.m12 - m.m02 * m.m10)
        val c22 = m.m00 * m.m11 - m.m01 * m.m10

        return Mat3(
            c00 * invDet, c10 * invDet, c20 * invDet,
            c01 * invDet, c11 * invDet, c21 * invDet,
            c02 * invDet, c12 * invDet, c22 * invDet
        )
    }

    /**
     * Cyclic Jacobi eigensolver for any small real symmetric n x n matrix (e.g., 4x4, 6x6, 9x9
     * normal matrices A^T A in DLT homography, Zhang calibration, and 8-point Fundamental Matrix).
     * Returns eigenvalues sorted ascending (eigenvalues[0] is smallest) with corresponding columns
     * in [SymmetricEigenN.eigenvectors].
     */
    fun jacobiSymmetricEigen(matrix: Array<DoubleArray>, maxSweeps: Int = 80): SymmetricEigenN {
        val n = matrix.size
        require(n > 0 && matrix.all { it.size == n }) { "Matrix must be non-empty and square" }

        // Symmetrize & normalize scale for numerical stability
        var maxElem = 0.0
        val a = Array(n) { r ->
            DoubleArray(n) { c ->
                val v = 0.5 * (matrix[r][c] + matrix[c][r])
                maxElem = maxOf(maxElem, abs(v))
                v
            }
        }
        val scale = if (maxElem > 0.0) maxElem else 1.0
        if (maxElem > 0.0) {
            for (r in 0 until n) for (c in 0 until n) a[r][c] /= scale
        }

        val v = Array(n) { r -> DoubleArray(n) { c -> if (r == c) 1.0 else 0.0 } }

        for (sweep in 0 until maxSweeps) {
            var maxOff = 0.0
            for (p in 0 until n) {
                for (q in p + 1 until n) {
                    maxOff = maxOf(maxOff, abs(a[p][q]))
                }
            }
            if (maxOff < 1e-14) break

            for (p in 0 until n) {
                for (q in p + 1 until n) {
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

                    for (r in 0 until n) {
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
        }

        // Sort ascending by eigenvalue: index 0 is the nullspace / smallest singular value!
        val order = (0 until n).sortedBy { a[it][it] }
        val sortedVals = DoubleArray(n) { i -> a[order[i]][order[i]] * scale }
        val sortedVecs = Array(n) { colIdx ->
            val origCol = order[colIdx]
            DoubleArray(n) { row -> v[row][origCol] }
        }
        return SymmetricEigenN(eigenvalues = sortedVals, eigenvectors = sortedVecs)
    }

    /**
     * In-place Householder QR reduction of an m x n matrix [rows] (and optional right-hand side [rhs]).
     * Returns `(R, Q^T b)` truncated to `kMax = min(m, n)` rows without ever forming A^T A.
     */
    private fun householderQr(
        rows: Array<DoubleArray>,
        rhs: DoubleArray? = null
    ): Pair<Array<DoubleArray>, DoubleArray?> {
        val m = rows.size
        require(m > 0) { "Matrix must have at least 1 row" }
        val n = rows[0].size
        require(n > 0 && rows.all { it.size == n }) { "Matrix must be rectangular with n > 0" }
        if (rhs != null) require(rhs.size == m) { "RHS length ${rhs.size} must match row count $m" }

        val r = Array(m) { i -> rows[i].copyOf() }
        val qtb = rhs?.copyOf()
        val kMax = kotlin.math.min(m, n)

        for (k in 0 until kMax) {
            var normSq = 0.0
            for (i in k until m) {
                val x = r[i][k]
                normSq += x * x
            }
            val alpha = sqrt(normSq)
            if (alpha <= 0.0) continue

            val s = if (r[k][k] >= 0.0) -alpha else alpha
            val vLen = m - k
            val v = DoubleArray(vLen)
            v[0] = r[k][k] - s
            for (i in k + 1 until m) {
                v[i - k] = r[i][k]
            }
            var vNormSq = 0.0
            for (j in 0 until vLen) vNormSq += v[j] * v[j]
            if (vNormSq <= 0.0) continue
            val beta = 2.0 / vNormSq

            r[k][k] = s
            for (i in k + 1 until m) r[i][k] = 0.0

            for (c in k + 1 until n) {
                var dot = 0.0
                for (i in k until m) dot += v[i - k] * r[i][c]
                val scale = beta * dot
                for (i in k until m) r[i][c] -= scale * v[i - k]
            }

            if (qtb != null) {
                var dot = 0.0
                for (i in k until m) dot += v[i - k] * qtb[i]
                val scale = beta * dot
                for (i in k until m) qtb[i] -= scale * v[i - k]
            }
        }

        val rTrim = Array(kMax) { i -> r[i] }
        val qtbTrim = qtb?.copyOf(kMax)
        return rTrim to qtbTrim
    }

    /**
     * Direct thin SVD (right singular vectors V and singular values sigma_0 >= ... >= sigma_{n-1} >= 0)
     * of an m x n matrix via Householder QR reduction followed by one-sided Hestenes-Jacobi
     * column orthogonalization on the compact min(m, n) x n upper-trapezoidal factor R.
     *
     * Never forms A^T A, preserving full precision for condition numbers up to ~1e15.
     */
    fun svdThin(rows: Array<DoubleArray>, maxSweeps: Int = 60): ThinSvdResult {
        val (b, _) = householderQr(rows)
        val rRows = b.size
        val n = b[0].size
        val v = Array(n) { i -> DoubleArray(n) { j -> if (i == j) 1.0 else 0.0 } }

        for (sweep in 0 until maxSweeps) {
            var converged = true
            for (p in 0 until n) {
                for (q in p + 1 until n) {
                    var app = 0.0
                    var aqq = 0.0
                    var apq = 0.0
                    for (i in 0 until rRows) {
                        val bip = b[i][p]
                        val biq = b[i][q]
                        app += bip * bip
                        aqq += biq * biq
                        apq += bip * biq
                    }
                    val scale = sqrt(app * aqq)
                    if (scale <= 0.0 || abs(apq) <= 1e-15 * scale) continue

                    converged = false
                    val tau = (aqq - app) / (2.0 * apq)
                    val t = (if (tau >= 0.0) 1.0 else -1.0) / (abs(tau) + kotlin.math.hypot(1.0, tau))
                    val c = 1.0 / kotlin.math.hypot(1.0, t)
                    val s = t * c

                    for (i in 0 until rRows) {
                        val bip = b[i][p]
                        val biq = b[i][q]
                        b[i][p] = c * bip - s * biq
                        b[i][q] = s * bip + c * biq
                    }
                    for (i in 0 until n) {
                        val vip = v[i][p]
                        val viq = v[i][q]
                        v[i][p] = c * vip - s * viq
                        v[i][q] = s * vip + c * viq
                    }
                }
            }
            if (converged) break
        }

        val rawSigmas = DoubleArray(n) { j ->
            var sumSq = 0.0
            for (i in 0 until rRows) {
                val x = b[i][j]
                sumSq += x * x
            }
            sqrt(sumSq)
        }
        val order = (0 until n).sortedByDescending { rawSigmas[it] }
        val sortedSigmas = DoubleArray(n) { idx -> rawSigmas[order[idx]] }
        val sortedVecs = Array(n) { idx ->
            val col = order[idx]
            DoubleArray(n) { row -> v[row][col] }
        }
        return ThinSvdResult(singularValues = sortedSigmas, rightSingularVectors = sortedVecs)
    }

    /**
     * Solves the linear least-squares problem min_x ||A * x - b||_2 (m >= n) via Householder QR
     * without forming normal equations A^T A, and reports exact singular values and condition number
     * of R via [svdThin].
     */
    fun solveLeastSquaresQr(
        rows: Array<DoubleArray>,
        rhs: DoubleArray,
        eps: Double = 1e-12
    ): LeastSquaresQrResult {
        val m = rows.size
        val n = rows[0].size
        require(m >= n) { "Overdetermined least squares requires m ($m) >= n ($n)" }

        val (rMat, qtb) = householderQr(rows, rhs)
        val svd = svdThin(rMat)
        val cond = svd.conditionNumber()

        var rScale = 0.0
        for (i in 0 until n) {
            for (j in i until n) {
                val v = abs(rMat[i][j])
                if (v > rScale) rScale = v
            }
        }
        if (rScale <= 0.0 || !rScale.isFinite() || qtb == null) {
            return LeastSquaresQrResult(null, svd.singularValues, cond)
        }

        val tol = eps * rScale
        val x = DoubleArray(n)
        for (i in n - 1 downTo 0) {
            val diag = rMat[i][i]
            if (abs(diag) < tol) {
                return LeastSquaresQrResult(null, svd.singularValues, cond)
            }
            var sum = qtb[i]
            for (j in i + 1 until n) {
                sum -= rMat[i][j] * x[j]
            }
            val xi = sum / diag
            if (!xi.isFinite()) return LeastSquaresQrResult(null, svd.singularValues, cond)
            x[i] = xi
        }
        return LeastSquaresQrResult(x, svd.singularValues, cond)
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

/**
 * Direct thin SVD result sorted descending by singular value:
 * - [singularValues][0] is sigma_max.
 * - [singularValues].last() is sigma_min (nullspace for homogeneous DLT systems).
 * - [rightSingularVectors][k] is the unit right singular vector v_k corresponding to [singularValues][k].
 */
data class ThinSvdResult(
    val singularValues: DoubleArray,
    val rightSingularVectors: Array<DoubleArray>
) {
    fun smallestRightSingularVector(): DoubleArray = rightSingularVectors.last()

    fun maxSingularValue(): Double = singularValues.first()

    fun minSingularValue(): Double = singularValues.last()

    fun secondMinSingularValue(): Double =
        if (singularValues.size >= 2) singularValues[singularValues.size - 2] else singularValues.first()

    /** Full-rank condition number sigma_max / sigma_min (capped at 1e9 when near-singular). */
    fun conditionNumber(): Double {
        val sMax = maxSingularValue()
        val sMin = minSingularValue()
        if (sMax <= 1e-30) return 1.0
        if (sMin <= 1e-14 * sMax) return 1e9
        return sMax / sMin
    }

    /**
     * Effective condition number sigma_max / sigma_{n-1} for rank-(n-1) homogeneous systems
     * A * x = 0 (ignoring the 1D nullspace singularValues.last()).
     */
    fun homogeneousConditionNumber(): Double {
        if (singularValues.size < 2) return 1.0
        val sMax = maxSingularValue()
        val sSecondMin = secondMinSingularValue()
        if (sMax <= 1e-30) return 1.0
        if (sSecondMin <= 1e-14 * sMax) return 1e9
        return sMax / sSecondMin
    }
}

/** Result of solving min_x ||A * x - b||_2 via Householder QR with exact SVD conditioning. */
data class LeastSquaresQrResult(
    val solution: DoubleArray?,
    val singularValues: DoubleArray,
    val conditionNumber: Double
)

/**
 * Symmetric n x n eigendecomposition sorted ascending by eigenvalue:
 * - [eigenvalues][0] is the smallest eigenvalue (nullspace for homogeneous DLT systems).
 * - [eigenvectors][k] is the unit eigenvector corresponding to [eigenvalues][k].
 */
data class SymmetricEigenN(
    val eigenvalues: DoubleArray,
    val eigenvectors: Array<DoubleArray>
) {
    fun smallestEigenvector(): DoubleArray = eigenvectors[0]

    /** Smallest eigenvalue (eigenvalues are sorted ascending). */
    fun minEigenvalue(): Double = eigenvalues.first()

    /** Second-smallest eigenvalue (smallest non-null eigenvalue for rank-(n-1) homogeneous systems). */
    fun secondMinEigenvalue(): Double = if (eigenvalues.size >= 2) eigenvalues[1] else eigenvalues.first()

    /** Largest eigenvalue (eigenvalues are sorted ascending). */
    fun maxEigenvalue(): Double = eigenvalues.last()

    /**
     * Singular-value condition number sqrt(lambda_max / lambda_min) for a full-rank
     * positive semi-definite normal matrix A^T A.
     */
    fun conditionNumber(): Double {
        val lMax = maxEigenvalue().coerceAtLeast(0.0)
        val lMin = minEigenvalue().coerceAtLeast(0.0)
        if (lMax <= 1e-30) return 1.0
        if (lMin <= 1e-14 * lMax) return 1e9
        return sqrt(lMax / lMin)
    }

    /**
     * Effective singular-value condition number sigma_max / sigma_{n-1} for rank-(n-1)
     * homogeneous least-squares systems A * x = 0 (ignoring the 1D nullspace eigenvalue[0]).
     */
    fun homogeneousConditionNumber(): Double {
        if (eigenvalues.size < 2) return 1.0
        val lMax = maxEigenvalue().coerceAtLeast(0.0)
        val lMinNonNull = secondMinEigenvalue().coerceAtLeast(1e-30)
        return sqrt(lMax / lMinNonNull)
    }
}


