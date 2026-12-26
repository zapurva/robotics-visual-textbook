package com.robotics.textbook.math

import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Result of fitting a 2D planar projective homography H in PGL(3) such that dst ~ H * src.
 */
data class HomographyResult(
    val h: Mat3,
    val hInverse: Mat3?,
    val rmsReprojectionError: Double,
    val conditionNumber: Double,
    val normalized: Boolean
)

/**
 * Planar Homography (PGL(3)) solver, Hartley isotropic normalization, projective invariants,
 * and calibrated planar pose decomposition H -> SE(3).
 */
object HomographySolver {

    private const val SQRT_2 = 1.4142135623730951

    /** Applies a projective homography H in P^2 to a 2D point p: u' ~ H * [p.x, p.y, 1]^T. */
    fun apply(h: Mat3, p: Vec2): Vec2? {
        val res = h * Vec3(p.x, p.y, 1.0)
        if (abs(res.z) < 1e-10) return null
        return Vec2(res.x / res.z, res.y / res.z)
    }

    /**
     * Computes the intersection of two 2D lines (p1-p2) and (p3-p4) in P^2 via cross products:
     *   l1 = p1~ x p2~,   l2 = p3~ x p4~,   v~ = l1 x l2.
     * Returns null if the lines are Euclidean-parallel (vanishing point at infinity, v.z == 0).
     */
    fun intersectLinesP2(p1: Vec2, p2: Vec2, p3: Vec2, p4: Vec2): Vec2? {
        val l1 = Vec3(p1.x, p1.y, 1.0) cross Vec3(p2.x, p2.y, 1.0)
        val l2 = Vec3(p3.x, p3.y, 1.0) cross Vec3(p4.x, p4.y, 1.0)
        val v = l1 cross l2
        if (abs(v.z) < 1e-9) return null
        return Vec2(v.x / v.z, v.y / v.z)
    }

    /**
     * 1D Projective Cross-Ratio of 4 collinear points (A, B, C, D):
     *   CR(A, B; C, D) = (|AC| * |BD|) / (|AD| * |BC|)
     * Strictly invariant under every planar homography H in PGL(3).
     */
    fun crossRatio(a: Vec2, b: Vec2, c: Vec2, d: Vec2): Double {
        val ac = (c - a).norm()
        val bd = (d - b).norm()
        val ad = (d - a).norm()
        val bc = (c - b).norm()
        val denom = ad * bc
        return if (denom > 1e-12) (ac * bd) / denom else Double.NaN
    }

    /**
     * Hartley (1997) isotropic similarity transform T mapping a 2D point set so its centroid
     * is at the origin (0, 0) and its mean Euclidean distance from the origin equals sqrt(2).
     */
    fun hartleyNormalization(points: List<Vec2>): Mat3 {
        require(points.isNotEmpty())
        var mx = 0.0
        var my = 0.0
        for (p in points) {
            mx += p.x
            my += p.y
        }
        mx /= points.size
        my /= points.size

        var meanDist = 0.0
        for (p in points) {
            val dx = p.x - mx
            val dy = p.y - my
            meanDist += sqrt(dx * dx + dy * dy)
        }
        meanDist /= points.size
        val scale = if (meanDist > 1e-9) SQRT_2 / meanDist else 1.0

        return Mat3(
            scale, 0.0, -scale * mx,
            0.0, scale, -scale * my,
            0.0, 0.0, 1.0
        )
    }

    /**
     * Solves for the 8-DOF planar homography H mapping [src] -> [dst] via Direct Linear Transform (DLT):
     *   dst_i~ x (H * src_i~) = 0  =>  A * h = 0  (2N x 9 homogeneous system).
     *
     * Set [normalize] = true for Hartley-normalized DLT (recommended), or false to inspect
     * the dramatic conditioning degradation of raw pixel coordinates.
     */
    fun solveDlt(
        src: List<Vec2>,
        dst: List<Vec2>,
        normalize: Boolean = true
    ): HomographyResult? {
        if (src.size < 4 || src.size != dst.size) return null

        val tSrc = if (normalize) hartleyNormalization(src) else Mat3.IDENTITY
        val tDst = if (normalize) hartleyNormalization(dst) else Mat3.IDENTITY

        val srcUse = if (normalize) src.map { apply(tSrc, it) ?: return null } else src
        val dstUse = if (normalize) dst.map { apply(tDst, it) ?: return null } else dst

        // Accumulate 9x9 normal matrix A^T A directly without allocating 2N x 9
        val ata = Array(9) { DoubleArray(9) }
        val r1 = DoubleArray(9)
        val r2 = DoubleArray(9)

        for (i in srcUse.indices) {
            val x = srcUse[i].x
            val y = srcUse[i].y
            val xp = dstUse[i].x
            val yp = dstUse[i].y

            r1[0] = -x; r1[1] = -y; r1[2] = -1.0
            r1[3] = 0.0; r1[4] = 0.0; r1[5] = 0.0
            r1[6] = xp * x; r1[7] = xp * y; r1[8] = xp

            r2[0] = 0.0; r2[1] = 0.0; r2[2] = 0.0
            r2[3] = -x; r2[4] = -y; r2[5] = -1.0
            r2[6] = yp * x; r2[7] = yp * y; r2[8] = yp

            for (a in 0 until 9) {
                for (b in a until 9) {
                    ata[a][b] += r1[a] * r1[b] + r2[a] * r2[b]
                }
            }
        }
        for (a in 0 until 9) for (b in 0 until a) ata[a][b] = ata[b][a]

        val eigen = LinearAlgebra.jacobiSymmetricEigen(ata)
        val hv = eigen.smallestEigenvector()
        val hNorm = Mat3(
            hv[0], hv[1], hv[2],
            hv[3], hv[4], hv[5],
            hv[6], hv[7], hv[8]
        )

        val hRaw = if (normalize) {
            val tDstInv = LinearAlgebra.invert3x3(tDst) ?: return null
            tDstInv * hNorm * tSrc
        } else {
            hNorm
        }

        // Canonical scale normalization: set H_22 = 1 if non-zero, otherwise unit Frobenius norm
        val scaleDiv = when {
            abs(hRaw.m22) > 1e-8 -> hRaw.m22
            else -> sqrt(hRaw.frobeniusNormSq()).coerceAtLeast(1e-12)
        }
        val h = hRaw * (1.0 / scaleDiv)
        val hInv = LinearAlgebra.invert3x3(h)

        var errSqSum = 0.0
        for (i in src.indices) {
            val proj = apply(h, src[i]) ?: return null
            errSqSum += (proj - dst[i]).normSq()
        }
        val rms = sqrt(errSqSum / src.size)

        return HomographyResult(
            h = h,
            hInverse = hInv,
            rmsReprojectionError = rms,
            conditionNumber = eigen.homogeneousConditionNumber(),
            normalized = normalize
        )
    }

    /**
     * Recovers the 6-DOF camera-from-plane pose T_CW in SE(3) from a planar homography H
     * mapping metric plane coordinates (X, Y, 0) -> image pixels (u, v) for known intrinsics K:
     *   H ~ K * [r1, r2, t]  =>  K^-1 * H = lambda * [r1, r2, t],   r3 = r1 x r2.
     *
     * Projects [r1, r2, r3] onto the nearest proper rotation in SO(3) via Markley's SVD projection
     * and guarantees positive depth t_z > 0 (plane in front of camera).
     */
    fun decomposePlanarPose(hPlaneToImage: Mat3, k: CameraIntrinsics): SE3? {
        val m = k.kInverse() * hPlaneToImage
        val c0 = m.col0()
        val c1 = m.col1()
        val c2 = m.col2()

        val n0 = c0.norm()
        val n1 = c1.norm()
        if (n0 < 1e-9 || n1 < 1e-9) return null

        var lambda = 0.5 * (n0 + n1)
        // Enforce cheirality: plane origin must lie in front of the camera (t_z > 0)
        if (c2.z / lambda < 0.0) {
            lambda = -lambda
        }

        val r1 = c0 / lambda
        val r2 = c1 / lambda
        val r3 = r1 cross r2
        val t = c2 / lambda

        val rApprox = Mat3.fromColumns(r1, r2, r3)
        val rExact = LinearAlgebra.closestRotationSO3(rApprox)
        return SE3(rotation = rExact, translation = t)
    }
}
