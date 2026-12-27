package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.max
import kotlin.math.sqrt

/** Result of fitting a rank-2 Fundamental Matrix F (u2^T F u1 = 0) via the 8-point algorithm. */
data class FundamentalResult(
    val f: Mat3,
    val rmsEpipolarDistPx: Double,
    val rmsSampsonPx: Double,
    val conditionNumber: Double,
    val normalized: Boolean,
    val isDegenerate: Boolean = false
)

/** Result of 8-point RANSAC Fundamental Matrix estimation with Sampson geometric error. */
data class RansacFundamentalResult(
    val f: Mat3,
    val inliers: List<Pair<Vec2, Vec2>>,
    val totalMatches: Int,
    val rmsSampsonPx: Double,
    val rmsEpipolarDistPx: Double
) {
    val inlierRatio: Double
        get() = if (totalMatches > 0) inliers.size.toDouble() / totalMatches else 0.0
}

/** One triangulated 3D landmark in Camera 1 coordinates along with geometric quality metrics. */
data class TriangulatedPoint(
    val pointCam1: Vec3,
    val pixel1: Vec2,
    val pixel2: Vec2,
    val depth1: Double,
    val depth2: Double,
    val parallaxDeg: Double,
    val reprojectionErrorPx: Double
)

/** One of the 4 candidate twisted-pair poses from Essential Matrix SVD decomposition. */
data class CheiralityCandidate(
    val label: String,
    val pose21: SE3,
    val inFrontCount: Int,
    val totalTested: Int,
    val triangulated: List<TriangulatedPoint>
)

/** Full Essential Matrix decomposition & cheirality disambiguation result. */
data class EssentialDecompositionResult(
    val essential: Mat3,
    val bestPose21: SE3,
    val bestIndex: Int,
    val candidates: List<CheiralityCandidate>,
    val validPoints: List<TriangulatedPoint>,
    val medianParallaxDeg: Double,
    val medianDepthCam1: Double
)

/**
 * Two-View Epipolar Geometry & DLT Triangulation algorithms for Chapter 9:
 *  - Essential (E = [t]_x R) and Fundamental (F = K2^-T E K1^-1) matrices
 *  - Epipolar lines, epipoles, and Sampson first-order geometric error
 *  - Hartley-normalized 8-point algorithm with SVD rank-2 enforcement
 *  - Seeded 8-point RANSAC with Sampson distance
 *  - Linear 4x4 DLT triangulation & parallax angle calculation
 *  - 4-fold Essential Matrix SVD decomposition & cheirality disambiguation
 */
object EpipolarGeometry {

    private val W_ROT = Mat3(
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    )

    /** Constructs the exact Essential Matrix E = [t_hat]_x * R from relative pose T_21 = [R | t]. */
    fun essentialFromPose(t21: SE3): Mat3 {
        val t = t21.translation.normalized()
        val tSkew = Mat3(
            0.0, -t.z, t.y,
            t.z, 0.0, -t.x,
            -t.y, t.x, 0.0
        )
        return tSkew * t21.rotation.matrix
    }

    /** Maps Essential Matrix E -> Fundamental Matrix F = K2^-T * E * K1^-1 (unit Frobenius norm). */
    fun fundamentalFromEssential(
        e: Mat3,
        k1: CameraIntrinsics,
        k2: CameraIntrinsics = k1
    ): Mat3 {
        val raw = k2.kInverse().transpose() * e * k1.kInverse()
        val n = sqrt(raw.frobeniusNormSq()).coerceAtLeast(1e-15)
        return raw * (1.0 / n)
    }

    /** Upgrades Fundamental Matrix F -> calibrated Essential Matrix E = proj_E(K2^T F K1). */
    fun essentialFromFundamental(
        f: Mat3,
        k1: CameraIntrinsics,
        k2: CameraIntrinsics = k1
    ): Mat3 = projectToEssentialManifold(k2.kMatrix().transpose() * f * k1.kMatrix())

    /** Projects an arbitrary 3x3 matrix onto the Essential manifold (singular values [1, 1, 0]). */
    fun projectToEssentialManifold(eRaw: Mat3): Mat3 {
        val svd = LinearAlgebra.svd3x3(eRaw)
        val diag110 = Mat3(
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 0.0
        )
        return svd.u * diag110 * svd.v.transpose()
    }

    /** Enforces exact rank-2 constraint (sigma_3 = 0) on a Fundamental Matrix F. */
    fun enforceRank2(fRaw: Mat3): Mat3 {
        val svd = LinearAlgebra.svd3x3(fRaw)
        val diag = Mat3(
            svd.singularValues.x, 0.0, 0.0,
            0.0, svd.singularValues.y, 0.0,
            0.0, 0.0, 0.0
        )
        val f2 = svd.u * diag * svd.v.transpose()
        val n = sqrt(f2.frobeniusNormSq()).coerceAtLeast(1e-15)
        return f2 * (1.0 / n)
    }

    /** Epipolar line l_2 = F * [u1, v1, 1]^T in Image 2 (satisfies l_2^T * u2_tilde = 0). */
    fun epipolarLineIn2(f: Mat3, u1: Vec2): Vec3 = f * Vec3(u1.x, u1.y, 1.0)

    /** Epipolar line l_1 = F^T * [u2, v2, 1]^T in Image 1 (satisfies l_1^T * u1_tilde = 0). */
    fun epipolarLineIn1(f: Mat3, u2: Vec2): Vec3 = f.transpose() * Vec3(u2.x, u2.y, 1.0)

    /**
     * Computes finite epipoles (e_1 in Image 1, e_2 in Image 2) from F * e_1 = 0 and F^T * e_2 = 0.
     * Returns null for an epipole if it lies at infinity (pure lateral stereo parallel to image plane).
     */
    fun epipoles(f: Mat3): Pair<Vec2?, Vec2?> {
        val svd = LinearAlgebra.svd3x3(f)
        if (!svd.singularValues.x.isFinite() || svd.singularValues.x < 1e-12) {
            return null to null
        }
        val e1h = svd.v.col2()
        val e2h = svd.u.col2()
        val e1 = if (abs(e1h.z) > 1e-7) Vec2(e1h.x / e1h.z, e1h.y / e1h.z) else null
        val e2 = if (abs(e2h.z) > 1e-7) Vec2(e2h.x / e2h.z, e2h.y / e2h.z) else null
        return e1 to e2
    }

    /**
     * Clips a projective 2D line l = [a, b, c]^T (a*x + b*y + c = 0) against rectangle [0, w] x [0, h].
     * Returns the two boundary endpoints if the line intersects the image rectangle, or null otherwise.
     */
    fun clipLineToRect(line: Vec3, width: Double, height: Double): Pair<Vec2, Vec2>? {
        val a = line.x
        val b = line.y
        val c = line.z
        val pts = ArrayList<Vec2>(4)
        val eps = 1e-9

        if (abs(b) > eps) {
            val yLeft = -c / b
            if (yLeft in -1e-4..(height + 1e-4)) pts.add(Vec2(0.0, yLeft.coerceIn(0.0, height)))
            val yRight = -(a * width + c) / b
            if (yRight in -1e-4..(height + 1e-4)) pts.add(Vec2(width, yRight.coerceIn(0.0, height)))
        }
        if (abs(a) > eps) {
            val xTop = -c / a
            if (xTop in -1e-4..(width + 1e-4)) pts.add(Vec2(xTop.coerceIn(0.0, width), 0.0))
            val xBot = -(b * height + c) / a
            if (xBot in -1e-4..(width + 1e-4)) pts.add(Vec2(xBot.coerceIn(0.0, width), height))
        }

        // Deduplicate corner intersections
        val unique = ArrayList<Vec2>(4)
        for (p in pts) {
            if (unique.none { (it - p).norm() < 1e-2 }) unique.add(p)
        }
        if (unique.size < 2) return null
        return unique[0] to unique[1]
    }

    /** Sampson first-order squared geometric reprojection distance (in pixels^2). */
    fun sampsonErrorSq(f: Mat3, u1: Vec2, u2: Vec2): Double {
        val p1 = Vec3(u1.x, u1.y, 1.0)
        val p2 = Vec3(u2.x, u2.y, 1.0)
        val fp1 = f * p1
        val ftP2 = f.transpose() * p2
        val num = p2 dot fp1
        val denom = fp1.x * fp1.x + fp1.y * fp1.y + ftP2.x * ftP2.x + ftP2.y * ftP2.y
        if (denom < 1e-18) return Double.POSITIVE_INFINITY
        return (num * num) / denom
    }

    /** Symmetric perpendicular distance from each pixel to its corresponding epipolar line (in pixels). */
    fun symmetricEpipolarDistPx(f: Mat3, u1: Vec2, u2: Vec2): Double {
        val p1 = Vec3(u1.x, u1.y, 1.0)
        val p2 = Vec3(u2.x, u2.y, 1.0)
        val l2 = f * p1
        val l1 = f.transpose() * p2
        val alg = abs(p2 dot l2)
        val d2 = alg / sqrt(l2.x * l2.x + l2.y * l2.y).coerceAtLeast(1e-12)
        val d1 = alg / sqrt(l1.x * l1.x + l1.y * l1.y).coerceAtLeast(1e-12)
        return 0.5 * (d1 + d2)
    }

    /**
     * Solves for the rank-2 Fundamental Matrix F (u2^T F u1 = 0) via Hartley's Normalized
     * 8-Point Algorithm (or raw unnormalized when [normalize] = false to demonstrate conditioning).
     */
    fun solveFundamental8Point(
        pts1: List<Vec2>,
        pts2: List<Vec2>,
        normalize: Boolean = true
    ): FundamentalResult? {
        if (pts1.size < 8 || pts1.size != pts2.size) return null

        val t1 = if (normalize) HomographySolver.hartleyNormalization(pts1) else Mat3.IDENTITY
        val t2 = if (normalize) HomographySolver.hartleyNormalization(pts2) else Mat3.IDENTITY
        val n1 = if (normalize) pts1.map { HomographySolver.apply(t1, it) ?: return null } else pts1
        val n2 = if (normalize) pts2.map { HomographySolver.apply(t2, it) ?: return null } else pts2

        val aRows = Array(n1.size) { i ->
            val x1 = n1[i].x
            val y1 = n1[i].y
            val x2 = n2[i].x
            val y2 = n2[i].y
            doubleArrayOf(
                x2 * x1, x2 * y1, x2,
                y2 * x1, y2 * y1, y2,
                x1, y1, 1.0
            )
        }

        val svd = LinearAlgebra.svdThin(aRows, maxSweeps = 50)
        val sMax = svd.maxSingularValue()
        if (sMax <= 1e-15) return null
        val cond = svd.homogeneousConditionNumber()
        // Coplanar scenes or pure rotations yield nullspace dimension >= 2 (sigma_8 / sigma_1 collapses)
        val isDegenerate = if (normalize) {
            svd.secondMinSingularValue() < 1e-3 * sMax || cond > 1e3
        } else {
            svd.secondMinSingularValue() < 1e-11 * sMax
        }

        val fv = svd.smallestRightSingularVector()
        val fNormRaw = Mat3(
            fv[0], fv[1], fv[2],
            fv[3], fv[4], fv[5],
            fv[6], fv[7], fv[8]
        )

        // Enforce exact rank-2 (sigma_3 = 0) BEFORE un-normalizing; T2^T * F_norm * T1 preserves rank-2
        val fNormRank2 = enforceRank2(fNormRaw)
        val fUnnorm = if (normalize) t2.transpose() * fNormRank2 * t1 else fNormRank2
        val fFrob = sqrt(fUnnorm.frobeniusNormSq()).coerceAtLeast(1e-15)
        val fFinal = fUnnorm * (1.0 / fFrob)

        var epiSqSum = 0.0
        var sampSqSum = 0.0
        for (i in pts1.indices) {
            val dEpi = symmetricEpipolarDistPx(fFinal, pts1[i], pts2[i])
            val dSampSq = sampsonErrorSq(fFinal, pts1[i], pts2[i])
            epiSqSum += dEpi * dEpi
            sampSqSum += dSampSq
        }

        return FundamentalResult(
            f = fFinal,
            rmsEpipolarDistPx = sqrt(epiSqSum / pts1.size),
            rmsSampsonPx = sqrt(sampSqSum / pts1.size),
            conditionNumber = cond,
            normalized = normalize,
            isDegenerate = isDegenerate
        )
    }

    /**
     * Seeded 8-Point RANSAC Fundamental Matrix estimator using Sampson geometric distance,
     * followed by full-inlier normalized 8-point refit.
     */
    fun estimateFundamentalRansac(
        matches: List<Pair<Vec2, Vec2>>,
        sampsonThreshPx: Double = 2.5,
        maxIters: Int = 450,
        seed: Long = 2026L
    ): RansacFundamentalResult? {
        if (matches.size < 8) return null
        val rng = java.util.Random(seed)
        val threshSq = sampsonThreshPx * sampsonThreshPx

        var bestInliers = IntArray(0)
        var bestErrSum = Double.POSITIVE_INFINITY
        val sample = IntArray(8)

        for (iter in 0 until maxIters) {
            var k = 0
            var tries = 0
            while (k < 8 && tries < 64) {
                tries++
                val c = rng.nextInt(matches.size)
                var dup = false
                for (p in 0 until k) if (sample[p] == c) { dup = true; break }
                if (!dup) sample[k++] = c
            }
            if (k < 8) break

            val p1 = List(8) { matches[sample[it]].first }
            val p2 = List(8) { matches[sample[it]].second }
            val cand = solveFundamental8Point(p1, p2, normalize = true) ?: continue
            val f = cand.f

            val inliers = IntArray(matches.size)
            var count = 0
            var errSum = 0.0
            for (i in matches.indices) {
                val eSq = sampsonErrorSq(f, matches[i].first, matches[i].second)
                if (eSq < threshSq) {
                    inliers[count++] = i
                    errSum += eSq
                }
            }

            if (count > bestInliers.size || (count == bestInliers.size && errSum < bestErrSum)) {
                bestInliers = inliers.copyOf(count)
                bestErrSum = errSum
                if (count > matches.size * 0.85 && iter > 80) break
            }
        }

        if (bestInliers.size < 8) return null
        val inlierMatches = bestInliers.map { matches[it] }
        val refit = solveFundamental8Point(
            pts1 = inlierMatches.map { it.first },
            pts2 = inlierMatches.map { it.second },
            normalize = true
        ) ?: return null

        return RansacFundamentalResult(
            f = refit.f,
            inliers = inlierMatches,
            totalMatches = matches.size,
            rmsSampsonPx = refit.rmsSampsonPx,
            rmsEpipolarDistPx = refit.rmsEpipolarDistPx
        )
    }

    /**
     * Linear 4x4 Direct Linear Transform (DLT) triangulation in calibrated normalized coordinates.
     *
     * Camera 1 sits at T_1W = [I | 0], Camera 2 has pose T_21 = [R | t].
     * Solves A * X_tilde = 0 (4x4 homogeneous system) via Jacobi eigensolver on A^T A.
     */
    fun triangulatePointDlt(
        pixel1: Vec2,
        pixel2: Vec2,
        pose21: SE3,
        k1: CameraIntrinsics,
        k2: CameraIntrinsics = k1,
        dist1: DistortionCoeffs = DistortionCoeffs.ZERO,
        dist2: DistortionCoeffs = DistortionCoeffs.ZERO
    ): TriangulatedPoint? {
        val x1 = k1.unprojectToNormalized(pixel1, dist1)
        val x2 = k2.unprojectToNormalized(pixel2, dist2)

        val r = pose21.rotation.matrix
        val t = pose21.translation

        // Rows of P1 = [I | 0] and P2 = [R | t]
        val rows = arrayOf(
            // x1 * P1_row2 - P1_row0 = [-1, 0, x1, 0]
            doubleArrayOf(-1.0, 0.0, x1.x, 0.0),
            // y1 * P1_row2 - P1_row1 = [0, -1, y1, 0]
            doubleArrayOf(0.0, -1.0, x1.y, 0.0),
            // x2 * P2_row2 - P2_row0
            doubleArrayOf(
                x2.x * r.m20 - r.m00,
                x2.x * r.m21 - r.m01,
                x2.x * r.m22 - r.m02,
                x2.x * t.z - t.x
            ),
            // y2 * P2_row2 - P2_row1
            doubleArrayOf(
                x2.y * r.m20 - r.m10,
                x2.y * r.m21 - r.m11,
                x2.y * r.m22 - r.m12,
                x2.y * t.z - t.y
            )
        )

        // Row-normalize each constraint for numerical balance and solve directly via thin SVD (no A^T A)
        for (rw in rows) {
            val n = sqrt(rw[0] * rw[0] + rw[1] * rw[1] + rw[2] * rw[2] + rw[3] * rw[3]).coerceAtLeast(1e-12)
            for (k in 0 until 4) rw[k] /= n
        }

        val svd = LinearAlgebra.svdThin(rows, maxSweeps = 35)
        val xv = svd.smallestRightSingularVector()
        if (abs(xv[3]) < 1e-10) return null

        val p1 = Vec3(xv[0] / xv[3], xv[1] / xv[3], xv[2] / xv[3])
        if (!p1.x.isFinite() || !p1.y.isFinite() || !p1.z.isFinite()) return null

        val p2 = pose21 * p1
        val d1 = p1.z
        val d2 = p2.z

        // Parallax angle between camera rays in Camera 1 frame
        val c2In1 = pose21.inverse().translation
        val ray1 = p1.normalized()
        val ray2 = (p1 - c2In1).normalized()
        val cosAlpha = (ray1 dot ray2).coerceIn(-1.0, 1.0)
        val parallaxDeg = acos(cosAlpha) * 180.0 / PI

        // Reprojection error in both cameras
        val u1Hat = k1.projectDistorted(p1, dist1)
        val u2Hat = k2.projectDistorted(p2, dist2)
        val errPx = if (u1Hat != null && u2Hat != null) {
            0.5 * ((u1Hat - pixel1).norm() + (u2Hat - pixel2).norm())
        } else {
            Double.POSITIVE_INFINITY
        }

        return TriangulatedPoint(
            pointCam1 = p1,
            pixel1 = pixel1,
            pixel2 = pixel2,
            depth1 = d1,
            depth2 = d2,
            parallaxDeg = parallaxDeg,
            reprojectionErrorPx = errPx
        )
    }

    /**
     * Performs the 4-fold Hartley & Zisserman SVD decomposition of Essential Matrix E
     * into the 4 twisted-pair candidate poses (R = U W^{±1} V^T, t = ±u_3), triangulates
     * all correspondences for each candidate, and selects the unique physically valid pose
     * maximizing positive depth in BOTH cameras (Z_1 > 0 and Z_2 > 0).
     */
    fun decomposeEssentialAndCheirality(
        eRaw: Mat3,
        matches: List<Pair<Vec2, Vec2>>,
        k1: CameraIntrinsics,
        k2: CameraIntrinsics = k1,
        maxDepthBaselineUnits: Double = 200.0,
        dist1: DistortionCoeffs = DistortionCoeffs.ZERO,
        dist2: DistortionCoeffs = DistortionCoeffs.ZERO
    ): EssentialDecompositionResult? {
        if (matches.isEmpty()) return null
        val svd = LinearAlgebra.svd3x3(eRaw)
        val s1 = svd.singularValues.x
        val s2 = svd.singularValues.y
        // Guard zero or rank-1 Essential matrices (valid E must have two positive singular values)
        if (!s1.isFinite() || !s2.isFinite() || s1 <= 1e-12 || s2 <= 1e-3 * s1) return null

        // Ensure proper rotations det(U) = +1 and det(V) = +1 (negating col2 preserves U diag(1,1,0) V^T)
        val u = if (svd.u.det() < 0.0) {
            Mat3.fromColumns(svd.u.col0(), svd.u.col1(), -svd.u.col2())
        } else {
            svd.u
        }
        val v = if (svd.v.det() < 0.0) {
            Mat3.fromColumns(svd.v.col0(), svd.v.col1(), -svd.v.col2())
        } else {
            svd.v
        }

        val eClean = u * Mat3(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0) * v.transpose()
        val u3 = u.col2().normalized()
        val rA = LinearAlgebra.closestRotationSO3(u * W_ROT * v.transpose())
        val rB = LinearAlgebra.closestRotationSO3(u * W_ROT.transpose() * v.transpose())

        val rawCandidates = listOf(
            "(R₁, +t)" to SE3(rA, u3),
            "(R₁, −t)" to SE3(rA, -u3),
            "(R₂, +t)" to SE3(rB, u3),
            "(R₂, −t)" to SE3(rB, -u3)
        )

        val evaluated = rawCandidates.map { (label, pose) ->
            val valid = ArrayList<TriangulatedPoint>(matches.size)
            for ((p1, p2) in matches) {
                val tri = triangulatePointDlt(p1, p2, pose, k1, k2, dist1, dist2) ?: continue
                if (tri.depth1 > 1e-3 && tri.depth2 > 1e-3 &&
                    tri.depth1 < maxDepthBaselineUnits && tri.depth2 < maxDepthBaselineUnits
                ) {
                    valid.add(tri)
                }
            }
            CheiralityCandidate(
                label = label,
                pose21 = pose,
                inFrontCount = valid.size,
                totalTested = matches.size,
                triangulated = valid
            )
        }

        fun medianReproj(cand: CheiralityCandidate): Double {
            if (cand.triangulated.isEmpty()) return Double.POSITIVE_INFINITY
            val errs = cand.triangulated.map { it.reprojectionErrorPx }.sorted()
            return errs[errs.size / 2]
        }

        var bestIdx = 0
        var bestMedErr = medianReproj(evaluated[0])
        for (i in 1 until evaluated.size) {
            val cand = evaluated[i]
            val best = evaluated[bestIdx]
            if (cand.inFrontCount > best.inFrontCount) {
                bestIdx = i
                bestMedErr = medianReproj(cand)
            } else if (cand.inFrontCount == best.inFrontCount && cand.inFrontCount > 0) {
                val medErr = medianReproj(cand)
                if (medErr < bestMedErr) {
                    bestIdx = i
                    bestMedErr = medErr
                }
            }
        }
        val winner = evaluated[bestIdx]
        // Reject when no twisted-pair candidate places any point in front of both cameras
        if (winner.inFrontCount == 0) return null

        val filtered = winner.triangulated.filter { it.reprojectionErrorPx < 15.0 }
            .ifEmpty { winner.triangulated }

        val sortedParallax = filtered.map { it.parallaxDeg }.sorted()
        val sortedDepth = filtered.map { it.depth1 }.sorted()
        val medParallax = if (sortedParallax.isNotEmpty()) sortedParallax[sortedParallax.size / 2] else 0.0
        val medDepth = if (sortedDepth.isNotEmpty()) sortedDepth[sortedDepth.size / 2] else 0.0

        return EssentialDecompositionResult(
            essential = eClean,
            bestPose21 = winner.pose21,
            bestIndex = bestIdx,
            candidates = evaluated,
            validPoints = filtered,
            medianParallaxDeg = medParallax,
            medianDepthCam1 = medDepth
        )
    }

    /**
     * Generates a rich multi-depth 3D landmark scene (foreground cube, midground pyramid,
     * background frame — 36 distinct points) for interactive epipolar & triangulation exploration.
     */
    fun generateMultiDepthScene(): List<Vec3> {
        val pts = ArrayList<Vec3>(40)
        // 1. Foreground wireframe cube (8 corners + 4 mid-edge points) at Z ~ 2.4..3.1
        val cx = -0.35; val cy = 0.12; val cz = 2.75; val hs = 0.36
        for (dx in listOf(-hs, hs)) {
            for (dy in listOf(-hs, hs)) {
                for (dz in listOf(-hs, hs)) {
                    pts.add(Vec3(cx + dx, cy + dy, cz + dz))
                }
            }
        }
        pts.add(Vec3(cx, cy - hs, cz - hs))
        pts.add(Vec3(cx, cy + hs, cz - hs))
        pts.add(Vec3(cx - hs, cy, cz - hs))
        pts.add(Vec3(cx + hs, cy, cz - hs))

        // 2. Midground pyramid / prism at Z ~ 3.6..4.4 on the right
        val px = 0.52; val py = -0.08; val pz = 4.0; val ps = 0.42
        pts.add(Vec3(px, py - ps, pz - ps)) // apex toward camera
        pts.add(Vec3(px - ps, py + ps, pz - 0.15))
        pts.add(Vec3(px + ps, py + ps, pz - 0.15))
        pts.add(Vec3(px + ps, py + ps, pz + ps))
        pts.add(Vec3(px - ps, py + ps, pz + ps))
        pts.add(Vec3(px, py, pz + ps * 0.6))
        pts.add(Vec3(px - ps * 0.5, py + ps * 0.4, pz - 0.25))
        pts.add(Vec3(px + ps * 0.5, py + ps * 0.4, pz - 0.25))

        // 3. Background varied-depth 4x4 grid at Z ~ 5.2..6.2 (non-coplanar!)
        for (r in 0 until 4) {
            for (c in 0 until 4) {
                val x = -1.15 + c * 0.77
                val y = -0.82 + r * 0.55
                val z = 5.4 + 0.38 * ((r + c) % 3) - 0.18 * (r % 2)
                pts.add(Vec3(x, y, z))
            }
        }
        return pts
    }
}
