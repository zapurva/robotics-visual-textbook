package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cbrt
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * One planar calibration observation: a list of 2D metric plane points (X, Y) on Z_W = 0
 * paired with their observed image pixel coordinates (u, v).
 */
data class PlanarCalibrationView(
    val planePoints: List<Vec2>,
    val imagePoints: List<Vec2>
)

/**
 * Closed-form result from Zhang's (2000) Image of the Absolute Conic (IAC) solver.
 */
data class ZhangClosedFormResult(
    val intrinsics: CameraIntrinsics,
    val skew: Double,
    val poses: List<SE3>,
    val homographies: List<Mat3>,
    val rmsReprojectionPx: Double,
    val iacConditionNumber: Double,
    val smallestEigenvalue: Double,
    val secondSmallestEigenvalue: Double,
    val isDegenerate: Boolean
)

/**
 * Full nonlinear Levenberg-Marquardt refinement result (with Schur-complement elimination
 * of the 6-DOF per-view SE(3) pose blocks).
 */
data class CalibrationLmResult(
    val intrinsics: CameraIntrinsics,
    val distortion: DistortionCoeffs,
    val poses: List<SE3>,
    val initialRmsPx: Double,
    val finalRmsPx: Double,
    val rmsHistory: List<Double>,
    val iterations: Int,
    val refinedDistortion: Boolean
)

/**
 * Result of targetless Pure-Rotation Self-Calibration from inter-frame homographies
 * H_i = K * R_i * K^-1 satisfying H_i * omega* * H_i^T = omega*.
 */
data class PureRotationCalibrationResult(
    val intrinsics: CameraIntrinsics,
    val focalLengthPx: Double,
    val rotations: List<SO3>,
    val rotationAnglesDeg: List<Double>,
    val meanAlgebraicResidual: Double,
    val pairCount: Int
)

/**
 * Camera calibration algorithms for Chapter 8:
 *  1. Zhang (2000) closed-form IAC solver: omega = K^-T K^-1 from >= 3 planar homographies.
 *  2. Schur-complement Levenberg-Marquardt joint optimization on (K, k1, k2, {T_i in SE(3)}).
 *  3. Pure-rotation self-calibration from inter-frame homographies H = K R K^-1.
 */
object CameraCalibration {

    /** Generates a centered metric checkerboard grid of (cols x rows) inner corners on Z_W = 0. */
    fun generateCheckerboardPlane(cols: Int, rows: Int, squareSize: Double = 1.0): List<Vec2> {
        val halfW = (cols - 1) * squareSize * 0.5
        val halfH = (rows - 1) * squareSize * 0.5
        val pts = ArrayList<Vec2>(cols * rows)
        for (r in 0 until rows) {
            for (c in 0 until cols) {
                pts.add(Vec2(c * squareSize - halfW, r * squareSize - halfH))
            }
        }
        return pts
    }

    /**
     * Solves Zhang's (2000) closed-form intrinsics K from planar calibration views via the
     * Image of the Absolute Conic omega = K^-T K^-1.
     *
     * Pre-normalizes image pixels by a known similarity transform S so entries of V^T V
     * stay O(1) instead of spanning 1e12, then un-normalizes K = S^-1 * K_tilde.
     *
     * When [zeroSkew] is true (modern CMOS rectangular pixels), enforces B_12 = 0 (5-vector b),
     * which requires >= 3 views (or >= 2 with non-coplanar tilts) and is dramatically more
     * resilient to manual 4-corner noise.
     */
    fun solveZhangClosedForm(
        views: List<PlanarCalibrationView>,
        imageWidth: Int,
        imageHeight: Int,
        zeroSkew: Boolean = true
    ): ZhangClosedFormResult? {
        val minViews = if (zeroSkew) 2 else 3
        if (views.size < minViews) return null

        // Similarity transform S normalizing image coordinates to roughly [-0.5, 0.5]
        val scale = 0.5 * (imageWidth + imageHeight).toDouble().coerceAtLeast(1.0)
        val cx0 = imageWidth * 0.5
        val cy0 = imageHeight * 0.5
        val sNorm = Mat3(
            1.0 / scale, 0.0, -cx0 / scale,
            0.0, 1.0 / scale, -cy0 / scale,
            0.0, 0.0, 1.0
        )

        val homographies = ArrayList<Mat3>(views.size)
        val normHomographies = ArrayList<Mat3>(views.size)
        for (v in views) {
            val hRes = HomographySolver.solveDlt(v.planePoints, v.imagePoints, normalize = true) ?: return null
            homographies.add(hRes.h)
            normHomographies.add(sNorm * hRes.h)
        }

        val dim = if (zeroSkew) 5 else 6
        val vRows = ArrayList<DoubleArray>(2 * normHomographies.size)

        fun vRowFull(h: Mat3, p: Int, q: Int): DoubleArray {
            val hp = when (p) { 0 -> h.col0(); 1 -> h.col1(); else -> h.col2() }
            val hq = when (q) { 0 -> h.col0(); 1 -> h.col1(); else -> h.col2() }
            return doubleArrayOf(
                hp.x * hq.x,
                hp.x * hq.y + hp.y * hq.x,
                hp.y * hq.y,
                hp.z * hq.x + hp.x * hq.z,
                hp.z * hq.y + hp.y * hq.z,
                hp.z * hq.z
            )
        }

        fun packRow(full: DoubleArray): DoubleArray = if (zeroSkew) {
            doubleArrayOf(full[0], full[2], full[3], full[4], full[5])
        } else {
            full
        }

        for (hTilde in normHomographies) {
            val v12 = vRowFull(hTilde, 0, 1)
            val v11 = vRowFull(hTilde, 0, 0)
            val v22 = vRowFull(hTilde, 1, 1)
            val diff = DoubleArray(6) { k -> v11[k] - v22[k] }

            val r1 = packRow(v12)
            val r2 = packRow(diff)

            // Jointly normalize (r1, r2) by the view's max row norm so different camera distances
            // have equal influence WITHOUT amplifying pure O(eps) noise in r1 on fronto-parallel views
            val n1 = sqrt(r1.sumOf { it * it })
            val n2 = sqrt(r2.sumOf { it * it })
            val viewNorm = max(n1, n2).coerceAtLeast(1e-12)
            for (k in 0 until dim) {
                r1[k] /= viewNorm
                r2[k] /= viewNorm
            }

            vRows.add(r1)
            vRows.add(r2)
        }

        val svd = LinearAlgebra.svdThin(vRows.toTypedArray(), maxSweeps = 60)
        val bVec = svd.smallestRightSingularVector()
        val sMin = svd.minSingularValue()
        val sSecondMin = svd.secondMinSingularValue()
        val sMax = svd.maxSingularValue().coerceAtLeast(1e-15)
        val eigMin = sMin * sMin
        val eigSecondMin = sSecondMin * sSecondMin
        val cond = svd.homogeneousConditionNumber()
        // Degenerate if the second-smallest singular value is near zero (rank deficiency >= 2, e.g. parallel planes)
        val isDegenerate = sSecondMin < 1e-3 * sMax || cond > 250.0

        var b11: Double
        var b12: Double
        var b22: Double
        var b13: Double
        var b23: Double
        var b33: Double
        if (zeroSkew) {
            b11 = bVec[0]; b12 = 0.0; b22 = bVec[1]; b13 = bVec[2]; b23 = bVec[3]; b33 = bVec[4]
        } else {
            b11 = bVec[0]; b12 = bVec[1]; b22 = bVec[2]; b13 = bVec[3]; b23 = bVec[4]; b33 = bVec[5]
        }

        // Enforce positive sign on B_11 so omega is positive definite
        if (b11 < 0.0) {
            b11 = -b11; b12 = -b12; b22 = -b22; b13 = -b13; b23 = -b23; b33 = -b33
        }

        val denom = b11 * b22 - b12 * b12
        if (b11 <= 1e-12 || denom <= 1e-12) return null

        val v0Norm = (b12 * b13 - b11 * b23) / denom
        val lambda = b33 - (b13 * b13 + v0Norm * (b12 * b13 - b11 * b23)) / b11
        if (lambda <= 1e-12) return null

        val alphaNorm = sqrt(lambda / b11)
        val betaNorm = sqrt(lambda * b11 / denom)
        val gammaNorm = -b12 * alphaNorm * alphaNorm * betaNorm / lambda
        val u0Norm = gammaNorm * v0Norm / betaNorm - b13 * alphaNorm * alphaNorm / lambda

        // Un-normalize back to original image pixels via K = S^-1 * K_tilde
        val fx = alphaNorm * scale
        val fy = betaNorm * scale
        val skew = gammaNorm * scale
        val cx = u0Norm * scale + cx0
        val cy = v0Norm * scale + cy0

        if (!fx.isFinite() || !fy.isFinite() || !cx.isFinite() || !cy.isFinite() || fx <= 10.0 || fy <= 10.0) {
            return null
        }

        val intrinsics = CameraIntrinsics(
            fx = fx,
            fy = fy,
            cx = cx,
            cy = cy,
            width = imageWidth,
            height = imageHeight,
            skew = if (zeroSkew) 0.0 else skew
        )

        // Recover per-view SE(3) poses T_CW = [R_i | t_i] using each view's target centroid for cheirality
        val poses = ArrayList<SE3>(views.size)
        for (i in homographies.indices) {
            val pts = views[i].planePoints
            val centroid = if (pts.isNotEmpty()) {
                Vec2(pts.sumOf { it.x } / pts.size, pts.sumOf { it.y } / pts.size)
            } else {
                Vec2.ZERO
            }
            val pose = HomographySolver.decomposePlanarPose(homographies[i], intrinsics, centroid) ?: return null
            poses.add(pose)
        }

        val rms = computeRmsReprojectionError(views, intrinsics, DistortionCoeffs.ZERO, poses)

        return ZhangClosedFormResult(
            intrinsics = intrinsics,
            skew = skew,
            poses = poses,
            homographies = homographies,
            rmsReprojectionPx = rms,
            iacConditionNumber = cond,
            smallestEigenvalue = eigMin,
            secondSmallestEigenvalue = eigSecondMin,
            isDegenerate = isDegenerate
        )
    }

    /**
     * Zhang (2000) Section 3.3 closed-form linear least-squares initializer for radial lens distortion
     * (k1, k2) given intrinsics K and planar view poses {T_i}:
     *   [ (u - cx)*r^2   (u - cx)*r^4 ] [ k1 ] = [ u_obs - u_ideal ]
     *   [ (v - cy)*r^2   (v - cy)*r^4 ] [ k2 ]   [ v_obs - v_ideal ]
     */
    fun estimateRadialDistortionClosedForm(
        views: List<PlanarCalibrationView>,
        intrinsics: CameraIntrinsics,
        poses: List<SE3>
    ): DistortionCoeffs {
        if (views.size != poses.size || views.isEmpty()) return DistortionCoeffs.ZERO
        val rows = ArrayList<DoubleArray>()
        val rhs = ArrayList<Double>()

        for (i in views.indices) {
            val pose = poses[i]
            val ptsW = views[i].planePoints
            val ptsU = views[i].imagePoints
            for (j in ptsW.indices) {
                val pc = pose * Vec3(ptsW[j].x, ptsW[j].y, 0.0)
                if (pc.z <= 1e-5) continue
                val x = pc.x / pc.z
                val y = pc.y / pc.z
                val r2 = x * x + y * y
                val r4 = r2 * r2
                val duIdeal = intrinsics.fx * x + intrinsics.skew * y
                val dvIdeal = intrinsics.fy * y
                val uIdeal = duIdeal + intrinsics.cx
                val vIdeal = dvIdeal + intrinsics.cy

                rows.add(doubleArrayOf(duIdeal * r2, duIdeal * r4))
                rhs.add(ptsU[j].x - uIdeal)
                rows.add(doubleArrayOf(dvIdeal * r2, dvIdeal * r4))
                rhs.add(ptsU[j].y - vIdeal)
            }
        }
        if (rows.size < 4) return DistortionCoeffs.ZERO
        val qr = LinearAlgebra.solveLeastSquaresQr(rows.toTypedArray(), rhs.toDoubleArray(), eps = 1e-12)
        val sol = qr.solution ?: return DistortionCoeffs.ZERO
        val k1 = sol[0]
        val k2 = sol[1]
        if (!k1.isFinite() || !k2.isFinite()) return DistortionCoeffs.ZERO
        return DistortionCoeffs(k1 = k1.coerceIn(-2.0, 2.0), k2 = k2.coerceIn(-2.0, 2.0))
    }

    /**
     * Nonlinear Maximum-Likelihood refinement via Schur-Complement Levenberg-Marquardt
     * with Nielsen (1999) trust-region gain ratio damping.
     *
     * Minimizes sum_{i,j} || projectDistorted(R_i * P_j + t_i; K, k1, k2[, p1, p2]) - u_ij ||^2
     * using exact analytical Jacobians and SO(3) x R^3 pose retractions:
     *   R_i <- exp([dphi_i]_x) * R_i,   t_i <- t_i + dt_i.
     *
     * When [refineDistortion] is true and [initialDistortion] is zero, automatically warm-starts
     * (k1, k2) via Zhang (2000) Section 3.3 closed-form linear least squares if it lowers RMS.
     * Set [refineTangential] = true (with >= 24 total points) to also optimize (p1, p2).
     */
    fun refineLevenbergMarquardt(
        views: List<PlanarCalibrationView>,
        initialIntrinsics: CameraIntrinsics,
        initialPoses: List<SE3>,
        initialDistortion: DistortionCoeffs = DistortionCoeffs.ZERO,
        refineDistortion: Boolean = true,
        maxIterations: Int = 30,
        refineTangential: Boolean = false
    ): CalibrationLmResult {
        require(views.size == initialPoses.size && views.isNotEmpty())
        require(views.all { it.planePoints.size == it.imagePoints.size && it.planePoints.isNotEmpty() }) {
            "Each calibration view must have equal, non-empty planePoints and imagePoints"
        }

        val totalPoints = views.sumOf { it.planePoints.size }
        val useDist = refineDistortion && totalPoints >= 16
        val useTangential = useDist && refineTangential && totalPoints >= 24
        val pDim = when {
            useTangential -> 8 // [fx, fy, cx, cy, k1, k2, p1, p2]
            useDist -> 6       // [fx, fy, cx, cy, k1, k2]
            else -> 4          // [fx, fy, cx, cy]
        }
        val mViews = views.size

        var fx = initialIntrinsics.fx
        var fy = initialIntrinsics.fy
        var cx = initialIntrinsics.cx
        var cy = initialIntrinsics.cy
        val skewFixed = initialIntrinsics.skew
        var k1 = initialDistortion.k1
        var k2 = initialDistortion.k2
        var p1 = initialDistortion.p1
        var p2 = initialDistortion.p2
        val k3Fixed = initialDistortion.k3
        var poses = initialPoses.toList()

        fun curIntrinsics() = CameraIntrinsics(
            fx = fx,
            fy = fy,
            cx = cx,
            cy = cy,
            width = initialIntrinsics.width,
            height = initialIntrinsics.height,
            skew = skewFixed
        )
        fun curDist() = DistortionCoeffs(k1 = k1, k2 = k2, p1 = p1, p2 = p2, k3 = k3Fixed)

        val initialRms = computeRmsReprojectionError(views, curIntrinsics(), curDist(), poses)

        // Zhang §3.3 closed-form radial distortion warm-start when starting from zero distortion
        if (useDist && initialDistortion.isZero) {
            val zhangDist = estimateRadialDistortionClosedForm(views, curIntrinsics(), poses)
            val warmRms = computeRmsReprojectionError(views, curIntrinsics(), zhangDist, poses, rejectBehindCamera = true)
            if (warmRms.isFinite() && warmRms < initialRms) {
                k1 = zhangDist.k1
                k2 = zhangDist.k2
            }
        }

        val startRms = computeRmsReprojectionError(views, curIntrinsics(), curDist(), poses)
        var currentCost = 0.5 * startRms * startRms * totalPoints
        val rmsHistory = ArrayList<Double>(maxIterations + 2)
        rmsHistory.add(initialRms)
        if (startRms < initialRms - 1e-12) {
            rmsHistory.add(startRms)
        }

        var mu = 1e-3
        var nu = 2.0
        var itersDone = 0

        for (iter in 0 until maxIterations) {
            itersDone = iter + 1

            // Accumulate block-arrow Hessian:
            //   [ U   W_0  W_1 ... ] [ dk   ]   [ gK   ]
            //   [ W_0^T V_0  0 ... ] [ dp_0 ] = [ gP_0 ]
            val uMat = Array(pDim) { DoubleArray(pDim) }
            val gK = DoubleArray(pDim)
            val vMats = Array(mViews) { Array(6) { DoubleArray(6) } }
            val wMats = Array(mViews) { Array(pDim) { DoubleArray(6) } }
            val gPs = Array(mViews) { DoubleArray(6) }

            val jK0 = DoubleArray(pDim)
            val jK1 = DoubleArray(pDim)
            val jP0 = DoubleArray(6)
            val jP1 = DoubleArray(6)

            for (i in 0 until mViews) {
                val pose = poses[i]
                val rot = pose.rotation
                val t = pose.translation
                val ptsW = views[i].planePoints
                val ptsU = views[i].imagePoints
                val vMat = vMats[i]
                val wMat = wMats[i]
                val gP = gPs[i]

                for (j in ptsW.indices) {
                    val pw = Vec3(ptsW[j].x, ptsW[j].y, 0.0)
                    val q = rot * pw // R_i * p_w
                    val pc = q + t
                    val z = pc.z
                    if (z <= 1e-5) continue

                    val invZ = 1.0 / z
                    val x = pc.x * invZ
                    val y = pc.y * invZ
                    val r2 = x * x + y * y
                    val r4 = r2 * r2
                    val r6 = r4 * r2
                    val rad = 1.0 + k1 * r2 + k2 * r4 + k3Fixed * r6
                    val dRadDr2 = k1 + 2.0 * k2 * r2 + 3.0 * k3Fixed * r4

                    val xy = x * y
                    val xd = x * rad + 2.0 * p1 * xy + p2 * (r2 + 2.0 * x * x)
                    val yd = y * rad + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * xy
                    val uHat = fx * xd + skewFixed * yd + cx
                    val vHat = fy * yd + cy
                    val rx = uHat - ptsU[j].x
                    val ry = vHat - ptsU[j].y

                    // Intrinsics Jacobian d(u, v) / d(fx, fy, cx, cy, [k1, k2, [p1, p2]])
                    jK0[0] = xd; jK0[1] = 0.0; jK0[2] = 1.0; jK0[3] = 0.0
                    jK1[0] = 0.0; jK1[1] = yd; jK1[2] = 0.0; jK1[3] = 1.0
                    if (useDist) {
                        jK0[4] = (fx * x + skewFixed * y) * r2; jK0[5] = (fx * x + skewFixed * y) * r4
                        jK1[4] = fy * y * r2; jK1[5] = fy * y * r4
                    }
                    if (useTangential) {
                        val dxdDp1 = 2.0 * xy
                        val dydDp1 = r2 + 2.0 * y * y
                        val dxdDp2 = r2 + 2.0 * x * x
                        val dydDp2 = 2.0 * xy
                        jK0[6] = fx * dxdDp1 + skewFixed * dydDp1
                        jK1[6] = fy * dydDp1
                        jK0[7] = fx * dxdDp2 + skewFixed * dydDp2
                        jK1[7] = fy * dydDp2
                    }

                    // Distortion Jacobian d(xd, yd) / d(x, y)
                    val dd00 = rad + 2.0 * x * x * dRadDr2 + 2.0 * p1 * y + 6.0 * p2 * x
                    val dd01 = 2.0 * xy * dRadDr2 + 2.0 * p1 * x + 2.0 * p2 * y
                    val dd11 = rad + 2.0 * y * y * dRadDr2 + 6.0 * p1 * y + 2.0 * p2 * x

                    // d(u, v) / d(X, Y, Z) = K_2x2 * d(xd, yd)/d(x, y) * d(x, y)/d(X, Y, Z)
                    val duDx = fx * dd00 + skewFixed * dd01
                    val duDy = fx * dd01 + skewFixed * dd11
                    val duX = duDx * invZ
                    val duY = duDy * invZ
                    val duZ = -(duDx * x + duDy * y) * invZ

                    val dvX = fy * dd01 * invZ
                    val dvY = fy * dd11 * invZ
                    val dvZ = -fy * (dd01 * x + dd11 * y) * invZ

                    // d(pc)/d(dphi) = -[q]_x = [[0, qz, -qy], [-qz, 0, qx], [qy, -qx, 0]]
                    jP0[0] = -duY * q.z + duZ * q.y
                    jP0[1] = duX * q.z - duZ * q.x
                    jP0[2] = -duX * q.y + duY * q.x
                    jP0[3] = duX
                    jP0[4] = duY
                    jP0[5] = duZ

                    jP1[0] = -dvY * q.z + dvZ * q.y
                    jP1[1] = dvX * q.z - dvZ * q.x
                    jP1[2] = -dvX * q.y + dvY * q.x
                    jP1[3] = dvX
                    jP1[4] = dvY
                    jP1[5] = dvZ

                    // Accumulate U, gK
                    for (a in 0 until pDim) {
                        gK[a] -= jK0[a] * rx + jK1[a] * ry
                        for (b in a until pDim) {
                            uMat[a][b] += jK0[a] * jK0[b] + jK1[a] * jK1[b]
                        }
                        for (b in 0 until 6) {
                            wMat[a][b] += jK0[a] * jP0[b] + jK1[a] * jP1[b]
                        }
                    }
                    // Accumulate V_i, gP_i
                    for (a in 0 until 6) {
                        gP[a] -= jP0[a] * rx + jP1[a] * ry
                        for (b in a until 6) {
                            vMat[a][b] += jP0[a] * jP0[b] + jP1[a] * jP1[b]
                        }
                    }
                }
                for (a in 0 until 6) for (b in 0 until a) vMat[a][b] = vMat[b][a]
            }
            for (a in 0 until pDim) for (b in 0 until a) uMat[a][b] = uMat[b][a]

            // Try solving LM step with Nielsen (1999) trust-region gain ratio rho = dC_actual / dC_pred
            var accepted = false
            var stepNorm = 0.0
            for (dampTry in 0 until 8) {
                val uDamped = Array(pDim) { r ->
                    DoubleArray(pDim) { c ->
                        if (r == c) uMat[r][c] + mu * max(uMat[r][c], 1e-6) else uMat[r][c]
                    }
                }
                val sMat = Array(pDim) { r -> uDamped[r].copyOf() }
                val sRhs = gK.copyOf()

                // Schur complement elimination of each 6x6 pose block V_i
                val yMats = Array(mViews) { Array(6) { DoubleArray(pDim) } }
                val zVecs = Array(mViews) { DoubleArray(6) }
                var schurOk = true

                for (i in 0 until mViews) {
                    val vDamped = Array(6) { r ->
                        DoubleArray(6) { c ->
                            if (r == c) vMats[i][r][c] + mu * max(vMats[i][r][c], 1e-6) else vMats[i][r][c]
                        }
                    }
                    val z = LinearAlgebra.solveLinearSystem(vDamped, gPs[i], eps = 1e-14)
                    if (z == null) {
                        schurOk = false
                        break
                    }
                    zVecs[i] = z

                    // Solve V_i * Y_i = W_i^T column-by-column
                    val yCols = Array(pDim) { col ->
                        val rhsCol = DoubleArray(6) { r -> wMats[i][col][r] }
                        LinearAlgebra.solveLinearSystem(vDamped, rhsCol, eps = 1e-14)
                    }
                    if (yCols.any { it == null }) {
                        schurOk = false
                        break
                    }
                    for (r in 0 until 6) for (c in 0 until pDim) yMats[i][r][c] = yCols[c]!![r]

                    // S -= W_i * Y_i,  sRhs -= W_i * z_i
                    for (a in 0 until pDim) {
                        var wz = 0.0
                        for (k in 0 until 6) wz += wMats[i][a][k] * z[k]
                        sRhs[a] -= wz
                        for (b in 0 until pDim) {
                            var wy = 0.0
                            for (k in 0 until 6) wy += wMats[i][a][k] * yMats[i][k][b]
                            sMat[a][b] -= wy
                        }
                    }
                }

                val dk = if (schurOk) LinearAlgebra.solveLinearSystem(sMat, sRhs, eps = 1e-14) else null
                if (dk == null) {
                    mu = min(mu * nu, 1e9)
                    nu = min(nu * 2.0, 1e6)
                    continue
                }

                // Back-substitute per-view pose increments and compute exact quadratic predicted cost drop
                val candFx = fx + dk[0]
                val candFy = fy + dk[1]
                val candCx = cx + dk[2]
                val candCy = cy + dk[3]
                val candK1 = if (useDist) (k1 + dk[4]).coerceIn(-2.0, 2.0) else k1
                val candK2 = if (useDist) (k2 + dk[5]).coerceIn(-2.0, 2.0) else k2
                val candP1 = if (useTangential) (p1 + dk[6]).coerceIn(-0.5, 0.5) else p1
                val candP2 = if (useTangential) (p2 + dk[7]).coerceIn(-0.5, 0.5) else p2

                if (candFx <= 10.0 || candFy <= 10.0) {
                    mu = min(mu * nu, 1e9)
                    nu = min(nu * 2.0, 1e6)
                    continue
                }

                // Exact quadratic predicted decrease: dC_pred = 0.5 * dx^T * (mu * D * dx + g)
                var predDrop = 0.0
                for (a in 0 until pDim) {
                    predDrop += 0.5 * dk[a] * (mu * max(uMat[a][a], 1e-6) * dk[a] + gK[a])
                }

                val candPoses = ArrayList<SE3>(mViews)
                var dpSq = dk.sumOf { it * it }
                for (i in 0 until mViews) {
                    val dp = DoubleArray(6) { r ->
                        var v = zVecs[i][r]
                        for (c in 0 until pDim) v -= yMats[i][r][c] * dk[c]
                        v
                    }
                    for (r in 0 until 6) {
                        predDrop += 0.5 * dp[r] * (mu * max(vMats[i][r][r], 1e-6) * dp[r] + gPs[i][r])
                    }
                    dpSq += dp.sumOf { it * it }
                    val dPhi = Vec3(dp[0], dp[1], dp[2])
                    val dT = Vec3(dp[3], dp[4], dp[5])
                    val newR = SO3.exp(dPhi) * poses[i].rotation
                    val newT = poses[i].translation + dT
                    candPoses.add(SE3(newR, newT))
                }

                val candIntr = CameraIntrinsics(
                    fx = candFx,
                    fy = candFy,
                    cx = candCx,
                    cy = candCy,
                    width = initialIntrinsics.width,
                    height = initialIntrinsics.height,
                    skew = skewFixed
                )
                val candDist = DistortionCoeffs(k1 = candK1, k2 = candK2, p1 = candP1, p2 = candP2, k3 = k3Fixed)
                val candRms = computeRmsReprojectionError(
                    views = views,
                    intrinsics = candIntr,
                    distortion = candDist,
                    poses = candPoses,
                    rejectBehindCamera = true
                )
                val candCost = if (candRms.isFinite()) 0.5 * candRms * candRms * totalPoints else Double.POSITIVE_INFINITY
                val actualDrop = currentCost - candCost
                val rho = if (predDrop > 1e-18 && actualDrop.isFinite()) actualDrop / predDrop else -1.0

                if (actualDrop > 0.0 && rho > 0.0) {
                    fx = candFx; fy = candFy; cx = candCx; cy = candCy
                    k1 = candK1; k2 = candK2; p1 = candP1; p2 = candP2
                    poses = candPoses
                    currentCost = candCost
                    rmsHistory.add(candRms)
                    stepNorm = sqrt(dpSq)
                    // Nielsen (1999) smooth damping update
                    val t = 2.0 * rho - 1.0
                    val factor = max(1.0 / 3.0, 1.0 - t * t * t)
                    mu = max(mu * factor, 1e-9)
                    nu = 2.0
                    accepted = true
                    break
                } else {
                    mu = min(mu * nu, 1e9)
                    nu = min(nu * 2.0, 1e6)
                }
            }

            if (!accepted || stepNorm < 1e-7) break
        }

        val finalIntr = curIntrinsics()
        val finalDist = curDist()
        val finalRms = computeRmsReprojectionError(views, finalIntr, finalDist, poses)
        return CalibrationLmResult(
            intrinsics = finalIntr,
            distortion = finalDist,
            poses = poses,
            initialRmsPx = initialRms,
            finalRmsPx = finalRms,
            rmsHistory = rmsHistory,
            iterations = itersDone,
            refinedDistortion = useDist
        )
    }

    /**
     * Targetless Pure-Rotation Self-Calibration from inter-frame homographies H_i = K R_i K^-1.
     *
     * Because a camera rotating purely about its optical center satisfies
     *   H_i * omega* * H_i^T = omega*   (with det(H_i) = 1),
     * shifting to image center (cx, cy) = (W/2, H/2) and normalizing by L = max(W, H) turns the
     * conjugate-rotation constraint into 6 Frobenius-weighted linear equations per pair in s = (f/L)^2.
     */
    fun solvePureRotationFocal(
        homographies: List<Mat3>,
        imageWidth: Int,
        imageHeight: Int
    ): PureRotationCalibrationResult? {
        if (homographies.isEmpty()) return null
        val cx = imageWidth * 0.5
        val cy = imageHeight * 0.5
        val scale = max(imageWidth, imageHeight).toDouble().coerceAtLeast(1.0)

        // T maps pixels -> centered, scale-normalized coordinates
        val tNorm = Mat3(
            1.0 / scale, 0.0, -cx / scale,
            0.0, 1.0 / scale, -cy / scale,
            0.0, 0.0, 1.0
        )
        val tInv = Mat3(
            scale, 0.0, cx,
            0.0, scale, cy,
            0.0, 0.0, 1.0
        )

        var num = 0.0
        var den = 0.0
        val unitDetNormHs = ArrayList<Mat3>(homographies.size)
        val unitDetRawHs = ArrayList<Mat3>(homographies.size)

        for (hRaw in homographies) {
            val det = hRaw.det()
            if (!det.isFinite() || abs(det) < 1e-12) continue
            val detSign = if (det > 0.0) 1.0 else -1.0
            val scaleFactor = detSign / cbrt(abs(det))
            val hUnit = hRaw * scaleFactor
            if (hUnit.det() <= 0.0) continue

            val hb = tNorm * hUnit * tInv
            unitDetRawHs.add(hUnit)
            unitDetNormHs.add(hb)

            // 6 linear equations a_k * s + b_k = 0 in s = (f / scale)^2 from hb * diag(s, s, 1) * hb^T = diag(s, s, 1).
            // Weight the 3 symmetric off-diagonal entries by sqrt(2) (w = 2 in squared residual) to match exact Frobenius norm.
            val diagEqs = arrayOf(
                // (0,0)
                (hb.m00 * hb.m00 + hb.m01 * hb.m01 - 1.0) to (hb.m02 * hb.m02),
                // (1,1)
                (hb.m10 * hb.m10 + hb.m11 * hb.m11 - 1.0) to (hb.m12 * hb.m12),
                // (2,2)
                (hb.m20 * hb.m20 + hb.m21 * hb.m21) to (hb.m22 * hb.m22 - 1.0)
            )
            val offDiagEqs = arrayOf(
                // (0,1)
                (hb.m00 * hb.m10 + hb.m01 * hb.m11) to (hb.m02 * hb.m12),
                // (0,2)
                (hb.m00 * hb.m20 + hb.m01 * hb.m21) to (hb.m02 * hb.m22),
                // (1,2)
                (hb.m10 * hb.m20 + hb.m11 * hb.m21) to (hb.m12 * hb.m22)
            )
            for ((a, b) in diagEqs) {
                num += -a * b
                den += a * a
            }
            for ((a, b) in offDiagEqs) {
                num += -2.0 * a * b
                den += 2.0 * a * a
            }
        }

        if (unitDetNormHs.isEmpty() || den < 1e-12) return null
        val sNormSq = num / den
        if (!sNormSq.isFinite() || sNormSq <= 1e-4) return null

        val fNorm = sqrt(sNormSq)
        val fPx = fNorm * scale
        val intr = CameraIntrinsics(fPx, fPx, cx, cy, imageWidth, imageHeight)

        // Recover SO(3) camera rotation R_i = closestSO3(K^-1 * H_i * K) and algebraic residual
        val kMat = intr.kMatrix()
        val kInv = intr.kInverse()
        val omegaStarNorm = Mat3(sNormSq, 0.0, 0.0, 0.0, sNormSq, 0.0, 0.0, 0.0, 1.0)
        val rotations = ArrayList<SO3>(unitDetRawHs.size)
        val anglesDeg = ArrayList<Double>(unitDetRawHs.size)
        var resSum = 0.0

        for (i in unitDetRawHs.indices) {
            val rApprox = kInv * unitDetRawHs[i] * kMat
            val rExact = LinearAlgebra.closestRotationSO3(rApprox)
            rotations.add(rExact)
            anglesDeg.add(rExact.log().norm() * 180.0 / PI)

            val hb = unitDetNormHs[i]
            val diff = hb * omegaStarNorm * hb.transpose() - omegaStarNorm
            resSum += sqrt(diff.frobeniusNormSq()) / sqrt(omegaStarNorm.frobeniusNormSq())
        }

        return PureRotationCalibrationResult(
            intrinsics = intr,
            focalLengthPx = fPx,
            rotations = rotations,
            rotationAnglesDeg = anglesDeg,
            meanAlgebraicResidual = resSum / unitDetRawHs.size,
            pairCount = unitDetRawHs.size
        )
    }

    /** Computes root-mean-square reprojection error (in pixels) across all views and points. */
    fun computeRmsReprojectionError(
        views: List<PlanarCalibrationView>,
        intrinsics: CameraIntrinsics,
        distortion: DistortionCoeffs,
        poses: List<SE3>,
        rejectBehindCamera: Boolean = false
    ): Double {
        var sqSum = 0.0
        var count = 0
        for (i in views.indices) {
            val pose = poses[i]
            val ptsW = views[i].planePoints
            val ptsU = views[i].imagePoints
            for (j in ptsW.indices) {
                val pCam = pose * Vec3(ptsW[j].x, ptsW[j].y, 0.0)
                if (pCam.z <= 1e-5) {
                    if (rejectBehindCamera) return Double.POSITIVE_INFINITY
                    continue
                }
                val proj = intrinsics.projectDistorted(pCam, distortion)
                if (proj != null) {
                    sqSum += (proj - ptsU[j]).normSq()
                    count++
                } else if (rejectBehindCamera) {
                    return Double.POSITIVE_INFINITY
                }
            }
        }
        return if (count > 0) sqrt(sqSum / count) else Double.NaN
    }

    /** Convenience helper to build a synthetic tilted planar view (for Sandbox & unit tests). */
    fun buildSyntheticView(
        planePoints: List<Vec2>,
        intrinsics: CameraIntrinsics,
        distortion: DistortionCoeffs,
        yawDeg: Double,
        pitchDeg: Double,
        rollDeg: Double,
        translation: Vec3,
        noiseStdPx: Double = 0.0,
        random: java.util.Random = java.util.Random(42L)
    ): Pair<PlanarCalibrationView, SE3>? {
        val rYaw = SO3.exp(Vec3(0.0, yawDeg * PI / 180.0, 0.0))
        val rPitch = SO3.exp(Vec3(pitchDeg * PI / 180.0, 0.0, 0.0))
        val rRoll = SO3.exp(Vec3(0.0, 0.0, rollDeg * PI / 180.0))
        val pose = SE3(rRoll * rPitch * rYaw, translation)

        val imgPts = ArrayList<Vec2>(planePoints.size)
        for (p in planePoints) {
            val uv = intrinsics.projectWorld(Vec3(p.x, p.y, 0.0), pose, distortion) ?: return null
            val nx = if (noiseStdPx > 0.0) random.nextGaussian() * noiseStdPx else 0.0
            val ny = if (noiseStdPx > 0.0) random.nextGaussian() * noiseStdPx else 0.0
            imgPts.add(Vec2(uv.x + nx, uv.y + ny))
        }
        return PlanarCalibrationView(planePoints, imgPts) to pose
    }
}
