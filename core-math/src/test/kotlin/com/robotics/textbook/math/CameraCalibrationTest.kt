package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.sin
import kotlin.math.sqrt

class CameraCalibrationTest {

    private val trueK = CameraIntrinsics(
        fx = 680.0,
        fy = 685.0,
        cx = 312.0,
        cy = 395.0,
        width = 600,
        height = 800
    )

    @Test
    fun zhangClosedFormRecoversExactIntrinsicsFromFourTiltedViews() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 6, rows = 4, squareSize = 1.0)
        val posesCfg = listOf(
            listOf(28.0, 12.0, 5.0, 0.0, 0.0, 9.0),
            listOf(-26.0, 18.0, -8.0, 0.4, -0.3, 9.5),
            listOf(14.0, -28.0, 15.0, -0.3, 0.4, 8.8),
            listOf(-18.0, -22.0, -14.0, 0.2, 0.2, 10.2)
        )
        val views = posesCfg.map { p ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = DistortionCoeffs.ZERO,
                yawDeg = p[0], pitchDeg = p[1], rollDeg = p[2],
                translation = Vec3(p[3], p[4], p[5])
            )!!.first
        }

        val res = CameraCalibration.solveZhangClosedForm(views, trueK.width, trueK.height, zeroSkew = false)
        assertNotNull(res)
        res!!
        assertFalse("Well-varied tilted views should not be degenerate", res.isDegenerate)
        assertTrue(
            "Well-conditioned IAC condition number must lie in [1, 250) (got ${res.iacConditionNumber})",
            res.iacConditionNumber >= 1.0 && res.iacConditionNumber < 250.0
        )
        assertTrue(
            "Eigenvalues must be ordered smallest <= secondSmallest (${res.smallestEigenvalue} vs ${res.secondSmallestEigenvalue})",
            res.smallestEigenvalue <= res.secondSmallestEigenvalue
        )
        assertEquals(trueK.fx, res.intrinsics.fx, 1e-2)
        assertEquals(trueK.fy, res.intrinsics.fy, 1e-2)
        assertEquals(trueK.cx, res.intrinsics.cx, 1e-2)
        assertEquals(trueK.cy, res.intrinsics.cy, 1e-2)
        assertEquals(0.0, res.skew, 1e-2)
        assertTrue("RMS reprojection error should be near zero", res.rmsReprojectionPx < 1e-3)
    }

    @Test
    fun zhangDetectsDegenerateParallelPlaneMotion() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 6, rows = 4, squareSize = 1.0)
        // Pure translations with identical orientation (20 deg yaw, 10 deg pitch) -> degenerate!
        val views = listOf(
            Vec3(-0.8, -0.5, 9.0),
            Vec3(0.7, -0.4, 10.0),
            Vec3(0.1, 0.6, 8.5),
            Vec3(-0.3, 0.2, 11.0)
        ).map { t ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = DistortionCoeffs.ZERO,
                yawDeg = 20.0, pitchDeg = 10.0, rollDeg = 0.0,
                translation = t
            )!!.first
        }

        val res = CameraCalibration.solveZhangClosedForm(views, trueK.width, trueK.height, zeroSkew = true)
        if (res != null) {
            assertTrue(
                "Parallel views must flag degenerate / ill-conditioned V matrix (cond=${res.iacConditionNumber})",
                res.isDegenerate && res.iacConditionNumber > 250.0
            )
        }
    }

    @Test
    fun zhangFlagsNearParallelViewsAsDegenerateWithTrueConditionNumber() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 6, rows = 4, squareSize = 1.0)
        // Nearly parallel orientations (0.08 deg tilt perturbation) keep exact noiseless nullspace
        // so closed-form K stays valid, while second-smallest singular value collapses -> cond >> 250.
        val nearParallelPoses = listOf(
            listOf(20.00, 10.00, 0.00, -0.8, -0.5, 9.0),
            listOf(20.08, 9.94, 0.05, 0.7, -0.4, 10.0),
            listOf(19.93, 10.07, -0.04, 0.1, 0.6, 8.5),
            listOf(20.04, 10.03, 0.06, -0.3, 0.2, 11.0)
        )
        val views = nearParallelPoses.map { p ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = DistortionCoeffs.ZERO,
                yawDeg = p[0], pitchDeg = p[1], rollDeg = p[2],
                translation = Vec3(p[3], p[4], p[5])
            )!!.first
        }

        val res = CameraCalibration.solveZhangClosedForm(views, trueK.width, trueK.height, zeroSkew = true)
        assertNotNull("Noiseless near-parallel views should still produce a result to inspect conditioning", res)
        res!!
        assertTrue("Near-parallel views must be flagged degenerate (cond=${res.iacConditionNumber})", res.isDegenerate)
        assertTrue("Near-parallel IAC condition number must exceed 250 (got ${res.iacConditionNumber})", res.iacConditionNumber > 250.0)
        assertTrue(
            "smallestEigenvalue (${res.smallestEigenvalue}) must be <= secondSmallestEigenvalue (${res.secondSmallestEigenvalue})",
            res.smallestEigenvalue <= res.secondSmallestEigenvalue
        )
    }

    @Test
    fun zhangJointNormalizationResistsFrontoParallelNoiseAmplification() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 7, rows = 5, squareSize = 1.0)
        val rng = java.util.Random(777L)
        // Include a strictly fronto-parallel view (0, 0, 0) where v_12 vanishes identically
        // alongside 3 well-tilted views with 0.25 px corner noise
        val posesCfg = listOf(
            listOf(0.0, 0.0, 0.0, 0.0, 0.0, 9.0),
            listOf(28.0, 14.0, 6.0, 0.3, -0.2, 9.2),
            listOf(-26.0, 20.0, -10.0, -0.3, 0.4, 8.8),
            listOf(16.0, -28.0, 14.0, 0.2, 0.3, 9.5)
        )
        val views = posesCfg.map { p ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = DistortionCoeffs.ZERO,
                yawDeg = p[0], pitchDeg = p[1], rollDeg = p[2],
                translation = Vec3(p[3], p[4], p[5]),
                noiseStdPx = 0.25,
                random = rng
            )!!.first
        }

        val res = CameraCalibration.solveZhangClosedForm(views, trueK.width, trueK.height, zeroSkew = true)
        assertNotNull("Jointly normalized Zhang IAC must succeed with noisy fronto-parallel view", res)
        res!!
        assertFalse("Views should remain well-conditioned", res.isDegenerate)
        assertEquals(trueK.fx, res.intrinsics.fx, 25.0)
        assertEquals(trueK.fy, res.intrinsics.fy, 25.0)
        assertEquals(trueK.cx, res.intrinsics.cx, 25.0)
        assertEquals(trueK.cy, res.intrinsics.cy, 25.0)

        // Strict behind-camera check must return +Infinity when any board point has Z_c <= 0
        val behindPoses = res.poses.mapIndexed { idx, pose ->
            if (idx == 0) SE3(pose.rotation, Vec3(0.0, 0.0, -2.0)) else pose
        }
        val strictRms = CameraCalibration.computeRmsReprojectionError(
            views = views,
            intrinsics = res.intrinsics,
            distortion = DistortionCoeffs.ZERO,
            poses = behindPoses,
            rejectBehindCamera = true
        )
        assertTrue("Behind-camera pose must produce +Infinity in strict RMS mode", strictRms.isInfinite())
    }

    @Test
    fun schurLevenbergMarquardtRecoversDistortionAndIntrinsicsUnderNoise() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 7, rows = 5, squareSize = 1.0)
        val trueDist = DistortionCoeffs(k1 = -0.22, k2 = 0.07)
        val rng = java.util.Random(2026L)

        val posesCfg = listOf(
            listOf(30.0, 14.0, 6.0, 0.0, 0.0, 8.5),
            listOf(-28.0, 20.0, -10.0, 0.5, -0.4, 9.0),
            listOf(16.0, -30.0, 14.0, -0.4, 0.5, 8.2),
            listOf(-20.0, -24.0, -16.0, 0.3, 0.3, 9.4),
            listOf(22.0, 26.0, -8.0, -0.5, -0.3, 8.8),
            listOf(-12.0, 32.0, 18.0, 0.2, -0.5, 9.2)
        )
        val views = posesCfg.map { p ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = trueDist,
                yawDeg = p[0], pitchDeg = p[1], rollDeg = p[2],
                translation = Vec3(p[3], p[4], p[5]),
                noiseStdPx = 0.15,
                random = rng
            )!!.first
        }

        val closedForm = CameraCalibration.solveZhangClosedForm(views, trueK.width, trueK.height, zeroSkew = true)
        assertNotNull(closedForm)
        closedForm!!

        val lm = CameraCalibration.refineLevenbergMarquardt(
            views = views,
            initialIntrinsics = closedForm.intrinsics,
            initialPoses = closedForm.poses,
            refineDistortion = true,
            maxIterations = 35
        )

        assertTrue("LM must sharply reduce RMS (${lm.initialRmsPx} -> ${lm.finalRmsPx})", lm.finalRmsPx < lm.initialRmsPx * 0.25)
        assertTrue("Final RMS should match ~0.15 px noise floor (got ${lm.finalRmsPx})", lm.finalRmsPx < 0.35)
        assertEquals(trueK.fx, lm.intrinsics.fx, 3.0)
        assertEquals(trueK.fy, lm.intrinsics.fy, 3.0)
        assertEquals(trueK.cx, lm.intrinsics.cx, 3.0)
        assertEquals(trueK.cy, lm.intrinsics.cy, 3.0)
        assertEquals(trueDist.k1, lm.distortion.k1, 0.015)
        assertEquals(trueDist.k2, lm.distortion.k2, 0.04)
    }

    @Test
    fun pureRotationSelfCalibrationRecoversFocalLengthAndAngles() {
        val kCentered = CameraIntrinsics(fx = 720.0, fy = 720.0, cx = 300.0, cy = 400.0, width = 600, height = 800)
        val kMat = kCentered.kMatrix()
        val kInv = kCentered.kInverse()

        val rots = listOf(
            SO3.exp(Vec3(0.04, 0.28, -0.02)),   // ~16 deg yaw
            SO3.exp(Vec3(-0.22, -0.10, 0.05)),  // ~14 deg pitch+yaw
            SO3.exp(Vec3(0.15, -0.25, 0.03))
        )
        // Build scaled homographies H_i = s_i * K * R_i * K^-1
        val hs = rots.mapIndexed { idx, r -> (kMat * r.matrix * kInv) * (1.7 + idx * 0.4) }

        val res = CameraCalibration.solvePureRotationFocal(hs, 600, 800)
        assertNotNull(res)
        res!!
        assertEquals(720.0, res.focalLengthPx, 1e-4)
        assertTrue("Algebraic residual should be near zero", res.meanAlgebraicResidual < 1e-8)
        for (i in rots.indices) {
            val expectedDeg = rots[i].log().norm() * 180.0 / PI
            assertEquals(expectedDeg, res.rotationAnglesDeg[i], 1e-3)
        }
    }

    @Test
    fun guidedCheckerboardRefinerSnapsSubPixelCornersOnSyntheticBoard() {
        val w = 240
        val h = 240
        val k = CameraIntrinsics(fx = 260.0, fy = 260.0, cx = 120.0, cy = 120.0, width = w, height = h)
        val pose = SE3(
            SO3.exp(Vec3(0.18, -0.22, 0.06)),
            Vec3(0.0, 0.0, 7.5)
        )
        // Homography from plane (X, Y) -> pixel (u, v)
        val r = pose.rotation.matrix
        val hPlaneToImg = k.kMatrix() * Mat3.fromColumns(r.col0(), r.col1(), pose.translation)
        val hImgToPlane = LinearAlgebra.invert3x3(hPlaneToImg)!!

        // Render an antialiased 7x5 checkerboard (6x4 inner corners, squares of size 1.0)
        val data = FloatArray(w * h)
        for (y in 0 until h) {
            for (x in 0 until w) {
                var sum = 0.0
                // 2x2 supersampling for realistic smooth edges
                for (sy in 0..1) {
                    for (sx in 0..1) {
                        val p = HomographySolver.apply(hImgToPlane, Vec2(x + sx * 0.5 - 0.25, y + sy * 0.5 - 0.25))
                        if (p != null && abs(p.x) <= 3.5 && abs(p.y) <= 2.5) {
                            val cx = floor(p.x + 3.5).toInt()
                            val cy = floor(p.y + 2.5).toInt()
                            sum += if ((cx + cy) % 2 == 0) 0.92 else 0.08
                        } else {
                            sum += 0.5
                        }
                    }
                }
                data[y * w + x] = (sum * 0.25).toFloat()
            }
        }
        val gray = GrayImage(w, h, data)

        val cols = 6
        val rows = 4
        val trueGrid = CameraCalibration.generateCheckerboardPlane(cols, rows, 1.0)
        val truePx = trueGrid.map { HomographySolver.apply(hPlaneToImg, it)!! }

        // Perturb the 4 outer corners by ~2.5 px (simulating human finger drag!)
        val noisyOuter = listOf(
            truePx[0] + Vec2(2.2, -1.8),
            truePx[cols - 1] + Vec2(-2.0, 1.9),
            truePx[cols * rows - 1] + Vec2(1.7, 2.1),
            truePx[(rows - 1) * cols] + Vec2(-2.1, -1.6)
        )

        val snapped = ImageFeatures.refineCheckerboardCorners(gray, noisyOuter, cols, rows, searchRadius = 7)
        assertNotNull(snapped)
        snapped!!
        assertEquals(cols * rows, snapped.size)

        var errSq = 0.0
        for (i in truePx.indices) {
            errSq += (snapped[i].refinedPx - truePx[i]).normSq()
        }
        val rms = sqrt(errSq / truePx.size)
        assertTrue("Sub-pixel refiner should snap within 0.45 px RMS (got $rms)", rms < 0.45)
    }

    @Test
    fun endToEndFeatureMatchingRansacAndPureRotationCalibration() {
        val w = 220
        val h = 220
        val trueF = 240.0
        val k = CameraIntrinsics(fx = trueF, fy = trueF, cx = w * 0.5, cy = h * 0.5, width = w, height = h)
        val rot = SO3.exp(Vec3(0.05, 0.18, -0.02)) // ~10.7 deg pure rotation
        val hTrue = k.kMatrix() * rot.matrix * k.kInverse()
        val hInv = LinearAlgebra.invert3x3(hTrue)!!

        // Deterministic rich multi-frequency textured scene
        fun sceneIntensity(x: Double, y: Double): Float {
            val v = 0.5 +
                0.22 * sin(x * 0.17 + 0.3) * cos(y * 0.19 - 0.5) +
                0.16 * sin((x + y) * 0.29) * sin((x - y) * 0.23) +
                0.12 * cos(x * 0.41) * sin(y * 0.37)
            return v.coerceIn(0.0, 1.0).toFloat()
        }

        val dataA = FloatArray(w * h)
        val dataB = FloatArray(w * h)
        for (y in 0 until h) {
            for (x in 0 until w) {
                dataA[y * w + x] = sceneIntensity(x.toDouble(), y.toDouble())
                val src = HomographySolver.apply(hInv, Vec2(x.toDouble(), y.toDouble()))
                dataB[y * w + x] = if (src != null) sceneIntensity(src.x, src.y) else 0.5f
            }
        }
        val imgA = GrayImage(w, h, dataA)
        val imgB = GrayImage(w, h, dataB)

        val ptsA = ImageFeatures.detectShiTomasiCorners(imgA, maxCorners = 160, minDistance = 9)
        val ptsB = ImageFeatures.detectShiTomasiCorners(imgB, maxCorners = 160, minDistance = 9)
        assertTrue("Should detect plenty of Shi-Tomasi corners (${ptsA.size}, ${ptsB.size})", ptsA.size >= 40 && ptsB.size >= 40)

        val matches = ImageFeatures.matchFeaturesZncc(imgA, ptsA, imgB, ptsB, maxDispPx = 80.0)
        assertTrue("Should match enough ZNCC correspondences (${matches.size})", matches.size >= 20)

        val ransac = ImageFeatures.estimateHomographyRansac(matches, inlierThreshPx = 2.0)
        assertNotNull(ransac)
        ransac!!
        assertTrue("High inlier consensus expected (${ransac.inliers.size}/${ransac.totalMatches})", ransac.inliers.size >= 15)

        val calib = CameraCalibration.solvePureRotationFocal(listOf(ransac.homography), w, h)
        assertNotNull(calib)
        calib!!
        assertEquals(trueF, calib.focalLengthPx, trueF * 0.06) // within 6% from a single synthetic rotated frame!
    }

    @Test
    fun zhangTwoViewsZeroSkewAndNonZeroSkewPreservationWork() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 6, rows = 4, squareSize = 1.0)
        val twoPoses = listOf(
            listOf(30.0, 14.0, 5.0, 0.0, 0.0, 9.0),
            listOf(-24.0, -26.0, -12.0, 0.3, -0.2, 9.4)
        )
        val twoViews = twoPoses.map { p ->
            CameraCalibration.buildSyntheticView(
                board, trueK, DistortionCoeffs.ZERO, p[0], p[1], p[2], Vec3(p[3], p[4], p[5])
            )!!.first
        }
        val res2 = CameraCalibration.solveZhangClosedForm(twoViews, trueK.width, trueK.height, zeroSkew = true)
        assertNotNull("Zhang zeroSkew=true must support 2 non-coplanar views", res2)
        assertEquals(trueK.fx, res2!!.intrinsics.fx, 1e-1)
        assertEquals(trueK.fy, res2.intrinsics.fy, 1e-1)

        // Non-zero skew K with zeroSkew=false must preserve skew in intrinsics, poses & RMS
        val skewK = trueK.copy(skew = 22.0)
        val fourPoses = listOf(
            listOf(28.0, 12.0, 5.0, 0.0, 0.0, 9.0),
            listOf(-26.0, 18.0, -8.0, 0.4, -0.3, 9.5),
            listOf(14.0, -28.0, 15.0, -0.3, 0.4, 8.8),
            listOf(-18.0, -22.0, -14.0, 0.2, 0.2, 10.2)
        )
        val skewViews = fourPoses.map { p ->
            CameraCalibration.buildSyntheticView(
                board, skewK, DistortionCoeffs.ZERO, p[0], p[1], p[2], Vec3(p[3], p[4], p[5])
            )!!.first
        }
        val resSkew = CameraCalibration.solveZhangClosedForm(skewViews, skewK.width, skewK.height, zeroSkew = false)!!
        assertEquals(22.0, resSkew.skew, 1e-1)
        assertEquals(22.0, resSkew.intrinsics.skew, 1e-1)
        assertTrue("Skew-preserved closed-form RMS must be near zero (got ${resSkew.rmsReprojectionPx})", resSkew.rmsReprojectionPx < 1e-2)
    }

    @Test
    fun lmPreservesFixedHigherOrderDistortionAndMatchesFiniteDifferenceJacobians() {
        val board = CameraCalibration.generateCheckerboardPlane(cols = 6, rows = 4, squareSize = 1.0)
        val fullDist = DistortionCoeffs(k1 = -0.18, k2 = 0.05, p1 = 0.002, p2 = -0.0015, k3 = -0.01)
        val posesCfg = listOf(
            listOf(28.0, 12.0, 5.0, 0.0, 0.0, 8.8),
            listOf(-26.0, 20.0, -10.0, 0.4, -0.3, 9.2),
            listOf(16.0, -28.0, 14.0, -0.3, 0.4, 8.5),
            listOf(-20.0, -22.0, -14.0, 0.2, 0.2, 9.4)
        )
        val viewsAndPoses = posesCfg.map { p ->
            CameraCalibration.buildSyntheticView(board, trueK, fullDist, p[0], p[1], p[2], Vec3(p[3], p[4], p[5]))!!
        }
        val views = viewsAndPoses.map { it.first }
        val initPoses = viewsAndPoses.map { it.second }
        val perturbedK = trueK.copy(fx = trueK.fx + 12.0, fy = trueK.fy - 10.0, cx = trueK.cx + 5.0, cy = trueK.cy - 4.0)
        val initDist = fullDist.copy(k1 = -0.10, k2 = 0.01)

        val lm = CameraCalibration.refineLevenbergMarquardt(
            views = views,
            initialIntrinsics = perturbedK,
            initialPoses = initPoses,
            initialDistortion = initDist,
            refineDistortion = true
        )
        assertEquals("LM must preserve p1", fullDist.p1, lm.distortion.p1, 1e-12)
        assertEquals("LM must preserve p2", fullDist.p2, lm.distortion.p2, 1e-12)
        assertEquals("LM must preserve k3", fullDist.k3, lm.distortion.k3, 1e-12)
        assertTrue("LM RMS should converge near zero (got ${lm.finalRmsPx})", lm.finalRmsPx < 1e-3)

        // Finite-difference verification of analytical jK (fx, fy, cx, cy, k1, k2) and jP (dPhi, dT)
        val k = trueK.copy(skew = 6.0)
        val pose = initPoses[0]
        val pw = Vec3(1.5, -1.0, 0.0)
        val q = pose.rotation * pw
        val pc = q + pose.translation
        val invZ = 1.0 / pc.z
        val x = pc.x * invZ; val y = pc.y * invZ
        val r2 = x * x + y * y; val r4 = r2 * r2; val r6 = r4 * r2
        val rad = 1.0 + fullDist.k1 * r2 + fullDist.k2 * r4 + fullDist.k3 * r6
        val dRadDr2 = fullDist.k1 + 2.0 * fullDist.k2 * r2 + 3.0 * fullDist.k3 * r4
        val xy = x * y
        val xd = x * rad + 2.0 * fullDist.p1 * xy + fullDist.p2 * (r2 + 2.0 * x * x)
        val yd = y * rad + fullDist.p1 * (r2 + 2.0 * y * y) + 2.0 * fullDist.p2 * xy

        val jK0 = doubleArrayOf(xd, 0.0, 1.0, 0.0, (k.fx * x + k.skew * y) * r2, (k.fx * x + k.skew * y) * r4)
        val jK1 = doubleArrayOf(0.0, yd, 0.0, 1.0, k.fy * y * r2, k.fy * y * r4)
        val eps = 1e-6
        fun projK(idx: Int, delta: Double): Vec2 {
            val kk = when (idx) {
                0 -> k.copy(fx = k.fx + delta)
                1 -> k.copy(fy = k.fy + delta)
                2 -> k.copy(cx = k.cx + delta)
                3 -> k.copy(cy = k.cy + delta)
                else -> k
            }
            val dd = when (idx) {
                4 -> fullDist.copy(k1 = fullDist.k1 + delta)
                5 -> fullDist.copy(k2 = fullDist.k2 + delta)
                else -> fullDist
            }
            return kk.projectWorld(pw, pose, dd)!!
        }
        for (idx in 0 until 6) {
            val fd = (projK(idx, eps) - projK(idx, -eps)) / (2.0 * eps)
            assertEquals("jK0[$idx] mismatch", fd.x, jK0[idx], 1e-4)
            assertEquals("jK1[$idx] mismatch", fd.y, jK1[idx], 1e-4)
        }

        val dd00 = rad + 2.0 * x * x * dRadDr2 + 2.0 * fullDist.p1 * y + 6.0 * fullDist.p2 * x
        val dd01 = 2.0 * xy * dRadDr2 + 2.0 * fullDist.p1 * x + 2.0 * fullDist.p2 * y
        val dd11 = rad + 2.0 * y * y * dRadDr2 + 6.0 * fullDist.p1 * y + 2.0 * fullDist.p2 * x
        val duDx = k.fx * dd00 + k.skew * dd01; val duDy = k.fx * dd01 + k.skew * dd11
        val duX = duDx * invZ; val duY = duDy * invZ; val duZ = -(duDx * x + duDy * y) * invZ
        val dvX = k.fy * dd01 * invZ; val dvY = k.fy * dd11 * invZ; val dvZ = -k.fy * (dd01 * x + dd11 * y) * invZ
        val jP0 = doubleArrayOf(-duY * q.z + duZ * q.y, duX * q.z - duZ * q.x, -duX * q.y + duY * q.x, duX, duY, duZ)
        val jP1 = doubleArrayOf(-dvY * q.z + dvZ * q.y, dvX * q.z - dvZ * q.x, -dvX * q.y + dvY * q.x, dvX, dvY, dvZ)
        fun projP(idx: Int, delta: Double): Vec2 {
            val dPhi = Vec3(if (idx == 0) delta else 0.0, if (idx == 1) delta else 0.0, if (idx == 2) delta else 0.0)
            val dT = Vec3(if (idx == 3) delta else 0.0, if (idx == 4) delta else 0.0, if (idx == 5) delta else 0.0)
            val p2 = SE3(SO3.exp(dPhi) * pose.rotation, pose.translation + dT)
            return k.projectWorld(pw, p2, fullDist)!!
        }
        for (idx in 0 until 6) {
            val fd = (projP(idx, eps) - projP(idx, -eps)) / (2.0 * eps)
            assertEquals("jP0[$idx] mismatch", fd.x, jP0[idx], 1e-4)
            assertEquals("jP1[$idx] mismatch", fd.y, jP1[idx], 1e-4)
        }
    }

    @Test
    fun pureRollSelfCalibrationReturnsNullDueToDegeneracy() {
        val kCentered = CameraIntrinsics(fx = 720.0, fy = 720.0, cx = 300.0, cy = 400.0, width = 600, height = 800)
        val kMat = kCentered.kMatrix()
        val kInv = kCentered.kInverse()
        // Pure Z-axis roll commutes with diag(s, s, 1), providing zero constraint on focal length f
        val rollHs = listOf(0.2, -0.35, 0.5).map { roll ->
            kMat * SO3.exp(Vec3(0.0, 0.0, roll)).matrix * kInv
        }
        org.junit.Assert.assertNull(
            "Pure-roll homographies must return null due to unobservable focal length",
            CameraCalibration.solvePureRotationFocal(rollHs, 600, 800)
        )
    }

    @Test
    fun zhangClosedFormRadialInitAndTangentialLmRecoverFullDistortion() {
        val board = CameraCalibration.generateCheckerboardPlane(7, 5, 1.0)
        val trueK = CameraIntrinsics(fx = 760.0, fy = 755.0, cx = 315.0, cy = 245.0, width = 640, height = 480)
        val trueDist = DistortionCoeffs(k1 = -0.22, k2 = 0.06, p1 = 0.0045, p2 = -0.0038)

        val cfgs = listOf(
            listOf(28.0, 14.0, 6.0, 0.0, 0.0, 10.8),
            listOf(-26.0, 22.0, -9.0, 0.5, -0.4, 11.4),
            listOf(18.0, -28.0, 14.0, -0.4, 0.5, 10.6),
            listOf(-22.0, -20.0, -12.0, 0.3, 0.3, 11.8),
            listOf(12.0, 30.0, -10.0, -0.3, -0.3, 11.0),
            listOf(-15.0, 26.0, 18.0, 0.2, -0.2, 11.2)
        )
        val synthetic = cfgs.map { c ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = trueDist,
                yawDeg = c[0], pitchDeg = c[1], rollDeg = c[2],
                translation = Vec3(c[3], c[4], c[5]),
                noiseStdPx = 0.0
            )!!
        }
        val views = synthetic.map { it.first }
        val truePoses = synthetic.map { it.second }

        // Zhang §3.3 closed-form radial distortion estimator is exact when p1 = p2 = 0
        val pureRadialDist = DistortionCoeffs(k1 = trueDist.k1, k2 = trueDist.k2)
        val pureRadialViews = cfgs.map { c ->
            CameraCalibration.buildSyntheticView(
                planePoints = board,
                intrinsics = trueK,
                distortion = pureRadialDist,
                yawDeg = c[0], pitchDeg = c[1], rollDeg = c[2],
                translation = Vec3(c[3], c[4], c[5]),
                noiseStdPx = 0.0
            )!!.first
        }
        val estPureRad = CameraCalibration.estimateRadialDistortionClosedForm(pureRadialViews, trueK, truePoses)
        assertEquals(pureRadialDist.k1, estPureRad.k1, 1e-10)
        assertEquals(pureRadialDist.k2, estPureRad.k2, 1e-10)

        // Even with unmodeled tangential distortion present, Zhang §3.3 warm-start strictly reduces initial RMS
        val estRadWarm = CameraCalibration.estimateRadialDistortionClosedForm(views, trueK, truePoses)
        val rmsZero = CameraCalibration.computeRmsReprojectionError(views, trueK, DistortionCoeffs.ZERO, truePoses)
        val rmsWarm = CameraCalibration.computeRmsReprojectionError(views, trueK, estRadWarm, truePoses)
        assertTrue("Closed-form radial warm-start must reduce RMS ($rmsWarm < $rmsZero)", rmsWarm < rmsZero * 0.25)

        // Full Zhang + Nielsen-LM with tangential refinement recovers (K, k1, k2, p1, p2) cleanly
        val zhang = CameraCalibration.solveZhangClosedForm(views, 640, 480, zeroSkew = true)!!
        val lm = CameraCalibration.refineLevenbergMarquardt(
            views = views,
            initialIntrinsics = zhang.intrinsics,
            initialPoses = zhang.poses,
            refineDistortion = true,
            refineTangential = true,
            maxIterations = 40
        )
        assertTrue("Tangential LM RMS must converge near zero (got ${lm.finalRmsPx})", lm.finalRmsPx < 1e-3)
        assertEquals(trueK.fx, lm.intrinsics.fx, 0.1)
        assertEquals(trueK.fy, lm.intrinsics.fy, 0.1)
        assertEquals(trueDist.k1, lm.distortion.k1, 1e-3)
        assertEquals(trueDist.k2, lm.distortion.k2, 2e-3)
        assertEquals(trueDist.p1, lm.distortion.p1, 5e-4)
        assertEquals(trueDist.p2, lm.distortion.p2, 5e-4)
    }

    @Test
    fun quadOrientationFilterRejectsBowtieAndReflection() {
        val square = listOf(Vec2(0.0, 0.0), Vec2(10.0, 0.0), Vec2(10.0, 10.0), Vec2(0.0, 10.0))
        val perspective = listOf(Vec2(1.0, 1.0), Vec2(9.0, 2.0), Vec2(11.0, 9.5), Vec2(-0.5, 10.5))
        val bowtie = listOf(Vec2(0.0, 0.0), Vec2(10.0, 0.0), Vec2(0.0, 10.0), Vec2(10.0, 10.0))
        val reflected = listOf(Vec2(10.0, 0.0), Vec2(0.0, 0.0), Vec2(0.0, 10.0), Vec2(10.0, 10.0))

        assertTrue(ImageFeatures.preservesQuadOrientation(square, perspective))
        org.junit.Assert.assertFalse(ImageFeatures.preservesQuadOrientation(square, bowtie))
        org.junit.Assert.assertFalse(ImageFeatures.preservesQuadOrientation(square, reflected))
    }
}
