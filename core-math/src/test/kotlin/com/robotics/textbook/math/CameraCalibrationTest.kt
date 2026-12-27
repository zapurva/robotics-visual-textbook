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
}
