package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.sqrt

class EpipolarGeometryTest {

    private val testK = CameraIntrinsics(
        fx = 520.0,
        fy = 520.0,
        cx = 240.0,
        cy = 180.0,
        width = 480,
        height = 360
    )

    @Test
    fun normalizedEightPointBeatsRawConditioningAndRecoversExactPoseAnd3DPoints() {
        val scene = EpipolarGeometry.generateMultiDepthScene()
        val trueRot = SO3.exp(Vec3(0.05, -0.22, 0.03))
        val trueTrans = Vec3(-0.75, 0.08, 0.22)
        val truePose21 = SE3(trueRot, trueTrans)

        val pairs = scene.mapNotNull { pw ->
            val u1 = testK.projectIdeal(pw) ?: return@mapNotNull null
            val u2 = testK.projectWorld(pw, truePose21) ?: return@mapNotNull null
            Triple(pw, u1, u2)
        }
        assertTrue("Need plenty of visible multi-depth landmarks", pairs.size >= 24)

        val pts1 = pairs.map { it.second }
        val pts2 = pairs.map { it.third }

        val normRes = EpipolarGeometry.solveFundamental8Point(pts1, pts2, normalize = true)
        val rawRes = EpipolarGeometry.solveFundamental8Point(pts1, pts2, normalize = false)
        assertNotNull(normRes)
        assertNotNull(rawRes)
        normRes!!; rawRes!!

        assertTrue(
            "Hartley normalization must dramatically improve 8-point conditioning (norm=${normRes.conditionNumber}, raw=${rawRes.conditionNumber})",
            normRes.conditionNumber * 50.0 < rawRes.conditionNumber
        )
        assertTrue("Normalized 8-point epipolar error should be near zero (${normRes.rmsEpipolarDistPx})", normRes.rmsEpipolarDistPx < 1e-4)

        // Check rank-2 constraint: smallest singular value of F must be ~0
        val fSvd = LinearAlgebra.svd3x3(normRes.f)
        assertTrue("F must be strictly rank-2 (s2=${fSvd.singularValues.z})", fSvd.singularValues.z < 1e-10)

        // Upgrade F -> E and decompose with 4-fold cheirality disambiguation
        val e = EpipolarGeometry.essentialFromFundamental(normRes.f, testK)
        val decomp = EpipolarGeometry.decomposeEssentialAndCheirality(e, pts1.zip(pts2), testK)
        assertNotNull(decomp)
        decomp!!

        // Winner should place 100% of points in front of both cameras; other 3 candidates far fewer
        val winner = decomp.candidates[decomp.bestIndex]
        assertEquals(pairs.size, winner.inFrontCount)
        for (i in decomp.candidates.indices) {
            if (i != decomp.bestIndex) {
                assertTrue("Non-physical candidate $i should fail cheirality", decomp.candidates[i].inFrontCount < pairs.size / 2)
            }
        }

        // Verify exact rotation & unit translation direction recovery
        val rotErrDeg = (decomp.bestPose21.rotation.inverse() * trueRot).log().norm() * 180.0 / PI
        val tCos = (decomp.bestPose21.translation.normalized() dot trueTrans.normalized()).coerceIn(-1.0, 1.0)
        val tErrDeg = acos(tCos) * 180.0 / PI
        assertTrue("Rotation error should be < 0.05 deg (got $rotErrDeg)", rotErrDeg < 0.05)
        assertTrue("Translation direction error should be < 0.05 deg (got $tErrDeg)", tErrDeg < 0.05)

        // Verify DLT triangulation up to global baseline scale ||trueTrans||
        val trueBaseline = trueTrans.norm()
        var sqErr = 0.0
        for (i in pairs.indices) {
            val tri = EpipolarGeometry.triangulatePointDlt(pts1[i], pts2[i], decomp.bestPose21, testK)!!
            val scaledP = tri.pointCam1 * trueBaseline
            sqErr += (scaledP - pairs[i].first).normSq()
        }
        val rms3d = sqrt(sqErr / pairs.size)
        assertTrue("Scale-aligned 3D triangulation RMS should be < 1e-3 (got $rms3d)", rms3d < 1e-3)
    }

    @Test
    fun eightPointRansacRejectsHeavyOutliersAndRecoversPose() {
        val scene = EpipolarGeometry.generateMultiDepthScene()
        val truePose21 = SE3(SO3.exp(Vec3(-0.04, 0.18, -0.02)), Vec3(0.8, -0.05, 0.15))
        val rng = java.util.Random(99L)

        val cleanMatches = scene.mapNotNull { pw ->
            val u1 = testK.projectIdeal(pw) ?: return@mapNotNull null
            val u2 = testK.projectWorld(pw, truePose21) ?: return@mapNotNull null
            val noisy2 = Vec2(u2.x + rng.nextGaussian() * 0.25, u2.y + rng.nextGaussian() * 0.25)
            u1 to noisy2
        }

        // Inject 30% gross random outliers
        val outliers = List(12) {
            Vec2(rng.nextDouble() * testK.width, rng.nextDouble() * testK.height) to
                Vec2(rng.nextDouble() * testK.width, rng.nextDouble() * testK.height)
        }
        val mixed = (cleanMatches + outliers).shuffled(rng)

        val ransac = EpipolarGeometry.estimateFundamentalRansac(mixed, sampsonThreshPx = 2.0, maxIters = 500)
        assertNotNull(ransac)
        ransac!!
        assertTrue("RANSAC must recover almost all clean inliers (${ransac.inliers.size}/${cleanMatches.size})", ransac.inliers.size >= cleanMatches.size - 2)
        assertTrue("RANSAC Sampson RMS should be sub-pixel (${ransac.rmsSampsonPx})", ransac.rmsSampsonPx < 0.8)

        val e = EpipolarGeometry.essentialFromFundamental(ransac.f, testK)
        val decomp = EpipolarGeometry.decomposeEssentialAndCheirality(e, ransac.inliers, testK)!!
        val rotErrDeg = (decomp.bestPose21.rotation.inverse() * truePose21.rotation).log().norm() * 180.0 / PI
        assertTrue("RANSAC recovered rotation should be within 1.5 deg (got $rotErrDeg)", rotErrDeg < 1.5)
    }

    @Test
    fun epipolesLieOnEveryEpipolarLineAndClipLineWorks() {
        val pose = SE3(SO3.exp(Vec3(0.03, -0.10, 0.0)), Vec3(-0.35, 0.10, 0.70)) // forward + lateral -> finite epipole inside view!
        val e = EpipolarGeometry.essentialFromPose(pose)
        val f = EpipolarGeometry.fundamentalFromEssential(e, testK)

        val (e1, e2) = EpipolarGeometry.epipoles(f)
        assertNotNull("Forward motion must produce finite epipole e1", e1)
        assertNotNull("Forward motion must produce finite epipole e2", e2)
        e1!!; e2!!

        // Every epipolar line l2 = F * u1 must pass through epipole e2 (l2^T * e2_tilde = 0)
        val testPts = listOf(Vec2(100.0, 90.0), Vec2(320.0, 250.0), Vec2(180.0, 310.0))
        for (u1 in testPts) {
            val l2 = EpipolarGeometry.epipolarLineIn2(f, u1)
            val distToEpipole = abs(l2 dot Vec3(e2.x, e2.y, 1.0)) / sqrt(l2.x * l2.x + l2.y * l2.y)
            assertTrue("Epipolar line l2 must pass through epipole e2 (dist=$distToEpipole)", distToEpipole < 1e-6)
            val clipped = EpipolarGeometry.clipLineToRect(l2, testK.width.toDouble(), testK.height.toDouble())
            assertNotNull("Epipolar line through image interior should clip to 2 boundary endpoints", clipped)
        }
    }

    @Test
    fun eightPointFlagsPureRotationDegeneracyAndEssentialRejectsRankDeficientMatrices() {
        val scene = EpipolarGeometry.generateMultiDepthScene()
        // Pure rotation (zero translation) -> F is undefined, 8-point matrix loses rank
        val pureRotPose = SE3(SO3.exp(Vec3(0.06, -0.20, 0.04)), Vec3.ZERO)
        val pairs = scene.mapNotNull { pw ->
            val u1 = testK.projectIdeal(pw) ?: return@mapNotNull null
            val u2 = testK.projectWorld(pw, pureRotPose) ?: return@mapNotNull null
            u1 to u2
        }
        val fRes = EpipolarGeometry.solveFundamental8Point(pairs.map { it.first }, pairs.map { it.second }, normalize = true)
        assertNotNull(fRes)
        assertTrue(
            "Pure rotation must flag 8-point degeneracy (cond=${fRes!!.conditionNumber})",
            fRes.isDegenerate
        )

        // Zero and rank-1 matrices must be rejected by decomposeEssentialAndCheirality
        assertTrue(
            "Zero matrix must be rejected as Essential",
            EpipolarGeometry.decomposeEssentialAndCheirality(Mat3.ZERO, pairs, testK) == null
        )
        val rank1 = Mat3(
            1.0, 2.0, 3.0,
            2.0, 4.0, 6.0,
            3.0, 6.0, 9.0
        )
        assertTrue(
            "Rank-1 matrix must be rejected as Essential",
            EpipolarGeometry.decomposeEssentialAndCheirality(rank1, pairs, testK) == null
        )
    }

    @Test
    fun pureLateralStereoAndZeroMatrixProduceNullEpipoles() {
        val lateralPose = SE3(SO3.IDENTITY, Vec3(-0.6, 0.0, 0.0))
        val fLat = EpipolarGeometry.fundamentalFromEssential(EpipolarGeometry.essentialFromPose(lateralPose), testK)
        val (e1, e2) = EpipolarGeometry.epipoles(fLat)
        org.junit.Assert.assertNull("Pure lateral stereo must have e1 at infinity", e1)
        org.junit.Assert.assertNull("Pure lateral stereo must have e2 at infinity", e2)

        val (z1, z2) = EpipolarGeometry.epipoles(Mat3.ZERO)
        org.junit.Assert.assertNull("Zero F must return null e1", z1)
        org.junit.Assert.assertNull("Zero F must return null e2", z2)
    }

    @Test
    fun distinctIntrinsicsDistortedTriangulationAndEpipolarLineIn1Work() {
        val k1 = CameraIntrinsics(fx = 520.0, fy = 515.0, cx = 245.0, cy = 175.0, width = 480, height = 360)
        val k2 = CameraIntrinsics(fx = 640.0, fy = 650.0, cx = 310.0, cy = 230.0, width = 640, height = 480)
        val dist1 = DistortionCoeffs(k1 = -0.18, k2 = 0.04)
        val dist2 = DistortionCoeffs(k1 = -0.12, k2 = 0.03)
        val truePose21 = SE3(SO3.exp(Vec3(0.06, -0.22, 0.03)), Vec3(-0.75, 0.12, 0.25))

        val scene = EpipolarGeometry.generateMultiDepthScene()
        val distortedPairs = scene.mapNotNull { pw ->
            val u1 = k1.projectDistorted(pw, dist1) ?: return@mapNotNull null
            val u2 = k2.projectWorld(pw, truePose21, dist2) ?: return@mapNotNull null
            Triple(pw, u1, u2)
        }
        val eTrue = EpipolarGeometry.essentialFromPose(truePose21)
        val decomp = EpipolarGeometry.decomposeEssentialAndCheirality(
            eRaw = eTrue,
            matches = distortedPairs.map { it.second to it.third },
            k1 = k1,
            k2 = k2,
            dist1 = dist1,
            dist2 = dist2
        )
        assertNotNull(decomp)
        val baseline = truePose21.translation.norm()
        for ((pw, u1, u2) in distortedPairs) {
            val tri = EpipolarGeometry.triangulatePointDlt(u1, u2, decomp!!.bestPose21, k1, k2, dist1, dist2)!!
            assertTrue("Distorted 3D error must be tiny", (tri.pointCam1 * baseline - pw).norm() < 1e-3)
        }

        // Verify epipolarLineIn1 and sampsonErrorSq on ideal distinct-K projections
        val f = EpipolarGeometry.fundamentalFromEssential(eTrue, k1, k2)
        val (e1, _) = EpipolarGeometry.epipoles(f)
        assertNotNull(e1)
        val pw0 = scene[0]
        val u1Ideal = k1.projectIdeal(pw0)!!
        val u2Ideal = k2.projectWorld(pw0, truePose21)!!
        val l1 = EpipolarGeometry.epipolarLineIn1(f, u2Ideal)
        val distToU1 = abs(l1 dot Vec3(u1Ideal.x, u1Ideal.y, 1.0)) / sqrt(l1.x * l1.x + l1.y * l1.y)
        val distToE1 = abs(l1 dot Vec3(e1!!.x, e1.y, 1.0)) / sqrt(l1.x * l1.x + l1.y * l1.y)
        assertTrue("l1 must pass through u1 (dist=$distToU1)", distToU1 < 1e-6)
        assertTrue("l1 must pass through e1 (dist=$distToE1)", distToE1 < 1e-6)
        assertEquals(0.0, EpipolarGeometry.sampsonErrorSq(f, u1Ideal, u2Ideal), 1e-10)
        assertTrue(EpipolarGeometry.sampsonErrorSq(f, u1Ideal + Vec2(0.0, 5.0), u2Ideal) > 1.0)
    }

    @Test
    fun eightPointFlagsCoplanarSceneDegeneracy() {
        val truePose21 = SE3(SO3.exp(Vec3(0.04, -0.18, 0.02)), Vec3(-0.7, 0.05, 0.15))
        // All 16 points lie on the single plane Z = 3.5 -> coplanar 8-point degeneracy!
        val planarPts = ArrayList<Vec3>()
        for (ix in -2..1) {
            for (iy in -2..1) {
                planarPts.add(Vec3(ix * 0.45 + 0.2, iy * 0.35 + 0.1, 3.5))
            }
        }
        val pairs = planarPts.map { pw ->
            testK.projectIdeal(pw)!! to testK.projectWorld(pw, truePose21)!!
        }
        val fRes = EpipolarGeometry.solveFundamental8Point(pairs.map { it.first }, pairs.map { it.second }, normalize = true)
        assertNotNull(fRes)
        assertTrue("Coplanar scene must flag 8-point degeneracy (cond=${fRes!!.conditionNumber})", fRes.isDegenerate)
    }

    @Test
    fun optimalHzTriangulationSatisfiesEpipolarConstraintAndBeatsDltUnderNoise() {
        val truePose21 = SE3(SO3.exp(Vec3(0.08, -0.24, 0.04)), Vec3(-0.85, 0.14, 0.22))
        val e = EpipolarGeometry.essentialFromPose(truePose21)
        val f = EpipolarGeometry.fundamentalFromEssential(e, testK)

        val rng = java.util.Random(42L)
        val scene = EpipolarGeometry.generateMultiDepthScene()
        var sumSqHz = 0.0
        var sumSqDlt = 0.0
        var tested = 0

        for (pw in scene) {
            val u1True = testK.projectIdeal(pw) ?: continue
            val u2True = testK.projectWorld(pw, truePose21) ?: continue
            // Add asymmetric 2.5 px noise to both views
            val u1Noisy = u1True + Vec2(rng.nextGaussian() * 2.5, rng.nextGaussian() * 2.5)
            val u2Noisy = u2True + Vec2(rng.nextGaussian() * 2.5, rng.nextGaussian() * 2.5)

            // Corrected pixels must satisfy u2_hat^T F u1_hat = 0 to machine precision
            val corr = EpipolarGeometry.findOptimalEpipolarPixelsHZ(u1Noisy, u2Noisy, f)
            assertNotNull(corr)
            val (c1, c2) = corr!!
            val epipolarResidual = abs(Vec3(c2.x, c2.y, 1.0) dot (f * Vec3(c1.x, c1.y, 1.0)))
            assertTrue("Corrected pixels must satisfy epipolar constraint (got $epipolarResidual)", epipolarResidual < 1e-8)

            val triDlt = EpipolarGeometry.triangulatePointDlt(u1Noisy, u2Noisy, truePose21, testK)!!
            val triHz = EpipolarGeometry.triangulateOptimalHZ(u1Noisy, u2Noisy, truePose21, testK)!!

            val r1Dlt = (testK.projectIdeal(triDlt.pointCam1)!! - u1Noisy).normSq()
            val r2Dlt = (testK.projectWorld(triDlt.pointCam1, truePose21)!! - u2Noisy).normSq()
            val r1Hz = (testK.projectIdeal(triHz.pointCam1)!! - u1Noisy).normSq()
            val r2Hz = (testK.projectWorld(triHz.pointCam1, truePose21)!! - u2Noisy).normSq()

            assertTrue(
                "H&Z optimal triangulation squared error (${r1Hz + r2Hz}) must be <= DLT (${r1Dlt + r2Dlt})",
                r1Hz + r2Hz <= r1Dlt + r2Dlt + 1e-6
            )
            sumSqHz += r1Hz + r2Hz
            sumSqDlt += r1Dlt + r2Dlt
            tested++
        }
        assertTrue(tested > 20)
        assertTrue("Aggregate H&Z error ($sumSqHz) should be <= DLT ($sumSqDlt)", sumSqHz <= sumSqDlt)
    }
}
