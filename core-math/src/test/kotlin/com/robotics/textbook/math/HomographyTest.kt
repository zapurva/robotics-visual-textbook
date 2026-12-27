package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test

class HomographyTest {

    @Test
    fun normalizedDltRecoversExactHomographyAndImprovesConditioning() {
        val k = CameraIntrinsics.fromFocalMm(28.0, 36.0, 27.0, 1000, 750)
        val truePose = SE3(
            rotation = SO3.fromEulerZYX(roll = 0.35, pitch = -0.45, yaw = 0.25),
            translation = Vec3(0.18, -0.12, 2.4)
        )

        // Planar rectangle corners on Z_W = 0 in metric plane coordinates
        val planePts = listOf(
            Vec2(-0.5, -0.35),
            Vec2(0.5, -0.35),
            Vec2(0.5, 0.35),
            Vec2(-0.5, 0.35),
            Vec2(0.0, 0.0),
            Vec2(0.25, -0.15)
        )
        val imgPts = planePts.map { p ->
            k.projectWorld(Vec3(p.x, p.y, 0.0), truePose)!!
        }

        val normResult = HomographySolver.solveDlt(planePts, imgPts, normalize = true)
        val rawResult = HomographySolver.solveDlt(planePts, imgPts, normalize = false)
        assertNotNull(normResult)
        assertNotNull(rawResult)
        normResult!!
        rawResult!!

        // Exact reprojection to sub-millipixel accuracy
        assertTrue("Expected RMS < 1e-6 px, got ${normResult.rmsReprojectionError}", normResult.rmsReprojectionError < 1e-6)

        // Hartley normalization dramatically reduces condition number compared to raw pixels
        assertTrue(
            "Expected Hartley condition (${normResult.conditionNumber}) << raw (${rawResult.conditionNumber})",
            normResult.conditionNumber * 100.0 < rawResult.conditionNumber
        )

        // Verify H * H^-1 = I
        val eye = normResult.h * normResult.hInverse!!
        assertEquals(0.0, (eye - Mat3.IDENTITY).frobeniusNormSq(), 1e-10)
    }

    @Test
    fun decomposePlanarPoseRecoversExact6DofSE3Transform() {
        val k = CameraIntrinsics.fromFocalMm(28.0, 36.0, 27.0, 1000, 750)
        val truePose = SE3(
            rotation = SO3.exp(Vec3(0.42, -0.38, 0.55)),
            translation = Vec3(-0.22, 0.15, 2.1)
        )

        val planeCorners = listOf(
            Vec2(-0.5, -0.5),
            Vec2(0.5, -0.5),
            Vec2(0.5, 0.5),
            Vec2(-0.5, 0.5)
        )
        val imgCorners = planeCorners.map { p ->
            k.projectWorld(Vec3(p.x, p.y, 0.0), truePose)!!
        }

        val hRes = HomographySolver.solveDlt(planeCorners, imgCorners, normalize = true)!!
        val recoveredPose = HomographySolver.decomposePlanarPose(hRes.h, k)
        assertNotNull(recoveredPose)
        recoveredPose!!

        val twistErr = (recoveredPose boxminus truePose).norm()
        assertTrue("Expected SE(3) pose error < 1e-6, got $twistErr", twistErr < 1e-6)
    }

    @Test
    fun crossRatioIsStrictlyInvariantUnderProjectiveHomography() {
        val src = listOf(Vec2(0.0, 0.0), Vec2(1.0, 0.0), Vec2(1.0, 1.0), Vec2(0.0, 1.0))
        val dst = listOf(Vec2(140.0, 90.0), Vec2(620.0, 175.0), Vec2(780.0, 610.0), Vec2(85.0, 520.0))
        val h = HomographySolver.solveDlt(src, dst, normalize = true)!!.h

        // Four collinear points along the bottom edge y = 0
        val a = Vec2(0.0, 0.0)
        val b = Vec2(0.25, 0.0)
        val c = Vec2(0.5, 0.0)
        val d = Vec2(1.0, 0.0)

        val crBefore = HomographySolver.crossRatio(a, b, c, d)
        val crAfter = HomographySolver.crossRatio(
            HomographySolver.apply(h, a)!!,
            HomographySolver.apply(h, b)!!,
            HomographySolver.apply(h, c)!!,
            HomographySolver.apply(h, d)!!
        )

        assertEquals(crBefore, crAfter, 1e-9)
    }

    @Test
    fun solveDltRejectsCollinearPointsAndSingularHomography() {
        // Three collinear points on y = 0 -> rank-deficient / singular H
        val srcCollinear = listOf(Vec2(0.0, 0.0), Vec2(1.0, 0.0), Vec2(2.0, 0.0), Vec2(1.0, 1.0))
        val dst = listOf(Vec2(100.0, 100.0), Vec2(200.0, 100.0), Vec2(300.0, 100.0), Vec2(200.0, 220.0))
        val res = HomographySolver.solveDlt(srcCollinear, dst, normalize = true)
        assertTrue("Collinear 4-point quad must return null or degenerate", res == null || res.isDegenerate)
    }

    @Test
    fun svdThinAndScaledSolveLinearSystemHandleExtremeScales() {
        // Matrix with kappa(A) = sqrt(2) * 1e10 (A^T A destroys sigma_2 completely!)
        val a = arrayOf(
            doubleArrayOf(1.0, 1.0),
            doubleArrayOf(1e-10, 0.0),
            doubleArrayOf(0.0, 1e-10)
        )
        val svd = LinearAlgebra.svdThin(a)
        assertEquals(kotlin.math.sqrt(2.0), svd.maxSingularValue(), 1e-12)
        assertEquals(1e-10, svd.minSingularValue(), 1e-16)
        assertTrue("Direct thin SVD must preserve high conditioning", svd.conditionNumber() > 1e8)

        // Tiny-scaled nonsingular 2x2 system: relative pivot threshold must NOT falsely reject it
        val tinyA = arrayOf(
            doubleArrayOf(2e-15, 1e-15),
            doubleArrayOf(1e-15, 3e-15)
        )
        val tinyB = doubleArrayOf(5e-15, 10e-15)
        val x = LinearAlgebra.solveLinearSystem(tinyA, tinyB)
        assertNotNull("Relative pivot eps must solve uniformly tiny nonsingular system", x)
        assertEquals(1.0, x!![0], 1e-9)
        assertEquals(3.0, x[1], 1e-9)
    }
}
