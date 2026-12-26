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
}
