package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class ProjectiveGeometryTest {

    @Test
    fun se3GroupInverseAndExpLogRoundTrip() {
        val twists = listOf(
            Twist6.ZERO,
            Twist6(Vec3(1.2, -0.5, 2.3), Vec3.ZERO), // pure translation
            Twist6(Vec3.ZERO, Vec3(0.4, -0.7, 1.1)), // pure rotation
            Twist6(Vec3(0.5, -1.3, 0.8), Vec3(0.3, -0.6, 0.9)), // general screw motion
            Twist6(Vec3(1e-7, -2e-7, 3e-7), Vec3(-1e-8, 2e-8, 1e-8)) // tiny twist
        )

        for (xi in twists) {
            val t = SE3.exp(xi)
            val id = t * t.inverse()
            assertEquals(0.0, (id.rotation.matrix - Mat3.IDENTITY).frobeniusNormSq(), 1e-12)
            assertEquals(0.0, id.translation.norm(), 1e-12)

            val recovered = t.log()
            assertEquals("SE3 exp/log failed for $xi", 0.0, (recovered - xi).norm(), 1e-10)
        }
    }

    @Test
    fun se3BoxplusAndBoxminusAreInverses() {
        val t1 = SE3.exp(Twist6(Vec3(0.4, -0.2, 1.0), Vec3(0.2, 0.5, -0.3)))
        val delta = Twist6(Vec3(-0.15, 0.25, 0.05), Vec3(0.1, -0.08, 0.12))
        val t2 = t1 boxplus delta
        val diff = t2 boxminus t1
        assertEquals(0.0, (diff - delta).norm(), 1e-11)
    }

    @Test
    fun pinholeProjectionAndUnprojectionRoundTrip() {
        val k = CameraIntrinsics.fromFocalMm(
            focalMm = 24.0,
            sensorWidthMm = 36.0,
            sensorHeightMm = 24.0,
            widthPx = 1200,
            heightPx = 800
        )
        assertEquals(0.0, (k.kMatrix() * k.kInverse() - Mat3.IDENTITY).frobeniusNormSq(), 1e-12)

        val pCam = Vec3(0.45, -0.28, 2.5)
        val px = k.projectIdeal(pCam)
        assertNotNull(px)
        val ray = k.unprojectToUnitRay(px!!)
        assertEquals(0.0, (ray - pCam.normalized()).norm(), 1e-12)

        // Points behind camera must return null
        assertNull(k.projectIdeal(Vec3(0.2, 0.1, -1.0)))
    }

    @Test
    fun brownConradyDistortAndNewtonUndistortAreExactInverses() {
        val models = listOf(
            DistortionCoeffs(k1 = -0.35, k2 = 0.12, p1 = 0.004, p2 = -0.003, k3 = -0.02), // strong barrel
            DistortionCoeffs(k1 = +0.32, k2 = 0.08, p1 = -0.005, p2 = 0.006, k3 = 0.01)   // strong pincushion
        )
        val testPoints = listOf(
            Vec2(0.0, 0.0),
            Vec2(0.35, -0.25),
            Vec2(-0.55, 0.42),
            Vec2(0.60, 0.50)
        )

        for (dist in models) {
            for (pt in testPoints) {
                val distorted = dist.distortNormalized(pt.x, pt.y)
                val recovered = dist.undistortNormalized(distorted.x, distorted.y)
                assertEquals(
                    "Undistort failed for $pt under $dist",
                    0.0,
                    (recovered - pt).norm(),
                    1e-9
                )
            }
        }
    }

    @Test
    fun se3ExpLogRoundTripAtThetaPi() {
        val axes = listOf(
            Vec3(kotlin.math.PI, 0.0, 0.0),
            Vec3(0.0, kotlin.math.PI, 0.0),
            Vec3(0.0, 0.0, kotlin.math.PI),
            Vec3(1.0, -2.0, 1.5).normalized() * kotlin.math.PI
        )
        for (phi in axes) {
            val xi = Twist6(Vec3(0.4, -0.7, 1.1), phi)
            val t = SE3.exp(xi)
            val logXi = t.log()
            val reconstructed = SE3.exp(logXi)
            assertEquals("Rotation mismatch at theta=pi for $phi", 0.0, (reconstructed.rotation.matrix - t.rotation.matrix).frobeniusNormSq(), 1e-10)
            assertEquals("Translation mismatch at theta=pi for $phi", 0.0, (reconstructed.translation - t.translation).norm(), 1e-9)
        }
    }

    @Test
    fun lookAtCameraToWorldHandlesGeneralZenithUnnormalizedUpAndCoincidentTarget() {
        val cases = listOf(
            Triple(Vec3(1.0, -2.0, 1.5), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 5.0)),       // unnormalized worldUp
            Triple(Vec3(0.0, 0.0, 3.0), Vec3(0.0, 0.0, 0.0), Vec3.UNIT_Z),                // zenith / nadir fallback
            Triple(Vec3(2.0, 1.0, -1.0), Vec3(2.0, 1.0, -1.0), Vec3.UNIT_Z)               // coincident target
        )
        for ((pos, target, up) in cases) {
            val tWc = SE3.lookAtCameraToWorld(pos, target, up)
            val r = tWc.rotation.matrix
            assertEquals("det(R) must be +1", 1.0, r.det(), 1e-10)
            assertEquals("R^T R must be I", 0.0, (r.transpose() * r - Mat3.IDENTITY).frobeniusNormSq(), 1e-10)
            assertEquals("Translation must equal cameraPosWorld", 0.0, (tWc.translation - pos).norm(), 1e-12)
            val delta = target - pos
            if (delta.normSq() > 1e-12) {
                // Camera +Z_C (column 2 of R_WC) points directly at target
                assertEquals(1.0, r.col2() dot delta.normalized(), 1e-10)
            }
        }
    }

    @Test
    fun projectDistortedFrustumCornersAndSkewIntrinsicsAreConsistent() {
        val k = CameraIntrinsics(fx = 620.0, fy = 610.0, cx = 320.0, cy = 240.0, width = 640, height = 480, skew = 14.5)
        assertEquals(0.0, (k.kMatrix() * k.kInverse() - Mat3.IDENTITY).frobeniusNormSq(), 1e-12)

        val dist = DistortionCoeffs(k1 = -0.18, k2 = 0.05, p1 = 0.002, p2 = -0.001, k3 = -0.008)
        val pCam = Vec3(0.35, -0.22, 1.8)
        val px = k.projectDistorted(pCam, dist)
        assertNotNull(px)
        val ray = k.unprojectToUnitRay(px!!, dist)
        assertEquals(0.0, (ray - pCam.normalized()).norm(), 1e-9)
        assertNull(k.projectDistorted(Vec3(0.1, 0.1, -0.5), dist))

        // Frustum corners at depth 2.5 m must project to the 4 image corners
        val tWc = SE3.lookAtCameraToWorld(Vec3(1.2, -0.8, 1.4), Vec3(0.0, 0.0, 0.0))
        val tCw = tWc.inverse()
        val cornersWorld = k.frustumCornersWorld(tWc, depth = 2.5)
        val expectedPx = listOf(Vec2(0.0, 0.0), Vec2(640.0, 0.0), Vec2(640.0, 480.0), Vec2(0.0, 480.0))
        for (i in 0 until 4) {
            val pInCam = tCw * cornersWorld[i]
            assertEquals(2.5, pInCam.z, 1e-10)
            val reProj = k.projectIdeal(pInCam)!!
            assertEquals(0.0, (reProj - expectedPx[i]).norm(), 1e-8)
        }
    }

    @Test
    fun dampedUndistortRemainsStableNearStrongBarrelFold() {
        // Strong barrel distortion where radial mapping folds around r ~ 0.72
        val strongBarrel = DistortionCoeffs(k1 = -0.65, k2 = 0.02)
        // Inside monotonic region: exact inversion
        val inside = Vec2(0.45, -0.35)
        val dInside = strongBarrel.distortNormalized(inside.x, inside.y)
        val recInside = strongBarrel.undistortNormalized(dInside.x, dInside.y)
        assertEquals(0.0, (recInside - inside).norm(), 1e-8)

        // Beyond the radial fold: must stay finite and bounded without exploding
        val beyond = strongBarrel.undistortNormalized(0.95, 0.95)
        org.junit.Assert.assertTrue("Undistorted coords must stay finite", beyond.x.isFinite() && beyond.y.isFinite())
        org.junit.Assert.assertTrue("Damped undistort must not diverge (norm=${beyond.norm()})", beyond.norm() < 10.0)
    }

    @Test
    fun se3AdjointSatisfiesConjugationAndMatrixConsistency() {
        val t = SE3(SO3.exp(Vec3(0.45, -0.72, 0.31)), Vec3(1.2, -0.8, 2.3))
        val xi = Twist6(Vec3(0.18, -0.25, 0.14), Vec3(-0.22, 0.17, 0.33))

        // Direct conjugation identity: exp(Ad_T * xi) == T * exp(xi) * T^-1
        val adXi = t.applyAdjoint(xi)
        val lhs = SE3.exp(adXi)
        val rhs = t * SE3.exp(xi) * t.inverse()
        assertEquals(0.0, (lhs.rotation.matrix - rhs.rotation.matrix).frobeniusNormSq(), 1e-11)
        assertEquals(0.0, (lhs.translation - rhs.translation).norm(), 1e-11)

        // 6x6 matrix form matches applyAdjoint
        val adMat = t.adjoint()
        val xiVec = doubleArrayOf(xi.rho.x, xi.rho.y, xi.rho.z, xi.phi.x, xi.phi.y, xi.phi.z)
        val prod = DoubleArray(6) { r -> (0 until 6).sumOf { c -> adMat[r][c] * xiVec[c] } }
        assertEquals(adXi.rho.x, prod[0], 1e-12)
        assertEquals(adXi.rho.y, prod[1], 1e-12)
        assertEquals(adXi.rho.z, prod[2], 1e-12)
        assertEquals(adXi.phi.x, prod[3], 1e-12)
        assertEquals(adXi.phi.y, prod[4], 1e-12)
        assertEquals(adXi.phi.z, prod[5], 1e-12)

        // Inverse property: Ad_{T^-1} * Ad_T == I_6
        val adInv = t.inverse().adjoint()
        for (r in 0 until 6) {
            for (c in 0 until 6) {
                val v = (0 until 6).sumOf { k -> adInv[r][k] * adMat[k][c] }
                assertEquals(if (r == c) 1.0 else 0.0, v, 1e-11)
            }
        }
    }
}
