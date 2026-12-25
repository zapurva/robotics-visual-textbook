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
}
