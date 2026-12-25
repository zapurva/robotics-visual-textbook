package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Test

class QuatTest {

    @Test
    fun quatAndSO3AgreeOnVectorRotation() {
        val phi = Vec3(0.6, -0.4, 0.9)
        val v = Vec3(1.5, -2.0, 0.7)
        val q = Quat.exp(phi)
        val r = SO3.exp(phi)

        assertEquals(0.0, (q.rotate(v) - (r * v)).norm(), 1e-12)
        assertEquals(0.0, (q.toSO3().matrix - r.matrix).frobeniusNormSq(), 1e-12)

        val qBack = Quat.fromSO3(r)
        assertEquals(0.0, (qBack.toSO3().matrix - r.matrix).frobeniusNormSq(), 1e-12)
    }

    @Test
    fun quatExpLogRoundTrip() {
        val phi = Vec3(-0.7, 0.3, 1.2)
        val q = Quat.exp(phi)
        assertEquals(0.0, (q.log() - phi).norm(), 1e-12)
    }

    @Test
    fun quatLogAccurateAcrossSmallAnglesAndPiWithoutCancellation() {
        val axis = Vec3(0.4, -0.7, 0.5).normalized()
        val angles = doubleArrayOf(
            0.0,
            1e-12,
            2.02e-8, // exact threshold where acos(q.w) used to cancel to 0.0
            1e-7,
            1e-5,
            1e-3,
            1.0,
            kotlin.math.PI - 1e-6,
            kotlin.math.PI
        )
        for (theta in angles) {
            val phi = axis * theta
            val recovered = Quat.exp(phi).log()
            val tol = if (theta == 0.0) 1e-15 else theta * 1e-14
            assertEquals("Mismatch at theta=$theta", 0.0, (recovered - phi).norm(), tol)
        }
    }

    @Test
    fun quatLogIsScaleInvariantForSlightlyUnnormalizedQuaternions() {
        val phiSmall = Vec3(2.5e-4, -1.5e-4, 3.0e-4)
        val qSmall = Quat.exp(phiSmall)
        val scaledSmall = Quat(qSmall.w * 1.0001, qSmall.x * 1.0001, qSmall.y * 1.0001, qSmall.z * 1.0001)
        assertEquals(0.0, (scaledSmall.log() - qSmall.log()).norm(), 1e-14)

        val phiTiny = Vec3(1e-9, -2e-9, 1.5e-9)
        val qTiny = Quat.exp(phiTiny)
        val scaledTiny = Quat(qTiny.w * 1.0001, qTiny.x * 1.0001, qTiny.y * 1.0001, qTiny.z * 1.0001)
        assertEquals(0.0, (scaledTiny.log() - qTiny.log()).norm(), 1e-22)
    }
}
