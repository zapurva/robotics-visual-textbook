package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class SO3Test {

    @Test
    fun expProducesProperOrthogonalMatrix() {
        val phi = Vec3(0.4, -0.7, 1.1)
        val r = SO3.exp(phi)
        val eye = r.matrix.transpose() * r.matrix
        assertEquals(0.0, (eye - Mat3.IDENTITY).frobeniusNormSq(), 1e-12)
        assertEquals(1.0, r.matrix.det(), 1e-12)
    }

    @Test
    fun expLogRoundTripGeneralSmallAndPiAngles() {
        val vectors = listOf(
            Vec3.ZERO,
            Vec3(1e-9, -2e-9, 3e-9),
            Vec3(0.3, -0.5, 0.9),
            Vec3(PI, 0.0, 0.0),
            Vec3(0.0, PI, 0.0),
            Vec3(0.0, 0.0, PI),
            Vec3(1.0, 1.0, 1.0).normalized() * (PI - 1e-6)
        )
        for (phi in vectors) {
            val r = SO3.exp(phi)
            val recovered = r.log()
            val rRecovered = SO3.exp(recovered)
            assertTrue(
                "Round-trip failed for $phi -> $recovered",
                (r.matrix - rRecovered.matrix).frobeniusNormSq() < 1e-10
            )
        }
    }

    @Test
    fun boxplusAndBoxminusAreInverses() {
        val r1 = SO3.exp(Vec3(0.2, 0.5, -0.3))
        val delta = Vec3(-0.1, 0.25, 0.08)
        val r2 = r1 boxplus delta
        val diff = r2 boxminus r1
        assertEquals(0.0, (diff - delta).norm(), 1e-12)
    }

    @Test
    fun rightJacobianMatchesFiniteDifference() {
        val phi = Vec3(0.4, -0.3, 0.8)
        val delta = Vec3(1e-6, -2e-6, 1.5e-6)
        val lhs = SO3.exp(phi + delta)
        val rhs = SO3.exp(phi) * SO3.exp(SO3.rightJacobian(phi) * delta)
        assertEquals(0.0, (lhs.matrix - rhs.matrix).frobeniusNormSq(), 1e-11)

        val prod = SO3.rightJacobian(phi) * SO3.rightJacobianInv(phi)
        assertEquals(0.0, (prod - Mat3.IDENTITY).frobeniusNormSq(), 1e-12)
    }

    @Test
    fun eulerZYXRoundTrip() {
        val roll = 0.35
        val pitch = -0.52
        val yaw = 1.12
        val r = SO3.fromEulerZYX(roll, pitch, yaw)
        val euler = r.toEulerZYX()
        assertEquals(roll, euler.roll, 1e-12)
        assertEquals(pitch, euler.pitch, 1e-12)
        assertEquals(yaw, euler.yaw, 1e-12)
    }

    @Test
    fun expLogAndJacobiansRetainFullDoublePrecisionAcrossSmallAnglesAndPi() {
        val axis = Vec3(0.35, -0.72, 0.59).normalized()
        val angles = doubleArrayOf(
            0.0,
            1e-9,
            1e-7,
            1.5e-6,
            1e-5,
            1e-4,
            1e-2,
            0.05,
            1.0,
            PI - 1e-4,
            PI - 1e-6,
            PI - 1e-8,
            PI
        )
        for (theta in angles) {
            val phi = axis * theta
            val recovered = SO3.exp(phi).log()
            if (theta < PI) {
                assertEquals("SO3.log() mismatch at theta=$theta", 0.0, (recovered - phi).norm(), 1e-12)
            } else {
                // At exact pi, +pi*u and -pi*u represent the same SO(3) rotation
                val rDiff = (SO3.exp(recovered).matrix - SO3.exp(phi).matrix).frobeniusNormSq()
                assertEquals("SO3.log() at pi mismatch", 0.0, rDiff, 1e-13)
                assertEquals(PI, recovered.norm(), 1e-13)
            }

            val jr = SO3.rightJacobian(phi)
            val jrInv = SO3.rightJacobianInv(phi)
            val jl = SO3.leftJacobian(phi)
            val jlInv = SO3.leftJacobianInv(phi)
            assertEquals("Jr * Jr^-1 != I at theta=$theta", 0.0, (jr * jrInv - Mat3.IDENTITY).frobeniusNormSq(), 1e-13)
            assertEquals("Jl * Jl^-1 != I at theta=$theta", 0.0, (jl * jlInv - Mat3.IDENTITY).frobeniusNormSq(), 1e-13)
            assertEquals("Jl(phi) != Jr(-phi) at theta=$theta", 0.0, (jl - SO3.rightJacobian(-phi)).frobeniusNormSq(), 1e-15)
            assertEquals("Jl^-1(phi) != Jr^-1(-phi) at theta=$theta", 0.0, (jlInv - SO3.rightJacobianInv(-phi)).frobeniusNormSq(), 1e-15)
        }
    }

    @Test
    fun adjointReorthogonalizeAndGimbalLockEulerInvariantsHold() {
        val r = SO3.exp(Vec3(0.5, -0.9, 0.4))
        val v = Vec3(1.3, -0.7, 2.1)
        val lhs = r.matrix * v.hat() * r.matrix.transpose()
        val rhs = (r.adjoint() * v).hat()
        assertEquals(0.0, (lhs - rhs).frobeniusNormSq(), 1e-13)

        val drifted = SO3(r.matrix + Mat3(1e-4, -2e-4, 1e-4, 2e-4, -1e-4, 0.0, -1e-4, 1e-4, 2e-4))
        val clean = drifted.reorthogonalize()
        assertEquals(0.0, (clean.matrix.transpose() * clean.matrix - Mat3.IDENTITY).frobeniusNormSq(), 1e-14)
        assertEquals(1.0, clean.matrix.det(), 1e-14)

        for (pitch in doubleArrayOf(PI * 0.5, -PI * 0.5)) {
            val rLock = SO3.fromEulerZYX(roll = 0.4, pitch = pitch, yaw = -0.7)
            val e = rLock.toEulerZYX()
            val rBack = SO3.fromEulerZYX(e.roll, e.pitch, e.yaw)
            assertEquals(0.0, (rLock.matrix - rBack.matrix).frobeniusNormSq(), 1e-12)
        }
    }
}
