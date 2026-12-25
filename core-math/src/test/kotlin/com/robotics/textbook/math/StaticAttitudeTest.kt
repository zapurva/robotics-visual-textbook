package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class StaticAttitudeTest {

    @Test
    fun svd3x3ReconstructsPositiveNegativeAndRank2Matrices() {
        val matrices = listOf(
            // Full rank, det > 0
            Mat3(2.0, -1.0, 0.5, 0.3, 3.0, 1.2, -0.7, 0.4, 1.8),
            // Full rank, det < 0 (reflection component)
            Mat3(3.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, -1.0),
            // Rank-2 attitude profile matrix (two outer products)
            Vec3(0.0, 0.0, 1.0).outer(Vec3(0.2, 0.8, 0.56).normalized()) +
                Vec3(0.0, 0.8, -0.6).outer(Vec3(-0.6, 0.3, 0.74).normalized())
        )

        for (b in matrices) {
            val svd = LinearAlgebra.svd3x3(b)
            val s = Mat3(
                svd.singularValues.x, 0.0, 0.0,
                0.0, svd.singularValues.y, 0.0,
                0.0, 0.0, svd.singularValues.z
            )
            val recon = svd.u * s * svd.v.transpose()
            assertEquals(0.0, (recon - b).frobeniusNormSq(), 1e-11)
            assertEquals(1.0, svd.v.det(), 1e-11)

            val r = LinearAlgebra.closestRotationSO3(b)
            assertEquals(1.0, r.matrix.det(), 1e-11)
            assertEquals(0.0, (r.matrix.transpose() * r.matrix - Mat3.IDENTITY).frobeniusNormSq(), 1e-11)
        }
    }

    @Test
    fun triadAndWahbaRecoverExactGroundTruthRotationAcrossDipAngles() {
        val trueR = SO3.exp(Vec3(0.6, -0.8, 1.3))
        val dips = listOf(-45.0, 0.0, 32.0, 62.0).map { it * PI / 180.0 }

        for (dip in dips) {
            val accelBody = (trueR.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU) * 9.81
            val magBody = (trueR.inverse() * StaticAttitudeSolver.magRefEnu(dip)) * 48.0

            val recoveredDip = StaticAttitudeSolver.estimateDipAngleRad(accelBody, magBody)
            assertEquals(dip, recoveredDip, 1e-12)

            val triadG = StaticAttitudeSolver.solveTriad(accelBody, magBody, dip, TriadPriority.GRAVITY_PRIMARY)
            val triadM = StaticAttitudeSolver.solveTriad(accelBody, magBody, dip, TriadPriority.MAG_PRIMARY)
            val wahba = StaticAttitudeSolver.solveWahbaSvd(accelBody, magBody, dip, 0.5, 0.5)

            assertFalse(triadG.collinearWarning)
            assertEquals(0.0, (triadG.rotation boxminus trueR).norm(), 1e-11)
            assertEquals(0.0, (triadM.rotation boxminus trueR).norm(), 1e-11)
            assertEquals(0.0, (wahba.rotation boxminus trueR).norm(), 1e-11)
            assertEquals(0.0, wahba.wahbaLoss, 1e-12)
        }
    }

    @Test
    fun gravityPrimaryTriadIsolatesRollPitchFromMagneticDipDisturbance() {
        val trueR = SO3.exp(Vec3(0.3, -0.4, 0.7))
        val trueDip = 35.0 * PI / 180.0

        val accelBody = (trueR.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU) * 9.81
        // Disturb magnetic field by +25 deg in dip angle (e.g. near a laptop/magnet!)
        val disturbedMagBody = (trueR.inverse() * StaticAttitudeSolver.magRefEnu(60.0 * PI / 180.0)) * 75.0

        val triadG = StaticAttitudeSolver.solveTriad(accelBody, disturbedMagBody, trueDip, TriadPriority.GRAVITY_PRIMARY)
        val triadM = StaticAttitudeSolver.solveTriad(accelBody, disturbedMagBody, trueDip, TriadPriority.MAG_PRIMARY)
        val wahbaEqual = StaticAttitudeSolver.solveWahbaSvd(accelBody, disturbedMagBody, trueDip, 0.5, 0.5)
        val wahbaHeavyG = StaticAttitudeSolver.solveWahbaSvd(accelBody, disturbedMagBody, trueDip, 0.99, 0.01)

        // Gravity-primary TRIAD aligns gravity EXACTLY (0 roll/pitch error despite magnetic disturbance)
        val upG = triadG.rotation * accelBody.normalized()
        assertEquals(0.0, (upG - StaticAttitudeSolver.GRAVITY_REF_ENU).norm(), 1e-11)

        // Mag-primary TRIAD tilts the gravity vector by ~25 degrees!
        val upM = triadM.rotation * accelBody.normalized()
        assertTrue("Expected Mag-Primary TRIAD to tilt vertical axis", (upM - StaticAttitudeSolver.GRAVITY_REF_ENU).norm() > 0.3)

        // Wahba SVD achieves strictly lower or equal Wahba loss than TRIAD for equal weights
        assertTrue(wahbaEqual.wahbaLoss <= triadG.wahbaLoss + 1e-12)
        assertTrue(wahbaEqual.wahbaLoss <= triadM.wahbaLoss + 1e-12)

        // Heavy gravity weight makes Wahba SVD approach Gravity-Primary TRIAD
        assertTrue((wahbaHeavyG.rotation boxminus triadG.rotation).norm() < 0.01)
    }

    @Test
    fun multiVectorWahbaHandlesThreeNoisyVectors() {
        val trueR = SO3.exp(Vec3(-0.5, 0.9, -0.2))
        val refs = listOf(
            Vec3(1.0, 0.0, 0.0),
            Vec3(0.0, 1.0, 0.0),
            Vec3(0.0, 0.0, 1.0),
            Vec3(1.0, 1.0, 1.0).normalized()
        )
        // Add genuine bounded measurement noise to each body observation
        val perturbations = listOf(
            Vec3(0.012, -0.008, 0.005),
            Vec3(-0.007, 0.010, -0.009),
            Vec3(0.006, 0.009, -0.011),
            Vec3(-0.010, -0.005, 0.008)
        )
        val obs = refs.zip(perturbations).map { (r, n) -> ((trueR.inverse() * r) + n).normalized() }
        val weights = listOf(1.0, 2.0, 3.0, 1.5)
        val rEst = StaticAttitudeSolver.solveWahbaMulti(refs, obs, weights)

        val errRad = (rEst boxminus trueR).norm()
        assertTrue("Expected noisy Wahba estimate within 0.03 rad, got $errRad", errRad < 0.03)
        assertEquals(1.0, rEst.matrix.det(), 1e-12)
    }

    @Test
    fun collinearDipAndZeroVectorsTriggerCollinearWarningGracefully() {
        val accel = Vec3(0.0, 0.0, 9.81)
        // Magnetic pole (I = +90 deg and -90 deg): mag collinear with gravity
        for (magZ in doubleArrayOf(50.0, -50.0)) {
            val mag = Vec3(0.0, 0.0, magZ)
            val dip = if (magZ < 0.0) PI * 0.5 else -PI * 0.5
            val triad = StaticAttitudeSolver.solveTriad(accel, mag, dip, TriadPriority.GRAVITY_PRIMARY)
            val wahba = StaticAttitudeSolver.solveWahbaSvd(accel, mag, dip)
            assertTrue("Expected TRIAD collinearWarning at magnetic pole", triad.collinearWarning)
            assertTrue("Expected Wahba collinearWarning at magnetic pole", wahba.collinearWarning)
            assertEquals(1.0, triad.rotation.matrix.det(), 1e-12)
            assertEquals(1.0, wahba.rotation.matrix.det(), 1e-12)
        }

        val zeroTriad = StaticAttitudeSolver.solveTriad(Vec3.ZERO, Vec3(10.0, 0.0, 0.0), 0.5)
        val zeroWahba = StaticAttitudeSolver.solveWahbaSvd(accel, Vec3.ZERO, 0.5)
        assertTrue(zeroTriad.collinearWarning)
        assertTrue(zeroWahba.collinearWarning)
    }

    @Test
    fun solveWahbaMultiRejectsInvalidWeightsAndZeroVectors() {
        val refs = listOf(Vec3.UNIT_X, Vec3.UNIT_Y)
        val obs = listOf(Vec3.UNIT_X, Vec3.UNIT_Y)

        var threwNeg = false
        try {
            StaticAttitudeSolver.solveWahbaMulti(refs, obs, listOf(1.0, -0.5))
        } catch (_: IllegalArgumentException) {
            threwNeg = true
        }
        assertTrue("Expected negative weight to throw IllegalArgumentException", threwNeg)

        var threwZeroVec = false
        try {
            StaticAttitudeSolver.solveWahbaMulti(listOf(Vec3.ZERO, Vec3.UNIT_Y), obs, listOf(1.0, 1.0))
        } catch (_: IllegalArgumentException) {
            threwZeroVec = true
        }
        assertTrue("Expected zero vector to throw IllegalArgumentException", threwZeroVec)
    }
}
