package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs

class VisualInertialTest {

    private val testK = CameraIntrinsics(fx = 520.0, fy = 520.0, cx = 240.0, cy = 180.0, width = 480, height = 360)

    @Test
    fun pnpOnSe3WithHuberOutperformsL2UnderGrossOutliers() {
        val landmarks = EpipolarGeometry.generateMultiDepthScene()
        val truePose = SE3(SO3.exp(Vec3(0.12, -0.24, 0.08)), Vec3(0.35, -0.18, 0.45))
        val initPose = SE3(
            SO3.exp(Vec3(0.28, -0.05, -0.10)),
            Vec3(-0.15, 0.25, 0.95)
        )
        val rng = java.util.Random(101L)

        val obsPairs = landmarks.mapNotNull { pw ->
            val uv = testK.projectWorld(pw, truePose) ?: return@mapNotNull null
            val noisy = Vec2(uv.x + rng.nextGaussian() * 0.3, uv.y + rng.nextGaussian() * 0.3)
            pw to noisy
        }.toMutableList()

        // Corrupt 25% of correspondences with huge 45-80 px outliers!
        for (i in 0 until obsPairs.size step 4) {
            val (pw, uv) = obsPairs[i]
            obsPairs[i] = pw to Vec2(uv.x + 65.0, uv.y - 50.0)
        }

        val pts3d = obsPairs.map { it.first }
        val pts2d = obsPairs.map { it.second }

        val l2Res = VisualInertial.solvePnPSe3(pts3d, pts2d, testK, initPose, huberDeltaPx = 0.0)
        val huberRes = VisualInertial.solvePnPSe3(pts3d, pts2d, testK, initPose, huberDeltaPx = 2.5)

        val l2RotErr = (l2Res.poseCW.rotation.inverse() * truePose.rotation).log().norm() * 180.0 / PI
        val huberRotErr = (huberRes.poseCW.rotation.inverse() * truePose.rotation).log().norm() * 180.0 / PI
        val l2TransErr = (l2Res.poseCW.translation - truePose.translation).norm()
        val huberTransErr = (huberRes.poseCW.translation - truePose.translation).norm()

        assertTrue("Huber PnP rotation error ($huberRotErr deg) must crush L2 ($l2RotErr deg)", huberRotErr < 0.8 && huberRotErr < l2RotErr * 0.2)
        assertTrue("Huber PnP translation error ($huberTransErr) must crush L2 ($l2TransErr)", huberTransErr < 0.04 && huberTransErr < l2TransErr * 0.2)
    }

    @Test
    fun forsterPreintegrationBiasJacobiansMatchFullReintegration() {
        val dt = 0.005 // 200 Hz
        val steps = 100 // 0.5 s
        val dBg = Vec3(0.015, -0.010, 0.020)
        val dBa = Vec3(-0.08, 0.06, -0.05)

        val preNom = ImuPreintegrator(biasGyro = Vec3.ZERO, biasAccel = Vec3.ZERO)
        val preExact = ImuPreintegrator(biasGyro = dBg, biasAccel = dBa)

        for (i in 0 until steps) {
            val t = i * dt
            val omega = Vec3(0.6 * kotlin.math.sin(3.0 * t), -0.4 * kotlin.math.cos(2.5 * t), 0.8)
            val accel = Vec3(1.5 * kotlin.math.cos(2.0 * t), -1.2 * kotlin.math.sin(2.0 * t), 9.81 + 0.8 * kotlin.math.sin(4.0 * t))
            preNom.integrate(omega, accel, dt)
            preExact.integrate(omega, accel, dt)
        }

        val snapNom = preNom.snapshot()
        val snapExact = preExact.snapshot()
        val (rApprox, vApprox, pApprox) = snapNom.correctedForBiasDelta(dBg, dBa)

        val rotDiff = (rApprox.inverse() * snapExact.deltaR).log().norm()
        val vDiff = (vApprox - snapExact.deltaV).norm()
        val pDiff = (pApprox - snapExact.deltaP).norm()

        assertTrue("First-order dR bias Jacobian error should be < 1e-3 rad (got $rotDiff)", rotDiff < 1e-3)
        assertTrue("First-order dV bias Jacobian error should be < 5e-3 m/s (got $vDiff)", vDiff < 5e-3)
        assertTrue("First-order dP bias Jacobian error should be < 2e-3 m (got $pDiff)", pDiff < 2e-3)
    }

    @Test
    fun handEyeCalibrationRecoversExactCameraImuExtrinsicRotation() {
        val trueRcb = SO3.exp(Vec3(0.4, -0.9, 1.1))
        val bodyRots = listOf(
            SO3.exp(Vec3(0.35, 0.08, -0.12)),
            SO3.exp(Vec3(-0.10, 0.42, 0.15)),
            SO3.exp(Vec3(0.05, -0.18, 0.38))
        )
        val pairs = bodyRots.map { rb ->
            val rc = trueRcb * rb * trueRcb.inverse()
            rc to rb
        }

        val res = VisualInertial.calibrateCameraImuRotation(pairs)
        assertNotNull(res)
        res!!
        assertFalse("3-axis excitation must not be flagged degenerate", res.isDegenerate)
        assertTrue("3-axis excitation ratio should be > 0.1 (got ${res.axisExcitationRatio})", res.axisExcitationRatio > 0.1)
        val errDeg = (res.rCamFromBody.inverse() * trueRcb).log().norm() * 180.0 / PI
        assertTrue("Hand-eye R_CB error should be < 1e-3 deg (got $errDeg)", errDeg < 1e-3)
        assertTrue("RMS axis residual should be near zero", res.rmsAxisErrorDeg < 1e-3)

        // Single-axis (pure Z-yaw) motion leaves rotation about Z unobservable -> must flag isDegenerate
        val singleAxisPairs = listOf(0.25, -0.40, 0.55).map { yaw ->
            val rb = SO3.exp(Vec3(0.0, 0.0, yaw))
            val rc = trueRcb * rb * trueRcb.inverse()
            rc to rb
        }
        val degRes = VisualInertial.calibrateCameraImuRotation(singleAxisPairs)
        assertNotNull(degRes)
        assertTrue(
            "Single-axis rotation must flag Hand-Eye degeneracy (ratio=${degRes!!.axisExcitationRatio})",
            degRes.isDegenerate && degRes.axisExcitationRatio < 1e-2
        )
    }

    @Test
    fun linearVioInitializationRecoversMetricScaleAndDetectsConstantVelocityDegeneracy() {
        // Case 1: Excited 3D motion -> scale & gravity strictly observable!
        val excited = VisualInertial.simulateVioTrajectory(trueScaleMeters = 1.65, excitationAccel = 2.6)
        val resExcited = VisualInertial.solveMetricScaleAndGravity(
            bodyRotationsWorld = excited.bodyRotations,
            unitlessPositionsWorld = excited.unitlessPositions,
            preintegrations = excited.preintegrations,
            knownGravityWorld = null
        )
        assertNotNull(resExcited)
        resExcited!!
        assertTrue("Excited trajectory must have observable scale (cond=${resExcited.conditionNumber})", resExcited.isScaleObservable)
        assertTrue(
            "Excited VIO condition number must be in [1, 250) (got ${resExcited.conditionNumber})",
            resExcited.conditionNumber >= 1.0 && resExcited.conditionNumber < 250.0
        )
        assertEquals(1.65, resExcited.metricScale, 0.04)
        assertEquals(9.81, resExcited.gravityNorm, 0.15)
        assertTrue("Gravity vector should match (0,0,-9.81)", (resExcited.gravityWorld - Vec3(0.0, 0.0, -9.81)).norm() < 0.25)

        // Case 2: Zero acceleration (constant velocity!) -> metric scale becomes unobservable!
        val constVel = VisualInertial.simulateVioTrajectory(trueScaleMeters = 1.65, excitationAccel = 0.0)
        val resConst = VisualInertial.solveMetricScaleAndGravity(
            bodyRotationsWorld = constVel.bodyRotations,
            unitlessPositionsWorld = constVel.unitlessPositions,
            preintegrations = constVel.preintegrations,
            knownGravityWorld = null
        )
        assertNotNull(resConst)
        resConst!!
        assertFalse(
            "Constant-velocity motion must flag unobservable scale (cond=${resConst.conditionNumber}, scale=${resConst.metricScale})",
            resConst.isScaleObservable
        )
        assertTrue(
            "Constant-velocity condition number must exceed 250 (got ${resConst.conditionNumber})",
            resConst.conditionNumber > 250.0
        )
    }

    @Test
    fun linearVioInitializationWithKnownGravityRecoversMetricScaleForThreeAndFourKeyframes() {
        val trueScale = 1.65
        val excited = VisualInertial.simulateVioTrajectory(trueScaleMeters = trueScale, excitationAccel = 2.6)
        val gKnown = excited.trueGravityWorld

        // 4 keyframes (3 preintegrated intervals) with known gravity
        val res4 = VisualInertial.solveMetricScaleAndGravity(
            bodyRotationsWorld = excited.bodyRotations,
            unitlessPositionsWorld = excited.unitlessPositions,
            preintegrations = excited.preintegrations,
            knownGravityWorld = gKnown
        )
        assertNotNull(res4)
        res4!!
        assertTrue("Known-gravity 4-KF trajectory must be observable (cond=${res4.conditionNumber})", res4.isScaleObservable)
        assertTrue("Condition number must lie in [1, 250) (got ${res4.conditionNumber})", res4.conditionNumber >= 1.0 && res4.conditionNumber < 250.0)
        assertEquals(trueScale, res4.metricScale, 0.03)
        assertTrue("Residual RMS should be tiny (got ${res4.residualRmsMeters} m)", res4.residualRmsMeters < 0.03)
        assertEquals(4, res4.velocitiesWorld.size)

        // 3 keyframes (2 preintegrated intervals, matching Live VIO) with known gravity
        val res3 = VisualInertial.solveMetricScaleAndGravity(
            bodyRotationsWorld = excited.bodyRotations.take(3),
            unitlessPositionsWorld = excited.unitlessPositions.take(3),
            preintegrations = excited.preintegrations.take(2),
            knownGravityWorld = gKnown
        )
        assertNotNull(res3)
        res3!!
        assertTrue("Known-gravity 3-KF trajectory must be observable (cond=${res3.conditionNumber})", res3.isScaleObservable)
        assertTrue("Condition number must lie in [1, 250) (got ${res3.conditionNumber})", res3.conditionNumber >= 1.0 && res3.conditionNumber < 250.0)
        assertEquals(trueScale, res3.metricScale, 0.03)
        assertTrue("Residual RMS should be tiny (got ${res3.residualRmsMeters} m)", res3.residualRmsMeters < 0.03)
        assertEquals(3, res3.velocitiesWorld.size)

        // Constant velocity with known gravity must still be flagged unobservable!
        val constVel = VisualInertial.simulateVioTrajectory(trueScaleMeters = trueScale, excitationAccel = 0.0)
        val resConstKnownG = VisualInertial.solveMetricScaleAndGravity(
            bodyRotationsWorld = constVel.bodyRotations.take(3),
            unitlessPositionsWorld = constVel.unitlessPositions.take(3),
            preintegrations = constVel.preintegrations.take(2),
            knownGravityWorld = gKnown
        )
        assertNotNull(resConstKnownG)
        resConstKnownG!!
        assertFalse("Constant velocity with known gravity must remain unobservable", resConstKnownG.isScaleObservable)
        assertTrue("Constant velocity condition number must exceed 250 (got ${resConstKnownG.conditionNumber})", resConstKnownG.conditionNumber > 250.0)
    }

    @Test
    fun symmetricEigenAccessorsAndConditionNumbersFollowAscendingOrder() {
        val diag = arrayOf(
            doubleArrayOf(4.0, 0.0, 0.0, 0.0),
            doubleArrayOf(0.0, 0.01, 0.0, 0.0),
            doubleArrayOf(0.0, 0.0, 9.0, 0.0),
            doubleArrayOf(0.0, 0.0, 0.0, 1.0)
        )
        val eig = LinearAlgebra.jacobiSymmetricEigen(diag)
        assertEquals(0.01, eig.minEigenvalue(), 1e-12)
        assertEquals(1.0, eig.secondMinEigenvalue(), 1e-12)
        assertEquals(9.0, eig.maxEigenvalue(), 1e-12)
        assertEquals(30.0, eig.conditionNumber(), 1e-9)
        assertEquals(3.0, eig.homogeneousConditionNumber(), 1e-9)
    }
}
