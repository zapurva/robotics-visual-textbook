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
        val errDeg = (res.rCamFromBody.inverse() * trueRcb).log().norm() * 180.0 / PI
        assertTrue("Hand-eye R_CB error should be < 1e-3 deg (got $errDeg)", errDeg < 1e-3)
        assertTrue("RMS axis residual should be near zero", res.rmsAxisErrorDeg < 1e-3)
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
            resConst.isScaleObservable && abs(resConst.metricScale - 1.65) < 0.05
        )
    }
}
