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

    @Test
    fun pnpHuberCostHistoryDescendsMonotonicallyAndMatchesFiniteDifferenceJacobian() {
        val landmarks = EpipolarGeometry.generateMultiDepthScene()
        val truePose = SE3(SO3.exp(Vec3(0.10, -0.20, 0.06)), Vec3(0.3, -0.15, 0.5))
        val initPose = SE3(SO3.exp(Vec3(0.22, -0.04, -0.08)), Vec3(-0.1, 0.2, 0.85))
        val pairs = landmarks.mapNotNull { pw ->
            val uv = testK.projectWorld(pw, truePose) ?: return@mapNotNull null
            pw to uv
        }.toMutableList()
        for (i in 0 until pairs.size step 5) {
            pairs[i] = pairs[i].first to (pairs[i].second + Vec2(55.0, -45.0))
        }

        val huber = VisualInertial.solvePnPSe3(
            worldPoints = pairs.map { it.first },
            imagePixels = pairs.map { it.second },
            k = testK,
            initialPoseCW = initPose,
            huberDeltaPx = 2.0
        )
        assertEquals(huber.costHistory.size, huber.rmsHistory.size)
        for (i in 1 until huber.costHistory.size) {
            assertTrue(
                "Huber objective costHistory must descend monotonically (${huber.costHistory[i - 1]} -> ${huber.costHistory[i]})",
                huber.costHistory[i] <= huber.costHistory[i - 1] + 1e-12
            )
        }

        // Finite-difference check on 2x6 SE(3) left-perturbation PnP Jacobian (including non-zero skew)
        val kSkew = testK.copy(skew = 8.0)
        val pw = Vec3(0.42, -0.31, 2.75)
        val pc = truePose * pw
        val x = pc.x; val y = pc.y; val z = pc.z
        val invZ = 1.0 / z; val invZ2 = invZ * invZ
        val j0 = doubleArrayOf(
            kSkew.fx * invZ,
            kSkew.skew * invZ,
            -(kSkew.fx * x + kSkew.skew * y) * invZ2,
            -kSkew.fx * x * y * invZ2 - kSkew.skew * (1.0 + y * y * invZ2),
            kSkew.fx + kSkew.fx * x * x * invZ2 + kSkew.skew * x * y * invZ2,
            (-kSkew.fx * y + kSkew.skew * x) * invZ
        )
        val j1 = doubleArrayOf(
            0.0,
            kSkew.fy * invZ,
            -kSkew.fy * y * invZ2,
            -kSkew.fy - kSkew.fy * y * y * invZ2,
            kSkew.fy * x * y * invZ2,
            kSkew.fy * x * invZ
        )
        val eps = 1e-6
        for (idx in 0 until 6) {
            val dPlus = DoubleArray(6).also { it[idx] = eps }
            val dMinus = DoubleArray(6).also { it[idx] = -eps }
            val pPlus = SE3.exp(Twist6(Vec3(dPlus[0], dPlus[1], dPlus[2]), Vec3(dPlus[3], dPlus[4], dPlus[5]))) * truePose
            val pMinus = SE3.exp(Twist6(Vec3(dMinus[0], dMinus[1], dMinus[2]), Vec3(dMinus[3], dMinus[4], dMinus[5]))) * truePose
            val fd = (kSkew.projectWorld(pw, pPlus)!! - kSkew.projectWorld(pw, pMinus)!!) / (2.0 * eps)
            assertEquals("PnP j0[$idx] mismatch", fd.x, j0[idx], 1e-4)
            assertEquals("PnP j1[$idx] mismatch", fd.y, j1[idx], 1e-4)
        }
    }

    @Test
    fun allFiveForsterBiasJacobiansMatchCentralFiniteDifferencesAndResetClearsState() {
        val dt = 0.01
        val steps = 40
        fun runPreint(bg: Vec3, ba: Vec3): ImuPreintegration {
            val p = ImuPreintegrator(biasGyro = bg, biasAccel = ba)
            for (i in 0 until steps) {
                val t = i * dt
                val omega = Vec3(0.5 * kotlin.math.sin(2.5 * t), -0.35 * kotlin.math.cos(3.0 * t), 0.7)
                val accel = Vec3(1.2 * kotlin.math.cos(2.0 * t), -0.9 * kotlin.math.sin(2.5 * t), 9.81 + 0.6 * kotlin.math.sin(3.5 * t))
                p.integrate(omega, accel, dt)
            }
            return p.snapshot()
        }

        val nom = runPreint(Vec3.ZERO, Vec3.ZERO)
        val eps = 1e-6
        val basis = listOf(Vec3.UNIT_X, Vec3.UNIT_Y, Vec3.UNIT_Z)

        for (col in 0 until 3) {
            val e = basis[col]
            val plusBg = runPreint(e * eps, Vec3.ZERO)
            val minusBg = runPreint(e * -eps, Vec3.ZERO)
            val fdRbg = ((nom.deltaR.inverse() * plusBg.deltaR).log() - (nom.deltaR.inverse() * minusBg.deltaR).log()) / (2.0 * eps)
            val fdVbg = (plusBg.deltaV - minusBg.deltaV) / (2.0 * eps)
            val fdPbg = (plusBg.deltaP - minusBg.deltaP) / (2.0 * eps)

            val plusBa = runPreint(Vec3.ZERO, e * eps)
            val minusBa = runPreint(Vec3.ZERO, e * -eps)
            val fdVba = (plusBa.deltaV - minusBa.deltaV) / (2.0 * eps)
            val fdPba = (plusBa.deltaP - minusBa.deltaP) / (2.0 * eps)

            val colRbg = when (col) { 0 -> nom.jRbg.col0(); 1 -> nom.jRbg.col1(); else -> nom.jRbg.col2() }
            val colVbg = when (col) { 0 -> nom.jVbg.col0(); 1 -> nom.jVbg.col1(); else -> nom.jVbg.col2() }
            val colPbg = when (col) { 0 -> nom.jPbg.col0(); 1 -> nom.jPbg.col1(); else -> nom.jPbg.col2() }
            val colVba = when (col) { 0 -> nom.jVba.col0(); 1 -> nom.jVba.col1(); else -> nom.jVba.col2() }
            val colPba = when (col) { 0 -> nom.jPba.col0(); 1 -> nom.jPba.col1(); else -> nom.jPba.col2() }

            assertTrue("jRbg col $col mismatch: ${(colRbg - fdRbg).norm()}", (colRbg - fdRbg).norm() < 1e-5)
            assertTrue("jVbg col $col mismatch: ${(colVbg - fdVbg).norm()}", (colVbg - fdVbg).norm() < 1e-4)
            assertTrue("jPbg col $col mismatch: ${(colPbg - fdPbg).norm()}", (colPbg - fdPbg).norm() < 1e-4)
            assertTrue("jVba col $col mismatch: ${(colVba - fdVba).norm()}", (colVba - fdVba).norm() < 1e-5)
            assertTrue("jPba col $col mismatch: ${(colPba - fdPba).norm()}", (colPba - fdPba).norm() < 1e-5)
        }

        // Verify ImuPreintegrator.reset() clears all accumulated state and Jacobians
        val pre = ImuPreintegrator()
        pre.integrate(Vec3(0.4, -0.3, 0.5), Vec3(1.0, -2.0, 9.81), 0.02)
        pre.reset()
        val after = pre.snapshot()
        assertEquals(0, after.sampleCount)
        assertEquals(0.0, after.dtTotal, 1e-15)
        assertEquals(0.0, (after.deltaR.matrix - Mat3.IDENTITY).frobeniusNormSq(), 1e-15)
        assertEquals(0.0, after.deltaV.norm(), 1e-15)
        assertEquals(0.0, after.deltaP.norm(), 1e-15)
        assertEquals(0.0, after.jRbg.frobeniusNormSq(), 1e-15)
        assertEquals(0.0, after.jVbg.frobeniusNormSq(), 1e-15)
        assertEquals(0.0, after.jVba.frobeniusNormSq(), 1e-15)
        assertEquals(0.0, after.jPbg.frobeniusNormSq(), 1e-15)
        assertEquals(0.0, after.jPba.frobeniusNormSq(), 1e-15)
    }

    @Test
    fun handEyeFiltersNearPiRotationsSafely() {
        val trueRcb = SO3.exp(Vec3(0.3, -0.8, 0.9))
        val goodBodyRots = listOf(
            SO3.exp(Vec3(0.4, 0.1, -0.15)),
            SO3.exp(Vec3(-0.15, 0.45, 0.2)),
            SO3.exp(Vec3(0.1, -0.2, 0.42))
        )
        // Add a near-pi pair with opposite log sign (which would corrupt Wahba if unfiltered!)
        val nearPiRb = SO3.exp(Vec3(0.0, 0.0, PI - 0.02))
        val nearPiRc = trueRcb * nearPiRb * trueRcb.inverse()
        val pairs = goodBodyRots.map { rb -> (trueRcb * rb * trueRcb.inverse()) to rb } + (nearPiRc to nearPiRb)

        val res = VisualInertial.calibrateCameraImuRotation(pairs)
        assertNotNull(res)
        assertEquals("Near-pi pair should be filtered out", 3, res!!.pairCount)
        val errDeg = (res.rCamFromBody.inverse() * trueRcb).log().norm() * 180.0 / PI
        assertTrue("Hand-eye error should remain tiny (got $errDeg deg)", errDeg < 1e-3)
    }

    @Test
    fun preintegrationCovarianceIsSymmetricPositiveDefiniteAndClearsOnReset() {
        val sigmaG = 0.01
        val sigmaA = 0.1
        val pre = ImuPreintegrator(gyroNoiseDensity = sigmaG, accelNoiseDensity = sigmaA)
        val dt = 0.01
        val steps = 50
        for (i in 0 until steps) {
            pre.integrate(Vec3(0.3, -0.2, 0.5), Vec3(0.8, -0.4, 9.81), dt)
        }
        val snap = pre.snapshot()
        assertEquals(81, snap.covariance9x9.size)

        // Symmetry check
        for (r in 0 until 9) {
            for (c in 0 until 9) {
                assertEquals(snap.covAt(r, c), snap.covAt(c, r), 1e-12)
            }
        }

        // All eigenvalues must be strictly positive (SPD)
        val covMat = Array(9) { r -> DoubleArray(9) { c -> snap.covAt(r, c) } }
        val eig = LinearAlgebra.jacobiSymmetricEigen(covMat)
        assertTrue("Smallest eigenvalue must be > 0 (got ${eig.minEigenvalue()})", eig.minEigenvalue() > 0.0)

        // Rotation diagonal variance should be ~ sigma_g^2 * T
        val totalT = steps * dt
        assertEquals(sigmaG * sigmaG * totalT, snap.covAt(0, 0), 1e-4)

        // Reset zeroes covariance completely
        pre.reset()
        val after = pre.snapshot()
        assertTrue(after.covariance9x9.all { it == 0.0 })
    }

    @Test
    fun midpointPreintegrationImprovesAccuracyOverEulerOnCurvedMotion() {
        // Constant angular acceleration omega(t) = [0, 0, alpha * t], exact angle theta(T) = 0.5 * alpha * T^2
        val alpha = 1.6
        val totalT = 1.0
        val steps = 20
        val dt = totalT / steps
        val euler = ImuPreintegrator(useMidpoint = false)
        val midpoint = ImuPreintegrator(useMidpoint = true)
        val accel = Vec3(0.0, 0.0, 9.81)

        // Feed the exact same sample stream omega(t_k) to both integrators
        for (i in 1..steps) {
            val omega = Vec3(0.0, 0.0, alpha * i * dt)
            euler.integrate(omega, accel, dt)
            midpoint.integrate(omega, accel, dt)
        }
        val trueTheta = 0.5 * alpha * totalT * totalT
        val eulerErr = kotlin.math.abs(euler.snapshot().deltaR.log().z - trueTheta)
        val midErr = kotlin.math.abs(midpoint.snapshot().deltaR.log().z - trueTheta)
        assertTrue("RK2 midpoint error ($midErr) must beat Euler ($eulerErr)", midErr < eulerErr * 0.25)
    }

    @Test
    fun vioLinearScaleRecoveryHandlesNonZeroCameraImuLeverArm() {
        val sim = VisualInertial.simulateVioTrajectory(
            trueScaleMeters = 1.4,
            excitationAccel = 2.6
        )
        val leverArm = Vec3(0.08, -0.05, 0.03) // 10 cm camera-to-IMU offset
        // Visual SfM observes camera center p_{WC_k} = p_{WB_k} + R_{WB_k} * p_{BC}, scaled by 1/s
        val camUnitless = sim.truePositionsMeters.indices.map { k ->
            val pCamMetric = sim.truePositionsMeters[k] + sim.bodyRotations[k] * leverArm
            pCamMetric * (1.0 / sim.trueScaleMeters)
        }

        // Without lever arm compensation, scale is biased; WITH lever arm, exact scale & gravity are recovered!
        val withLever = VisualInertial.solveMetricScaleAndGravity(
            bodyRotationsWorld = sim.bodyRotations,
            unitlessPositionsWorld = camUnitless,
            preintegrations = sim.preintegrations,
            knownGravityWorld = null,
            leverArmBodyToCam = leverArm
        )
        assertNotNull(withLever)
        assertEquals(sim.trueScaleMeters, withLever!!.metricScale, 0.02)
        assertEquals(9.81, withLever.gravityNorm, 0.08)
        assertTrue(withLever.isScaleObservable)
    }
}
