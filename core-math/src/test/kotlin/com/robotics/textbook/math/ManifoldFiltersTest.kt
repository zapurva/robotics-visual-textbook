package com.robotics.textbook.math

import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class ManifoldFiltersTest {

    @Test
    fun mahonyAndEsEkfConvergeFromInitialAttitudeAndBiasError() {
        val trueR = SO3.exp(Vec3(0.45, -0.35, 0.90))
        val trueBias = Vec3(0.08, -0.06, 0.05) // substantial gyro bias (rad/s)
        val dipRad = 35.0 * PI / 180.0

        val accelBody = (trueR.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU) * 9.81
        val magBody = (trueR.inverse() * StaticAttitudeSolver.magRefEnu(dipRad)) * 48.0

        val mahony = MahonyComplementaryFilter(kp = 2.0, ki = 0.6)
        val ekf = ErrorStateEkf(
            gyroNoiseSigma = 0.015,
            biasWalkSigma = 0.02,
            accelMeasSigma = 0.08,
            magMeasSigma = 0.12
        )

        // Start both filters from identity with zero bias knowledge (large initial attitude + bias error)
        val dt = 0.01 // 100 Hz
        for (i in 0 until 1500) { // 15 seconds stationary with constant gyro bias
            mahony.step(trueBias, accelBody, magBody, dipRad, dt)
            ekf.predict(trueBias, dt)
            ekf.updateAccelerometer(accelBody)
            ekf.updateMagnetometer(magBody, dipRad)
        }

        val mahonyAttErrDeg = StaticAttitudeSolver.radToDeg((mahony.rotation boxminus trueR).norm())
        val mahonyBiasErr = (mahony.gyroBias - trueBias).norm()
        val ekfAttErrDeg = StaticAttitudeSolver.radToDeg((ekf.rotation boxminus trueR).norm())
        val ekfBiasErr = (ekf.gyroBias - trueBias).norm()

        assertTrue("Mahony attitude error too large: $mahonyAttErrDeg deg", mahonyAttErrDeg < 1.5)
        assertTrue("Mahony bias error too large: $mahonyBiasErr rad/s", mahonyBiasErr < 0.01)
        assertTrue("ES-EKF attitude error too large: $ekfAttErrDeg deg", ekfAttErrDeg < 1.0)
        assertTrue("ES-EKF bias error too large: $ekfBiasErr rad/s", ekfBiasErr < 0.005)
    }

    @Test
    fun disablingMagnetometerMakesYawUncertaintyGrowWhileTiltStaysBounded() {
        val trueR = SO3.IDENTITY
        val accelBody = StaticAttitudeSolver.GRAVITY_REF_ENU * 9.81

        val ekf = ErrorStateEkf(
            gyroNoiseSigma = 0.05,
            biasWalkSigma = 0.005,
            accelMeasSigma = 0.1,
            useMagnetometer = false
        )
        ekf.reset(
            initialRotation = trueR,
            initAttitudeSigmaRad = 0.03,
            initBiasSigmaRadPerSec = 0.01
        )

        val initialSigmas = ekf.worldAttitudeSigmasDeg()

        val dt = 0.01
        for (i in 0 until 1000) { // 10 seconds with gravity updates ONLY (no mag)
            ekf.predict(Vec3.ZERO, dt)
            ekf.updateAccelerometer(accelBody)
        }

        val finalSigmas = ekf.worldAttitudeSigmasDeg()

        // Roll & pitch remain tightly bounded by gravity
        assertTrue("Expected tight roll sigma, got ${finalSigmas.x}", finalSigmas.x < 2.0)
        assertTrue("Expected tight pitch sigma, got ${finalSigmas.y}", finalSigmas.y < 2.0)

        // Yaw uncertainty MUST grow significantly without magnetometer (unobservable DOF!)
        assertTrue(
            "Expected unbounded yaw sigma growth (${initialSigmas.z} -> ${finalSigmas.z})",
            finalSigmas.z > initialSigmas.z * 3.0 && finalSigmas.z > 8.0
        )

        // Verify spherical 3-sigma uncertainty ellipses lie on sphereRadius, close cleanly,
        // and elongate horizontally along yaw for +Y while staying tight for +Z.
        val rSphere = 1.03
        val upEllipse = ekf.uncertaintyEllipseOnSphere(Vec3.UNIT_Z, sphereRadius = rSphere)
        val fwdEllipse = ekf.uncertaintyEllipseOnSphere(Vec3.UNIT_Y, sphereRadius = rSphere)
        assertTrue(upEllipse.size == 37 && fwdEllipse.size == 37)
        for (pt in upEllipse + fwdEllipse) {
            assertTrue("Point off sphere radius: ${pt.norm()}", kotlin.math.abs(pt.norm() - rSphere) < 1e-12)
        }
        assertTrue((upEllipse.first() - upEllipse.last()).norm() < 1e-12)
        assertTrue((fwdEllipse.first() - fwdEllipse.last()).norm() < 1e-12)

        val fwdHorizSpan = fwdEllipse.maxOf { it.x } - fwdEllipse.minOf { it.x }
        val fwdVertSpan = fwdEllipse.maxOf { it.z } - fwdEllipse.minOf { it.z }
        assertTrue(
            "Expected horizontal yaw elongation >> vertical tilt span (horiz=$fwdHorizSpan, vert=$fwdVertSpan)",
            fwdHorizSpan > fwdVertSpan * 3.0
        )
    }

    @Test
    fun dynamicMultiAxisTrajectoryConvergesWithGyroBiasAndMaintainsPsdCovariance() {
        val trueBias = Vec3(0.06, -0.05, 0.04)
        val dipRad = 35.0 * PI / 180.0
        var trueR = SO3.exp(Vec3(0.35, -0.25, 0.7))

        val mahony = MahonyComplementaryFilter(kp = 2.0, ki = 0.6)
        val ekf = ErrorStateEkf(
            gyroNoiseSigma = 0.015,
            biasWalkSigma = 0.02,
            accelMeasSigma = 0.08,
            magMeasSigma = 0.12
        )

        val dt = 0.01 // 100 Hz
        for (i in 0 until 1500) { // 15 seconds of continuous 3-axis motion
            val t = i * dt
            val trueOmega = Vec3(
                1.2 * kotlin.math.sin(0.9 * t),
                -0.8 * kotlin.math.cos(1.1 * t),
                0.5 * kotlin.math.sin(0.7 * t)
            )
            trueR = (trueR boxplus (trueOmega * dt)).reorthogonalize()
            val measuredOmega = trueOmega + trueBias
            val accelBody = (trueR.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU) * 9.81
            val magBody = (trueR.inverse() * StaticAttitudeSolver.magRefEnu(dipRad)) * 48.0

            mahony.step(measuredOmega, accelBody, magBody, dipRad, dt)
            ekf.predict(measuredOmega, dt)
            ekf.updateAccelerometer(accelBody)
            ekf.updateMagnetometer(magBody, dipRad)

            if (i % 250 == 0) {
                val pb = ekf.bodyAttitudeCov()
                assertTrue("Covariance symmetry violated", (pb - pb.transpose()).frobeniusNormSq() < 1e-20)
                val eig = LinearAlgebra.jacobiSymmetricEigen3x3(pb)
                assertTrue("Covariance lost positive definiteness: l2=${eig.l2}", eig.l2 > 0.0)
            }
        }

        val mahonyAttErrDeg = StaticAttitudeSolver.radToDeg((mahony.rotation boxminus trueR).norm())
        val ekfAttErrDeg = StaticAttitudeSolver.radToDeg((ekf.rotation boxminus trueR).norm())
        val ekfBiasErr = (ekf.gyroBias - trueBias).norm()

        assertTrue("Dynamic Mahony attitude error too large: $mahonyAttErrDeg deg", mahonyAttErrDeg < 2.0)
        assertTrue("Dynamic ES-EKF attitude error too large: $ekfAttErrDeg deg", ekfAttErrDeg < 1.5)
        assertTrue("Dynamic ES-EKF bias error too large: $ekfBiasErr rad/s", ekfBiasErr < 0.008)
    }

    @Test
    fun esEkfTransitionMeasurementAndResetJacobiansMatchFiniteDifferences() {
        // 1. Verify Fx_{theta,theta} = dR^T (NOT dR!) under large non-zero angular velocity
        val omega = Vec3(1.2, -0.8, 0.5)
        val dt = 0.25 // large rotation so dR != dR^T by a huge margin
        val dR = SO3.exp(omega * dt)
        val r0 = SO3.exp(Vec3(0.3, -0.4, 0.6))

        val ekf = ErrorStateEkf(gyroNoiseSigma = 0.0, biasWalkSigma = 0.0)
        ekf.reset(initialRotation = r0, initAttitudeSigmaRad = 0.1, initBiasSigmaRadPerSec = 0.0)
        // Make P_theta anisotropic via one accel update so rotating by dR^T vs dR is unambiguous
        ekf.updateAccelerometer((r0.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU) * 9.81)
        val pBefore = ekf.bodyAttitudeCov()

        ekf.predict(omega, dt)
        val pAfter = ekf.bodyAttitudeCov()
        val expectedP = dR.matrix.transpose() * pBefore * dR.matrix
        val wrongSignP = dR.matrix * pBefore * dR.matrix.transpose()

        assertTrue(
            "Predicted covariance should match dR^T P dR",
            (pAfter - expectedP).frobeniusNormSq() < 1e-12
        )
        assertTrue(
            "Test must distinguish dR^T from wrong-sign dR",
            (pAfter - wrongSignP).frobeniusNormSq() > 1e-6
        )

        // 2. Verify measurement Jacobian H_theta = [v_hat]_x via finite differences
        val refW = StaticAttitudeSolver.magRefEnu(35.0 * PI / 180.0)
        val vHat = r0.inverse() * refW
        val hAnalytic = vHat.hat()
        val eps = 1e-7
        val basis = arrayOf(Vec3.UNIT_X, Vec3.UNIT_Y, Vec3.UNIT_Z)
        for (k in 0..2) {
            val vPlus = (r0 boxplus (basis[k] * eps)).inverse() * refW
            val vMinus = (r0 boxplus (basis[k] * -eps)).inverse() * refW
            val fdCol = (vPlus - vMinus) / (2.0 * eps)
            val analyticCol = hAnalytic * basis[k]
            assertTrue("H_theta column $k mismatch: fd=$fdCol analytic=$analyticCol", (fdCol - analyticCol).norm() < 1e-7)
        }

        // 3. Verify ES-EKF reset Jacobian G_theta = Jr(deltaHat) ~ I - 0.5 [deltaHat]_x
        val deltaHat = Vec3(0.02, -0.015, 0.01)
        val rPlus = r0 boxplus deltaHat
        val gApprox = Mat3.IDENTITY - deltaHat.hat() * 0.5
        val gExact = SO3.rightJacobian(deltaHat)
        for (k in 0..2) {
            val perturb = basis[k] * 1e-6
            val resetDelta = (r0 boxplus (deltaHat + perturb)) boxminus rPlus
            assertTrue((resetDelta - (gExact * perturb)).norm() < 1e-11)
            assertTrue((resetDelta - (gApprox * perturb)).norm() < 1e-9)
        }
    }

    @Test
    fun accelShockGateProtectsEsEkfDuringLinearAccelerationSpike() {
        val trueR = SO3.IDENTITY
        val ekf = ErrorStateEkf(accelGateEnabled = true, accelGateThresholdMs2 = 1.8)
        ekf.reset(initialRotation = trueR, initAttitudeSigmaRad = 0.05)

        // Apply a violent sideways linear acceleration spike (15 m/s^2 along +X!)
        val shockAccel = Vec3(15.0, 0.0, 9.81)
        ekf.predict(Vec3.ZERO, 0.01)
        ekf.updateAccelerometer(shockAccel)

        assertTrue("Expected accel shock to be gated out", ekf.accelGatedOut)
        val errDeg = StaticAttitudeSolver.radToDeg((ekf.rotation boxminus trueR).norm())
        assertTrue("Expected zero attitude corruption under gated shock, got $errDeg deg", errDeg < 0.01)
    }

    @Test
    fun exactRightJacobianCouplingInPredictMatchesFiniteDifference() {
        val omega = Vec3(1.5, -1.2, 0.9)
        val dt = 0.4 // large ||omega * dt|| ~ 0.85 rad so Jr(omega*dt) differs substantially from I
        val phi = omega * dt
        val jr = SO3.rightJacobian(phi)
        val expectedFtb = jr * (-dt)

        // Compare P_{theta,theta} propagated purely from initial isotropic bias variance sigma_b^2 I
        val sigmaB = 1.0
        val ekf = ErrorStateEkf(gyroNoiseSigma = 0.0, biasWalkSigma = 0.0)
        ekf.reset(
            initialRotation = SO3.IDENTITY,
            initAttitudeSigmaRad = 0.0,
            initBiasSigmaRadPerSec = sigmaB
        )
        ekf.predict(omega, dt)
        val pThetaAfter = ekf.bodyAttitudeCov()
        val expectedPTheta = (expectedFtb * expectedFtb.transpose()) * (sigmaB * sigmaB)
        val firstOrderApproxP = Mat3.IDENTITY * (dt * dt * sigmaB * sigmaB)

        assertTrue(
            "Expected P_theta from bias propagation to match Jr(omega*dt) * Jr(omega*dt)^T * dt^2 * sigma_b^2",
            (pThetaAfter - expectedPTheta).frobeniusNormSq() < 1e-12
        )
        assertTrue(
            "Test must distinguish exact Jr(omega*dt) from first-order I_3 approximation",
            (pThetaAfter - firstOrderApproxP).frobeniusNormSq() > 1e-4
        )
    }

    @Test
    fun yawOnlyMagDecouplesTiltFromMagneticDipAnomaliesWhileConvergingYaw() {
        val trueR = SO3.fromEulerZYX(roll = 0.25, pitch = -0.18, yaw = 0.85)
        val trueDip = 35.0 * PI / 180.0
        val disturbedDip = 78.0 * PI / 180.0 // extreme ferromagnetic desk vertical dip distortion!

        val accelBody = (trueR.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU) * 9.81
        val disturbedMagBody = (trueR.inverse() * StaticAttitudeSolver.magRefEnu(disturbedDip)) * 55.0

        // Start with exact roll/pitch but 35 deg yaw error
        val initR = SO3.fromEulerZYX(roll = 0.25, pitch = -0.18, yaw = 0.85 - 0.6)
        val ekfYawOnly = ErrorStateEkf(
            gyroNoiseSigma = 0.005,
            biasWalkSigma = 0.0,
            accelMeasSigma = 0.08,
            magMeasSigma = 0.12,
            magYawOnly = true
        )
        val ekfFull3d = ErrorStateEkf(
            gyroNoiseSigma = 0.005,
            biasWalkSigma = 0.0,
            accelMeasSigma = 0.08,
            magMeasSigma = 0.12,
            magYawOnly = false
        )
        val mahonyYawOnly = MahonyComplementaryFilter(kp = 2.0, ki = 0.0, magYawOnly = true)

        ekfYawOnly.reset(initialRotation = initR, initAttitudeSigmaRad = 0.3, initBiasSigmaRadPerSec = 0.0)
        ekfFull3d.reset(initialRotation = initR, initAttitudeSigmaRad = 0.3, initBiasSigmaRadPerSec = 0.0)
        mahonyYawOnly.reset(initialRotation = initR)

        val dt = 0.02
        for (i in 0 until 400) {
            ekfYawOnly.predict(Vec3.ZERO, dt)
            ekfYawOnly.updateAccelerometer(accelBody, dtSec = dt)
            ekfYawOnly.updateMagnetometer(disturbedMagBody, trueDip)

            ekfFull3d.predict(Vec3.ZERO, dt)
            ekfFull3d.updateAccelerometer(accelBody, dtSec = dt)
            ekfFull3d.updateMagnetometer(disturbedMagBody, trueDip)

            mahonyYawOnly.step(Vec3.ZERO, accelBody, disturbedMagBody, trueDip, dt)
        }

        val yawOnlyEuler = ekfYawOnly.rotation.toEulerZYX()
        val full3dEuler = ekfFull3d.rotation.toEulerZYX()
        val mahonyEuler = mahonyYawOnly.rotation.toEulerZYX()

        // Yaw-only EKF & Mahony converge yaw cleanly with virtually zero roll/pitch leakage
        val yawOnlyTiltErr = kotlin.math.hypot(yawOnlyEuler.roll - 0.25, yawOnlyEuler.pitch + 0.18)
        val full3dTiltErr = kotlin.math.hypot(full3dEuler.roll - 0.25, full3dEuler.pitch + 0.18)
        val mahonyTiltErr = kotlin.math.hypot(mahonyEuler.roll - 0.25, mahonyEuler.pitch + 0.18)

        assertTrue("Yaw-only ES-EKF leaked mag dip into tilt: $yawOnlyTiltErr rad", yawOnlyTiltErr < 1e-4)
        assertTrue("Yaw-only ES-EKF failed to converge yaw: ${yawOnlyEuler.yaw}", kotlin.math.abs(yawOnlyEuler.yaw - 0.85) < 0.02)
        assertTrue("Full-3D ES-EKF should exhibit significant tilt corruption under dip anomaly: $full3dTiltErr rad", full3dTiltErr > 0.05)
        assertTrue("Yaw-only Mahony leaked mag dip into tilt: $mahonyTiltErr rad", mahonyTiltErr < 1e-3)
        assertTrue("Yaw-only Mahony failed to converge yaw: ${mahonyEuler.yaw}", kotlin.math.abs(mahonyEuler.yaw - 0.85) < 0.05)
    }

    @Test
    fun dtNormalizedAccelUpdateKeepsSteadyStateCovarianceConsistentAcrossRates() {
        val accelBody = StaticAttitudeSolver.GRAVITY_REF_ENU * 9.81

        val ekf50 = ErrorStateEkf(gyroNoiseSigma = 0.02, biasWalkSigma = 0.0, accelMeasSigma = 0.12, useMagnetometer = false)
        val ekf400 = ErrorStateEkf(gyroNoiseSigma = 0.02, biasWalkSigma = 0.0, accelMeasSigma = 0.12, useMagnetometer = false)
        ekf50.reset(initAttitudeSigmaRad = 0.2, initBiasSigmaRadPerSec = 0.0)
        ekf400.reset(initAttitudeSigmaRad = 0.2, initBiasSigmaRadPerSec = 0.0)

        // Run both for 5 seconds of simulated time: 50 Hz (250 steps) vs 400 Hz (2000 steps)
        for (i in 0 until 250) {
            ekf50.predict(Vec3.ZERO, 0.02)
            ekf50.updateAccelerometer(accelBody, dtSec = 0.02)
        }
        for (i in 0 until 2000) {
            ekf400.predict(Vec3.ZERO, 0.0025)
            ekf400.updateAccelerometer(accelBody, dtSec = 0.0025)
        }

        val s50 = ekf50.worldAttitudeSigmasDeg().x
        val s400 = ekf400.worldAttitudeSigmasDeg().x
        val relDiff = kotlin.math.abs(s50 - s400) / s50
        assertTrue("Expected rate-invariant tilt sigma across 50 Hz ($s50°) and 400 Hz ($s400°), relDiff=$relDiff", relDiff < 0.08)
    }
}
