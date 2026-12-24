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

        // Verify spherical 3-sigma uncertainty ellipses generate cleanly
        val upEllipse = ekf.uncertaintyEllipseOnSphere(Vec3.UNIT_Z)
        val fwdEllipse = ekf.uncertaintyEllipseOnSphere(Vec3.UNIT_Y)
        assertTrue(upEllipse.size == 37 && fwdEllipse.size == 37)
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
}
