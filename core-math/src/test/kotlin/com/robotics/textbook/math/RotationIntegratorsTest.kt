package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

class RotationIntegratorsTest {

    @Test
    fun singleAxisMotionIsExactEvenUnderHeavyDecimation() {
        val engine = Chapter2ManifoldEngine().apply { decimationFactor = 40 }
        val axis = Vec3(0.3, -0.7, 0.6).normalized()
        val dt = 0.0025 // 400 Hz
        var state = ManifoldLabState()

        // Time-varying speed along a single fixed axis (commuting rotations)
        for (i in 0 until 400) {
            val speed = 1.0 + 0.5 * sin(i * 0.05)
            state = engine.step(axis * speed, dt)
            // Because rotations about a single axis commute, decimation produces zero coning error
            // at every intermediate sample as well as on window boundaries!
            assertEquals(
                "Expected zero coning error at step $i",
                0.0,
                state.coningGeodesicErrorRad,
                1e-11
            )
        }

        assertTrue(state.orthogonalityError < 1e-12)
    }

    @Test
    fun coningMotionExhibitsGenuineNonCommutativityErrorUnderDecimation() {
        val engine = Chapter2ManifoldEngine().apply { decimationFactor = 40 }
        val dt = 0.0025 // 400 Hz -> 40x decimation = 10 Hz (100 ms window)
        val freq = 2.0 * PI * 1.5 // 1.5 Hz circular coning
        val amp = 3.0 // rad/s
        var state = ManifoldLabState()

        for (i in 0 until 800) { // 2 seconds
            val t = i * dt
            val omega = Vec3(amp * cos(freq * t), amp * sin(freq * t), 0.0)
            state = engine.step(omega, dt)
        }

        // Non-commuting multi-axis motion must create substantial BCH coning divergence (~7.4 deg)
        assertTrue(
            "Expected significant coning error, got ${state.coningGeodesicErrorRad} rad",
            state.coningGeodesicErrorRad > 0.10
        )
    }

    @Test
    fun eulerDivergesFromSo3NearGimbalLockPitch90Deg() {
        val engine = Chapter2ManifoldEngine()
        val dt = 0.005 // 200 Hz

        // Pure pitch past +90 deg (to ~115 deg): SO(3) rotates smoothly over the pole,
        // while the ZYX Euler chart stalls at the theta = +pi/2 gimbal-lock boundary.
        var state = ManifoldLabState()
        for (i in 0 until 200) {
            state = engine.step(Vec3(0.0, 2.0, 0.0), dt)
        }

        assertTrue(
            "Expected major Euler divergence crossing pitch=90 deg, got ${state.eulerGeodesicErrorRad} rad",
            state.eulerGeodesicErrorRad > 0.3
        )
    }

    @Test
    fun detectsAntipodalJumpPastPiRadians() {
        val engine = Chapter2ManifoldEngine()
        val dt = 0.01
        var state = ManifoldLabState()
        // Rotate 220 degrees about +Z (> 180 deg = pi)
        for (i in 0 until 200) {
            state = engine.step(Vec3(0.0, 0.0, 2.0), dt)
        }
        assertTrue("Expected at least 1 antipodal jump across ||phi|| = pi", state.antipodalJumpCount >= 1)
    }
}
