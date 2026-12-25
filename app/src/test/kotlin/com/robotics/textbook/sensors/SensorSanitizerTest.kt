package com.robotics.textbook.sensors

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class SensorSanitizerTest {

    @Test
    fun dropsShortAndNonFiniteSensorArrays() {
        assertNull(SensorSanitizer.finiteVec3OrNull(null))
        assertNull(SensorSanitizer.finiteVec3OrNull(floatArrayOf(1f, 2f)))
        assertNull(SensorSanitizer.finiteVec3OrNull(floatArrayOf(Float.NaN, 0f, 9.81f)))
        assertNull(SensorSanitizer.finiteVec3OrNull(floatArrayOf(0f, Float.POSITIVE_INFINITY, 9.81f)))
        assertNull(SensorSanitizer.finiteVec3OrNull(floatArrayOf(0f, 0f, Float.NEGATIVE_INFINITY)))

        val valid = SensorSanitizer.finiteVec3OrNull(floatArrayOf(1.5f, -2.5f, 9.81f))
        assertNotNull(valid)
        assertEquals(1.5, valid!!.x, 1e-5)
        assertEquals(-2.5, valid.y, 1e-5)
        assertEquals(9.81, valid.z, 1e-4)

        // Uncalibrated offset = 3 bias slice
        assertNull(SensorSanitizer.finiteVec3OrNull(floatArrayOf(1f, 2f, 3f, 0.1f, Float.NaN, 0.2f), offset = 3))
        assertNotNull(SensorSanitizer.finiteVec3OrNull(floatArrayOf(1f, 2f, 3f, 0.1f, -0.2f, 0.3f), offset = 3))
    }

    @Test
    fun validatesRotationVectorAndMatrix9() {
        assertFalse(SensorSanitizer.isValidRotationVector(floatArrayOf(0f, 0f)))
        assertFalse(SensorSanitizer.isValidRotationVector(floatArrayOf(0f, 0f, 0f, Float.NaN)))
        assertTrue(SensorSanitizer.isValidRotationVector(floatArrayOf(0f, 0f, 0f, 1f)))
        assertTrue(SensorSanitizer.isValidRotationVector(floatArrayOf(0f, 0f, 0f)))

        assertFalse(SensorSanitizer.isFiniteMatrix9(FloatArray(8)))
        assertFalse(SensorSanitizer.isFiniteMatrix9(floatArrayOf(1f, 0f, 0f, 0f, Float.NaN, 0f, 0f, 0f, 1f)))
        assertTrue(SensorSanitizer.isFiniteMatrix9(floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f)))
    }

    @Test
    fun enforcesMonotonicTimestampsAndRateReset() {
        assertTrue(SensorSanitizer.isMonotonicTimestamp(0L, 1_000_000L))
        assertTrue(SensorSanitizer.isMonotonicTimestamp(1_000_000L, 2_000_000L))
        assertFalse(SensorSanitizer.isMonotonicTimestamp(2_000_000L, 2_000_000L))
        assertFalse(SensorSanitizer.isMonotonicTimestamp(2_000_000L, 1_500_000L))

        // After reset (prevTs == 0L), smoothHz preserves previous estimate instead of collapsing to 1 Hz
        assertEquals(100.0, SensorSanitizer.smoothHz(100.0, 0L, 50_000_000_000L), 1e-9)
        // Normal 100 Hz step (10 ms)
        assertEquals(100.0, SensorSanitizer.smoothHz(0.0, 1_000_000_000L, 1_010_000_000L), 1e-6)
    }
}
