package com.robotics.textbook.sensors

import com.robotics.textbook.math.Vec3

/**
 * Pure-Kotlin sensor input sanitization and rate estimation helpers shared by [ImuSensorHub]
 * and unit-tested directly under `:app:testDebugUnitTest`.
 */
object SensorSanitizer {

    /** Returns a finite [Vec3] from the first 3 elements of [values], or null if short or non-finite. */
    fun finiteVec3OrNull(values: FloatArray?, offset: Int = 0): Vec3? {
        if (values == null || values.size < offset + 3) return null
        val x = values[offset]
        val y = values[offset + 1]
        val z = values[offset + 2]
        if (!x.isFinite() || !y.isFinite() || !z.isFinite()) return null
        return Vec3(x.toDouble(), y.toDouble(), z.toDouble())
    }

    /** Validates that a rotation vector has >= 3 elements and all quaternion components (up to 4) are finite. */
    fun isValidRotationVector(values: FloatArray?): Boolean {
        if (values == null || values.size < 3) return false
        val count = minOf(values.size, 4)
        for (i in 0 until count) {
            if (!values[i].isFinite()) return false
        }
        return true
    }

    /** Validates that a 3x3 rotation matrix buffer contains only finite values. */
    fun isFiniteMatrix9(m: FloatArray): Boolean {
        if (m.size < 9) return false
        for (i in 0 until 9) {
            if (!m[i].isFinite()) return false
        }
        return true
    }

    /** Returns true if [currTs] advances strictly monotonically from [prevTs] (or if [prevTs] == 0). */
    fun isMonotonicTimestamp(prevTs: Long, currTs: Long): Boolean =
        prevTs == 0L || currTs > prevTs

    /** Exponentially smoothed sensor sampling rate (Hz), ignoring non-monotonic or reset gaps. */
    fun smoothHz(prevHz: Double, prevTs: Long, currTs: Long): Double {
        if (prevTs == 0L || currTs <= prevTs) return prevHz
        val dtSec = (currTs - prevTs) * 1e-9
        val instHz = (1.0 / dtSec).coerceIn(1.0, 2000.0)
        return if (prevHz == 0.0) instHz else 0.9 * prevHz + 0.1 * instHz
    }
}
