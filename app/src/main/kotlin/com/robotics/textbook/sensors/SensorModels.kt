package com.robotics.textbook.sensors

import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3

enum class ImuSensorChannel {
    ACCEL,
    GYRO,
    MAG,
    ROTATION_VECTOR
}

data class Vec3Sample(
    val timestampNs: Long,
    val value: Vec3
)

/**
 * Snapshot of current IMU, magnetometer, and reference attitude state for UI & 3D rendering.
 */
data class SensorSnapshot(
    val accel: Vec3 = Vec3(0.0, 0.0, 9.81),
    val gyro: Vec3 = Vec3.ZERO,
    val mag: Vec3 = Vec3(0.0, 25.0, -40.0),
    val worldRotation: SO3 = SO3.IDENTITY,
    val accelHz: Double = 0.0,
    val gyroHz: Double = 0.0,
    val magHz: Double = 0.0,
    val accelHistory: List<Vec3> = emptyList(),
    val gyroHistory: List<Vec3> = emptyList(),
    val magHistory: List<Vec3> = emptyList(),
    val hasAccel: Boolean = false,
    val hasGyro: Boolean = false,
    val hasMag: Boolean = false,
    val hasRotVec: Boolean = false,
    val hasReceivedAccel: Boolean = false,
    val hasReceivedGyro: Boolean = false,
    val hasReceivedMag: Boolean = false
)

/** Fixed-capacity ring buffer for smooth oscilloscope plots without GC churn. */
class Vec3RingBuffer(private val capacity: Int) {
    private val data = Array(capacity) { Vec3.ZERO }
    private var head = 0
    private var size = 0

    @Synchronized
    fun add(v: Vec3) {
        data[head] = v
        head = (head + 1) % capacity
        if (size < capacity) size++
    }

    @Synchronized
    fun snapshot(): List<Vec3> {
        val result = ArrayList<Vec3>(size)
        val start = if (size == capacity) head else 0
        for (i in 0 until size) {
            result.add(data[(start + i) % capacity])
        }
        return result
    }

    @Synchronized
    fun clear() {
        head = 0
        size = 0
    }
}
