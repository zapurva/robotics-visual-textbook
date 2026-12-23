package com.robotics.textbook.math

import kotlin.math.sqrt

/**
 * Immutable 3D Euclidean vector in R^3.
 */
data class Vec3(val x: Double, val y: Double, val z: Double) {

    operator fun plus(other: Vec3) = Vec3(x + other.x, y + other.y, z + other.z)

    operator fun minus(other: Vec3) = Vec3(x - other.x, y - other.y, z - other.z)

    operator fun unaryMinus() = Vec3(-x, -y, -z)

    operator fun times(s: Double) = Vec3(x * s, y * s, z * s)

    operator fun div(s: Double) = Vec3(x / s, y / s, z / s)

    infix fun dot(other: Vec3): Double = x * other.x + y * other.y + z * other.z

    infix fun cross(other: Vec3): Vec3 = Vec3(
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x
    )

    fun normSq(): Double = x * x + y * y + z * z

    fun norm(): Double = sqrt(normSq())

    fun normalized(eps: Double = 1e-12): Vec3 {
        val n = norm()
        return if (n > eps) this / n else ZERO
    }

    /**
     * Hat operator [v]_x mapping R^3 -> so(3) (skew-symmetric 3x3 matrix)
     * such that v.hat() * u == v cross u.
     */
    fun hat(): Mat3 = Mat3(
        0.0, -z, y,
        z, 0.0, -x,
        -y, x, 0.0
    )

    /** Outer product v * u^T. */
    fun outer(other: Vec3): Mat3 = Mat3(
        x * other.x, x * other.y, x * other.z,
        y * other.x, y * other.y, y * other.z,
        z * other.x, z * other.y, z * other.z
    )

    companion object {
        val ZERO = Vec3(0.0, 0.0, 0.0)
        val UNIT_X = Vec3(1.0, 0.0, 0.0)
        val UNIT_Y = Vec3(0.0, 1.0, 0.0)
        val UNIT_Z = Vec3(0.0, 0.0, 1.0)
    }
}

operator fun Double.times(v: Vec3): Vec3 = v * this
