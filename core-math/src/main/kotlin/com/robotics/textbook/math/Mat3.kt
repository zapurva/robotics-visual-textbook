package com.robotics.textbook.math

/**
 * Immutable 3x3 real matrix in row-major storage:
 * [ m00 m01 m02 ]
 * [ m10 m11 m12 ]
 * [ m20 m21 m22 ]
 */
data class Mat3(
    val m00: Double, val m01: Double, val m02: Double,
    val m10: Double, val m11: Double, val m12: Double,
    val m20: Double, val m21: Double, val m22: Double
) {

    operator fun plus(o: Mat3) = Mat3(
        m00 + o.m00, m01 + o.m01, m02 + o.m02,
        m10 + o.m10, m11 + o.m11, m12 + o.m12,
        m20 + o.m20, m21 + o.m21, m22 + o.m22
    )

    operator fun minus(o: Mat3) = Mat3(
        m00 - o.m00, m01 - o.m01, m02 - o.m02,
        m10 - o.m10, m11 - o.m11, m12 - o.m12,
        m20 - o.m20, m21 - o.m21, m22 - o.m22
    )

    operator fun unaryMinus() = Mat3(
        -m00, -m01, -m02,
        -m10, -m11, -m12,
        -m20, -m21, -m22
    )

    operator fun times(s: Double) = Mat3(
        m00 * s, m01 * s, m02 * s,
        m10 * s, m11 * s, m12 * s,
        m20 * s, m21 * s, m22 * s
    )

    operator fun times(v: Vec3) = Vec3(
        m00 * v.x + m01 * v.y + m02 * v.z,
        m10 * v.x + m11 * v.y + m12 * v.z,
        m20 * v.x + m21 * v.y + m22 * v.z
    )

    operator fun times(o: Mat3) = Mat3(
        m00 * o.m00 + m01 * o.m10 + m02 * o.m20,
        m00 * o.m01 + m01 * o.m11 + m02 * o.m21,
        m00 * o.m02 + m01 * o.m12 + m02 * o.m22,

        m10 * o.m00 + m11 * o.m10 + m12 * o.m20,
        m10 * o.m01 + m11 * o.m11 + m12 * o.m21,
        m10 * o.m02 + m11 * o.m12 + m12 * o.m22,

        m20 * o.m00 + m21 * o.m10 + m22 * o.m20,
        m20 * o.m01 + m21 * o.m11 + m22 * o.m21,
        m20 * o.m02 + m21 * o.m12 + m22 * o.m22
    )

    fun transpose() = Mat3(
        m00, m10, m20,
        m01, m11, m21,
        m02, m12, m22
    )

    fun trace(): Double = m00 + m11 + m22

    fun det(): Double =
        m00 * (m11 * m22 - m12 * m21) -
            m01 * (m10 * m22 - m12 * m20) +
            m02 * (m10 * m21 - m11 * m20)

    /**
     * Vee operator mapping skew-symmetric so(3) matrix back to R^3.
     * Uses the antisymmetric part 0.5 * (M - M^T) for numerical robustness.
     */
    fun vee(): Vec3 = Vec3(
        0.5 * (m21 - m12),
        0.5 * (m02 - m20),
        0.5 * (m10 - m01)
    )

    fun col0() = Vec3(m00, m10, m20)
    fun col1() = Vec3(m01, m11, m21)
    fun col2() = Vec3(m02, m12, m22)

    fun frobeniusNormSq(): Double =
        m00 * m00 + m01 * m01 + m02 * m02 +
            m10 * m10 + m11 * m11 + m12 * m12 +
            m20 * m20 + m21 * m21 + m22 * m22

    /**
     * Converts this 3x3 rotation/linear transform into an OpenGL 4x4 column-major float array.
     */
    fun toOpenGl4x4(translation: Vec3 = Vec3.ZERO): FloatArray = floatArrayOf(
        m00.toFloat(), m10.toFloat(), m20.toFloat(), 0f,
        m01.toFloat(), m11.toFloat(), m21.toFloat(), 0f,
        m02.toFloat(), m12.toFloat(), m22.toFloat(), 0f,
        translation.x.toFloat(), translation.y.toFloat(), translation.z.toFloat(), 1f
    )

    companion object {
        val IDENTITY = Mat3(
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        )

        val ZERO = Mat3(
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0
        )

        fun fromColumns(c0: Vec3, c1: Vec3, c2: Vec3) = Mat3(
            c0.x, c1.x, c2.x,
            c0.y, c1.y, c2.y,
            c0.z, c1.z, c2.z
        )
    }
}

operator fun Double.times(m: Mat3): Mat3 = m * this
