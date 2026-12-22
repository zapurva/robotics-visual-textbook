package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Special Orthogonal Group SO(3) representing 3D rotations.
 *
 * Conventions follow Joan Sola's "A micro Lie theory for state estimation in robotics":
 * - Tangent space vectors phi in R^3 correspond to skew-symmetric [phi]_x in so(3).
 * - Right perturbation: R boxplus delta = R * exp(delta)
 * - Right difference:   R2 boxminus R1  = log(R1^T * R2)
 */
@JvmInline
value class SO3(val matrix: Mat3) {

    operator fun times(other: SO3): SO3 = SO3(matrix * other.matrix)

    operator fun times(v: Vec3): Vec3 = matrix * v

    fun inverse(): SO3 = SO3(matrix.transpose())

    /** Adjoint representation Ad(R) = R. */
    fun adjoint(): Mat3 = matrix

    /** Right manifold addition: R (+) delta = R * exp(delta). */
    infix fun boxplus(delta: Vec3): SO3 = this * exp(delta)

    /** Right manifold subtraction: R2 (-) R1 = log(R1^-1 * R2). */
    infix fun boxminus(other: SO3): Vec3 = (other.inverse() * this).log()

    /**
     * Logarithm map SO(3) -> R^3 (rotation vector phi = theta * u with theta in [0, pi]).
     * Handles both small angles (theta -> 0) and angles near pi cleanly.
     */
    fun log(): Vec3 {
        val cosTheta = ((matrix.trace() - 1.0) * 0.5).coerceIn(-1.0, 1.0)
        val theta = acos(cosTheta)

        if (theta < 1e-7) {
            // Near identity: (theta / (2 sin(theta))) ~ 0.5 * (1 + theta^2 / 6)
            val scale = 1.0 + (theta * theta) / 6.0
            return matrix.vee() * scale
        }

        if (PI - theta < 1e-4) {
            // Near pi: sin(theta) -> 0, so extract axis from symmetric part R + I ~ 2 u u^T
            val xx = ((matrix.m00 + 1.0) * 0.5).coerceAtLeast(0.0)
            val yy = ((matrix.m11 + 1.0) * 0.5).coerceAtLeast(0.0)
            val zz = ((matrix.m22 + 1.0) * 0.5).coerceAtLeast(0.0)

            var ux: Double
            var uy: Double
            var uz: Double
            when {
                xx >= yy && xx >= zz -> {
                    ux = sqrt(xx)
                    uy = (matrix.m01 + matrix.m10) / (4.0 * ux)
                    uz = (matrix.m02 + matrix.m20) / (4.0 * ux)
                }
                yy >= xx && yy >= zz -> {
                    uy = sqrt(yy)
                    ux = (matrix.m01 + matrix.m10) / (4.0 * uy)
                    uz = (matrix.m12 + matrix.m21) / (4.0 * uy)
                }
                else -> {
                    uz = sqrt(zz)
                    ux = (matrix.m02 + matrix.m20) / (4.0 * uz)
                    uy = (matrix.m12 + matrix.m21) / (4.0 * uz)
                }
            }
            val axis = Vec3(ux, uy, uz).normalized()
            // Resolve sign using vee(R) if sin(theta) is still non-negligible
            val vee = matrix.vee()
            val signedAxis = if ((axis dot vee) < 0.0) -axis else axis
            return signedAxis * theta
        }

        val scale = theta / sin(theta)
        return matrix.vee() * scale
    }

    /**
     * Extracts intrinsic Z-Y-X (yaw-pitch-roll) Euler angles in radians:
     * R = Rz(yaw) * Ry(pitch) * Rx(roll).
     */
    fun toEulerZYX(): EulerAngles {
        val sinPitch = (-matrix.m20).coerceIn(-1.0, 1.0)
        val pitch = asin(sinPitch)
        val cosPitch = cos(pitch)
        return if (abs(cosPitch) > 1e-6) {
            val roll = atan2(matrix.m21, matrix.m22)
            val yaw = atan2(matrix.m10, matrix.m00)
            EulerAngles(roll = roll, pitch = pitch, yaw = yaw)
        } else {
            // Gimbal lock: set roll = 0 and fold angle into yaw
            val yaw = atan2(-matrix.m01, matrix.m11)
            EulerAngles(roll = 0.0, pitch = pitch, yaw = yaw)
        }
    }

    /** Re-projects a slightly drifted 3x3 matrix back onto SO(3) via Gram-Schmidt. */
    fun reorthogonalize(): SO3 {
        val c0 = matrix.col0().normalized()
        val c1 = (matrix.col1() - c0 * (c0 dot matrix.col1())).normalized()
        val c2 = c0 cross c1
        return SO3(Mat3.fromColumns(c0, c1, c2))
    }

    companion object {
        val IDENTITY = SO3(Mat3.IDENTITY)

        /**
         * Exponential map R^3 -> SO(3) via Rodrigues' formula:
         * exp([phi]_x) = I + (sin(theta)/theta)[phi]_x + ((1 - cos(theta))/theta^2)[phi]_x^2
         */
        fun exp(phi: Vec3): SO3 {
            val thetaSq = phi.normSq()
            val hat = phi.hat()
            val hatSq = hat * hat

            val a: Double
            val b: Double
            if (thetaSq < 1e-12) {
                a = 1.0 - thetaSq / 6.0 + (thetaSq * thetaSq) / 120.0
                b = 0.5 - thetaSq / 24.0 + (thetaSq * thetaSq) / 720.0
            } else {
                val theta = sqrt(thetaSq)
                a = sin(theta) / theta
                b = (1.0 - cos(theta)) / thetaSq
            }
            return SO3(Mat3.IDENTITY + hat * a + hatSq * b)
        }

        /**
         * Right Jacobian Jr(phi) of SO(3) satisfying:
         * exp(phi + delta) ~ exp(phi) * exp(Jr(phi) * delta).
         */
        fun rightJacobian(phi: Vec3): Mat3 {
            val thetaSq = phi.normSq()
            val hat = phi.hat()
            val hatSq = hat * hat

            val a: Double
            val b: Double
            if (thetaSq < 1e-12) {
                a = 0.5 - thetaSq / 24.0
                b = 1.0 / 6.0 - thetaSq / 120.0
            } else {
                val theta = sqrt(thetaSq)
                a = (1.0 - cos(theta)) / thetaSq
                b = (theta - sin(theta)) / (thetaSq * theta)
            }
            return Mat3.IDENTITY - hat * a + hatSq * b
        }

        /** Left Jacobian Jl(phi) = Jr(-phi). */
        fun leftJacobian(phi: Vec3): Mat3 = rightJacobian(-phi)

        /**
         * Inverse right Jacobian Jr^-1(phi) of SO(3).
         */
        fun rightJacobianInv(phi: Vec3): Mat3 {
            val thetaSq = phi.normSq()
            val hat = phi.hat()
            val hatSq = hat * hat

            val b: Double = if (thetaSq < 1e-12) {
                1.0 / 12.0 + thetaSq / 720.0
            } else {
                val theta = sqrt(thetaSq)
                val halfTheta = 0.5 * theta
                val cotHalf = cos(halfTheta) / sin(halfTheta)
                (1.0 - halfTheta * cotHalf) / thetaSq
            }
            return Mat3.IDENTITY + hat * 0.5 + hatSq * b
        }

        /** Construct rotation R = Rz(yaw) * Ry(pitch) * Rx(roll). */
        fun fromEulerZYX(roll: Double, pitch: Double, yaw: Double): SO3 {
            val cr = cos(roll)
            val sr = sin(roll)
            val cp = cos(pitch)
            val sp = sin(pitch)
            val cy = cos(yaw)
            val sy = sin(yaw)

            return SO3(
                Mat3(
                    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                    -sp, cp * sr, cp * cr
                )
            )
        }
    }
}

data class EulerAngles(val roll: Double, val pitch: Double, val yaw: Double)
