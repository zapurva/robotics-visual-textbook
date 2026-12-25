package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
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
     * Uses atan2(||R^v||, (tr(R)-1)/2) for full double precision near both theta -> 0 and theta -> pi.
     */
    fun log(): Vec3 {
        val vee = matrix.vee()
        val sinTheta = vee.norm()
        val cosTheta = ((matrix.trace() - 1.0) * 0.5).coerceIn(-1.0, 1.0)
        val theta = atan2(sinTheta, cosTheta)

        if (theta < 1e-4) {
            val thetaSq = theta * theta
            // Near identity: theta / sin(theta) = 1 + theta^2/6 + 7*theta^4/360 + O(theta^6)
            val scale = 1.0 + thetaSq / 6.0 + (7.0 * thetaSq * thetaSq) / 360.0
            return vee * scale
        }

        if (PI - theta < 0.05) {
            // Near pi: extract unit axis from exact symmetric identity
            // 0.5 * (R + R^T) - cos(theta) * I = (1 - cos(theta)) * u * u^T
            // Using 0.05 rad cutoff avoids dividing by small sin(theta) while denom = 1 - cos(theta) ~ 2.
            val denom = (1.0 - cosTheta).coerceAtLeast(1e-12)
            val xx = ((matrix.m00 - cosTheta) / denom).coerceAtLeast(0.0)
            val yy = ((matrix.m11 - cosTheta) / denom).coerceAtLeast(0.0)
            val zz = ((matrix.m22 - cosTheta) / denom).coerceAtLeast(0.0)
            val sym01 = 0.5 * (matrix.m01 + matrix.m10) / denom
            val sym02 = 0.5 * (matrix.m02 + matrix.m20) / denom
            val sym12 = 0.5 * (matrix.m12 + matrix.m21) / denom

            val ux: Double
            val uy: Double
            val uz: Double
            when {
                xx >= yy && xx >= zz -> {
                    ux = sqrt(xx)
                    uy = sym01 / ux
                    uz = sym02 / ux
                }
                yy >= xx && yy >= zz -> {
                    uy = sqrt(yy)
                    ux = sym01 / uy
                    uz = sym12 / uy
                }
                else -> {
                    uz = sqrt(zz)
                    ux = sym02 / uz
                    uy = sym12 / uz
                }
            }
            val axis = Vec3(ux, uy, uz).normalized()
            // Resolve sign using vee(R) when sin(theta) is non-negligible
            val signedAxis = if ((axis dot vee) < 0.0) -axis else axis
            return signedAxis * theta
        }

        val scale = theta / sinTheta
        return vee * scale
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

    /**
     * Re-projects a slightly drifted 3x3 matrix back onto SO(3) using isotropic Newton–Schulz
     * polar iteration R <- 0.5 * R * (3I - R^T R) (avoids biasing toward column 0), with
     * Gram–Schmidt fallback for severely drifted inputs.
     */
    fun reorthogonalize(): SO3 {
        val errSq = (matrix.transpose() * matrix - Mat3.IDENTITY).frobeniusNormSq()
        if (errSq < 0.25 && matrix.det() > 0.0) {
            var r = matrix
            val threeI = Mat3.IDENTITY * 3.0
            repeat(3) {
                r = (r * (threeI - r.transpose() * r)) * 0.5
            }
            return SO3(r)
        }
        val c0 = matrix.col0().normalized()
        val c1 = (matrix.col1() - c0 * (c0 dot matrix.col1())).normalized()
        val c2 = c0 cross c1
        return SO3(Mat3.fromColumns(c0, c1, c2))
    }

    companion object {
        val IDENTITY = SO3(Mat3.IDENTITY)

        /**
         * Exponential map R^3 -> SO(3) via Rodrigues' formula:
         * Exp(phi) = exp([phi]_x) = I + (sin(theta)/theta)[phi]_x + ((1 - cos(theta))/theta^2)[phi]_x^2
         */
        fun exp(phi: Vec3): SO3 {
            val thetaSq = phi.normSq()
            val hat = phi.hat()
            val hatSq = hat * hat

            val a: Double
            val b: Double
            if (thetaSq < 2.5e-3) {
                val theta4 = thetaSq * thetaSq
                val theta6 = theta4 * thetaSq
                a = 1.0 - thetaSq / 6.0 + theta4 / 120.0 - theta6 / 5040.0
                b = 0.5 - thetaSq / 24.0 + theta4 / 720.0 - theta6 / 40320.0
            } else {
                val theta = sqrt(thetaSq)
                val halfSin = sin(0.5 * theta)
                a = sin(theta) / theta
                b = (2.0 * halfSin * halfSin) / thetaSq
            }
            return SO3(Mat3.IDENTITY + hat * a + hatSq * b)
        }

        /**
         * Right Jacobian Jr(phi) of SO(3) satisfying:
         * Exp(phi + delta) ~ Exp(phi) * Exp(Jr(phi) * delta).
         */
        fun rightJacobian(phi: Vec3): Mat3 {
            val thetaSq = phi.normSq()
            val hat = phi.hat()
            val hatSq = hat * hat

            val a: Double
            val b: Double
            if (thetaSq < 2.5e-3) {
                val theta4 = thetaSq * thetaSq
                val theta6 = theta4 * thetaSq
                a = 0.5 - thetaSq / 24.0 + theta4 / 720.0 - theta6 / 40320.0
                b = 1.0 / 6.0 - thetaSq / 120.0 + theta4 / 5040.0 - theta6 / 362880.0
            } else {
                val theta = sqrt(thetaSq)
                val halfSin = sin(0.5 * theta)
                a = (2.0 * halfSin * halfSin) / thetaSq
                b = (theta - sin(theta)) / (thetaSq * theta)
            }
            return Mat3.IDENTITY - hat * a + hatSq * b
        }

        /** Left Jacobian Jl(phi) = Jr(-phi). */
        fun leftJacobian(phi: Vec3): Mat3 = rightJacobian(-phi)

        /**
         * Inverse right Jacobian Jr^-1(phi) of SO(3).
         * Smooth and invertible everywhere on the pi-ball (||phi|| <= pi); singularities occur
         * only at ||phi|| = 2*pi*k (k >= 1).
         */
        fun rightJacobianInv(phi: Vec3): Mat3 {
            val thetaSq = phi.normSq()
            val hat = phi.hat()
            val hatSq = hat * hat

            val b: Double = if (thetaSq < 2.5e-3) {
                val theta4 = thetaSq * thetaSq
                val theta6 = theta4 * thetaSq
                1.0 / 12.0 + thetaSq / 720.0 + theta4 / 30240.0 + theta6 / 1209600.0
            } else {
                val theta = sqrt(thetaSq)
                val halfTheta = 0.5 * theta
                val sinHalf = sin(halfTheta)
                if (abs(sinHalf) < 1e-12) {
                    // Guard against singular shell ||phi|| = 2*pi*k (k >= 1)
                    0.0
                } else {
                    val cotHalf = cos(halfTheta) / sinHalf
                    (1.0 - halfTheta * cotHalf) / thetaSq
                }
            }
            return Mat3.IDENTITY + hat * 0.5 + hatSq * b
        }

        /** Inverse left Jacobian Jl^-1(phi) = Jr^-1(-phi). */
        fun leftJacobianInv(phi: Vec3): Mat3 = rightJacobianInv(-phi)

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
