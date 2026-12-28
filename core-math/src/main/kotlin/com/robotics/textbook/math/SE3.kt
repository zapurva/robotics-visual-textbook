package com.robotics.textbook.math

/**
 * 6-DOF Lie algebra twist coordinates xi = [rho; phi] in R^6 ~ se(3),
 * where rho is the translational component and phi is the rotation vector in so(3).
 */
data class Twist6(
    val rho: Vec3,
    val phi: Vec3
) {
    operator fun plus(o: Twist6) = Twist6(rho + o.rho, phi + o.phi)
    operator fun minus(o: Twist6) = Twist6(rho - o.rho, phi - o.phi)
    operator fun unaryMinus() = Twist6(-rho, -phi)
    operator fun times(s: Double) = Twist6(rho * s, phi * s)

    fun norm(): Double = kotlin.math.sqrt(rho.normSq() + phi.normSq())

    companion object {
        val ZERO = Twist6(Vec3.ZERO, Vec3.ZERO)
    }
}

/**
 * Special Euclidean Group SE(3) representing 3D rigid-body transformations:
 *   T = [ R   t ]
 *       [ 0^T 1 ]
 *
 * Conventions follow Joan Sola ("Micro Lie Theory") & Timothy Barfoot ("State Estimation for Robotics"):
 * - Point action: T * p = R * p + t
 * - Exponential map: exp([rho; phi]^) = [ exp([phi]_x),  J_l(phi) * rho ]
 * - Right perturbation: T (+) delta = T * exp(delta)
 * - Right difference:   T2 (-) T1   = log(T1^-1 * T2)
 */
data class SE3(
    val rotation: SO3 = SO3.IDENTITY,
    val translation: Vec3 = Vec3.ZERO
) {
    operator fun times(other: SE3): SE3 = SE3(
        rotation = rotation * other.rotation,
        translation = rotation * other.translation + translation
    )

    /** Transforms a 3D point p: T * p = R * p + t. */
    operator fun times(p: Vec3): Vec3 = rotation * p + translation

    fun inverse(): SE3 {
        val rInv = rotation.inverse()
        return SE3(rotation = rInv, translation = -(rInv * translation))
    }

    /** Logarithm map SE(3) -> se(3) = R^6: [ J_l^-1(phi) * t ; log(R) ]. */
    fun log(): Twist6 {
        val phi = rotation.log()
        val rho = SO3.leftJacobianInv(phi) * translation
        return Twist6(rho = rho, phi = phi)
    }

    /** Right manifold perturbation: T (+) delta = T * exp(delta). */
    infix fun boxplus(delta: Twist6): SE3 = this * exp(delta)

    /** Right manifold difference: T2 (-) T1 = log(T1^-1 * T2). */
    infix fun boxminus(other: SE3): Twist6 = (other.inverse() * this).log()

    /**
     * 6x6 Adjoint matrix Ad_T mapping tangent twists from local frame to parent frame:
     *   exp(Ad_T * xi) = T * exp(xi) * T^-1.
     * Under our twist ordering xi = [rho; phi]:
     *   Ad_T = [ R        [t]_x * R ]
     *          [ 0_{3x3}  R         ]
     */
    fun adjoint(): Array<DoubleArray> {
        val r = rotation.matrix
        val tCrossR = translation.hat() * r
        return arrayOf(
            doubleArrayOf(r.m00, r.m01, r.m02, tCrossR.m00, tCrossR.m01, tCrossR.m02),
            doubleArrayOf(r.m10, r.m11, r.m12, tCrossR.m10, tCrossR.m11, tCrossR.m12),
            doubleArrayOf(r.m20, r.m21, r.m22, tCrossR.m20, tCrossR.m21, tCrossR.m22),
            doubleArrayOf(0.0, 0.0, 0.0, r.m00, r.m01, r.m02),
            doubleArrayOf(0.0, 0.0, 0.0, r.m10, r.m11, r.m12),
            doubleArrayOf(0.0, 0.0, 0.0, r.m20, r.m21, r.m22)
        )
    }

    /** Applies the SE(3) adjoint action directly to a twist: Ad_T * xi = [R*rho + t x (R*phi); R*phi]. */
    fun applyAdjoint(xi: Twist6): Twist6 {
        val rPhi = rotation * xi.phi
        val rRho = rotation * xi.rho + (translation cross rPhi)
        return Twist6(rho = rRho, phi = rPhi)
    }

    /** Exports column-major 4x4 float matrix for OpenGL ES rendering. */
    fun toOpenGl4x4(): FloatArray = rotation.matrix.toOpenGl4x4(translation)

    companion object {
        val IDENTITY = SE3(SO3.IDENTITY, Vec3.ZERO)

        /**
         * Exact closed-form exponential map se(3) -> SE(3):
         *   R = exp([phi]_x),   t = J_l(phi) * rho
         */
        fun exp(xi: Twist6): SE3 = SE3(
            rotation = SO3.exp(xi.phi),
            translation = SO3.leftJacobian(xi.phi) * xi.rho
        )

        /**
         * Builds a standard computer-vision camera-to-world pose T_WC looking at [targetWorld],
         * where camera +Z_C points along the optical axis toward the target, +X_C points right,
         * and +Y_C points down in the image plane.
         */
        fun lookAtCameraToWorld(
            cameraPosWorld: Vec3,
            targetWorld: Vec3,
            worldUp: Vec3 = Vec3.UNIT_Z
        ): SE3 {
            val delta = targetWorld - cameraPosWorld
            val zAxis = if (delta.normSq() > 1e-18) delta.normalized() else Vec3.UNIT_Z
            val upNorm = if (worldUp.normSq() > 1e-18) worldUp.normalized() else Vec3.UNIT_Z
            val fallbackUp = if (kotlin.math.abs(zAxis dot upNorm) > 0.99) {
                if (kotlin.math.abs(zAxis dot Vec3.UNIT_X) > 0.99) Vec3.UNIT_Y else Vec3.UNIT_X
            } else {
                upNorm
            }
            val xAxis = (zAxis cross fallbackUp).normalized()
            val yAxis = (zAxis cross xAxis).normalized() // points "down" in CV camera convention
            val rWc = SO3(Mat3.fromColumns(xAxis, yAxis, zAxis)).reorthogonalize()
            return SE3(rotation = rWc, translation = cameraPosWorld)
        }
    }
}
