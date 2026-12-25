package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.cos
import kotlin.math.sin

enum class TriadPriority {
    GRAVITY_PRIMARY,
    MAG_PRIMARY
}

/**
 * Result of instantaneous static attitude determination from gravity & magnetic field vectors.
 */
data class StaticAttitudeEstimate(
    val rotation: SO3 = SO3.IDENTITY,
    val wahbaLoss: Double = 0.0,
    val measuredDipRad: Double = 0.0,
    val dipResidualRad: Double = 0.0,
    val accelDisturbanceMs2: Double = 0.0,
    val collinearWarning: Boolean = false
)

/**
 * Static (memoryless) attitude determination solvers on SO(3):
 * - TRIAD (Black, 1964): exact algebraic alignment of a primary vector, using the secondary
 *   vector only for the remaining 1 DOF around the primary axis.
 * - Wahba SVD (Markley, 1988): optimal weighted least-squares rotation R_WB in SO(3) minimizing
 *     L(R) = 0.5 * sum_i w_i * || r_i - R * b_i ||^2
 *
 * Frame convention:
 * - World {W} is ENU (+X East, +Y Magnetic North, +Z Up).
 * - Reference specific force at rest: r_a = [0, 0, +1]^T.
 * - Reference geomagnetic unit vector with inclination (dip) angle I:
 *     r_m(I) = [0, cos(I), -sin(I)]^T
 *   (positive I = field dips downward into Earth, as in the Northern Hemisphere).
 */
object StaticAttitudeSolver {

    const val STANDARD_GRAVITY = 9.80665
    val GRAVITY_REF_ENU = Vec3(0.0, 0.0, 1.0)

    fun magRefEnu(dipAngleRad: Double): Vec3 =
        Vec3(0.0, cos(dipAngleRad), -sin(dipAngleRad)).normalized()

    /**
     * Rotation-invariant geomagnetic inclination (dip) angle I in [-pi/2, +pi/2]:
     *   f_hat_B . B_hat_B = r_a . r_m(I) = -sin(I)  =>  I = arcsin(-(f_hat_B . B_hat_B))
     */
    fun estimateDipAngleRad(accelBody: Vec3, magBody: Vec3): Double {
        val fa = accelBody.normalized()
        val mb = magBody.normalized()
        if (fa.normSq() < 1e-12 || mb.normSq() < 1e-12) return 0.0
        return asin((-(fa dot mb)).coerceIn(-1.0, 1.0))
    }

    /** Evaluates Wahba's weighted loss L(R) = 0.5 * (w_a ||r_a - R b_a||^2 + w_m ||r_m - R b_m||^2). */
    fun wahbaLoss(
        r: SO3,
        accelUnitBody: Vec3,
        magUnitBody: Vec3,
        dipAngleRad: Double,
        weightAccel: Double,
        weightMag: Double
    ): Double {
        val ra = GRAVITY_REF_ENU
        val rm = magRefEnu(dipAngleRad)
        val ea = (ra - r * accelUnitBody).normSq()
        val em = (rm - r * magUnitBody).normSq()
        return 0.5 * (weightAccel * ea + weightMag * em)
    }

    /**
     * Solves static attitude via the TRIAD algorithm:
     *   t1 = v1_hat,   t2 = (v1_hat x v2_hat) / ||v1_hat x v2_hat||,   t3 = t1 x t2
     *   R_WB = [t1_W, t2_W, t3_W] * [t1_B, t2_B, t3_B]^T
     */
    fun solveTriad(
        accelBody: Vec3,
        magBody: Vec3,
        dipAngleRad: Double,
        priority: TriadPriority = TriadPriority.GRAVITY_PRIMARY,
        weightAccelForLoss: Double = 0.5,
        weightMagForLoss: Double = 0.5
    ): StaticAttitudeEstimate {
        val fa = accelBody.normalized()
        val mb = magBody.normalized()
        val ra = GRAVITY_REF_ENU
        val rm = magRefEnu(dipAngleRad)

        val measuredDip = estimateDipAngleRad(accelBody, magBody)
        val dipResidual = abs(measuredDip - dipAngleRad)
        val accelDist = abs(accelBody.norm() - STANDARD_GRAVITY)

        val (v1B, v2B, v1W, v2W) = when (priority) {
            TriadPriority.GRAVITY_PRIMARY -> Quad(fa, mb, ra, rm)
            TriadPriority.MAG_PRIMARY -> Quad(mb, fa, rm, ra)
        }

        val crossB = v1B cross v2B
        val crossW = v1W cross v2W
        if (crossB.norm() < 1e-4 || crossW.norm() < 1e-4) {
            return StaticAttitudeEstimate(
                rotation = SO3.IDENTITY,
                wahbaLoss = Double.NaN,
                measuredDipRad = measuredDip,
                dipResidualRad = dipResidual,
                accelDisturbanceMs2 = accelDist,
                collinearWarning = true
            )
        }

        val t1B = v1B
        val t2B = crossB.normalized()
        val t3B = t1B cross t2B
        val tb = Mat3.fromColumns(t1B, t2B, t3B)

        val t1W = v1W
        val t2W = crossW.normalized()
        val t3W = t1W cross t2W
        val tw = Mat3.fromColumns(t1W, t2W, t3W)

        val r = SO3(tw * tb.transpose()).reorthogonalize()
        val loss = wahbaLoss(r, fa, mb, dipAngleRad, weightAccelForLoss, weightMagForLoss)

        return StaticAttitudeEstimate(
            rotation = r,
            wahbaLoss = loss,
            measuredDipRad = measuredDip,
            dipResidualRad = dipResidual,
            accelDisturbanceMs2 = accelDist,
            collinearWarning = false
        )
    }

    /**
     * Solves Wahba's weighted least-squares problem for two observations (gravity + magnetic field)
     * via Markley's SVD algorithm on the attitude profile matrix:
     *   B = w_a * r_a * f_hat_B^T + w_m * r_m * B_hat_B^T
     */
    fun solveWahbaSvd(
        accelBody: Vec3,
        magBody: Vec3,
        dipAngleRad: Double,
        weightAccel: Double = 0.5,
        weightMag: Double = 0.5
    ): StaticAttitudeEstimate {
        val fa = accelBody.normalized()
        val mb = magBody.normalized()
        val ra = GRAVITY_REF_ENU
        val rm = magRefEnu(dipAngleRad)

        val measuredDip = estimateDipAngleRad(accelBody, magBody)
        val dipResidual = abs(measuredDip - dipAngleRad)
        val accelDist = abs(accelBody.norm() - STANDARD_GRAVITY)

        val collinear = (fa cross mb).norm() < 1e-4 || (ra cross rm).norm() < 1e-4
        if (collinear) {
            return StaticAttitudeEstimate(
                rotation = SO3.IDENTITY,
                wahbaLoss = Double.NaN,
                measuredDipRad = measuredDip,
                dipResidualRad = dipResidual,
                accelDisturbanceMs2 = accelDist,
                collinearWarning = true
            )
        }

        val wA = weightAccel.coerceAtLeast(1e-4)
        val wM = weightMag.coerceAtLeast(1e-4)
        val profileMatrix = (ra.outer(fa) * wA) + (rm.outer(mb) * wM)
        val r = LinearAlgebra.closestRotationSO3(profileMatrix)
        val loss = wahbaLoss(r, fa, mb, dipAngleRad, wA, wM)

        return StaticAttitudeEstimate(
            rotation = r,
            wahbaLoss = loss,
            measuredDipRad = measuredDip,
            dipResidualRad = dipResidual,
            accelDisturbanceMs2 = accelDist,
            collinearWarning = false
        )
    }

    /**
     * General N-vector Wahba SVD solver minimizing 0.5 * sum_i w_i || r_i - R * b_i ||^2 over SO(3).
     */
    fun solveWahbaMulti(
        worldRefs: List<Vec3>,
        bodyObs: List<Vec3>,
        weights: List<Double>
    ): SO3 {
        require(worldRefs.size == bodyObs.size && bodyObs.size == weights.size && worldRefs.size >= 2) {
            "Need at least 2 matched reference/body vector pairs"
        }
        var b = Mat3.ZERO
        var weightSum = 0.0
        for (i in worldRefs.indices) {
            val w = weights[i]
            require(w.isFinite() && w >= 0.0) { "Wahba weights must be finite and non-negative (index $i: $w)" }
            val rNorm = worldRefs[i].norm()
            val bNorm = bodyObs[i].norm()
            require(rNorm.isFinite() && rNorm > 1e-12 && bNorm.isFinite() && bNorm > 1e-12) {
                "Wahba vectors must be finite and non-zero (index $i)"
            }
            weightSum += w
            b += (worldRefs[i] / rNorm).outer(bodyObs[i] / bNorm) * w
        }
        require(weightSum > 0.0) { "At least one Wahba weight must be strictly positive" }
        return LinearAlgebra.closestRotationSO3(b)
    }

    /** Helper converting radians to degrees. */
    fun radToDeg(rad: Double): Double = rad * 180.0 / PI

    private data class Quad<T>(val a: T, val b: T, val c: T, val d: T)
}
