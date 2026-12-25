package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Integrates body-frame angular velocity on the SO(3) manifold via the exponential map:
 *   R_{k+1} = R_k * exp([omega_k]_x * dt)
 */
class So3Integrator(initial: SO3 = SO3.IDENTITY) {
    var rotation: SO3 = initial
        private set

    fun step(omegaBody: Vec3, dtSec: Double): SO3 {
        if (dtSec <= 0.0) return rotation
        rotation = rotation * SO3.exp(omegaBody * dtSec)
        return rotation
    }

    /** Frobenius norm ||R^T R - I||_F measuring deviation from orthogonality. */
    fun orthogonalityError(): Double {
        val diff = rotation.matrix.transpose() * rotation.matrix - Mat3.IDENTITY
        return sqrt(diff.frobeniusNormSq())
    }

    fun reset(initial: SO3 = SO3.IDENTITY) {
        rotation = initial
    }
}

/**
 * Naive Z-Y-X (yaw-pitch-roll) Euler-angle kinematic integrator.
 *
 * Uses the exact body-rate to Euler-rate Jacobian:
 *   phi_dot   = wx + sin(phi) * tan(theta) * wy + cos(phi) * tan(theta) * wz
 *   theta_dot = cos(phi) * wy - sin(phi) * wz
 *   psi_dot   = (sin(phi) / cos(theta)) * wy + (cos(phi) / cos(theta)) * wz
 *
 * Intentionally exhibits the tan(theta) / sec(theta) gimbal-lock singularity near
 * pitch = +/- 90 degrees so students can observe divergence against SO(3) directly.
 */
class EulerZyxIntegrator(
    initialRoll: Double = 0.0,
    initialPitch: Double = 0.0,
    initialYaw: Double = 0.0
) {
    var roll: Double = initialRoll
        private set
    var pitch: Double = initialPitch
        private set
    var yaw: Double = initialYaw
        private set

    val eulerAngles: EulerAngles
        get() = EulerAngles(roll, pitch, yaw)

    val rotation: SO3
        get() = SO3.fromEulerZYX(roll, pitch, yaw)

    /** Singularity amplification factor |sec(pitch)| = 1 / |cos(pitch)|. */
    val secPitch: Double
        get() = 1.0 / abs(cos(pitch)).coerceAtLeast(MIN_COS_PITCH)

    val nearGimbalLock: Boolean
        get() = abs(pitch) > GIMBAL_WARN_RAD

    fun step(omegaBody: Vec3, dtSec: Double): SO3 {
        if (dtSec <= 0.0) return rotation

        val sPhi = sin(roll)
        val cPhi = cos(roll)
        val rawCosTheta = cos(pitch)
        val safeCosTheta = if (abs(rawCosTheta) < MIN_COS_PITCH) {
            if (rawCosTheta >= 0.0) MIN_COS_PITCH else -MIN_COS_PITCH
        } else {
            rawCosTheta
        }
        val tanTheta = sin(pitch) / safeCosTheta

        val rollDot = omegaBody.x + (sPhi * tanTheta) * omegaBody.y + (cPhi * tanTheta) * omegaBody.z
        val pitchDot = cPhi * omegaBody.y - sPhi * omegaBody.z
        val yawDot = (sPhi / safeCosTheta) * omegaBody.y + (cPhi / safeCosTheta) * omegaBody.z

        roll = wrapAngle(roll + rollDot * dtSec)
        pitch = (pitch + pitchDot * dtSec).coerceIn(-MAX_PITCH_RAD, MAX_PITCH_RAD)
        yaw = wrapAngle(yaw + yawDot * dtSec)
        return rotation
    }

    fun reset(roll: Double = 0.0, pitch: Double = 0.0, yaw: Double = 0.0) {
        this.roll = roll
        this.pitch = pitch
        this.yaw = yaw
    }

    companion object {
        // Clamp cos(pitch) just above zero so sec(pitch) blows up visibly (up to 100x) without producing NaN
        private const val MIN_COS_PITCH = 0.01
        private const val MAX_PITCH_RAD = PI * 0.5 - 0.005
        private const val GIMBAL_WARN_RAD = 75.0 * PI / 180.0

        private fun wrapAngle(a: Double): Double {
            var x = a % (2.0 * PI)
            if (x > PI) x -= 2.0 * PI
            if (x < -PI) x += 2.0 * PI
            return x
        }
    }
}

/**
 * Coarse-step SO(3) integrator that accumulates integrated angle increments
 *   DeltaTheta = sum(omega_i * dt_i)
 * over [decimationFactor] samples and applies a single exponential map step:
 *   R_{m+1} = R_m * exp([DeltaTheta]_x)
 *
 * By the Baker-Campbell-Hausdorff (BCH) formula:
 * - For single-axis motion (commuting rotations), this is exact regardless of [decimationFactor].
 * - For multi-axis coning motion, the missing Lie bracket terms (1/2 [w1, w2] dt^2) produce
 *   genuine non-commutativity drift that grows visibly as [decimationFactor] increases.
 */
class DecimatedSo3Integrator(
    decimationFactor: Int = 1,
    initial: SO3 = SO3.IDENTITY
) {
    var decimationFactor: Int = decimationFactor.coerceAtLeast(1)
        set(value) {
            field = value.coerceAtLeast(1)
        }

    var rotation: SO3 = initial
        private set

    private var pendingDeltaTheta: Vec3 = Vec3.ZERO
    private var pendingCount: Int = 0
    private var pendingDtSec: Double = 0.0

    /** Most recent coarse step duration in milliseconds (for UI readout). */
    var lastWindowMs: Double = 0.0
        private set

    fun step(omegaBody: Vec3, dtSec: Double): SO3 {
        if (dtSec <= 0.0) return rotation
        pendingDeltaTheta += omegaBody * dtSec
        pendingDtSec += dtSec
        pendingCount++

        if (pendingCount >= decimationFactor) {
            rotation = rotation * SO3.exp(pendingDeltaTheta)
            lastWindowMs = pendingDtSec * 1000.0
            pendingDeltaTheta = Vec3.ZERO
            pendingDtSec = 0.0
            pendingCount = 0
        }
        return rotation
    }

    /**
     * Synchronized rotation including the currently accumulating sub-window increment.
     * Comparing this against [So3Integrator] isolates genuine BCH non-commutativity (coning)
     * error without mixing in mid-window phase lag.
     */
    fun currentPendingRotation(): SO3 = rotation * SO3.exp(pendingDeltaTheta)

    fun reset(initial: SO3 = SO3.IDENTITY) {
        rotation = initial
        pendingDeltaTheta = Vec3.ZERO
        pendingDtSec = 0.0
        pendingCount = 0
        lastWindowMs = 0.0
    }
}

/**
 * Complete state snapshot produced by [Chapter2ManifoldEngine] for 3D rendering and readouts.
 */
data class ManifoldLabState(
    val rSo3: SO3 = SO3.IDENTITY,
    val rEuler: SO3 = SO3.IDENTITY,
    val rCoarse: SO3 = SO3.IDENTITY,
    val eulerAngles: EulerAngles = EulerAngles(0.0, 0.0, 0.0),
    val so3EulerAngles: EulerAngles = EulerAngles(0.0, 0.0, 0.0),
    val phiLog: Vec3 = Vec3.ZERO,
    val phiDot: Vec3 = Vec3.ZERO,
    val omegaCorrected: Vec3 = Vec3.ZERO,
    val eulerGeodesicErrorRad: Double = 0.0,
    val coningGeodesicErrorRad: Double = 0.0,
    val secPitch: Double = 1.0,
    val nearGimbalLock: Boolean = false,
    val orthogonalityError: Double = 0.0,
    val coarseWindowMs: Double = 0.0,
    val antipodalJumpCount: Int = 0,
    val gyroBias: Vec3 = Vec3.ZERO
)

/**
 * Pure-Kotlin coordinator running all Chapter 2 integrators in lockstep from the exact same
 * high-rate gyro stream.
 */
class Chapter2ManifoldEngine {
    private val so3 = So3Integrator()
    private val euler = EulerZyxIntegrator()
    private val coarse = DecimatedSo3Integrator(decimationFactor = 20)

    var gyroBias: Vec3 = Vec3.ZERO
    var decimationFactor: Int
        get() = coarse.decimationFactor
        set(value) {
            coarse.decimationFactor = value
        }

    private var prevPhi: Vec3 = Vec3.ZERO
    private var antipodalJumps: Int = 0

    fun step(rawOmegaBody: Vec3, dtSec: Double): ManifoldLabState {
        val omega = rawOmegaBody - gyroBias
        val rS = so3.step(omega, dtSec)
        val rE = euler.step(omega, dtSec)
        val rC = coarse.step(omega, dtSec)

        val phi = rS.log()
        // Detect antipodal boundary crossing near ||phi|| = pi (|phi_k - phi_{k-1}| > pi)
        if ((phi - prevPhi).norm() > PI * 1.2) {
            antipodalJumps++
        }
        prevPhi = phi

        // Exact tangent velocity in the Lie algebra: phi_dot = Jr^-1(phi) * omega_B
        // Jr^-1(phi) is smooth and finite across the entire pi-ball (singularities occur only at 2*pi*k).
        val phiDot = SO3.rightJacobianInv(phi) * omega

        val eEuler = (rE boxminus rS).norm()
        val eConing = (coarse.currentPendingRotation() boxminus rS).norm()

        return ManifoldLabState(
            rSo3 = rS,
            rEuler = rE,
            rCoarse = rC,
            eulerAngles = euler.eulerAngles,
            so3EulerAngles = rS.toEulerZYX(),
            phiLog = phi,
            phiDot = phiDot,
            omegaCorrected = omega,
            eulerGeodesicErrorRad = eEuler,
            coningGeodesicErrorRad = eConing,
            secPitch = euler.secPitch,
            nearGimbalLock = euler.nearGimbalLock,
            orthogonalityError = so3.orthogonalityError(),
            coarseWindowMs = coarse.lastWindowMs,
            antipodalJumpCount = antipodalJumps,
            gyroBias = gyroBias
        )
    }

    fun reset() {
        so3.reset()
        euler.reset()
        coarse.reset()
        prevPhi = Vec3.ZERO
        antipodalJumps = 0
    }
}
