package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Mahony Nonlinear Complementary Filter on SO(3) with integral gyro-bias estimation.
 *
 * Feedback law:
 *   e = w_a * (b_a x R^T r_a) + w_m * (b_m x R^T r_m)
 *   b_g <- b_g - k_I * e * dt
 *   R   <- R * exp([(omega_raw - b_g + k_P * e)]_x * dt)
 */
class MahonyComplementaryFilter(
    var kp: Double = 1.5,
    var ki: Double = 0.25,
    var accelWeight: Double = 1.0,
    var magWeight: Double = 0.6,
    var useMagnetometer: Boolean = true,
    var accelGateMs2: Double = 2.0,
    var magYawOnly: Boolean = false
) {
    var rotation: SO3 = SO3.IDENTITY
        private set
    var gyroBias: Vec3 = Vec3.ZERO
        private set

    fun reset(initialRotation: SO3 = SO3.IDENTITY, initialBias: Vec3 = Vec3.ZERO) {
        rotation = initialRotation
        gyroBias = initialBias
    }

    fun step(
        rawOmegaBody: Vec3,
        accelBody: Vec3,
        magBody: Vec3?,
        dipAngleRad: Double,
        dtSec: Double
    ): SO3 {
        if (dtSec <= 0.0) return rotation

        var error = Vec3.ZERO

        // Accelerometer gravity innovation (gated during strong linear acceleration shocks)
        val aNorm = accelBody.norm()
        if (aNorm > 1e-3 && (accelGateMs2 <= 0.0 || abs(aNorm - StaticAttitudeSolver.STANDARD_GRAVITY) <= accelGateMs2)) {
            val ba = accelBody / aNorm
            val vaHat = rotation.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU
            error += (ba cross vaHat) * accelWeight
        }

        // Magnetometer innovation
        if (useMagnetometer && magBody != null && magBody.norm() > 5.0) {
            val bm = magBody.normalized()
            if (magYawOnly) {
                // Project measured magnetic field onto the world ENU horizontal plane so yaw feedback
                // is invariant to geomagnetic dip angle I and cannot leak into Roll/Pitch tilt.
                val mW = rotation * bm
                val hNorm = sqrt(mW.x * mW.x + mW.y * mW.y)
                if (hNorm > 1e-3) {
                    val sinYawErr = mW.x / hNorm // ([mW_horiz/|mW_horiz|] x [0,1,0])_z = sin(delta_psi_W)
                    val zBody = rotation.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU
                    error += zBody * (sinYawErr * magWeight)
                }
            } else {
                val vmHat = rotation.inverse() * StaticAttitudeSolver.magRefEnu(dipAngleRad)
                error += (bm cross vmHat) * magWeight
            }
        }

        if (ki > 0.0) {
            gyroBias -= error * (ki * dtSec)
        }

        val omegaCorrected = rawOmegaBody - gyroBias + error * kp
        rotation = (rotation * SO3.exp(omegaCorrected * dtSec)).reorthogonalize()
        return rotation
    }
}

/**
 * 6-DOF Error-State Extended Kalman Filter (ES-EKF) on SO(3) x R^3 following Joan Sola's
 * "Quaternion Kinematics for the Error-State Kalman Filter" / "Micro Lie Theory".
 *
 * - Nominal state: (R_WB in SO(3), b_g in R^3)
 * - Error state:   dx = [delta_theta; delta_b_g] in R^6
 *   with right perturbation R_true = R_hat * exp([delta_theta]_x), b_true = b_hat + delta_b_g.
 */
class ErrorStateEkf(
    var gyroNoiseSigma: Double = 0.015,     // rad / sqrt(s) (ARW process noise)
    var biasWalkSigma: Double = 0.002,      // rad / s / sqrt(s) (bias random walk)
    var accelMeasSigma: Double = 0.12,      // dimensionless unit-vector measurement noise (calibrated at 50 Hz)
    var magMeasSigma: Double = 0.22,        // dimensionless unit-vector measurement noise
    var useMagnetometer: Boolean = true,
    var accelGateEnabled: Boolean = true,
    var accelGateThresholdMs2: Double = 1.8,
    var magYawOnly: Boolean = false
) {
    var rotation: SO3 = SO3.IDENTITY
        private set
    var gyroBias: Vec3 = Vec3.ZERO
        private set

    /** 6x6 error-state covariance P for [delta_theta (0..2), delta_b_g (3..5)]. */
    private val p = Array(6) { DoubleArray(6) }

    var lastAccelInnovation: Double = 0.0
        private set
    var lastMagInnovation: Double = 0.0
        private set
    var accelGatedOut: Boolean = false
        private set

    init {
        reset()
    }

    fun reset(
        initialRotation: SO3 = SO3.IDENTITY,
        initialBias: Vec3 = Vec3.ZERO,
        initAttitudeSigmaRad: Double = 0.25,
        initBiasSigmaRadPerSec: Double = 0.05
    ) {
        rotation = initialRotation
        gyroBias = initialBias
        for (i in 0 until 6) {
            for (j in 0 until 6) p[i][j] = 0.0
        }
        val attVar = initAttitudeSigmaRad * initAttitudeSigmaRad
        val biasVar = initBiasSigmaRadPerSec * initBiasSigmaRadPerSec
        for (i in 0 until 3) p[i][i] = attVar
        for (i in 3 until 6) p[i][i] = biasVar
        lastAccelInnovation = 0.0
        lastMagInnovation = 0.0
        accelGatedOut = false
    }

    /** High-rate gyroscope prediction step: propagates nominal state and 6x6 covariance P. */
    fun predict(rawOmegaBody: Vec3, dtSec: Double) {
        if (dtSec <= 0.0) return

        val omega = rawOmegaBody - gyroBias
        val phi = omega * dtSec
        val dR = SO3.exp(phi)
        rotation = (rotation * dR).reorthogonalize()

        // Exact discrete-time error-state transition Jacobian for constant omega on SO(3):
        //   F_x = [ dR^T   -Jr(omega * dt) * dt ]
        //         [  0               I          ]
        val drT = dR.matrix.transpose()
        val minusJrDt = SO3.rightJacobian(phi) * (-dtSec)
        val f = Array(6) { DoubleArray(6) }
        f[0][0] = drT.m00; f[0][1] = drT.m01; f[0][2] = drT.m02
        f[1][0] = drT.m10; f[1][1] = drT.m11; f[1][2] = drT.m12
        f[2][0] = drT.m20; f[2][1] = drT.m21; f[2][2] = drT.m22
        f[0][3] = minusJrDt.m00; f[0][4] = minusJrDt.m01; f[0][5] = minusJrDt.m02
        f[1][3] = minusJrDt.m10; f[1][4] = minusJrDt.m11; f[1][5] = minusJrDt.m12
        f[2][3] = minusJrDt.m20; f[2][4] = minusJrDt.m21; f[2][5] = minusJrDt.m22
        f[3][3] = 1.0; f[4][4] = 1.0; f[5][5] = 1.0

        val fp = matMul(f, p)
        val nextP = matMulTransposeB(fp, f)

        val qTheta = gyroNoiseSigma * gyroNoiseSigma * dtSec
        val qBias = biasWalkSigma * biasWalkSigma * dtSec
        for (i in 0 until 3) nextP[i][i] += qTheta
        for (i in 3 until 6) nextP[i][i] += qBias

        copySymmetrized(nextP, p)
    }

    /**
     * Accelerometer gravity vector update with optional linear-acceleration shock gating.
     *
     * When [dtSec] is provided, scales measurement noise as `accelMeasSigma * sqrt(0.02 / dtSec)`
     * so continuous-time information rate (filter bandwidth) stays invariant across 50 Hz–400 Hz IMUs.
     */
    fun updateAccelerometer(accelBody: Vec3, dtSec: Double? = null) {
        val norm = accelBody.norm()
        if (norm < 1e-3) return
        val shock = abs(norm - StaticAttitudeSolver.STANDARD_GRAVITY)
        if (accelGateEnabled && shock > accelGateThresholdMs2) {
            accelGatedOut = true
            return
        }
        accelGatedOut = false
        val effectiveSigma = if (dtSec != null) {
            accelMeasSigma * sqrt(0.02 / dtSec.coerceIn(0.001, 0.2))
        } else {
            accelMeasSigma
        }
        lastAccelInnovation = updateUnitVector(
            worldRefUnit = StaticAttitudeSolver.GRAVITY_REF_ENU,
            bodyMeasUnit = accelBody / norm,
            measSigma = effectiveSigma
        )
    }

    /**
     * Magnetometer update using local geomagnetic inclination (dip) angle [dipAngleRad].
     * When [magYawOnly] is enabled, uses a tilt-decoupled 1D world-ENU yaw measurement so
     * magnetic dip anomalies near ferromagnetic objects cannot leak into Roll/Pitch.
     */
    fun updateMagnetometer(magBody: Vec3, dipAngleRad: Double) {
        if (!useMagnetometer) return
        val norm = magBody.norm()
        if (norm < 5.0) return
        val magUnit = magBody / norm
        lastMagInnovation = if (magYawOnly) {
            updateScalarYawFromMag(bodyMagUnit = magUnit, measSigma = magMeasSigma)
        } else {
            updateUnitVector(
                worldRefUnit = StaticAttitudeSolver.magRefEnu(dipAngleRad),
                bodyMeasUnit = magUnit,
                measSigma = magMeasSigma
            )
        }
    }

    /**
     * Tilt-decoupled 1D world-ENU yaw update from magnetometer reading [bodyMagUnit]:
     *   m_W = R_hat * b_m,  y = atan2(m_{W,x}, m_{W,y}) = +delta_psi_W
     *   H   = [ z_B^T, 0_{1x3} ]  where z_B = R_hat^T * e_z (world +Z expressed in body frame).
     */
    fun updateScalarYawFromMag(bodyMagUnit: Vec3, measSigma: Double): Double {
        val mW = rotation * bodyMagUnit
        val hNorm = sqrt(mW.x * mW.x + mW.y * mW.y)
        if (hNorm < 1e-3) return 0.0

        val innov = atan2(mW.x, mW.y)
        val zBody = rotation.inverse() * StaticAttitudeSolver.GRAVITY_REF_ENU
        val hRow = doubleArrayOf(zBody.x, zBody.y, zBody.z, 0.0, 0.0, 0.0)

        // P * H^T (6x1)
        val pht = DoubleArray(6) { r ->
            p[r][0] * hRow[0] + p[r][1] * hRow[1] + p[r][2] * hRow[2]
        }

        // Scalar innovation variance S = H P H^T + R_yaw
        val yawSigma = measSigma / hNorm.coerceAtLeast(0.25)
        val rVar = (yawSigma * yawSigma).coerceAtLeast(1e-8)
        val sScalar = hRow[0] * pht[0] + hRow[1] * pht[1] + hRow[2] * pht[2] + rVar
        if (sScalar < 1e-12) return abs(innov)

        val kGain = DoubleArray(6) { r -> pht[r] / sScalar }
        val deltaTheta = Vec3(kGain[0] * innov, kGain[1] * innov, kGain[2] * innov)
        val deltaBias = Vec3(kGain[3] * innov, kGain[4] * innov, kGain[5] * innov)

        // Joseph-form covariance update: P <- (I - K H) P (I - K H)^T + K R K^T
        val ikh = Array(6) { r ->
            DoubleArray(6) { c ->
                val kh = if (c < 3) kGain[r] * hRow[c] else 0.0
                (if (r == c) 1.0 else 0.0) - kh
            }
        }
        val joseph = matMulTransposeB(matMul(ikh, p), ikh)
        for (r in 0 until 6) {
            for (c in 0 until 6) {
                joseph[r][c] += rVar * kGain[r] * kGain[c]
            }
        }

        injectAndReset(deltaTheta, deltaBias, joseph)
        return abs(innov)
    }

    /**
     * Generic unit-vector observation update on SO(3):
     *   z = R_true^T * r_W + eta  =>  H = [ [v_hat]_x   0_{3x3} ]  where v_hat = R_hat^T * r_W
     */
    fun updateUnitVector(worldRefUnit: Vec3, bodyMeasUnit: Vec3, measSigma: Double): Double {
        val vHat = rotation.inverse() * worldRefUnit
        val innov = bodyMeasUnit - vHat
        val hTheta = vHat.hat()

        // 3x6 measurement Jacobian H = [ [vHat]_x, 0 ]
        val h = Array(3) { DoubleArray(6) }
        h[0][0] = hTheta.m00; h[0][1] = hTheta.m01; h[0][2] = hTheta.m02
        h[1][0] = hTheta.m10; h[1][1] = hTheta.m11; h[1][2] = hTheta.m12
        h[2][0] = hTheta.m20; h[2][1] = hTheta.m21; h[2][2] = hTheta.m22

        // P * H^T (6x3)
        val pht = Array(6) { r ->
            DoubleArray(3) { c ->
                p[r][0] * h[c][0] + p[r][1] * h[c][1] + p[r][2] * h[c][2]
            }
        }

        // Innovation covariance S = H * P * H^T + R (3x3)
        val rVar = (measSigma * measSigma).coerceAtLeast(1e-8)
        val s = Array(3) { r ->
            DoubleArray(3) { c ->
                val hpht = h[r][0] * pht[0][c] + h[r][1] * pht[1][c] + h[r][2] * pht[2][c]
                if (r == c) hpht + rVar else hpht
            }
        }

        // Solve S * K^T = (P H^T)^T column-by-column -> Kalman gain K (6x3)
        val kGain = Array(6) { DoubleArray(3) }
        for (rowIdx in 0 until 6) {
            val rhs = doubleArrayOf(pht[rowIdx][0], pht[rowIdx][1], pht[rowIdx][2])
            val sol = LinearAlgebra.solveLinearSystem(s, rhs) ?: return innov.norm()
            kGain[rowIdx][0] = sol[0]
            kGain[rowIdx][1] = sol[1]
            kGain[rowIdx][2] = sol[2]
        }

        // Error-state update dx = K * innov
        val dx = DoubleArray(6) { r ->
            kGain[r][0] * innov.x + kGain[r][1] * innov.y + kGain[r][2] * innov.z
        }
        val deltaTheta = Vec3(dx[0], dx[1], dx[2])
        val deltaBias = Vec3(dx[3], dx[4], dx[5])

        // Joseph-form covariance update: P <- (I - K H) P (I - K H)^T + K R K^T
        val ikh = Array(6) { r ->
            DoubleArray(6) { c ->
                val kh = if (c < 3) {
                    kGain[r][0] * h[0][c] + kGain[r][1] * h[1][c] + kGain[r][2] * h[2][c]
                } else 0.0
                (if (r == c) 1.0 else 0.0) - kh
            }
        }
        val joseph = matMulTransposeB(matMul(ikh, p), ikh)
        for (r in 0 until 6) {
            for (c in 0 until 6) {
                joseph[r][c] += rVar * (kGain[r][0] * kGain[c][0] + kGain[r][1] * kGain[c][1] + kGain[r][2] * kGain[c][2])
            }
        }

        injectAndReset(deltaTheta, deltaBias, joseph)
        return innov.norm()
    }

    /** Injects [deltaTheta] and [deltaBias] onto SO(3) x R^3 and applies exact reset Jacobian G = diag(Jr(deltaTheta), I). */
    private fun injectAndReset(deltaTheta: Vec3, deltaBias: Vec3, joseph: Array<DoubleArray>) {
        rotation = (rotation boxplus deltaTheta).reorthogonalize()
        gyroBias += deltaBias

        val gReset = Array(6) { DoubleArray(6) }
        val gTheta = SO3.rightJacobian(deltaTheta)
        gReset[0][0] = gTheta.m00; gReset[0][1] = gTheta.m01; gReset[0][2] = gTheta.m02
        gReset[1][0] = gTheta.m10; gReset[1][1] = gTheta.m11; gReset[1][2] = gTheta.m12
        gReset[2][0] = gTheta.m20; gReset[2][1] = gTheta.m21; gReset[2][2] = gTheta.m22
        gReset[3][3] = 1.0; gReset[4][4] = 1.0; gReset[5][5] = 1.0

        val resetP = matMulTransposeB(matMul(gReset, joseph), gReset)
        copySymmetrized(resetP, p)
    }

    /** Body-frame 3x3 attitude error covariance block P_{theta,theta}. */
    fun bodyAttitudeCov(): Mat3 = Mat3(
        p[0][0], p[0][1], p[0][2],
        p[1][0], p[1][1], p[1][2],
        p[2][0], p[2][1], p[2][2]
    )

    /**
     * World ENU-frame 3x3 attitude covariance via Adjoint transport:
     * P_{theta,W} = Ad(R_WB) * P_{theta,B} * Ad(R_WB)^T = R_WB * P_{theta,B} * R_WB^T.
     */
    fun worldAttitudeCov(): Mat3 = rotation.matrix * bodyAttitudeCov() * rotation.matrix.transpose()

    /**
     * World-ENU 1-sigma global tangent uncertainties in degrees:
     * X = East-axis tilt, Y = North-axis tilt, Z = Yaw (Up).
     * (East/North tilt coincide with body Roll/Pitch when the phone faces North.)
     */
    fun worldAttitudeSigmasDeg(): Vec3 {
        val pw = worldAttitudeCov()
        val deg = 180.0 / PI
        return Vec3(
            sqrt(pw.m00.coerceAtLeast(0.0)) * deg,
            sqrt(pw.m11.coerceAtLeast(0.0)) * deg,
            sqrt(pw.m22.coerceAtLeast(0.0)) * deg
        )
    }

    /** 1-sigma gyro bias uncertainty (X, Y, Z) in rad/s. */
    fun biasSigmasRadPerSec(): Vec3 = Vec3(
        sqrt(p[3][3].coerceAtLeast(0.0)),
        sqrt(p[4][4].coerceAtLeast(0.0)),
        sqrt(p[5][5].coerceAtLeast(0.0))
    )

    /**
     * Generates a closed 3D polyline on the sphere of radius [sphereRadius] representing the
     * [sigmaScale]-sigma attitude uncertainty cone around the body-fixed unit axis [bodyAxis].
     *
     * Demonstrates observability visually: when the magnetometer is disabled, the +Z (tilt)
     * ellipse stays tiny while the +Y (heading) ellipse fans out horizontally along yaw!
     */
    fun uncertaintyEllipseOnSphere(
        bodyAxis: Vec3,
        sphereRadius: Double = 1.03,
        sigmaScale: Double = 3.0,
        segments: Int = 36
    ): List<Vec3> {
        val u = bodyAxis.normalized()
        val ref = if (abs(u.z) < 0.9) Vec3.UNIT_Z else Vec3.UNIT_X
        val e1 = (u cross ref).normalized()
        val e2 = (u cross e1).normalized()

        // Tangential perturbation of u under right perturbation exp([dtheta]_x) u ≈ u + dtheta x u:
        //   e_k . (dtheta x u) = (u x e_k) . dtheta
        val j1 = u cross e1 // = e2
        val j2 = u cross e2 // = -e1
        val pTheta = bodyAttitudeCov()

        val pj1 = pTheta * j1
        val pj2 = pTheta * j2
        val s11 = (j1 dot pj1).coerceAtLeast(1e-10)
        val s12 = j1 dot pj2
        val s22 = (j2 dot pj2).coerceAtLeast(1e-10)

        // Exact 2x2 symmetric eigendecomposition for ellipse principal axes
        val trace = s11 + s22
        val diff = s11 - s22
        val disc = sqrt((diff * diff + 4.0 * s12 * s12).coerceAtLeast(0.0))
        val lam1 = (0.5 * (trace + disc)).coerceAtLeast(1e-10)
        val lam2 = (0.5 * (trace - disc)).coerceAtLeast(1e-10)
        val angle = 0.5 * atan2(2.0 * s12, diff)
        val ca = cos(angle)
        val sa = sin(angle)

        val rad1 = (sigmaScale * sqrt(lam1)).coerceAtMost(PI * 0.48)
        val rad2 = (sigmaScale * sqrt(lam2)).coerceAtMost(PI * 0.48)

        val points = ArrayList<Vec3>(segments + 1)
        for (i in 0..segments) {
            val phi = 2.0 * PI * i / segments
            val a1 = rad1 * cos(phi)
            val a2 = rad2 * sin(phi)
            // Tangent displacements along e1, e2 in body frame
            val t1 = ca * a1 - sa * a2
            val t2 = sa * a1 + ca * a2
            // Small rotation vector dtheta in body frame producing dtheta x u = t1*e1 + t2*e2:
            // dtheta = u x (t1*e1 + t2*e2) = t1*e2 - t2*e1
            val dTheta = e2 * t1 - e1 * t2
            val dirWorld = (rotation * (SO3.exp(dTheta) * u)) * sphereRadius
            points.add(dirWorld)
        }
        return points
    }

    companion object {
        private fun matMul(a: Array<DoubleArray>, b: Array<DoubleArray>): Array<DoubleArray> {
            val out = Array(6) { DoubleArray(6) }
            for (i in 0 until 6) {
                for (k in 0 until 6) {
                    val aik = a[i][k]
                    if (aik == 0.0) continue
                    for (j in 0 until 6) out[i][j] += aik * b[k][j]
                }
            }
            return out
        }

        private fun matMulTransposeB(a: Array<DoubleArray>, b: Array<DoubleArray>): Array<DoubleArray> {
            val out = Array(6) { DoubleArray(6) }
            for (i in 0 until 6) {
                for (j in 0 until 6) {
                    var sum = 0.0
                    for (k in 0 until 6) sum += a[i][k] * b[j][k]
                    out[i][j] = sum
                }
            }
            return out
        }

        private fun copySymmetrized(src: Array<DoubleArray>, dst: Array<DoubleArray>) {
            for (i in 0 until 6) {
                dst[i][i] = src[i][i].coerceAtLeast(1e-12)
                for (j in i + 1 until 6) {
                    val avg = 0.5 * (src[i][j] + src[j][i])
                    dst[i][j] = avg
                    dst[j][i] = avg
                }
            }
        }
    }
}
