package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/** Result of nonlinear Perspective-n-Point (PnP) optimization on SE(3). */
data class PnPResult(
    val poseCW: SE3,
    val initialRmsPx: Double,
    val finalRmsPx: Double,
    val inlierCount: Int,
    val costHistory: List<Double>,
    val iterations: Int,
    val usedHuber: Boolean,
    val rmsHistory: List<Double> = costHistory
)

/**
 * Forster et al. (2017) on-manifold preintegrated IMU factor between keyframes i and j,
 * including exact first-order bias Jacobians so bias updates require O(1) correction
 * without re-integrating raw high-rate IMU samples, plus the 9x9 preintegration noise
 * covariance Sigma_{ij} over tangent errors [delta_phi; delta_v; delta_p] (Forster Eq. A.9).
 */
data class ImuPreintegration(
    val deltaR: SO3,
    val deltaV: Vec3,
    val deltaP: Vec3,
    val dtTotal: Double,
    val sampleCount: Int,
    val biasGyro: Vec3,
    val biasAccel: Vec3,
    val jRbg: Mat3,
    val jVbg: Mat3,
    val jVba: Mat3,
    val jPbg: Mat3,
    val jPba: Mat3,
    val covariance9x9: DoubleArray = DoubleArray(81)
) {
    /** Reads entry (row, col) of the 9x9 noise covariance over [delta_phi(0..2), delta_v(3..5), delta_p(6..8)]. */
    fun covAt(row: Int, col: Int): Double = covariance9x9[row * 9 + col]

    /** O(1) first-order bias correction when gyro/accel biases shift by (dBg, dBa). */
    fun correctedForBiasDelta(dBg: Vec3, dBa: Vec3): Triple<SO3, Vec3, Vec3> {
        val rCorr = deltaR * SO3.exp(jRbg * dBg)
        val vCorr = deltaV + jVbg * dBg + jVba * dBa
        val pCorr = deltaP + jPbg * dBg + jPba * dBa
        return Triple(rCorr, vCorr, pCorr)
    }

    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is ImuPreintegration) return false
        return deltaR == other.deltaR &&
            deltaV == other.deltaV &&
            deltaP == other.deltaP &&
            dtTotal == other.dtTotal &&
            sampleCount == other.sampleCount &&
            biasGyro == other.biasGyro &&
            biasAccel == other.biasAccel &&
            jRbg == other.jRbg &&
            jVbg == other.jVbg &&
            jVba == other.jVba &&
            jPbg == other.jPbg &&
            jPba == other.jPba &&
            covariance9x9.contentEquals(other.covariance9x9)
    }

    override fun hashCode(): Int {
        var result = deltaR.hashCode()
        result = 31 * result + deltaV.hashCode()
        result = 31 * result + deltaP.hashCode()
        result = 31 * result + dtTotal.hashCode()
        result = 31 * result + sampleCount
        result = 31 * result + biasGyro.hashCode()
        result = 31 * result + biasAccel.hashCode()
        result = 31 * result + jRbg.hashCode()
        result = 31 * result + jVbg.hashCode()
        result = 31 * result + jVba.hashCode()
        result = 31 * result + jPbg.hashCode()
        result = 31 * result + jPba.hashCode()
        result = 31 * result + covariance9x9.contentHashCode()
        return result
    }
}

/** Result of Hand-Eye Camera-IMU extrinsic rotation calibration (DeltaR_C * R_CB = R_CB * DeltaR_B). */
data class HandEyeRotationResult(
    val rCamFromBody: SO3,
    val rmsAxisErrorDeg: Double,
    val pairCount: Int,
    val isDegenerate: Boolean = false,
    val axisExcitationRatio: Double = 1.0
)

/** Result of linear Visual-Inertial metric scale & gravity recovery (VINS-Mono / Martinelli style). */
data class VioScaleInitResult(
    val metricScale: Double,
    val gravityWorld: Vec3,
    val gravityNorm: Double,
    val velocitiesWorld: List<Vec3>,
    val conditionNumber: Double,
    val residualRmsMeters: Double,
    val isScaleObservable: Boolean
)

/**
 * Stateful Forster (2017) on-manifold IMU preintegrator accumulating high-rate
 * (omega_B, specificForce_B, dt) samples between two visual keyframes, with exact
 * 9x9 noise covariance propagation (Forster Eq. A.9) and optional RK2 midpoint integration.
 *
 * @param gyroNoiseDensity continuous gyro white-noise density sigma_g in rad / (s * sqrt(Hz))
 * @param accelNoiseDensity continuous accel white-noise density sigma_a in m / (s^2 * sqrt(Hz))
 * @param useMidpoint when true, uses trapezoidal / RK2 midpoint integration between consecutive samples
 */
class ImuPreintegrator(
    val biasGyro: Vec3 = Vec3.ZERO,
    val biasAccel: Vec3 = Vec3.ZERO,
    val gyroNoiseDensity: Double = 0.005,
    val accelNoiseDensity: Double = 0.05,
    val useMidpoint: Boolean = false
) {
    private var dR: SO3 = SO3.IDENTITY
    private var dV: Vec3 = Vec3.ZERO
    private var dP: Vec3 = Vec3.ZERO
    private var dtTotal: Double = 0.0
    private var count: Int = 0

    // First-order bias Jacobians
    private var jRbg: Mat3 = Mat3.ZERO
    private var jVbg: Mat3 = Mat3.ZERO
    private var jVba: Mat3 = Mat3.ZERO
    private var jPbg: Mat3 = Mat3.ZERO
    private var jPba: Mat3 = Mat3.ZERO

    // 9x9 preintegration noise covariance over [delta_phi(0..2), delta_v(3..5), delta_p(6..8)]
    private val cov = Array(9) { DoubleArray(9) }

    // Previous bias-corrected sample for RK2 midpoint mode
    private var prevOmega: Vec3? = null
    private var prevAcc: Vec3? = null

    fun reset() {
        dR = SO3.IDENTITY
        dV = Vec3.ZERO
        dP = Vec3.ZERO
        dtTotal = 0.0
        count = 0
        jRbg = Mat3.ZERO
        jVbg = Mat3.ZERO
        jVba = Mat3.ZERO
        jPbg = Mat3.ZERO
        jPba = Mat3.ZERO
        for (r in 0 until 9) cov[r].fill(0.0)
        prevOmega = null
        prevAcc = null
    }

    /** Integrates one IMU sample (gyro rad/s, specific force m/s^2, step dt s). */
    fun integrate(omegaRaw: Vec3, specificForceRaw: Vec3, dt: Double) {
        if (dt <= 0.0 || dt > 0.25) return
        val omegaCur = omegaRaw - biasGyro
        val accCur = specificForceRaw - biasAccel

        val pOmega = prevOmega
        val pAcc = prevAcc
        val omegaStep = if (useMidpoint && pOmega != null) (pOmega + omegaCur) * 0.5 else omegaCur

        val dPhi = omegaStep * dt
        val dRk = SO3.exp(dPhi)
        val jr = SO3.rightJacobian(dPhi)
        val rMat = dR.matrix
        val halfDt2 = 0.5 * dt * dt

        // Effective body-frame acceleration over [t_k, t_{k+1}] (in frame k) so dR * accEff = accInI
        val accEff = if (useMidpoint && pAcc != null) {
            (pAcc + (dRk * accCur)) * 0.5
        } else {
            accCur
        }
        val accSkew = accEff.hat()

        // Propagate 9x9 noise covariance Sigma_{k+1} = A_k Sigma_k A_k^T + B_k Sigma_eta B_k^T (Forster Eq. A.9)
        propagateCovariance(rMat = rMat, dRkT = dRk.matrix.transpose(), accSkew = accSkew, jr = jr, dt = dt)

        // Update position & velocity bias Jacobians using start-of-step dR and jRbg
        jPba = jPba + jVba * dt - rMat * halfDt2
        jPbg = jPbg + jVbg * dt - (rMat * accSkew * jRbg) * halfDt2
        jVba = jVba - rMat * dt
        jVbg = jVbg - (rMat * accSkew * jRbg) * dt
        jRbg = dRk.matrix.transpose() * jRbg - jr * dt

        // Integrate state on SO(3) x R^3 x R^3
        val accInI = dR * accEff
        dP = dP + dV * dt + accInI * halfDt2
        dV = dV + accInI * dt
        dR = (dR * dRk).reorthogonalize()

        prevOmega = omegaCur
        prevAcc = accCur
        dtTotal += dt
        count++
    }

    private fun propagateCovariance(rMat: Mat3, dRkT: Mat3, accSkew: Mat3, jr: Mat3, dt: Double) {
        val halfDt2 = 0.5 * dt * dt
        val negRAccDt = (rMat * accSkew) * (-dt)
        val negRAccHalfDt2 = (rMat * accSkew) * (-halfDt2)

        // Build 9x9 state-transition matrix A_k
        val a = Array(9) { DoubleArray(9) }
        place3x3(a, 0, 0, dRkT)
        place3x3(a, 3, 0, negRAccDt)
        a[3][3] = 1.0; a[4][4] = 1.0; a[5][5] = 1.0
        place3x3(a, 6, 0, negRAccHalfDt2)
        a[6][3] = dt; a[7][4] = dt; a[8][5] = dt
        a[6][6] = 1.0; a[7][7] = 1.0; a[8][8] = 1.0

        // tmp = A_k * Sigma_k
        val tmp = Array(9) { DoubleArray(9) }
        for (i in 0 until 9) {
            for (k in 0 until 9) {
                val aik = a[i][k]
                if (aik == 0.0) continue
                for (j in 0 until 9) {
                    tmp[i][j] += aik * cov[k][j]
                }
            }
        }

        // next = tmp * A_k^T
        val next = Array(9) { DoubleArray(9) }
        for (i in 0 until 9) {
            for (j in i until 9) {
                var sum = 0.0
                for (k in 0 until 9) sum += tmp[i][k] * a[j][k]
                next[i][j] = sum
                next[j][i] = sum
            }
        }

        // Add B_k * Sigma_eta * B_k^T where Sigma_eta = diag(sigma_g^2 / dt * I3, sigma_a^2 / dt * I3)
        // B_phi = Jr * dt  =>  B_phi * (sigma_g^2 / dt) * B_phi^T = (sigma_g^2 * dt) * Jr * Jr^T
        val varG = gyroNoiseDensity * gyroNoiseDensity * dt
        val varA = accelNoiseDensity * accelNoiseDensity * dt
        val jrJrT = jr * jr.transpose()
        // For accel block: B_v = R * dt, B_p = R * (0.5 * dt^2), R * R^T = I_3, sigma_{a,d}^2 = sigma_a^2 / dt:
        //   v-v: sigma_a^2 * dt * I_3,  v-p: 0.5 * sigma_a^2 * dt^2 * I_3,  p-p: 0.25 * sigma_a^2 * dt^3 * I_3
        val covVV = varA
        val covVP = 0.5 * varA * dt
        val covPP = 0.25 * varA * dt * dt

        addScaled3x3(next, 0, 0, jrJrT, varG)
        for (axis in 0 until 3) {
            next[3 + axis][3 + axis] += covVV
            next[3 + axis][6 + axis] += covVP
            next[6 + axis][3 + axis] += covVP
            next[6 + axis][6 + axis] += covPP
        }

        for (i in 0 until 9) {
            for (j in 0 until 9) {
                cov[i][j] = 0.5 * (next[i][j] + next[j][i])
            }
        }
    }

    private fun place3x3(dst: Array<DoubleArray>, row0: Int, col0: Int, m: Mat3) {
        dst[row0][col0] = m.m00; dst[row0][col0 + 1] = m.m01; dst[row0][col0 + 2] = m.m02
        dst[row0 + 1][col0] = m.m10; dst[row0 + 1][col0 + 1] = m.m11; dst[row0 + 1][col0 + 2] = m.m12
        dst[row0 + 2][col0] = m.m20; dst[row0 + 2][col0 + 1] = m.m21; dst[row0 + 2][col0 + 2] = m.m22
    }

    private fun addScaled3x3(dst: Array<DoubleArray>, row0: Int, col0: Int, m: Mat3, s: Double) {
        dst[row0][col0] += m.m00 * s; dst[row0][col0 + 1] += m.m01 * s; dst[row0][col0 + 2] += m.m02 * s
        dst[row0 + 1][col0] += m.m10 * s; dst[row0 + 1][col0 + 1] += m.m11 * s; dst[row0 + 1][col0 + 2] += m.m12 * s
        dst[row0 + 2][col0] += m.m20 * s; dst[row0 + 2][col0 + 1] += m.m21 * s; dst[row0 + 2][col0 + 2] += m.m22 * s
    }

    fun snapshot(): ImuPreintegration {
        val flatCov = DoubleArray(81)
        for (r in 0 until 9) {
            for (c in 0 until 9) {
                flatCov[r * 9 + c] = cov[r][c]
            }
        }
        return ImuPreintegration(
            deltaR = dR,
            deltaV = dV,
            deltaP = dP,
            dtTotal = dtTotal,
            sampleCount = count,
            biasGyro = biasGyro,
            biasAccel = biasAccel,
            jRbg = jRbg,
            jVbg = jVbg,
            jVba = jVba,
            jPbg = jPbg,
            jPba = jPba,
            covariance9x9 = flatCov
        )
    }
}

/**
 * Capstone Visual-Inertial & SE(3) Nonlinear Optimization algorithms for Chapter 10:
 *  1. Nonlinear PnP on SE(3) via Levenberg-Marquardt with analytical Lie-algebra Jacobians & Huber IRLS
 *  2. Hand-Eye Camera-IMU extrinsic rotation calibration via Wahba/SVD on so(3) axes
 *  3. Linear VIO metric scale & gravity recovery (both free-gravity N>=4 and known-gravity N>=3)
 */
object VisualInertial {

    /**
     * Standard nominal Android portrait back-camera from IMU body frame rotation R_CB:
     *   Body {B}: +X right, +Y up, +Z out of screen
     *   Back Camera {C} (portrait display): +X right, +Y down, +Z into scene (-Z_B)
     *   => R_CB = diag(1, -1, -1) in SO(3) (det = +1).
     */
    val ANDROID_PORTRAIT_R_CAM_FROM_BODY = SO3(
        Mat3(
            1.0, 0.0, 0.0,
            0.0, -1.0, 0.0,
            0.0, 0.0, -1.0
        )
    )

    /**
     * Solves Perspective-n-Point (PnP) on SE(3) minimizing Huber-weighted (or L2) pixel
     * reprojection error using exact left-multiplicative Lie-algebra updates:
     *   T_CW <- exp([d_rho; d_phi]^) * T_CW.
     *
     * Pass [huberDeltaPx] <= 0.0 for pure L2 Gauss-Newton / LM, or > 0 (e.g. 3.0 px)
     * for Huber IRLS outlier robustness.
     */
    fun solvePnPSe3(
        worldPoints: List<Vec3>,
        imagePixels: List<Vec2>,
        k: CameraIntrinsics,
        initialPoseCW: SE3,
        distortion: DistortionCoeffs = DistortionCoeffs.ZERO,
        huberDeltaPx: Double = 3.0,
        maxIterations: Int = 30
    ): PnPResult {
        require(worldPoints.size == imagePixels.size && worldPoints.size >= 4)

        // Undistort pixels once so optimization runs cleanly in ideal pinhole pixel space
        val idealPixels = if (distortion.isZero) {
            imagePixels
        } else {
            imagePixels.map { px ->
                val n = k.unprojectToNormalized(px, distortion)
                Vec2(k.fx * n.x + k.cx, k.fy * n.y + k.cy)
            }
        }

        val useHuber = huberDeltaPx > 0.0
        var pose = initialPoseCW

        val inlierThreshPx = if (useHuber) huberDeltaPx else 3.0

        fun evalCostAndRms(p: SE3): Triple<Double, Double, Int> {
            var cost = 0.0
            var sqSum = 0.0
            var inliers = 0
            for (i in worldPoints.indices) {
                val pc = p * worldPoints[i]
                if (pc.z <= 1e-4) return Triple(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, 0)
                val uHat = k.fx * (pc.x / pc.z) + k.skew * (pc.y / pc.z) + k.cx
                val vHat = k.fy * (pc.y / pc.z) + k.cy
                val rx = uHat - idealPixels[i].x
                val ry = vHat - idealPixels[i].y
                val e2 = rx * rx + ry * ry
                val e = sqrt(e2)
                sqSum += e2
                if (e <= inlierThreshPx) inliers++
                cost += if (useHuber && e > huberDeltaPx) {
                    huberDeltaPx * (e - 0.5 * huberDeltaPx)
                } else {
                    0.5 * e2
                }
            }
            return Triple(cost, sqrt(sqSum / worldPoints.size), inliers)
        }

        var (curCost, initialRms, curInliers) = evalCostAndRms(pose)
        val costHistory = ArrayList<Double>(maxIterations + 1)
        val rmsHistory = ArrayList<Double>(maxIterations + 1)
        costHistory.add(curCost)
        rmsHistory.add(initialRms)

        var mu = 1e-3
        var itersDone = 0
        val j0 = DoubleArray(6)
        val j1 = DoubleArray(6)

        for (iter in 0 until maxIterations) {
            itersDone = iter + 1
            val hMat = Array(6) { DoubleArray(6) }
            val gVec = DoubleArray(6)

            for (i in worldPoints.indices) {
                val pc = pose * worldPoints[i]
                val z = pc.z
                if (z <= 1e-4) continue
                val invZ = 1.0 / z
                val invZ2 = invZ * invZ
                val x = pc.x
                val y = pc.y

                val uHat = k.fx * x * invZ + k.skew * y * invZ + k.cx
                val vHat = k.fy * y * invZ + k.cy
                val rx = uHat - idealPixels[i].x
                val ry = vHat - idealPixels[i].y
                val e = sqrt(rx * rx + ry * ry)
                val w = if (useHuber && e > huberDeltaPx) huberDeltaPx / e else 1.0

                // Exact 2x6 Lie-algebra Jacobian d(u,v) / d[d_rho; d_phi]
                j0[0] = k.fx * invZ
                j0[1] = k.skew * invZ
                j0[2] = -(k.fx * x + k.skew * y) * invZ2
                j0[3] = -k.fx * x * y * invZ2 - k.skew * (1.0 + y * y * invZ2)
                j0[4] = k.fx + k.fx * x * x * invZ2 + k.skew * x * y * invZ2
                j0[5] = (-k.fx * y + k.skew * x) * invZ

                j1[0] = 0.0
                j1[1] = k.fy * invZ
                j1[2] = -k.fy * y * invZ2
                j1[3] = -k.fy - k.fy * y * y * invZ2
                j1[4] = k.fy * x * y * invZ2
                j1[5] = k.fy * x * invZ

                for (a in 0 until 6) {
                    gVec[a] -= w * (j0[a] * rx + j1[a] * ry)
                    for (b in a until 6) {
                        hMat[a][b] += w * (j0[a] * j0[b] + j1[a] * j1[b])
                    }
                }
            }
            for (a in 0 until 6) for (b in 0 until a) hMat[a][b] = hMat[b][a]

            var accepted = false
            var stepNorm = 0.0
            for (dampTry in 0 until 8) {
                val hDamped = Array(6) { r ->
                    DoubleArray(6) { c ->
                        if (r == c) hMat[r][c] + mu * max(hMat[r][c], 1e-6) else hMat[r][c]
                    }
                }
                val dx = LinearAlgebra.solveLinearSystem(hDamped, gVec, eps = 1e-14)
                if (dx == null) {
                    mu *= 10.0
                    continue
                }
                val twist = Twist6(Vec3(dx[0], dx[1], dx[2]), Vec3(dx[3], dx[4], dx[5]))
                val candPose = SE3.exp(twist) * pose
                val (candCost, candRms, candInliers) = evalCostAndRms(candPose)
                if (candCost < curCost) {
                    pose = candPose
                    curCost = candCost
                    curInliers = candInliers
                    costHistory.add(candCost)
                    rmsHistory.add(candRms)
                    stepNorm = twist.norm()
                    mu = max(mu * 0.3, 1e-9)
                    accepted = true
                    break
                } else {
                    mu = min(mu * 5.0, 1e9)
                }
            }
            if (!accepted || stepNorm < 1e-7) break
        }

        val (_, finalRms, finalInliers) = evalCostAndRms(pose)
        return PnPResult(
            poseCW = pose,
            initialRmsPx = initialRms,
            finalRmsPx = finalRms,
            inlierCount = finalInliers,
            costHistory = costHistory,
            iterations = itersDone,
            usedHuber = useHuber,
            rmsHistory = rmsHistory
        )
    }

    /**
     * Hand-Eye Camera-IMU Extrinsic Rotation Calibration:
     * Given synchronized relative rotations (DeltaR_C, DeltaR_B) satisfying
     *   DeltaR_C * R_CB = R_CB * DeltaR_B   <=>   Log(DeltaR_C) = R_CB * Log(DeltaR_B),
     * solves for the exact rotation R_CB in SO(3) via Wahba's SVD projection (Chapter 4!).
     */
    fun calibrateCameraImuRotation(
        pairsCamAndBody: List<Pair<SO3, SO3>>
    ): HandEyeRotationResult? {
        val valid = pairsCamAndBody.filter { (rc, rb) ->
            val nc = rc.log().norm()
            val nb = rb.log().norm()
            nc > 0.03 && nb > 0.03 && nc < PI - 0.1 && nb < PI - 0.1
        }
        if (valid.size < 2) return null

        var b00 = 0.0; var b01 = 0.0; var b02 = 0.0
        var b10 = 0.0; var b11 = 0.0; var b12 = 0.0
        var b20 = 0.0; var b21 = 0.0; var b22 = 0.0

        for ((rc, rb) in valid) {
            val pc = rc.log()
            val pb = rb.log()
            b00 += pc.x * pb.x; b01 += pc.x * pb.y; b02 += pc.x * pb.z
            b10 += pc.y * pb.x; b11 += pc.y * pb.y; b12 += pc.y * pb.z
            b20 += pc.z * pb.x; b21 += pc.z * pb.y; b22 += pc.z * pb.z
        }
        val bMat = Mat3(b00, b01, b02, b10, b11, b12, b20, b21, b22)
        val svd = LinearAlgebra.svd3x3(bMat)
        val s0 = svd.singularValues.x
        val s1 = svd.singularValues.y
        if (!s0.isFinite() || s0 <= 1e-12) return null
        val axisRatio = (s1 / s0).coerceIn(0.0, 1.0)
        // Single-axis (planar) motion leaves rotation about that shared axis unobservable
        val isDegenerate = s1 < 1e-2 * s0
        val rCb = LinearAlgebra.closestRotationSO3(bMat)

        var errSq = 0.0
        for ((rc, rb) in valid) {
            val predRc = rCb * rb * rCb.inverse()
            val diffDeg = (rc.inverse() * predRc).log().norm() * 180.0 / PI
            errSq += diffDeg * diffDeg
        }
        return HandEyeRotationResult(
            rCamFromBody = rCb,
            rmsAxisErrorDeg = sqrt(errSq / valid.size),
            pairCount = valid.size,
            isDegenerate = isDegenerate,
            axisExcitationRatio = axisRatio
        )
    }

    /**
     * Linear Visual-Inertial Metric Scale & Gravity Recovery (VINS-Mono / Martinelli style).
     *
     * Given N keyframes with:
     *  - [bodyRotationsWorld]: R_{W B_k} in SO(3) (k = 0..N-1)
     *  - [unitlessPositionsWorld]: scale-ambiguous visual positions p_bar_k (k = 0..N-1)
     *  - [preintegrations]: N-1 Forster IMU preintegrations between consecutive keyframes
     *  - [knownGravityWorld]: optional known gravity vector g_W in the visual world frame
     *    (allows solving even with N = 3 keyframes; if null, jointly solves for g_W in R^3 requiring N >= 4)
     *  - [leverArmBodyToCam]: optional metric camera-to-IMU offset p_{BC} in meters expressed in body frame
     *    (such that p_{WC_k} = p_{WB_k} + R_{WB_k} * p_{BC}; defaults to zero for collocated sensors).
     *
     * Solves the linear least-squares system A * x = b for velocities v_0..v_{N-2}, (optional g_W), and scale s
     * via direct Householder QR (without forming normal equations A^T A).
     */
    fun solveMetricScaleAndGravity(
        bodyRotationsWorld: List<SO3>,
        unitlessPositionsWorld: List<Vec3>,
        preintegrations: List<ImuPreintegration>,
        knownGravityWorld: Vec3? = null,
        leverArmBodyToCam: Vec3 = Vec3.ZERO
    ): VioScaleInitResult? {
        val nFrames = bodyRotationsWorld.size
        val nInt = preintegrations.size
        if (unitlessPositionsWorld.size != nFrames || nInt != nFrames - 1) return null
        val solveGravity = knownGravityWorld == null
        if (solveGravity && nFrames < 4) return null
        if (!solveGravity && nFrames < 3) return null

        // Unknown vector x:
        //   [v_0 (3), ..., v_{N-2} (3), (g_W (3) if solveGravity), s (1)]
        val gIdx = 3 * nInt
        val sIdx = if (solveGravity) gIdx + 3 else gIdx
        val nVars = sIdx + 1

        // Equations: nInt position constraints (3 eqs each) + (nInt - 1) internal velocity constraints (3 eqs each)
        val nRows = 3 * nInt + 3 * (nInt - 1)
        val aRows = ArrayList<DoubleArray>(nRows)
        val bVals = ArrayList<Double>(nRows)

        for (k in 0 until nInt) {
            val pre = preintegrations[k]
            val dt = pre.dtTotal
            if (dt <= 1e-4) return null
            val rk = bodyRotationsWorld[k]
            val rk1 = bodyRotationsWorld[k + 1]
            val dpBar = unitlessPositionsWorld[k + 1] - unitlessPositionsWorld[k]
            // p_{WB_k} = s * p_bar_k - R_{WB_k} * p_{BC} => moving lever arm to RHS adds +(R_{WB_{k+1}} - R_{WB_k}) * p_{BC}
            val leverShift = (rk1 * leverArmBodyToCam) - (rk * leverArmBodyToCam)
            // Moving -0.5*dt^2 * g_W from LHS to RHS adds +0.5*dt^2 * g_W when gravity is known
            val rhsP = rk * pre.deltaP + leverShift + (knownGravityWorld?.times(0.5 * dt * dt) ?: Vec3.ZERO)

            // Position equation (3 rows):
            //   -dt * v_k - 0.5*dt^2 * g_W + dpBar * s = R_k * deltaP + (R_{k+1} - R_k) * p_{BC}
            for (axis in 0 until 3) {
                val row = DoubleArray(nVars)
                row[3 * k + axis] = -dt
                if (solveGravity) row[gIdx + axis] = -0.5 * dt * dt
                row[sIdx] = when (axis) { 0 -> dpBar.x; 1 -> dpBar.y; else -> dpBar.z }
                aRows.add(row)
                bVals.add(when (axis) { 0 -> rhsP.x; 1 -> rhsP.y; else -> rhsP.z })
            }

            // Internal velocity linkage to next interval k+1 (if k < nInt - 1):
            //   -v_k + v_{k+1} - dt * g_W = R_k * deltaV
            if (k < nInt - 1) {
                // Moving -dt * g_W from LHS to RHS adds +dt * g_W when gravity is known
                val rhsV = rk * pre.deltaV + (knownGravityWorld?.times(dt) ?: Vec3.ZERO)
                for (axis in 0 until 3) {
                    val row = DoubleArray(nVars)
                    row[3 * k + axis] = -1.0
                    row[3 * (k + 1) + axis] = 1.0
                    if (solveGravity) row[gIdx + axis] = -dt
                    aRows.add(row)
                    bVals.add(when (axis) { 0 -> rhsV.x; 1 -> rhsV.y; else -> rhsV.z })
                }
            }
        }

        // Solve min ||A x - b||_2 directly via Householder QR and inspect exact SVD conditioning of R
        val qrRes = LinearAlgebra.solveLeastSquaresQr(
            rows = aRows.toTypedArray(),
            rhs = bVals.toDoubleArray(),
            eps = 1e-12
        )
        val cond = qrRes.conditionNumber
        val sol = qrRes.solution ?: return VioScaleInitResult(
            metricScale = Double.NaN,
            gravityWorld = knownGravityWorld ?: Vec3.ZERO,
            gravityNorm = knownGravityWorld?.norm() ?: 0.0,
            velocitiesWorld = emptyList(),
            conditionNumber = cond,
            residualRmsMeters = Double.NaN,
            isScaleObservable = false
        )

        val scale = sol[sIdx]
        val gravity = if (solveGravity) Vec3(sol[gIdx], sol[gIdx + 1], sol[gIdx + 2]) else knownGravityWorld!!
        val vels = ArrayList<Vec3>(nFrames)
        for (k in 0 until nInt) {
            vels.add(Vec3(sol[3 * k], sol[3 * k + 1], sol[3 * k + 2]))
        }
        // Append final keyframe velocity v_{N-1} from last interval
        val lastPre = preintegrations.last()
        val lastV = vels.last() + gravity * lastPre.dtTotal + bodyRotationsWorld[nInt - 1] * lastPre.deltaV
        vels.add(lastV)

        // Residual RMS across all linear rows
        var resSq = 0.0
        for (r in aRows.indices) {
            var pred = 0.0
            for (c in 0 until nVars) pred += aRows[r][c] * sol[c]
            val d = pred - bVals[r]
            resSq += d * d
        }
        val rms = sqrt(resSq / aRows.size)
        val observable = scale.isFinite() && scale > 0.01 && cond < 250.0 &&
            (!solveGravity || abs(gravity.norm() - 9.81) < 2.5)

        return VioScaleInitResult(
            metricScale = scale,
            gravityWorld = gravity,
            gravityNorm = gravity.norm(),
            velocitiesWorld = vels,
            conditionNumber = cond,
            residualRmsMeters = rms,
            isScaleObservable = observable
        )
    }

    /**
     * Generates a synthetic 4-keyframe 3D visual-inertial trajectory with Forster IMU preintegration
     * for unit testing and the interactive VIO Metric Scale Sandbox.
     *
     * Set [excitationAccel] = 0.0 to simulate a constant-velocity trajectory and demonstrate
     * Martinelli's monocular VIO scale unobservability!
     */
    fun simulateVioTrajectory(
        trueScaleMeters: Double = 1.25,
        excitationAccel: Double = 2.4,
        accelBias: Vec3 = Vec3.ZERO,
        gyroBias: Vec3 = Vec3.ZERO,
        dtPerInterval: Double = 0.55,
        imuHz: Int = 200
    ): SimulatedVioTrajectory {
        val gWorld = Vec3(0.0, 0.0, -9.81)
        val nIntervals = 3 // 4 keyframes
        val stepsPerInt = (dtPerInterval * imuHz).toInt().coerceAtLeast(20)
        val dt = dtPerInterval / stepsPerInt

        // Smooth analytic 3D trajectory p(t) and attitude R_WB(t)
        fun posAt(t: Double): Vec3 = Vec3(
            0.45 * t + 0.22 * excitationAccel * kotlin.math.sin(1.7 * t),
            0.18 * t + 0.16 * excitationAccel * (1.0 - kotlin.math.cos(1.4 * t)),
            0.08 * excitationAccel * kotlin.math.sin(2.3 * t)
        )

        fun accAt(t: Double): Vec3 = Vec3(
            -0.22 * excitationAccel * 1.7 * 1.7 * kotlin.math.sin(1.7 * t),
            0.16 * excitationAccel * 1.4 * 1.4 * kotlin.math.cos(1.4 * t),
            -0.08 * excitationAccel * 2.3 * 2.3 * kotlin.math.sin(2.3 * t)
        )

        fun rotAt(t: Double): SO3 = SO3.exp(Vec3(0.18 * kotlin.math.sin(1.2 * t), 0.14 * kotlin.math.cos(0.9 * t) - 0.14, 0.35 * t))

        val truePositions = ArrayList<Vec3>(nIntervals + 1)
        val bodyRotations = ArrayList<SO3>(nIntervals + 1)
        val preints = ArrayList<ImuPreintegration>(nIntervals)

        for (k in 0..nIntervals) {
            val t = k * dtPerInterval
            truePositions.add(posAt(t))
            bodyRotations.add(rotAt(t))
        }

        for (k in 0 until nIntervals) {
            val pre = ImuPreintegrator(biasGyro = Vec3.ZERO, biasAccel = Vec3.ZERO)
            val tStart = k * dtPerInterval
            for (s in 0 until stepsPerInt) {
                val t0 = tStart + s * dt
                val tMid = t0 + 0.5 * dt
                val r0 = rotAt(t0)
                val r1 = rotAt(t0 + dt)
                val omegaTrue = (r0.inverse() * r1).log() * (1.0 / dt)
                val fTrue = rotAt(tMid).inverse() * (accAt(tMid) - gWorld)
                pre.integrate(omegaTrue + gyroBias, fTrue + accelBias, dt)
            }
            preints.add(pre.snapshot())
        }

        // Unitless monocular SfM positions = truePositions / trueScaleMeters
        val unitlessPos = truePositions.map { (it - truePositions.first()) * (1.0 / trueScaleMeters.coerceAtLeast(1e-3)) }

        return SimulatedVioTrajectory(
            trueScaleMeters = trueScaleMeters,
            trueGravityWorld = gWorld,
            truePositionsMeters = truePositions.map { it - truePositions.first() },
            unitlessPositions = unitlessPos,
            bodyRotations = bodyRotations,
            preintegrations = preints
        )
    }
}

data class SimulatedVioTrajectory(
    val trueScaleMeters: Double,
    val trueGravityWorld: Vec3,
    val truePositionsMeters: List<Vec3>,
    val unitlessPositions: List<Vec3>,
    val bodyRotations: List<SO3>,
    val preintegrations: List<ImuPreintegration>
)
