package com.robotics.textbook.math

import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Lightweight, platform-independent 8-bit/float grayscale image buffer in [0, 1]
 * so feature detection, matching, RANSAC, and sub-pixel corner snapping stay 100% pure-Kotlin
 * and JVM unit-testable (reused across Chapters 8 and 9).
 */
class GrayImage(
    val width: Int,
    val height: Int,
    val data: FloatArray
) {
    init {
        require(data.size == width * height) { "Expected ${width * height} pixels, got ${data.size}" }
    }

    fun at(x: Int, y: Int): Float = data[y * width + x]

    /** Bilinear intensity sampling at continuous pixel coordinates (x, y). */
    fun sampleBilinear(x: Double, y: Double): Double {
        val cx = x.coerceIn(0.0, (width - 1.0001).coerceAtLeast(0.0))
        val cy = y.coerceIn(0.0, (height - 1.0001).coerceAtLeast(0.0))
        val x0 = floor(cx).toInt()
        val y0 = floor(cy).toInt()
        val x1 = min(x0 + 1, width - 1)
        val y1 = min(y0 + 1, height - 1)
        val fx = cx - x0
        val fy = cy - y0

        val v00 = data[y0 * width + x0].toDouble()
        val v10 = data[y0 * width + x1].toDouble()
        val v01 = data[y1 * width + x0].toDouble()
        val v11 = data[y1 * width + x1].toDouble()
        val top = v00 + (v10 - v00) * fx
        val bot = v01 + (v11 - v01) * fx
        return top + (bot - top) * fy
    }

    /** Central-difference image gradient (Ix, Iy) at continuous coordinates (x, y). */
    fun gradientAt(x: Double, y: Double): Vec2 {
        val ix = 0.5 * (sampleBilinear(x + 1.0, y) - sampleBilinear(x - 1.0, y))
        val iy = 0.5 * (sampleBilinear(x, y + 1.0) - sampleBilinear(x, y - 1.0))
        return Vec2(ix, iy)
    }

    companion object {
        /** Converts ARGB_8888 int pixels (from Android Bitmap.getPixels) into a normalized GrayImage. */
        fun fromArgbPixels(argb: IntArray, width: Int, height: Int): GrayImage {
            val out = FloatArray(width * height)
            val inv255 = 1f / 255f
            for (i in out.indices) {
                val p = argb[i]
                val r = (p shr 16) and 0xFF
                val g = (p shr 8) and 0xFF
                val b = p and 0xFF
                out[i] = (0.299f * r + 0.587f * g + 0.114f * b) * inv255
            }
            return GrayImage(width, height, out)
        }
    }
}

/** One snapped interior corner from the Guided Checkerboard sub-pixel detector. */
data class CheckerboardCorner(
    val gridCoord: Vec2,
    val predictedPx: Vec2,
    val refinedPx: Vec2,
    val quality: Double
)

/** Result of RANSAC-robust planar homography estimation between two matched feature sets. */
data class RansacHomographyResult(
    val homography: Mat3,
    val inliers: List<Pair<Vec2, Vec2>>,
    val totalMatches: Int,
    val rmsInlierErrorPx: Double
) {
    val inlierRatio: Double
        get() = if (totalMatches > 0) inliers.size.toDouble() / totalMatches else 0.0
}

/**
 * Pure-Kotlin computer vision front-end:
 *  - Shi-Tomasi minimum-eigenvalue corner detector
 *  - Zero-mean Normalized Cross-Correlation (ZNCC) patch matcher with ratio test & mutual cross-check
 *  - Seeded RANSAC + Normalized DLT homography estimator
 *  - Guided checkerboard interior corner predictor + Förstner / gradient-orthogonality sub-pixel snappper
 */
object ImageFeatures {

    /**
     * Detects well-spaced Shi-Tomasi corners (min eigenvalue of 3x3 structure tensor).
     */
    fun detectShiTomasiCorners(
        img: GrayImage,
        maxCorners: Int = 220,
        minDistance: Int = 10,
        qualityLevel: Double = 0.02,
        borderMargin: Int = 8
    ): List<Vec2> {
        val w = img.width
        val h = img.height
        val margin = borderMargin.coerceAtLeast(2)
        if (w < 2 * margin + 5 || h < 2 * margin + 5) return emptyList()

        val ix = FloatArray(w * h)
        val iy = FloatArray(w * h)
        for (y in 1 until h - 1) {
            val row = y * w
            for (x in 1 until w - 1) {
                val idx = row + x
                ix[idx] = 0.5f * (img.data[idx + 1] - img.data[idx - 1])
                iy[idx] = 0.5f * (img.data[idx + w] - img.data[idx - w])
            }
        }

        val score = FloatArray(w * h)
        var maxScore = 0f
        for (y in margin until h - margin) {
            val row = y * w
            for (x in margin until w - margin) {
                var sxx = 0f
                var syy = 0f
                var sxy = 0f
                for (dy in -1..1) {
                    val rOff = (y + dy) * w + x
                    for (dx in -1..1) {
                        val gx = ix[rOff + dx]
                        val gy = iy[rOff + dx]
                        sxx += gx * gx
                        syy += gy * gy
                        sxy += gx * gy
                    }
                }
                val tr = sxx + syy
                val diff = sxx - syy
                val disc = sqrt(diff * diff + 4f * sxy * sxy)
                val lMin = 0.5f * (tr - disc)
                if (lMin > 0f) {
                    score[row + x] = lMin
                    if (lMin > maxScore) maxScore = lMin
                }
            }
        }

        val thresh = (maxScore * qualityLevel).toFloat()
        if (thresh <= 1e-8f) return emptyList()

        // 3x3 local maximum suppression
        data class Candidate(val x: Double, val y: Double, val s: Float)
        val candidates = ArrayList<Candidate>(512)
        for (y in margin until h - margin) {
            val row = y * w
            for (x in margin until w - margin) {
                val s = score[row + x]
                if (s < thresh) continue
                var isMax = true
                for (dy in -1..1) {
                    val rOff = (y + dy) * w + x
                    for (dx in -1..1) {
                        if (dx == 0 && dy == 0) continue
                        if (score[rOff + dx] > s) {
                            isMax = false
                            break
                        }
                    }
                    if (!isMax) break
                }
                if (isMax) {
                    // Parabolic 1D sub-pixel peak refinement along x and y
                    val sl = score[row + x - 1]
                    val sr = score[row + x + 1]
                    val su = score[(y - 1) * w + x]
                    val sd = score[(y + 1) * w + x]
                    val dxSub = parabolicOffset(sl, s, sr)
                    val dySub = parabolicOffset(su, s, sd)
                    candidates.add(Candidate(x + dxSub, y + dySub, s))
                }
            }
        }

        candidates.sortByDescending { it.s }
        val minDistSq = (minDistance * minDistance).toDouble()
        val selected = ArrayList<Vec2>(min(maxCorners, candidates.size))
        for (c in candidates) {
            var tooClose = false
            for (p in selected) {
                val dx = c.x - p.x
                val dy = c.y - p.y
                if (dx * dx + dy * dy < minDistSq) {
                    tooClose = true
                    break
                }
            }
            if (!tooClose) {
                selected.add(Vec2(c.x, c.y))
                if (selected.size >= maxCorners) break
            }
        }
        return selected
    }

    private fun parabolicOffset(left: Float, center: Float, right: Float): Double {
        val denom = left - 2f * center + right
        if (abs(denom) < 1e-9f) return 0.0
        return (0.5 * (left - right) / denom).coerceIn(-0.5, 0.5)
    }

    /**
     * Matches keypoints between two frames using Zero-Mean Normalized Cross-Correlation (ZNCC)
     * over (2*patchRadius+1)^2 patches, enforcing an additive similarity margin
     * (`bestScore - secondScore >= ratioMargin`, the correlation-space analogue of Lowe's ratio test)
     * AND mutual cross-check.
     */
    fun matchFeaturesZncc(
        imgA: GrayImage,
        ptsA: List<Vec2>,
        imgB: GrayImage,
        ptsB: List<Vec2>,
        patchRadius: Int = 5,
        maxDispPx: Double = 160.0,
        minZncc: Double = 0.72,
        ratioMargin: Double = 0.05
    ): List<Pair<Vec2, Vec2>> {
        if (ptsA.isEmpty() || ptsB.isEmpty()) return emptyList()
        val descA = ptsA.map { extractNormalizedPatch(imgA, it, patchRadius) }
        val descB = ptsB.map { extractNormalizedPatch(imgB, it, patchRadius) }
        val maxDispSq = maxDispPx * maxDispPx

        // Forward A -> B
        val bestBForA = IntArray(ptsA.size) { -1 }
        for (i in ptsA.indices) {
            val da = descA[i] ?: continue
            val pa = ptsA[i]
            var bestScore = -2.0
            var secondScore = -2.0
            var bestJ = -1
            for (j in ptsB.indices) {
                val db = descB[j] ?: continue
                val pb = ptsB[j]
                val dx = pb.x - pa.x
                val dy = pb.y - pa.y
                if (dx * dx + dy * dy > maxDispSq) continue
                val zncc = dotFloat(da, db)
                if (zncc > bestScore) {
                    secondScore = bestScore
                    bestScore = zncc
                    bestJ = j
                } else if (zncc > secondScore) {
                    secondScore = zncc
                }
            }
            if (bestJ >= 0 && bestScore >= minZncc && (bestScore - secondScore) >= ratioMargin) {
                bestBForA[i] = bestJ
            }
        }

        // Backward B -> A for mutual cross-check
        val bestAForB = IntArray(ptsB.size) { -1 }
        for (j in ptsB.indices) {
            val db = descB[j] ?: continue
            val pb = ptsB[j]
            var bestScore = -2.0
            var bestI = -1
            for (i in ptsA.indices) {
                val da = descA[i] ?: continue
                val pa = ptsA[i]
                val dx = pb.x - pa.x
                val dy = pb.y - pa.y
                if (dx * dx + dy * dy > maxDispSq) continue
                val zncc = dotFloat(da, db)
                if (zncc > bestScore) {
                    bestScore = zncc
                    bestI = i
                }
            }
            if (bestI >= 0 && bestScore >= minZncc) {
                bestAForB[j] = bestI
            }
        }

        val matches = ArrayList<Pair<Vec2, Vec2>>()
        for (i in ptsA.indices) {
            val j = bestBForA[i]
            if (j >= 0 && bestAForB[j] == i) {
                matches.add(ptsA[i] to ptsB[j])
            }
        }
        return matches
    }

    private fun extractNormalizedPatch(img: GrayImage, p: Vec2, radius: Int): FloatArray? {
        val side = 2 * radius + 1
        val cx = floor(p.x + 0.5).toInt()
        val cy = floor(p.y + 0.5).toInt()
        if (cx - radius < 0 || cy - radius < 0 || cx + radius >= img.width || cy + radius >= img.height) {
            return null
        }
        val patch = FloatArray(side * side)
        var mean = 0f
        var idx = 0
        for (dy in -radius..radius) {
            val row = (cy + dy) * img.width + cx
            for (dx in -radius..radius) {
                val v = img.data[row + dx]
                patch[idx++] = v
                mean += v
            }
        }
        mean /= patch.size
        var varSum = 0f
        for (k in patch.indices) {
            val v = patch[k] - mean
            patch[k] = v
            varSum += v * v
        }
        val norm = sqrt(varSum)
        if (norm < 1e-4f) return null
        val inv = 1f / norm
        for (k in patch.indices) patch[k] *= inv
        return patch
    }

    private fun dotFloat(a: FloatArray, b: FloatArray): Double {
        var s = 0.0
        for (i in a.indices) s += a[i] * b[i]
        return s
    }

    /**
     * Estimates a robust planar homography H mapping match.first -> match.second using seeded RANSAC
     * with Hartley-normalized DLT, adaptive iteration count N = ceil(log(1-p)/log(1-w^4)),
     * convex orientation-preservation filtering, and symmetric transfer error, followed by
     * least-squares refit on the full consensus inlier set.
     */
    fun estimateHomographyRansac(
        matches: List<Pair<Vec2, Vec2>>,
        inlierThreshPx: Double = 3.0,
        maxIters: Int = 350,
        seed: Long = 1337L,
        confidence: Double = 0.995
    ): RansacHomographyResult? {
        if (matches.size < 4) return null
        val rng = java.util.Random(seed)
        val threshSq = inlierThreshPx * inlierThreshPx
        val logOneMinusP = kotlin.math.ln((1.0 - confidence).coerceIn(1e-9, 0.5))

        var bestInlierIndices = IntArray(0)
        var bestErrorSum = Double.POSITIVE_INFINITY
        val sampleIdx = IntArray(4)
        var effectiveMaxIters = maxIters

        var iter = 0
        while (iter < effectiveMaxIters) {
            iter++
            // Draw 4 distinct indices
            var k = 0
            var tries = 0
            while (k < 4 && tries < 40) {
                tries++
                val cand = rng.nextInt(matches.size)
                var dup = false
                for (prev in 0 until k) if (sampleIdx[prev] == cand) { dup = true; break }
                if (!dup) sampleIdx[k++] = cand
            }
            if (k < 4) break

            val src4 = listOf(matches[sampleIdx[0]].first, matches[sampleIdx[1]].first, matches[sampleIdx[2]].first, matches[sampleIdx[3]].first)
            val dst4 = listOf(matches[sampleIdx[0]].second, matches[sampleIdx[1]].second, matches[sampleIdx[2]].second, matches[sampleIdx[3]].second)
            if (isDegenerateQuad(src4) || isDegenerateQuad(dst4) || !preservesQuadOrientation(src4, dst4)) continue

            val res = HomographySolver.solveDlt(src4, dst4, normalize = true) ?: continue
            val h = res.h
            val hInv = res.hInverse ?: continue

            val inliers = IntArray(matches.size)
            var count = 0
            var errSum = 0.0
            for (i in matches.indices) {
                val p1 = matches[i].first
                val p2 = matches[i].second
                val p2Hat = HomographySolver.apply(h, p1) ?: continue
                val p1Hat = HomographySolver.apply(hInv, p2) ?: continue
                val symErrSq = 0.5 * ((p2Hat - p2).normSq() + (p1Hat - p1).normSq())
                if (symErrSq < threshSq) {
                    inliers[count++] = i
                    errSum += symErrSq
                }
            }

            if (count > bestInlierIndices.size || (count == bestInlierIndices.size && errSum < bestErrorSum)) {
                bestInlierIndices = inliers.copyOf(count)
                bestErrorSum = errSum
                val w = (count.toDouble() / matches.size).coerceIn(1e-6, 1.0)
                val w4 = w * w * w * w
                if (w4 >= 1.0 - 1e-12) {
                    effectiveMaxIters = min(effectiveMaxIters, max(iter, 16))
                } else {
                    val adaptiveN = kotlin.math.ceil(logOneMinusP / kotlin.math.ln(1.0 - w4)).toInt()
                    effectiveMaxIters = min(effectiveMaxIters, max(adaptiveN, 20))
                }
            }
        }

        if (bestInlierIndices.size < 4) return null

        val inlierMatches = bestInlierIndices.map { matches[it] }
        val finalRes = HomographySolver.solveDlt(
            src = inlierMatches.map { it.first },
            dst = inlierMatches.map { it.second },
            normalize = true
        ) ?: return null

        return RansacHomographyResult(
            homography = finalRes.h,
            inliers = inlierMatches,
            totalMatches = matches.size,
            rmsInlierErrorPx = finalRes.rmsReprojectionError
        )
    }

    internal fun isDegenerateQuad(pts: List<Vec2>): Boolean {
        if (pts.size != 4) return true
        // Reject if any 3 points are nearly collinear
        val triples = arrayOf(
            Triple(0, 1, 2), Triple(0, 1, 3), Triple(0, 2, 3), Triple(1, 2, 3)
        )
        for ((a, b, c) in triples) {
            val u = pts[b] - pts[a]
            val v = pts[c] - pts[a]
            val cross = abs(u.x * v.y - u.y * v.x)
            val scale = u.norm() * v.norm()
            if (scale < 1e-3 || cross < 0.04 * scale) return true
        }
        return false
    }

    /**
     * Checks that a planar homography mapping [src] -> [dst] preserves cyclic triangle orientation
     * across all 4 point triples (rejecting physically impossible reflected or bowtie 4-point samples
     * where the plane would cross the camera's principal plane between points).
     */
    internal fun preservesQuadOrientation(src: List<Vec2>, dst: List<Vec2>): Boolean {
        if (src.size != 4 || dst.size != 4) return false
        val triples = arrayOf(
            Triple(0, 1, 2), Triple(0, 1, 3), Triple(0, 2, 3), Triple(1, 2, 3)
        )
        for ((a, b, c) in triples) {
            val sCross = (src[b].x - src[a].x) * (src[c].y - src[a].y) - (src[b].y - src[a].y) * (src[c].x - src[a].x)
            val dCross = (dst[b].x - dst[a].x) * (dst[c].y - dst[a].y) - (dst[b].y - dst[a].y) * (dst[c].x - dst[a].x)
            if (sCross * dCross <= 0.0) return false
        }
        return true
    }

    /**
     * Guided Checkerboard Interior Corner Detector & Sub-Pixel Refiner:
     *
     * Given 4 user-aligned outer inner-corners [TL, TR, BR, BL] of a (cols x rows) checkerboard
     * inner-corner grid, fits an initial homography prior H_0 to predict all (cols * rows) saddle
     * locations, then runs:
     *  1. Local Gaussian-weighted Shi-Tomasi peak search (handles lens distortion shifts up to searchRadius px)
     *  2. Iterative Förstner / OpenCV-style gradient-orthogonality sub-pixel refinement (cornerSubPix)
     *     achieving ~0.05-0.20 px precision.
     */
    fun refineCheckerboardCorners(
        img: GrayImage,
        outerCornersPx: List<Vec2>,
        cols: Int,
        rows: Int,
        squareSize: Double = 1.0,
        searchRadius: Int = 8,
        subPixRadius: Int = 4
    ): List<CheckerboardCorner>? {
        if (outerCornersPx.size != 4 || cols < 2 || rows < 2) return null

        val halfW = (cols - 1) * squareSize * 0.5
        val halfH = (rows - 1) * squareSize * 0.5
        val outerMetric = listOf(
            Vec2(-halfW, -halfH),
            Vec2(halfW, -halfH),
            Vec2(halfW, halfH),
            Vec2(-halfW, halfH)
        )
        val hPrior = HomographySolver.solveDlt(outerMetric, outerCornersPx, normalize = true)?.h ?: return null

        val gridPts = CameraCalibration.generateCheckerboardPlane(cols, rows, squareSize)
        val results = ArrayList<CheckerboardCorner>(gridPts.size)
        val sigmaSq = (searchRadius * 0.65) * (searchRadius * 0.65)

        for (gp in gridPts) {
            val pred = HomographySolver.apply(hPrior, gp) ?: return null

            // Stage 1: Coarse local peak search for Shi-Tomasi cornerness near predicted pixel
            val cx0 = floor(pred.x + 0.5).toInt()
            val cy0 = floor(pred.y + 0.5).toInt()
            var bestX = pred.x
            var bestY = pred.y
            var bestScore = -1.0

            val xMin = max(3, cx0 - searchRadius)
            val xMax = min(img.width - 4, cx0 + searchRadius)
            val yMin = max(3, cy0 - searchRadius)
            val yMax = min(img.height - 4, cy0 + searchRadius)

            for (y in yMin..yMax) {
                for (x in xMin..xMax) {
                    val lMin = localShiTomasi(img, x, y)
                    val distSq = (x - pred.x) * (x - pred.x) + (y - pred.y) * (y - pred.y)
                    val weighted = lMin * exp(-0.5 * distSq / sigmaSq)
                    if (weighted > bestScore) {
                        bestScore = weighted
                        bestX = x.toDouble()
                        bestY = y.toDouble()
                    }
                }
            }

            // Stage 2: Iterative Förstner / OpenCV cornerSubPix gradient-orthogonality refinement
            // Accumulated in local offsets (dx, dy) relative to (qx, qy) to avoid cancellation on 4K coordinates.
            var qx = bestX
            var qy = bestY
            val subSigmaSq = (subPixRadius * 0.7) * (subPixRadius * 0.7)
            for (iter in 0 until 6) {
                var a00 = 0.0
                var a01 = 0.0
                var a11 = 0.0
                var b0 = 0.0
                var b1 = 0.0

                for (dy in -subPixRadius..subPixRadius) {
                    for (dx in -subPixRadius..subPixRadius) {
                        val px = qx + dx
                        val py = qy + dy
                        if (px < 2.0 || py < 2.0 || px > img.width - 3.0 || py > img.height - 3.0) continue
                        val g = img.gradientAt(px, py)
                        val w = exp(-0.5 * (dx * dx + dy * dy) / subSigmaSq)
                        val gxx = w * g.x * g.x
                        val gxy = w * g.x * g.y
                        val gyy = w * g.y * g.y
                        a00 += gxx
                        a01 += gxy
                        a11 += gyy
                        b0 += gxx * dx + gxy * dy
                        b1 += gxy * dx + gyy * dy
                    }
                }
                val det = a00 * a11 - a01 * a01
                if (det < 1e-10) break
                val stepX = (a11 * b0 - a01 * b1) / det
                val stepY = (-a01 * b0 + a00 * b1) / det
                val nx = qx + stepX
                val ny = qy + stepY
                // Guard against runaway jump
                if (hypot(nx - bestX, ny - bestY) > subPixRadius + 1.5) break
                val step = hypot(stepX, stepY)
                qx = nx
                qy = ny
                if (step < 1e-3) break
            }

            results.add(
                CheckerboardCorner(
                    gridCoord = gp,
                    predictedPx = pred,
                    refinedPx = Vec2(qx, qy),
                    quality = bestScore.coerceAtLeast(0.0)
                )
            )
        }
        return results
    }

    private fun localShiTomasi(img: GrayImage, cx: Int, cy: Int): Double {
        var sxx = 0.0
        var syy = 0.0
        var sxy = 0.0
        for (dy in -1..1) {
            val row = (cy + dy) * img.width + cx
            for (dx in -1..1) {
                val idx = row + dx
                val gx = 0.5 * (img.data[idx + 1] - img.data[idx - 1])
                val gy = 0.5 * (img.data[idx + img.width] - img.data[idx - img.width])
                sxx += gx * gx
                syy += gy * gy
                sxy += gx * gy
            }
        }
        val tr = sxx + syy
        val diff = sxx - syy
        val disc = sqrt(diff * diff + 4.0 * sxy * sxy)
        return 0.5 * (tr - disc)
    }
}
