package com.robotics.textbook.ui.components

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.clipRect
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.math.AllanAnalysisResult
import com.robotics.textbook.ui.theme.LabColors
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.pow

/**
 * Scientific log-log Allan Deviation plot (log10 sigma_A(tau) vs log10 tau)
 * with X/Y/Z curves, a highlighted tau = 1 s reference line, a dashed theoretical -1/2
 * white-noise slope guide, and a dotted 0-slope 0.664 B bias-instability floor guide.
 */
@Composable
fun AllanPlot(
    analysis: AllanAnalysisResult?,
    unitLabel: String,
    modifier: Modifier = Modifier
) {
    val shape = remember { RoundedCornerShape(14.dp) }
    val pathX = remember { Path() }
    val pathY = remember { Path() }
    val pathZ = remember { Path() }
    val curveStroke = remember { Stroke(width = 3.2f) }
    val whiteNoiseDash = remember { PathEffect.dashPathEffect(floatArrayOf(10f, 8f), 0f) }
    val biasFloorDash = remember { PathEffect.dashPathEffect(floatArrayOf(5f, 6f), 0f) }

    Box(
        modifier = modifier
            .fillMaxWidth()
            .height(226.dp)
            .clip(shape)
            .background(LabColors.Background)
            .border(1.dp, LabColors.Border, shape)
            .padding(12.dp)
    ) {
        val pts = analysis?.points.orEmpty()
        val validTaus = pts.map { it.tauSec }.filter { it.isFinite() && it > 1e-12 }
        val allAdevs = pts.flatMap { listOf(it.adevX, it.adevY, it.adevZ) }.filter { it.isFinite() && it > 1e-12 }

        if (analysis == null || validTaus.size < 2 || allAdevs.isEmpty()) {
            Column(
                modifier = Modifier.align(Alignment.Center),
                horizontalAlignment = Alignment.CenterHorizontally,
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Text(
                    text = "Log–Log Allan Deviation σ_A(τ)",
                    color = LabColors.TextSecondary,
                    fontSize = 13.sp,
                    fontWeight = FontWeight.SemiBold
                )
                Text(
                    text = "Set phone flat on a table and tap Start Capture",
                    color = LabColors.TextSecondary.copy(alpha = 0.7f),
                    fontSize = 11.5.sp
                )
            }
            return@Box
        }

        val minLogTau = floor(log10(validTaus.min().coerceAtLeast(1e-4))).coerceIn(-6.0, 12.0)
        val maxLogTau = ceil(log10(validTaus.max().coerceAtLeast(1e-3)))
            .coerceIn(minLogTau + 1.0, minLogTau + 20.0)

        val minLogY = floor(log10(allAdevs.min())).coerceAtMost(-1.0).coerceIn(-12.0, 12.0)
        val maxLogY = ceil(log10(allAdevs.max()))
            .coerceIn(minLogY + 1.0, minLogY + 20.0)

        val minTauInt = minLogTau.toInt()
        val maxTauInt = maxLogTau.toInt()

        Canvas(
            modifier = Modifier
                .fillMaxSize()
                .padding(top = 18.dp, bottom = 20.dp, start = 6.dp, end = 6.dp)
        ) {
            val w = size.width
            val h = size.height

            fun mapX(tau: Double): Float {
                val lt = log10(tau.coerceAtLeast(1e-6))
                val frac = ((lt - minLogTau) / (maxLogTau - minLogTau)).toFloat().coerceIn(0f, 1f)
                return frac * w
            }

            fun mapYRaw(adev: Double): Float {
                val ly = log10(adev.coerceAtLeast(1e-12))
                val frac = ((ly - minLogY) / (maxLogY - minLogY)).toFloat()
                return h * (1f - frac)
            }

            fun mapY(adev: Double): Float = mapYRaw(adev).coerceIn(0f, h)

            // Decade gridlines — highlight tau = 1 s (10^0) where the -1/2 slope line yields N directly
            for (lxInt in minTauInt..maxTauInt) {
                val x = ((lxInt.toDouble() - minLogTau) / (maxLogTau - minLogTau)).toFloat() * w
                val isOneSec = (lxInt == 0)
                drawLine(
                    color = if (isOneSec) LabColors.Accent.copy(alpha = 0.65f) else LabColors.Border.copy(alpha = 0.55f),
                    start = Offset(x, 0f),
                    end = Offset(x, h),
                    strokeWidth = if (isOneSec) 2.2f else 1f
                )
            }
            for (lyInt in minLogY.toInt()..maxLogY.toInt()) {
                val y = h * (1f - ((lyInt.toDouble() - minLogY) / (maxLogY - minLogY)).toFloat())
                drawLine(LabColors.Border.copy(alpha = 0.55f), Offset(0f, y), Offset(w, y), strokeWidth = 1f)
            }

            // Theoretical guides drawn unclamped inside clipRect so slopes are never distorted at axis borders.
            val meanN = (analysis.whiteNoiseDensity.x + analysis.whiteNoiseDensity.y + analysis.whiteNoiseDensity.z) / 3.0
            val meanB = (analysis.biasInstability.x + analysis.biasInstability.y + analysis.biasInstability.z) / 3.0
            clipRect {
                // Dashed -1/2 white-noise slope reference line: sigma(tau) = N_mean / sqrt(tau)
                if (meanN.isFinite() && meanN > 1e-12) {
                    val tauStart = 10.0.pow(minLogTau)
                    val tauEnd = 10.0.pow(maxLogTau)
                    val yStart = meanN / kotlin.math.sqrt(tauStart)
                    val yEnd = meanN / kotlin.math.sqrt(tauEnd)
                    if (yStart.isFinite() && yEnd.isFinite() && yStart > 0.0 && yEnd > 0.0) {
                        drawLine(
                            color = LabColors.Accel.copy(alpha = 0.78f),
                            start = Offset(mapX(tauStart), mapYRaw(yStart)),
                            end = Offset(mapX(tauEnd), mapYRaw(yEnd)),
                            strokeWidth = 2.2f,
                            pathEffect = whiteNoiseDash
                        )
                    }
                    // Mark the (tau = 1s, sigma = N) intercept point if 1s is within the plot span
                    if (0 in minTauInt..maxTauInt) {
                        val yOne = mapYRaw(meanN)
                        if (yOne in 0f..h) {
                            drawCircle(
                                color = LabColors.Accent,
                                radius = 4.5f,
                                center = Offset(mapX(1.0), yOne)
                            )
                        }
                    }
                }

                // Dotted 0-slope Bias Instability floor guide: sigma_min ≈ 0.664 * B
                val biasFloor = 0.6642824703 * meanB
                if (biasFloor.isFinite() && biasFloor > 1e-12) {
                    val yFloor = mapYRaw(biasFloor)
                    if (yFloor in 0f..h) {
                        drawLine(
                            color = LabColors.Success.copy(alpha = 0.78f),
                            start = Offset(0f, yFloor),
                            end = Offset(w, yFloor),
                            strokeWidth = 2.0f,
                            pathEffect = biasFloorDash
                        )
                    }
                }
            }

            // X / Y / Z curves reusing remembered Path instances (zero Path allocation per frame)
            fun drawAxis(
                path: Path,
                selector: (com.robotics.textbook.math.AllanPoint) -> Double,
                color: Color
            ) {
                path.reset()
                var started = false
                var pointCount = 0
                pts.forEach { p ->
                    val v = selector(p)
                    if (p.tauSec.isFinite() && p.tauSec > 1e-12 && v.isFinite() && v > 1e-12) {
                        val pt = Offset(mapX(p.tauSec), mapY(v))
                        if (!started) {
                            path.moveTo(pt.x, pt.y)
                            started = true
                        } else {
                            path.lineTo(pt.x, pt.y)
                        }
                        pointCount++
                        drawCircle(color = color, radius = 3.5f, center = pt)
                    } else {
                        started = false
                    }
                }
                if (pointCount >= 2) {
                    drawPath(path = path, color = color, style = curveStroke)
                }
            }

            drawAxis(pathX, { it.adevX }, LabColors.AxisX)
            drawAxis(pathY, { it.adevY }, LabColors.AxisY)
            drawAxis(pathZ, { it.adevZ }, LabColors.AxisZ)
        }

        // Top overlay: Y-axis scale + Legend
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .align(Alignment.TopStart),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text(
                text = "σ_A ($unitLabel): 10^${minLogY.toInt()}..10^${maxLogY.toInt()}",
                color = LabColors.TextSecondary,
                fontSize = 9.5.sp,
                fontFamily = FontFamily.Monospace
            )
            Row(horizontalArrangement = Arrangement.spacedBy(7.dp)) {
                Text("X", color = LabColors.AxisX, fontSize = 9.5.sp, fontWeight = FontWeight.Bold)
                Text("Y", color = LabColors.AxisY, fontSize = 9.5.sp, fontWeight = FontWeight.Bold)
                Text("Z", color = LabColors.AxisZ, fontSize = 9.5.sp, fontWeight = FontWeight.Bold)
                Text("┄ −½", color = LabColors.Accel, fontSize = 9.5.sp, fontWeight = FontWeight.Bold)
                Text("┈ .664B", color = LabColors.Success, fontSize = 9.5.sp, fontWeight = FontWeight.Bold)
            }
        }

        // Bottom overlay: Intermediate decade ticks aligned with vertical decade gridlines
        val decadeCount = (maxTauInt - minTauInt + 1).coerceAtLeast(2)
        val stride = if (decadeCount > 6) 2 else 1
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .align(Alignment.BottomStart)
                .padding(horizontal = 4.dp),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            for (d in minTauInt..maxTauInt) {
                val showLabel = (d == 0) || (d == minTauInt) || (d == maxTauInt) || ((d - minTauInt) % stride == 0)
                val label = when {
                    !showLabel -> ""
                    d == 0 -> "1s"
                    else -> "10^$d"
                }
                Text(
                    text = label,
                    color = if (d == 0) LabColors.Accent else LabColors.TextSecondary,
                    fontSize = 9.5.sp,
                    fontWeight = if (d == 0) FontWeight.Bold else FontWeight.Normal,
                    fontFamily = FontFamily.Monospace
                )
            }
        }
    }
}
