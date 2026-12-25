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
 * with X/Y/Z curves and a dashed theoretical -1/2 white-noise slope reference guide.
 */
@Composable
fun AllanPlot(
    analysis: AllanAnalysisResult?,
    unitLabel: String,
    modifier: Modifier = Modifier
) {
    val shape = RoundedCornerShape(14.dp)
    Box(
        modifier = modifier
            .fillMaxWidth()
            .height(220.dp)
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

        Canvas(
            modifier = Modifier
                .fillMaxSize()
                .padding(top = 18.dp, bottom = 18.dp, start = 6.dp, end = 6.dp)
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

            // Decade gridlines (bounded integer loops prevent hangs on extreme/non-finite data)
            for (lxInt in minLogTau.toInt()..maxLogTau.toInt()) {
                val x = ((lxInt.toDouble() - minLogTau) / (maxLogTau - minLogTau)).toFloat() * w
                drawLine(LabColors.Border.copy(alpha = 0.55f), Offset(x, 0f), Offset(x, h), strokeWidth = 1f)
            }
            for (lyInt in minLogY.toInt()..maxLogY.toInt()) {
                val y = h * (1f - ((lyInt.toDouble() - minLogY) / (maxLogY - minLogY)).toFloat())
                drawLine(LabColors.Border.copy(alpha = 0.55f), Offset(0f, y), Offset(w, y), strokeWidth = 1f)
            }

            // Dashed theoretical -1/2 white-noise slope reference line: sigma(tau) = N_mean / sqrt(tau)
            // Drawn unclamped inside clipRect so the geometric -1/2 slope is never distorted at axis borders.
            val meanN = (analysis.whiteNoiseDensity.x + analysis.whiteNoiseDensity.y + analysis.whiteNoiseDensity.z) / 3.0
            if (meanN.isFinite() && meanN > 1e-12) {
                val tauStart = 10.0.pow(minLogTau)
                val tauEnd = 10.0.pow(maxLogTau)
                val yStart = meanN / kotlin.math.sqrt(tauStart)
                val yEnd = meanN / kotlin.math.sqrt(tauEnd)
                if (yStart.isFinite() && yEnd.isFinite() && yStart > 0.0 && yEnd > 0.0) {
                    clipRect {
                        drawLine(
                            color = LabColors.Accel.copy(alpha = 0.75f),
                            start = Offset(mapX(tauStart), mapYRaw(yStart)),
                            end = Offset(mapX(tauEnd), mapYRaw(yEnd)),
                            strokeWidth = 2.2f,
                            pathEffect = PathEffect.dashPathEffect(floatArrayOf(10f, 8f), 0f)
                        )
                    }
                }
            }

            // X / Y / Z curves (skip non-finite / non-positive samples cleanly)
            fun drawAxis(selector: (com.robotics.textbook.math.AllanPoint) -> Double, color: Color) {
                val path = Path()
                var started = false
                val validOffsets = ArrayList<Offset>(pts.size)
                pts.forEach { p ->
                    val v = selector(p)
                    if (p.tauSec.isFinite() && p.tauSec > 1e-12 && v.isFinite() && v > 1e-12) {
                        val pt = Offset(mapX(p.tauSec), mapY(v))
                        validOffsets.add(pt)
                        if (!started) {
                            path.moveTo(pt.x, pt.y)
                            started = true
                        } else {
                            path.lineTo(pt.x, pt.y)
                        }
                    } else {
                        started = false
                    }
                }
                if (validOffsets.size >= 2) {
                    drawPath(path = path, color = color, style = Stroke(width = 3.2f))
                }
                validOffsets.forEach { pt ->
                    drawCircle(color = color, radius = 3.5f, center = pt)
                }
            }

            drawAxis({ it.adevX }, LabColors.AxisX)
            drawAxis({ it.adevY }, LabColors.AxisY)
            drawAxis({ it.adevZ }, LabColors.AxisZ)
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
                fontSize = 10.sp,
                fontFamily = FontFamily.Monospace
            )
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("X", color = LabColors.AxisX, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("Y", color = LabColors.AxisY, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("Z", color = LabColors.AxisZ, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("┄ −½ slope", color = LabColors.Accel, fontSize = 10.sp, fontWeight = FontWeight.Bold)
            }
        }

        // Bottom overlay: X-axis τ range
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .align(Alignment.BottomStart),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text("τ = 10^${minLogTau.toInt()}s", color = LabColors.TextSecondary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
            Text("Cluster time τ (log₁₀ s)", color = LabColors.TextSecondary, fontSize = 10.sp)
            Text("10^${maxLogTau.toInt()}s", color = LabColors.TextSecondary, fontSize = 10.sp, fontFamily = FontFamily.Monospace)
        }
    }
}
