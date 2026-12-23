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
        if (analysis == null || analysis.points.size < 2) {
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

        val pts = analysis.points
        val minLogTau = floor(log10(pts.first().tauSec.coerceAtLeast(1e-4)))
        val maxLogTau = ceil(log10(pts.last().tauSec.coerceAtLeast(1e-3))).coerceAtLeast(minLogTau + 1.0)

        val allAdevs = pts.flatMap { listOf(it.adevX, it.adevY, it.adevZ) }.filter { it > 1e-12 }
        val minLogY = floor(log10((allAdevs.minOrNull() ?: 1e-5))).coerceAtMost(-1.0)
        val maxLogY = ceil(log10((allAdevs.maxOrNull() ?: 1e-1))).coerceAtLeast(minLogY + 1.0)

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

            fun mapY(adev: Double): Float {
                val ly = log10(adev.coerceAtLeast(1e-12))
                val frac = ((ly - minLogY) / (maxLogY - minLogY)).toFloat().coerceIn(0f, 1f)
                return h * (1f - frac)
            }

            // Decade gridlines
            var lx = minLogTau
            while (lx <= maxLogTau + 0.01) {
                val x = ((lx - minLogTau) / (maxLogTau - minLogTau)).toFloat() * w
                drawLine(LabColors.Border.copy(alpha = 0.55f), Offset(x, 0f), Offset(x, h), strokeWidth = 1f)
                lx += 1.0
            }
            var ly = minLogY
            while (ly <= maxLogY + 0.01) {
                val y = h * (1f - ((ly - minLogY) / (maxLogY - minLogY)).toFloat())
                drawLine(LabColors.Border.copy(alpha = 0.55f), Offset(0f, y), Offset(w, y), strokeWidth = 1f)
                ly += 1.0
            }

            // Dashed theoretical -1/2 white-noise slope reference line: sigma(tau) = N_mean / sqrt(tau)
            val meanN = (analysis.whiteNoiseDensity.x + analysis.whiteNoiseDensity.y + analysis.whiteNoiseDensity.z) / 3.0
            if (meanN > 1e-12) {
                val tauStart = 10.0.pow(minLogTau)
                val tauEnd = 10.0.pow(maxLogTau)
                val yStart = meanN / kotlin.math.sqrt(tauStart)
                val yEnd = meanN / kotlin.math.sqrt(tauEnd)
                drawLine(
                    color = LabColors.Accel.copy(alpha = 0.75f),
                    start = Offset(mapX(tauStart), mapY(yStart)),
                    end = Offset(mapX(tauEnd), mapY(yEnd)),
                    strokeWidth = 2.2f,
                    pathEffect = PathEffect.dashPathEffect(floatArrayOf(10f, 8f), 0f)
                )
            }

            // X / Y / Z curves
            fun drawAxis(selector: (com.robotics.textbook.math.AllanPoint) -> Double, color: Color) {
                val path = Path()
                pts.forEachIndexed { idx, p ->
                    val x = mapX(p.tauSec)
                    val y = mapY(selector(p))
                    if (idx == 0) path.moveTo(x, y) else path.lineTo(x, y)
                }
                drawPath(path = path, color = color, style = Stroke(width = 3.2f))
                pts.forEach { p ->
                    drawCircle(color = color, radius = 3.5f, center = Offset(mapX(p.tauSec), mapY(selector(p))))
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
