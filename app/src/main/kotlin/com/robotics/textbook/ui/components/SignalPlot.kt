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
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.ui.theme.LabColors
import kotlin.math.abs
import java.util.Locale

/**
 * Reusable real-time 3-axis (X/Y/Z) oscilloscope plot rendered on Compose Canvas.
 */
@Composable
fun SignalPlot(
    samples: List<Vec3>,
    yLimit: Float,
    unit: String,
    modifier: Modifier = Modifier
) {
    val shape = remember { RoundedCornerShape(12.dp) }
    val traceStroke = remember { Stroke(width = 2.6f) }
    val pathX = remember { Path() }
    val pathY = remember { Path() }
    val pathZ = remember { Path() }

    val finitePeak = remember(samples) {
        var peak = 0.0
        for (v in samples) {
            if (v.x.isFinite()) peak = maxOf(peak, abs(v.x))
            if (v.y.isFinite()) peak = maxOf(peak, abs(v.y))
            if (v.z.isFinite()) peak = maxOf(peak, abs(v.z))
        }
        peak
    }
    val safeLimit = if (yLimit.isFinite() && yLimit > 0f) yLimit.toDouble() else 1.0
    val maxAbs = maxOf(safeLimit, finitePeak).toFloat().coerceAtLeast(1e-3f)
    val scaleLabel = if (maxAbs < 10f) "±${"%.1f".format(Locale.US, maxAbs)} $unit" else "±${"%.0f".format(Locale.US, maxAbs)} $unit"

    Box(
        modifier = modifier
            .fillMaxWidth()
            .height(132.dp)
            .clip(shape)
            .background(LabColors.Background)
            .border(1.dp, LabColors.Border, shape)
            .padding(horizontal = 10.dp, vertical = 8.dp)
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val w = size.width
            val h = size.height
            val midY = h * 0.5f
            val halfSpan = h * 0.44f
            val halfGridOffset = halfSpan * 0.5f // true ±50% of maxAbs

            // Horizontal zero & true +/- 50% gridlines
            drawLine(
                color = LabColors.Border,
                start = Offset(0f, midY),
                end = Offset(w, midY),
                strokeWidth = 1.5f
            )
            drawLine(
                color = LabColors.Border.copy(alpha = 0.45f),
                start = Offset(0f, midY - halfGridOffset),
                end = Offset(w, midY - halfGridOffset),
                strokeWidth = 1f
            )
            drawLine(
                color = LabColors.Border.copy(alpha = 0.45f),
                start = Offset(0f, midY + halfGridOffset),
                end = Offset(w, midY + halfGridOffset),
                strokeWidth = 1f
            )

            if (samples.size < 2) return@Canvas

            val stepX = w / (samples.size - 1).coerceAtLeast(1)

            fun drawChannel(path: Path, selector: (Vec3) -> Double, color: Color) {
                path.reset()
                var started = false
                var segments = 0
                samples.forEachIndexed { idx, v ->
                    val raw = selector(v)
                    if (raw.isFinite()) {
                        val x = idx * stepX
                        val norm = (raw.toFloat() / maxAbs).coerceIn(-1f, 1f)
                        val y = midY - norm * halfSpan
                        if (!started) {
                            path.moveTo(x, y)
                            started = true
                        } else {
                            path.lineTo(x, y)
                            segments++
                        }
                    } else {
                        started = false
                    }
                }
                if (segments > 0) {
                    drawPath(path = path, color = color, style = traceStroke)
                }
            }

            drawChannel(pathX, { it.x }, LabColors.AxisX)
            drawChannel(pathY, { it.y }, LabColors.AxisY)
            drawChannel(pathZ, { it.z }, LabColors.AxisZ)
        }

        // Top-left dynamic scale & legend overlay
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .align(Alignment.TopStart),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text(
                text = scaleLabel,
                color = LabColors.TextSecondary,
                fontSize = 10.sp,
                fontFamily = FontFamily.Monospace
            )
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("X", color = LabColors.AxisX, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("Y", color = LabColors.AxisY, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("Z", color = LabColors.AxisZ, fontSize = 10.sp, fontWeight = FontWeight.Bold)
            }
        }
    }
}
