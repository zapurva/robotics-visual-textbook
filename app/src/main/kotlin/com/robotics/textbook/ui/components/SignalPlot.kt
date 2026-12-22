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
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.ui.theme.LabColors
import kotlin.math.abs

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
    val shape = RoundedCornerShape(12.dp)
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

            // Horizontal zero & +/- 50% gridlines
            drawLine(
                color = LabColors.Border,
                start = Offset(0f, midY),
                end = Offset(w, midY),
                strokeWidth = 1.5f
            )
            drawLine(
                color = LabColors.Border.copy(alpha = 0.45f),
                start = Offset(0f, h * 0.25f),
                end = Offset(w, h * 0.25f),
                strokeWidth = 1f
            )
            drawLine(
                color = LabColors.Border.copy(alpha = 0.45f),
                start = Offset(0f, h * 0.75f),
                end = Offset(w, h * 0.75f),
                strokeWidth = 1f
            )

            if (samples.size < 2) return@Canvas

            val maxAbs = maxOf(
                yLimit.toDouble(),
                samples.maxOf { maxOf(abs(it.x), abs(it.y), abs(it.z)) }
            ).toFloat().coerceAtLeast(1e-3f)

            val stepX = w / (samples.size - 1).coerceAtLeast(1)

            fun drawChannel(selector: (Vec3) -> Double, color: Color) {
                val path = Path()
                samples.forEachIndexed { idx, v ->
                    val x = idx * stepX
                    val norm = (selector(v).toFloat() / maxAbs).coerceIn(-1f, 1f)
                    val y = midY - norm * (h * 0.44f)
                    if (idx == 0) path.moveTo(x, y) else path.lineTo(x, y)
                }
                drawPath(path = path, color = color, style = Stroke(width = 2.6f))
            }

            drawChannel({ it.x }, LabColors.AxisX)
            drawChannel({ it.y }, LabColors.AxisY)
            drawChannel({ it.z }, LabColors.AxisZ)
        }

        // Top-left scale & legend overlay
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .align(Alignment.TopStart),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text(
                text = "±${"%.0f".format(yLimit)} $unit",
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
