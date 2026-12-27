package com.robotics.textbook.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

object LabColors {
    val Background = Color(0xFF0B101B)
    val Surface = Color(0xFF131B2E)
    val SurfaceVariant = Color(0xFF1B263F)
    val Border = Color(0xFF283550)
    val TextPrimary = Color(0xFFF8FAFC)
    val TextSecondary = Color(0xFF94A3B8)
    val Accent = Color(0xFF38BDF8)

    val AxisX = Color(0xFFF43F5E) // Coral Red
    val AxisY = Color(0xFF22C55E) // Emerald Green
    val AxisZ = Color(0xFF38BDF8) // Sky Blue

    val Accel = Color(0xFFFBBF24) // Amber
    val Gyro = Color(0xFF22D3EE)  // Cyan
    val Mag = Color(0xFFC084FC)   // Purple
    val Danger = Color(0xFFEF4444)
    val DangerText = Color(0xFFF87171) // WCAG AA (>4.5:1) on Surface & tinted Danger banners
    val Success = Color(0xFF10B981)
}

private val DarkScheme = darkColorScheme(
    primary = LabColors.Accent,
    onPrimary = LabColors.Background,
    secondary = LabColors.Gyro,
    background = LabColors.Background,
    onBackground = LabColors.TextPrimary,
    surface = LabColors.Surface,
    onSurface = LabColors.TextPrimary,
    surfaceVariant = LabColors.SurfaceVariant,
    onSurfaceVariant = LabColors.TextSecondary,
    error = LabColors.Danger
)

@Composable
fun RoboticsTextbookTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = DarkScheme,
        content = content
    )
}
