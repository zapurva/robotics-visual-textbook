package com.robotics.textbook.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.ui.theme.LabColors

/**
 * Compact warning banner shown in interactive labs when a required hardware sensor
 * (e.g. magnetometer) is absent on the current device or running in fallback mode.
 */
@Composable
fun SensorAvailabilityBanner(
    message: String,
    modifier: Modifier = Modifier
) {
    Text(
        text = message,
        color = LabColors.Accel,
        fontSize = 11.5.sp,
        fontWeight = FontWeight.Medium,
        modifier = modifier
            .fillMaxWidth()
            .background(LabColors.Accel.copy(alpha = 0.12f), RoundedCornerShape(10.dp))
            .border(1.dp, LabColors.Accel.copy(alpha = 0.45f), RoundedCornerShape(10.dp))
            .padding(horizontal = 12.dp, vertical = 8.dp)
    )
}
