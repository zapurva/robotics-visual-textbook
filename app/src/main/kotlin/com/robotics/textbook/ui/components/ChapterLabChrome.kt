package com.robotics.textbook.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxScope
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.ArrowBack
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.material3.TopAppBar
import androidx.compose.material3.TopAppBarDefaults
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.TextUnit
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.ui.theme.LabColors

/**
 * Shared top-level chapter chrome combining the dark TopAppBar, segmented Read/Lab tab bar,
 * persistent offline KaTeX TextbookReaderView (kept mounted while on lab tabs to preserve
 * scroll offset & expanded derivations), and the active interactive lab slot.
 */
@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun ChapterLabShell(
    title: String,
    subtitle: String,
    subtitleColor: Color = LabColors.TextSecondary,
    subtitleMonospace: Boolean = true,
    onBack: () -> Unit,
    tabLabels: List<String>,
    selectedTabIndex: Int,
    onSelectTab: (Int) -> Unit,
    chapter: TextbookChapter,
    onOpenLab: (String) -> Unit,
    isReadTab: Boolean,
    tabFontSize: TextUnit = 11.5.sp,
    tabHorizontalPadding: Dp = 12.dp,
    topBarActions: @Composable RowScope.() -> Unit = {},
    labContent: @Composable BoxScope.() -> Unit
) {
    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text(title, fontSize = 16.sp, fontWeight = FontWeight.SemiBold)
                        Text(
                            text = subtitle,
                            color = subtitleColor,
                            fontSize = 11.sp,
                            fontFamily = if (subtitleMonospace) FontFamily.Monospace else FontFamily.Default
                        )
                    }
                },
                navigationIcon = {
                    IconButton(onClick = onBack) {
                        Icon(Icons.AutoMirrored.Filled.ArrowBack, contentDescription = "Back")
                    }
                },
                actions = topBarActions,
                colors = TopAppBarDefaults.topAppBarColors(
                    containerColor = LabColors.Surface,
                    titleContentColor = LabColors.TextPrimary,
                    navigationIconContentColor = LabColors.TextPrimary,
                    actionIconContentColor = LabColors.TextPrimary
                )
            )
        }
    ) { padding ->
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(padding)
        ) {
            SegmentedTabBar(
                labels = tabLabels,
                selectedIndex = selectedTabIndex,
                onSelect = onSelectTab,
                fontSize = tabFontSize,
                horizontalPadding = tabHorizontalPadding
            )

            Box(
                modifier = Modifier
                    .weight(1f)
                    .fillMaxWidth()
            ) {
                TextbookReaderView(
                    chapter = chapter,
                    onOpenLab = onOpenLab,
                    visible = isReadTab,
                    modifier = Modifier.fillMaxSize()
                )

                if (!isReadTab) {
                    labContent()
                }
            }
        }
    }
}

/** Segmented capsule tab bar used at the top of each chapter screen. */
@Composable
fun SegmentedTabBar(
    labels: List<String>,
    selectedIndex: Int,
    onSelect: (Int) -> Unit,
    modifier: Modifier = Modifier,
    fontSize: TextUnit = 11.5.sp,
    horizontalPadding: Dp = 12.dp
) {
    Row(
        modifier = modifier
            .fillMaxWidth()
            .background(LabColors.Surface)
            .padding(horizontal = horizontalPadding, vertical = 8.dp)
            .clip(RoundedCornerShape(10.dp))
            .background(LabColors.Background)
            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
            .padding(3.dp),
        horizontalArrangement = Arrangement.spacedBy(3.dp)
    ) {
        labels.forEachIndexed { idx, label ->
            val selected = idx == selectedIndex
            Box(
                modifier = Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(7.dp))
                    .background(if (selected) LabColors.Accent else Color.Transparent)
                    .clickable { onSelect(idx) }
                    .padding(horizontal = 4.dp, vertical = 10.dp),
                contentAlignment = Alignment.Center
            ) {
                Text(
                    text = label,
                    color = if (selected) LabColors.Background else LabColors.TextSecondary,
                    fontSize = fontSize,
                    fontWeight = FontWeight.SemiBold,
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis
                )
            }
        }
    }
}

/**
 * Pinned rounded 3D viewport container kept outside vertical scroll so OpenGL SurfaceView
 * never clips or bleeds under adjacent cards, with HUD overlay support via [BoxScope].
 */
@Composable
fun ViewportOverlayContainer(
    modifier: Modifier = Modifier,
    height: Dp = 255.dp,
    content: @Composable BoxScope.() -> Unit
) {
    Box(
        modifier = modifier
            .fillMaxWidth()
            .height(height)
            .clip(RoundedCornerShape(16.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp)),
        content = content
    )
}

/** Translucent capsule group holding [PillToggle] buttons inside a 3D viewport HUD. */
@Composable
fun PillToggleBar(
    modifier: Modifier = Modifier,
    content: @Composable RowScope.() -> Unit
) {
    Row(
        modifier = modifier
            .padding(10.dp)
            .clip(RoundedCornerShape(10.dp))
            .background(LabColors.Surface.copy(alpha = 0.85f))
            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
            .padding(3.dp),
        horizontalArrangement = Arrangement.spacedBy(3.dp),
        content = content
    )
}

/** Compact segmented pill button for viewport mode / layout toggles (Side-by-Side, Overlay, Body/World). */
@Composable
fun PillToggle(
    label: String,
    selected: Boolean,
    enabled: Boolean = true,
    onClick: () -> Unit
) {
    Text(
        text = label,
        color = when {
            selected -> LabColors.Background
            enabled -> LabColors.TextSecondary
            else -> LabColors.TextSecondary.copy(alpha = 0.35f)
        },
        fontSize = 11.sp,
        fontWeight = FontWeight.SemiBold,
        modifier = Modifier
            .clip(RoundedCornerShape(7.dp))
            .background(if (selected) LabColors.Accent else Color.Transparent)
            .clickable(enabled = enabled, onClick = onClick)
            .padding(horizontal = 9.dp, vertical = 4.dp)
    )
}

/** Full-width evenly spaced row of [MetricReadoutItem] telemetry readouts. */
@Composable
fun MetricReadoutRow(
    modifier: Modifier = Modifier,
    content: @Composable RowScope.() -> Unit
) {
    Row(
        modifier = modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
        content = content
    )
}

/** Monospace scientific telemetry cell (label above bold value). */
@Composable
fun MetricReadoutItem(
    label: String,
    value: String,
    color: Color,
    valueFontSize: TextUnit = 13.5.sp
) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(
            text = value,
            color = color,
            fontSize = valueFontSize,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold
        )
    }
}
