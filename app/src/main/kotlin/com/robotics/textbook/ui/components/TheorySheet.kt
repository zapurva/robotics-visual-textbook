package com.robotics.textbook.ui.components

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.ModalBottomSheet
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import com.robotics.textbook.ui.theme.LabColors

/**
 * Structured theory section for interactive chapters.
 * - [equation] is pure LaTeX (rendered as a centered display equation box).
 * - [body] supports inline LaTeX delimited by `\(...\)` (ideal inside Kotlin raw strings) and bullet lines starting with `• `.
 */
data class TheorySection(
    val heading: String,
    val equation: String? = null,
    val body: String
)

/**
 * Reusable interactive textbook theory drawer rendering all display and inline math
 * via 100% offline bundled KaTeX.
 */
@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun TheorySheet(
    title: String,
    sections: List<TheorySection>,
    onDismiss: () -> Unit
) {
    val sheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true)
    val htmlBody = remember(title, sections) { buildTheoryHtml(title, sections) }

    ModalBottomSheet(
        onDismissRequest = onDismiss,
        sheetState = sheetState,
        containerColor = LabColors.Surface,
        contentColor = LabColors.TextPrimary
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .verticalScroll(rememberScrollState())
                .padding(horizontal = 18.dp, vertical = 4.dp)
        ) {
            LatexDocumentView(htmlBody = htmlBody)
            Spacer(modifier = Modifier.height(24.dp))
        }
    }
}

private fun buildTheoryHtml(title: String, sections: List<TheorySection>): String = buildString {
    append("<h2>").append(escapeHtml(title)).append("</h2>")
    for (sec in sections) {
        append("<h3>").append(escapeHtml(sec.heading)).append("</h3>")
        if (!sec.equation.isNullOrBlank()) {
            append("<div class=\"eq-box\">\\[")
            append(escapeHtml(sec.equation))
            append("\\]</div>")
        }
        val lines = sec.body.split("\n")
        val bulletLines = lines.filter { it.trimStart().startsWith("•") }
        if (bulletLines.size == lines.size && bulletLines.isNotEmpty()) {
            append("<ul>")
            for (line in lines) {
                val cleaned = line.trimStart().removePrefix("•").trimStart()
                append("<li>").append(escapeHtml(cleaned)).append("</li>")
            }
            append("</ul>")
        } else {
            for (line in lines) {
                if (line.isNotBlank()) {
                    append("<p>").append(escapeHtml(line)).append("</p>")
                }
            }
        }
    }
}
