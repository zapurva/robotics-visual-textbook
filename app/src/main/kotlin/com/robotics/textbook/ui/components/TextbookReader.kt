package com.robotics.textbook.ui.components

import android.annotation.SuppressLint
import android.graphics.Color as AndroidColor
import android.os.Handler
import android.os.Looper
import android.view.View
import android.webkit.ConsoleMessage
import android.webkit.JavascriptInterface
import android.webkit.WebChromeClient
import android.webkit.WebView
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.Modifier
import androidx.compose.ui.viewinterop.AndroidView
import com.robotics.textbook.diagnostics.CrashStore

private const val KATEX_ASSET_BASE = "file:///android_asset/katex/"

enum class CalloutKind(val cssClass: String, val badge: String) {
    INTUITION("callout-intuition", "INTUITION"),
    HARDWARE("callout-hardware", "HARDWARE REALITY"),
    KEY_TAKEAWAY("callout-takeaway", "KEY TAKEAWAY")
}

data class NotationItem(
    val symbolLatex: String,
    val meaning: String
)

data class DerivationStep(
    val prose: String,
    val equationLatex: String? = null
)

sealed interface TextbookBlock {
    data class Heading(val number: String, val title: String) : TextbookBlock
    data class Prose(val body: String) : TextbookBlock
    data class Equation(val latex: String, val caption: String? = null) : TextbookBlock
    data class Diagram(val svg: String, val caption: String? = null) : TextbookBlock
    data class Callout(val kind: CalloutKind, val title: String, val body: String) : TextbookBlock
    data class Derivation(val title: String, val steps: List<DerivationStep>) : TextbookBlock
    data class LabCheckpoint(
        val title: String,
        val prompt: String,
        val buttonLabel: String,
        val targetLabKey: String
    ) : TextbookBlock
}

data class SelfCheckQuestion(
    val question: String,
    val answer: String
)

data class TextbookChapter(
    val number: Int,
    val title: String,
    val subtitle: String,
    val prerequisites: String,
    val notation: List<NotationItem>,
    val blocks: List<TextbookBlock>,
    val selfChecks: List<SelfCheckQuestion>
)

private class TextbookJsBridge(
    private val onOpenLab: (String) -> Unit
) {
    private val mainHandler = Handler(Looper.getMainLooper())

    @JavascriptInterface
    fun openLab(labKey: String) {
        mainHandler.post { onOpenLab(labKey) }
    }
}

/**
 * Full-screen interactive textbook reader rendered with 100% offline KaTeX,
 * native Chromium momentum scrolling, collapsible derivations, notation tables,
 * self-check Q&As, and clickable "Try in Lab" buttons that jump directly into
 * the matching 3D OpenGL lab tab.
 *
 * Pass [visible] = false while a chapter's Lab tab is active to keep the WebView
 * mounted (preserving exact scroll position and expanded derivations) until the user
 * exits the chapter, at which point [onRelease] destroys the WebView cleanly.
 */
@SuppressLint("SetJavaScriptEnabled")
@Composable
fun TextbookReaderView(
    chapter: TextbookChapter,
    onOpenLab: (String) -> Unit,
    modifier: Modifier = Modifier,
    visible: Boolean = true
) {
    val fullHtml = remember(chapter) { buildChapterHtml(chapter) }
    val latestOnOpenLab by rememberUpdatedState(onOpenLab)

    AndroidView(
        modifier = modifier.fillMaxSize(),
        factory = { context ->
            WebView(context).apply {
                setBackgroundColor(AndroidColor.parseColor("#0B101B"))
                isVerticalScrollBarEnabled = true
                overScrollMode = WebView.OVER_SCROLL_IF_CONTENT_SCROLLS
                visibility = if (visible) View.VISIBLE else View.GONE
                settings.apply {
                    javaScriptEnabled = true
                    allowFileAccess = true
                    allowContentAccess = false
                    blockNetworkLoads = true
                    setSupportZoom(true)
                    builtInZoomControls = true
                    displayZoomControls = false
                }
                webChromeClient = object : WebChromeClient() {
                    override fun onConsoleMessage(msg: ConsoleMessage): Boolean {
                        if (msg.messageLevel() == ConsoleMessage.MessageLevel.ERROR) {
                            CrashStore.logError("TextbookKaTeX", "${msg.message()} (line ${msg.lineNumber()})")
                        }
                        return true
                    }
                }
                addJavascriptInterface(TextbookJsBridge { key -> latestOnOpenLab(key) }, "TextbookBridge")
                tag = fullHtml
                loadDataWithBaseURL(KATEX_ASSET_BASE, fullHtml, "text/html", "UTF-8", null)
            }
        },
        update = { wv ->
            val desiredVis = if (visible) View.VISIBLE else View.GONE
            if (wv.visibility != desiredVis) {
                wv.visibility = desiredVis
            }
            if (wv.tag != fullHtml) {
                wv.tag = fullHtml
                wv.loadDataWithBaseURL(KATEX_ASSET_BASE, fullHtml, "text/html", "UTF-8", null)
            }
        },
        onRelease = { wv ->
            wv.stopLoading()
            wv.removeJavascriptInterface("TextbookBridge")
            wv.loadUrl("about:blank")
            wv.destroy()
        }
    )
}

private val MATH_INLINE_REGEX = Regex("""\\\(.*?\\\)""", RegexOption.DOT_MATCHES_ALL)
private val CODE_REGEX = Regex("""`([^`]+)`""")
private val BOLD_REGEX = Regex("""\*\*(.+?)\*\*""")
private val ITALIC_REGEX = Regex("""(?<!\*)\*([^*]+?)\*(?!\*)""")

private fun formatRichInline(raw: String): String {
    val mathTokens = mutableListOf<String>()
    val codeTokens = mutableListOf<String>()

    var s = escapeHtml(raw)
    // Protect inline KaTeX math and code spans so stars like R^* or Z^* are never parsed as italics
    s = MATH_INLINE_REGEX.replace(s) { match ->
        val idx = mathTokens.size
        mathTokens.add(match.value)
        "\uE000M${idx}\uE001"
    }
    s = CODE_REGEX.replace(s) { match ->
        val idx = codeTokens.size
        codeTokens.add("<code>${match.groupValues[1]}</code>")
        "\uE000C${idx}\uE001"
    }

    s = BOLD_REGEX.replace(s) { "<strong>${it.groupValues[1]}</strong>" }
    s = ITALIC_REGEX.replace(s) { "<em>${it.groupValues[1]}</em>" }

    codeTokens.forEachIndexed { idx, html ->
        s = s.replace("\uE000C${idx}\uE001", html)
    }
    mathTokens.forEachIndexed { idx, tex ->
        s = s.replace("\uE000M${idx}\uE001", tex)
    }
    return s
}

private fun formatParagraphs(raw: String): String = buildString {
    val paragraphs = raw.trim().split(Regex("\n\\s*\n"))
    for (p in paragraphs) {
        val lines = p.lines().filter { it.isNotBlank() }
        val proseRun = mutableListOf<String>()
        val bulletRun = mutableListOf<String>()

        fun flushProse() {
            if (proseRun.isNotEmpty()) {
                append("<p>").append(proseRun.joinToString("<br/>") { formatRichInline(it) }).append("</p>")
                proseRun.clear()
            }
        }

        fun flushBullets() {
            if (bulletRun.isNotEmpty()) {
                append("<ul>")
                for (b in bulletRun) {
                    append("<li>").append(formatRichInline(b)).append("</li>")
                }
                append("</ul>")
                bulletRun.clear()
            }
        }

        for (line in lines) {
            val trimmed = line.trim()
            if (trimmed.startsWith("•")) {
                flushProse()
                bulletRun.add(trimmed.removePrefix("•").trimStart())
            } else {
                flushBullets()
                proseRun.add(trimmed)
            }
        }
        flushProse()
        flushBullets()
    }
}

private fun buildChapterHtml(chapter: TextbookChapter): String {
    val bodyHtml = buildString {
        // Chapter Header Hero
        append("""<div class="hero">""")
        append("""<div class="ch-kicker">CHAPTER ${chapter.number}</div>""")
        append("""<h1>${escapeHtml(chapter.title)}</h1>""")
        append("""<p class="subtitle">${formatRichInline(chapter.subtitle)}</p>""")
        append("""<div class="prereq"><strong>Background:</strong> ${formatRichInline(chapter.prerequisites)}</div>""")
        append("""</div>""")

        // Notation & Frame Conventions Table
        if (chapter.notation.isNotEmpty()) {
            append("""<div class="notation-card">""")
            append("""<div class="card-kicker">NOTATION &amp; CONVENTIONS</div>""")
            append("""<div class="notation-scroll"><table class="notation-table">""")
            for (item in chapter.notation) {
                append("""<tr><td class="sym">\(${escapeHtml(item.symbolLatex)}\)</td><td>${formatRichInline(item.meaning)}</td></tr>""")
            }
            append("""</table></div></div>""")
        }

        // Chapter Blocks
        for (block in chapter.blocks) {
            when (block) {
                is TextbookBlock.Heading -> {
                    append("""<h2><span class="sec-num">${escapeHtml(block.number)}</span> ${escapeHtml(block.title)}</h2>""")
                }

                is TextbookBlock.Prose -> {
                    append(formatParagraphs(block.body))
                }

                is TextbookBlock.Equation -> {
                    append("""<div class="eq-card">""")
                    append("""<div class="eq-scroll">\[${escapeHtml(block.latex)}\]</div>""")
                    if (!block.caption.isNullOrBlank()) {
                        append("""<div class="eq-caption">${formatRichInline(block.caption)}</div>""")
                    }
                    append("""</div>""")
                }

                is TextbookBlock.Diagram -> {
                    append("""<figure class="diagram-card">""")
                    append("""<div class="diagram-svg">${block.svg}</div>""")
                    if (!block.caption.isNullOrBlank()) {
                        append("""<figcaption class="diagram-caption">${formatRichInline(block.caption)}</figcaption>""")
                    }
                    append("""</figure>""")
                }

                is TextbookBlock.Callout -> {
                    append("""<div class="callout ${block.kind.cssClass}">""")
                    append("""<div class="callout-badge">${block.kind.badge}</div>""")
                    append("""<div class="callout-title">${formatRichInline(block.title)}</div>""")
                    append(formatParagraphs(block.body))
                    append("""</div>""")
                }

                is TextbookBlock.Derivation -> {
                    append("""<details class="derivation">""")
                    append("""<summary><span class="chev">▸</span><span class="deriv-tag">DERIVATION</span><span class="summary-text">${formatRichInline(block.title)}</span></summary>""")
                    append("""<div class="deriv-body">""")
                    block.steps.forEachIndexed { idx, step ->
                        append("""<div class="deriv-step">""")
                        append("""<div class="step-label">Step ${idx + 1}</div>""")
                        append(formatParagraphs(step.prose))
                        if (!step.equationLatex.isNullOrBlank()) {
                            append("""<div class="eq-scroll deriv-eq">\[${escapeHtml(step.equationLatex)}\]</div>""")
                        }
                        append("""</div>""")
                    }
                    append("""</div></details>""")
                }

                is TextbookBlock.LabCheckpoint -> {
                    append("""<div class="lab-card">""")
                    append("""<div class="lab-kicker">INTERACTIVE LAB CHECKPOINT</div>""")
                    append("""<div class="lab-title">${formatRichInline(block.title)}</div>""")
                    append(formatParagraphs(block.prompt))
                    append("""<button type="button" class="lab-btn" data-lab-key="${escapeHtml(block.targetLabKey)}">${escapeHtml(block.buttonLabel)} →</button>""")
                    append("""</div>""")
                }
            }
        }

        // Self-Check Questions
        if (chapter.selfChecks.isNotEmpty()) {
            append("""<h2><span class="sec-num">✓</span> Check Your Intuition</h2>""")
            append("""<p class="muted">Pause and reason through each question before tapping to reveal the answer.</p>""")
            chapter.selfChecks.forEachIndexed { idx, q ->
                append("""<details class="self-check">""")
                append("""<summary><span class="chev">▸</span><span class="q-num">Q${idx + 1}.</span><span class="summary-text">${formatRichInline(q.question)}</span></summary>""")
                append("""<div class="check-answer">""")
                append(formatParagraphs(q.answer))
                append("""</div></details>""")
            }
        }
    }

    return """
        <!DOCTYPE html>
        <html>
        <head>
          <meta charset="utf-8" />
          <meta name="viewport" content="width=device-width, initial-scale=1.0" />
          <link rel="stylesheet" href="katex.min.css" />
          <script src="katex.min.js"></script>
          <script src="contrib/auto-render.min.js"></script>
          <style>
            * { box-sizing: border-box; }
            html, body {
              margin: 0;
              padding: 0;
              background: #0B101B;
              color: #CBD5E1;
              font-family: -apple-system, Roboto, sans-serif;
              font-size: 14.5px;
              line-height: 1.66;
              -webkit-text-size-adjust: 100%;
            }
            main {
              padding: 16px 16px 68px 16px;
              max-width: 740px;
              margin: 0 auto;
            }
            .hero {
              background: #131B2E;
              border: 1px solid #283550;
              border-radius: 14px;
              padding: 16px;
              margin-bottom: 16px;
            }
            .ch-kicker {
              color: #38BDF8;
              font-size: 11px;
              font-weight: 700;
              letter-spacing: 1.2px;
              margin-bottom: 4px;
            }
            h1 {
              margin: 0 0 8px 0;
              color: #F8FAFC;
              font-size: 20px;
              line-height: 1.3;
            }
            .subtitle {
              margin: 0 0 10px 0;
              color: #94A3B8;
              font-size: 13.5px;
            }
            .prereq {
              font-size: 12px;
              color: #94A3B8;
              border-top: 1px solid #283550;
              padding-top: 8px;
            }
            h2 {
              margin: 24px 0 10px 0;
              color: #F8FAFC;
              font-size: 16.5px;
              font-weight: 700;
              line-height: 1.35;
              border-bottom: 1px solid #1E293B;
              padding-bottom: 6px;
            }
            .sec-num {
              color: #38BDF8;
              font-family: ui-monospace, monospace;
              margin-right: 4px;
            }
            p {
              margin: 0 0 10px 0;
            }
            strong {
              color: #F1F5F9;
              font-weight: 600;
            }
            code {
              background: #1B263F;
              color: #38BDF8;
              padding: 1px 5px;
              border-radius: 4px;
              font-family: ui-monospace, monospace;
              font-size: 12.5px;
            }
            ul {
              margin: 4px 0 12px 0;
              padding-left: 18px;
            }
            li {
              margin: 0 0 6px 0;
            }
            .muted {
              color: #94A3B8;
              font-size: 13px;
            }
            /* Notation Table */
            .notation-card {
              background: #131B2E;
              border: 1px solid #283550;
              border-radius: 14px;
              padding: 12px 14px;
              margin-bottom: 18px;
            }
            .card-kicker {
              color: #38BDF8;
              font-size: 10.5px;
              font-weight: 700;
              letter-spacing: 1.1px;
              margin-bottom: 8px;
            }
            .notation-scroll {
              overflow-x: auto;
              -webkit-overflow-scrolling: touch;
            }
            .notation-table {
              width: 100%;
              border-collapse: collapse;
              font-size: 13px;
            }
            .notation-table td {
              padding: 6px 4px;
              border-top: 1px solid #1E293B;
              vertical-align: top;
            }
            .notation-table tr:first-child td {
              border-top: none;
            }
            .notation-table td.sym {
              width: 34%;
              padding-right: 10px;
              color: #FBBF24;
              white-space: nowrap;
            }
            /* Display Equations */
            .eq-card {
              background: #0F172A;
              border: 1px solid #283550;
              border-radius: 12px;
              padding: 12px 12px 10px 12px;
              margin: 12px 0 14px 0;
            }
            .eq-scroll {
              overflow-x: auto;
              overflow-y: hidden;
              padding: 2px 0;
              color: #FBBF24;
            }
            .eq-scroll .katex-display {
              margin: 0;
            }
            .eq-scroll .katex {
              color: #FBBF24;
              font-size: 1.05em;
            }
            .eq-caption {
              margin-top: 8px;
              padding-top: 6px;
              border-top: 1px solid #1E293B;
              font-size: 12px;
              color: #94A3B8;
            }
            .katex {
              color: #F1F5F9;
              font-size: 1.03em;
            }
            .notation-table td.sym .katex {
              color: #FBBF24;
            }
            /* Callout Boxes */
            .callout {
              background: #131B2E;
              border: 1px solid #283550;
              border-left-width: 4px;
              border-radius: 12px;
              padding: 12px 14px 8px 14px;
              margin: 14px 0;
            }
            .callout-intuition { border-left-color: #38BDF8; }
            .callout-hardware { border-left-color: #F43F5E; }
            .callout-takeaway { border-left-color: #10B981; }
            .callout-badge {
              font-size: 10px;
              font-weight: 700;
              letter-spacing: 1px;
              margin-bottom: 3px;
            }
            .callout-intuition .callout-badge { color: #38BDF8; }
            .callout-hardware .callout-badge { color: #F43F5E; }
            .callout-takeaway .callout-badge { color: #10B981; }
            .callout-title {
              color: #F8FAFC;
              font-size: 14.5px;
              font-weight: 600;
              margin-bottom: 6px;
            }
            /* Collapsible Derivations */
            details.derivation {
              background: #11192B;
              border: 1px solid #334155;
              border-left: 4px solid #FBBF24;
              border-radius: 12px;
              margin: 14px 0;
              overflow: hidden;
            }
            details.derivation summary {
              list-style: none;
              cursor: pointer;
              padding: 12px 14px;
              color: #F8FAFC;
              font-weight: 600;
              font-size: 13.5px;
              display: flex;
              align-items: flex-start;
              gap: 8px;
              user-select: none;
              -webkit-tap-highlight-color: transparent;
            }
            details.derivation summary::-webkit-details-marker { display: none; }
            details .chev {
              display: inline-block;
              color: #FBBF24;
              transition: transform 0.15s ease;
              font-size: 13px;
              flex-shrink: 0;
              margin-top: 2px;
            }
            details[open] .chev {
              transform: rotate(90deg);
            }
            .summary-text {
              flex: 1;
              min-width: 0;
              overflow-wrap: break-word;
            }
            .deriv-tag {
              background: rgba(251, 191, 36, 0.15);
              color: #FBBF24;
              font-family: ui-monospace, monospace;
              font-size: 10px;
              font-weight: 700;
              padding: 2px 6px;
              border-radius: 4px;
              flex-shrink: 0;
              margin-top: 2px;
            }
            .deriv-body {
              padding: 4px 14px 14px 14px;
              border-top: 1px solid #1E293B;
            }
            .deriv-step {
              margin-top: 10px;
            }
            .step-label {
              color: #38BDF8;
              font-family: ui-monospace, monospace;
              font-size: 11px;
              font-weight: 700;
              text-transform: uppercase;
              margin-bottom: 4px;
            }
            .deriv-eq {
              background: #0B101B;
              border: 1px solid #283550;
              border-radius: 8px;
              padding: 8px 10px;
              margin: 6px 0 8px 0;
            }
            /* Lab Checkpoint Cards */
            .lab-card {
              background: linear-gradient(135deg, rgba(56, 189, 248, 0.12), rgba(19, 27, 46, 0.96));
              border: 1px solid rgba(56, 189, 248, 0.45);
              border-radius: 14px;
              padding: 14px;
              margin: 16px 0;
            }
            .lab-kicker {
              color: #22D3EE;
              font-size: 10.5px;
              font-weight: 700;
              letter-spacing: 1px;
              margin-bottom: 4px;
            }
            .lab-title {
              color: #F8FAFC;
              font-size: 15px;
              font-weight: 700;
              margin-bottom: 6px;
            }
            .lab-btn {
              margin-top: 6px;
              min-height: 44px;
              background: #38BDF8;
              color: #0B101B;
              border: none;
              border-radius: 9px;
              padding: 11px 14px;
              font-size: 13px;
              font-weight: 700;
              width: 100%;
              text-align: center;
              cursor: pointer;
              -webkit-tap-highlight-color: transparent;
            }
            .lab-btn:active {
              opacity: 0.85;
            }
            /* Self-Check Q&A */
            details.self-check {
              background: #131B2E;
              border: 1px solid #283550;
              border-left: 4px solid #10B981;
              border-radius: 12px;
              margin: 10px 0;
              overflow: hidden;
            }
            details.self-check summary {
              list-style: none;
              cursor: pointer;
              padding: 12px 14px;
              color: #F8FAFC;
              font-size: 13.5px;
              display: flex;
              align-items: flex-start;
              gap: 8px;
              user-select: none;
              -webkit-tap-highlight-color: transparent;
            }
            details.self-check summary::-webkit-details-marker { display: none; }
            details.self-check .chev { color: #10B981; }
            .q-num {
              font-weight: 700;
              color: #F1F5F9;
              flex-shrink: 0;
            }
            .check-answer {
              padding: 10px 14px 6px 14px;
              border-top: 1px solid #1E293B;
              color: #CBD5E1;
              font-size: 13.5px;
            }
            /* Offline Inline SVG Diagrams */
            figure.diagram-card {
              margin: 14px 0 16px 0;
              background: #0F172A;
              border: 1px solid #283550;
              border-radius: 12px;
              padding: 10px 10px 8px 10px;
            }
            .diagram-svg svg {
              width: 100%;
              height: auto;
              display: block;
            }
            figcaption.diagram-caption {
              margin-top: 8px;
              padding-top: 6px;
              border-top: 1px solid #1E293B;
              font-size: 12px;
              color: #94A3B8;
            }
          </style>
        </head>
        <body>
          <main id="root">$bodyHtml</main>
          <script>
            document.addEventListener('DOMContentLoaded', function() {
              var root = document.getElementById('root');
              if (root) {
                root.addEventListener('click', function(ev) {
                  var btn = ev.target && ev.target.closest ? ev.target.closest('button.lab-btn[data-lab-key]') : null;
                  if (btn && window.TextbookBridge) {
                    window.TextbookBridge.openLab(btn.getAttribute('data-lab-key'));
                  }
                });
              }
              try {
                renderMathInElement(root, {
                  delimiters: [
                    { left: "\\[", right: "\\]", display: true },
                    { left: "\\(", right: "\\)", display: false }
                  ],
                  throwOnError: false,
                  strict: false
                });
              } catch (e) {
                console.error('Textbook KaTeX error: ' + e);
              }
            });
          </script>
        </body>
        </html>
    """.trimIndent()
}
