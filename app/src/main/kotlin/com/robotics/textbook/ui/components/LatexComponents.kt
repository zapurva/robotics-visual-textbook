package com.robotics.textbook.ui.components

import android.annotation.SuppressLint
import android.graphics.Color as AndroidColor
import android.os.Handler
import android.os.Looper
import android.webkit.ConsoleMessage
import android.webkit.JavascriptInterface
import android.webkit.WebChromeClient
import android.webkit.WebView
import android.webkit.WebViewClient
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.ui.theme.LabColors
import org.json.JSONObject

private const val KATEX_BASE_URL = "file:///android_asset/katex/"

private class HeightBridge(
    private val onHeightCssPx: (Int) -> Unit
) {
    private val mainHandler = Handler(Looper.getMainLooper())

    @JavascriptInterface
    fun reportHeight(cssPx: Double) {
        val px = cssPx.toInt().coerceAtLeast(24)
        mainHandler.post { onHeightCssPx(px) }
    }
}

internal fun escapeHtml(raw: String): String = raw
    .replace("&", "&amp;")
    .replace("<", "&lt;")
    .replace(">", "&gt;")
    .replace("\"", "&quot;")

/**
 * Renders a rich textbook HTML body with 100% offline KaTeX support for both
 * inline math ($...$) and display math ($$...$$). Auto-measures height so it
 * integrates cleanly inside Compose scrolling containers and ModalBottomSheets.
 */
@SuppressLint("SetJavaScriptEnabled")
@Composable
fun LatexDocumentView(
    htmlBody: String,
    modifier: Modifier = Modifier,
    minHeightDp: Int = 120
) {
    var heightDp by remember(htmlBody) { mutableIntStateOf(minHeightDp) }

    val fullHtml = remember(htmlBody) {
        """
        <!DOCTYPE html>
        <html>
        <head>
          <meta charset="utf-8" />
          <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0" />
          <link rel="stylesheet" href="katex.min.css" />
          <script src="katex.min.js"></script>
          <script src="contrib/auto-render.min.js"></script>
          <style>
            * { box-sizing: border-box; }
            html, body {
              margin: 0;
              padding: 0;
              background: transparent;
              color: #94A3B8;
              font-family: -apple-system, Roboto, sans-serif;
              font-size: 14px;
              line-height: 1.58;
              -webkit-text-size-adjust: 100%;
            }
            h2 {
              margin: 0 0 14px 0;
              color: #38BDF8;
              font-size: 18px;
              font-weight: 700;
            }
            h3 {
              margin: 16px 0 6px 0;
              color: #F8FAFC;
              font-size: 15px;
              font-weight: 600;
            }
            p {
              margin: 0 0 8px 0;
            }
            ul {
              margin: 4px 0 8px 0;
              padding-left: 18px;
            }
            li {
              margin: 0 0 6px 0;
            }
            .eq-box {
              margin: 8px 0 10px 0;
              padding: 10px 12px;
              background: #0B101B;
              border: 1px solid #283550;
              border-radius: 10px;
              color: #FBBF24;
              overflow-x: auto;
              overflow-y: hidden;
            }
            .eq-box .katex-display {
              margin: 0;
            }
            .katex {
              color: #E2E8F0;
              font-size: 1.04em;
            }
            .eq-box .katex {
              color: #FBBF24;
              font-size: 1.05em;
            }
            .content-wrap {
              padding: 2px 2px 16px 2px;
            }
          </style>
        </head>
        <body>
          <div id="root" class="content-wrap">$htmlBody</div>
          <script>
            function reportSize() {
              var el = document.getElementById('root');
              if (el && window.AndroidSize) {
                window.AndroidSize.reportHeight(Math.ceil(el.getBoundingClientRect().height) + 8);
              }
            }
            document.addEventListener('DOMContentLoaded', function() {
              try {
                renderMathInElement(document.getElementById('root'), {
                  delimiters: [
                    { left: "$$", right: "$$", display: true },
                    { left: "\\[", right: "\\]", display: true },
                    { left: "\\(", right: "\\)", display: false },
                    { left: "$", right: "$", display: false }
                  ],
                  throwOnError: false,
                  strict: false
                });
              } catch (e) {
                console.error('KaTeX auto-render error: ' + e);
              }
              reportSize();
              if (document.fonts && document.fonts.ready) {
                document.fonts.ready.then(function() {
                  requestAnimationFrame(reportSize);
                });
              }
              setTimeout(reportSize, 120);
            });
          </script>
        </body>
        </html>
        """.trimIndent()
    }

    AndroidView(
        modifier = modifier
            .fillMaxWidth()
            .height(heightDp.dp),
        factory = { context ->
            WebView(context).apply {
                setBackgroundColor(AndroidColor.TRANSPARENT)
                isVerticalScrollBarEnabled = false
                isHorizontalScrollBarEnabled = false
                overScrollMode = WebView.OVER_SCROLL_NEVER
                settings.apply {
                    javaScriptEnabled = true
                    allowFileAccess = true
                    allowContentAccess = false
                    blockNetworkLoads = true
                    builtInZoomControls = false
                    displayZoomControls = false
                }
                webChromeClient = object : WebChromeClient() {
                    override fun onConsoleMessage(msg: ConsoleMessage): Boolean {
                        if (msg.messageLevel() == ConsoleMessage.MessageLevel.ERROR) {
                            CrashStore.logError("KaTeX", "${msg.message()} (line ${msg.lineNumber()})")
                        }
                        return true
                    }
                }
                addJavascriptInterface(
                    HeightBridge { px -> heightDp = px.coerceAtLeast(minHeightDp) },
                    "AndroidSize"
                )
                tag = fullHtml
                loadDataWithBaseURL(KATEX_BASE_URL, fullHtml, "text/html", "UTF-8", null)
            }
        },
        update = { wv ->
            if (wv.tag != fullHtml) {
                wv.tag = fullHtml
                wv.loadDataWithBaseURL(KATEX_BASE_URL, fullHtml, "text/html", "UTF-8", null)
            }
        },
        onRelease = { wv ->
            wv.stopLoading()
            wv.removeJavascriptInterface("AndroidSize")
            wv.loadUrl("about:blank")
            wv.destroy()
        }
    )
}

/**
 * Compact, flicker-free offline LaTeX equation card for live chapter screens.
 * Loads KaTeX once and updates equations dynamically via evaluateJavascript.
 */
@SuppressLint("SetJavaScriptEnabled")
@Composable
fun LatexFormulaCard(
    latex: String,
    accentHex: String = "#FBBF24",
    modifier: Modifier = Modifier
) {
    var heightDp by remember { mutableIntStateOf(46) }
    var pageReady by remember { mutableStateOf(false) }
    var webViewRef by remember { mutableStateOf<WebView?>(null) }

    val shellHtml = remember {
        """
        <!DOCTYPE html>
        <html>
        <head>
          <meta charset="utf-8" />
          <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0" />
          <link rel="stylesheet" href="katex.min.css" />
          <script src="katex.min.js"></script>
          <style>
            html, body {
              margin: 0;
              padding: 0;
              background: transparent;
              overflow-x: auto;
              overflow-y: hidden;
            }
            #eq {
              display: block;
              width: max-content;
              min-width: 100%;
              box-sizing: border-box;
              text-align: center;
              padding: 6px 8px;
              min-height: 36px;
              color: #FBBF24;
            }
            .katex {
              font-size: 1.05em;
            }
            .katex-display {
              margin: 0;
            }
          </style>
        </head>
        <body>
          <div id="eq"></div>
          <script>
            function reportSize() {
              var el = document.getElementById('eq');
              if (el && window.AndroidSize) {
                window.AndroidSize.reportHeight(Math.ceil(el.getBoundingClientRect().height) + 2);
              }
            }
            window.setFormula = function(tex, colorHex) {
              var el = document.getElementById('eq');
              if (!el || typeof katex === 'undefined') return;
              el.style.color = colorHex;
              try {
                katex.render(tex, el, { displayMode: true, throwOnError: false, strict: false });
              } catch (e) {
                el.textContent = tex;
                console.error('KaTeX render error: ' + e);
              }
              requestAnimationFrame(reportSize);
              if (document.fonts && document.fonts.ready) {
                document.fonts.ready.then(function() { requestAnimationFrame(reportSize); });
              }
            };
          </script>
        </body>
        </html>
        """.trimIndent()
    }

    LaunchedEffect(latex, accentHex, pageReady, webViewRef) {
        val wv = webViewRef ?: return@LaunchedEffect
        if (!pageReady) return@LaunchedEffect
        val jsTex = JSONObject.quote(latex)
        val jsColor = JSONObject.quote(accentHex)
        wv.evaluateJavascript("window.setFormula($jsTex, $jsColor);", null)
    }

    val shape = RoundedCornerShape(10.dp)
    Box(
        modifier = modifier
            .fillMaxWidth()
            .clip(shape)
            .background(LabColors.Background)
            .border(1.dp, LabColors.Border, shape)
            .padding(horizontal = 4.dp, vertical = 2.dp)
    ) {
        AndroidView(
            modifier = Modifier
                .fillMaxWidth()
                .height(heightDp.dp),
            factory = { context ->
                WebView(context).apply {
                    setBackgroundColor(AndroidColor.TRANSPARENT)
                    isVerticalScrollBarEnabled = false
                    overScrollMode = WebView.OVER_SCROLL_NEVER
                    settings.apply {
                        javaScriptEnabled = true
                        allowFileAccess = true
                        allowContentAccess = false
                        blockNetworkLoads = true
                    }
                    webChromeClient = object : WebChromeClient() {
                        override fun onConsoleMessage(msg: ConsoleMessage): Boolean {
                            if (msg.messageLevel() == ConsoleMessage.MessageLevel.ERROR) {
                                CrashStore.logError("KaTeX", "${msg.message()} (line ${msg.lineNumber()})")
                            }
                            return true
                        }
                    }
                    webViewClient = object : WebViewClient() {
                        override fun onPageFinished(view: WebView?, url: String?) {
                            pageReady = true
                        }
                    }
                    addJavascriptInterface(
                        HeightBridge { px -> heightDp = px.coerceIn(38, 160) },
                        "AndroidSize"
                    )
                    webViewRef = this
                    loadDataWithBaseURL(KATEX_BASE_URL, shellHtml, "text/html", "UTF-8", null)
                }
            },
            onRelease = { wv ->
                webViewRef = null
                pageReady = false
                wv.stopLoading()
                wv.removeJavascriptInterface("AndroidSize")
                wv.loadUrl("about:blank")
                wv.destroy()
            }
        )
    }
}
