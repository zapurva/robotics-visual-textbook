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
