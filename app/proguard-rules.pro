# Keep math & diagnostics classes readable in crash stack traces
-keepattributes SourceFile,LineNumberTable

# Preserve WebView @JavascriptInterface bridge methods (TextbookReader -> Chapter labs)
-keepattributes JavascriptInterface
-keepclassmembers class * {
    @android.webkit.JavascriptInterface <methods>;
}
-keep class com.robotics.textbook.ui.components.TextbookJsBridge {
    *;
}

# Preserve ViewModel constructors invoked reflectively by Compose viewModel()
-keepclassmembers class * extends androidx.lifecycle.ViewModel {
    <init>();
}
