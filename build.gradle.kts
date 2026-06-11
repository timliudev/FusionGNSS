plugins {
    id("com.android.application") version "9.2.0" apply false
    // Kotlin support is built into AGP 9+; only the Compose compiler plugin is needed
    id("org.jetbrains.kotlin.plugin.compose") version "2.3.10" apply false
}
