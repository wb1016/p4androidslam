// The Android Gradle plugin and Kotlin plugin are pinned together, and the
// wrapper in gradle/wrapper selects the Gradle line that AGP 8.5 supports.
plugins {
    id("com.android.application") version "8.5.2" apply false
    id("org.jetbrains.kotlin.android") version "2.0.20" apply false
    id("org.jetbrains.kotlin.plugin.compose") version "2.0.20" apply false
}
