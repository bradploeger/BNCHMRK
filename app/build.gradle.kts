import java.io.StringReader
import java.util.Properties

plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.compose)
}

/**
 * Configuration-cache-safe loader for the gitignored root `local.properties`.
 * Using `providers.fileContents(...)` ensures Gradle automatically invalidates the
 * configuration cache whenever local dev NTRIP credentials change in `local.properties`.
 */
val localProperties = Properties().apply {
    providers.fileContents(
        rootProject.layout.projectDirectory.file("local.properties"),
    ).asText.orNull?.let { load(StringReader(it)) }
}

/** Reads a raw property value from `local.properties` without trimming (preserves password spaces). */
fun localProp(key: String, default: String = ""): String =
    localProperties.getProperty(key, default)

/** Escapes backslashes and quotes for safe emission into a Java `BuildConfig` String literal. */
fun String.asBuildConfigString(): String =
    "\"${replace("\\", "\\\\").replace("\"", "\\\"")}\""

android {
    namespace = "com.example.nysnetrover"
    compileSdk {
        version = release(37)
    }

    defaultConfig {
        applicationId = "com.example.nysnetrover.capture"
        minSdk = 30
        targetSdk = 37
        versionCode = 1
        versionName = "1.0"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"

        // Safe defaults compiled into all variants (release builds NEVER include local credentials)
        buildConfigField("String", "NYSNET_HOST", "\"rtn.dot.ny.gov\"")
        buildConfigField("int", "NYSNET_PORT", "8080")
        buildConfigField("String", "NYSNET_MOUNTPOINT", "\"net_msm_vrs\"")
        buildConfigField("String", "NYSNET_USERNAME", "\"\"")
        buildConfigField("String", "NYSNET_PASSWORD", "\"\"")
        // Runs the original solver beside the new one and shows both (the q1test build only)
        buildConfigField("boolean", "COMPARE_SOLVERS", "false")
        manifestPlaceholders["appLabel"] = "Rover Capture"
    }

    buildTypes {
        debug {
            // Debug-only prefill from gitignored local.properties so credentials don't need
            // retyping on fresh installs while keeping release APKs free of developer secrets.
            val host = localProp("nysnet.host").trim().ifBlank { "rtn.dot.ny.gov" }
            val port = localProp("nysnet.port").trim().toIntOrNull() ?: 8080
            val mountpoint = localProp("nysnet.mountpoint").trim().ifBlank { "net_msm_vrs" }
            val username = localProp("nysnet.username").trim()
            val password = localProp("nysnet.password")

            buildConfigField("String", "NYSNET_HOST", host.asBuildConfigString())
            buildConfigField("int", "NYSNET_PORT", port.toString())
            buildConfigField("String", "NYSNET_MOUNTPOINT", mountpoint.asBuildConfigString())
            buildConfigField("String", "NYSNET_USERNAME", username.asBuildConfigString())
            buildConfigField("String", "NYSNET_PASSWORD", password.asBuildConfigString())
        }
        // Test build for a tripod over a survey mark. Installs beside Rover Capture, not over it.
        create("q1test") {
            initWith(getByName("debug"))
            applicationIdSuffix = ".q1test"
            matchingFallbacks += "debug"
            buildConfigField("boolean", "COMPARE_SOLVERS", "true")
            manifestPlaceholders["appLabel"] = "Rover Q1 Test"
        }
        release {
            optimization {
                enable = true
                packageScope = setOf("androidx.**", "kotlin.**", "kotlinx.**")
            }
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
    buildFeatures {
        compose = true
        buildConfig = true
    }
}

dependencies {
    // Compose BOM must be applied to both `implementation` and `androidTestImplementation` so
    // unversioned test artifacts (`ui-test-junit4`) resolve in `debugAndroidTestRuntimeClasspath`.
    // Suppress Android Studio's false-positive `AvoidDuplicateDependencies` inspection narrowly.
    @Suppress("AvoidDuplicateDependencies")
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.activity.compose)
    implementation(libs.androidx.compose.material3)
    implementation(libs.androidx.compose.ui)
    implementation(libs.androidx.compose.ui.graphics)
    implementation(libs.androidx.compose.ui.tooling.preview)
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.security.crypto)
    testImplementation(libs.junit)
    @Suppress("AvoidDuplicateDependencies")
    androidTestImplementation(platform(libs.androidx.compose.bom))
    androidTestImplementation(libs.androidx.compose.ui.test.junit4)
    androidTestImplementation(libs.androidx.espresso.core)
    androidTestImplementation(libs.androidx.junit)
    debugImplementation(libs.androidx.compose.ui.test.manifest)
    debugImplementation(libs.androidx.compose.ui.tooling)
}
