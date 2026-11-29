pluginManagement {
    includeBuild("build-logic")
    repositories {
        google {
            content {
                includeGroupByRegex("com\\.android.*")
                includeGroupByRegex("com\\.google.*")
                includeGroupByRegex("androidx.*")
            }
        }
        mavenCentral()
        gradlePluginPortal()
    }
}

// Deterministic R8 (reproducible release APKs, see gradle.properties
// android.r8.threadPoolSize): R8 9.5 races its worker threads while recording
// argument-type-strengthened signatures, so its output (method protos in
// classes.dex and the mapping hash embedded as the map id) depends on thread
// timing, CPU count and how many R8 tasks share AGP's in-process thread pool.
// Running each R8 task in its own worker process gives it its own pool, which
// gradle.properties sizes to one thread: every APK is then byte-identical on
// any machine (F-Droid's builder included) while tasks still run in parallel
// across apps (android.r8.maxWorkers). The version must equal `agp` in
// gradle/libs.versions.toml (settings plugins cannot read the catalog).
plugins {
    id("com.android.settings") version "9.5.0-alpha09"
}

android {
    execution {
        profiles {
            create("deterministicR8") {
                r8 {
                    runInSeparateProcess = true
                    jvmOptions += listOf(
                        "-Xmx3g", "-XX:+UseParallelGC", "-Dfile.encoding=UTF-8",
                        "-XX:ActiveProcessorCount=1",
                        "-Djava.util.concurrent.ForkJoinPool.common.parallelism=1",
                        "-Dcom.android.tools.r8.deterministicdebugging=true",
                    )
                }
            }
        }
        defaultProfile = "deterministicR8"
    }
}

@Suppress("UnstableApiUsage")
dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
    }
}

rootProject.name = "camera"

// Camera app + the shared modules it actually depends on:
// - :camera (phone app) -> :library:ml, :library:wearlink (+ :library, :library:ui,
//   :library:log, :lint-rules via the convention plugins)
// - :camera-wear (Wear OS companion) -> :library:wearlink (+ :library:log)
// - :library -> :sdk:games; :library:ui -> :library
// - Rust: camera_stitch (camera/src/main/rust) -> vision_core
//   (library/vision/src/main/rust); modelrunner (library/ml/src/main/rust)
include(":lint-rules")
include(":library")
include(":library:ui")
include(":library:log")
include(":library:ml")
include(":library:wearlink")
include(":sdk:games")
include(":camera")
include(":camera-wear")
