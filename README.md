# Camera

The most featureful open-source camera app — usable as the system camera and from the lockscreen. 100% offline.

Built with modern Android tech (Jetpack Compose, Material 3 You) on a direct Camera2 implementation. All apps are structured to be beginner friendly and readable — it's good to understand the apps that are running on your phone.

## Features

- Photo and video capture, usable as your system camera and from the lockscreen
- Panorama stitching and night mode burst alignment in a native Rust engine
- Portrait mode with on-device segmentation running on a Vulkan compute runtime
- QR and barcode scanning
- Optional GPS geotagging written into EXIF
- Brings camera modes to open source regardless of CameraX support

100% offline

## Modules

| Gradle module | Directory | What it is |
| :--- | :--- | :--- |
| `:camera` | `camera/` | Phone camera app (`com.vayunmathur.camera`) |
| `:camera-wear` | `camera-wear/` | Wear OS companion: live viewfinder + remote controls (same package, WearLink transport) |
| `:library` | `library/` | Shared base: navigation, DataStore, Room, intents DTOs |
| `:library:ui` | `library/ui/` | Curated Material 3 wrappers / Compose shell used by the app |
| `:library:log` | `library/log/` | Repo-wide logging facade (`com.vayunmathur.library.log.Log`) |
| `:library:ml` | `library/ml/` | Vulkan compute ML runtime (portrait segmentation) |
| `:library:wearlink` | `library/wearlink/` | Phone↔watch transport (RFCOMM, no Play services) |
| `:sdk:games` | `sdk/games/` | GameHub contract (pulled in by `:library`) |
| `:lint-rules` | `lint-rules/` | Repo-specific lint checks |

Native Rust crates (Cargo workspace): `camera_stitch` (`camera/src/main/rust`, panorama + night),
`modelrunner` (`library/ml/src/main/rust`, Vulkan ML), `vision_core` (`library/vision/src/main/rust`, CV primitives).

## Build

Requires the Android SDK and the Rust toolchain pinned in `rust-toolchain.toml` (the Gradle build
cross-compiles the Rust crates via cargo; no separate Rust setup needed for an APK build).

```sh
# Dev APK
./gradlew :camera:assembleDev

# Release APK (needs release signing properties, see build-logic conventions)
./gradlew :camera:assembleRelease

# Wear companion
./gradlew :camera-wear:assembleDev

# Unit tests
./gradlew :camera:testDevUnitTest :camera-wear:testDebugUnitTest

# Lint + static analysis
./gradlew :camera:lint :camera:detekt
```

APKs land under `camera/build/outputs/apk/` (and `camera-wear/build/outputs/apk/`). Install with
`adb install` or Android Studio. The version code/name come from `version.txt` at the repo root.

## License

Apache-2.0 (see `LICENSE`). The Rust crates are GPL-2.0-only (see their `Cargo.toml`).
