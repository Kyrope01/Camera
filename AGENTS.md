# AGENTS.md — Camera

> Camera-only repo: the phone camera app (`:camera`), its Wear OS companion (`:camera-wear`),
> and the shared modules they depend on. Stay inside the modules below.

## Modules

| Gradle module | Directory | Notes |
| :--- | :--- | :--- |
| `:camera` | `camera/` | Phone app, `com.vayunmathur.camera`. See `camera/AGENTS.md`. |
| `:camera-wear` | `camera-wear/` | Wear companion, same applicationId. See `camera-wear/AGENTS.md`. |
| `:library` | `library/` | Shared base (nav, DataStore, Room). Depends on `:sdk:games`. |
| `:library:ui` | `library/ui/` | Material 3 wrappers; apps must use these, not `androidx.compose.material*` directly. |
| `:library:log` | `library/log/` | Logging facade; direct `android.util.Log` use is banned by lint. |
| `:library:ml` | `library/ml/` | Vulkan ML runtime (`modelrunner` Rust crate). |
| `:library:wearlink` | `library/wearlink/` | Phone↔watch transport. |
| `:sdk:games` | `sdk/games/` | GameHub contract. |
| `:lint-rules` | `lint-rules/` | Custom lint checks. |

Rust workspace (`Cargo.toml`): `camera/src/main/rust` (`camera_stitch`),
`library/ml/src/main/rust` (`modelrunner`), `library/vision/src/main/rust` (`vision_core`).

## Conventions

- Convention plugins live in `build-logic/` (`common-conventions-app`, `-wear`, `-library`).
  They wire Compose, KSP, detekt (`detekt.yml`), lint (`lint.xml`), Room schema location,
  Rust host libs for unit tests, and reproducible-build settings. Don't duplicate that wiring
  in module build files.
- `version.txt` (2 lines: versionCode, versionName) is the single version source for both APKs.
- No Toast (lint `ToastUsage` is fatal); log through `com.vayunmathur.library.log.Log`.
- Keep `camera/src/main/java/com/vayunmathur/camera/domain/WearCameraProtocol.kt` and its
  `camera-wear` copy in sync (same token stream; each side has a golden-bytes test).

## Verify (slice touched, never whole repo)

```sh
./gradlew :camera:compileDevKotlin
./gradlew :camera:testDevUnitTest
./gradlew :camera:lint :camera:detekt
./gradlew :camera-wear:assembleDev
./gradlew checkMetadata verifyLibraryBoundaries
```

Rust crates are built by Gradle (`rustNativeLib`); for a host-side check run
`cargo check --locked -p camera_stitch -p modelrunner -p vision_core` from the repo root.
