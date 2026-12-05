# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.0.2] - 2026-12-05

### Fixed
- Aligned the `MapView` launch-overview timeline event markers (`IECO`, `MECO`, `STAGING`, `IGM START`, `SECO / INS`) with the actual `SaturnIBStack` simulation event times so timeline progress matches S-IB separation and staging in the 3D vehicle inset (#3).
- Fixed Windows CI release build line-ending handling (`GIT_CONFIG_*` LF settings) and MinGW C11 / `WIN32` definitions.

## [1.0.1] - 2026-12-04

### Added
- Portable minimal release packaging for `dskymatic-studio` on Linux x86_64 and Windows 11 x86_64:
  - Minimal CMake `install()` layout bundling only runtime assets, `THIRD_PARTY_NOTICES.txt`, and `LICENSES/`.
  - Local Linux packager ([`scripts/package-linux.sh`](scripts/package-linux.sh)) with `$ORIGIN/lib` `DT_RPATH` and bundled non-system shared libraries.
  - Linux download-and-unpack installer ([`scripts/install-linux.sh`](scripts/install-linux.sh)).
  - GitHub Actions release workflow ([`.github/workflows/release.yml`](.github/workflows/release.yml)) building Ubuntu 22.04 and Windows 11 (MSYS2 UCRT64) zip archives plus `SHA256SUMS.txt`.
- Executable-relative runtime discovery for `data/` and `audio/` so `dskymatic-studio` can be launched from any working directory or via symlink.
- `--version` / `-V` CLI flag for `dskymatic-studio`.

### Changed
- Enabled `--max-window` scaling by default in `dskymatic-studio` so the panel scales cleanly to fit the primary display while preserving aspect ratio.
- Replaced `freealut` with direct OpenAL context initialization and a built-in RIFF/PCM WAV loader (with graceful silent fallback when no audio device is present).
- Added Windows OpenGL (`wglGetProcAddress`) portability in `vehicle_inset` and GL header guards across the core renderer.

## [1.0.0] - 2026-12-04

### Added
- Static replica-scale Launch Complex 34 launch pedestal (`data/lc_34/`) in the `vehicle_inset` view, aligned beneath all 8 S-IB hold-down arms and omitted after `MET > 20 s`.
- Monochrome 3D Saturn IB SA-205 `vehicle_inset` view with real 6-DoF S-IB separation, LES/BPC jettison animation, and datetime-accurate ECI solar lighting.
- Stylized 3D launch-overview Earth map (`MapView`, toggled with `v`) using preprocessed GSHHG shoreline/lake binaries and an Apollo 7 mission patch overlay.
- Binary `--save-state-time` and `--resume` support (defaulting to `data/saved-state` at `T-30 s`) plus per-bank OpenAL DSKY relay-click audio.
