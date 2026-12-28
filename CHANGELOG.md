# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.1.12] - 2026-12-28

### Changed
- **Enlarged Debug Pane Text & Taller Main View Layout** ([`data/panel/panel.json`](data/panel/panel.json), [`src/core/panel_render.cpp`](src/core/panel_render.cpp), [`src/modes/studio_main.cpp`](src/modes/studio_main.cpp), [`src/core/map_view.cpp`](src/core/map_view.cpp)):
  - Increased `DebugWindow` text cell size by 20% (`cell_w`: `10 → 12`, `cell_h`: `15 → 18`) and enabled automatic stroke-font rendering whenever `cell_h > 15` so the enlarged text applies even without `--max-window`.
  - Expanded `StatusWindow` (the main view pane) vertically by 54 scene units (~90 screen pixels at `2560×1440` maximized; height `568 → 622`) and tightened `DebugWindow` height (`221 → 167`) while keeping all 9 debug lines cleanly displayed.
  - Scaled and recentered the Apollo 7 mission patch (`kPatchHeightPx`: `210 → 158`, `kPatchCenterYTD`: `119 → 88`) to avoid clipping above the enlarged view pane.
  - Anchored the lower-right inset subwindow size to the original width fraction (`0.3293 × px_w`) so the added vertical height is dedicated exclusively to the main view without scaling up the inset.

## [1.1.11] - 2026-12-26

### Added
- **Saturn IB Cryogenic Ambient Condensation & Shedding Ice** ([`src/core/sib_plume.h`](src/core/sib_plume.h), [`src/core/sib_plume.cpp`](src/core/sib_plume.cpp), [`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp)):
  - Added GLSL volumetric cryogenic condensation (Pass 7) calibrated to Oct 11, 1968 LC-34 launch conditions (82 °F ambient, 70 °F dewpoint, 20 kt Easterly wind), emitting cold vapor strictly from the four white S-IB LOX tanks (leaving the four alternating black RP-1 tanks dry) plus the S-IVB tank/vent, transitioning into trailing boundary-layer condensation ribbons and an aft mist veil during ascent.
  - Added a dedicated GLSL shader and 6-DoF ballistic tumbling 3D ice-flake particle pool (`render_cryo_effects`) shedding frost plates with sublimating vapor streaks exclusively after H-1 engine ignition (`T-2.95 s`), driven by acoustic shock, liftoff vibration, gravity, vehicle acceleration, crosswind, and slipstream drag.

### Changed
- **Extended Smooth S-IB Engine Pad & Tower Illumination** ([`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp), [`src/core/sib_plume.cpp`](src/core/sib_plume.cpp)):
  - Removed the abrupt `h_above_pad_m < 45.0 m` cutoff cliff on `bl1.radius_m` (replacing it with a smooth `48 m → 14 m` taper over `45–320 m`) and added a wide-area lower H-1 exhaust-column floodlight (`bl2`, `radius_m = 105 m`) tracking the incandescent plume pillar well past 73.15 m tower clearance (~2×+ illumination span).
  - Extended the LC-34 pad/tower directional sun shadow frustum smoothly to `h < 115 m` so tower shadows remain intact until the tower exits the viewport.
  - Broadened LC-34 pad steam-cloud firelight underlighting (`Pass 6`) using distance to the ascending vertical H-1 exhaust column segment and aligned the pad-cloud render cutoff to `MET 24.0 s`.

## [1.1.10] - 2026-12-26

### Changed
- **LC-34 Launch Pad & Umbilical Tower Structural Refinements** ([`data/lc_34/`](data/lc_34), [`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp)):
  - Recolored the LC-34 flame deflector in [`data/lc_34/LC-34-pedestal.obj`](data/lc_34/LC-34-pedestal.obj) and [`data/lc_34/LC-34-pedestal.mtl`](data/lc_34/LC-34-pedestal.mtl) with matte black ablative refractory coating on the central wedge (`FlameDeflector_AblativeBlack`) and zinc-chromate yellow structural side panels/supports (`FlameDeflector_ChromateYellow`).
  - Replaced the open lower tower base (`0'–27'`) in [`data/lc_34/LC-34-tower.obj`](data/lc_34/LC-34-tower.obj) with a 27-foot tall four-wall reinforced concrete base (`LC34_ConcreteWall` in [`data/lc_34/LC-34.mtl`](data/lc_34/LC-34.mtl)) matching the concrete pedestal deck elevation, seating all four tapered steel corner columns atop the `27'` concrete base.
  - Added the separate built-up double-web (`II` section) swing-arm support column running from the `80'` level to the `240'` level parallel to the front tower corner column (per NASA `75M-13160` Detail B & side elevation), tied back every `10'` with a `70'→80'` underside knee-brace, and re-mounted Arms 1–4 (`LC-34-arm-1..4*.obj`, [`data/lc_34/LC-34-arms.json`](data/lc_34/LC-34-arms.json), and `kLc34ArmSpecs` in [`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp)) directly onto this beam.

## [1.1.9] - 2026-12-25

### Fixed
- **FDAI Center Indicator Z-Order** ([`data/panel/fdai.json`](data/panel/fdai.json), [`data/textures/FDAI-01.png`](data/textures/FDAI-01.png)):
  - Separated the static gull-wing reference from `OuterCase` into its own `GullWingReference` polygon at exact original coordinates.
  - Reordered FDAI center layers closest-to-furthest from the astronaut: glass cover (`AttitudeBallDarkerFilter`, framed by `OuterCase`), roll/pitch/yaw error wiper arms, static gull-wing reference, roll indexer, and eight-ball, preserving the rate indicator Z-order.
- **FDAI Error Wipers & P11 Pad Load Calibration (`Apollo-Saturn-IB` submodule updated to `43fff4d`)**:
  - Enabled `dynamic_translate` on `NodeKind::Group` in `panel_render.cpp` so the grouped FDAI error wipers animate, zeroed CDU error counters when `CHAN12 BIT6` drops, and calibrated `GetFDAIState()` error needles to `±16.875°` (`±384` pulses).
  - Aligned `AZIMUTH` (`-80°`), `SATRLRT` (`1.0°/s`), and degree-6 `POLYNUM` pitch-polynomial coefficients in [`data/TM-X-62831_PAD_LOAD.txt`](data/TM-X-62831_PAD_LOAD.txt) to the TM-X-62831 Saturn IB S-IB trajectory and regenerated [`data/saved-state`](data/saved-state).

## [1.1.8] - 2026-12-25

### Added
- **Inset Window Visibility Toggle**: Pressing `I`/`i` in `dskymatic-studio` toggles the inset subwindow visibility.

### Changed
- **FDAI Eight-Ball Visuals**: Scaled the FDAI eight-ball 15% smaller for realistic viewing distance and updated [`data/textures/sphere-rotated.png`](data/textures/sphere-rotated.png) / [`data/textures/sphere.svg`](data/textures/sphere.svg) from artifact photos.

## [1.1.7] - 2026-12-24

### Fixed
- **IMU Prelaunch Zero & Coarse-Align Misalignment (`Apollo-Saturn-IB` submodule updated to `43a2fa7`)**:
  - Zeroed live IMU resolver angles (`m_dIMU_OGA/IGA/MGAResolver_deg`) inside `SaturnIBStack::ResetCDUInternalState()` so the end-of-tick `m_qECItoSM` rebuild no longer overwrites the freshly-zeroed stable member with stale pre-zero angles.
  - Seeded `m_vCoarseAlignCommand_deg` from the live resolvers (wrapped to `[-180°, 180°)`) on the `0 → 1` `CoarseAlignEnable` edge so `IMUCOARS`'s relative `(THETAD − CDU)` delta commands reach the target gimbal angles accurately, fixed the missing `else` on the negative coarse-align fast-rate branch, and tightened `dMaxSlowCoarseError_deg` from `0.07°` to `0.01°` (~1 CDU LSB).
  - Eliminated the `~0.52°` pre-liftoff stable-member tilt, reducing AGC `P11` navigation altitude drift at SECO from `−12.6 km` (`−6.8 NM`) to `−288 m` (`−0.16 NM`) and radial velocity error from `−39.1 m/s` to `−0.21 m/s` (leaving only the expected `~0.55 NM` WGS-84 ellipsoid vs. Colossus fixed-`RPAD` difference).

### Changed
- **Regenerated Default Prelaunch Save State** ([`data/saved-state`](data/saved-state)):
  - Rebuilt `data/saved-state` at `T−30 s` (`sim_t ≈ 270 s`, AGC in P02 after state-vector uplink, CDU-idle) with the fixed IMU alignment (`OGA = 152.03°`, `IGA = 89.98°`, `MGA = 0.02°`).

## [1.1.6] - 2026-12-23

### Fixed
- **Smooth Liftoff Transition & Plant J2 Gravity (`Apollo-Saturn-IB` submodule updated to `3746e5f`)**:
  - Rewired `S_IB_Stage.q_ECI_0` from sim-epoch (`t = 0`) to live `On_Pad.q_ECI`, eliminating the `1.253°` attitude snap, `8.95 m/s` ECI velocity kick (`+7.86 m/s` up, `−4.27 m/s` south), and `0.60°` camera jump at liftoff.
  - Fixed inverted J2 gravity `Mux` axis ordering and scalar `Bias2` vector collapse in all three plant `Earth_Gravity_Model` subsystems (`On_Pad`, `S_IB_Stage`, `S_IVB_Stage`), collapsing LVDC-vs-plant navigation drift at SECO from `18.19 m/s` / `5.66 km` to `0.38 m/s` / `246 m` and closing the TM-X-62831 S-IVB cutoff altitude residual to `−0.16 km`.

### Changed
- **Regenerated Default Prelaunch Save State** ([`data/saved-state`](data/saved-state)):
  - Rebuilt `data/saved-state` at `T−30 s` (`sim_t ≈ 270 s`, AGC in P02 after state-vector uplink) against the updated `Apollo-Saturn-IB` plant ABI (`sizeof(saturn_ib_stack_signals_t) = 21632`).

## [1.1.5] - 2026-12-21

### Added
- **Real-Time Directional Sun Shadow Mapping & GLSL 1.20 PBR Pipeline** ([`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp)):
  - Added a `2048×2048` `GL_DEPTH_COMPONENT24` shadow FBO with adaptive, texel-snapped orthographic light frustums (`±90 m` on LC-34 pad, tightening to `±42 m` in ascent and `±32 m` in orbit) and 9-tap rotated Poisson-disk PCF with slope-aware normal-offset bias. All opaque assemblies — Saturn IB, LC-34 umbilical tower, 5 animated swing arms, pedestal, ECS shelter, concrete apron, detachable ullage casings, and LES — cast real-time shadows.
  - Replaced fixed-function Gouraud shading with per-pixel Cook-Torrance GGX microfacet specular, Schlick Fresnel metallic reflections, linear sRGB lighting, ACES filmic tone mapping, and subtle world-space procedural grain on untextured LC-34 concrete/pedestal surfaces (with automatic fixed-function fallback when GLSL/FBO is unavailable).
  - Added altitude-aware hemisphere fill and orbital nadir **Earthshine** bounce, per-pixel dynamic plume bounce lighting (`H-1`/retrorockets and `ullage`/`J-2`), and a vertical atmospheric Rayleigh sky + horizon-dip + orbital-eclipse starfield backdrop shader.

### Changed
- **1968 Apollo 7 LC-34 Material & Shadow-Contrast Calibration** ([`data/lc_34/LC-34.mtl`](data/lc_34/LC-34.mtl), [`data/lc_34/LC-34-pedestal.mtl`](data/lc_34/LC-34-pedestal.mtl), [`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp)):
  - Calibrated `LC34_TowerOrange`/`LC34_TowerOrangeDark` to weathered deep red-oxide steel, toned down `LC34_WhiteRoom`, `LC34_PipeWhite`, `LC34_PipeSilver`, `LC34_SteelGalv`, and the launch pedestal (`Steel_-_Satin`) to match 1968 Apollo 7 LC-34 film photography, and lowered ambient fill for realistic sunlit-vs-shadowed contrast on the vehicle and launch complex.

## [1.1.4] - 2026-12-18

### Fixed
- **LC-34 Swing Arm Retraction Directions** ([`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp), [`data/lc_34/LC-34-arms.json`](data/lc_34/LC-34-arms.json)):
  - Bottommost S-IB umbilical arm (`+78°`) and Crew Access Arm (`+96°`) retract counterclockwise when viewed from above; S-IVB (`-78°`), IU (`-80°`), and SM (`-82°`) umbilical arms now retract clockwise.

### Changed
- **Louder LES Jettison Pyrotechnic Squibs** ([`src/audio/CabinAudio.cpp`](src/audio/CabinAudio.cpp)):
  - Tripled the LES separation squib activation amplitude (`0.75` → `2.25`) to reflect the proximity of the four dual-squib frangible bolts to the Command Module crew cabin.

## [1.1.3] - 2026-12-17

### Added
- **1:1 Scale LC-34 Launch Complex** ([`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp), `data/lc_34/`):
  - Added the Launch Umbilical Tower, five animated swing arms, base ECS equipment shelter, and 430-ft concrete pad apron.

## [1.1.2] - 2026-12-06

### Fixed
- **LVDC Orbital Mode (`Apollo-Saturn-IB` submodule updated to `c481edb`)**:
  - Integrated upstream LVDC orbital fixes: `RA_M2 = 0.0°` orbital Track Local Reference roll preset (Position I down), `chi`-Freeze gimbal capture at `T4+0`, `MSLIM1/MSLIM2` & `T4+BN_5` 10 Hz orbital minor-loop / `MSK5` rate limits, and `±180°` angle wrapping across `lvdc_minor_loop` and `lvdc_chi_to_psi`.

### Changed
- **Default `--resume` & New `--no-resume` Option** ([`src/modes/studio_main.cpp`](src/modes/studio_main.cpp), [`dskymatic-studio.md`](dskymatic-studio.md), [`scripts/install-linux.sh`](scripts/install-linux.sh)):
  - `dskymatic-studio` now resumes from `data/saved-state` (`T-30 s` in `P02`) by default when launched with no arguments.
  - Added `--no-resume` to start cold at `SIM_T = 0.0` (`T-5:00`) with the full ISS warm-up and prelaunch alignment sequence.

## [1.1.1] - 2026-12-06

### Changed
- **Unified 3-Way Overview Panel View Cycling (`V`)** ([`src/modes/studio_main.cpp`](src/modes/studio_main.cpp), [`src/core/map_view.h`](src/core/map_view.h)):
  - Pressing `'v'`/`'V'` now cycles the main right-hand panel through **`map`** (Earth map main, 3D **visual** view in the inset) → **`visual`** (3D **visual** view main, Earth map in the inset) → **`downlink`** (decoded Colossus 249 AGC downlink telemetry with no inset displayed) → **`map`**.
  - Removed the separate `'d'`/`'D'` toggle key.
  - Updated user-facing terminology to refer to the 3D launch vehicle view as the **visual view**.

### Added
- **`--view [map|visual|downlink]` CLI Option** in `dskymatic-studio` to select the starting overview panel view (case-insensitive, defaults to `map`).
- **Illustrated `dskymatic-studio.md` Guide**: Added full main-window and isolated `map`, `visual` (at S-IB/S-IVB staging), and `downlink` screenshots under `images/` and documented the new 3-way `V` view cycle and `--view` option.

## [1.1.0] - 2026-12-06

### Added
- **Procedural Apollo CM Cabin Ambient Audio Synthesizer** (`CabinAudio` in [`src/audio/CabinAudio.{h,cpp}`](src/audio/CabinAudio.cpp)):
  - Real-time 44.1 kHz OpenAL ring-buffered streaming synthesizer modeling the undistorted Command Module interior acoustic environment across the full AS-205 ascent and orbital insertion:
    - Continuous cabin/ECS fans and 400 Hz static-inverter AC power bus hum.
    - Pad water deluge system starting at `T-5 s` and attenuating rapidly with altitude.
    - H-1 engine start sequence starting at `T-3 s` (LOX/RP-1 valve clunks, propellant flow rush, turbopump spin-up, staggered ignition thumps, and hold-down release shock).
    - H-1 8-engine cluster low/mid-frequency rumble, acoustic beating, and shock-cell crackle (calibrated from Apollo 7 spectral/AM analysis, dropping to 4 engines at IECO and off at MECO).
    - Dynamic-pressure-modulated aerodynamic boundary-layer & transonic Max-Q airflow rumble driven by physical $q = \frac{1}{2}\rho(h)v^2$.
    - Muffled S-IB retrorockets, S-IVB solid ullage motors, and pyrotechnic separation thumps (staging, ullage jettison, LES jettison).
    - S-IVB J-2 cryogenic chilldown bleed, smooth vacuum structural hum, PU mixture-ratio shift, and SECO shutdown.
    - Muffled, low-frequency S-IVB APS hypergolic thruster thuds driven by live 6-bit latched APS telemetry.
- **Interactive OpenGL CM Cabin Audio Mixer & DSKY Relay Volume Control** (`AudioMixerUI` in [`src/core/audio_mixer_ui.{h,cpp}`](src/core/audio_mixer_ui.cpp), [`src/audio/Sound.{h,cpp}`](src/audio/Sound.cpp), [`src/core/dsky_click.{h,cpp}`](src/core/dsky_click.cpp)):
  - Toggleable with `'a'`/`'A'` in `dskymatic-studio`, featuring draggable sliders, numeric readouts, live activity LEDs, per-channel `[TEST]` audition buttons, `MUTE`, `STOP TESTS`, `DEFAULTS`, and `LOG VALUES` (printing tuned settings to `stderr`).
  - Added per-bank OpenAL gain scaling (`dso::Sound::SetGain`, `dsky_click::set_gain`) and a dedicated `DSKY RELAYS` slider with `[TEST]` audition and tuned cabin balance defaults across all 11 channels.
- **Volumetric LC-34 Liftoff Ground Plume & Pre-Liftoff Ignition** (Pass 6 in [`src/core/sib_plume.{h,cpp}`](src/core/sib_plume.cpp), [`src/core/vehicle_inset.cpp`](src/core/vehicle_inset.cpp)):
  - Added pre-liftoff water deluge spray curtain (`T-5 s`) and H-1 engine start ignition at `T-3 s` clipped cleanly at the flame deflector deck.
  - Added dual horizontal flame-deflector fire jets exiting `±X` (SE & NW) of `Deflector_Mesh` and high-volume, rapidly billowing 3-octave sculpted cauliflower steam clouds with sunlit cream-white cumulus tops, cool slate-blue crevice shadows, and warm orange-amber fire underlighting.

## [1.0.6] - 2026-12-05

### Added
- **S-IVB APS Hypergolic Attitude-Control Thruster Plumes**:
  - Updated `Apollo-Saturn-IB` submodule (`128729d`) with a read-only `SaturnIBVisualTelemetry` accessor exposing the 6-bit live & 200 Hz-latched APS thruster command mask (`APS I` & `APS III`: `P`, `II`, `IV`), plus `bUllageMotorStart`, `bUllageJettison`, `bLesJettison`, and `bSIVCutoff`.
  - Added Pass 5 (`eval_aps_jet`) in `SibPlume` ([`src/core/sib_plume.cpp`](src/core/sib_plume.cpp)) rendering all 6 150-lbf MMH/N₂O₄ vacuum plumes from the exact revised AS-205 APS pod nozzles with a 65 ms visual pulse envelope in `dskymatic-studio`.
- **Detachable S-IVB Ullage Motor Casings**:
  - Integrated revised AS-205 Saturn IB 3D meshes into `data/saturn_ib/` (`asm_ullage_{1,2,3}.obj`, updated `asm_upper.obj` with AS-205 radial APS pitch nozzles, `SIVB_ullage_mounts`, and `paint_zinc_chromate` in `saturn_ib_sa205.mtl`).
  - Animated all three spent TX-280-10 casings springing radially outward, pitching nose-outward, and drifting aft at `bUllageJettison` (`MET = 156.41 s`), exposing the dark-metal mounting pads.

## [1.0.5] - 2026-12-05

### Fixed
- Corrected LC-34 launch pedestal ground orientation by 90 degrees in `VehicleInset`.

## [1.0.4] - 2026-12-05

### Added
- Volumetric GLSL 1.20 upper-stage and LES propulsion plumes in `SibPlume` ([`src/core/sib_plume.cpp`](src/core/sib_plume.cpp)):
  - **S-IVB Solid Ullage Motors**: 3 solid-propellant jets aligned to the physical `paint_steel` ullage nozzles on `asm_upper.obj` (`X = 30.057 m`, `R = 3.503 m`, `8.22°` cant), firing at LVDC `T3 = 1.10 s` (`0.28 s` before staging) through `9.7 s` burnout with sunlit Al₂O₃ trails.
  - **S-IVB Rocketdyne J-2 Cryogenic LH₂/LOX Engine**: Pre-start cryogenic chilldown/bleed white mist cloud (`0..1.32 s`), collimated incandescent white / pale cool-white supersonic vacuum core (`v_e = 4,129 m/s` mainstage → `3,281 m/s` post-PU shift) exiting the 27.5:1 bell (`X = 25.190 m`, `R = 1.022 m`), subtle sunlit H₂O vapor expansion fan, and live SECO (`IgmTraceSample::bCutoff`) fast snap-off + fading cryogenic tailoff.
  - **LES Tower Jettison Motor (TE-395)**: 2 solid-propellant plumes aligned to the physical TJM nozzles on `asm_bpc_les.obj` (`X = 65.278 m`, `Z = ±0.3683 m`, `20.54°` outward cant) rendered in the departing LES rigid-body frame with sunlit Al₂O₃ exhaust trails.
- Dedicated dynamic S-IVB bounce lighting (`GL_LIGHT2`, blending warm amber ullage light into cool-white J-2 illumination on the aft skirt and bell) alongside S-IB bounce lighting (`GL_LIGHT1`).

## [1.0.3] - 2026-12-05

### Added
- Physics-based GLSL 1.20 volumetric raymarching S-IB plume, venting, and retrorocket renderer (`SibPlume` in `src/core/sib_plume.{h,cpp}`):
  - Full-color rendering of the 3D Saturn IB view with altitude-dependent daytime sky backdrop and warm dynamic flame bounce lighting.
  - Compressible gasdynamics model of the 8 Rocketdyne H-1 engines (distinct outward-canted outboard plumes + coalesced 2x-length central inboard plume at low altitude, transitioning through an underexpanded barrel shock and Mach disk into an expanding high-altitude vacuum bell, IECO 4-engine transition, and post-MECO sunlit outgassing haze).
  - Supersonic H-1 exhaust advection driven by physical plant exhaust velocity $v_e = T/\dot{m}$ (`2,439–2,832 m/s` from `saturn_ib_stack.c`) with taut standing-shock envelopes, axially stretched streaks, and vehicle-slipstream smoke wake.
  - Four S-IB interstage retrorocket jets aligned directly to the physical `paint_steel` nozzle exits on `asm_sib.obj` (`X = 28.8036 m`, `R = 3.5624 m`, `9.5°` cant) with expanding sunlit Al₂O₃ particulate clouds.
- Case-insensitive `'v'`/`'V'` key command in `dskymatic-studio` to swap the Earth map view and 3D vehicle view while keeping MET, Altitude, Velocity, and Timeline in their fixed positions (all keyboard commands are now case-insensitive).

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
