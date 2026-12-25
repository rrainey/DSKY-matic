# `dskymatic-studio` — Apollo 7 (AS-205) Launch Simulator

## Overview

`dskymatic-studio` is an engineering-grade, real-time, human-in-the-loop desktop simulation of the **Apollo 7 (AS-205)** Saturn IB launch from Launch Complex 34 at Kennedy Space Center on October 11, 1968.

![dskymatic-studio main window at Apollo 7 liftoff (T+00:00:03)](images/studio-main-window.png)
*`dskymatic-studio` main window three seconds after liftoff (`T+00:00:03`): live 3-axis FDAI, interactive Block II DSKY running Colossus 249 (`P11` / `V06 N62`), ISS telemetry, Apollo 7 mission patch, and the default Earth map view with the 3D visual inset.*

- **Authentic Apollo Guidance Computer (AGC) & Inertial Subsystem (ISS):** Runs Ron Burkey's `yaAGC` emulator executing the actual **Colossus 249** Command Module flight software ROM. Both the AGC and the ISS (gimbaled IMU platform, PIPA accelerometers, CDU pulse accumulators, alignment, and drift physics) are fully functional and interactive.
- **Mission-Accurate Saturn Instrument Unit (IU) & Vehicle Plant:** The Saturn IB 6-DOF vehicle dynamics and Launch Vehicle Digital Computer (LVDC) follow the actual Apollo 7 (AS-205) mission presets (`NASA TM-X-62831` — 72° flight azimuth, KSC LC-34 launch site, S-IB/S-IVB propulsion, staging sequencer, and closed-loop Iterative Guidance Mode).
- **Command Module Cockpit Instruments:**
  - Interactive Block II **DSKY** (Display & Keyboard) with live electroluminescent registers, caution/status lamps, clickable pushbuttons, and per-bank mechanical relay clicks.
  - Live 3-axis **FDAI (8-ball)** attitude indicator driven by the ISS, complete with attitude-error needles and body-rate indicators.
- **3D Visual View & Earth Map View:**
  - **Map view:** Stylized 3D Earth with live ground track, Mission Elapsed Time (MET), altitude, velocity, and an event-marked ascent timeline.
  - **Visual view:** Full-color 3D Saturn IB / LC-34 launch vehicle view with date/time-accurate solar lighting, altitude-dependent sky backdrop, LC-34 pedestal and high-volume flame-deflector liftoff ground plume, and physically modeled volumetric plumes for every propulsion stage (8× H-1 engines, S-IB retrorockets, 3× detachable S-IVB solid ullage motors, cryogenic J-2 engine, Launch Escape System Tower Jettison Motor, and 6× S-IVB APS hypergolic thrusters).
  - **Downlink view:** Live decoded Colossus 249 AGC telemetry stream.
- **Procedural Command Module Cabin Audio:** Real-time 44.1 kHz OpenAL synthesis modeling the undistorted CM interior soundscape (ECS fans, 400 Hz static inverter, pad water deluge, H-1 start sequence and 8-engine cluster rumble, dynamic-pressure Max-Q airflow, retrorockets/ullage/pyros, J-2 burn, muffled APS thruster pulses, and balanced DSKY relay clicks), complete with an interactive on-screen mixer.

---

## Downloading and Running Pre-Built Binaries

Pre-built portable archives for **Windows 11 (x86_64)** and **Linux (x86_64)** are published on the [DSKY-matic GitHub Releases](https://github.com/rrainey/DSKY-matic/releases/latest) page, along with `SHA256SUMS.txt` for verifying downloads. Each archive bundles `dskymatic-studio`, all required non-system runtime libraries, the Colossus 249 ROM, Earth/3D assets (`data/`), and audio assets (`audio/`).

### Windows 11 (x86_64)

1. Go to the [latest release](https://github.com/rrainey/DSKY-matic/releases/latest) and download **`dskymatic-studio-<version>-win64.zip`**.
2. Right-click the downloaded `.zip` file and choose **Extract All...** to unpack it into a folder of your choice (for example, `C:\Users\<you>\dskymatic-studio`).
3. Launch the simulator from the extracted folder:

   - **Default start at T-30 seconds (recommended):**
     Double-click **`dskymatic-studio.exe`** (or run `.\dskymatic-studio.exe` in Windows Terminal).
     By default, `dskymatic-studio` automatically loads the bundled `data\saved-state` checkpoint at **T-30 s** with the ISS already warmed up and aligned and the AGC in **P02** (Gyro Compassing), ready for liftoff.

   - **Full pre-launch cold start (`SIM_T = 0.0`, T-5:00):**
     ```powershell
     .\dskymatic-studio.exe --no-resume
     ```
     Starts from `T-5:00` with the complete ISS warm-up, PAD LOAD/State Vector uplinks, and manual `V37E 01E` alignment (see the [Pre-Launch Sequence](#pre-launch-sequence-t-500-to-t-000) below).

> **Note:** Because the release binary is unsigned, Windows Defender SmartScreen may prompt you on first launch (*More info → Run anyway*). You can verify the download checksum against `SHA256SUMS.txt` using `Get-FileHash dskymatic-studio-<version>-win64.zip -Algorithm SHA256`.

### Linux (x86_64)

#### Option 1: One-Line Installer (Recommended)

Run the installer script to fetch and unpack the latest Linux x86_64 release into `~/.local/opt/dskymatic-studio` and create a launcher symlink at `~/.local/bin/dskymatic-studio`:

```bash
curl -fsSL https://raw.githubusercontent.com/rrainey/DSKY-matic/master/scripts/install-linux.sh | bash
```

You can pin a specific release tag or choose a custom directory:

```bash
curl -fsSL https://raw.githubusercontent.com/rrainey/DSKY-matic/master/scripts/install-linux.sh | \
  bash -s -- --version v1.1.2 --dir "$HOME/dskymatic-studio"
```

Then run (starts at T-30 s in `P02` by default):

```bash
dskymatic-studio
```

(Or `~/.local/opt/dskymatic-studio/dskymatic-studio` if `~/.local/bin` is not in your `PATH`. Pass `--no-resume` to start cold at `T-5:00`.)

#### Option 2: Manual Download

1. Download **`dskymatic-studio-<version>-linux-x86_64.zip`** from the [latest release](https://github.com/rrainey/DSKY-matic/releases/latest).
2. Unpack and run from any directory (runtime libraries in `lib/` and assets in `data/` and `audio/` are resolved automatically relative to the executable):

   ```bash
   unzip dskymatic-studio-*-linux-x86_64.zip
   cd dskymatic-studio-*-linux-x86_64
   ./dskymatic-studio
   ```

### Useful Command-Line Options

| Option | Description |
| :--- | :--- |
| `--view MODE` | Select the starting view in the main right-hand panel: `map` (default — Earth map in main panel, 3D visual view in the inset), `visual` (3D visual view in main panel, Earth map in the inset), or `downlink` (AGC downlink data view with no inset). |
| `--resume [FILE]` | Load a saved simulation state and skip the 4.5-minute ISS warmup/alignment sequence. **Enabled by default** using `data/saved-state` (resumes at **T-30 s** in AGC program `P02`); pass an explicit `FILE` to resume a custom save. |
| `--no-resume` | Disable automatic state resume and start cold at **`SIM_T = 0.0` (`T-5:00`)** with the full ISS warm-up and prelaunch alignment sequence. |
| `--save-state-time SEC` | Automatically save full AGC/IMU/vehicle state at the first CDU-idle tick on or after `SEC` simulation seconds and exit cleanly. |
| `--font-scale N` | Additional scale multiplier for downlink/debug telemetry text (default `1.0`). |
| `--version`, `-V` | Print the installed version and exit. |
| `--help`, `-h` | Print command-line usage help and exit. |

---

## Controls & Keyboard Commands

All keyboard commands are **case-insensitive** and work while the `dskymatic-studio` window has focus.

| Key | Action |
| :---: | :--- |
| **`V`** | **Cycle Views (`map` → `visual` → `downlink`)** — Cycles the main right-hand panel between the **map view** (Earth ground track main, 3D visual view in the inset), the **visual view** (3D Saturn IB / LC-34 main, Earth map in the inset), and the **downlink view** (decoded AGC telemetry, with no inset displayed). MET, Altitude, Velocity, and the launch timeline bar stay in their fixed positions when switching between `map` and `visual`. |
| **`I`** | **Toggle Inset Subwindow** — Shows or hides the lower-right inset subwindow (the 3D visual inset in **map view**, or the Earth map inset in **visual view**). The visibility state persists when cycling views with **`V`**. |
| **`A`** | **Toggle CM Cabin Audio Mixer** — Opens or closes the interactive OpenGL audio mixer overlay over the right-hand panel. Drag sliders to tune **Master Gain**, all 9 procedural cabin sound channels, and **DSKY Relays** volume in real time; watch live green activity LEDs; click **`TEST`** on flight-phase or transient channels to audition them on demand; or use **`MUTE`**, **`STOP TESTS`**, **`DEFAULTS`**, and **`LOG VALUES`** (prints the current gain values to `stderr`). |
| **`Q`** / **`Esc`** | **Quit** — Exits `dskymatic-studio`. |

### Interacting with the DSKY

Every pushbutton on the on-screen DSKY (`VERB`, `NOUN`, `0–9`, `+`, `-`, `CLR`, `PRO`, `KEY REL`, `ENTR`, `RSET`) is clickable with the left mouse button and wired directly to the live Colossus 249 AGC. You can monitor or command standard Apollo 7 displays at any time during the flight (for example, `V16 N62 ENTR` to continuously monitor velocity, altitude rate, and altitude, or `V16 N20 ENTR` for IMU gimbal angles).

### Overview Panel Views (`V` Key / `--view`)

Pressing **`V`** cycles the large right-hand panel through three views (or select any starting view with `--view map`, `--view visual`, or `--view downlink`):

#### 1. Map View (`--view map`, default)

Displays the 3D Earth horizon, coastlines, ground-track trajectory, MET, altitude, velocity, and mission timeline bar, with the 3D **visual view** shown in the inset.

![Map view at liftoff with 3D visual inset](images/studio-view-map.png)

#### 2. Visual View (`--view visual`)

Brings the full-color 3D Saturn IB / LC-34 launch vehicle simulation into the main panel while moving the Earth **map view** into the inset. Shown below at **S-IB / S-IVB staging (`T+00:02:26`)** with S-IB retrorockets and S-IVB solid ullage motors firing as the ground track arcs over the Atlantic:

![Visual view at S-IB/S-IVB staging (T+00:02:26) with Earth map inset](images/studio-view-visual.png)

#### 3. Downlink View (`--view downlink`)

Displays the live decoded Colossus 249 AGC downlink telemetry stream (no inset panel is shown in downlink mode).

![Downlink view showing live decoded Colossus 249 AGC telemetry](images/studio-view-downlink.png)

---

## Launch Timeline & Simulated Events

The simulation clock starts at **1968-10-11 14:57:45 UT** (`T-5:00`, 300 seconds before liftoff). Liftoff occurs at **15:02:45 UT** (`MET = 0:00`, simulation elapsed `300.0 s`).

### Pre-Launch Sequence (`T-5:00` to `T-0:00`)

> **Tip:** By default, `dskymatic-studio` resumes straight at **`T-0:30`** with all steps below already completed and the AGC waiting in **`P02`**. Pass `--no-resume` to run the full countdown from `T-5:00`.

| MET | Sim Elapsed | Event |
| :--- | :--- | :--- |
| **`T-5:00`** | `0.0 s` | **Cold Start & ISS Turn-On (`--no-resume`)** — Simulation begins on LC-34. The 90-second ISS warm-up sequence starts automatically (`NO ATT` illuminates). Press **`RSET`** on the DSKY right after startup (or if a flashing `02` appears) to clear the initial startup alarm. |
| **`T-4:45` – `T-4:04`** | `15.0 – 56.5 s` | **PAD LOAD Uplink** — Automated uplink of Apollo 7 (`TM-X-62831`) erasable memory parameters to the AGC (`UPLINK ACTY` illuminates). |
| **`T-3:30`** | `90.6 s` | **ISS Warm-Up Complete** — `NO ATT` extinguishes; the inertial platform is ready for state-vector uplink. |
| **`T-2:44` – `T-2:10`** | `135.6 – 169.7 s` | **State Vector Uplink** — Launch-pad ECI position and velocity state vector uplinked to the AGC. |
| **`~T-2:10` – `T-0:30`** | `~170 – 270 s` | **Prelaunch Alignment (`P01` → `P02`)** — Key **`VERB 3 7 ENTR 0 1 ENTR`** on the DSKY to enter **P01** (*Prelaunch Initialization and Alignment*). The ISS erects the FDAI to launch-pad orientation, then the AGC automatically advances to **P02** (*Gyro Compassing*) to await the liftoff discrete. |
| **`T-0:30`** | `270.0 s` | **Default Entry Point (`--resume`)** — Default startup checkpoint: AGC aligned in **`P02`**, ISS locked on inertial reference, vehicle ready on LC-34. |
| **`T-0:05.0`** | `295.0 s` | **Guidance Reference Release (GRR) & Pad Water Deluge** — Inertial guidance reference released; LC-34 water deluge system starts (visible spray curtain around the pedestal + muffled deluge cascade in cabin audio). |
| **`T-0:03.0`** | `297.0 s` | **H-1 Engine Start Sequence** — LOX/RP-1 valves open, turbopumps spin up, all 8 Rocketdyne H-1 engines ignite in staggered pairs under hold-down clamps, blazing exhaust blasts out both flame-deflector exits (SE & NW), and high-volume sunlit cauliflower steam clouds billow rapidly across LC-34. |

### Powered Ascent & Orbital Insertion (`T+0:00` to `T+10:15+`)

| MET | Event | What You Will See & Hear |
| :--- | :--- | :--- |
| **`T+0:00.0`** | **Liftoff & AGC `P11`** | Hold-down arms release with a structural clunk; Saturn IB lifts vertically off LC-34 as the blinding H-1 exhaust pillar punches down into the billowing pad cloud. The AGC automatically transitions from `P02` to **`P11`** (*Earth Orbit Insertion Monitor*, displaying velocity, altitude rate, and altitude). |
| **`T+0:10` – `T+1:15`** | **Pitch/Roll Program & Max-Q** | The Saturn IU rolls and pitches the stack onto the **72°** northeast flight azimuth. Passing through Mach 1 and **Max-Q** (~65–75 s MET, ~31–34 kPa dynamic pressure), aerodynamic boundary-layer rumble and transonic buffet peak in the CM cabin audio. |
| **`T+1:20` – `T+2:20`** | **High-Altitude Plume Expansion** | As ambient pressure drops, the 8 distinct sea-level H-1 jets coalesce into an expanding underexpanded barrel shock with a luminous Mach disk and then a broad high-altitude vacuum plume; the tracking sky backdrop darkens smoothly into black space. |
| **`T+2:20.8`** | **IECO (Inboard Engine Cutoff)** | The 4 inboard H-1 engines shut down to limit vehicle acceleration; plume brightness/volume drops and cabin rumble shifts from 8 engines to 4. |
| **`T+2:23.8`** | **MECO / OECO (Outboard Engine Cutoff)** | The remaining 4 outboard H-1 engines shut down; first-stage roar ceases, leaving a faint sunlit residual outgassing haze. |
| **`T+2:24.9`** | **S-IVB Ullage Ignition** | Three solid-propellant TX-280-10 ullage motors ignite on the S-IVB aft interstage skirt to settle the cryogenic LH₂/LOX propellants, producing muffled solid-motor rumble and visible angled exhaust plumes. |
| **`T+2:25.2`** | **Stage Separation & Retrorockets** | Pyrotechnic separation shock detaches the S-IB booster while 4 interstage retrorockets fire forward-outward with expanding Al₂O₃ trails to push the spent S-IB cleanly aft of the S-IVB. |
| **`T+2:26.5`** | **S-IVB J-2 Ignition** | Cryogenic LH₂/LOX chilldown bleed mist appears at the 27.5:1 J-2 bell, followed by smooth mainstage ignition — a collimated incandescent white vacuum plume and steady high-altitude structural hum in the cabin. |
| **`T+2:36.4`** | **Ullage Motor Casing Jettison** | Explosive bridgewire detonators and springs jettison all three spent solid ullage motor casings radially outward and aft from the S-IVB, exposing the dark mounting pads. |
| **`T+2:43.1`** | **LES Tower Jettison** | The Launch Escape System and Boost Protective Cover separate and pull rapidly ahead of the Command Module under dual solid Tower Jettison Motor plumes; the 3D vehicle camera smoothly zooms 40% closer onto the S-IVB/CSM stack. |
| **`T+2:48.9`** | **IGM Start** | The Saturn LVDC transitions from the open-loop pitch program into closed-loop **Iterative Guidance Mode**, actively steering toward the Apollo 7 insertion targets. |
| **`~T+8:05`** | **J-2 PU Mixture-Ratio Shift** | The Propellant Utilization system shifts the J-2 from 5.5:1 to 4.5:1 LOX/LH₂ ratio for the final phase of the orbital insertion burn. |
| **`T+2:25` – Orbit** | **S-IVB APS Attitude Control** | Throughout S-IVB flight and post-SECO coast, the two S-IVB Auxiliary Propulsion System pods (`APS I` and `APS III`) fire 150-lbf hypergolic roll/pitch/yaw pulses with live plumes and muffled low-frequency cabin thuds. |
| **`T+10:14.5`** | **SECO / Orbital Insertion** | The J-2 engine cuts off upon reaching the Apollo 7 Earth parking orbit; residual cryogenic vapor trails off as the spacecraft enters orbital coast while the AGC, FDAI, Earth ground track, and S-IVB APS continue operating in real time. |
