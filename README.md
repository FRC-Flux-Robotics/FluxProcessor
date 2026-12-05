# FluxProcessor v2027.1.0 — FRC Team 10413 (FLUX Robotics)

Automated post-match and post-practice `.wpilog`/`.hoot`, mentor audio (`mentor-audio.wav` + `audio-sync.json`), on-robot camera snapshot (`cam-snapshots/*.jpg`), match video (`YouTube` / local `.mp4`), Digital-Twin simulation auto-calibration (`--calibrate-sim`), offline 6-DOF camera-extrinsic solver (`--solve-cameras`), and unknown-field AprilTag graph SLAM (`--solve-field-map`) analyzer for **FRC Team 10413 (FLUX Robotics)**.

Built on **Java 17+ compatible bytecode** (`--release 17`, running seamlessly on both WPILib 2026 JDK 17 and WPILib 2027 JDK 25) with bundled **`FluxFig`** (`libs/fluxfig-1.0.0.jar`) and zero external Maven runtime dependencies.

---

## Features (v2027.1.0)

1. **`FluxFig` Truthful Profile Resolution & Zero-Dependency `.wpilog` Multi-Bus Merger (`merged.wpilog`)**
   - `RobotProfileResolver` resolves the active `RobotProfile` (`COMP_2027`, `PRACTICE_2027`, `CHASSIS_3`, `FUEL`, `CORAL`) with explicit provenance (`CLI:--config-dir`, `Log:/FluxFig/EffectiveSnapshot`, `RunDir:configs/`, `RunDir:robot-profile.json`, `Preset`, or `AutoDiscover`), surfacing the source in CLI output and `report.html` and failing closed (exit `1`) if a present config directory fails `FluxFig.validateStrict()` (unless `--robot` is explicitly specified).
   - Pure I/O-free `RunAnalyzer.analyze(RunInputs, RobotProfile)` separated cleanly from disk/ZIP ingestion (`RunBundleReader`) and report emission (`MergedLogWriter`, `HtmlReportGenerator`) via explicit Ports, Adapters and Contracts.
   - Reads RoboRIO (`_rio.wpilog`), Drivetrain CANivore (`_drive.wpilog`), and Mechanism CANivore (`_mech.wpilog`) logs (converting raw `.hoot` files via CTRE `owlet` when present) and writes a unified `merged.wpilog` combining `/Rio/*`, `/DriveBus/*`, `/MechBus/*`, `/Odometry/Robot`, `/VoiceNotes/*`, and `/FluxAudit/*`.

2. **Offline 6-DOF Camera-Extrinsic Solver (`--solve-cameras`)**
   - Solves exact 6-DOF robot-to-camera mounts `(xMeters, yMeters, zMeters, rollDeg, pitchDeg, yawDeg)` from a 4-heading / 360° spin-in-place `.wpilog` (folder or `.zip`, extracted to an isolated temp directory cleaned up in `finally` so zero files pollute `logs/`).
   - Identifies physical cameras from stationary hand-cover occlusion drops (`>= 1.0 s`), automatically detects and corrects WPILib NWU pitch/yaw sign inversions (`-Pitch` = up, `+Pitch` = down), writes `cameras.csv` validated with `FluxFig.validateStrict()`, and prints per-camera translation/rotation residuals.

3. **Offline Unknown-Field AprilTag Graph SLAM (`--solve-field-map`)**
   - Runs deterministic SE(3) pose-graph / Levenberg-Marquardt optimization over logged 6-DOF `Camera -> Tag` observations, 250 Hz swerve/Pigeon2 odometry relative-pose priors, and a gravity `Roll = 0` prior anchored at `--anchor-tag`.
   - Enforces the physical tape-measure check (`--check-dist <idA:idB=meters>`) with a strict `< 0.03 m` (`< 3 cm`) fail-closed gate, computes custom shop carpet bounds (`fieldLengthMeters`, `fieldWidthMeters`, `shopMinX/MaxX/MinY/MaxY`), writes validated `apriltags.csv`, and renders an offline top-down sanity map (`field-map.svg` and `field-map.html`).

4. **Named Battery Internal Resistance ($R_{\text{int}}$), 4-Corner Swerve Symmetry, 2027 Elevator Cycles & `ShopStressSuiteCmd` Gates**
   - `BatteryAnalyzer`: Estimates $R_{\text{int}}$ (`mOhm`), minimum voltage, brownout duration ($< 7.0\text{ V}$ warn, $< 6.8\text{ V}$ critical), and mid-match enable dropouts, updating `batteries-health.csv`.
   - `SwerveSymmetryAnalyzer` & `ShopStressAndElevatorAnalyzer`: Audits 4-corner current symmetry, 2027 Elevator + Arm (`L1..L4`, `SCORING_LOW`, `SCORING_HIGH`) cycles, and $5\text{ m} \times 3\text{ m}$ `ShopStressSuiteCmd` gates (`NO DATA` when metrics are absent).
   - `CandidateTuningAnalyzer`: Consumes `FluxFig.STRUCTURAL_PARAMETER_KEYS` / `STRUCTURAL_MECHANISM_COLUMNS` / `STRUCTURAL_SWERVE_COLUMNS` directly to block structural overrides (`DO_NOT_PROMOTE`).

5. **Digital-Twin Simulation Auto-Calibrator (`--calibrate-sim [<fluxfig-csv-dir>]`)**
   - Extracts measured battery $R_{\text{int}}$, effective swerve wheel radius, steer-to-drive coupling ratio, and $R^2$-gated OLS mechanism feedforward constants $(k_S, k_V, k_A, k_G)$ into `sim-calibration.json` and validated FluxFig CSVs.

6. **Mentor Audio (`mentor-audio.wav` + `audio-sync.json`), Voice Notes & 14-Metric Controller Watch Audit**
   - Reads `run-meta.json` / `tray-run-meta.json` / `*.meta.json` via `FluxContracts` + `FluxJson`, embeds an offline HTML5 `<audio controls src="mentor-audio.wav">` player + download link in `report.html` when present, and correlates actual recorded voice notes without fabricating synthetic `"AUTO-TELEMETRY"` entries.
   - Evaluates 14 Offline SystemCore & Controller Watch Metrics recursively from `system-snapshot.txt` using `TotalLoopMs` and dynamically derived loop period.

7. **Parked Unscheduled Tools (`src/parked/java/`)**
   - `FluxMcpServer`, `FuelSimEngine`, and `FuelSimVideoRenderer` are parked in `src/parked/java/frc/flux/processor/` and excluded from shipped `dist/flux-processor.jar`. Passing `--mcp` prints a parked notice and exits with code `2`.

---

## Quick Start

### Build, Test & Run (`dist/flux-processor.jar`)
```bash
./scripts/build.sh
java -jar dist/flux-processor.jar <path/to/logs-dir-or-zip> --out ./output
```
*(Windows: `scripts\build.bat`)*

Pulling logs via `FluxTray.jar` saves run folders and ZIP archives into the canonical `logs/` directory (`logs/<runId>/` and `logs/match-logs_<yyyy-MM-dd>_<HHmmss>_<ROBOT>.zip`) alongside `mentor-audio.wav`, `audio-sync.json`, `run-meta.json`, and `system-snapshot.txt`.

### Offline Camera-Extrinsic Solver (`--solve-cameras`)
```bash
java -jar dist/flux-processor.jar --solve-cameras logs/cam-spin.zip --lens-z 0.52 --tag-dist 2.00 --out ./calibrated
```

### Offline Unknown-Field AprilTag Graph SLAM (`--solve-field-map`)
```bash
java -jar dist/flux-processor.jar --solve-field-map logs/shop-survey.zip --anchor-tag 1 --check-dist 1:4=4.50 --cameras ./calibrated/cameras.csv --out ./field-map
```

### 3D Student Autonomous Video & Interactive HTML Renderer (`--render-auto`)
```bash
java -jar dist/flux-processor.jar --render-auto <path/to/student-auto-frames.json> --out ./output
```

### Digital-Twin Sim Auto-Calibration (`--calibrate-sim`)
```bash
java -jar dist/flux-processor.jar <path/to/logs> --calibrate-sim ../Flux-SystemCore-2027/src/main/deploy/configs
```

---

## Custom Robot Profile (`--config-dir`, `--profile`, or `--robot`)
- **Zero-Config Auto-Discovery (`--robot AUTO`, default):** Hydrates from `/FluxFig/EffectiveSnapshot`, local `configs/`, `robot-profile.json`, Team 10413 presets, or topic auto-discovery.
- **`FluxFig` CSV Directory (`--config-dir <path/to/configs>`):** Loads and strictly validates `parameters.csv`, `mechanisms.csv`, `swerve_modules.csv`, `cameras.csv`, and `apriltags.csv`.
- **External JSON Profile (`--profile robot-profile.json`):** Custom CAN IDs, gear ratios, and topic paths without recompiling Java.
