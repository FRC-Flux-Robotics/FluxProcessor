# AGENTS.md — FluxProcessor Repository Guide (FRC Team 10413)

## 1. Repository Overview & Scope
`FluxProcessor` (`frc.flux.processor`) is the **standalone zero-dependency Java 17+ (`--release 17`) post-match `.wpilog`/`.hoot`/audio/camera analyzer, offline 6-DOF camera-extrinsic solver (`--solve-cameras`), unknown-field AprilTag SE(3) graph SLAM solver (`--solve-field-map`), student autonomous 3D video/HTML renderer (`--render-auto`), and Digital-Twin simulation auto-calibrator (`--calibrate-sim`)** for **FRC Team 10413 (FLUX Robotics)**:
- [`README.md`](README.md): CLI flags, features, `logs/` bundle layout (`mentor-audio.wav`, `audio-sync.json`, `run-meta.json`), and report outputs.
- [`libs/fluxfig-1.0.0.jar`](libs/fluxfig-1.0.0.jar): Bundled `FluxFig` library providing `FluxContracts`, `FluxJson`, CSV/snapshot hydration (`FluxFig`, `AprilTagSpec`, `CameraSpec`, unified `STRUCTURAL_PARAMETER_KEYS`), binary `.wpilog` I/O (`FluxWpiLogCodec`), and 14-metric watch evaluation (`FluxSystemSnapshot`).
- [`dist/flux-processor.jar`](dist/flux-processor.jar): Self-contained executable fat-jar for zero-install Windows/Linux execution (`java -jar dist/flux-processor.jar <dir-or-zip>`).
- `src/parked/java/frc/flux/processor/`: Unscheduled tools parked out of the shipped JAR (`FluxMcpServer`, `FuelSimEngine`, `FuelSimVideoRenderer`). Passing `--mcp` exits cleanly with status code `2`.

## 2. Build, Test & Architectural Rules
1. **Java 17+ Compatible Bytecode (`--release 17`):**
   - Always compile with `javac --release 17 -encoding UTF-8 -Xlint:all,-serial -Werror` so `dist/flux-processor.jar` runs on both JDK 17 and JDK 25 workstations.
2. **Ports, Adapters and Contracts & Package Boundaries:**
   - Disk/ZIP ingestion lives in `frc.flux.processor.ingest` (`RunBundleReader`, `RunArchiveDiscovery`).
   - Analysis (`frc.flux.processor.analysis`) is pure and I/O-free for match auditing (`RunAnalyzer.analyze(RunInputs, RobotProfile)`) and never imports `frc.flux.processor.report` or invokes `ProcessBuilder`.
   - Report writers (`frc.flux.processor.report`: `MergedLogWriter`, `HtmlReportGenerator`, `FieldMapSvgRenderer`, `AutoSimVideoRenderer`) consume immutable analysis results without mutating them.
   - `HootConverter` accepts an injectable `ProcessRunner` Port for cross-platform unit tests and never searches world-writable `/tmp/owlet`.
   - Every `.java` file under `src/main/java` stays `<= 800` lines and follows Google Java Style (`google-java-format`).
3. **Offline Local Input Boundary:**
   - `FluxProcessor` consumes local `logs/` run folders, `.zip` archives (extracted to temporary directories cleaned up in `finally`), or `student-auto-frames.json` files and never initiates direct SFTP/SSH connections to a robot.
4. **Verification Command:**
   ```bash
   ./scripts/build.sh
   ```
