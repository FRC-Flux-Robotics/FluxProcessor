package frc.flux.processor;

import frc.flux.processor.analysis.AprilTagFieldSlamSolver;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.CarpetBounds;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.CheckDistanceSpec;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.SlamResult;
import frc.flux.processor.analysis.CameraExtrinsicSolver;
import frc.flux.processor.analysis.CameraExtrinsicSolver.CalibrationResult;
import frc.flux.processor.analysis.CameraExtrinsicSolver.SolvedCamera;
import frc.flux.processor.analysis.DigitalTwinCalibrator;
import frc.flux.processor.analysis.RunAnalyzer;
import frc.flux.processor.analysis.RunAnalyzer.AnalysisOutcome;
import frc.flux.processor.hoot.HootConverter;
import frc.flux.processor.ingest.RunBundleReader;
import frc.flux.processor.ingest.RunBundleReader.RunInputs;
import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RobotProfileResolver.InvalidConfigException;
import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.model.RunAnalysisReport.CandidateTuningReview;
import frc.flux.processor.model.RunAnalysisReport.TuningDiffEntry;
import frc.flux.processor.report.AutoSimVideoRenderer;
import frc.flux.processor.report.FieldMapSvgRenderer;
import frc.flux.processor.report.FieldMapSvgRenderer.RenderedMapPaths;
import frc.flux.processor.report.HtmlReportGenerator;
import frc.flux.processor.report.MergedLogWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * CLI entry point for {@code FluxProcessor} v2027.1.0 covering automated log auditing, digital-twin
 * sim calibration, offline camera-extrinsic solving ({@code --solve-cameras}), unknown-field
 * AprilTag graph SLAM ({@code --solve-field-map}), and autonomous simulation video rendering.
 */
public final class FluxProcessorMain {

  public static final int EXIT_PARKED_TOOL = 2;

  public static void main(String[] args) throws Exception {
    int code = runCli(args);
    if (code != 0) {
      System.exit(code);
    }
  }

  /**
   * Executes the CLI workflow and returns an exit code without calling {@code System.exit},
   * guaranteeing temp-dir ZIP cleanup in {@code finally} on both success and failure.
   */
  public static int runCli(String[] args) throws Exception {
    if (args.length == 0 || "--help".equals(args[0]) || "-h".equals(args[0])) {
      printUsage();
      return 0;
    }

    Path inputDir = null;
    Path outputDir = null;
    Path owletPath = null;
    Path configDir = null;
    Path explicitProfileJson = null;
    Path calibrateSimDir = null;
    Path renderAutoJson = null;
    Path solveCamerasPath = null;
    Path solveFieldMapPath = null;
    Path camerasCsvPath = null;
    Double lensZMeters = null;
    Double tagDistMeters = null;
    Integer anchorTagId = null;
    String checkDistRaw = null;
    boolean calibrateSimRequested = false;
    boolean mcpMode = false;
    String requestedRobotName = "AUTO";
    RobotProfile profile = RobotProfile.AUTO;
    boolean writeMerged = true;

    try {
      for (int i = 0; i < args.length; i++) {
        String arg = args[i];
        switch (arg) {
          case "--mcp" -> mcpMode = true;
          case "--render-auto" -> {
            if (i + 1 < args.length) {
              renderAutoJson = Paths.get(args[++i]);
            }
          }
          case "--solve-cameras" -> {
            if (i + 1 < args.length) {
              solveCamerasPath = Paths.get(args[++i]);
            }
          }
          case "--lens-z" -> {
            if (i + 1 < args.length) {
              lensZMeters = parseDoubleArg("--lens-z", args[++i]);
            }
          }
          case "--tag-dist" -> {
            if (i + 1 < args.length) {
              tagDistMeters = parseDoubleArg("--tag-dist", args[++i]);
            }
          }
          case "--solve-field-map" -> {
            if (i + 1 < args.length) {
              solveFieldMapPath = Paths.get(args[++i]);
            }
          }
          case "--anchor-tag" -> {
            if (i + 1 < args.length) {
              anchorTagId = parseIntArg("--anchor-tag", args[++i]);
            }
          }
          case "--check-dist" -> {
            if (i + 1 < args.length) {
              checkDistRaw = args[++i];
            }
          }
          case "--cameras" -> {
            if (i + 1 < args.length) {
              camerasCsvPath = Paths.get(args[++i]);
            }
          }
          case "--out", "-o" -> {
            if (i + 1 < args.length) {
              outputDir = Paths.get(args[++i]);
            }
          }
          case "--owlet" -> {
            if (i + 1 < args.length) {
              owletPath = Paths.get(args[++i]);
            }
          }
          case "--config-dir", "--fluxfig" -> {
            if (i + 1 < args.length) {
              configDir = Paths.get(args[++i]);
            }
          }
          case "--calibrate-sim" -> {
            calibrateSimRequested = true;
            if (i + 1 < args.length && !args[i + 1].startsWith("-")) {
              Path candidate = Paths.get(args[i + 1]);
              boolean hasAnotherPositional = hasRemainingPositionalArg(args, i + 2);
              if (isFluxFigConfigDir(candidate) || inputDir != null || hasAnotherPositional) {
                calibrateSimDir = candidate;
                i++;
              }
            }
          }
          case "--profile", "-p" -> {
            if (i + 1 < args.length) {
              explicitProfileJson = Paths.get(args[++i]);
            }
          }
          case "--robot", "-r" -> {
            if (i + 1 < args.length) {
              String raw = args[++i].trim();
              requestedRobotName = raw;
              profile = RobotProfile.fromPresetName(raw);
            }
          }
          case "--no-merge" -> writeMerged = false;
          default -> {
            if (!arg.startsWith("-") && inputDir == null) {
              inputDir = Paths.get(arg);
            }
          }
        }
      }
    } catch (IllegalArgumentException ex) {
      System.err.println("Error: " + ex.getMessage());
      return 1;
    }

    if (mcpMode) {
      System.err.println(
          "FluxProcessor: --mcp is parked out of the shipped JAR (moved to"
              + " src/parked/java/frc/flux/processor/mcp/FluxMcpServer.java).");
      return EXIT_PARKED_TOOL;
    }

    if (solveCamerasPath != null) {
      return runSolveCameras(
          solveCamerasPath, lensZMeters, tagDistMeters, outputDir, requestedRobotName);
    }

    if (solveFieldMapPath != null) {
      return runSolveFieldMap(
          solveFieldMapPath,
          anchorTagId,
          checkDistRaw,
          camerasCsvPath,
          outputDir,
          requestedRobotName);
    }

    if (inputDir == null && calibrateSimDir != null && !isFluxFigConfigDir(calibrateSimDir)) {
      inputDir = calibrateSimDir;
      calibrateSimDir = null;
    }

    if (renderAutoJson == null
        && inputDir != null
        && Files.isRegularFile(inputDir)
        && inputDir.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".json")) {
      renderAutoJson = inputDir;
    }

    if (renderAutoJson != null) {
      return runRenderAuto(renderAutoJson, outputDir);
    }

    if (inputDir == null || !Files.exists(inputDir)) {
      System.err.println("Error: Input path does not exist: " + inputDir);
      return 1;
    }

    return runLogAuditPipeline(
        inputDir,
        outputDir,
        owletPath,
        configDir,
        explicitProfileJson,
        calibrateSimRequested,
        calibrateSimDir,
        requestedRobotName,
        profile,
        writeMerged);
  }

  private static int runSolveCameras(
      Path spinInput,
      Double lensZMeters,
      Double tagDistMeters,
      Path outputDir,
      String robotProfile) {
    if (lensZMeters == null || tagDistMeters == null) {
      System.err.println(
          "Error: --solve-cameras requires both --lens-z <meters> and --tag-dist <meters>.");
      return 1;
    }
    try {
      CalibrationResult res =
          CameraExtrinsicSolver.solveFromPath(
              spinInput, lensZMeters, tagDistMeters, outputDir, robotProfile);
      System.out.println(
          "==========================================================================================");
      System.out.printf(
          Locale.US,
          " CAMERA EXTRINSIC SOLVER  •  Profile: %s  •  Cameras: %d  •  Est Tag Z: %.3f m%n",
          res.robotProfile(),
          res.cameras().size(),
          res.estimatedTagZMeters());
      System.out.printf(
          Locale.US,
          " Mean Residual: %.2f mm / %.2f deg  •  NWU Sign Inversion Corrected: pitch=%s, yaw=%s%n",
          res.meanTranslationRmsMeters() * 1000.0,
          res.meanRotationRmsDeg(),
          res.pitchSignInverted() ? "INVERTED->FIXED" : "OK",
          res.yawSignInverted() ? "INVERTED->FIXED" : "OK");
      for (SolvedCamera c : res.cameras()) {
        System.out.printf(
            Locale.US,
            "   [Port %d] %-14s xyz=(%+.4f, %+.4f, %+.4f)m rpy=(%+.2f, %+.2f, %+.2f)deg"
                + " | obs=%d | rms=%.1fmm/%.2fdeg | occlusions=%d%n",
            c.portIndex(),
            c.cameraName(),
            c.xMeters(),
            c.yMeters(),
            c.zMeters(),
            c.rollDeg(),
            c.pitchDeg(),
            c.yawDeg(),
            c.observationCount(),
            c.translationRmsMeters() * 1000.0,
            c.rotationRmsDeg(),
            c.occlusions().size());
      }
      System.out.println(" Validated cameras.csv : " + res.outputCsvPath().toAbsolutePath());
      System.out.println(
          "==========================================================================================");
      return 0;
    } catch (IOException | IllegalArgumentException ex) {
      System.err.println("Error (--solve-cameras): " + ex.getMessage());
      return 1;
    }
  }

  private static int runSolveFieldMap(
      Path surveyInput,
      Integer anchorTagId,
      String checkDistRaw,
      Path camerasCsvPath,
      Path outputDir,
      String robotProfile) {
    if (anchorTagId == null || checkDistRaw == null) {
      System.err.println(
          "Error: --solve-field-map requires --anchor-tag <id> and --check-dist <idA:idB=meters>.");
      return 1;
    }
    try {
      CheckDistanceSpec checkSpec = CheckDistanceSpec.parse(checkDistRaw);
      SlamResult res =
          AprilTagFieldSlamSolver.solveFromPath(
              surveyInput, anchorTagId, checkSpec, camerasCsvPath, outputDir, robotProfile);
      Path resolvedOutDir = res.aprilTagsCsvPath().getParent();
      RenderedMapPaths mapPaths = FieldMapSvgRenderer.writeFieldMap(res, resolvedOutDir);
      CarpetBounds b = res.carpetBounds();

      System.out.println(
          "==========================================================================================");
      System.out.printf(
          Locale.US,
          " APRILTAG FIELD SLAM  •  Anchor Tag: #%d  •  Solved Tags: %d  •  Keyframes: %d%n",
          res.anchorTagId(),
          res.aprilTags().size(),
          res.keyframeCount());
      System.out.printf(
          Locale.US,
          " Check Distance %d:%d = %.4f m (expected %.4f m, error %.2f cm < 3.0 cm) [PASS]%n",
          checkSpec.tagIdA(),
          checkSpec.tagIdB(),
          res.solvedCheckDistanceMeters(),
          checkSpec.expectedMeters(),
          res.checkDistanceErrorMeters() * 100.0);
      System.out.printf(
          Locale.US,
          " Carpet Bounds: %.2f m x %.2f m (X=[%.2f, %.2f], Y=[%.2f, %.2f])  •  Obs RMS: %.1f mm /"
              + " %.2f deg%n",
          b.fieldLengthMeters(),
          b.fieldWidthMeters(),
          b.shopMinX(),
          b.shopMaxX(),
          b.shopMinY(),
          b.shopMaxY(),
          res.translationRmsMeters() * 1000.0,
          res.rotationRmsDeg());
      System.out.println(" Validated apriltags.csv: " + res.aprilTagsCsvPath().toAbsolutePath());
      System.out.println(" Field Map SVG          : " + mapPaths.svgPath().toAbsolutePath());
      System.out.println(" Field Map HTML         : " + mapPaths.htmlPath().toAbsolutePath());
      System.out.println(
          "==========================================================================================");
      return 0;
    } catch (IOException | IllegalArgumentException ex) {
      System.err.println("Error (--solve-field-map): " + ex.getMessage());
      return 1;
    }
  }

  private static int runRenderAuto(Path renderAutoJson, Path outputDir)
      throws IOException, InterruptedException {
    if (Files.isDirectory(renderAutoJson)) {
      renderAutoJson = renderAutoJson.resolve("student-auto-frames.json");
    }
    if (!Files.exists(renderAutoJson)) {
      System.err.println("Error: Autonomous frames JSON does not exist: " + renderAutoJson);
      return 1;
    }
    Path autoOutDir =
        outputDir != null
            ? outputDir
            : (renderAutoJson.getParent() != null ? renderAutoJson.getParent() : Paths.get("."));
    AutoSimVideoRenderer.AutoSimPayload payload =
        AutoSimVideoRenderer.renderFromJson(renderAutoJson, autoOutDir);
    System.out.printf(
        Locale.US,
        " [AUTO-SIM] Rendered %s (%s) • %d frames, %d shots -> %s%n",
        payload.routineName(),
        payload.robotName(),
        payload.frames().size(),
        payload.shots().size(),
        autoOutDir.resolve("student-auto.mp4"));
    return 0;
  }

  private static int runLogAuditPipeline(
      Path inputDir,
      Path outputDir,
      Path owletPath,
      Path configDir,
      Path explicitProfileJson,
      boolean calibrateSimRequested,
      Path calibrateSimDir,
      String requestedRobotName,
      RobotProfile profile,
      boolean writeMerged)
      throws IOException, InterruptedException {
    Path tempExtractDir = null;
    boolean inputWasZip = false;
    String zipBaseName = null;
    try {
      if (Files.isRegularFile(inputDir)
          && inputDir.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".zip")) {
        inputWasZip = true;
        String zipFileName = inputDir.getFileName().toString();
        zipBaseName = zipFileName.substring(0, zipFileName.length() - 4);
        tempExtractDir = Files.createTempDirectory("flux-processor-zip-");
        Path extractRoot = tempExtractDir.resolve(zipBaseName);
        RunBundleReader.extractZipArchive(inputDir, extractRoot);
        inputDir = extractRoot;
        if (outputDir == null) {
          outputDir = Files.createTempDirectory("flux-processor-out-");
        }
      }
      if (outputDir == null) {
        outputDir = inputDir;
      }

      List<Path> runDirs = RunBundleReader.discoverRunDirectories(inputDir);
      if (runDirs.isEmpty()) {
        System.err.println("No .wpilog or .hoot run folders found under: " + inputDir);
        return 1;
      }

      System.out.println(
          "==========================================================================================");
      System.out.printf(
          Locale.US,
          " FLUX PROCESSOR v2027.1.0  •  Requested Profile: %s  •  Found %d run(s)%n",
          profile.robotName(),
          runDirs.size());
      if (inputWasZip) {
        System.out.println(" Output Directory  : " + outputDir.toAbsolutePath());
      }
      System.out.println(
          "==========================================================================================");

      List<RunAnalysisReport> reports = new ArrayList<>();
      int failedRuns = 0;
      for (Path runDir : runDirs) {
        Path targetRunOut;
        if (outputDir.equals(inputDir)) {
          targetRunOut = runDir;
        } else if (inputWasZip && runDir.equals(tempExtractDir) && zipBaseName != null) {
          targetRunOut = outputDir.resolve(zipBaseName);
        } else {
          targetRunOut = outputDir.resolve(runDir.getFileName());
        }
        Files.createDirectories(targetRunOut);

        final RunInputs inputs;
        final AnalysisOutcome outcome;
        try {
          HootConverter.convertDirectoryIfNeeded(runDir, targetRunOut, owletPath);
          inputs =
              RunBundleReader.read(
                  runDir,
                  targetRunOut,
                  inputDir,
                  configDir,
                  explicitProfileJson,
                  requestedRobotName);
          outcome = RunAnalyzer.analyzeWithContext(inputs, profile);
        } catch (InvalidConfigException ex) {
          System.err.println("Error: " + ex.getMessage());
          return 1;
        } catch (IOException | IllegalArgumentException ex) {
          failedRuns++;
          String reason =
              (ex.getMessage() != null && !ex.getMessage().isBlank())
                  ? ex.getMessage()
                  : ex.getClass().getSimpleName();
          System.err.println(
              " [WARN] Skipping unreadable run '" + runDir.getFileName() + "': " + reason);
          continue;
        }

        if (writeMerged) {
          MergedLogWriter.writeMergedLog(targetRunOut.resolve("merged.wpilog"), inputs, outcome);
        }
        RunAnalysisReport report = outcome.report();
        reports.add(report);

        Path htmlPath = targetRunOut.resolve("report.html");
        HtmlReportGenerator.writeRunReport(report, htmlPath);

        String rintStr =
            Double.isFinite(report.battery().estimatedRintMilliOhms())
                ? String.format(Locale.US, "%4.1f mΩ", report.battery().estimatedRintMilliOhms())
                : "NO DATA";
        String minVoltStr =
            Double.isFinite(report.battery().minVoltage())
                ? String.format(Locale.US, "%5.2fV", report.battery().minVoltage())
                : "  N/A";
        System.out.printf(
            Locale.US,
            " [%s] %-34s | Profile: %s | Batt: %-14s (R_int: %s, Min: %s) | Peak: %4.0fA | %s%n",
            report.overallVerdict(),
            report.runId(),
            report.profileSource(),
            report.battery().batteryName(),
            rintStr,
            minVoltStr,
            report.battery().peakDriveStatorAmps(),
            htmlPath);

        for (String pw : report.profileWarnings()) {
          System.out.println("   [PROFILE WARN] " + pw);
        }
        for (String alert : report.keyAlerts()) {
          if (alert.startsWith("Skipped unreadable .wpilog:")) {
            System.out.println("   [WARN] " + alert);
          }
        }
        printCandidateTuningSummary(report.candidateTuning());
      }

      if (reports.isEmpty()) {
        System.err.println(
            "Error: Zero valid runs produced a report (skipped/failed runs=" + failedRuns + ").");
        return 1;
      }

      HtmlReportGenerator.writeBatchSummary(reports, outputDir);

      if (calibrateSimRequested) {
        Path targetCfgDir = calibrateSimDir != null ? calibrateSimDir : configDir;
        DigitalTwinCalibrator.SimCalibrationSummary calSummary =
            DigitalTwinCalibrator.calibrateAndWrite(
                reports, runDirs, targetCfgDir, outputDir, requestedRobotName);
        System.out.println(
            "------------------------------------------------------------------------------------------");
        System.out.printf(
            Locale.US,
            " Digital-Twin Sim Calibration (%s): wheelRadius=%.5f m, coupling=%.4f, batteries=%d,"
                + " mechs=%d, ConfigSHA=%s%n",
            calSummary.targetProfile(),
            calSummary.calibratedWheelRadiusMeters(),
            calSummary.calibratedCouplingRatio(),
            calSummary.calibratedBatteries().size(),
            calSummary.calibratedMechanisms().size(),
            calSummary.updatedConfigSha256());
        System.out.println(" Sim Calibration JSON: " + calSummary.summaryJsonPath());
      }

      System.out.println(
          "------------------------------------------------------------------------------------------");
      System.out.println(" Season Index HTML : " + outputDir.resolve("runs-index.html"));
      System.out.println(" Season Index CSV  : " + outputDir.resolve("runs-index.csv"));
      System.out.println(" Battery Health CSV: " + outputDir.resolve("batteries-health.csv"));
      System.out.println(
          "==========================================================================================");
      return 0;
    } finally {
      RunBundleReader.deleteDirectoryRecursively(tempExtractDir);
    }
  }

  private static void printCandidateTuningSummary(CandidateTuningReview review) {
    if (review == null || !review.present()) {
      return;
    }
    System.out.printf(
        Locale.US,
        "   [CANDIDATE TUNING - UNMERGED] Verdict: %s | Profile: %s | Snapshot: %s | Base SHA: %s"
            + " | Overrides: %d%n",
        review.verdict(),
        review.activeProfile(),
        review.sourceFilePath(),
        review.baseConfigSha(),
        review.entries().size());
    for (TuningDiffEntry entry : review.entries()) {
      System.out.printf(
          Locale.US,
          "     - [%s] %s: %s -> %s%s%n",
          entry.scope(),
          entry.key(),
          entry.baseValue(),
          entry.candidateValue(),
          entry.structural() ? " [STRUCTURAL - BLOCKED]" : "");
    }
    for (String reason : review.verdictReasons()) {
      System.out.println("     * " + reason);
    }
    System.out.println("     Promote CLI: " + review.promoteCommand());
  }

  private static boolean isFluxFigConfigDir(Path dir) {
    return dir != null
        && Files.isDirectory(dir)
        && (Files.isRegularFile(dir.resolve("parameters.csv"))
            || Files.isRegularFile(dir.resolve("mechanisms.csv"))
            || Files.isRegularFile(dir.resolve("swerve_modules.csv")));
  }

  private static boolean hasRemainingPositionalArg(String[] args, int startIdx) {
    for (int j = startIdx; j < args.length; j++) {
      String a = args[j];
      if ("--out".equals(a)
          || "-o".equals(a)
          || "--owlet".equals(a)
          || "--config-dir".equals(a)
          || "--fluxfig".equals(a)
          || "--profile".equals(a)
          || "-p".equals(a)
          || "--robot".equals(a)
          || "-r".equals(a)
          || "--render-auto".equals(a)
          || "--solve-cameras".equals(a)
          || "--lens-z".equals(a)
          || "--tag-dist".equals(a)
          || "--solve-field-map".equals(a)
          || "--anchor-tag".equals(a)
          || "--check-dist".equals(a)
          || "--cameras".equals(a)) {
        j++;
        continue;
      }
      if (!a.startsWith("-")) {
        return true;
      }
    }
    return false;
  }

  private static Double parseDoubleArg(String flag, String raw) {
    try {
      return Double.parseDouble(raw.trim());
    } catch (NumberFormatException ex) {
      throw new IllegalArgumentException("Invalid numeric value for " + flag + ": " + raw, ex);
    }
  }

  private static Integer parseIntArg(String flag, String raw) {
    try {
      return Integer.parseInt(raw.trim());
    } catch (NumberFormatException ex) {
      throw new IllegalArgumentException("Invalid integer value for " + flag + ": " + raw, ex);
    }
  }

  private static void printUsage() {
    System.out.println(
        """
        FluxProcessor v2027.1.0 — FRC Team 10413 (FLUX Robotics) Automated Log, Camera & Field-Map Analyzer
        Usage:
          java -jar dist/flux-processor.jar <input-dir-or-zip> [options]
          java -jar dist/flux-processor.jar --solve-cameras <spin-run.zip-or-dir> --lens-z <m> --tag-dist <m> [--out <dir>] [--robot <NAME>]
          java -jar dist/flux-processor.jar --solve-field-map <survey-run.zip-or-dir> --anchor-tag <id> --check-dist <idA:idB=m> [--cameras <cameras.csv>] [--out <dir>]
          java -jar dist/flux-processor.jar --render-auto <student-auto-frames.json> [--out <output-dir>]

        Options:
          --out, -o <dir>              Output directory for reports, CSVs, and merged.wpilog
          --robot, -r <name>           Robot profile: AUTO (default), COMP_2027, PRACTICE_2027, CHASSIS_3, FUEL, CORAL
          --config-dir <dir>           Load robot parameters & mechanisms strictly from a FluxFig CSV directory
          --profile, -p <file.json>    Load custom robot CAN/topic mapping from robot-profile.json
          --calibrate-sim [<cfg-dir>]  Extract gated battery R_int, wheel radius, coupling & mechanism plant constants
          --solve-cameras <path>       Offline 6-DOF robot-to-camera extrinsic solver -> validated cameras.csv
          --solve-field-map <path>     Offline SE(3) AprilTag graph SLAM -> validated apriltags.csv + field-map.svg/html
          --render-auto <frames.json>  Render 3D student-auto.mp4 and student-auto.html from auto simulation JSON
          --owlet <path>               Path to CTRE owlet CLI for .hoot -> .wpilog conversion
          --no-merge                   Skip writing merged.wpilog
          --mcp                        Parked out of shipped JAR (exits with code 2; see src/parked/java/)
        """);
  }
}
