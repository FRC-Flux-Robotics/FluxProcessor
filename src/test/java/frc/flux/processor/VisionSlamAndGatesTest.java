package frc.flux.processor;

import frc.flux.processor.analysis.AprilTagFieldSlamSolver;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.CheckDistanceSpec;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.SlamResult;
import frc.flux.processor.analysis.CameraExtrinsicSolver;
import frc.flux.processor.analysis.CameraExtrinsicSolver.CalibrationResult;
import frc.flux.processor.analysis.CameraExtrinsicSolver.SolvedCamera;
import frc.flux.processor.analysis.DigitalTwinCalibrator;
import frc.flux.processor.analysis.OlsRegressionHelper;
import frc.flux.processor.analysis.RunAnalyzer;
import frc.flux.processor.analysis.RunAnalyzer.AnalysisOutcome;
import frc.flux.processor.analysis.Se3Math;
import frc.flux.processor.analysis.Se3Math.Se3;
import frc.flux.processor.hoot.HootConverter;
import frc.flux.processor.ingest.RunBundleReader;
import frc.flux.processor.ingest.RunBundleReader.RunInputs;
import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.report.HtmlReportGenerator;
import frc.flux.processor.report.MergedLogWriter;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.Writer;
import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;
import javax.xml.parsers.DocumentBuilderFactory;

/**
 * Deterministic verification suite for M3.2 offline camera-extrinsic calibration, M3.2
 * unknown-field AprilTag SE(3) graph SLAM + SVG/HTML rendering,
 * PT-7/PT-8/PT-10/PT-18/TG-11/PROC-04/08/12/15/16 gates. Invoked by {@link FluxProcessorTest}.
 */
final class VisionSlamAndGatesTest {

  private VisionSlamAndGatesTest() {}

  static void testMcpCliIsParkedWithExitCode2() throws Exception {
    int code = FluxProcessorMain.runCli(new String[] {"--mcp"});
    assertTrue(
        code == FluxProcessorMain.EXIT_PARKED_TOOL && code == 2,
        "Expected --mcp to exit with parked code 2, got " + code);
    boolean mcpLoaded = true;
    try {
      Class.forName("frc.flux.processor.mcp.FluxMcpServer");
    } catch (ClassNotFoundException expected) {
      mcpLoaded = false;
    }
    assertTrue(!mcpLoaded, "FluxMcpServer must be parked out of shipped main classpath");
  }

  static void testCameraExtrinsicSolverSpinOcclusionAndSignInversion() throws Exception {
    double lensZ = 0.52;
    double tagDist = 2.00;
    double trueTagZ = 1.25;
    Se3 tagInWorld = Se3.fromTranslationEuler(tagDist, 0.0, trueTagZ, 0.0, 0.0, Math.PI);

    // 4 physical SystemCore cameras with NWU -Pitch (tilted UP) and distinct yaws
    double[][] trueCams = {
      // x, y, z, rollDeg, pitchDeg, yawDeg
      {0.285, 0.000, lensZ, 0.5, -18.0, 0.0},
      {0.220, 0.265, lensZ, -0.4, -15.0, 45.0},
      {0.220, -0.265, lensZ, 0.3, -15.0, -45.0},
      {-0.280, 0.000, lensZ, -0.2, -14.0, 180.0}
    };
    String[] camNames = {"limelightsc0", "limelightsc1", "limelightsc2", "limelightsc3"};

    Path zipParent = FluxProcessorTest.createTempDir("flux-cam-solve-zip-parent");
    Path spinZip = zipParent.resolve("cam_spin_360.zip");
    Path spinLog = FluxProcessorTest.createTempDir("flux-cam-spin-src").resolve("spin.wpilog");
    writeSyntheticSpinLog(spinLog, trueCams, camNames, tagInWorld, false, false, 42L);
    zipSingleFile(spinLog, "spin.wpilog", spinZip);

    Path outDir = FluxProcessorTest.createTempDir("flux-cam-solve-out");
    int code =
        FluxProcessorMain.runCli(
            new String[] {
              "--solve-cameras",
              spinZip.toString(),
              "--lens-z",
              "0.52",
              "--tag-dist",
              "2.00",
              "--out",
              outDir.toString(),
              "--robot",
              "COMP_2027"
            });
    assertTrue(code == 0, "Expected --solve-cameras CLI exit 0, got " + code);
    assertTrue(
        countEntries(zipParent) == 1,
        "ZIP parent directory must remain clean (no extracted leftovers)");

    Path camerasCsv = outDir.resolve("cameras.csv");
    assertTrue(Files.isRegularFile(camerasCsv), "Expected cameras.csv written by --solve-cameras");
    CalibrationResult res =
        CameraExtrinsicSolver.solveFromPath(spinZip, lensZ, tagDist, outDir, "COMP_2027");
    assertTrue(!res.pitchSignInverted() && !res.yawSignInverted(), "Clean NWU log must not flip");
    assertTrue(res.cameras().size() == 4, "Expected 4 solved cameras, got " + res.cameras().size());

    Map<String, SolvedCamera> byName = new LinkedHashMap<>();
    for (SolvedCamera c : res.cameras()) {
      byName.put(c.cameraName(), c);
      assertTrue(
          !c.occlusions().isEmpty() && c.occlusions().get(0).durationSec() >= 1.0,
          "Expected >=1.0s hand-cover occlusion detected on " + c.cameraName());
    }
    for (int c = 0; c < trueCams.length; c++) {
      SolvedCamera solved = byName.get(camNames[c]);
      assertTrue(solved != null, "Missing solved camera " + camNames[c]);
      assertTrue(
          solved.occlusionOrder() == c,
          "Expected occlusion order "
              + c
              + " for "
              + camNames[c]
              + ", got "
              + solved.occlusionOrder());
      double posErr =
          Math.sqrt(
              Math.pow(solved.xMeters() - trueCams[c][0], 2)
                  + Math.pow(solved.yMeters() - trueCams[c][1], 2)
                  + Math.pow(solved.zMeters() - trueCams[c][2], 2));
      double rollErr = Math.abs(Se3Math.wrapAngleDeg(solved.rollDeg() - trueCams[c][3]));
      double pitchErr = Math.abs(Se3Math.wrapAngleDeg(solved.pitchDeg() - trueCams[c][4]));
      double yawErr = Math.abs(Se3Math.wrapAngleDeg(solved.yawDeg() - trueCams[c][5]));
      assertTrue(
          posErr < 0.01,
          String.format(
              Locale.US,
              "Camera %s translation error %.4f m >= 0.01 m (solved=%.4f,%.4f,%.4f)",
              camNames[c],
              posErr,
              solved.xMeters(),
              solved.yMeters(),
              solved.zMeters()));
      assertTrue(
          rollErr < 0.5 && pitchErr < 0.5 && yawErr < 0.5,
          String.format(
              Locale.US,
              "Camera %s angle error >= 0.5 deg: dRoll=%.2f dPitch=%.2f dYaw=%.2f",
              camNames[c],
              rollErr,
              pitchErr,
              yawErr));
    }

    // Verify FluxFig strict validation on written cameras.csv
    String csvText = Files.readString(camerasCsv, StandardCharsets.UTF_8);
    List<String> strictErrors =
        FluxFig.fromCsvMap(
                Map.of(
                    "parameters.csv",
                    "key,DEFAULT,COMP_2027\ncontrollerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027\n",
                    "cameras.csv",
                    csvText),
                "COMP_2027")
            .validateStrict();
    assertTrue(
        strictErrors.isEmpty(), "cameras.csv must pass FluxFig.validateStrict(): " + strictErrors);

    // Inverted pitch + yaw log: verify automatic detection and recovery within < 0.01 m & < 0.5 deg
    Path invDir = FluxProcessorTest.createTempDir("flux-cam-inv-both");
    writeSyntheticSpinLog(
        invDir.resolve("spin_inv.wpilog"), trueCams, camNames, tagInWorld, true, true, 99L);
    CalibrationResult invRes =
        CameraExtrinsicSolver.solveFromPath(invDir, lensZ, tagDist, invDir, "COMP_2027");
    assertTrue(
        invRes.pitchSignInverted() && invRes.yawSignInverted(),
        "Expected solver to detect both pitch and yaw NWU sign inversions");
    for (int c = 0; c < trueCams.length; c++) {
      String target = camNames[c];
      SolvedCamera solved =
          invRes.cameras().stream()
              .filter(sc -> target.equals(sc.cameraName()))
              .findFirst()
              .orElseThrow();
      double posErr =
          Math.hypot(solved.xMeters() - trueCams[c][0], solved.yMeters() - trueCams[c][1]);
      double pitchErr = Math.abs(Se3Math.wrapAngleDeg(solved.pitchDeg() - trueCams[c][4]));
      double yawErr = Math.abs(Se3Math.wrapAngleDeg(solved.yawDeg() - trueCams[c][5]));
      assertTrue(
          posErr < 0.01 && pitchErr < 0.5 && yawErr < 0.5,
          String.format(
              Locale.US,
              "Inverted-sign recovery failed for %s: posErr=%.4fm dPitch=%.2f dYaw=%.2f",
              target,
              posErr,
              pitchErr,
              yawErr));
    }

    // Pitch-only inverted log
    Path invPitchDir = FluxProcessorTest.createTempDir("flux-cam-inv-pitch");
    writeSyntheticSpinLog(
        invPitchDir.resolve("spin_inv_pitch.wpilog"),
        trueCams,
        camNames,
        tagInWorld,
        true,
        false,
        107L);
    CalibrationResult invPitchRes =
        CameraExtrinsicSolver.solveFromPath(invPitchDir, lensZ, tagDist, invPitchDir, "COMP_2027");
    assertTrue(
        invPitchRes.pitchSignInverted() && !invPitchRes.yawSignInverted(),
        "Expected pitch-only NWU sign inversion detected");
  }

  static void testAprilTagFieldSlamSolver6TagsCheckDistAndSvg() throws Exception {
    // 6 unknown shop-room AprilTags (Tag #1 is anchor at origin facing +X)
    AprilTagSpec[] trueTags = {
      new AprilTagSpec(1, 0.00, 0.00, 1.12, 0.0, 0.0, 0.0),
      new AprilTagSpec(2, 2.40, -1.80, 1.05, 0.0, 0.0, 90.0),
      new AprilTagSpec(3, 5.10, -0.60, 1.24, 0.0, 0.0, 180.0),
      new AprilTagSpec(4, 4.90, 2.30, 1.30, 0.0, 0.0, -150.0),
      new AprilTagSpec(5, 2.20, 3.10, 1.00, 0.0, 0.0, -90.0),
      new AprilTagSpec(6, -0.20, 2.10, 1.18, 0.0, 0.0, -25.0)
    };
    double trueDist14 =
        Math.sqrt(
            Math.pow(trueTags[3].xMeters() - trueTags[0].xMeters(), 2)
                + Math.pow(trueTags[3].yMeters() - trueTags[0].yMeters(), 2)
                + Math.pow(trueTags[3].zMeters() - trueTags[0].zMeters(), 2));

    String camerasCsv =
        """
        robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar
        COMP_2027,limelightsc0,0,0.2800,0.0000,0.5200,0.00,-15.00,0.00,1.00
        COMP_2027,limelightsc1,1,-0.2600,0.0000,0.5000,0.00,-12.00,180.00,1.00
        """;
    Path camDir = FluxProcessorTest.createTempDir("flux-slam-cams");
    Path camerasPath = camDir.resolve("cameras.csv");
    Files.writeString(camerasPath, camerasCsv, StandardCharsets.UTF_8);

    Se3 cam0 = Se3.fromTranslationEuler(0.28, 0.0, 0.52, 0.0, Math.toRadians(-15.0), 0.0);
    Se3 cam1 = Se3.fromTranslationEuler(-0.26, 0.0, 0.50, 0.0, Math.toRadians(-12.0), Math.PI);

    Path zipParent = FluxProcessorTest.createTempDir("flux-slam-zip-parent");
    Path surveyZip = zipParent.resolve("shop_survey.zip");
    Path surveyLog = FluxProcessorTest.createTempDir("flux-slam-src").resolve("survey.wpilog");
    writeSynthetic6TagSurveyLog(surveyLog, trueTags, new Se3[] {cam0, cam1}, 777L);
    zipSingleFile(surveyLog, "survey.wpilog", surveyZip);

    Path outDir = FluxProcessorTest.createTempDir("flux-slam-out");
    String checkArg = String.format(Locale.US, "1:4=%.4f", trueDist14);
    int code =
        FluxProcessorMain.runCli(
            new String[] {
              "--solve-field-map",
              surveyZip.toString(),
              "--anchor-tag",
              "1",
              "--check-dist",
              checkArg,
              "--cameras",
              camerasPath.toString(),
              "--out",
              outDir.toString()
            });
    assertTrue(code == 0, "Expected --solve-field-map exit 0, got " + code);
    assertTrue(countEntries(zipParent) == 1, "Survey ZIP parent folder must remain clean");

    Path tagsCsvPath = outDir.resolve("apriltags.csv");
    Path svgPath = outDir.resolve("field-map.svg");
    Path htmlPath = outDir.resolve("field-map.html");
    assertTrue(
        Files.isRegularFile(tagsCsvPath)
            && Files.isRegularFile(svgPath)
            && Files.isRegularFile(htmlPath),
        "Expected apriltags.csv, field-map.svg, and field-map.html to be generated");

    SlamResult slam =
        AprilTagFieldSlamSolver.solveFromPath(
            surveyZip, 1, CheckDistanceSpec.parse(checkArg), camerasPath, outDir, "COMP_2027");
    assertTrue(slam.aprilTags().size() == 6, "Expected all 6 unknown tags recovered");
    assertTrue(
        slam.checkDistanceErrorMeters() < 0.03,
        "Expected check-dist residual < 0.03 m, got " + slam.checkDistanceErrorMeters());

    Map<Integer, AprilTagSpec> solvedById = new LinkedHashMap<>();
    for (AprilTagSpec t : slam.aprilTags()) {
      solvedById.put(t.id(), t);
    }
    for (AprilTagSpec gt : trueTags) {
      AprilTagSpec s = solvedById.get(gt.id());
      assertTrue(s != null, "Missing solved tag #" + gt.id());
      double err3d =
          Math.sqrt(
              Math.pow(s.xMeters() - gt.xMeters(), 2)
                  + Math.pow(s.yMeters() - gt.yMeters(), 2)
                  + Math.pow(s.zMeters() - gt.zMeters(), 2));
      assertTrue(
          err3d < 0.02,
          String.format(
              Locale.US,
              "Tag #%d 3D error %.4f m >= 0.02 m (solved=%.3f,%.3f,%.3f vs true=%.3f,%.3f,%.3f)",
              gt.id(),
              err3d,
              s.xMeters(),
              s.yMeters(),
              s.zMeters(),
              gt.xMeters(),
              gt.yMeters(),
              gt.zMeters()));
    }

    // Strict FluxFig validation on apriltags.csv
    String aprilTagsCsv = Files.readString(tagsCsvPath, StandardCharsets.UTF_8);
    List<String> tagErrors =
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", "key,DEFAULT\n", "apriltags.csv", aprilTagsCsv), "DEFAULT")
            .validateStrict();
    assertTrue(
        tagErrors.isEmpty(), "apriltags.csv must pass FluxFig.validateStrict(): " + tagErrors);

    // Validate field-map.svg is well-formed XML and field-map.html is offline-safe
    String svgText = Files.readString(svgPath, StandardCharsets.UTF_8);
    DocumentBuilderFactory dbf = DocumentBuilderFactory.newInstance();
    dbf.setNamespaceAware(true);
    dbf.newDocumentBuilder()
        .parse(new ByteArrayInputStream(svgText.getBytes(StandardCharsets.UTF_8)));
    assertTrue(
        svgText.contains("http://www.w3.org/2000/svg")
            && svgText.contains("#1 [ANCHOR]")
            && svgText.contains("robot-trajectory")
            && svgText.contains("check-distance"),
        "SVG must contain namespace, anchor tag, trajectory, and check-distance overlay");

    String htmlText = Files.readString(htmlPath, StandardCharsets.UTF_8);
    assertTrue(
        htmlText.contains("Solved AprilTags") && !htmlText.contains("https://"),
        "field-map.html must be offline-safe with AprilTag summary table");

    // Fail-closed verification when --check-dist disagrees by >= 3 cm
    Path badOut = FluxProcessorTest.createTempDir("flux-slam-bad-check");
    String badCheck = String.format(Locale.US, "1:4=%.4f", trueDist14 + 0.12);
    int badCode =
        FluxProcessorMain.runCli(
            new String[] {
              "--solve-field-map",
              surveyZip.toString(),
              "--anchor-tag",
              "1",
              "--check-dist",
              badCheck,
              "--cameras",
              camerasPath.toString(),
              "--out",
              badOut.toString()
            });
    assertTrue(badCode == 1, "Expected fail-closed exit 1 when check-dist error >= 3 cm");
    assertTrue(
        !Files.exists(badOut.resolve("apriltags.csv")),
        "Fail-closed SLAM must not write invalid apriltags.csv");
  }

  static void testReportMetricsIdenticalWithAndWithoutMerge() throws Exception {
    Path runDir = FluxProcessorTest.createTempDir("flux-pt7-merge-parity");
    Path outMerge = FluxProcessorTest.createTempDir("flux-pt7-out-merge");
    Path outNoMerge = FluxProcessorTest.createTempDir("flux-pt7-out-nomerge");
    FluxProcessorTest.writeMinimalValidDrivetrainLog(runDir.resolve("parity.wpilog"), true);

    RunInputs inputsNoMerge =
        RunBundleReader.read(runDir, outNoMerge, runDir, null, null, "CHASSIS_3");
    RunAnalysisReport reportWithoutMerge =
        RunAnalyzer.analyze(inputsNoMerge, RobotProfile.CHASSIS_3);

    RunInputs inputsMerge = RunBundleReader.read(runDir, outMerge, runDir, null, null, "CHASSIS_3");
    AnalysisOutcome outcomeWithMerge =
        RunAnalyzer.analyzeWithContext(inputsMerge, RobotProfile.CHASSIS_3);
    MergedLogWriter.writeMergedLog(
        outMerge.resolve("merged.wpilog"), inputsMerge, outcomeWithMerge);
    RunAnalysisReport reportWithMerge = outcomeWithMerge.report();

    assertTrue(
        Files.isRegularFile(outMerge.resolve("merged.wpilog")),
        "Expected merged.wpilog written by MergedLogWriter");
    assertTrue(
        reportWithoutMerge.overallVerdict().equals(reportWithMerge.overallVerdict())
            && reportWithoutMerge.profileSource().equals(reportWithMerge.profileSource())
            && reportWithoutMerge.keyAlerts().equals(reportWithMerge.keyAlerts())
            && reportWithoutMerge.swerveCorners().equals(reportWithMerge.swerveCorners())
            && reportWithoutMerge.battery().equals(reportWithMerge.battery())
            && reportWithoutMerge.timeline().equals(reportWithMerge.timeline())
            && reportWithoutMerge
                .drivetrainDiagnostics()
                .equals(reportWithMerge.drivetrainDiagnostics()),
        "RunAnalysisReport metrics must be identical with and without merged.wpilog emission");
  }

  static void testInvalidConfigsFolderIsReportedNotSkipped() throws Exception {
    Path runDir = FluxProcessorTest.createTempDir("flux-pt8-invalid-cfg");
    FluxProcessorTest.writeMinimalValidDrivetrainLog(runDir.resolve("drive.wpilog"), false);
    Path badConfigs = runDir.resolve("configs");
    Files.createDirectories(badConfigs);
    Files.writeString(
        badConfigs.resolve("parameters.csv"),
        "key,DEFAULT,COMP_2027\ncontrollerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027\n",
        StandardCharsets.UTF_8);
    // Duplicate camera portIndex=0 + non-positive stdDevScalar fails FluxFig.validateStrict()
    Files.writeString(
        badConfigs.resolve("cameras.csv"),
        """
        robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar
        COMP_2027,camA,0,0.2,0.0,0.5,0.0,-15.0,0.0,1.0
        COMP_2027,camB,0,-0.2,0.0,0.5,0.0,-15.0,180.0,-0.5
        """,
        StandardCharsets.UTF_8);

    Path outFail = FluxProcessorTest.createTempDir("flux-pt8-fail-out");
    int failCode =
        FluxProcessorMain.runCli(
            new String[] {runDir.toString(), "--out", outFail.toString(), "--no-merge"});
    assertTrue(
        failCode == 1,
        "Invalid configs/ folder must fail closed with exit 1 unless --robot is specified, got "
            + failCode);

    // With explicit --robot, validation failure is surfaced as warning and profileSource is printed
    Path outOverride = FluxProcessorTest.createTempDir("flux-pt8-override-out");
    int okCode =
        FluxProcessorMain.runCli(
            new String[] {
              runDir.toString(),
              "--out",
              outOverride.toString(),
              "--robot",
              "COMP_2027",
              "--no-merge"
            });
    assertTrue(
        okCode == 0,
        "Explicit --robot must allow analysis while surfacing config warning, got " + okCode);
    Path reportHtml = outOverride.resolve(runDir.getFileName()).resolve("report.html");
    String html = Files.readString(reportHtml, StandardCharsets.UTF_8);
    assertTrue(
        html.contains("Profile Source:") && html.contains("failed validation"),
        "report.html must display resolved Profile Source and surfaced config warning");
  }

  static void testEachPromoteBlockCauseBlocksAlone() throws Exception {
    Path cfgDir = FluxProcessorTest.createSampleFluxFigDirectoryWithSwerveModules();

    // 1) Isolated structural key: driveStatorLimitAmps
    RunAnalysisReport rStructDrive =
        runIsolatedTuningFixture(
            cfgDir, "COMP_2027.driveStatorLimitAmps: 60.0 -> 80.0", 12.1, 45.0, false);
    assertTrue(
        "DO_NOT_PROMOTE".equals(rStructDrive.candidateTuning().verdict()),
        "Structural driveStatorLimitAmps alone must block promotion: "
            + rStructDrive.candidateTuning());

    // 2) Isolated structural key: loopPeriodMs (PT-18 unified FluxFig.STRUCTURAL_PARAMETER_KEYS)
    RunAnalysisReport rStructLoop =
        runIsolatedTuningFixture(cfgDir, "COMP_2027.loopPeriodMs: 20 -> 5", 12.1, 45.0, false);
    assertTrue(
        "DO_NOT_PROMOTE".equals(rStructLoop.candidateTuning().verdict())
            && rStructLoop.candidateTuning().entries().stream()
                .anyMatch(e -> e.key().contains("loopPeriodMs") && e.structural()),
        "Structural loopPeriodMs alone must be flagged structural and block promotion: "
            + rStructLoop.candidateTuning());

    // 3) Isolated < 6.8 V brownout sag alone (non-structural maxSpeedMps, 45 A, 0 dropouts)
    RunAnalysisReport rSag =
        runIsolatedTuningFixture(cfgDir, "COMP_2027.maxSpeedMps: 4.80 -> 4.30", 6.55, 45.0, false);
    assertTrue(
        "DO_NOT_PROMOTE".equals(rSag.candidateTuning().verdict()),
        "< 6.8 V sag alone must block promotion: " + rSag.candidateTuning());

    // 4) Isolated FMS enable dropout alone (healthy 12.1 V, 45 A, non-structural override)
    RunAnalysisReport rDropout =
        runIsolatedTuningFixture(cfgDir, "COMP_2027.maxSpeedMps: 4.80 -> 4.30", 12.1, 45.0, true);
    assertTrue(
        rDropout.battery().enableDropouts() > 0
            && "DO_NOT_PROMOTE".equals(rDropout.candidateTuning().verdict()),
        "Enable dropout alone must block promotion (dropouts="
            + rDropout.battery().enableDropouts()
            + "): "
            + rDropout.candidateTuning());

    // 5) Isolated > 60 A drive stator alone (healthy 12.1 V, 0 dropouts, non-structural override)
    RunAnalysisReport rStator =
        runIsolatedTuningFixture(cfgDir, "COMP_2027.maxSpeedMps: 4.80 -> 4.30", 12.1, 68.0, false);
    assertTrue(
        "DO_NOT_PROMOTE".equals(rStator.candidateTuning().verdict()),
        "> 60 A drive stator alone must block promotion: " + rStator.candidateTuning());

    // 6) Zero-diff snapshot must warn (REVIEW_WARNINGS), never READY_TO_PROMOTE
    RunAnalysisReport rNoDiff = runIsolatedTuningFixture(cfgDir, "", 12.1, 45.0, false);
    assertTrue(
        "REVIEW_WARNINGS".equals(rNoDiff.candidateTuning().verdict()),
        "Zero-diff candidate snapshot must return REVIEW_WARNINGS, got "
            + rNoDiff.candidateTuning());

    // 7) Low-R^2 OLS feedforward fit must return null (rejected by R^2 >= 0.50 calibration gate)
    List<DoubleSample> noisyVolts = new java.util.ArrayList<>();
    List<DoubleSample> noisyVel = new java.util.ArrayList<>();
    List<DoubleSample> noisyPos = new java.util.ArrayList<>();
    Random rng = new Random(12345L);
    for (int i = 0; i < 30; i++) {
      long ts = (i + 1) * 50_000L;
      noisyVel.add(new DoubleSample(ts, 4.0 + i * 0.6));
      noisyVolts.add(new DoubleSample(ts, (i % 2 == 0 ? 1.5 : 9.5) + rng.nextGaussian() * 0.1));
      noisyPos.add(new DoubleSample(ts, i * 0.2));
    }
    DigitalTwinCalibrator.MechanismFeedforwardFit noisyFit =
        OlsRegressionHelper.fitFeedforwardSeries(
            "NoisyMech", noisyVolts, noisyVel, noisyPos, "NONE", 1.0, 0.01, 0.0);
    assertTrue(
        noisyFit == null,
        "Low-R^2 noisy feedforward series must return null (no calibration), got " + noisyFit);
  }

  static void testAudioLinkNoAutoTelemetryAndEmptyAllianceFallback() throws Exception {
    Path runDir = FluxProcessorTest.createTempDir("flux-proc12-audio-alliance");
    Files.write(
        runDir.resolve("mentor-audio.wav"),
        new byte[] {'R', 'I', 'F', 'F', 36, 0, 0, 0, 'W', 'A', 'V', 'E', 0, 0, 0, 0});
    Files.writeString(
        runDir.resolve("audio-sync.json"),
        "{\"audioFile\":\"mentor-audio.wav\",\"durationSec\":12.5,\"sampleRateHz\":16000}\n",
        StandardCharsets.UTF_8);

    try (Writer w = new Writer(runDir.resolve("audio_run.wpilog"), "AdvantageKit")) {
      int eEnable = w.startEntry("/DriverStation/Enabled", "boolean", "", 0L);
      int eAlliance = w.startEntry("/DriverStation/AllianceStation", "string", "", 0L);
      int eVolt = w.startEntry("/PowerDistribution/Voltage", "double", "", 0L);
      int[] eStator = new int[4];
      for (int m = 0; m < 4; m++) {
        eStator[m] =
            w.startEntry("/Drive/Module" + m + "/DriveStatorCurrentAmps", "double", "", 0L);
      }
      w.appendString(eAlliance, 100_000L, "Blue 2");
      for (int i = 1; i <= 15; i++) {
        long ts = i * 200_000L;
        w.appendBoolean(eEnable, ts, true);
        w.appendDouble(eVolt, ts, i == 8 ? 6.50 : 12.2);
        for (int m = 0; m < 4; m++) {
          w.appendDouble(eStator[m], ts, 30.0);
        }
      }
      // Trailing empty alliance station emitted at DS disconnect
      w.appendString(eAlliance, 3_200_000L, "");
    }

    Path outDir = FluxProcessorTest.createTempDir("flux-proc12-out");
    RunInputs inputs = RunBundleReader.read(runDir, outDir, runDir, null, null, "COMP_2027");
    RunAnalysisReport report = RunAnalyzer.analyze(inputs, RobotProfile.COMP_2027);

    assertTrue(
        "Blue 2".equals(report.allianceStation()),
        "Empty trailing AllianceStation must fall back to prior non-blank value 'Blue 2', got '"
            + report.allianceStation()
            + "'");
    assertTrue(
        report.voiceCorrelations().isEmpty(),
        "Must never fabricate synthetic AUTO-TELEMETRY voice notes when no notes recorded");
    assertTrue(
        report.audioRecording() != null
            && "mentor-audio.wav".equals(report.audioRecording().relativePath()),
        "Expected mentor-audio.wav linked via AudioRecordingRef");
    assertTrue(
        Files.isRegularFile(outDir.resolve("mentor-audio.wav")),
        "Expected mentor-audio.wav copied into output report directory");

    Path htmlPath = outDir.resolve("report.html");
    HtmlReportGenerator.writeRunReport(report, htmlPath);
    String html = Files.readString(htmlPath, StandardCharsets.UTF_8);
    assertTrue(
        html.contains("<audio controls") && html.contains("mentor-audio.wav"),
        "report.html must embed HTML5 audio player linking mentor-audio.wav");
    assertTrue(!html.contains("AUTO-TELEMETRY"), "report.html must not contain AUTO-TELEMETRY");
  }

  static void testShopStressNoDataWindowingAndScoringStates() throws Exception {
    Path runDir = FluxProcessorTest.createTempDir("flux-proc15-shopstress");
    try (Writer w = new Writer(runDir.resolve("shop_edge.wpilog"), "AdvantageKit")) {
      int eEnable = w.startEntry("/DriverStation/Enabled", "boolean", "", 0L);
      int eVolt = w.startEntry("/PowerDistribution/Voltage", "double", "", 0L);
      int eBreach = w.startEntry("/VirtualGeofence/WallBreached", "boolean", "", 0L);
      int eState = w.startEntry("/Superstructure/State", "string", "", 0L);
      int eElevPos = w.startEntry("/Elevator/PositionRotations", "double", "", 0L);
      int eElevAmps = w.startEntry("/Elevator/StatorCurrentAmps", "double", "", 0L);

      // Out-of-window pre-boot wall breach at t = 0.5s (robot first enabled at t = 12.0s)
      w.appendBoolean(eEnable, 500_000L, false);
      w.appendBoolean(eBreach, 500_000L, true);
      w.appendDouble(eVolt, 500_000L, 12.4);

      for (int i = 0; i <= 25; i++) {
        long ts = 12_000_000L + i * 200_000L;
        w.appendBoolean(eEnable, ts, true);
        w.appendBoolean(eBreach, ts, false);
        w.appendDouble(eVolt, ts, 12.2);
        String state =
            (i >= 3 && i <= 7) ? "SCORING_LOW" : ((i >= 14 && i <= 18) ? "SCORING_HIGH" : "STOW");
        w.appendString(eState, ts, state);
        w.appendDouble(eElevPos, ts, "STOW".equals(state) ? 0.5 : 22.0);
        w.appendDouble(eElevAmps, ts, "STOW".equals(state) ? 2.0 : 28.0);
      }
    }

    RunInputs inputs = RunBundleReader.read(runDir, runDir, runDir, null, null, "COMP_2027");
    RunAnalysisReport report = RunAnalyzer.analyze(inputs, RobotProfile.COMP_2027);

    assertTrue(
        report.shopStressGate() != null && report.shopStressGate().present(),
        "Expected shopStressGate present when VirtualGeofence/WallBreached is logged");
    assertTrue(
        report.shopStressGate().geofenceBreachCount() == 0,
        "Out-of-window pre-boot WallBreached=true must be filtered out, got "
            + report.shopStressGate().geofenceBreachCount());
    assertTrue(
        Double.isNaN(report.shopStressGate().figure8LoopClosureDriftCm())
            && Double.isNaN(report.shopStressGate().maxCameraHandoffStepCm())
            && !"PASS".equals(report.shopStressGate().overallGateStatus()),
        "Missing drift/handoff metrics must report NaN and never PASS: " + report.shopStressGate());
    assertTrue(
        report.elevatorCycles().size() == 2
            && "SCORING_LOW".equals(report.elevatorCycles().get(0).targetLevel())
            && "SCORING_HIGH".equals(report.elevatorCycles().get(1).targetLevel()),
        "Expected SCORING_LOW and SCORING_HIGH elevator cycles detected, got "
            + report.elevatorCycles());
  }

  static void testSystemHealthDynamicLoopPeriodAndNoSummedMaxima() throws Exception {
    Path runDir = FluxProcessorTest.createTempDir("flux-proc16-health");
    Files.writeString(
        runDir.resolve("run-meta.json"), "{\"loopPeriodMs\": 20}\n", StandardCharsets.UTF_8);
    Path nested = runDir.resolve("diagnostics/sub");
    Files.createDirectories(nested);
    Files.writeString(
        nested.resolve("system-snapshot.txt"),
        "[PLATFORM]\n"
            + "controllerType=ROBORIO\n"
            + "hostname=roboRIO-10413\n"
            + "[CPU_AND_IRQ]\n"
            + "totalCpuPct=28.0\n",
        StandardCharsets.UTF_8);

    try (Writer w = new Writer(runDir.resolve("traces_only.wpilog"), "AdvantageKit")) {
      int eEnable = w.startEntry("/DriverStation/Enabled", "boolean", "", 0L);
      int eVolt = w.startEntry("/SystemStats/BatteryVoltage", "double", "", 0L);
      int eDriveMs = w.startEntry("/RealOutputs/Performance/DriveMs", "double", "", 0L);
      int eVisionMs = w.startEntry("/RealOutputs/Performance/VisionMs", "double", "", 0L);
      for (int i = 1; i <= 20; i++) {
        long ts = i * 200_000L;
        w.appendBoolean(eEnable, ts, true);
        w.appendDouble(eVolt, ts, 12.2);
        w.appendDouble(eDriveMs, ts, i == 10 ? 3.5 : 1.0);
        w.appendDouble(eVisionMs, ts, i == 15 ? 4.2 : 1.2);
      }
    }

    RunInputs inputs = RunBundleReader.read(runDir, runDir, runDir, null, null, "COMP_2027");
    RunAnalysisReport report = RunAnalyzer.analyze(inputs, RobotProfile.COMP_2027);
    assertTrue(
        report.systemHealth() != null
            && "ROBORIO".equalsIgnoreCase(report.systemHealth().controllerType())
            && Math.abs(report.systemHealth().totalCpuPct() - 28.0) < 0.1,
        "Expected nested diagnostics/sub/system-snapshot.txt discovered recursively");
    assertTrue(
        Math.abs(report.systemHealth().loopPeriodMs() - 20.0) < 1e-6,
        "Expected loopPeriodMs=20.0 derived from run-meta.json/ROBORIO, got "
            + report.systemHealth().loopPeriodMs());
    assertTrue(
        Double.isNaN(report.systemHealth().loopMaxMs()),
        "Absent TotalLoopMs must remain NaN instead of summing independent subsystem maxima, got "
            + report.systemHealth().loopMaxMs());
  }

  static void testHootConverterWindowsPathAndNoTmpLookup() throws Exception {
    Path tmpDir = FluxProcessorTest.createTempDir("flux-proc08-path");
    Path fakeOwlet = tmpDir.resolve("owlet");
    Files.writeString(fakeOwlet, "stub", StandardCharsets.UTF_8);
    // Non-executable stub must not be selected; once executable, quoted PATH entry resolves
    // cleanly.
    String messyPath =
        "\"C:\\Program Files\\CTRE\";bad\0entry;\"" + tmpDir.toAbsolutePath() + "\";\"\"";
    assertTrue(
        HootConverter.findOwletInPath(messyPath, ";") == null,
        "Non-executable stub must not be picked as owlet");
    assertTrue(fakeOwlet.toFile().setExecutable(true), "Could not mark test owlet stub executable");
    Path found = HootConverter.findOwletInPath(messyPath, ";");
    assertTrue(
        found != null && found.equals(fakeOwlet),
        "Expected quoted PATH directory resolved cleanly without InvalidPathException, got "
            + found);
  }

  private static RunAnalysisReport runIsolatedTuningFixture(
      Path cfgDir,
      String overrideLine,
      double peakSagVolts,
      double peakStatorAmps,
      boolean fmsDropout)
      throws Exception {
    Path runDir = FluxProcessorTest.createTempDir("flux-tg11-iso");
    String snapshot =
        "# FluxFig Effective Snapshot\n# ActiveProfile: COMP_2027\n"
            + (overrideLine.isBlank()
                ? "# RuntimeOverrides:\n"
                : "# RuntimeOverrides:\n#   " + overrideLine + "\n");
    Files.writeString(runDir.resolve("tuned-snapshot.txt"), snapshot, StandardCharsets.UTF_8);

    try (Writer w = new Writer(runDir.resolve("iso.wpilog"), "AdvantageKit")) {
      int eEnable = w.startEntry("/DriverStation/Enabled", "boolean", "", 0L);
      int eFms = w.startEntry("/DriverStation/FMSAttached", "boolean", "", 0L);
      int eVolt = w.startEntry("/PowerDistribution/Voltage", "double", "", 0L);
      int[] eStator = new int[4];
      for (int m = 0; m < 4; m++) {
        eStator[m] =
            w.startEntry("/Drive/Module" + m + "/DriveStatorCurrentAmps", "double", "", 0L);
      }
      for (int i = 1; i <= 30; i++) {
        long ts = i * 200_000L;
        boolean enabled = !fmsDropout || !((i >= 8 && i <= 10) || (i >= 18 && i <= 20));
        w.appendBoolean(eEnable, ts, enabled);
        w.appendBoolean(eFms, ts, fmsDropout);
        w.appendDouble(eVolt, ts, i == 12 ? peakSagVolts : 12.1);
        for (int m = 0; m < 4; m++) {
          w.appendDouble(eStator[m], ts, i == 12 ? peakStatorAmps : 30.0);
        }
      }
    }
    RunInputs inputs = RunBundleReader.read(runDir, runDir, runDir, cfgDir, null, "COMP_2027");
    return RunAnalyzer.analyze(inputs, RobotProfile.COMP_2027);
  }

  private static void writeSyntheticSpinLog(
      Path logPath,
      double[][] trueCams,
      String[] camNames,
      Se3 tagInWorld,
      boolean invertPitch,
      boolean invertYaw,
      long seed)
      throws IOException {
    Random rng = new Random(seed);
    try (Writer w = new Writer(logPath, "CamSpin")) {
      int eYaw = w.startEntry("/RealOutputs/Drive/GyroYawRad", "double", "", 0L);
      int nCams = trueCams.length;
      int[] eName = new int[nCams];
      int[] eCount = new int[nCams];
      int[] eId = new int[nCams];
      int[] eX = new int[nCams];
      int[] eY = new int[nCams];
      int[] eZ = new int[nCams];
      int[] eRoll = new int[nCams];
      int[] ePitch = new int[nCams];
      int[] eCamYaw = new int[nCams];
      int[] eAmb = new int[nCams];
      Se3[] camPoses = new Se3[nCams];

      for (int c = 0; c < nCams; c++) {
        String p = "/RealOutputs/Vision/Camera" + c;
        eName[c] = w.startEntry(p + "/CameraName", "string", "", 0L);
        eCount[c] = w.startEntry(p + "/TagObservationCount", "double", "", 0L);
        eId[c] = w.startEntry(p + "/TagObs0/TagId", "double", "", 0L);
        eX[c] = w.startEntry(p + "/TagObs0/CamToTagX", "double", "", 0L);
        eY[c] = w.startEntry(p + "/TagObs0/CamToTagY", "double", "", 0L);
        eZ[c] = w.startEntry(p + "/TagObs0/CamToTagZ", "double", "", 0L);
        eRoll[c] = w.startEntry(p + "/TagObs0/CamToTagRollRad", "double", "", 0L);
        ePitch[c] = w.startEntry(p + "/TagObs0/CamToTagPitchRad", "double", "", 0L);
        eCamYaw[c] = w.startEntry(p + "/TagObs0/CamToTagYawRad", "double", "", 0L);
        eAmb[c] = w.startEntry(p + "/TagObs0/Ambiguity", "double", "", 0L);
        w.appendString(eName[c], 0L, camNames[c]);
        camPoses[c] =
            Se3.fromTranslationEuler(
                trueCams[c][0],
                trueCams[c][1],
                trueCams[c][2],
                Math.toRadians(trueCams[c][3]),
                Math.toRadians(trueCams[c][4]),
                Math.toRadians(trueCams[c][5]));
      }

      // Phase 1: 4 stationary headings facing tag for each camera with a 1.4s hand-cover occlusion
      long tsUs = 1_000_000L;
      for (int c = 0; c < nCams; c++) {
        double headingRad = Se3Math.wrapAngleRad(-Math.toRadians(trueCams[c][5]));
        for (int step = 0; step < 30; step++) {
          tsUs += 100_000L;
          w.appendDouble(eYaw, tsUs, headingRad);
          boolean handCovered = (step >= 8 && step <= 22); // 1.5s stationary occlusion window
          if (handCovered) {
            w.appendDouble(eCount[c], tsUs, 0.0);
          } else {
            appendCamTagObs(
                w,
                tsUs,
                headingRad,
                camPoses[c],
                tagInWorld,
                invertPitch,
                invertYaw,
                rng,
                eCount[c],
                eId[c],
                eX[c],
                eY[c],
                eZ[c],
                eRoll[c],
                ePitch[c],
                eCamYaw[c],
                eAmb[c],
                7);
          }
        }
      }

      // Phase 2: Full 360-degree spin-in-place (120 steps, 3 deg/step)
      for (int step = 0; step < 120; step++) {
        tsUs += 100_000L;
        double psi = Se3Math.wrapAngleRad(Math.toRadians(step * 3.0));
        w.appendDouble(eYaw, tsUs, psi);
        for (int c = 0; c < nCams; c++) {
          Se3 camInWorld = Se3.fromPlanar(0.0, 0.0, psi).compose(camPoses[c]);
          Se3 camToTag = camInWorld.inverse().compose(tagInWorld);
          double bearingDeg = Math.toDegrees(Math.atan2(camToTag.y(), camToTag.x()));
          if (camToTag.x() > 0.3 && Math.abs(bearingDeg) <= 32.0) {
            appendCamTagObs(
                w,
                tsUs,
                psi,
                camPoses[c],
                tagInWorld,
                invertPitch,
                invertYaw,
                rng,
                eCount[c],
                eId[c],
                eX[c],
                eY[c],
                eZ[c],
                eRoll[c],
                ePitch[c],
                eCamYaw[c],
                eAmb[c],
                7);
          } else {
            w.appendDouble(eCount[c], tsUs, 0.0);
          }
        }
      }
    }
  }

  private static void appendCamTagObs(
      Writer w,
      long tsUs,
      double robotYaw,
      Se3 camInRobot,
      Se3 tagInWorld,
      boolean invertPitch,
      boolean invertYaw,
      Random rng,
      int eCount,
      int eId,
      int eX,
      int eY,
      int eZ,
      int eRoll,
      int ePitch,
      int eYaw,
      int eAmb,
      int tagId)
      throws IOException {
    Se3 camToTag =
        Se3.fromPlanar(0.0, 0.0, robotYaw).compose(camInRobot).inverse().compose(tagInWorld);
    double[] rpy = camToTag.eulerZyxRad();
    double r = rpy[0] + rng.nextGaussian() * Math.toRadians(0.15);
    double p = rpy[1] + rng.nextGaussian() * Math.toRadians(0.15);
    double y = rpy[2] + rng.nextGaussian() * Math.toRadians(0.15);
    if (invertPitch) {
      p = -p;
    }
    if (invertYaw) {
      y = -y;
    }
    w.appendDouble(eCount, tsUs, 1.0);
    w.appendDouble(eId, tsUs, tagId);
    w.appendDouble(eX, tsUs, camToTag.x() + rng.nextGaussian() * 0.003);
    w.appendDouble(eY, tsUs, camToTag.y() + rng.nextGaussian() * 0.003);
    w.appendDouble(eZ, tsUs, camToTag.z() + rng.nextGaussian() * 0.003);
    w.appendDouble(eRoll, tsUs, r);
    w.appendDouble(ePitch, tsUs, p);
    w.appendDouble(eYaw, tsUs, y);
    w.appendDouble(eAmb, tsUs, 0.03);
  }

  private static void writeSynthetic6TagSurveyLog(
      Path logPath, AprilTagSpec[] trueTags, Se3[] camInRobot, long seed) throws IOException {
    Random rng = new Random(seed);
    Se3[] tagPoses = new Se3[trueTags.length];
    for (int i = 0; i < trueTags.length; i++) {
      tagPoses[i] =
          Se3.fromTranslationEuler(
              trueTags[i].xMeters(),
              trueTags[i].yMeters(),
              trueTags[i].zMeters(),
              Math.toRadians(trueTags[i].rollDeg()),
              Math.toRadians(trueTags[i].pitchDeg()),
              Math.toRadians(trueTags[i].yawDeg()));
    }

    try (Writer w = new Writer(logPath, "Survey6Tag")) {
      w.registerStandardGeometrySchemas(0L);
      int ePose = w.startEntry("/RealOutputs/Drive/Pose", "struct:Pose2d", "", 0L);

      int slots = 3;
      int[][] eId = new int[camInRobot.length][slots];
      int[][] eX = new int[camInRobot.length][slots];
      int[][] eY = new int[camInRobot.length][slots];
      int[][] eZ = new int[camInRobot.length][slots];
      int[][] eR = new int[camInRobot.length][slots];
      int[][] eP = new int[camInRobot.length][slots];
      int[][] eYw = new int[camInRobot.length][slots];
      int[][] eAmb = new int[camInRobot.length][slots];
      for (int c = 0; c < camInRobot.length; c++) {
        for (int s = 0; s < slots; s++) {
          String p = "/RealOutputs/Vision/Camera" + c + "/TagObs" + s;
          eId[c][s] = w.startEntry(p + "/TagId", "double", "", 0L);
          eX[c][s] = w.startEntry(p + "/CamToTagX", "double", "", 0L);
          eY[c][s] = w.startEntry(p + "/CamToTagY", "double", "", 0L);
          eZ[c][s] = w.startEntry(p + "/CamToTagZ", "double", "", 0L);
          eR[c][s] = w.startEntry(p + "/CamToTagRollRad", "double", "", 0L);
          eP[c][s] = w.startEntry(p + "/CamToTagPitchRad", "double", "", 0L);
          eYw[c][s] = w.startEntry(p + "/CamToTagYawRad", "double", "", 0L);
          eAmb[c][s] = w.startEntry(p + "/Ambiguity", "double", "", 0L);
        }
      }

      // Closed elliptical survey path around the room (72 steps, returning to start for loop
      // closure)
      double odomX = 1.6;
      double odomY = 0.6;
      double odomYaw = Math.PI;
      double prevTrueX = 1.6;
      double prevTrueY = 0.6;
      double prevTrueYaw = Math.PI;

      for (int step = 0; step <= 72; step++) {
        long tsUs = 1_000_000L + step * 100_000L;
        double u = 2.0 * Math.PI * step / 72.0;
        double trueX = 2.4 + 1.5 * Math.cos(u + Math.PI);
        double trueY = 0.8 + 1.1 * Math.sin(u + Math.PI);
        double trueYaw = Se3Math.wrapAngleRad(u + Math.PI);

        if (step > 0) {
          double dxW = trueX - prevTrueX;
          double dyW = trueY - prevTrueY;
          double c0 = Math.cos(prevTrueYaw);
          double s0 = Math.sin(prevTrueYaw);
          double dxLocal = (c0 * dxW + s0 * dyW) * 1.035; // +3.5% scale drift
          double dyLocal = (-s0 * dxW + c0 * dyW) * 1.035;
          double dYaw =
              Se3Math.wrapAngleRad(trueYaw - prevTrueYaw) + Math.toRadians(0.25); // heading drift
          double co = Math.cos(odomYaw);
          double so = Math.sin(odomYaw);
          odomX += co * dxLocal - so * dyLocal;
          odomY += so * dxLocal + co * dyLocal;
          odomYaw = Se3Math.wrapAngleRad(odomYaw + dYaw);
        }
        prevTrueX = trueX;
        prevTrueY = trueY;
        prevTrueYaw = trueYaw;

        w.appendPose2d(ePose, tsUs, odomX, odomY, odomYaw);
        Se3 robotTrue = Se3.fromPlanar(trueX, trueY, trueYaw);

        for (int c = 0; c < camInRobot.length; c++) {
          Se3 camWorld = robotTrue.compose(camInRobot[c]);
          int slot = 0;
          for (int t = 0; t < trueTags.length && slot < slots; t++) {
            Se3 camToTag = camWorld.inverse().compose(tagPoses[t]);
            double dist =
                Math.sqrt(
                    camToTag.x() * camToTag.x()
                        + camToTag.y() * camToTag.y()
                        + camToTag.z() * camToTag.z());
            double bearingDeg = Math.toDegrees(Math.atan2(camToTag.y(), camToTag.x()));
            // Tag front normal (+X in tag frame) must face toward the camera
            double[] camInTag =
                tagPoses[t].inverse().transformPoint(camWorld.x(), camWorld.y(), camWorld.z());
            if (camToTag.x() > 0.4
                && dist < 5.5
                && Math.abs(bearingDeg) <= 45.0
                && camInTag[0] > 0.2) {
              double[] rpy = camToTag.eulerZyxRad();
              w.appendDouble(eId[c][slot], tsUs, trueTags[t].id());
              w.appendDouble(eX[c][slot], tsUs, camToTag.x() + rng.nextGaussian() * 0.005);
              w.appendDouble(eY[c][slot], tsUs, camToTag.y() + rng.nextGaussian() * 0.005);
              w.appendDouble(eZ[c][slot], tsUs, camToTag.z() + rng.nextGaussian() * 0.005);
              w.appendDouble(eR[c][slot], tsUs, rpy[0] + rng.nextGaussian() * Math.toRadians(0.20));
              w.appendDouble(eP[c][slot], tsUs, rpy[1] + rng.nextGaussian() * Math.toRadians(0.20));
              w.appendDouble(
                  eYw[c][slot], tsUs, rpy[2] + rng.nextGaussian() * Math.toRadians(0.20));
              w.appendDouble(eAmb[c][slot], tsUs, 0.04);
              slot++;
            }
          }
          for (; slot < slots; slot++) {
            w.appendDouble(eId[c][slot], tsUs, -1.0);
          }
        }
      }
    }
  }

  private static void zipSingleFile(Path srcFile, String entryName, Path zipOut)
      throws IOException {
    try (ZipOutputStream zos = new ZipOutputStream(Files.newOutputStream(zipOut))) {
      zos.putNextEntry(new ZipEntry(entryName));
      Files.copy(srcFile, zos);
      zos.closeEntry();
    }
  }

  private static long countEntries(Path dir) throws IOException {
    try (var s = Files.list(dir)) {
      return s.count();
    }
  }

  private static void assertTrue(boolean cond, String msg) {
    if (!cond) {
      throw new AssertionError("Assertion failed: " + msg);
    }
  }
}
