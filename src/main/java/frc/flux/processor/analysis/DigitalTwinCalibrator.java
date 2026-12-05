package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxJson;
import frc.lib.fluxfig.FluxWpiLogCodec;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDate;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.stream.Stream;

/**
 * Digital-Twin Simulation Auto-Calibrator ({@code --calibrate-sim <config-dir>}).
 *
 * <p>Extracts empirical plant constants from real robot {@code .wpilog} runs under strict {@code
 * R^2} and excitation gates, delegating feedforward OLS regression to {@link OlsRegressionHelper}
 * and never overwriting production PID gains ({@code kP, kI, kD}) in {@code mechanisms.csv}.
 */
public final class DigitalTwinCalibrator {

  public static final double MIN_MECHANISM_R_SQUARED = OlsRegressionHelper.MIN_MECHANISM_R_SQUARED;
  public static final int MIN_MECHANISM_SAMPLES = OlsRegressionHelper.MIN_MECHANISM_SAMPLES;
  public static final double MIN_VELOCITY_SPREAD_RPS = OlsRegressionHelper.MIN_VELOCITY_SPREAD_RPS;
  public static final double MIN_BATTERY_R_SQUARED = BatteryAnalyzer.MIN_R_SQUARED;
  private static final double MIN_SPIN_YAW_RAD = Math.PI;
  private static final double MIN_SPIN_WHEEL_RAD = 2.0;

  public record MechanismFeedforwardFit(
      String mechanism,
      int sampleCount,
      double kS,
      double kV,
      double kA,
      double kG,
      double rSquared) {}

  public record SimCalibrationSummary(
      String targetProfile,
      double calibratedWheelRadiusMeters,
      double calibratedCouplingRatio,
      Map<String, RunAnalysisReport.BatteryMetrics> calibratedBatteries,
      List<MechanismFeedforwardFit> calibratedMechanisms,
      String updatedConfigSha256,
      Path summaryJsonPath) {}

  private record ScalarCalibration(double value, boolean calibrated, String source) {}

  private DigitalTwinCalibrator() {}

  public static SimCalibrationSummary calibrateAndWrite(
      List<RunAnalysisReport> reports,
      List<Path> runDirs,
      Path configDir,
      Path outputDir,
      String requestedProfile)
      throws IOException {
    List<ParsedLog> allLogs = new ArrayList<>();
    for (Path dir : runDirs) {
      if (Files.isDirectory(dir)) {
        try (Stream<Path> s = Files.walk(dir, 4)) {
          for (Path p : s.filter(Files::isRegularFile).sorted().toList()) {
            String n = p.getFileName().toString().toLowerCase(Locale.ROOT);
            if (n.endsWith(".wpilog") && !n.equals("merged.wpilog")) {
              allLogs.add(FluxWpiLogCodec.read(p));
            }
          }
        }
      }
    }

    String targetProfile =
        (requestedProfile != null
                && !requestedProfile.isBlank()
                && !"AUTO".equalsIgnoreCase(requestedProfile))
            ? requestedProfile
            : (!reports.isEmpty() ? reports.get(0).robotName() : "COMP_2027");

    Map<String, RunAnalysisReport.BatteryMetrics> batteryMap = new LinkedHashMap<>();
    for (RunAnalysisReport r : reports) {
      if (r.battery() != null && r.battery().batteryName() != null) {
        batteryMap.put(r.battery().batteryName(), r.battery());
      }
    }

    double nominalWheelRadius = 0.0508;
    double nominalCoupling = 3.5714;
    double driveBaseRadius = defaultDriveBaseRadius(targetProfile);
    RobotProfile resolvedProfile = RobotProfile.fromPresetName(targetProfile);
    FluxFig fig = null;
    if (configDir != null && Files.isDirectory(configDir)) {
      fig = FluxFig.load(configDir, targetProfile);
      nominalWheelRadius = RobotProfile.getDoubleOrDefault(fig, "wheelRadiusMeters", 0.0508);
      nominalCoupling = RobotProfile.getDoubleOrDefault(fig, "swerveCouplingRatio", 3.5714);
      driveBaseRadius = resolveDriveBaseRadius(fig, driveBaseRadius);
      resolvedProfile = RobotProfile.fromFluxFigDirectory(configDir, targetProfile);
    }

    ScalarCalibration wheelCal =
        estimateWheelRadius(allLogs, resolvedProfile, driveBaseRadius, nominalWheelRadius);
    ScalarCalibration couplingCal = estimateCouplingRatio(allLogs, nominalCoupling);

    List<MechanismFeedforwardFit> mechFits = new ArrayList<>();
    if (fig != null && fig.getTableNames().contains("mechanisms")) {
      List<FluxFig.MechanismSpec> existingSpecs =
          fig.bindTable("mechanisms", targetProfile, FluxFig.MechanismSpec.class);
      for (FluxFig.MechanismSpec spec : existingSpecs) {
        if (spec.mechanism().toLowerCase(Locale.ROOT).startsWith("swervedrive")) {
          continue;
        }
        MechanismFeedforwardFit fit = fitMechanismFeedforward(allLogs, spec);
        if (fit != null) {
          mechFits.add(fit);
        }
      }
    } else {
      mechFits.addAll(fitDiscoveredMechanisms(allLogs));
    }

    String updatedSha = "unmodified";
    if (fig != null && configDir != null) {
      updateBatteryCsvIfCalibrated(fig, configDir, batteryMap);
      updateParametersCsvIfCalibrated(configDir, targetProfile, wheelCal, couplingCal);
      FluxFig reloaded = FluxFig.load(configDir, targetProfile);
      updatedSha = reloaded.getConfigSha256();
    }

    Path outFolder = outputDir != null ? outputDir : (configDir != null ? configDir : Path.of("."));
    Files.createDirectories(outFolder);
    Path jsonPath = outFolder.resolve("sim-calibration.json");
    writeSummaryJson(
        jsonPath, targetProfile, wheelCal, couplingCal, batteryMap, mechFits, updatedSha);

    return new SimCalibrationSummary(
        targetProfile,
        wheelCal.value(),
        couplingCal.value(),
        batteryMap,
        mechFits,
        updatedSha,
        jsonPath);
  }

  private static void updateBatteryCsvIfCalibrated(
      FluxFig fig, Path configDir, Map<String, RunAnalysisReport.BatteryMetrics> batteryMap)
      throws IOException {
    if (!Files.exists(configDir.resolve("batteries.csv")) || batteryMap.isEmpty()) {
      return;
    }
    List<FluxFig.BatterySpec> currentBatteries =
        new ArrayList<>(fig.bindTable("batteries", FluxFig.BatterySpec.class));
    int currentYear = LocalDate.now().getYear();
    boolean anyBatteryUpdated = false;

    for (RunAnalysisReport.BatteryMetrics bm : batteryMap.values()) {
      if (!Double.isFinite(bm.estimatedRintMilliOhms())
          || !Double.isFinite(bm.rSquared())
          || bm.rSquared() < MIN_BATTERY_R_SQUARED) {
        continue;
      }
      double clampedNominal = Math.max(8.0, Math.min(35.0, round1(bm.estimatedRintMilliOhms())));
      int existingIdx = -1;
      for (int i = 0; i < currentBatteries.size(); i++) {
        if (currentBatteries.get(i).batteryName().equalsIgnoreCase(bm.batteryName())
            || currentBatteries.get(i).qrCode().equalsIgnoreCase(bm.batteryName())) {
          existingIdx = i;
          break;
        }
      }
      if (existingIdx >= 0) {
        FluxFig.BatterySpec prev = currentBatteries.get(existingIdx);
        double maxAllowed =
            Math.min(45.0, Math.max(prev.maxAllowedRintMilliOhms(), clampedNominal + 2.0));
        currentBatteries.set(
            existingIdx,
            new FluxFig.BatterySpec(
                prev.batteryName(),
                prev.qrCode(),
                prev.purchaseYear(),
                Math.min(clampedNominal, maxAllowed),
                maxAllowed));
      } else {
        double maxAllowed = Math.min(45.0, Math.max(24.0, clampedNominal + 4.0));
        currentBatteries.add(
            new FluxFig.BatterySpec(
                bm.batteryName(),
                "QR-" + bm.batteryName(),
                currentYear,
                Math.min(clampedNominal, maxAllowed),
                maxAllowed));
      }
      anyBatteryUpdated = true;
    }
    if (anyBatteryUpdated) {
      fig.saveBatterySpecs(currentBatteries);
    }
  }

  private static void updateParametersCsvIfCalibrated(
      Path configDir,
      String targetProfile,
      ScalarCalibration wheelCal,
      ScalarCalibration couplingCal)
      throws IOException {
    if (!Files.exists(configDir.resolve("parameters.csv"))
        || (!wheelCal.calibrated() && !couplingCal.calibrated())) {
      return;
    }
    FluxFig tunableFig = FluxFig.load(configDir, targetProfile);
    tunableFig.setMode(FluxFig.Mode.TUNING);
    if (wheelCal.calibrated()
        && !Double.isNaN(
            RobotProfile.getDoubleOrDefault(tunableFig, "wheelRadiusMeters", Double.NaN))) {
      tunableFig.setOverride(
          targetProfile, "wheelRadiusMeters", String.format(Locale.US, "%.5f", wheelCal.value()));
    }
    if (couplingCal.calibrated()
        && !Double.isNaN(
            RobotProfile.getDoubleOrDefault(tunableFig, "swerveCouplingRatio", Double.NaN))) {
      tunableFig.setOverride(
          targetProfile,
          "swerveCouplingRatio",
          String.format(Locale.US, "%.4f", couplingCal.value()));
    }
    if (tunableFig.isModified()) {
      tunableFig.persistOverridesToCsv();
    }
  }

  private static double defaultDriveBaseRadius(String profileName) {
    String upper = profileName != null ? profileName.toUpperCase(Locale.ROOT) : "";
    if ("CORAL".equals(upper) || "CHASSIS_3".equals(upper)) {
      return Math.hypot(0.5969 * 0.5, 0.5969 * 0.5);
    }
    return Math.hypot(0.56515 * 0.5, 0.56515 * 0.5);
  }

  private static double resolveDriveBaseRadius(FluxFig fig, double fallback) {
    double direct = RobotProfile.getDoubleOrDefault(fig, "driveBaseRadiusMeters", Double.NaN);
    if (Double.isFinite(direct) && direct > 0.15 && direct < 1.0) {
      return direct;
    }
    double trackW = RobotProfile.getDoubleOrDefault(fig, "trackWidthMeters", Double.NaN);
    double wheelB = RobotProfile.getDoubleOrDefault(fig, "wheelBaseMeters", Double.NaN);
    if (Double.isFinite(trackW) && Double.isFinite(wheelB) && trackW > 0.2 && wheelB > 0.2) {
      return Math.hypot(trackW * 0.5, wheelB * 0.5);
    }
    return fallback;
  }

  private static ScalarCalibration estimateWheelRadius(
      List<ParsedLog> allLogs, RobotProfile profile, double driveBaseRadiusMeters, double nominal) {
    List<DoubleSample> wheelTravelRot =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "SimCal/WheelRotationsDelta",
                "/SimCal/WheelRotationsDelta",
                "Drive/WheelRadiusCalRotations",
                "/AdvantageKit/RealOutputs/Drive/WheelRadiusCalRotations"));
    List<DoubleSample> groundDistMeters =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "SimCal/VisionGroundDistanceMeters",
                "/SimCal/VisionGroundDistanceMeters",
                "Drive/WheelRadiusCalGroundMeters",
                "/AdvantageKit/RealOutputs/Drive/WheelRadiusCalGroundMeters"));
    if (!wheelTravelRot.isEmpty() && !groundDistMeters.isEmpty()) {
      double lastRot = wheelTravelRot.get(wheelTravelRot.size() - 1).value();
      double firstRot = wheelTravelRot.get(0).value();
      double rot =
          (wheelTravelRot.size() > 1 && Math.abs(lastRot - firstRot) > 1.0)
              ? Math.abs(lastRot - firstRot)
              : Math.abs(lastRot);
      double lastDist = groundDistMeters.get(groundDistMeters.size() - 1).value();
      double firstDist = groundDistMeters.get(0).value();
      double dist =
          (groundDistMeters.size() > 1 && Math.abs(lastDist - firstDist) > 0.3)
              ? Math.abs(lastDist - firstDist)
              : Math.abs(lastDist);
      if (rot > 1.0 && dist > 0.3) {
        double est = dist / (2.0 * Math.PI * rot);
        if (est >= 0.044 && est <= 0.056) {
          return new ScalarCalibration(est, true, "VISION_GROUND_DISTANCE");
        }
      }
    }

    ScalarCalibration spinCal =
        estimateWheelRadiusFromGyroSpin(allLogs, profile, driveBaseRadiusMeters);
    if (spinCal != null && spinCal.calibrated()) {
      return spinCal;
    }
    return new ScalarCalibration(nominal, false, "NOMINAL_UNMEASURED");
  }

  private static ScalarCalibration estimateWheelRadiusFromGyroSpin(
      List<ParsedLog> allLogs, RobotProfile profile, double driveBaseRadiusMeters) {
    if (allLogs.isEmpty() || driveBaseRadiusMeters <= 0.15) {
      return null;
    }

    int pigeonId = profile != null && profile.pigeonId() > 0 ? profile.pigeonId() : 20;
    List<DoubleSample> yawRadSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "/Drive/Gyro/YawPositionRad",
                "Drive/Gyro/YawPositionRad",
                "/AdvantageKit/Drive/Gyro/YawPositionRad"));
    List<DoubleSample> yawDegSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "Phoenix6/Pigeon2-" + pigeonId + "/Yaw",
                "/Phoenix6/Pigeon2-" + pigeonId + "/Yaw",
                "/Drive/GyroYawDeg",
                "Drive/GyroYawDeg"));
    boolean yawIsRadians = !yawRadSeries.isEmpty();
    List<DoubleSample> yawSeries = yawIsRadians ? yawRadSeries : yawDegSeries;
    if (yawSeries.size() < 10) {
      return null;
    }

    boolean wheelScaleP6 = LogSeries.isPhoenix6DriveWheelScale(profile, allLogs);
    double gearRatio =
        profile != null && profile.driveGearRatio() > 0.0 ? profile.driveGearRatio() : 6.3947;
    List<List<DoubleSample>> wheelSeries = new ArrayList<>();
    List<Double> toWheelRadScale = new ArrayList<>();

    for (int i = 0; i < 4; i++) {
      List<DoubleSample> akitPos =
          LogSeries.findDoubleSeries(
              allLogs,
              null,
              List.of(
                  "/Drive/Module" + i + "/DrivePositionRad",
                  "Drive/Module" + i + "/DrivePositionRad",
                  "/AdvantageKit/Drive/Module" + i + "/DrivePositionRad"));
      if (akitPos.size() >= 10) {
        wheelSeries.add(akitPos);
        toWheelRadScale.add(1.0);
      }
    }
    if (wheelSeries.size() < 2 && profile != null && !profile.corners().isEmpty()) {
      wheelSeries.clear();
      toWheelRadScale.clear();
      for (RobotProfile.CornerConfig c : profile.corners().values()) {
        if (c.driveMotorId() > 0) {
          List<DoubleSample> p6Pos =
              LogSeries.findDoubleSeries(
                  allLogs,
                  null,
                  List.of(
                      "Phoenix6/TalonFX-" + c.driveMotorId() + "/Position",
                      "/Phoenix6/TalonFX-" + c.driveMotorId() + "/Position"));
          if (p6Pos.size() >= 10) {
            wheelSeries.add(p6Pos);
            toWheelRadScale.add(wheelScaleP6 ? (2.0 * Math.PI) : (2.0 * Math.PI / gearRatio));
          }
        }
      }
    }
    if (wheelSeries.size() < 2) {
      return null;
    }

    List<DoubleSample> vxSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "/RealOutputs/Drive/ChassisSpeeds.vx",
                "RealOutputs/Drive/ChassisSpeeds.vx",
                "/AdvantageKit/RealOutputs/Drive/ChassisSpeeds.vx"));
    List<DoubleSample> vySeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "/RealOutputs/Drive/ChassisSpeeds.vy",
                "RealOutputs/Drive/ChassisSpeeds.vy",
                "/AdvantageKit/RealOutputs/Drive/ChassisSpeeds.vy"));
    boolean hasChassisSpeeds = !vxSeries.isEmpty() && !vySeries.isEmpty();

    double spinYawRad = 0.0;
    double spinWheelRad = 0.0;
    int spinSamples = 0;

    double prevRawYawRad =
        yawIsRadians ? yawSeries.get(0).value() : Math.toRadians(yawSeries.get(0).value());
    long prevTs = yawSeries.get(0).timestampUs();
    double[] prevWheelRad = new double[wheelSeries.size()];
    for (int m = 0; m < wheelSeries.size(); m++) {
      prevWheelRad[m] =
          LogSeries.sampleDoubleAt(wheelSeries.get(m), prevTs, 0.0) * toWheelRadScale.get(m);
    }

    for (int i = 1; i < yawSeries.size(); i++) {
      DoubleSample cur = yawSeries.get(i);
      long ts = cur.timestampUs();
      double dt = (ts - prevTs) / 1_000_000.0;
      double curRawYawRad = yawIsRadians ? cur.value() : Math.toRadians(cur.value());
      double dYaw =
          Math.atan2(
              Math.sin(curRawYawRad - prevRawYawRad), Math.cos(curRawYawRad - prevRawYawRad));

      double sumAbsDWheel = 0.0;
      for (int m = 0; m < wheelSeries.size(); m++) {
        double curW =
            LogSeries.sampleDoubleAt(
                    wheelSeries.get(m), ts, prevWheelRad[m] / toWheelRadScale.get(m))
                * toWheelRadScale.get(m);
        sumAbsDWheel += Math.abs(curW - prevWheelRad[m]);
        prevWheelRad[m] = curW;
      }
      double avgDWheel = sumAbsDWheel / wheelSeries.size();
      prevRawYawRad = curRawYawRad;
      prevTs = ts;

      if (dt <= 0.002 || dt > 0.5) {
        continue;
      }
      double yawRate = Math.abs(dYaw) / dt;
      if (yawRate < 0.20) {
        continue;
      }
      if (hasChassisSpeeds) {
        double vx = LogSeries.sampleDoubleAt(vxSeries, ts, 0.0);
        double vy = LogSeries.sampleDoubleAt(vySeries, ts, 0.0);
        if (Math.hypot(vx, vy) > 0.35) {
          continue;
        }
      }
      if (avgDWheel > 1e-4) {
        spinYawRad += Math.abs(dYaw);
        spinWheelRad += avgDWheel;
        spinSamples++;
      }
    }

    if (spinSamples >= 10 && spinYawRad >= MIN_SPIN_YAW_RAD && spinWheelRad >= MIN_SPIN_WHEEL_RAD) {
      double est = (spinYawRad * driveBaseRadiusMeters) / spinWheelRad;
      if (est >= 0.044 && est <= 0.056) {
        return new ScalarCalibration(est, true, "GYRO_SPIN_IN_PLACE");
      }
    }
    return null;
  }

  private static ScalarCalibration estimateCouplingRatio(List<ParsedLog> allLogs, double nominal) {
    List<DoubleSample> couplingSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "SimCal/MeasuredCouplingRatio",
                "/SimCal/MeasuredCouplingRatio",
                "Drive/MeasuredCouplingRatio"));
    if (!couplingSeries.isEmpty()) {
      double v = couplingSeries.get(couplingSeries.size() - 1).value();
      if (Double.isFinite(v) && v >= 0.0 && v <= 6.0) {
        return new ScalarCalibration(v, true, "MEASURED_COUPLING");
      }
    }
    return new ScalarCalibration(nominal, false, "NOMINAL_UNMEASURED");
  }

  private static MechanismFeedforwardFit fitMechanismFeedforward(
      List<ParsedLog> allLogs, FluxFig.MechanismSpec spec) {
    String name = spec.mechanism();
    int id = spec.motorId();
    List<DoubleSample> volts =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "/" + name + "/AppliedVoltage",
                name + "/AppliedVoltage",
                "/AdvantageKit/" + name + "/AppliedVoltage",
                "Mechanisms/" + name + "/LeaderAppliedVolts",
                "/Mechanisms/" + name + "/LeaderAppliedVolts",
                "/AdvantageKit/RealOutputs/Mechanisms/" + name + "/LeaderAppliedVolts",
                "Phoenix6/TalonFX-" + id + "/MotorVoltage",
                "/Phoenix6/TalonFX-" + id + "/MotorVoltage",
                name + "/AppliedVolts"));
    List<DoubleSample> vel =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "/" + name + "/VelocityRPS",
                name + "/VelocityRPS",
                "/AdvantageKit/" + name + "/VelocityRPS",
                "Mechanisms/" + name + "/VelocityRps",
                "/Mechanisms/" + name + "/VelocityRps",
                "/AdvantageKit/RealOutputs/Mechanisms/" + name + "/VelocityRps",
                "Phoenix6/TalonFX-" + id + "/Velocity",
                "/Phoenix6/TalonFX-" + id + "/Velocity",
                name + "/VelocityRps"));
    List<DoubleSample> pos =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "/" + name + "/PositionRotations",
                name + "/PositionRotations",
                "/AdvantageKit/" + name + "/PositionRotations",
                "Mechanisms/" + name + "/PositionRot",
                "/Mechanisms/" + name + "/PositionRot",
                "/AdvantageKit/RealOutputs/Mechanisms/" + name + "/PositionRot",
                "Phoenix6/TalonFX-" + id + "/Position",
                "/Phoenix6/TalonFX-" + id + "/Position",
                name + "/PositionRot"));

    return OlsRegressionHelper.fitFeedforwardSeries(
        name, volts, vel, pos, spec.gravityType(), spec.gearRatio(), spec.kA(), spec.kG());
  }

  private static List<MechanismFeedforwardFit> fitDiscoveredMechanisms(List<ParsedLog> allLogs) {
    List<MechanismFeedforwardFit> fits = new ArrayList<>();
    String[] candidates = {
      "Elevator", "ElevatorLeader", "Arm", "ArmPivot", "Shooter", "Flywheel", "Hood", "Tilter"
    };
    for (String name : candidates) {
      List<DoubleSample> volts =
          LogSeries.findDoubleSeries(
              allLogs,
              null,
              List.of(
                  "/" + name + "/AppliedVoltage",
                  name + "/AppliedVoltage",
                  "/AdvantageKit/" + name + "/AppliedVoltage",
                  "Mechanisms/" + name + "/LeaderAppliedVolts",
                  "/Mechanisms/" + name + "/LeaderAppliedVolts",
                  "/AdvantageKit/RealOutputs/Mechanisms/" + name + "/LeaderAppliedVolts",
                  name + "/AppliedVolts"));
      List<DoubleSample> vel =
          LogSeries.findDoubleSeries(
              allLogs,
              null,
              List.of(
                  "/" + name + "/VelocityRPS",
                  name + "/VelocityRPS",
                  "/AdvantageKit/" + name + "/VelocityRPS",
                  "Mechanisms/" + name + "/VelocityRps",
                  "/Mechanisms/" + name + "/VelocityRps",
                  "/AdvantageKit/RealOutputs/Mechanisms/" + name + "/VelocityRps",
                  name + "/VelocityRps"));
      List<DoubleSample> pos =
          LogSeries.findDoubleSeries(
              allLogs,
              null,
              List.of(
                  "/" + name + "/PositionRotations",
                  name + "/PositionRotations",
                  "/AdvantageKit/" + name + "/PositionRotations",
                  "Mechanisms/" + name + "/PositionRot",
                  "/Mechanisms/" + name + "/PositionRot",
                  "/AdvantageKit/RealOutputs/Mechanisms/" + name + "/PositionRot",
                  name + "/PositionRot"));
      if (!volts.isEmpty() && !vel.isEmpty()) {
        String lower = name.toLowerCase(Locale.ROOT);
        String grav =
            lower.contains("elevator")
                ? "Elevator_Static"
                : (lower.contains("arm") ? "Arm_Cosine" : "None");
        MechanismFeedforwardFit f =
            OlsRegressionHelper.fitFeedforwardSeries(name, volts, vel, pos, grav, 1.0, 0.01, 0.0);
        if (f != null) {
          fits.add(f);
        }
      }
    }
    return fits;
  }

  private static void writeSummaryJson(
      Path jsonPath,
      String profile,
      ScalarCalibration wheelCal,
      ScalarCalibration couplingCal,
      Map<String, RunAnalysisReport.BatteryMetrics> batteries,
      List<MechanismFeedforwardFit> mechs,
      String configSha)
      throws IOException {
    StringBuilder sb = new StringBuilder();
    sb.append("{\n");
    sb.append("  \"targetProfile\": ").append(FluxJson.quote(profile)).append(",\n");
    sb.append("  \"updatedConfigSha256\": ").append(FluxJson.quote(configSha)).append(",\n");
    sb.append("  \"mechanismsCsvModified\": false,\n");
    sb.append("  \"wheelRadiusMeters\": ")
        .append(FluxJson.formatDouble(wheelCal.value(), 5))
        .append(",\n");
    sb.append("  \"wheelRadiusCalibrated\": ").append(wheelCal.calibrated()).append(",\n");
    sb.append("  \"wheelRadiusSource\": ").append(FluxJson.quote(wheelCal.source())).append(",\n");
    sb.append("  \"swerveCouplingRatio\": ")
        .append(FluxJson.formatDouble(couplingCal.value(), 4))
        .append(",\n");
    sb.append("  \"couplingCalibrated\": ").append(couplingCal.calibrated()).append(",\n");
    sb.append("  \"batteries\": [\n");
    int bIdx = 0;
    for (RunAnalysisReport.BatteryMetrics b : batteries.values()) {
      sb.append("    { \"batteryName\": ")
          .append(FluxJson.quote(b.batteryName()))
          .append(", \"estimatedRintMilliOhms\": ")
          .append(FluxJson.formatDouble(b.estimatedRintMilliOhms(), 1))
          .append(", \"restingVoltage\": ")
          .append(FluxJson.formatDouble(b.restingVoltage(), 2))
          .append(", \"minVoltage\": ")
          .append(FluxJson.formatDouble(b.minVoltage(), 2))
          .append(", \"rSquared\": ")
          .append(FluxJson.formatDouble(b.rSquared(), 3))
          .append(" }")
          .append((++bIdx < batteries.size()) ? "," : "")
          .append("\n");
    }
    sb.append("  ],\n");
    sb.append("  \"mechanisms\": [\n");
    for (int i = 0; i < mechs.size(); i++) {
      MechanismFeedforwardFit m = mechs.get(i);
      sb.append("    { \"mechanism\": ")
          .append(FluxJson.quote(m.mechanism()))
          .append(", \"samples\": ")
          .append(m.sampleCount())
          .append(", \"kS\": ")
          .append(FluxJson.formatDouble(m.kS(), 4))
          .append(", \"kV\": ")
          .append(FluxJson.formatDouble(m.kV(), 4))
          .append(", \"kA\": ")
          .append(FluxJson.formatDouble(m.kA(), 4))
          .append(", \"kG\": ")
          .append(FluxJson.formatDouble(m.kG(), 4))
          .append(", \"rSquared\": ")
          .append(FluxJson.formatDouble(m.rSquared(), 3))
          .append(" }")
          .append((i + 1 < mechs.size()) ? "," : "")
          .append("\n");
    }
    sb.append("  ]\n}\n");
    Files.writeString(jsonPath, sb.toString(), StandardCharsets.UTF_8);
  }

  private static double round1(double v) {
    return Math.round(v * 10.0) / 10.0;
  }
}
