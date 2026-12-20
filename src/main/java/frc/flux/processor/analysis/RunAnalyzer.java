package frc.flux.processor.analysis;

import frc.flux.processor.analysis.MatchWindowAndVoiceCorrelator.MatchWindowContext;
import frc.flux.processor.analysis.SystemHealthWatchAnalyzer.TimingWindow;
import frc.flux.processor.ingest.RunBundleReader.RunInputs;
import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RobotProfileResolver;
import frc.flux.processor.model.RobotProfileResolver.ResolvedProfile;
import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.model.RunAnalysisReport.BatteryMetrics;
import frc.flux.processor.model.RunAnalysisReport.CameraSnapshotRef;
import frc.flux.processor.model.RunAnalysisReport.CandidateTuningReview;
import frc.flux.processor.model.RunAnalysisReport.CornerMetrics;
import frc.flux.processor.model.RunAnalysisReport.DrivetrainDiagnostics;
import frc.flux.processor.model.RunAnalysisReport.ElevatorCycleEvent;
import frc.flux.processor.model.RunAnalysisReport.MechanismMetrics;
import frc.flux.processor.model.RunAnalysisReport.ShopStressGateMetrics;
import frc.flux.processor.model.RunAnalysisReport.ShotEvent;
import frc.flux.processor.model.RunAnalysisReport.SystemHealthMetrics;
import frc.flux.processor.model.RunAnalysisReport.SystemWatchDecision;
import frc.flux.processor.model.RunAnalysisReport.TimelinePoint;
import frc.flux.processor.model.RunAnalysisReport.VoiceCorrelation;
import frc.lib.fluxfig.FluxContracts;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pure I/O-free multi-bus log analyzer orchestrating battery, swerve, mechanism, shot, voice,
 * shop-stress, system-health, drivetrain, and candidate-tuning analysis strictly over pre-read
 * {@link RunInputs}.
 */
public final class RunAnalyzer {

  private static final double BROWNOUT_CRIT_VOLTS = BatteryAnalyzer.BROWNOUT_CRIT_VOLTS;

  /** Output bundle pairing the analyzed report with resolved profile and bus log handles. */
  public record AnalysisOutcome(
      RunAnalysisReport report,
      ResolvedProfile resolvedProfile,
      ParsedLog rioLog,
      ParsedLog driveLog,
      ParsedLog mechLog,
      long t0Us,
      long windowEndUs) {}

  private RunAnalyzer() {}

  /** Analyzes immutable pre-read {@link RunInputs} with zero disk or process I/O. */
  public static RunAnalysisReport analyze(RunInputs inputs, RobotProfile requestedProfile) {
    return analyzeWithContext(inputs, requestedProfile).report();
  }

  /** Analyzes {@link RunInputs} and returns bus/window context for downstream report writers. */
  public static AnalysisOutcome analyzeWithContext(
      RunInputs inputs, RobotProfile requestedProfile) {
    if (inputs == null || inputs.allLogs().isEmpty()) {
      throw new IllegalArgumentException("RunInputs must contain at least one parsed .wpilog");
    }

    ResolvedProfile resolved =
        RobotProfileResolver.resolve(
            requestedProfile,
            inputs.configDir(),
            inputs.explicitProfileJson(),
            inputs.localConfigsDir(),
            inputs.localProfileJsonText(),
            inputs.parentProfileJsonText(),
            inputs.allLogs(),
            inputs.runDir());
    RobotProfile profile = resolved.profile();

    List<ParsedLog> allLogs = inputs.allLogs();
    ParsedLog[] busLogs = assignBusLogs(allLogs, profile);
    ParsedLog rioLog = busLogs[0];
    ParsedLog driveLog = busLogs[1];
    ParsedLog mechLog = busLogs[2];

    String runId = inputs.runId();
    MatchWindowContext win =
        MatchWindowAndVoiceCorrelator.resolveMatchWindowContext(runId, allLogs, rioLog);

    String namedBattery = resolveBatteryName(inputs, profile.robotName(), allLogs);
    String gitSha = resolveGitSha(inputs, allLogs);
    String configSha = resolveConfigSha(inputs, allLogs);
    String videoUrl = inputs.metaVideoUrl() != null ? inputs.metaVideoUrl() : "";
    double videoOffsetSec = inputs.metaVideoOffsetSec();

    List<TimelinePoint> timeline =
        TimelineAndMechanismAnalyzer.buildTimeline(
            win.t0Us(),
            win.totalDurationSec(),
            profile,
            allLogs,
            rioLog,
            driveLog,
            mechLog,
            win.enableSeries());

    double totalDistanceM = 0.0;
    double peakSpeedMps = 0.0;
    for (int i = 0; i < timeline.size(); i++) {
      TimelinePoint pt = timeline.get(i);
      if (pt.chassisSpeedMps() > peakSpeedMps) {
        peakSpeedMps = pt.chassisSpeedMps();
      }
      if (i > 0 && pt.enabled()) {
        double dt = pt.timeSec() - timeline.get(i - 1).timeSec();
        if (dt > 0.0 && dt < 1.0) {
          totalDistanceM += pt.chassisSpeedMps() * dt;
        }
      }
    }

    int enableDropouts =
        MatchWindowAndVoiceCorrelator.countEnableDropouts(win, timeline, allLogs, rioLog);
    BatteryMetrics battery = BatteryAnalyzer.analyze(namedBattery, timeline, enableDropouts);
    List<CornerMetrics> swerveCorners =
        SwerveSymmetryAnalyzer.analyze(profile, allLogs, driveLog, win.t0Us(), win.windowEndUs());
    List<MechanismMetrics> mechanisms =
        TimelineAndMechanismAnalyzer.analyzeMechanisms(
            profile, allLogs, mechLog, win.t0Us(), win.windowEndUs());
    List<ShotEvent> shots =
        TimelineAndMechanismAnalyzer.detectShots(
            timeline,
            profile,
            allLogs,
            mechLog,
            win.t0Us(),
            videoUrl,
            videoOffsetSec,
            win.firstEnableUs());
    List<ElevatorCycleEvent> elevatorCycles =
        ShopStressAndElevatorAnalyzer.detectElevatorCycles(
            profile, allLogs, mechLog, timeline, win.t0Us(), win.windowEndUs());
    ShopStressGateMetrics shopStressGate =
        ShopStressAndElevatorAnalyzer.analyzeShopStressGate(
            allLogs, swerveCorners, win.t0Us(), win.windowEndUs());
    List<CameraSnapshotRef> cameraSnapshots = inputs.cameraSnapshots();
    List<VoiceCorrelation> voiceCorrelations =
        MatchWindowAndVoiceCorrelator.correlateVoiceNotes(
            inputs.voiceUtterances(),
            timeline,
            shots,
            elevatorCycles,
            cameraSnapshots,
            battery,
            videoUrl,
            videoOffsetSec,
            win.firstEnableUs(),
            win.t0Us());
    SystemHealthMetrics systemHealth =
        SystemHealthWatchAnalyzer.analyze(
            inputs.systemSnapshotText(),
            allLogs,
            inputs.metaLoopPeriodMs(),
            new TimingWindow(win.t0Us(), win.windowEndUs(), win.firstEnableUs()));
    DrivetrainDiagnostics drivetrainDiagnostics =
        DrivetrainDiagnosticsAnalyzer.analyze(
            profile, allLogs, driveLog, win.t0Us(), win.windowEndUs());

    List<String> alerts = new ArrayList<>();
    String overallVerdict =
        evaluateVerdictAndAlerts(
            battery,
            swerveCorners,
            mechanisms,
            shopStressGate,
            systemHealth,
            drivetrainDiagnostics,
            win.enabledDurationSec(),
            inputs.skippedLogWarnings(),
            resolved.warnings(),
            alerts);

    CandidateTuningReview candidateTuning =
        CandidateTuningAnalyzer.analyze(
            inputs,
            profile.robotName(),
            battery,
            swerveCorners,
            mechanisms,
            shopStressGate,
            systemHealth,
            win.enabledDurationSec());

    RunAnalysisReport report =
        new RunAnalysisReport(
            runId,
            profile.robotName(),
            resolved.source(),
            resolved.warnings(),
            win.matchType(),
            win.alliance(),
            win.isFms(),
            namedBattery,
            gitSha,
            configSha,
            videoUrl,
            videoOffsetSec,
            win.totalDurationSec(),
            win.enabledDurationSec(),
            totalDistanceM,
            peakSpeedMps,
            overallVerdict,
            alerts,
            battery,
            swerveCorners,
            mechanisms,
            shots,
            voiceCorrelations,
            inputs.audioRecording(),
            timeline,
            systemHealth,
            shopStressGate,
            elevatorCycles,
            cameraSnapshots,
            candidateTuning,
            drivetrainDiagnostics);

    return new AnalysisOutcome(
        report, resolved, rioLog, driveLog, mechLog, win.t0Us(), win.windowEndUs());
  }

  /**
   * Returns {@code true} only for safe {@code http://} or {@code https://} external video URLs,
   * rejecting {@code javascript:}, {@code data:}, and malformed schemes.
   */
  public static boolean isSafeHttpUrl(String rawUrl) {
    if (rawUrl == null) {
      return false;
    }
    String trimmed = rawUrl.trim();
    if (trimmed.isEmpty()) {
      return false;
    }
    String lower = trimmed.toLowerCase(Locale.ROOT);
    if (!lower.startsWith("http://") && !lower.startsWith("https://")) {
      return false;
    }
    for (int i = 0; i < trimmed.length(); i++) {
      char ch = trimmed.charAt(i);
      if (ch <= 0x20 || ch == '"' || ch == '\'' || ch == '<' || ch == '>') {
        return false;
      }
    }
    return true;
  }

  public static String buildVideoJumpLink(
      String videoUrl, double videoOffsetSec, double eventTimeFromEnableSec) {
    if (!isSafeHttpUrl(videoUrl)) {
      return "";
    }
    String cleanUrl = videoUrl.trim();
    int jumpSec = Math.max(0, (int) Math.floor(videoOffsetSec + eventTimeFromEnableSec - 3.0));
    if (cleanUrl.contains("youtube.com") || cleanUrl.contains("youtu.be")) {
      String sep = cleanUrl.contains("?") ? "&" : "?";
      return cleanUrl + sep + "t=" + jumpSec + "s";
    }
    return cleanUrl + "#t=" + jumpSec;
  }

  private static String resolveBatteryName(
      RunInputs inputs, String robotName, List<ParsedLog> allLogs) {
    if (inputs.metaBatteryName() != null && !inputs.metaBatteryName().isBlank()) {
      return inputs.metaBatteryName().trim();
    }
    List<StringSample> wpiBatt =
        LogSeries.findStringSeries(
            allLogs,
            null,
            List.of(
                "/FluxAudit/NamedBattery",
                "FluxAudit/NamedBattery",
                "/RealOutputs/Battery/Name",
                "RealOutputs/Battery/Name",
                "/AdvantageKit/RealOutputs/Battery/Name",
                "/Battery/Name",
                "Battery/Name",
                "/AdvantageKit/Battery/Name"));
    for (int i = wpiBatt.size() - 1; i >= 0; i--) {
      String val = wpiBatt.get(i).value();
      if (val != null && !val.isBlank() && !"UNSET".equalsIgnoreCase(val.trim())) {
        return val.trim();
      }
    }
    return "FUEL".equalsIgnoreCase(robotName)
        ? "FUEL-Comp-Battery"
        : (robotName != null && !robotName.isBlank() ? robotName + "-Battery" : "Main-Battery");
  }

  private static String resolveGitSha(RunInputs inputs, List<ParsedLog> allLogs) {
    if (inputs.metaGitSha() != null && !inputs.metaGitSha().isBlank()) {
      return inputs.metaGitSha().trim();
    }
    List<StringSample> wpiGit =
        LogSeries.findStringSeries(
            allLogs,
            null,
            List.of(
                "/RealMetadata/GitSHA",
                "RealMetadata/GitSHA",
                "/AdvantageKit/RealMetadata/GitSHA",
                "/FluxFig/GitSHA",
                "FluxFig/GitSHA",
                "/AdvantageKit/RealOutputs/FluxFig/GitSHA",
                "/Metadata/GitSHA",
                "GitSHA"));
    for (StringSample s : wpiGit) {
      if (s.value() != null && !s.value().isBlank()) {
        return s.value().trim();
      }
    }
    return "unknown";
  }

  private static String resolveConfigSha(RunInputs inputs, List<ParsedLog> allLogs) {
    if (inputs.metaConfigSha() != null && !inputs.metaConfigSha().isBlank()) {
      return inputs.metaConfigSha().trim();
    }
    String key = FluxContracts.LOG_CONFIG_SHA256_KEY;
    List<StringSample> wpiCfg =
        LogSeries.findStringSeries(
            allLogs,
            null,
            List.of(
                "/RealMetadata/" + key,
                "RealMetadata/" + key,
                "/AdvantageKit/RealMetadata/" + key,
                "/RealOutputs/FluxFig/Boot" + key,
                "RealOutputs/FluxFig/Boot" + key,
                "/AdvantageKit/RealOutputs/FluxFig/Boot" + key,
                "/FluxFig/" + key,
                "FluxFig/" + key,
                "/AdvantageKit/RealOutputs/FluxFig/" + key,
                "/RealOutputs/FluxFig/EffectiveVersion",
                "/AdvantageKit/RealOutputs/FluxFig/EffectiveVersion",
                "/FluxFig/EffectiveVersion",
                "FluxFig/EffectiveVersion"));
    for (StringSample s : wpiCfg) {
      if (s.value() != null && !s.value().isBlank()) {
        return s.value().trim();
      }
    }
    return "default";
  }

  private static ParsedLog[] assignBusLogs(List<ParsedLog> allLogs, RobotProfile profile) {
    ParsedLog rioLog = null;
    ParsedLog driveLog = null;
    ParsedLog mechLog = null;

    for (ParsedLog parsed : allLogs) {
      String name = parsed.sourcePath().getFileName().toString().toLowerCase(Locale.ROOT);
      if (name.contains("_drive")
          || name.contains("c44632da")
          || (profile.pigeonId() > 0
              && parsed
                  .entriesByName()
                  .containsKey("Phoenix6/Pigeon2-" + profile.pigeonId() + "/Yaw"))
          || hasAnyCornerTopicInLog(parsed, profile)) {
        if (driveLog == null || name.contains("_drive") || name.contains("c44632da")) {
          driveLog = parsed;
        }
      }
      if (name.contains("_mech")
          || name.contains("ea94e177")
          || hasAnyMechanismTopicInLog(parsed, profile)) {
        if (mechLog == null || name.contains("_mech") || name.contains("ea94e177")) {
          mechLog = parsed;
        }
      }
      if (name.contains("_rio")
          || name.startsWith("rio_")
          || parsed.entriesByName().containsKey("RobotEnable")
          || parsed.entriesByName().containsKey("/DriverStation/Enabled")
          || parsed.entriesByName().containsKey("DS:enabled")) {
        if (rioLog == null || name.contains("_rio") || name.startsWith("rio_")) {
          rioLog = parsed;
        }
      }
    }

    if (driveLog == null && !allLogs.isEmpty()) {
      driveLog = allLogs.get(0);
    }
    if (mechLog == null && allLogs.size() == 1) {
      mechLog = allLogs.get(0);
    }
    if (rioLog == null && !allLogs.isEmpty()) {
      rioLog = allLogs.get(0);
    }
    return new ParsedLog[] {rioLog, driveLog, mechLog};
  }

  private static String evaluateVerdictAndAlerts(
      BatteryMetrics battery,
      List<CornerMetrics> swerveCorners,
      List<MechanismMetrics> mechanisms,
      ShopStressGateMetrics shopStressGate,
      SystemHealthMetrics systemHealth,
      DrivetrainDiagnostics drivetrainDiagnostics,
      double enabledDurationSec,
      List<String> skippedLogWarnings,
      List<String> profileWarnings,
      List<String> alerts) {
    String overallVerdict = "PASS";
    if (skippedLogWarnings != null && !skippedLogWarnings.isEmpty()) {
      overallVerdict = "WARN";
      alerts.addAll(skippedLogWarnings);
    }
    if (profileWarnings != null && !profileWarnings.isEmpty()) {
      if ("PASS".equals(overallVerdict)) {
        overallVerdict = "WARN";
      }
      alerts.addAll(profileWarnings);
    }

    if ((Double.isFinite(battery.minVoltage()) && battery.minVoltage() < BROWNOUT_CRIT_VOLTS)
        || battery.enableDropouts() > 0) {
      overallVerdict = "CRITICAL";
      String minVStr =
          Double.isFinite(battery.minVoltage())
              ? String.format(Locale.US, "%.2f V", battery.minVoltage())
              : "N/A";
      alerts.add(
          String.format(
              Locale.US,
              "Battery voltage sagged to %s (@ %.1fs) under %.0f A peak drive stator load (%d"
                  + " mid-match enable dropouts).",
              minVStr,
              battery.minVoltageTimeSec(),
              battery.peakDriveStatorAmps(),
              battery.enableDropouts()));
    } else if ((Double.isFinite(battery.minVoltage()) && battery.minVoltage() < 7.5)
        || (Double.isFinite(battery.estimatedRintMilliOhms())
            && battery.estimatedRintMilliOhms() > 20.0)) {
      if ("PASS".equals(overallVerdict)) {
        overallVerdict = "WARN";
      }
      String rintStr =
          Double.isFinite(battery.estimatedRintMilliOhms())
              ? String.format(Locale.US, "%.1f mΩ", battery.estimatedRintMilliOhms())
              : "NO DATA";
      String minVStr =
          Double.isFinite(battery.minVoltage())
              ? String.format(Locale.US, "%.2f V", battery.minVoltage())
              : "N/A";
      alerts.add(
          String.format(
              Locale.US,
              "Battery min voltage %s (estimated R_int = %s) — monitor battery health.",
              minVStr,
              rintStr));
    }

    for (CornerMetrics c : swerveCorners) {
      if ("FAIL".equals(c.status()) || "WARN".equals(c.status())) {
        if ("PASS".equals(overallVerdict)) {
          overallVerdict = "WARN";
        }
        boolean overLimit =
            c.peakDriveStatorAmps() > SwerveSymmetryAnalyzer.DRIVE_STATOR_LIMIT_AMPS;
        boolean asymFlagged =
            c.asymmetryEvaluated()
                && Math.abs(c.driveAsymmetryPct()) > SwerveSymmetryAnalyzer.ASYMMETRY_WARN_PCT;
        if (asymFlagged) {
          String limitNote =
              overLimit
                  ? String.format(
                      Locale.US,
                      " [exceeds %.0f A drive stator limit]",
                      SwerveSymmetryAnalyzer.DRIVE_STATOR_LIMIT_AMPS)
                  : "";
          alerts.add(
              String.format(
                  Locale.US,
                  "Swerve corner %s (Drive ID %d) straight-line current asymmetry %+.1f%% vs."
                      + " 4-corner median (n=%d straight active samples, overall active mean %.1f"
                      + " A, peak %.1f A)%s.",
                  c.corner(),
                  c.driveId(),
                  c.driveAsymmetryPct(),
                  c.asymmetrySampleCount(),
                  c.meanDriveStatorAmps(),
                  c.peakDriveStatorAmps(),
                  limitNote));
        } else {
          alerts.add(
              String.format(
                  Locale.US,
                  "Swerve corner %s (Drive ID %d) peak drive stator %.1f A exceeds %.0f A drive"
                      + " stator limit (overall active mean %.1f A, n=%d straight active samples).",
                  c.corner(),
                  c.driveId(),
                  c.peakDriveStatorAmps(),
                  SwerveSymmetryAnalyzer.DRIVE_STATOR_LIMIT_AMPS,
                  c.meanDriveStatorAmps(),
                  c.asymmetrySampleCount()));
        }
      }
    }

    for (MechanismMetrics m : mechanisms) {
      if ("WARN".equals(m.status())) {
        if ("PASS".equals(overallVerdict)) {
          overallVerdict = "WARN";
        }
        alerts.add(
            String.format(
                Locale.US,
                "Mechanism %s (ID %d) experienced %d motor reset(s) or high current (peak %.1f A).",
                m.name(),
                m.motorId(),
                m.resetCount(),
                m.peakStatorAmps()));
      }
    }

    if (shopStressGate != null && shopStressGate.present()) {
      if ("FAIL".equals(shopStressGate.overallGateStatus())) {
        overallVerdict = "CRITICAL";
      } else if ("WARN".equals(shopStressGate.overallGateStatus())
          && "PASS".equals(overallVerdict)) {
        overallVerdict = "WARN";
      }
      for (String gc : shopStressGate.gateChecks()) {
        if (gc.startsWith("[FAIL]") || gc.startsWith("[WARN]")) {
          alerts.add("ShopStress 5m x 3m Gate " + gc);
        }
      }
    }

    if (systemHealth != null) {
      for (SystemWatchDecision wd : systemHealth.watchDecisions()) {
        if ("CRITICAL".equals(wd.severity())) {
          overallVerdict = "CRITICAL";
        } else if ("PASS".equals(overallVerdict)) {
          overallVerdict = "WARN";
        }
        alerts.add(
            String.format(
                Locale.US,
                "[%s] %s (%s): %s -> %s",
                wd.category(),
                wd.metricName(),
                wd.measuredValue(),
                wd.anomalySummary(),
                wd.actionableDecision()));
      }
    }

    if (drivetrainDiagnostics != null && "WARN".equals(drivetrainDiagnostics.canStatus())) {
      if ("PASS".equals(overallVerdict)) {
        overallVerdict = "WARN";
      }
      alerts.add(
          String.format(
              Locale.US,
              "CAN bus utilization / error warning (Swerve peak=%.1f%%, RIO peak=%.1f%%, BusOff=%d,"
                  + " TxFull=%d).",
              Double.isFinite(drivetrainDiagnostics.canBusPeakPct())
                  ? drivetrainDiagnostics.canBusPeakPct()
                  : 0.0,
              Double.isFinite(drivetrainDiagnostics.rioCanPeakPct())
                  ? drivetrainDiagnostics.rioCanPeakPct()
                  : 0.0,
              drivetrainDiagnostics.canBusOffMax(),
              drivetrainDiagnostics.canTxFullMax()));
    }

    List<String> missingTelemetry = new ArrayList<>();
    if (swerveCorners == null || swerveCorners.isEmpty()) {
      missingTelemetry.add("swerve corners");
    }
    if (battery == null || !Double.isFinite(battery.minVoltage())) {
      missingTelemetry.add("battery voltage");
    }
    if (!Double.isFinite(enabledDurationSec) || enabledDurationSec <= 0.0) {
      missingTelemetry.add("enabled time");
    }
    if (!missingTelemetry.isEmpty()) {
      if ("PASS".equals(overallVerdict)) {
        overallVerdict = "NO DATA";
      }
      alerts.add(
          "Incomplete telemetry — missing "
              + String.join(", ", missingTelemetry)
              + " (cannot verify PASS).");
    }

    if (alerts.isEmpty()) {
      String minVStr =
          Double.isFinite(battery.minVoltage())
              ? String.format(Locale.US, "%.2f V", battery.minVoltage())
              : "N/A";
      String rintStr =
          Double.isFinite(battery.estimatedRintMilliOhms())
              ? String.format(Locale.US, "%.1f mΩ", battery.estimatedRintMilliOhms())
              : "NO DATA";
      String symmetryNote = "";
      if (!swerveCorners.isEmpty()) {
        int minSamples =
            swerveCorners.stream().mapToInt(CornerMetrics::asymmetrySampleCount).min().orElse(0);
        boolean evaluated = swerveCorners.stream().allMatch(CornerMetrics::asymmetryEvaluated);
        symmetryNote =
            evaluated
                ? String.format(Locale.US, "; straight-line symmetry n=%d", minSamples)
                : String.format(
                    Locale.US,
                    "; straight-line symmetry not evaluated: n=%d < %d samples",
                    minSamples,
                    SwerveSymmetryAnalyzer.MIN_STRAIGHT_ACTIVE_SAMPLES);
      }
      alerts.add(
          String.format(
              Locale.US,
              "All %d swerve corners and %d mechanisms within nominal bounds (Min Battery %s, R_int"
                  + " %s%s).",
              swerveCorners.size(),
              mechanisms.size(),
              minVStr,
              rintStr,
              symmetryNote));
    }
    return overallVerdict;
  }

  private static boolean hasAnyCornerTopicInLog(ParsedLog log, RobotProfile profile) {
    for (RobotProfile.CornerConfig c : profile.corners().values()) {
      if (!LogSeries.findDoubleSeriesByTopic(List.of(log), log, c.driveStatorTopic()).isEmpty()
          || !LogSeries.findDoubleSeriesByTopic(List.of(log), log, c.driveVelocityTopic())
              .isEmpty()) {
        return true;
      }
    }
    return false;
  }

  private static boolean hasAnyMechanismTopicInLog(ParsedLog log, RobotProfile profile) {
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      if (!LogSeries.findDoubleSeriesByTopic(List.of(log), log, m.statorTopic()).isEmpty()
          || !LogSeries.findDoubleSeriesByTopic(List.of(log), log, m.velocityTopic()).isEmpty()) {
        return true;
      }
    }
    return false;
  }
}
