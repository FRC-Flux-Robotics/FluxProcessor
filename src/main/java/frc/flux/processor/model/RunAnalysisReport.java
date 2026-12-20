package frc.flux.processor.model;

import java.util.List;

/** Complete structured analysis output for a single match or practice run. */
public record RunAnalysisReport(
    String runId,
    String robotName,
    String profileSource,
    List<String> profileWarnings,
    String matchType,
    String allianceStation,
    boolean isFmsMatch,
    String namedBattery,
    String gitSha,
    String configSha,
    String videoUrl,
    double videoOffsetSeconds,
    double totalDurationSec,
    double enabledDurationSec,
    double totalDistanceMeters,
    double peakSpeedMps,
    String overallVerdict,
    List<String> keyAlerts,
    BatteryMetrics battery,
    List<CornerMetrics> swerveCorners,
    List<MechanismMetrics> mechanisms,
    List<ShotEvent> shots,
    List<VoiceCorrelation> voiceCorrelations,
    AudioRecordingRef audioRecording,
    List<TimelinePoint> timeline,
    SystemHealthMetrics systemHealth,
    ShopStressGateMetrics shopStressGate,
    List<ElevatorCycleEvent> elevatorCycles,
    List<CameraSnapshotRef> cameraSnapshots,
    CandidateTuningReview candidateTuning,
    DrivetrainDiagnostics drivetrainDiagnostics) {

  public RunAnalysisReport {
    profileSource = (profileSource == null || profileSource.isBlank()) ? "Unknown" : profileSource;
    profileWarnings = profileWarnings == null ? List.of() : List.copyOf(profileWarnings);
    keyAlerts = keyAlerts == null ? List.of() : List.copyOf(keyAlerts);
    swerveCorners = swerveCorners == null ? List.of() : List.copyOf(swerveCorners);
    mechanisms = mechanisms == null ? List.of() : List.copyOf(mechanisms);
    shots = shots == null ? List.of() : List.copyOf(shots);
    voiceCorrelations = voiceCorrelations == null ? List.of() : List.copyOf(voiceCorrelations);
    timeline = timeline == null ? List.of() : List.copyOf(timeline);
    elevatorCycles = elevatorCycles == null ? List.of() : List.copyOf(elevatorCycles);
    cameraSnapshots = cameraSnapshots == null ? List.of() : List.copyOf(cameraSnapshots);
  }

  public record BatteryMetrics(
      String batteryName,
      double restingVoltage,
      double minVoltage,
      double minVoltageTimeSec,
      double estimatedRintMilliOhms,
      double rSquared,
      double peakSupplyCurrentAmps,
      double peakDriveStatorAmps,
      double brownoutWarningSeconds,
      double brownoutCriticalSeconds,
      int enableDropouts,
      String healthGrade) {}

  public record CornerMetrics(
      String corner,
      int driveId,
      int steerId,
      double meanDriveStatorAmps,
      double peakDriveStatorAmps,
      double meanDriveSupplyAmps,
      double peakDriveVelocityRps,
      double meanSteerStatorAmps,
      double peakSteerStatorAmps,
      double driveAsymmetryPct,
      String status,
      int asymmetrySampleCount,
      boolean asymmetryEvaluated) {}

  public record MechanismMetrics(
      String name,
      int motorId,
      String role,
      double meanStatorAmps,
      double peakStatorAmps,
      double peakSupplyAmps,
      double peakVelocityRps,
      double minPositionRot,
      double maxPositionRot,
      int resetCount,
      String status) {}

  public record ShotEvent(
      int shotNumber,
      double timestampSec,
      double durationSec,
      double shooterLeftRps,
      double shooterRightRps,
      double shooterAsymmetryRps,
      double hoodPositionRot,
      double feederPeakStatorAmps,
      double minBatteryVoltageDuringShot,
      String videoLink,
      String status) {}

  public record VoiceUtterance(String role, double timeSec, String text) {}

  public record VoiceCorrelation(
      String speakerRole,
      double spokenTimeSec,
      String transcript,
      double lookbackStartSec,
      String correlatedEventSummary,
      String sensorDiagnosis,
      String videoLink,
      String severity) {}

  /** Recorded mentor/driver audio file ({@code mentor-audio.wav}) and {@code audio-sync.json}. */
  public record AudioRecordingRef(
      String audioFileName,
      String relativePath,
      long enableEpochMs,
      long disableEpochMs,
      double durationSec,
      int sampleRateHz,
      long pcmBytes,
      boolean micAvailable,
      boolean syncPresent) {}

  public record TimelinePoint(
      double timeSec,
      boolean enabled,
      String mode,
      double batteryVoltage,
      double totalDriveStatorAmps,
      double totalSupplyAmps,
      double chassisSpeedMps,
      double shooterLeftRps,
      double feederStatorAmps) {}

  /** Offline SystemCore / roboRIO watch metrics and triggered engineering/pit decisions. */
  public record SystemHealthMetrics(
      String controllerType,
      double loopPeriodMs,
      double loopMedianMs,
      double loopP99Ms,
      double loopMaxMs,
      double firstEnablePeakMs,
      double totalCpuPct,
      double javaProcessCpuPct,
      double visionDaemonCpuPct,
      double softIrqPct,
      double cpuTempC,
      double cpuFreqMHz,
      int throttledFlags,
      long socketCanDropsAndOverruns,
      int socketCanBusErrors,
      double heapAllocRateMbPerSec,
      int gcCorrelatedLoopSpikes,
      double freeStorageMb,
      double ipc,
      double llcMissPct,
      List<SystemWatchDecision> watchDecisions) {}

  public record SystemWatchDecision(
      String category,
      String metricName,
      String measuredValue,
      String threshold,
      String severity,
      String anomalySummary,
      String actionableDecision) {}

  /** Automated pass/fail gate metrics for the 5m x 3m {@code ShopStressSuiteCmd} suite. */
  public record ShopStressGateMetrics(
      boolean present,
      int geofenceBreachCount,
      double figure8LoopClosureDriftCm,
      double maxCameraHandoffStepCm,
      double cornerCurrentSpreadPct,
      String overallGateStatus,
      List<String> gateChecks) {}

  /** Discrete 2027 Elevator + Arm superstructure scoring cycle and keep-out interlock event. */
  public record ElevatorCycleEvent(
      int cycleNumber,
      String targetLevel,
      double startTimeSec,
      double durationSec,
      double peakElevatorPosRot,
      double peakArmPosRot,
      double peakStatorAmps,
      double minBatteryVoltage,
      boolean keepOutInterlockTriggered,
      String status) {}

  /** Event-triggered on-robot camera snapshot ({@code cam-snapshots/*.jpg}) correlated to time. */
  public record CameraSnapshotRef(
      String fileName,
      String cameraName,
      double timestampSec,
      String triggerReason,
      String relativePath) {}

  /** Single modified parameter or relational table cell parsed from {@code tuned-snapshot.txt}. */
  public record TuningDiffEntry(
      String scope, String key, String baseValue, String candidateValue, boolean structural) {}

  /** Evaluation of an unmerged {@code tuned-snapshot.txt} practice tuning capture. */
  public record CandidateTuningReview(
      boolean present,
      String sourceFilePath,
      String activeProfile,
      String baseConfigSha,
      String verdict,
      List<String> verdictReasons,
      List<TuningDiffEntry> entries,
      String promoteCommand) {}

  /** Per-corner wheel speed tracking and high-current slip diagnostics. */
  public record CornerSlipMetrics(
      String corner,
      int sampleCount,
      double rmsErrorMps,
      double peakErrorMps,
      int highSlipEventCount) {}

  /** Summary of a single {@code SysIdRoutine} sweep recorded in {@code .wpilog}. */
  public record SysIdRoutineSummary(
      String routineName, String statesSeen, int sampleCount, double peakVolts) {}

  /** Consolidated drivetrain diagnostics: wheel-slip tracking, SysId, wheel radius, and CAN. */
  public record DrivetrainDiagnostics(
      boolean slipDataPresent,
      int slipSampleCount,
      double overallRmsErrorMps,
      double peakSpeedErrorMps,
      int highSlipEventCount,
      List<CornerSlipMetrics> corners,
      List<SysIdRoutineSummary> sysIdRoutines,
      boolean wheelRadiusPresent,
      double wheelRadiusLatestMeters,
      double wheelRadiusMedianMeters,
      double wheelRadiusGyroDeltaRad,
      double wheelRadiusAvgWheelDeltaRad,
      boolean canDataPresent,
      double canBusAvgPct,
      double canBusPeakPct,
      double rioCanAvgPct,
      double rioCanPeakPct,
      long canBusOffMax,
      long canTxFullMax,
      String canStatus) {}
}
