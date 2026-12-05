package frc.flux.processor.report;

import frc.flux.processor.analysis.LogSeries;
import frc.flux.processor.analysis.RunAnalyzer.AnalysisOutcome;
import frc.flux.processor.ingest.RunBundleReader.RunInputs;
import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.model.RunAnalysisReport.BatteryMetrics;
import frc.flux.processor.model.RunAnalysisReport.TimelinePoint;
import frc.flux.processor.model.RunAnalysisReport.VoiceCorrelation;
import frc.lib.fluxfig.FluxWpiLogCodec.BooleanSample;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import frc.lib.fluxfig.FluxWpiLogCodec.Writer;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;

/**
 * Report-layer Adapter writing unified AdvantageScope {@code merged.wpilog} files combining {@code
 * /FluxAudit/*}, {@code /Odometry/Robot} ({@code struct:Pose2d}), {@code /VoiceNotes/*}, {@code
 * /Rio/*}, {@code /DriveBus/*}, and {@code /MechBus/*} without mutating {@link RunAnalysisReport}.
 */
public final class MergedLogWriter {

  private MergedLogWriter() {}

  /** Writes {@code merged.wpilog} to {@code outPath} from an already-completed analysis outcome. */
  public static void writeMergedLog(Path outPath, RunInputs inputs, AnalysisOutcome outcome)
      throws IOException {
    if (outPath.getParent() != null) {
      Files.createDirectories(outPath.getParent());
    }
    RunAnalysisReport report = outcome.report();
    RobotProfile profile = outcome.resolvedProfile().profile();
    BatteryMetrics battery = report.battery();
    long t0Us = outcome.t0Us();
    long windowEndUs = outcome.windowEndUs();

    try (Writer writer = new Writer(outPath, "FluxProcessor Merged Log")) {
      writer.registerStandardGeometrySchemas(t0Us);

      int eVolt = writer.startEntry("/FluxAudit/BatteryVoltage", "double", "", t0Us);
      int eDriveStator = writer.startEntry("/FluxAudit/TotalDriveStatorAmps", "double", "", t0Us);
      int eSupply = writer.startEntry("/FluxAudit/TotalSupplyAmps", "double", "", t0Us);
      int eSpeed = writer.startEntry("/FluxAudit/ChassisSpeedMps", "double", "", t0Us);
      int eRint = writer.startEntry("/FluxAudit/BatteryEstimatedRintMilliOhms", "double", "", t0Us);
      int eBattName = writer.startEntry("/FluxAudit/NamedBattery", "string", "", t0Us);
      int eProfileSource = writer.startEntry("/FluxAudit/ProfileSource", "string", "", t0Us);

      int eRobotPose = writer.startEntry("/Odometry/Robot", "struct:Pose2d", "", t0Us);
      int eAkitPose =
          writer.startEntry("/AdvantageKit/RealOutputs/Odometry/Robot", "struct:Pose2d", "", t0Us);

      writer.appendDouble(eRint, t0Us, battery.estimatedRintMilliOhms());
      writer.appendString(eBattName, t0Us, battery.batteryName());
      writer.appendString(eProfileSource, t0Us, report.profileSource());

      for (TimelinePoint pt : report.timeline()) {
        long ts = t0Us + Math.round(pt.timeSec() * 1_000_000.0);
        writer.appendDouble(eVolt, ts, pt.batteryVoltage());
        writer.appendDouble(eDriveStator, ts, pt.totalDriveStatorAmps());
        writer.appendDouble(eSupply, ts, pt.totalSupplyAmps());
        writer.appendDouble(eSpeed, ts, pt.chassisSpeedMps());
      }

      writeOdometryPoseSeries(
          writer,
          inputs.allLogs(),
          outcome.driveLog(),
          profile,
          t0Us,
          windowEndUs,
          eRobotPose,
          eAkitPose);

      if (!report.voiceCorrelations().isEmpty()) {
        int eVoice = writer.startEntry("/VoiceNotes/CorrelatedDiagnosis", "string", "", t0Us);
        for (VoiceCorrelation vc : report.voiceCorrelations()) {
          long ts = t0Us + Math.round(vc.spokenTimeSec() * 1_000_000.0);
          writer.appendString(
              eVoice,
              ts,
              "["
                  + vc.speakerRole()
                  + "] \""
                  + vc.transcript()
                  + "\" -> "
                  + vc.correlatedEventSummary()
                  + ": "
                  + vc.sensorDiagnosis());
        }
      }

      copyLogSeries(writer, "/Rio/", outcome.rioLog());
      if (outcome.driveLog() != outcome.rioLog()) {
        copyLogSeries(writer, "/DriveBus/", outcome.driveLog());
      }
      if (outcome.mechLog() != outcome.rioLog() && outcome.mechLog() != outcome.driveLog()) {
        copyLogSeries(writer, "/MechBus/", outcome.mechLog());
      }
    }
  }

  private static void writeOdometryPoseSeries(
      Writer writer,
      List<ParsedLog> allLogs,
      ParsedLog driveLog,
      RobotProfile profile,
      long t0Us,
      long windowEndUs,
      int eRobotPose,
      int eAkitPose)
      throws IOException {
    List<DoubleSample> poseX =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/RealOutputs/Drive/Pose.x",
                "RealOutputs/Drive/Pose.x",
                "/AdvantageKit/RealOutputs/Drive/Pose.x",
                "/Drive/Pose.x",
                "Drive/Pose.x",
                "/RealOutputs/Odometry/Robot.x",
                "/Odometry/Robot.x"));
    List<DoubleSample> poseY =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/RealOutputs/Drive/Pose.y",
                "RealOutputs/Drive/Pose.y",
                "/AdvantageKit/RealOutputs/Drive/Pose.y",
                "/Drive/Pose.y",
                "Drive/Pose.y",
                "/RealOutputs/Odometry/Robot.y",
                "/Odometry/Robot.y"));
    List<DoubleSample> poseRot =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/RealOutputs/Drive/Pose.rotRad",
                "RealOutputs/Drive/Pose.rotRad",
                "/AdvantageKit/RealOutputs/Drive/Pose.rotRad",
                "/Drive/Pose.rotRad",
                "Drive/Pose.rotRad",
                "/RealOutputs/Odometry/Robot.rotRad",
                "/Odometry/Robot.rotRad"));

    if (!poseX.isEmpty() && !poseY.isEmpty()) {
      int step = poseX.size() > 10000 ? 5 : 1;
      for (int i = 0; i < poseX.size(); i += step) {
        DoubleSample sx = poseX.get(i);
        long ts = sx.timestampUs();
        if (ts < t0Us || ts > windowEndUs) {
          continue;
        }
        double y = LogSeries.sampleDoubleAt(poseY, ts, 0.0);
        double rot = LogSeries.sampleDoubleAt(poseRot, ts, 0.0);
        writer.appendPose2d(eRobotPose, ts, sx.value(), y, rot);
        writer.appendPose2d(eAkitPose, ts, sx.value(), y, rot);
      }
      return;
    }

    int pigeonId = profile.pigeonId() > 0 ? profile.pigeonId() : 20;
    List<DoubleSample> yawRad =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/Drive/Gyro/YawPositionRad",
                "Drive/Gyro/YawPositionRad",
                "/AdvantageKit/Drive/Gyro/YawPositionRad",
                "/Drive/GyroYawRad",
                "Drive/GyroYawRad"));
    List<DoubleSample> yawDeg =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "Phoenix6/Pigeon2-" + pigeonId + "/Yaw",
                "/Phoenix6/Pigeon2-" + pigeonId + "/Yaw",
                "/Drive/GyroYawDeg",
                "Drive/GyroYawDeg"));
    boolean useRad = !yawRad.isEmpty();
    List<DoubleSample> yawSeries = useRad ? yawRad : yawDeg;

    long dtUs = 50_000L;
    long endUs = Math.min(Math.max(t0Us + dtUs, windowEndUs), t0Us + 200_000_000L);
    for (long ts = t0Us; ts <= endUs; ts += dtUs) {
      double rawYaw = LogSeries.sampleDoubleAt(yawSeries, ts, 0.0);
      double headingRad = useRad ? rawYaw : Math.toRadians(rawYaw);
      writer.appendPose2d(eRobotPose, ts, 0.0, 0.0, headingRad);
      writer.appendPose2d(eAkitPose, ts, 0.0, 0.0, headingRad);
    }
  }

  private static void copyLogSeries(Writer writer, String prefix, ParsedLog log)
      throws IOException {
    if (log == null) {
      return;
    }
    for (Map.Entry<String, List<BooleanSample>> e : log.allBooleanSeries().entrySet()) {
      List<BooleanSample> samples = e.getValue();
      if (!samples.isEmpty()) {
        int id =
            writer.startEntry(prefix + e.getKey(), "boolean", "", samples.get(0).timestampUs());
        for (BooleanSample s : samples) {
          writer.appendBoolean(id, s.timestampUs(), s.value());
        }
      }
    }
    for (Map.Entry<String, List<StringSample>> e : log.allStringSeries().entrySet()) {
      List<StringSample> samples = e.getValue();
      if (!samples.isEmpty()) {
        int id = writer.startEntry(prefix + e.getKey(), "string", "", samples.get(0).timestampUs());
        for (StringSample s : samples) {
          writer.appendString(id, s.timestampUs(), s.value());
        }
      }
    }
    for (Map.Entry<String, List<DoubleSample>> e : log.allDoubleSeries().entrySet()) {
      List<DoubleSample> samples = e.getValue();
      if (!samples.isEmpty()) {
        int id = writer.startEntry(prefix + e.getKey(), "double", "", samples.get(0).timestampUs());
        int step = samples.size() > 25000 ? 5 : 1;
        for (int i = 0; i < samples.size(); i += step) {
          DoubleSample s = samples.get(i);
          writer.appendDouble(id, s.timestampUs(), s.value());
        }
      }
    }
  }
}
