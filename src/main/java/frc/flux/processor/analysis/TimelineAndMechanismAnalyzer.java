package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport.MechanismMetrics;
import frc.flux.processor.model.RunAnalysisReport.ShotEvent;
import frc.flux.processor.model.RunAnalysisReport.TimelinePoint;
import frc.lib.fluxfig.FluxWpiLogCodec.BooleanSample;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Pure I/O-free timeline synthesizer, voltage-source collector, mechanism metrics extractor, and
 * shooter/feeder shot-event detector used by {@link RunAnalyzer}.
 */
final class TimelineAndMechanismAnalyzer {

  private TimelineAndMechanismAnalyzer() {}

  static List<TimelinePoint> buildTimeline(
      long t0Us,
      double totalDurationSec,
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog rioLog,
      ParsedLog driveLog,
      ParsedLog mechLog,
      List<BooleanSample> enableS) {
    int steps = Math.min(3000, Math.max(10, (int) Math.ceil(totalDurationSec * 5.0)));
    double dt = totalDurationSec > 0 ? totalDurationSec / steps : 0.2;

    List<StringSample> modeS =
        LogSeries.findStringSeries(
            allLogs,
            rioLog,
            List.of(
                "RobotMode",
                "/DriverStation/Mode",
                "DriverStation/Mode",
                "/AdvantageKit/DriverStation/Mode",
                "DS:mode"));
    List<BooleanSample> autoS =
        LogSeries.findBooleanSeries(
            allLogs,
            rioLog,
            List.of(
                "/DriverStation/Autonomous",
                "DriverStation/Autonomous",
                "/AdvantageKit/DriverStation/Autonomous"));
    List<BooleanSample> testS =
        LogSeries.findBooleanSeries(
            allLogs,
            rioLog,
            List.of(
                "/DriverStation/Test", "DriverStation/Test", "/AdvantageKit/DriverStation/Test"));

    List<List<DoubleSample>> voltageSources =
        collectVoltageSources(profile, allLogs, rioLog, driveLog, mechLog);

    List<List<DoubleSample>> driveStators = new ArrayList<>();
    List<List<DoubleSample>> driveSupplies = new ArrayList<>();
    List<List<DoubleSample>> driveVelocities = new ArrayList<>();
    List<Double> velConversionFactors = new ArrayList<>();
    boolean wheelScalePhoenix6 = LogSeries.isPhoenix6DriveWheelScale(profile, allLogs);
    double wheelCircumferenceM = 2.0 * Math.PI * profile.wheelRadiusMeters();
    double rotToMeters = (1.0 / Math.max(1.0, profile.driveGearRatio())) * wheelCircumferenceM;

    for (RobotProfile.CornerConfig c : profile.corners().values()) {
      driveStators.add(LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, c.driveStatorTopic()));
      driveSupplies.add(LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, c.driveSupplyTopic()));
      driveVelocities.add(
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, c.driveVelocityTopic()));
      String vTopicLower = c.driveVelocityTopic().toLowerCase(Locale.ROOT);
      if (vTopicLower.contains("meterspersec") || vTopicLower.contains("mps")) {
        velConversionFactors.add(1.0);
      } else if (vTopicLower.contains("radpersec")) {
        velConversionFactors.add(profile.wheelRadiusMeters());
      } else if (wheelScalePhoenix6 && vTopicLower.contains("phoenix6/talonfx")) {
        velConversionFactors.add(wheelCircumferenceM);
      } else {
        velConversionFactors.add(rotToMeters);
      }
    }

    List<DoubleSample> chassisVx =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/RealOutputs/Drive/ChassisSpeeds.vx",
                "RealOutputs/Drive/ChassisSpeeds.vx",
                "/AdvantageKit/RealOutputs/Drive/ChassisSpeeds.vx"));
    List<DoubleSample> chassisVy =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/RealOutputs/Drive/ChassisSpeeds.vy",
                "RealOutputs/Drive/ChassisSpeeds.vy",
                "/AdvantageKit/RealOutputs/Drive/ChassisSpeeds.vy"));
    List<DoubleSample> directTotalSupply =
        LogSeries.findDoubleSeries(
            allLogs,
            rioLog,
            List.of(
                "/PowerDistribution/TotalCurrent",
                "PowerDistribution/TotalCurrent",
                "/AdvantageKit/PowerDistribution/TotalCurrent",
                "/Battery/CurrentAmps",
                "Battery/CurrentAmps",
                "/AdvantageKit/Battery/CurrentAmps",
                "/SystemStats/BatteryCurrent",
                "SystemStats/BatteryCurrent",
                "/AdvantageKit/SystemStats/BatteryCurrent"));
    List<DoubleSample> driveTotalSupply =
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/RealOutputs/Drive/TotalSupplyCurrentAmps",
                "RealOutputs/Drive/TotalSupplyCurrentAmps",
                "/AdvantageKit/RealOutputs/Drive/TotalSupplyCurrentAmps"));

    RobotProfile.MechMotorSpec shooterLeader = findShooterLeader(profile);
    RobotProfile.MechMotorSpec feederSpec = findFeederMechanism(profile, shooterLeader);
    List<DoubleSample> shooterLeftVel =
        shooterLeader != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, shooterLeader.velocityTopic())
            : Collections.emptyList();
    List<DoubleSample> feederStator =
        feederSpec != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, feederSpec.statorTopic())
            : Collections.emptyList();

    List<List<DoubleSample>> mechSupplies = new ArrayList<>();
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      mechSupplies.add(LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, m.supplyTopic()));
    }

    List<TimelinePoint> points = new ArrayList<>(steps + 1);
    long halfWindowUs = Math.max(20_000L, Math.round(dt * 500_000.0));
    int nonEmptyDriveSupplies = 0;
    for (List<DoubleSample> s : driveSupplies) {
      if (!s.isEmpty()) {
        nonEmptyDriveSupplies++;
      }
    }

    for (int i = 0; i <= steps; i++) {
      double tSec = i * dt;
      long tsUs = t0Us + Math.round(tSec * 1_000_000.0);
      long wMinUs = tsUs - halfWindowUs;
      long wMaxUs = tsUs + halfWindowUs;

      boolean enabled = LogSeries.sampleBooleanAt(enableS, tsUs, false);
      String fallbackMode =
          !enabled
              ? "Disabled"
              : (LogSeries.sampleBooleanAt(autoS, tsUs, false)
                  ? "Auto"
                  : (LogSeries.sampleBooleanAt(testS, tsUs, false) ? "Test" : "Teleop"));
      String mode = LogSeries.sampleStringAt(modeS, tsUs, fallbackMode);

      double vBatt = Double.POSITIVE_INFINITY;
      for (List<DoubleSample> vSrc : voltageSources) {
        double vSample = LogSeries.minInWindowOrSample(vSrc, wMinUs, wMaxUs, tsUs, Double.NaN);
        if (Double.isFinite(vSample) && vSample > 3.0) {
          vBatt = Math.min(vBatt, vSample);
        }
      }
      if (!Double.isFinite(vBatt)) {
        vBatt = Double.NaN;
      }

      double sumDriveStator = 0.0;
      for (List<DoubleSample> s : driveStators) {
        sumDriveStator += LogSeries.maxAbsInWindowOrSample(s, wMinUs, wMaxUs, tsUs, 0.0);
      }

      double driveSupply = 0.0;
      if (nonEmptyDriveSupplies > 0) {
        for (List<DoubleSample> s : driveSupplies) {
          driveSupply += LogSeries.maxAbsInWindowOrSample(s, wMinUs, wMaxUs, tsUs, 0.0);
        }
        if (nonEmptyDriveSupplies < 4) {
          driveSupply = driveSupply * (4.0 / nonEmptyDriveSupplies);
        }
      } else if (!driveTotalSupply.isEmpty()) {
        driveSupply = LogSeries.maxAbsInWindowOrSample(driveTotalSupply, wMinUs, wMaxUs, tsUs, 0.0);
      }
      double mechSupply = 0.0;
      for (List<DoubleSample> s : mechSupplies) {
        mechSupply += LogSeries.maxAbsInWindowOrSample(s, wMinUs, wMaxUs, tsUs, 0.0);
      }
      double directSupply =
          !directTotalSupply.isEmpty()
              ? LogSeries.maxAbsInWindowOrSample(directTotalSupply, wMinUs, wMaxUs, tsUs, 0.0)
              : 0.0;
      double sumSupply = Math.max(directSupply, driveSupply + mechSupply);

      double sumWheelSpeedMps = 0.0;
      int velCount = 0;
      for (int cIdx = 0; cIdx < driveVelocities.size(); cIdx++) {
        List<DoubleSample> s = driveVelocities.get(cIdx);
        if (!s.isEmpty()) {
          sumWheelSpeedMps +=
              Math.abs(LogSeries.sampleDoubleAt(s, tsUs, 0.0)) * velConversionFactors.get(cIdx);
          velCount++;
        }
      }
      double chassisSpeedMps;
      if (velCount > 0) {
        chassisSpeedMps = sumWheelSpeedMps / velCount;
      } else if (!chassisVx.isEmpty() || !chassisVy.isEmpty()) {
        chassisSpeedMps =
            Math.hypot(
                LogSeries.sampleDoubleAt(chassisVx, tsUs, 0.0),
                LogSeries.sampleDoubleAt(chassisVy, tsUs, 0.0));
      } else {
        chassisSpeedMps = 0.0;
      }

      double sLeftRps = LogSeries.maxAbsInWindowOrSample(shooterLeftVel, wMinUs, wMaxUs, tsUs, 0.0);
      double fStator = LogSeries.maxAbsInWindowOrSample(feederStator, wMinUs, wMaxUs, tsUs, 0.0);
      points.add(
          new TimelinePoint(
              tSec,
              enabled,
              mode,
              vBatt,
              sumDriveStator,
              sumSupply,
              chassisSpeedMps,
              sLeftRps,
              fStator));
    }
    return points;
  }

  static List<MechanismMetrics> analyzeMechanisms(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog mechLog,
      long minTsUs,
      long maxTsUs) {
    List<MechanismMetrics> list = new ArrayList<>();
    for (RobotProfile.MechMotorSpec spec : profile.mechanisms()) {
      List<DoubleSample> stator =
          LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, spec.statorTopic());
      List<DoubleSample> supply =
          LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, spec.supplyTopic());
      List<DoubleSample> vel =
          LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, spec.velocityTopic());
      List<DoubleSample> pos =
          LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, spec.positionTopic());
      List<DoubleSample> resets =
          LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, spec.resetTopic());

      double meanStator = LogSeries.meanAbsActive(stator, 1.5, minTsUs, maxTsUs);
      double peakStator = LogSeries.maxAbs(stator, minTsUs, maxTsUs);
      double peakSupply = LogSeries.maxAbs(supply, minTsUs, maxTsUs);
      double peakVel = LogSeries.maxAbs(vel, minTsUs, maxTsUs);
      double minPos = LogSeries.minVal(pos, minTsUs, maxTsUs);
      double maxPos = LogSeries.maxVal(pos, minTsUs, maxTsUs);
      int resetDelta = 0;
      if (resets.size() >= 2) {
        resetDelta =
            Math.max(
                0, (int) Math.round(resets.get(resets.size() - 1).value() - resets.get(0).value()));
      }
      String status = (resetDelta > 0 || peakStator > 95.0) ? "WARN" : "PASS";
      list.add(
          new MechanismMetrics(
              spec.name(),
              spec.motorId(),
              spec.role(),
              meanStator,
              peakStator,
              peakSupply,
              peakVel,
              minPos,
              maxPos,
              resetDelta,
              status));
    }
    return list;
  }

  static List<ShotEvent> detectShots(
      List<TimelinePoint> timeline,
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog mechLog,
      long t0Us,
      String videoUrl,
      double videoOffsetSec,
      long firstEnableUs) {
    List<ShotEvent> shots = new ArrayList<>();
    RobotProfile.MechMotorSpec shooterLeader = findShooterLeader(profile);
    RobotProfile.MechMotorSpec shooterFollower = findShooterFollower(profile, shooterLeader);
    RobotProfile.MechMotorSpec hoodOrPosSpec = findHoodOrPositionMechanism(profile);

    List<DoubleSample> shooterRightVel =
        shooterFollower != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, shooterFollower.velocityTopic())
            : Collections.emptyList();
    List<DoubleSample> hoodPos =
        hoodOrPosSpec != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, hoodOrPosSpec.positionTopic())
            : Collections.emptyList();

    boolean inShot = false;
    double shotStartSec = 0.0;
    double peakLeftRps = 0.0;
    double peakRightRps = 0.0;
    double shotHoodRot = 0.0;
    double peakFeederAmps = 0.0;
    double minVoltDuringShot = Double.POSITIVE_INFINITY;
    double enableOffsetSec = firstEnableUs > t0Us ? (firstEnableUs - t0Us) / 1_000_000.0 : 0.0;

    for (TimelinePoint pt : timeline) {
      boolean activeFeed =
          pt.enabled() && pt.shooterLeftRps() > 15.0 && pt.feederStatorAmps() > 6.5;
      if (activeFeed) {
        long tsUs = t0Us + Math.round(pt.timeSec() * 1_000_000.0);
        double sRight =
            !shooterRightVel.isEmpty()
                ? Math.abs(LogSeries.sampleDoubleAt(shooterRightVel, tsUs, pt.shooterLeftRps()))
                : pt.shooterLeftRps();
        double hPos = LogSeries.sampleDoubleAt(hoodPos, tsUs, 0.0);
        if (!inShot) {
          inShot = true;
          shotStartSec = pt.timeSec();
          peakLeftRps = pt.shooterLeftRps();
          peakRightRps = sRight;
          shotHoodRot = hPos;
          peakFeederAmps = pt.feederStatorAmps();
          minVoltDuringShot =
              Double.isFinite(pt.batteryVoltage()) ? pt.batteryVoltage() : Double.POSITIVE_INFINITY;
        } else {
          peakLeftRps = Math.max(peakLeftRps, pt.shooterLeftRps());
          peakRightRps = Math.max(peakRightRps, sRight);
          peakFeederAmps = Math.max(peakFeederAmps, pt.feederStatorAmps());
          if (Double.isFinite(pt.batteryVoltage())) {
            minVoltDuringShot = Math.min(minVoltDuringShot, pt.batteryVoltage());
          }
        }
      } else if (inShot) {
        shots.add(
            buildShotEvent(
                shots.size() + 1,
                shotStartSec,
                Math.max(0.2, pt.timeSec() - shotStartSec),
                peakLeftRps,
                peakRightRps,
                shotHoodRot,
                peakFeederAmps,
                minVoltDuringShot,
                videoUrl,
                videoOffsetSec,
                enableOffsetSec));
        inShot = false;
      }
    }
    if (inShot && !timeline.isEmpty()) {
      TimelinePoint lastPt = timeline.get(timeline.size() - 1);
      shots.add(
          buildShotEvent(
              shots.size() + 1,
              shotStartSec,
              Math.max(0.2, lastPt.timeSec() - shotStartSec),
              peakLeftRps,
              peakRightRps,
              shotHoodRot,
              peakFeederAmps,
              minVoltDuringShot,
              videoUrl,
              videoOffsetSec,
              enableOffsetSec));
    }
    return shots;
  }

  private static ShotEvent buildShotEvent(
      int shotNum,
      double shotStartSec,
      double dur,
      double peakLeftRps,
      double peakRightRps,
      double shotHoodRot,
      double peakFeederAmps,
      double minVoltDuringShot,
      String videoUrl,
      double videoOffsetSec,
      double enableOffsetSec) {
    double asym = Math.abs(peakLeftRps - peakRightRps);
    double reportedMinV = Double.isFinite(minVoltDuringShot) ? minVoltDuringShot : Double.NaN;
    String status =
        ((Double.isFinite(reportedMinV) && reportedMinV < 7.5) || asym > 6.0)
            ? "VOLTAGE SAG / ASYM"
            : "NOMINAL";
    String vLink =
        RunAnalyzer.buildVideoJumpLink(videoUrl, videoOffsetSec, shotStartSec - enableOffsetSec);
    return new ShotEvent(
        shotNum,
        shotStartSec,
        dur,
        peakLeftRps,
        peakRightRps,
        asym,
        shotHoodRot,
        peakFeederAmps,
        reportedMinV,
        vLink,
        status);
  }

  private static List<List<DoubleSample>> collectVoltageSources(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog rioLog,
      ParsedLog driveLog,
      ParsedLog mechLog) {
    List<List<DoubleSample>> sources = new ArrayList<>();
    addIfNonEmpty(
        sources,
        LogSeries.findDoubleSeries(
            allLogs,
            rioLog,
            List.of(
                "/SystemStats/BatteryVoltage",
                "SystemStats/BatteryVoltage",
                "/AdvantageKit/SystemStats/BatteryVoltage",
                "RobotController/BatteryVoltage",
                "/RobotController/BatteryVoltage",
                "DS:batteryVoltage")));
    addIfNonEmpty(
        sources,
        LogSeries.findDoubleSeries(
            allLogs,
            rioLog,
            List.of(
                "/PowerDistribution/Voltage",
                "PowerDistribution/Voltage",
                "/AdvantageKit/PowerDistribution/Voltage",
                "PDH/Voltage",
                "PDP/Voltage")));
    addIfNonEmpty(
        sources,
        LogSeries.findDoubleSeries(
            allLogs,
            rioLog,
            List.of(
                "/Battery/VoltageVolts",
                "Battery/VoltageVolts",
                "/AdvantageKit/Battery/VoltageVolts")));
    addIfNonEmpty(
        sources,
        LogSeries.findDoubleSeries(
            allLogs,
            driveLog,
            List.of(
                "/Drive/Gyro/SupplyVoltageV",
                "Drive/Gyro/SupplyVoltageV",
                "/AdvantageKit/Drive/Gyro/SupplyVoltageV")));
    if (profile.pigeonId() > 0) {
      addIfNonEmpty(
          sources,
          LogSeries.findDoubleSeries(
              allLogs,
              driveLog,
              List.of(
                  "Phoenix6/Pigeon2-" + profile.pigeonId() + "/SupplyVoltage",
                  "/Phoenix6/Pigeon2-" + profile.pigeonId() + "/SupplyVoltage")));
    }
    for (RobotProfile.CornerConfig c : profile.corners().values()) {
      if (c.driveMotorId() > 0) {
        addIfNonEmpty(
            sources,
            LogSeries.findDoubleSeries(
                allLogs,
                driveLog,
                List.of(
                    "Phoenix6/TalonFX-" + c.driveMotorId() + "/SupplyVoltage",
                    "/Phoenix6/TalonFX-" + c.driveMotorId() + "/SupplyVoltage")));
      }
      if (c.steerMotorId() > 0) {
        addIfNonEmpty(
            sources,
            LogSeries.findDoubleSeries(
                allLogs,
                driveLog,
                List.of(
                    "Phoenix6/TalonFX-" + c.steerMotorId() + "/SupplyVoltage",
                    "/Phoenix6/TalonFX-" + c.steerMotorId() + "/SupplyVoltage")));
      }
    }
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      if (m.motorId() > 0) {
        addIfNonEmpty(
            sources,
            LogSeries.findDoubleSeries(
                allLogs,
                mechLog,
                List.of(
                    "Phoenix6/TalonFX-" + m.motorId() + "/SupplyVoltage",
                    "/Phoenix6/TalonFX-" + m.motorId() + "/SupplyVoltage")));
      }
    }
    if (sources.isEmpty()) {
      for (ParsedLog log : allLogs) {
        for (Map.Entry<String, List<DoubleSample>> e : log.allDoubleSeries().entrySet()) {
          String k = e.getKey().toLowerCase(Locale.ROOT);
          boolean isRailOrCommand =
              k.contains("3v3")
                  || k.contains("5v")
                  || k.contains("6v")
                  || k.contains("brownoutvoltage")
                  || k.contains("appliedvoltage")
                  || k.contains("motorvoltage")
                  || k.contains("commanded");
          if (!isRailOrCommand
              && (k.endsWith("batteryvoltage")
                  || k.endsWith("supplyvoltage")
                  || k.endsWith("supplyvoltagev")
                  || k.endsWith("busvoltage")
                  || k.endsWith("voltagevolts")
                  || k.endsWith("powerdistribution/voltage"))
              && !e.getValue().isEmpty()) {
            sources.add(e.getValue());
          }
        }
      }
    }
    return sources;
  }

  private static RobotProfile.MechMotorSpec findShooterLeader(RobotProfile profile) {
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      if (m.isShooter()
          && (m.role().toLowerCase(Locale.ROOT).contains("leader")
              || m.name().toLowerCase(Locale.ROOT).contains("left"))) {
        return m;
      }
    }
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      if (m.isShooter()) {
        return m;
      }
    }
    return null;
  }

  private static RobotProfile.MechMotorSpec findShooterFollower(
      RobotProfile profile, RobotProfile.MechMotorSpec leader) {
    if (leader == null) {
      return null;
    }
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      if (m.isShooter() && m != leader) {
        return m;
      }
    }
    return null;
  }

  private static RobotProfile.MechMotorSpec findFeederMechanism(
      RobotProfile profile, RobotProfile.MechMotorSpec shooterLeader) {
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      String r = (m.name() + " " + m.role()).toLowerCase(Locale.ROOT);
      if (r.contains("feed") || r.contains("kicker") || r.contains("transfer")) {
        return m;
      }
    }
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      String r = (m.name() + " " + m.role()).toLowerCase(Locale.ROOT);
      if (r.contains("index") || r.contains("intake") || r.contains("roller")) {
        return m;
      }
    }
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      if (!m.isShooter() && m != shooterLeader) {
        return m;
      }
    }
    return null;
  }

  private static RobotProfile.MechMotorSpec findHoodOrPositionMechanism(RobotProfile profile) {
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      String r = (m.name() + " " + m.role()).toLowerCase(Locale.ROOT);
      if (r.contains("hood")
          || r.contains("tilt")
          || r.contains("wrist")
          || r.contains("pivot")
          || r.contains("arm")
          || r.contains("elevator")
          || r.contains("position")) {
        return m;
      }
    }
    return null;
  }

  private static void addIfNonEmpty(List<List<DoubleSample>> target, List<DoubleSample> candidate) {
    if (candidate != null && !candidate.isEmpty()) {
      target.add(candidate);
    }
  }
}
