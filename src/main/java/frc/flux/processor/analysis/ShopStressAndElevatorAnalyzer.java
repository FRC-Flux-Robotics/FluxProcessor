package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport.CornerMetrics;
import frc.flux.processor.model.RunAnalysisReport.ElevatorCycleEvent;
import frc.flux.processor.model.RunAnalysisReport.ShopStressGateMetrics;
import frc.flux.processor.model.RunAnalysisReport.TimelinePoint;
import frc.lib.fluxfig.FluxWpiLogCodec.BooleanSample;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pure I/O-free evaluator for 2027 {@code ShopStressSuiteCmd} &amp; {@code VirtualGeofence} 5m x 3m
 * arena pass gates and 2027 Elevator + Arm ({@code L1..L4}, {@code SCORING_LOW}, {@code
 * SCORING_HIGH}) scoring cycles &amp; keep-out interlocks.
 */
public final class ShopStressAndElevatorAnalyzer {

  private ShopStressAndElevatorAnalyzer() {}

  public static ShopStressGateMetrics analyzeShopStressGate(
      List<ParsedLog> allLogs, List<CornerMetrics> swerveCorners, long minTsUs, long maxTsUs) {
    List<DoubleSample> breachSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "VirtualGeofence/WallBreachCount",
                "/VirtualGeofence/WallBreachCount",
                "/AdvantageKit/RealOutputs/VirtualGeofence/WallBreachCount",
                "/RealOutputs/VirtualGeofence/WallBreachCount",
                "ShopStress/GeofenceBreachCount",
                "/ShopStress/GeofenceBreachCount"));
    List<BooleanSample> breachBoolSeries =
        LogSeries.findBooleanSeries(
            allLogs,
            null,
            List.of(
                "VirtualGeofence/Breached",
                "/VirtualGeofence/Breached",
                "/AdvantageKit/RealOutputs/VirtualGeofence/Breached",
                "/RealOutputs/VirtualGeofence/Breached",
                "VirtualGeofence/WallBreached",
                "/VirtualGeofence/WallBreached",
                "/AdvantageKit/RealOutputs/VirtualGeofence/WallBreached",
                "/RealOutputs/VirtualGeofence/WallBreached"));
    List<DoubleSample> driftCmSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "ShopStress/Figure8LoopClosureDriftCm",
                "/ShopStress/Figure8LoopClosureDriftCm",
                "/AdvantageKit/RealOutputs/ShopStress/Figure8LoopClosureDriftCm",
                "/RealOutputs/ShopStress/Figure8LoopClosureDriftCm"));
    List<DoubleSample> driftMetersSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "ShopStress/Figure8LoopClosureDriftMeters",
                "/ShopStress/Figure8LoopClosureDriftMeters",
                "/AdvantageKit/RealOutputs/ShopStress/Figure8LoopClosureDriftMeters",
                "/RealOutputs/ShopStress/Figure8LoopClosureDriftMeters"));
    List<DoubleSample> handoffCmSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "ShopStress/MaxCameraHandoffStepCm",
                "/ShopStress/MaxCameraHandoffStepCm",
                "/AdvantageKit/RealOutputs/ShopStress/MaxCameraHandoffStepCm",
                "/RealOutputs/ShopStress/MaxCameraHandoffStepCm",
                "Vision/MaxCameraHandoffStepCm",
                "/Vision/MaxCameraHandoffStepCm"));
    List<DoubleSample> handoffMetersSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "ShopStress/MaxCameraHandoffStepMeters",
                "/ShopStress/MaxCameraHandoffStepMeters",
                "Vision/MaxCameraHandoffStepMeters",
                "/Vision/MaxCameraHandoffStepMeters",
                "/AdvantageKit/RealOutputs/Vision/MaxCameraHandoffStepMeters"));
    List<DoubleSample> boxSpreadSeries =
        LogSeries.findDoubleSeries(
            allLogs,
            null,
            List.of(
                "ShopStress/BoxStepCornerSpreadPct",
                "/ShopStress/BoxStepCornerSpreadPct",
                "/AdvantageKit/RealOutputs/ShopStress/BoxStepCornerSpreadPct",
                "/RealOutputs/ShopStress/BoxStepCornerSpreadPct"));
    List<StringSample> phaseSeries =
        LogSeries.findStringSeries(
            allLogs,
            null,
            List.of(
                "ShopStress/Phase",
                "/ShopStress/Phase",
                "/AdvantageKit/RealOutputs/ShopStress/Phase",
                "/RealOutputs/ShopStress/Phase"));

    boolean present =
        !breachSeries.isEmpty()
            || !breachBoolSeries.isEmpty()
            || !driftCmSeries.isEmpty()
            || !driftMetersSeries.isEmpty()
            || !handoffCmSeries.isEmpty()
            || !handoffMetersSeries.isEmpty()
            || !boxSpreadSeries.isEmpty()
            || !phaseSeries.isEmpty();
    if (!present) {
      return null;
    }

    double breachCountVal = LogSeries.maxAbsOrNaN(breachSeries, minTsUs, maxTsUs);
    boolean hasBreachData = Double.isFinite(breachCountVal);
    int breaches = hasBreachData ? (int) Math.round(breachCountVal) : 0;

    if (!breachBoolSeries.isEmpty()) {
      int risingEdgesInWindow = 0;
      boolean prevInWindow = false;
      boolean anyBoolInWindow = false;
      for (BooleanSample cur : breachBoolSeries) {
        if (cur.timestampUs() < minTsUs || cur.timestampUs() > maxTsUs) {
          continue;
        }
        anyBoolInWindow = true;
        if (cur.value() && !prevInWindow) {
          risingEdgesInWindow++;
        }
        prevInWindow = cur.value();
      }
      if (anyBoolInWindow) {
        hasBreachData = true;
        breaches = Math.max(breaches, risingEdgesInWindow);
      }
    }

    double driftCm = LogSeries.maxAbsOrNaN(driftCmSeries, minTsUs, maxTsUs);
    if (!Double.isFinite(driftCm)) {
      double driftMeters = LogSeries.maxAbsOrNaN(driftMetersSeries, minTsUs, maxTsUs);
      if (Double.isFinite(driftMeters)) {
        driftCm = driftMeters * 100.0;
      }
    }

    double handoffCm = LogSeries.maxAbsOrNaN(handoffCmSeries, minTsUs, maxTsUs);
    if (!Double.isFinite(handoffCm)) {
      double handoffMeters = LogSeries.maxAbsOrNaN(handoffMetersSeries, minTsUs, maxTsUs);
      if (Double.isFinite(handoffMeters)) {
        handoffCm = handoffMeters * 100.0;
      }
    }

    double cornerSpreadPct = LogSeries.maxAbsOrNaN(boxSpreadSeries, minTsUs, maxTsUs);
    if (!Double.isFinite(cornerSpreadPct)
        && swerveCorners != null
        && !swerveCorners.isEmpty()
        && swerveCorners.stream().allMatch(CornerMetrics::asymmetryEvaluated)) {
      double spread = 0.0;
      for (CornerMetrics c : swerveCorners) {
        spread = Math.max(spread, Math.abs(c.driveAsymmetryPct()));
      }
      cornerSpreadPct = spread;
    }

    List<String> checks = new ArrayList<>();
    boolean anyFail = false;
    boolean anyWarn = false;
    boolean anyMissing = false;

    if (!hasBreachData) {
      anyMissing = true;
      checks.add("[NO DATA] VirtualGeofence Wall Breaches: NO DATA (not logged in window).");
    } else if (breaches > 0) {
      anyFail = true;
      checks.add(
          String.format(
              Locale.US,
              "[FAIL] VirtualGeofence Wall Breaches: %d breach(es) detected (gate requires 0).",
              breaches));
    } else {
      checks.add("[PASS] VirtualGeofence Wall Breaches: 0 breaches inside 5m x 3m boundary.");
    }

    if (!Double.isFinite(driftCm)) {
      anyMissing = true;
      checks.add("[NO DATA] Figure-8 Loop Closure Drift: NO DATA (not logged in window).");
    } else if (driftCm > 8.0) {
      anyFail = true;
      checks.add(
          String.format(
              Locale.US,
              "[FAIL] Figure-8 Loop Closure Drift: %.2f cm (gate requires <= 4.0 cm).",
              driftCm));
    } else if (driftCm > 4.0) {
      anyWarn = true;
      checks.add(
          String.format(
              Locale.US,
              "[WARN] Figure-8 Loop Closure Drift: %.2f cm (target <= 4.0 cm).",
              driftCm));
    } else {
      checks.add(
          String.format(
              Locale.US, "[PASS] Figure-8 Loop Closure Drift: %.2f cm (<= 4.0 cm).", driftCm));
    }

    if (!Double.isFinite(handoffCm)) {
      anyMissing = true;
      checks.add("[NO DATA] Camera Handoff Pose Step: NO DATA (not logged in window).");
    } else if (handoffCm > 6.0) {
      anyFail = true;
      checks.add(
          String.format(
              Locale.US,
              "[FAIL] Camera Handoff Pose Step: %.2f cm (gate requires <= 3.0 cm — re-run camera"
                  + " calibration).",
              handoffCm));
    } else if (handoffCm > 3.0) {
      anyWarn = true;
      checks.add(
          String.format(
              Locale.US,
              "[WARN] Camera Handoff Pose Step: %.2f cm (target <= 3.0 cm).",
              handoffCm));
    } else {
      checks.add(
          String.format(
              Locale.US, "[PASS] Camera Handoff Pose Step: %.2f cm (<= 3.0 cm).", handoffCm));
    }

    if (!Double.isFinite(cornerSpreadPct)) {
      anyMissing = true;
      checks.add("[NO DATA] Box-Step 4-Corner Current Spread: NO DATA (not logged in window).");
    } else if (cornerSpreadPct > 22.0) {
      anyFail = true;
      checks.add(
          String.format(
              Locale.US,
              "[FAIL] Box-Step 4-Corner Current Spread: %.1f%% (gate requires <= 12.0%%).",
              cornerSpreadPct));
    } else if (cornerSpreadPct > 12.0) {
      anyWarn = true;
      checks.add(
          String.format(
              Locale.US,
              "[WARN] Box-Step 4-Corner Current Spread: %.1f%% (target <= 12.0%%).",
              cornerSpreadPct));
    } else {
      checks.add(
          String.format(
              Locale.US,
              "[PASS] Box-Step 4-Corner Current Spread: %.1f%% (<= 12.0%%).",
              cornerSpreadPct));
    }

    String status = anyFail ? "FAIL" : (anyWarn ? "WARN" : (anyMissing ? "NO DATA" : "PASS"));
    return new ShopStressGateMetrics(
        true,
        hasBreachData ? breaches : -1,
        driftCm,
        handoffCm,
        cornerSpreadPct,
        status,
        List.copyOf(checks));
  }

  public static List<ElevatorCycleEvent> detectElevatorCycles(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog mechLog,
      List<TimelinePoint> timeline,
      long t0Us,
      long windowEndUs) {
    RobotProfile.MechMotorSpec elevSpec = null;
    RobotProfile.MechMotorSpec armSpec = null;
    for (RobotProfile.MechMotorSpec m : profile.mechanisms()) {
      String lower = (m.name() + " " + m.role()).toLowerCase(Locale.ROOT);
      if (elevSpec == null && (lower.contains("elevator") || lower.contains("lift"))) {
        elevSpec = m;
      } else if (armSpec == null
          && (lower.contains("arm") || lower.contains("wrist") || lower.contains("pivot"))) {
        armSpec = m;
      }
    }

    List<DoubleSample> elevPos =
        elevSpec != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, elevSpec.positionTopic())
            : LogSeries.findDoubleSeries(
                allLogs,
                mechLog,
                List.of(
                    "/Elevator/PositionRotations",
                    "Elevator/PositionRotations",
                    "/AdvantageKit/Elevator/PositionRotations",
                    "Mechanisms/Elevator/PositionRot",
                    "/Mechanisms/Elevator/PositionRot",
                    "/AdvantageKit/RealOutputs/Mechanisms/Elevator/PositionRot",
                    "/RealOutputs/Mechanisms/Elevator/PositionRot",
                    "Elevator/PositionRot"));
    List<DoubleSample> elevStator =
        elevSpec != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, elevSpec.statorTopic())
            : LogSeries.findDoubleSeries(
                allLogs,
                mechLog,
                List.of(
                    "/Elevator/StatorCurrentAmps",
                    "Elevator/StatorCurrentAmps",
                    "/AdvantageKit/Elevator/StatorCurrentAmps",
                    "/Elevator/StatorCurrentA",
                    "/Elevator/LeaderStatorCurrentA",
                    "Mechanisms/Elevator/LeaderStatorAmps",
                    "/Mechanisms/Elevator/LeaderStatorAmps",
                    "/AdvantageKit/RealOutputs/Mechanisms/Elevator/LeaderStatorAmps",
                    "/RealOutputs/Mechanisms/Elevator/LeaderStatorAmps",
                    "Elevator/LeaderStatorAmps"));
    List<DoubleSample> armPos =
        armSpec != null
            ? LogSeries.findDoubleSeriesByTopic(allLogs, mechLog, armSpec.positionTopic())
            : LogSeries.findDoubleSeries(
                allLogs,
                mechLog,
                List.of(
                    "/Arm/PositionRotations",
                    "Arm/PositionRotations",
                    "/AdvantageKit/Arm/PositionRotations",
                    "Mechanisms/Arm/PositionRot",
                    "/Mechanisms/Arm/PositionRot",
                    "/AdvantageKit/RealOutputs/Mechanisms/Arm/PositionRot",
                    "/RealOutputs/Mechanisms/Arm/PositionRot",
                    "Arm/PositionRot"));
    List<StringSample> stateSeries =
        LogSeries.findStringSeries(
            allLogs,
            mechLog,
            List.of(
                "Superstructure/State",
                "/Superstructure/State",
                "/AdvantageKit/RealOutputs/Superstructure/State",
                "/RealOutputs/Superstructure/State",
                "Superstructure/TargetState",
                "/Superstructure/TargetState",
                "/AdvantageKit/RealOutputs/Superstructure/TargetState"));
    List<BooleanSample> keepOutSeries =
        LogSeries.findBooleanSeries(
            allLogs,
            mechLog,
            List.of(
                "Superstructure/KeepOutInterlockActive",
                "/Superstructure/KeepOutInterlockActive",
                "/AdvantageKit/RealOutputs/Superstructure/KeepOutInterlockActive",
                "ElevatorArmKinematics/KeepOutActive",
                "/ElevatorArmKinematics/KeepOutActive",
                "/AdvantageKit/RealOutputs/ElevatorArmKinematics/KeepOutActive"));

    if (elevPos.isEmpty() && stateSeries.isEmpty()) {
      return List.of();
    }

    List<ElevatorCycleEvent> cycles = new ArrayList<>();
    boolean inCycle = false;
    double startSec = 0.0;
    String cycleLevel = "L2";
    double peakElevRot = 0.0;
    double peakArmRot = 0.0;
    double peakStator = 0.0;
    double minBattV = Double.POSITIVE_INFINITY;
    boolean keepOutTriggered = false;

    for (TimelinePoint pt : timeline) {
      long tsUs = t0Us + Math.round(pt.timeSec() * 1_000_000.0);
      if (tsUs > windowEndUs) {
        break;
      }
      double eRot = LogSeries.sampleDoubleAt(elevPos, tsUs, 0.0);
      double aRot = LogSeries.sampleDoubleAt(armPos, tsUs, 0.0);
      double eAmps = Math.abs(LogSeries.sampleDoubleAt(elevStator, tsUs, 0.0));
      String state = LogSeries.sampleStringAt(stateSeries, tsUs, "");
      String stateUpper = state.toUpperCase(Locale.ROOT);
      boolean keepOut = LogSeries.sampleBooleanAt(keepOutSeries, tsUs, false);

      boolean elevated =
          pt.enabled()
              && (eRot >= 4.0
                  || stateUpper.contains("L1")
                  || stateUpper.contains("L2")
                  || stateUpper.contains("L3")
                  || stateUpper.contains("L4")
                  || stateUpper.contains("SCORING_LOW")
                  || stateUpper.contains("SCORING_HIGH")
                  || stateUpper.contains("SCORING")
                  || stateUpper.contains("SCORE"));

      if (elevated) {
        String level = inferLevel(state, eRot);
        if (!inCycle) {
          inCycle = true;
          startSec = pt.timeSec();
          cycleLevel = level;
          peakElevRot = eRot;
          peakArmRot = aRot;
          peakStator = eAmps;
          minBattV =
              Double.isFinite(pt.batteryVoltage()) ? pt.batteryVoltage() : Double.POSITIVE_INFINITY;
          keepOutTriggered = keepOut;
        } else {
          if (eRot > peakElevRot || isExplicitScoringState(stateUpper)) {
            peakElevRot = Math.max(peakElevRot, eRot);
            cycleLevel = inferLevel(state, peakElevRot);
          }
          if (Math.abs(aRot) > Math.abs(peakArmRot)) {
            peakArmRot = aRot;
          }
          peakStator = Math.max(peakStator, eAmps);
          if (Double.isFinite(pt.batteryVoltage())) {
            minBattV = Math.min(minBattV, pt.batteryVoltage());
          }
          keepOutTriggered = keepOutTriggered || keepOut;
        }
      } else if (inCycle) {
        double dur = Math.max(0.2, pt.timeSec() - startSec);
        int num = cycles.size() + 1;
        double reportedBattV = Double.isFinite(minBattV) ? minBattV : Double.NaN;
        String status =
            ((Double.isFinite(reportedBattV) && reportedBattV < 7.5) || peakStator > 65.0)
                ? "HIGH LOAD / SAG"
                : "NOMINAL";
        cycles.add(
            new ElevatorCycleEvent(
                num,
                cycleLevel,
                startSec,
                dur,
                peakElevRot,
                peakArmRot,
                peakStator,
                reportedBattV,
                keepOutTriggered,
                status));
        inCycle = false;
      }
    }

    if (inCycle && !timeline.isEmpty()) {
      double endSec = timeline.get(timeline.size() - 1).timeSec();
      double dur = Math.max(0.2, endSec - startSec);
      int num = cycles.size() + 1;
      double reportedBattV = Double.isFinite(minBattV) ? minBattV : Double.NaN;
      String status =
          ((Double.isFinite(reportedBattV) && reportedBattV < 7.5) || peakStator > 65.0)
              ? "HIGH LOAD / SAG"
              : "NOMINAL";
      cycles.add(
          new ElevatorCycleEvent(
              num,
              cycleLevel,
              startSec,
              dur,
              peakElevRot,
              peakArmRot,
              peakStator,
              reportedBattV,
              keepOutTriggered,
              status));
    }

    return List.copyOf(cycles);
  }

  private static boolean isExplicitScoringState(String stateUpper) {
    return stateUpper.contains("SCORING_HIGH")
        || stateUpper.contains("SCORING_LOW")
        || stateUpper.contains("L1")
        || stateUpper.contains("L2")
        || stateUpper.contains("L3")
        || stateUpper.contains("L4");
  }

  private static String inferLevel(String state, double elevRot) {
    if (state != null) {
      String u = state.toUpperCase(Locale.ROOT);
      if (u.contains("L4")) {
        return "L4";
      }
      if (u.contains("L3")) {
        return "L3";
      }
      if (u.contains("L2")) {
        return "L2";
      }
      if (u.contains("L1")) {
        return "L1";
      }
      if (u.contains("SCORING_HIGH")) {
        return "SCORING_HIGH";
      }
      if (u.contains("SCORING_LOW")) {
        return "SCORING_LOW";
      }
    }
    if (elevRot >= 38.0) {
      return "L4";
    }
    if (elevRot >= 24.0) {
      return "L3";
    }
    if (elevRot >= 12.0) {
      return "L2";
    }
    return "L1";
  }
}
