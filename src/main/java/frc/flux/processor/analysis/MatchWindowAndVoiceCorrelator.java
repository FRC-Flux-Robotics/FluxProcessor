package frc.flux.processor.analysis;

import frc.flux.processor.model.RunAnalysisReport.BatteryMetrics;
import frc.flux.processor.model.RunAnalysisReport.CameraSnapshotRef;
import frc.flux.processor.model.RunAnalysisReport.ElevatorCycleEvent;
import frc.flux.processor.model.RunAnalysisReport.ShotEvent;
import frc.flux.processor.model.RunAnalysisReport.TimelinePoint;
import frc.flux.processor.model.RunAnalysisReport.VoiceCorrelation;
import frc.flux.processor.model.RunAnalysisReport.VoiceUtterance;
import frc.lib.fluxfig.FluxWpiLogCodec.BooleanSample;
import frc.lib.fluxfig.FluxWpiLogCodec.LongSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pure I/O-free match-window resolver, alliance-station parser, mid-match enable-dropout detector,
 * and 6-second voice-to-sensor lookback correlator used by {@link RunAnalyzer}.
 */
final class MatchWindowAndVoiceCorrelator {

  private static final double BROWNOUT_WARN_VOLTS = BatteryAnalyzer.BROWNOUT_WARN_VOLTS;
  private static final double BROWNOUT_CRIT_VOLTS = BatteryAnalyzer.BROWNOUT_CRIT_VOLTS;
  private static final double LOOKBACK_WINDOW_SEC = 6.0;

  record MatchWindowContext(
      String alliance,
      boolean isFms,
      String matchType,
      List<BooleanSample> enableSeries,
      List<long[]> clusterIntervals,
      long t0Us,
      long windowEndUs,
      long firstEnableUs,
      double totalDurationSec,
      double enabledDurationSec) {}

  private MatchWindowAndVoiceCorrelator() {}

  static MatchWindowContext resolveMatchWindowContext(
      String runId, List<ParsedLog> allLogs, ParsedLog rioLog) {
    long globalMinUs = Long.MAX_VALUE;
    long globalMaxUs = Long.MIN_VALUE;
    for (ParsedLog log : allLogs) {
      if (log.minTimestampUs() > 0 && log.minTimestampUs() < globalMinUs) {
        globalMinUs = log.minTimestampUs();
      }
      if (log.maxTimestampUs() > globalMaxUs) {
        globalMaxUs = log.maxTimestampUs();
      }
    }
    if (globalMinUs == Long.MAX_VALUE) {
      globalMinUs = 0L;
      globalMaxUs = 0L;
    }

    boolean isFms =
        runId.toUpperCase(Locale.ROOT).contains("QUAL")
            || runId.toUpperCase(Locale.ROOT).contains("PLAYOFF")
            || runId.toUpperCase(Locale.ROOT).contains("ELIM")
            || runId.toUpperCase(Locale.ROOT).contains("NYTR");
    String matchType = isFms ? "FMS Official Match" : "Practice / Pit Session";

    List<BooleanSample> enableSeries =
        LogSeries.findBooleanSeries(
            allLogs,
            rioLog,
            List.of(
                "RobotEnable",
                "/DriverStation/Enabled",
                "DriverStation/Enabled",
                "/AdvantageKit/DriverStation/Enabled",
                "DS:enabled",
                "/DS:enabled",
                "FMSInfo/IsEnabled",
                "/FMSInfo/IsEnabled",
                "RobotState/Enabled"));

    String alliance = resolveAllianceStation(runId, allLogs, rioLog);

    List<BooleanSample> fmsSamples =
        LogSeries.findBooleanSeries(
            allLogs,
            rioLog,
            List.of(
                "DS:IsFMSAttached",
                "/DriverStation/FMSAttached",
                "DriverStation/FMSAttached",
                "/AdvantageKit/DriverStation/FMSAttached",
                "FMSInfo/IsFMSAttached"));
    for (BooleanSample b : fmsSamples) {
      if (b.value()) {
        isFms = true;
        matchType = "FMS Official Match";
        break;
      }
    }

    List<long[]> enableIntervals = new ArrayList<>();
    for (int i = 0; i < enableSeries.size(); i++) {
      BooleanSample cur = enableSeries.get(i);
      boolean prevVal = i > 0 && enableSeries.get(i - 1).value();
      if (cur.value() && !prevVal) {
        long startUs = cur.timestampUs();
        long endUs = globalMaxUs;
        for (int j = i + 1; j < enableSeries.size(); j++) {
          if (!enableSeries.get(j).value()) {
            endUs = enableSeries.get(j).timestampUs();
            break;
          }
        }
        enableIntervals.add(new long[] {startUs, Math.max(startUs, endUs)});
      }
    }

    int clusterStartIdx = 0;
    for (int i = 1; i < enableIntervals.size(); i++) {
      long gapUs = enableIntervals.get(i)[0] - enableIntervals.get(i - 1)[1];
      if (gapUs > 45_000_000L) {
        clusterStartIdx = i;
      }
    }

    double enabledDurationSec = 0.0;
    long firstEnableUs = -1L;
    long lastDisableUs = -1L;
    List<long[]> clusterIntervals = new ArrayList<>();
    for (int i = clusterStartIdx; i < enableIntervals.size(); i++) {
      long[] iv = enableIntervals.get(i);
      clusterIntervals.add(iv);
      if (firstEnableUs < 0) {
        firstEnableUs = iv[0];
      }
      lastDisableUs = iv[1];
      enabledDurationSec += Math.max(0L, iv[1] - iv[0]) / 1_000_000.0;
    }

    long t0Us =
        (firstEnableUs > 0 && (firstEnableUs - globalMinUs) > 5_000_000L)
            ? (firstEnableUs - 2_000_000L)
            : globalMinUs;
    long windowEndUs =
        (lastDisableUs > t0Us && (globalMaxUs - lastDisableUs) > 10_000_000L)
            ? (lastDisableUs + 5_000_000L)
            : globalMaxUs;
    double totalDurationSec = Math.max(0.0, (windowEndUs - t0Us) / 1_000_000.0);

    return new MatchWindowContext(
        alliance,
        isFms,
        matchType,
        enableSeries,
        List.copyOf(clusterIntervals),
        t0Us,
        windowEndUs,
        firstEnableUs,
        totalDurationSec,
        enabledDurationSec);
  }

  /**
   * Resolves alliance station safely, ignoring empty {@code ""} samples (such as shutdown frames)
   * and falling back cleanly to integer station codes and runId hints.
   */
  static String resolveAllianceStation(String runId, List<ParsedLog> allLogs, ParsedLog rioLog) {
    List<StringSample> alliances =
        LogSeries.findStringSeries(
            allLogs,
            rioLog,
            List.of(
                "AllianceStation",
                "/DriverStation/AllianceStation",
                "DriverStation/AllianceStation",
                "/AdvantageKit/DriverStation/AllianceStation",
                "FMSInfo/AllianceStation"));
    for (int i = alliances.size() - 1; i >= 0; i--) {
      String raw = alliances.get(i).value();
      if (raw != null && !raw.isBlank() && !"Unknown".equalsIgnoreCase(raw.trim())) {
        return raw.trim();
      }
    }

    List<LongSample> allianceIds =
        LogSeries.findIntSeries(
            allLogs,
            rioLog,
            List.of(
                "/DriverStation/AllianceStation",
                "DriverStation/AllianceStation",
                "/AdvantageKit/DriverStation/AllianceStation"));
    for (int i = allianceIds.size() - 1; i >= 0; i--) {
      int code = (int) allianceIds.get(i).value();
      if (code >= 1 && code <= 3) {
        return "Red " + code;
      }
      if (code >= 4 && code <= 6) {
        return "Blue " + (code - 3);
      }
    }

    if (runId.contains("Blue1") || runId.contains("Q34")) {
      return "Blue 1";
    }
    if (runId.contains("Blue2") || runId.contains("Q41")) {
      return "Blue 2";
    }
    if (runId.contains("Blue3") || runId.contains("Q53")) {
      return "Blue 3";
    }
    if (runId.contains("Red1")) {
      return "Red 1";
    }
    if (runId.contains("Red2")) {
      return "Red 2";
    }
    if (runId.contains("Red3")) {
      return "Red 3";
    }
    return "Unknown";
  }

  static int countEnableDropouts(
      MatchWindowContext win,
      List<TimelinePoint> timeline,
      List<ParsedLog> allLogs,
      ParsedLog rioLog) {
    List<long[]> intervals = win.clusterIntervals();
    if (intervals.size() <= 1) {
      return 0;
    }
    if (win.isFms()) {
      return Math.max(0, intervals.size() - 2);
    }

    List<BooleanSample> brownoutFlags =
        LogSeries.findBooleanSeries(
            allLogs,
            rioLog,
            List.of(
                "/SystemStats/BrownedOut",
                "SystemStats/BrownedOut",
                "/AdvantageKit/SystemStats/BrownedOut"));

    int dropouts = 0;
    for (int i = 1; i < intervals.size(); i++) {
      long disableUs = intervals.get(i - 1)[1];
      long reEnableUs = intervals.get(i)[0];
      double gapSec = (reEnableUs - disableUs) / 1_000_000.0;
      if (gapSec <= 0.0 || gapSec > 5.0) {
        continue;
      }
      boolean brownedOut = false;
      for (BooleanSample bs : brownoutFlags) {
        if (bs.value() && Math.abs(bs.timestampUs() - disableUs) <= 2_000_000L) {
          brownedOut = true;
          break;
        }
      }
      if (!brownedOut) {
        double disableSec = (disableUs - win.t0Us()) / 1_000_000.0;
        for (TimelinePoint pt : timeline) {
          if (Math.abs(pt.timeSec() - disableSec) <= 2.0
              && Double.isFinite(pt.batteryVoltage())
              && pt.batteryVoltage() < BROWNOUT_WARN_VOLTS) {
            brownedOut = true;
            break;
          }
        }
      }
      if (brownedOut) {
        dropouts++;
      }
    }
    return dropouts;
  }

  /**
   * Correlates recorded voice utterances against a 6-second telemetry lookback window. Never
   * fabricates synthetic {@code AUTO-TELEMETRY} voice notes when no utterances were recorded.
   */
  static List<VoiceCorrelation> correlateVoiceNotes(
      List<VoiceUtterance> utterances,
      List<TimelinePoint> timeline,
      List<ShotEvent> shots,
      List<ElevatorCycleEvent> elevatorCycles,
      List<CameraSnapshotRef> snapshots,
      BatteryMetrics battery,
      String videoUrl,
      double videoOffsetSec,
      long firstEnableUs,
      long t0Us) {
    if (utterances == null || utterances.isEmpty()) {
      return List.of();
    }
    List<VoiceCorrelation> results = new ArrayList<>(utterances.size());
    double enableOffsetSec = firstEnableUs > t0Us ? (firstEnableUs - t0Us) / 1_000_000.0 : 0.0;

    for (VoiceUtterance u : utterances) {
      double tSpoken = u.timeSec();
      double tStart = Math.max(0.0, tSpoken - LOOKBACK_WINDOW_SEC);

      double windowMinV = Double.POSITIVE_INFINITY;
      double windowMinVTime = tStart;
      double windowPeakStator = 0.0;
      for (TimelinePoint pt : timeline) {
        if (pt.timeSec() >= tStart && pt.timeSec() <= tSpoken) {
          if (Double.isFinite(pt.batteryVoltage()) && pt.batteryVoltage() < windowMinV) {
            windowMinV = pt.batteryVoltage();
            windowMinVTime = pt.timeSec();
          }
          if (pt.totalDriveStatorAmps() > windowPeakStator) {
            windowPeakStator = pt.totalDriveStatorAmps();
          }
        }
      }

      ShotEvent matchedShot = null;
      for (ShotEvent s : shots) {
        if (s.timestampSec() >= tStart - 1.0 && s.timestampSec() <= tSpoken + 0.5) {
          matchedShot = s;
        }
      }
      ElevatorCycleEvent matchedElev = null;
      for (ElevatorCycleEvent ec : elevatorCycles) {
        if (ec.startTimeSec() >= tStart - 1.0 && ec.startTimeSec() <= tSpoken + 0.5) {
          matchedElev = ec;
        }
      }
      CameraSnapshotRef matchedSnap = null;
      for (CameraSnapshotRef snap : snapshots) {
        if (snap.timestampSec() >= tStart - 1.0 && snap.timestampSec() <= tSpoken + 1.0) {
          matchedSnap = snap;
        }
      }

      String eventSummary;
      String diagnosis;
      String severity = "INFO";
      if (matchedShot != null) {
        eventSummary =
            String.format(
                Locale.US,
                "Shot #%d @ %.1fs (%.1fs before voice)",
                matchedShot.shotNumber(),
                matchedShot.timestampSec(),
                Math.max(0.0, tSpoken - matchedShot.timestampSec()));
        String shotBattStr =
            Double.isFinite(matchedShot.minBatteryVoltageDuringShot())
                ? String.format(Locale.US, "%.2f V", matchedShot.minBatteryVoltageDuringShot())
                : "N/A";
        diagnosis =
            String.format(
                Locale.US,
                "Shooter L/R = %.1f / %.1f RPS (Δ=%.1f RPS), Hood = %.2f rot, Battery = %s during"
                    + " feed (Feeder peak %.1f A).",
                matchedShot.shooterLeftRps(),
                matchedShot.shooterRightRps(),
                matchedShot.shooterAsymmetryRps(),
                matchedShot.hoodPositionRot(),
                shotBattStr,
                matchedShot.feederPeakStatorAmps());
        if (!"NOMINAL".equals(matchedShot.status())) {
          severity = "WARN";
        }
      } else if (matchedElev != null) {
        eventSummary =
            String.format(
                Locale.US,
                "Elevator Cycle #%d (%s) @ %.1fs",
                matchedElev.cycleNumber(),
                matchedElev.targetLevel(),
                matchedElev.startTimeSec());
        String elevBattStr =
            Double.isFinite(matchedElev.minBatteryVoltage())
                ? String.format(Locale.US, "%.2f V", matchedElev.minBatteryVoltage())
                : "N/A";
        diagnosis =
            String.format(
                Locale.US,
                "Peak Elevator = %.1f rot, Arm = %.2f rot, Peak Stator = %.1f A, Min Battery = %s"
                    + " (Keep-out Interlock: %s).",
                matchedElev.peakElevatorPosRot(),
                matchedElev.peakArmPosRot(),
                matchedElev.peakStatorAmps(),
                elevBattStr,
                matchedElev.keepOutInterlockTriggered() ? "TRIGGERED" : "CLEAR");
        if (!"NOMINAL".equals(matchedElev.status())) {
          severity = "WARN";
        }
      } else if (Double.isFinite(windowMinV) && windowMinV < 7.5) {
        eventSummary =
            String.format(
                Locale.US,
                "Voltage Sag to %.2f V @ %.1fs (%.1fs before voice)",
                windowMinV,
                windowMinVTime,
                Math.max(0.0, tSpoken - windowMinVTime));
        diagnosis =
            String.format(
                Locale.US,
                "Total drive stator current spiked to %.0f A, pulling battery (%s) to %.2f V (below"
                    + " %.1f V brownout threshold).",
                windowPeakStator,
                battery.batteryName(),
                windowMinV,
                BROWNOUT_WARN_VOLTS);
        severity = windowMinV < BROWNOUT_CRIT_VOLTS ? "CRITICAL" : "WARN";
      } else {
        eventSummary =
            String.format(Locale.US, "Lookback Window [%.1fs .. %.1fs]", tStart, tSpoken);
        double shownVolt = Double.isFinite(windowMinV) ? windowMinV : battery.restingVoltage();
        String voltStr =
            Double.isFinite(shownVolt) ? String.format(Locale.US, "%.2f V", shownVolt) : "N/A";
        diagnosis =
            String.format(
                Locale.US,
                "Min voltage in 6s window = %s, Peak drive stator = %.0f A.",
                voltStr,
                windowPeakStator);
      }

      if (matchedSnap != null) {
        diagnosis =
            diagnosis
                + " [Snapshot: "
                + matchedSnap.relativePath()
                + " ("
                + matchedSnap.triggerReason()
                + ")]";
      }

      String vLink =
          RunAnalyzer.buildVideoJumpLink(videoUrl, videoOffsetSec, tStart - enableOffsetSec);
      results.add(
          new VoiceCorrelation(
              u.role(), tSpoken, u.text(), tStart, eventSummary, diagnosis, vLink, severity));
    }
    return results;
  }
}
