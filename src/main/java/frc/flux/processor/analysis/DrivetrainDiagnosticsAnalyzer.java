package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport.CornerSlipMetrics;
import frc.flux.processor.model.RunAnalysisReport.DrivetrainDiagnostics;
import frc.flux.processor.model.RunAnalysisReport.SysIdRoutineSummary;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Analyzes swerve wheel-slip speed tracking ({@code Drive/Setpoints} vs {@code
 * Drive/MeasuredStates} paired with drive stator current), {@code SysId} &amp; {@code
 * WheelRadiusCharacterization} sweeps, and CAN bus utilization ({@code Drive/CanBusUtilizationPct}
 * / {@code Drive/RioCanUtilizationPct}).
 */
public final class DrivetrainDiagnosticsAnalyzer {

  public static final double MIN_MOVING_SETPOINT_MPS = 0.30;
  public static final double HIGH_SLIP_ERROR_MPS = 0.40;
  public static final double HIGH_SLIP_STATOR_AMPS = 35.0;
  public static final double CAN_WARN_UTILIZATION_PCT = 60.0;
  private static final long SAMPLE_MATCH_TOLERANCE_US = 50_000L;
  private static final String[] CORNER_NAMES = {"FL", "FR", "BL", "BR"};
  private static final String[] SYSID_ROUTINES = {"Translation", "Steer", "Rotation"};

  private DrivetrainDiagnosticsAnalyzer() {}

  public static DrivetrainDiagnostics analyze(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog driveLog,
      long minTsUs,
      long maxTsUs) {
    List<CornerSlipMetrics> cornerSlipList = new ArrayList<>(4);
    int totalSlipSamples = 0;
    double totalSumSqErr = 0.0;
    double overallPeakErr = 0.0;
    int totalHighSlipEvents = 0;

    for (int idx = 0; idx < CORNER_NAMES.length; idx++) {
      String cornerName = CORNER_NAMES[idx];
      List<DoubleSample> setpoints =
          findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/Setpoints[" + idx + "].speed");
      List<DoubleSample> measured =
          findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/MeasuredStates[" + idx + "].speed");
      List<DoubleSample> stator = findCornerDriveStator(profile, allLogs, driveLog, cornerName, idx);

      int samples = 0;
      double sumSq = 0.0;
      double peakErr = 0.0;
      int highSlip = 0;

      if (!setpoints.isEmpty() && !measured.isEmpty()) {
        for (DoubleSample sp : setpoints) {
          long ts = sp.timestampUs();
          if (ts < minTsUs || ts > maxTsUs || !Double.isFinite(sp.value())) {
            continue;
          }
          if (Math.abs(sp.value()) < MIN_MOVING_SETPOINT_MPS) {
            continue;
          }
          double measVal = sampleNear(measured, ts, SAMPLE_MATCH_TOLERANCE_US);
          if (!Double.isFinite(measVal)) {
            continue;
          }
          double err = Math.abs(measVal - sp.value());
          sumSq += err * err;
          if (err > peakErr) {
            peakErr = err;
          }
          samples++;
          double statorVal = sampleNear(stator, ts, SAMPLE_MATCH_TOLERANCE_US);
          if (Double.isFinite(statorVal)
              && Math.abs(statorVal) >= HIGH_SLIP_STATOR_AMPS
              && err > HIGH_SLIP_ERROR_MPS) {
            highSlip++;
          }
        }
      }

      if (samples > 0) {
        totalSlipSamples += samples;
        totalSumSqErr += sumSq;
        overallPeakErr = Math.max(overallPeakErr, peakErr);
        totalHighSlipEvents += highSlip;
      }
      cornerSlipList.add(
          new CornerSlipMetrics(
              cornerName,
              samples,
              samples > 0 ? Math.sqrt(sumSq / samples) : Double.NaN,
              samples > 0 ? peakErr : Double.NaN,
              highSlip));
    }

    boolean slipDataPresent = totalSlipSamples > 0;
    double overallRms =
        slipDataPresent ? Math.sqrt(totalSumSqErr / totalSlipSamples) : Double.NaN;
    double overallPeak = slipDataPresent ? overallPeakErr : Double.NaN;

    List<SysIdRoutineSummary> sysIdSummaries = analyzeSysId(allLogs, driveLog, minTsUs, maxTsUs);

    List<DoubleSample> radiusSamples =
        inWindowDoubleValues(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/WheelRadiusCharacterizationMeters"),
            minTsUs,
            maxTsUs);
    boolean wheelRadiusPresent = !radiusSamples.isEmpty();
    double radiusLatestM =
        wheelRadiusPresent ? radiusSamples.get(radiusSamples.size() - 1).value() : Double.NaN;
    double radiusMedianM = wheelRadiusPresent ? medianOfSamples(radiusSamples) : Double.NaN;

    List<DoubleSample> gyroDeltaSamples =
        inWindowDoubleValues(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/WheelRadiusGyroDeltaRad"),
            minTsUs,
            maxTsUs);
    double gyroDeltaRad =
        gyroDeltaSamples.isEmpty() ? Double.NaN : maxAbsValue(gyroDeltaSamples);

    List<DoubleSample> wheelDeltaSamples =
        inWindowDoubleValues(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/WheelRadiusAvgWheelDeltaRad"),
            minTsUs,
            maxTsUs);
    double avgWheelDeltaRad =
        wheelDeltaSamples.isEmpty() ? Double.NaN : maxAbsValue(wheelDeltaSamples);

    List<DoubleSample> canBusSamples =
        inWindowOrFull(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/CanBusUtilizationPct"),
            minTsUs,
            maxTsUs);
    List<DoubleSample> rioCanSamples =
        inWindowOrFull(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/RioCanUtilizationPct"),
            minTsUs,
            maxTsUs);
    List<DoubleSample> busOffSamples =
        inWindowOrFull(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/CanBusOffCount"),
            minTsUs,
            maxTsUs);
    List<DoubleSample> txFullSamples =
        inWindowOrFull(
            findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/CanBusTxFullCount"),
            minTsUs,
            maxTsUs);

    boolean canDataPresent =
        !canBusSamples.isEmpty()
            || !rioCanSamples.isEmpty()
            || !busOffSamples.isEmpty()
            || !txFullSamples.isEmpty();
    double canBusAvgPct = canBusSamples.isEmpty() ? Double.NaN : meanFinite(canBusSamples);
    double canBusPeakPct = canBusSamples.isEmpty() ? Double.NaN : maxFinite(canBusSamples);
    double rioCanAvgPct = rioCanSamples.isEmpty() ? Double.NaN : meanFinite(rioCanSamples);
    double rioCanPeakPct = rioCanSamples.isEmpty() ? Double.NaN : maxFinite(rioCanSamples);
    long canBusOffMax = busOffSamples.isEmpty() ? 0L : Math.round(maxFinite(busOffSamples));
    long canTxFullMax = txFullSamples.isEmpty() ? 0L : Math.round(maxFinite(txFullSamples));

    String canStatus;
    if (!canDataPresent) {
      canStatus = "NO DATA";
    } else if ((Double.isFinite(canBusPeakPct) && canBusPeakPct >= CAN_WARN_UTILIZATION_PCT)
        || (Double.isFinite(rioCanPeakPct) && rioCanPeakPct >= CAN_WARN_UTILIZATION_PCT)
        || canBusOffMax > 0L
        || canTxFullMax > 0L) {
      canStatus = "WARN";
    } else {
      canStatus = "PASS";
    }

    return new DrivetrainDiagnostics(
        slipDataPresent,
        totalSlipSamples,
        overallRms,
        overallPeak,
        totalHighSlipEvents,
        Collections.unmodifiableList(cornerSlipList),
        Collections.unmodifiableList(sysIdSummaries),
        wheelRadiusPresent,
        radiusLatestM,
        radiusMedianM,
        gyroDeltaRad,
        avgWheelDeltaRad,
        canDataPresent,
        canBusAvgPct,
        canBusPeakPct,
        rioCanAvgPct,
        rioCanPeakPct,
        canBusOffMax,
        canTxFullMax,
        canStatus);
  }

  private static List<SysIdRoutineSummary> analyzeSysId(
      List<ParsedLog> allLogs, ParsedLog driveLog, long minTsUs, long maxTsUs) {
    List<SysIdRoutineSummary> summaries = new ArrayList<>();
    for (String routine : SYSID_ROUTINES) {
      List<StringSample> stateSeries =
          findStringSeriesBySuffix(allLogs, driveLog, "Drive/SysId" + routine + "State");
      List<DoubleSample> explicitVolts =
          inWindowDoubleValues(
              findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/SysId" + routine + "Volts"),
              minTsUs,
              maxTsUs);
      if (explicitVolts.isEmpty() && "Translation".equals(routine)) {
        explicitVolts =
            inWindowDoubleValues(
                findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/SysIdDriveVolts"),
                minTsUs,
                maxTsUs);
      }

      Set<String> activeStates = new LinkedHashSet<>();
      List<Long> activeTimestamps = new ArrayList<>();
      for (StringSample s : stateSeries) {
        if (s.timestampUs() < minTsUs || s.timestampUs() > maxTsUs) {
          continue;
        }
        String trimmed = s.value() != null ? s.value().trim() : "";
        if (!trimmed.isEmpty() && !"none".equalsIgnoreCase(trimmed)) {
          activeStates.add(trimmed);
          activeTimestamps.add(s.timestampUs());
        }
      }

      int sampleCount = !explicitVolts.isEmpty() ? explicitVolts.size() : activeTimestamps.size();
      double peakVolts = Double.NaN;
      if (!explicitVolts.isEmpty()) {
        peakVolts = maxAbsValue(explicitVolts);
      } else if (!activeTimestamps.isEmpty()) {
        String voltSuffix = "Steer".equals(routine) ? "TurnAppliedVolts" : "DriveAppliedVolts";
        double fallbackPeak = -1.0;
        for (int m = 0; m < 4; m++) {
          List<DoubleSample> modVolts =
              findDoubleSeriesBySuffix(allLogs, driveLog, "Drive/Module" + m + "/" + voltSuffix);
          for (long ts : activeTimestamps) {
            double v = sampleNear(modVolts, ts, SAMPLE_MATCH_TOLERANCE_US);
            if (Double.isFinite(v)) {
              fallbackPeak = Math.max(fallbackPeak, Math.abs(v));
            }
          }
        }
        if (fallbackPeak >= 0.0) {
          peakVolts = fallbackPeak;
        }
      }

      if (sampleCount > 0 || !activeStates.isEmpty()) {
        summaries.add(
            new SysIdRoutineSummary(
                routine,
                activeStates.isEmpty() ? "recorded" : String.join(", ", activeStates),
                sampleCount,
                peakVolts));
      }
    }
    return summaries;
  }

  private static List<DoubleSample> findCornerDriveStator(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog driveLog,
      String cornerName,
      int cornerIndex) {
    if (profile != null && profile.corners() != null) {
      RobotProfile.CornerConfig cfg = profile.corners().get(cornerName);
      if (cfg != null && cfg.driveStatorTopic() != null && !cfg.driveStatorTopic().isBlank()) {
        List<DoubleSample> direct =
            RunAnalyzer.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveStatorTopic());
        if (!direct.isEmpty()) {
          return direct;
        }
      }
    }
    return findDoubleSeriesBySuffix(
        allLogs, driveLog, "Drive/Module" + cornerIndex + "/DriveStatorCurrentAmps");
  }

  private static List<DoubleSample> findDoubleSeriesBySuffix(
      List<ParsedLog> allLogs, ParsedLog preferred, String suffix) {
    List<DoubleSample> direct = RunAnalyzer.findDoubleSeriesByTopic(allLogs, preferred, suffix);
    if (!direct.isEmpty()) {
      return direct;
    }
    String normalizedSuffix = suffix.startsWith("/") ? suffix.substring(1) : suffix;
    if (preferred != null) {
      List<DoubleSample> match = scanDoubleSuffix(preferred, normalizedSuffix);
      if (!match.isEmpty()) {
        return match;
      }
    }
    for (ParsedLog log : allLogs) {
      if (log == preferred) {
        continue;
      }
      List<DoubleSample> match = scanDoubleSuffix(log, normalizedSuffix);
      if (!match.isEmpty()) {
        return match;
      }
    }
    return Collections.emptyList();
  }

  private static List<DoubleSample> scanDoubleSuffix(ParsedLog log, String normalizedSuffix) {
    for (Map.Entry<String, List<DoubleSample>> e : log.allDoubleSeries().entrySet()) {
      String topic = e.getKey();
      if ((topic.equals(normalizedSuffix) || topic.endsWith("/" + normalizedSuffix))
          && !e.getValue().isEmpty()) {
        return e.getValue();
      }
    }
    return Collections.emptyList();
  }

  private static List<StringSample> findStringSeriesBySuffix(
      List<ParsedLog> allLogs, ParsedLog preferred, String suffix) {
    String clean = suffix.startsWith("/") ? suffix.substring(1) : suffix;
    List<StringSample> direct =
        RunAnalyzer.findStringSeries(
            allLogs,
            preferred,
            List.of(
                clean,
                "/" + clean,
                "/AdvantageKit/" + clean,
                "/AdvantageKit/RealOutputs/" + clean,
                "/RealOutputs/" + clean));
    if (!direct.isEmpty()) {
      return direct;
    }
    if (preferred != null) {
      List<StringSample> match = scanStringSuffix(preferred, clean);
      if (!match.isEmpty()) {
        return match;
      }
    }
    for (ParsedLog log : allLogs) {
      if (log == preferred) {
        continue;
      }
      List<StringSample> match = scanStringSuffix(log, clean);
      if (!match.isEmpty()) {
        return match;
      }
    }
    return Collections.emptyList();
  }

  private static List<StringSample> scanStringSuffix(ParsedLog log, String normalizedSuffix) {
    for (Map.Entry<String, List<StringSample>> e : log.allStringSeries().entrySet()) {
      String topic = e.getKey();
      if ((topic.equals(normalizedSuffix) || topic.endsWith("/" + normalizedSuffix))
          && !e.getValue().isEmpty()) {
        return e.getValue();
      }
    }
    return Collections.emptyList();
  }

  private static List<DoubleSample> inWindowDoubleValues(
      List<DoubleSample> series, long minTsUs, long maxTsUs) {
    if (series == null || series.isEmpty()) {
      return Collections.emptyList();
    }
    List<DoubleSample> out = new ArrayList<>();
    for (DoubleSample s : series) {
      if (s.timestampUs() >= minTsUs
          && s.timestampUs() <= maxTsUs
          && Double.isFinite(s.value())) {
        out.add(s);
      }
    }
    return out;
  }

  private static List<DoubleSample> inWindowOrFull(
      List<DoubleSample> series, long minTsUs, long maxTsUs) {
    List<DoubleSample> inWin = inWindowDoubleValues(series, minTsUs, maxTsUs);
    if (!inWin.isEmpty()) {
      return inWin;
    }
    List<DoubleSample> finiteAll = new ArrayList<>();
    for (DoubleSample s : series) {
      if (Double.isFinite(s.value())) {
        finiteAll.add(s);
      }
    }
    return finiteAll;
  }

  private static double sampleNear(
      List<DoubleSample> series, long targetTsUs, long toleranceUs) {
    if (series == null || series.isEmpty()) {
      return Double.NaN;
    }
    int lo = 0;
    int hi = series.size() - 1;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      long midTs = series.get(mid).timestampUs();
      if (midTs < targetTsUs) {
        lo = mid + 1;
      } else if (midTs > targetTsUs) {
        hi = mid - 1;
      } else {
        double v = series.get(mid).value();
        return Double.isFinite(v) ? v : Double.NaN;
      }
    }
    DoubleSample best = null;
    long bestDelta = Long.MAX_VALUE;
    if (hi >= 0) {
      long d = Math.abs(targetTsUs - series.get(hi).timestampUs());
      if (d <= toleranceUs && Double.isFinite(series.get(hi).value())) {
        best = series.get(hi);
        bestDelta = d;
      }
    }
    if (lo < series.size()) {
      long d = Math.abs(series.get(lo).timestampUs() - targetTsUs);
      if (d <= toleranceUs && d < bestDelta && Double.isFinite(series.get(lo).value())) {
        best = series.get(lo);
      }
    }
    return best != null ? best.value() : Double.NaN;
  }

  private static double meanFinite(List<DoubleSample> samples) {
    double sum = 0.0;
    int count = 0;
    for (DoubleSample s : samples) {
      if (Double.isFinite(s.value())) {
        sum += s.value();
        count++;
      }
    }
    return count > 0 ? sum / count : Double.NaN;
  }

  private static double maxFinite(List<DoubleSample> samples) {
    double max = Double.NEGATIVE_INFINITY;
    for (DoubleSample s : samples) {
      if (Double.isFinite(s.value()) && s.value() > max) {
        max = s.value();
      }
    }
    return max == Double.NEGATIVE_INFINITY ? Double.NaN : max;
  }

  private static double maxAbsValue(List<DoubleSample> samples) {
    double max = 0.0;
    for (DoubleSample s : samples) {
      if (Double.isFinite(s.value())) {
        max = Math.max(max, Math.abs(s.value()));
      }
    }
    return max;
  }

  private static double medianOfSamples(List<DoubleSample> samples) {
    List<Double> vals = new ArrayList<>(samples.size());
    for (DoubleSample s : samples) {
      if (Double.isFinite(s.value())) {
        vals.add(s.value());
      }
    }
    if (vals.isEmpty()) {
      return Double.NaN;
    }
    Collections.sort(vals);
    int n = vals.size();
    return (n % 2 == 1) ? vals.get(n / 2) : 0.5 * (vals.get(n / 2 - 1) + vals.get(n / 2));
  }
}
