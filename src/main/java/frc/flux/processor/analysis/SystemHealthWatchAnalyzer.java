package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport.SystemHealthMetrics;
import frc.flux.processor.model.RunAnalysisReport.SystemWatchDecision;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxSystemSnapshot;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Pure I/O-free evaluator for SystemCore / roboRIO watch metrics combining pre-read {@code
 * system-snapshot.txt} text with {@code .wpilog} timing ({@code Performance/TotalLoopMs}, {@code
 * Performance/PhoenixSignalsMs}, {@code Performance/CommandSchedulerMs}, {@code
 * Performance/RobotContainerMs}, plus SystemCore {@code
 * Performance/{Drive,Vision,Superstructure}Ms}) via {@link FluxSystemSnapshot}.
 */
public final class SystemHealthWatchAnalyzer {

  private static final long STEADY_STATE_WARMUP_US = 2_000_000L;
  private static final int MIN_SUSTAINED_STEADY_SAMPLES = 3;

  /** Match timing boundaries used to separate post-enable warmup from steady-state loop timing. */
  public record TimingWindow(long t0Us, long windowEndUs, long firstEnableUs) {}

  private SystemHealthWatchAnalyzer() {}

  /** Evaluates controller health strictly from pre-read snapshot text and parsed logs. */
  public static SystemHealthMetrics analyze(
      String rawSnapshotText, List<ParsedLog> allLogs, int metaLoopPeriodMs, TimingWindow window) {
    long t0Us = window.t0Us();
    long windowEndUs = window.windowEndUs();
    long firstEnableUs = window.firstEnableUs();

    long steadyStartUs =
        (firstEnableUs > 0L) ? Math.max(t0Us, firstEnableUs + STEADY_STATE_WARMUP_US) : t0Us;
    boolean hasPostWarmupWindow =
        firstEnableUs > 0L
            && windowEndUs >= steadyStartUs
            && hasAnyTimingSampleInWindow(allLogs, steadyStartUs, windowEndUs);
    long steadyEvalStartUs = hasPostWarmupWindow ? steadyStartUs : t0Us;

    List<DoubleSample> totalLoopRaw =
        rawSamplesFromTopicSuffix(
            allLogs, "Performance/TotalLoopMs", steadyEvalStartUs, windowEndUs);
    if (totalLoopRaw.isEmpty()) {
      totalLoopRaw =
          rawSamplesFromTopicSuffix(
              allLogs, "LoggedRobot/FullCycleMS", steadyEvalStartUs, windowEndUs);
    }
    List<Double> totalLoopSamples = sortedFiniteNonNegativeValues(totalLoopRaw);
    double wpiLoopMedianMs = percentile(totalLoopSamples, 0.50);
    double wpiLoopP99Ms = percentile(totalLoopSamples, 0.99);
    double wpiTotalLoopMaxMs = maxOf(totalLoopSamples);

    double wpiFirstEnablePeakMs =
        firstEnableUs > 0L
            ? maxFromTopicSuffix(
                allLogs,
                "Performance/TotalLoopMs",
                firstEnableUs,
                firstEnableUs + STEADY_STATE_WARMUP_US)
            : 0.0;
    if (wpiFirstEnablePeakMs <= 0.0 && firstEnableUs > 0L) {
      wpiFirstEnablePeakMs =
          maxFromTopicSuffix(
              allLogs,
              "LoggedRobot/FullCycleMS",
              firstEnableUs,
              firstEnableUs + STEADY_STATE_WARMUP_US);
    }

    double wpiPhoenixSignalsMaxMs =
        steadyTracePeakMs(
            allLogs,
            "Performance/PhoenixSignalsMs",
            steadyEvalStartUs,
            windowEndUs,
            hasPostWarmupWindow);
    double wpiCommandSchedulerMaxMs =
        steadyTracePeakMs(
            allLogs,
            "Performance/CommandSchedulerMs",
            steadyEvalStartUs,
            windowEndUs,
            hasPostWarmupWindow);
    double wpiRobotContainerMaxMs =
        steadyTracePeakMs(
            allLogs,
            "Performance/RobotContainerMs",
            steadyEvalStartUs,
            windowEndUs,
            hasPostWarmupWindow);
    double wpiDriveMaxMs =
        steadyTracePeakMs(
            allLogs, "Performance/DriveMs", steadyEvalStartUs, windowEndUs, hasPostWarmupWindow);
    double wpiVisionMaxMs =
        steadyTracePeakMs(
            allLogs, "Performance/VisionMs", steadyEvalStartUs, windowEndUs, hasPostWarmupWindow);
    double wpiSuperMaxMs =
        steadyTracePeakMs(
            allLogs,
            "Performance/SuperstructureMs",
            steadyEvalStartUs,
            windowEndUs,
            hasPostWarmupWindow);
    double wpiCpuTempC =
        Math.max(
            maxFromTopicSuffix(allLogs, "CPUTempCelsius", t0Us, windowEndUs),
            maxFromTopicSuffix(allLogs, "CPUTemp", t0Us, windowEndUs));

    boolean hasSnapshot = rawSnapshotText != null && !rawSnapshotText.isBlank();
    boolean hasWpiTiming =
        Double.isFinite(wpiTotalLoopMaxMs)
            || wpiPhoenixSignalsMaxMs > 0.0
            || wpiCommandSchedulerMaxMs > 0.0
            || wpiRobotContainerMaxMs > 0.0
            || wpiDriveMaxMs > 0.0
            || wpiVisionMaxMs > 0.0
            || wpiSuperMaxMs > 0.0
            || wpiCpuTempC > 0.0;
    if (!hasSnapshot && !hasWpiTiming) {
      return null;
    }

    FluxSystemSnapshot parsed = FluxSystemSnapshot.parse(hasSnapshot ? rawSnapshotText : "");
    boolean hasFreeStorageKey =
        hasSnapshot
            && (Double.isFinite(parsed.freeStorageMb())
                || Double.isFinite(parsed.internalFreeStorageMb())
                || Double.isFinite(parsed.usbFreeStorageMb()));

    String defaultController = inferControllerFromLogs(allLogs);
    String controllerType =
        hasSnapshot && !"UNKNOWN".equalsIgnoreCase(parsed.controllerType())
            ? parsed.controllerType()
            : defaultController + (hasSnapshot ? "" : " (WPILOG-ONLY)");
    boolean isRoboRio = controllerType.toUpperCase(Locale.ROOT).contains("ROBORIO");

    double loopPeriodMs =
        resolveLoopPeriodMs(
            parsed,
            hasSnapshot,
            metaLoopPeriodMs,
            allLogs,
            totalLoopRaw,
            t0Us,
            windowEndUs,
            isRoboRio);

    double driveTraceMaxMs = finitePositiveMax(wpiDriveMaxMs, parsed.driveTraceMaxMs());
    double visionTraceMaxMs = finitePositiveMax(wpiVisionMaxMs, parsed.visionTraceMaxMs());
    double superTraceMaxMs = finitePositiveMax(wpiSuperMaxMs, parsed.superstructureTraceMaxMs());
    double phoenixSignalsTraceMaxMs =
        finitePositiveMax(wpiPhoenixSignalsMaxMs, parsed.phoenixSignalsTraceMaxMs());
    double commandSchedulerTraceMaxMs =
        finitePositiveMax(wpiCommandSchedulerMaxMs, parsed.commandSchedulerTraceMaxMs());
    double robotContainerTraceMaxMs =
        finitePositiveMax(wpiRobotContainerMaxMs, parsed.robotContainerTraceMaxMs());

    // Never sum independent subsystem maxima into a synthetic TotalLoopMs; rely only on measured
    // TotalLoopMs / FullCycleMS or snapshot loopMaxMs.
    double loopMedianMs = finitePositiveMax(wpiLoopMedianMs, parsed.loopMedianMs());
    double loopP99Ms = finitePositiveMax(wpiLoopP99Ms, parsed.loopP99Ms());
    double loopMaxMs = finitePositiveMax(wpiTotalLoopMaxMs, parsed.loopMaxMs());
    double firstEnablePeakMs = finitePositiveMax(wpiFirstEnablePeakMs, parsed.firstEnablePeakMs());
    double cpuTempC = finitePositiveMax(wpiCpuTempC, parsed.cpuTempC());
    double cpuFreqMHz = hasSnapshot ? parsed.cpuFreqMHz() : Double.NaN;

    FluxSystemSnapshot merged =
        hasSnapshot
            ? new FluxSystemSnapshot(
                controllerType,
                parsed.hostname(),
                parsed.kernelVersion(),
                parsed.uptimeSec(),
                loopPeriodMs,
                loopMedianMs,
                loopP99Ms,
                loopMaxMs,
                firstEnablePeakMs,
                parsed.odometryJitterMaxMs(),
                driveTraceMaxMs,
                visionTraceMaxMs,
                superTraceMaxMs,
                parsed.totalCpuPct(),
                parsed.javaProcessCpuPct(),
                parsed.visionDaemonCpuPct(),
                parsed.softIrqPct(),
                parsed.hardIrqPct(),
                parsed.ioWaitPct(),
                parsed.spiCanIrqCount(),
                parsed.usbXhciIrqCount(),
                cpuTempC,
                cpuFreqMHz,
                parsed.throttledFlags(),
                parsed.heapAllocRateMbPerSec(),
                parsed.gcCount(),
                parsed.gcTotalPauseMs(),
                parsed.gcCorrelatedLoopSpikes(),
                parsed.freeStorageMb(),
                parsed.logWriteLatencyMaxMs(),
                parsed.ipc(),
                parsed.l1dCacheMissPct(),
                parsed.llcMissPct(),
                parsed.involuntaryContextSwitches(),
                parsed.canInterfaces(),
                phoenixSignalsTraceMaxMs,
                commandSchedulerTraceMaxMs,
                robotContainerTraceMaxMs,
                parsed.internalFreeStorageMb(),
                parsed.usbFreeStorageMb())
            : new FluxSystemSnapshot(
                controllerType,
                "NOT MEASURED",
                "NOT MEASURED",
                Double.NaN,
                loopPeriodMs,
                loopMedianMs,
                loopP99Ms,
                loopMaxMs,
                firstEnablePeakMs,
                Double.NaN,
                driveTraceMaxMs,
                visionTraceMaxMs,
                superTraceMaxMs,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                -1L,
                -1L,
                cpuTempC,
                Double.NaN,
                -1,
                Double.NaN,
                -1,
                Double.NaN,
                -1,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                Double.NaN,
                -1L,
                Collections.emptyList(),
                phoenixSignalsTraceMaxMs,
                commandSchedulerTraceMaxMs,
                robotContainerTraceMaxMs,
                Double.NaN,
                Double.NaN);

    List<FluxSystemSnapshot.WatchDecision> rawDecisions =
        FluxSystemSnapshot.evaluate(merged, hasSnapshot, hasFreeStorageKey);
    List<SystemWatchDecision> decisions = new ArrayList<>();
    for (FluxSystemSnapshot.WatchDecision d : rawDecisions) {
      if (!"OK".equals(d.severity())) {
        decisions.add(
            new SystemWatchDecision(
                d.category(),
                d.metricName(),
                d.measuredValue(),
                d.threshold(),
                d.severity(),
                d.anomalySummary(),
                d.actionableDecision()));
      }
    }

    long totalCanDrops = 0L;
    int totalCanBusErrors = 0;
    for (FluxSystemSnapshot.CanInterfaceStats c : merged.canInterfaces()) {
      totalCanDrops += c.rxDropped() + c.txDropped() + c.rxOverErrors();
      totalCanBusErrors += c.busErrorCount() + c.busRestarts();
    }

    return new SystemHealthMetrics(
        merged.controllerType(),
        merged.loopPeriodMs(),
        merged.loopMedianMs(),
        merged.loopP99Ms(),
        merged.loopMaxMs(),
        merged.firstEnablePeakMs(),
        merged.totalCpuPct(),
        merged.javaProcessCpuPct(),
        merged.visionDaemonCpuPct(),
        merged.softIrqPct(),
        merged.cpuTempC(),
        merged.cpuFreqMHz(),
        merged.throttledFlags(),
        totalCanDrops,
        totalCanBusErrors,
        merged.heapAllocRateMbPerSec(),
        merged.gcCorrelatedLoopSpikes(),
        merged.freeStorageMb(),
        merged.ipc(),
        merged.llcMissPct(),
        Collections.unmodifiableList(decisions));
  }

  /**
   * Dynamically resolves the active control-loop period (ms) without hardcoding {@code 5.0 ms}:
   * snapshot &rarr; run metadata &rarr; embedded FluxFig snapshot &rarr; logged period topic &rarr;
   * standard cadence inference &rarr; controller-appropriate fallback.
   */
  private static double resolveLoopPeriodMs(
      FluxSystemSnapshot parsed,
      boolean hasSnapshot,
      int metaLoopPeriodMs,
      List<ParsedLog> allLogs,
      List<DoubleSample> totalLoopRaw,
      long t0Us,
      long windowEndUs,
      boolean isRoboRio) {
    if (hasSnapshot && Double.isFinite(parsed.loopPeriodMs()) && parsed.loopPeriodMs() > 0.0) {
      return parsed.loopPeriodMs();
    }
    if (metaLoopPeriodMs > 0) {
      return metaLoopPeriodMs;
    }
    String effSnap = RobotProfile.extractFluxFigSnapshotFromLogs(allLogs);
    if (effSnap != null && !effSnap.isBlank()) {
      try {
        FluxFig fig = FluxFig.fromEffectiveSnapshot(effSnap);
        double cfgPeriod = RobotProfile.getDoubleOrDefault(fig, "loopPeriodMs", Double.NaN);
        if (Double.isFinite(cfgPeriod) && cfgPeriod > 0.0 && cfgPeriod <= 100.0) {
          return cfgPeriod;
        }
      } catch (IllegalArgumentException ignored) {
      }
    }
    double loggedPeriod =
        Math.max(
            maxFromTopicSuffix(allLogs, "Performance/LoopPeriodMs", t0Us, windowEndUs),
            maxFromTopicSuffix(allLogs, "LoggedRobot/PeriodMs", t0Us, windowEndUs));
    if (Double.isFinite(loggedPeriod) && loggedPeriod >= 1.0 && loggedPeriod <= 100.0) {
      return loggedPeriod;
    }
    double cadenceMs = inferStandardCadenceMs(totalLoopRaw);
    if (Double.isFinite(cadenceMs)) {
      return cadenceMs;
    }
    return isRoboRio ? 20.0 : 5.0;
  }

  private static double inferStandardCadenceMs(List<DoubleSample> rawSamples) {
    if (rawSamples == null || rawSamples.size() < 6) {
      return Double.NaN;
    }
    List<Double> dts = new ArrayList<>(rawSamples.size() - 1);
    for (int i = 1; i < rawSamples.size(); i++) {
      long dtUs = rawSamples.get(i).timestampUs() - rawSamples.get(i - 1).timestampUs();
      if (dtUs > 500L && dtUs < 100_000L) {
        dts.add(dtUs / 1000.0);
      }
    }
    if (dts.size() < 5) {
      return Double.NaN;
    }
    Collections.sort(dts);
    double med = dts.get(dts.size() / 2);
    for (double standard : new double[] {5.0, 10.0, 20.0}) {
      if (Math.abs(med - standard) <= 1.5) {
        return standard;
      }
    }
    return Double.NaN;
  }

  private static double finitePositiveMax(double wpiVal, double snapVal) {
    boolean hasWpi = Double.isFinite(wpiVal) && wpiVal > 0.0;
    boolean hasSnap = Double.isFinite(snapVal);
    if (hasWpi && hasSnap) {
      return Math.max(wpiVal, snapVal);
    }
    if (hasWpi) {
      return wpiVal;
    }
    if (hasSnap) {
      return snapVal;
    }
    return Double.NaN;
  }

  private static String inferControllerFromLogs(List<ParsedLog> allLogs) {
    for (ParsedLog log : allLogs) {
      for (String t : log.entriesByName().keySet()) {
        String lower = t.toLowerCase(Locale.ROOT);
        if (lower.contains("systemcore") || lower.contains("limelightsc")) {
          return "SYSTEMCORE";
        }
      }
    }
    return "ROBORIO";
  }

  private static List<DoubleSample> rawSamplesFromTopicSuffix(
      List<ParsedLog> allLogs, String suffix, long t0Us, long windowEndUs) {
    List<DoubleSample> out = new ArrayList<>();
    for (ParsedLog log : allLogs) {
      for (String topic : log.entriesByName().keySet()) {
        if (topic.endsWith(suffix)) {
          for (DoubleSample s : log.getDoubleSeries(topic)) {
            if (s.timestampUs() >= t0Us
                && s.timestampUs() <= windowEndUs
                && Double.isFinite(s.value())
                && s.value() >= 0.0) {
              out.add(s);
            }
          }
        }
      }
    }
    return out;
  }

  private static List<Double> sortedFiniteNonNegativeValues(List<DoubleSample> raw) {
    List<Double> values = new ArrayList<>(raw.size());
    for (DoubleSample s : raw) {
      if (Double.isFinite(s.value()) && s.value() >= 0.0) {
        values.add(s.value());
      }
    }
    Collections.sort(values);
    return values;
  }

  private static List<Double> samplesFromTopicSuffix(
      List<ParsedLog> allLogs, String suffix, long t0Us, long windowEndUs) {
    return sortedFiniteNonNegativeValues(
        rawSamplesFromTopicSuffix(allLogs, suffix, t0Us, windowEndUs));
  }

  private static double percentile(List<Double> sortedValues, double p) {
    if (sortedValues.isEmpty()) {
      return Double.NaN;
    }
    int idx = (int) Math.ceil(p * sortedValues.size()) - 1;
    idx = Math.max(0, Math.min(sortedValues.size() - 1, idx));
    return sortedValues.get(idx);
  }

  private static double maxOf(List<Double> sortedValues) {
    return sortedValues.isEmpty() ? Double.NaN : sortedValues.get(sortedValues.size() - 1);
  }

  private static double sustainedPeak(List<Double> sortedValues, int minSamples) {
    if (sortedValues.isEmpty()) {
      return Double.NaN;
    }
    int idx = Math.max(0, sortedValues.size() - minSamples);
    return sortedValues.get(idx);
  }

  private static boolean hasAnyTimingSampleInWindow(
      List<ParsedLog> allLogs, long startUs, long endUs) {
    for (String suffix :
        List.of(
            "Performance/TotalLoopMs",
            "LoggedRobot/FullCycleMS",
            "Performance/PhoenixSignalsMs",
            "Performance/CommandSchedulerMs",
            "Performance/RobotContainerMs",
            "Performance/DriveMs",
            "Performance/VisionMs",
            "Performance/SuperstructureMs")) {
      if (!samplesFromTopicSuffix(allLogs, suffix, startUs, endUs).isEmpty()) {
        return true;
      }
    }
    return false;
  }

  private static double steadyTracePeakMs(
      List<ParsedLog> allLogs,
      String suffix,
      long startUs,
      long endUs,
      boolean requireSustainedSamples) {
    List<Double> sorted = samplesFromTopicSuffix(allLogs, suffix, startUs, endUs);
    if (sorted.isEmpty()) {
      return 0.0;
    }
    if (requireSustainedSamples && sorted.size() >= MIN_SUSTAINED_STEADY_SAMPLES) {
      return sustainedPeak(sorted, MIN_SUSTAINED_STEADY_SAMPLES);
    }
    return sorted.get(sorted.size() - 1);
  }

  private static double maxFromTopicSuffix(
      List<ParsedLog> allLogs, String suffix, long t0Us, long windowEndUs) {
    double max = 0.0;
    for (ParsedLog log : allLogs) {
      for (String topic : log.entriesByName().keySet()) {
        if (topic.endsWith(suffix)) {
          for (DoubleSample s : log.getDoubleSeries(topic)) {
            if (s.timestampUs() >= t0Us
                && s.timestampUs() <= windowEndUs
                && Double.isFinite(s.value())
                && s.value() > max) {
              max = s.value();
            }
          }
        }
      }
    }
    return max;
  }
}
