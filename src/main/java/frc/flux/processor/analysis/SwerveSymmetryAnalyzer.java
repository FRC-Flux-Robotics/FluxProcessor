package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport.CornerMetrics;
import frc.lib.fluxfig.FluxWpiLogCodec.BooleanSample;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * 4-Corner Swerve drive and steer current symmetry analyzer.
 *
 * <p>Asymmetry is evaluated strictly on straight-line active driving samples (low measured yaw rate
 * and 4-corner median drive stator current at or above {@link #ACTIVE_DRIVE_STATOR_AMPS}) once
 * every corner accumulates at least {@link #MIN_STRAIGHT_ACTIVE_SAMPLES} samples, so turning runs,
 * short bursts, and single-wheel pit checks do not produce false-positive corner alerts.
 */
public final class SwerveSymmetryAnalyzer {

  /** 2027 per-module drive stator current safety ceiling (amps). */
  public static final double DRIVE_STATOR_LIMIT_AMPS = 60.0;

  /** Minimum 4-corner median drive stator current (amps) counted as active driving. */
  public static final double ACTIVE_DRIVE_STATOR_AMPS = 2.0;

  /** Minimum straight-line active samples per corner required to evaluate current asymmetry. */
  public static final int MIN_STRAIGHT_ACTIVE_SAMPLES = 25;

  /** Maximum absolute yaw rate (rad/s, ~14.3 deg/s) classified as straight-line driving. */
  public static final double MAX_STRAIGHT_YAW_RATE_RAD_PER_SEC = 0.25;

  /** Asymmetry percentage above which a corner is flagged {@code WARN}. */
  public static final double ASYMMETRY_WARN_PCT = 22.0;

  /** Asymmetry percentage above which a corner is flagged {@code FAIL}. */
  public static final double ASYMMETRY_FAIL_PCT = 35.0;

  // Shared 50 Hz zero-order-hold grid preserves constant/deduplicated WPILOGWriter samples
  // (e.g., a dead 0 A corner, constant 0 rad/s yaw, or sustained 60 A stator clamp).
  private static final long SAMPLE_GRID_STEP_US = 20_000L;
  private static final long MAX_GRID_POINTS = 500_000L;
  private static final double MAX_YAW_DIFF_DT_SEC = 0.25;
  private static final long DERIVED_YAW_MAX_HOLD_US = 250_000L;

  private record YawRateSeries(List<DoubleSample> samples, long maxHoldUs) {}

  private record RawCorner(
      String key,
      int driveId,
      int steerId,
      List<DoubleSample> driveStator,
      double meanDriveStator,
      double peakDriveStator,
      double meanDriveSupply,
      double peakDriveVel,
      double meanSteerStator,
      double peakSteerStator) {}

  private SwerveSymmetryAnalyzer() {}

  public static List<CornerMetrics> analyze(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog driveLog,
      long minTsUs,
      long maxTsUs) {
    List<RawCorner> rawCorners = new ArrayList<>();
    String[] order = {"FL", "FR", "BL", "BR"};

    for (String key : order) {
      RobotProfile.CornerConfig cfg = profile.corners().get(key);
      if (cfg == null) {
        continue;
      }
      List<DoubleSample> dStator =
          ensureSorted(
              LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveStatorTopic()));
      List<DoubleSample> dSupply =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveSupplyTopic());
      List<DoubleSample> dVel =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveVelocityTopic());
      List<DoubleSample> sStator =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.steerStatorTopic());

      if (!hasSampleAtOrBefore(dStator, maxTsUs)
          && !LogSeries.hasInWindowSample(dSupply, minTsUs, maxTsUs)
          && !LogSeries.hasInWindowSample(dVel, minTsUs, maxTsUs)
          && !LogSeries.hasInWindowSample(sStator, minTsUs, maxTsUs)) {
        continue;
      }

      double meanDStator =
          LogSeries.meanAbsActive(dStator, ACTIVE_DRIVE_STATOR_AMPS, minTsUs, maxTsUs);
      double peakDStator = LogSeries.maxAbs(dStator, minTsUs, maxTsUs);
      double meanDSupply = LogSeries.meanAbsActive(dSupply, 1.0, minTsUs, maxTsUs);
      double peakDVel = LogSeries.maxAbs(dVel, minTsUs, maxTsUs);
      double meanSStator = LogSeries.meanAbsActive(sStator, 1.0, minTsUs, maxTsUs);
      double peakSStator = LogSeries.maxAbs(sStator, minTsUs, maxTsUs);

      rawCorners.add(
          new RawCorner(
              key,
              cfg.driveMotorId(),
              cfg.steerMotorId(),
              dStator,
              meanDStator,
              peakDStator,
              meanDSupply,
              peakDVel,
              meanSStator,
              peakSStator));
    }

    YawRateSeries yawRate = resolveYawRateRadPerSec(profile, allLogs, driveLog, maxTsUs);
    List<BooleanSample> gyroConnected =
        ensureSortedBool(
            LogSeries.findBooleanSeries(
                allLogs,
                driveLog,
                List.of(
                    "/Drive/Gyro/Connected",
                    "Drive/Gyro/Connected",
                    "/AdvantageKit/Drive/Gyro/Connected")));

    int nCorners = rawCorners.size();
    double[] straightSums = new double[nCorners];
    int[] straightCounts = new int[nCorners];
    if (nCorners == 4 && !yawRate.samples().isEmpty()) {
      boolean allHaveStator = true;
      long gridStart = Math.max(minTsUs, yawRate.samples().get(0).timestampUs());
      long lastObservedTs = yawRate.samples().get(yawRate.samples().size() - 1).timestampUs();
      for (int i = 0; i < 4; i++) {
        List<DoubleSample> ds = rawCorners.get(i).driveStator();
        if (ds.isEmpty()) {
          allHaveStator = false;
          break;
        }
        gridStart = Math.max(gridStart, ds.get(0).timestampUs());
        lastObservedTs = Math.max(lastObservedTs, ds.get(ds.size() - 1).timestampUs());
      }
      long gridEnd = Math.min(maxTsUs, lastObservedTs);
      if (allHaveStator && gridEnd >= gridStart) {
        long spanUs = gridEnd - gridStart;
        long stepUs =
            spanUs / SAMPLE_GRID_STEP_US >= MAX_GRID_POINTS
                ? (spanUs / MAX_GRID_POINTS) + 1L
                : SAMPLE_GRID_STEP_US;
        long gridCount = (spanUs / stepUs) + 1L;
        double[] values = new double[4];
        double[] sorted = new double[4];
        for (long k = 0; k < gridCount; k++) {
          long ts = gridStart + k * stepUs;
          if (!isStraightAt(ts, yawRate, gyroConnected)) {
            continue;
          }
          boolean allPresent = true;
          for (int j = 0; j < 4; j++) {
            double v = sampleHold(rawCorners.get(j).driveStator(), ts, Long.MAX_VALUE);
            if (!Double.isFinite(v)) {
              allPresent = false;
              break;
            }
            values[j] = Math.abs(v);
            sorted[j] = values[j];
          }
          if (!allPresent) {
            continue;
          }
          // Gate on the 4-corner median so a dead (0 A) corner stays included while single-wheel
          // pit checks (one active corner, three idle) are excluded.
          Arrays.sort(sorted);
          double sampleMedian = 0.5 * (sorted[1] + sorted[2]);
          if (sampleMedian >= ACTIVE_DRIVE_STATOR_AMPS) {
            for (int j = 0; j < 4; j++) {
              straightSums[j] += values[j];
              straightCounts[j]++;
            }
          }
        }
      }
    }

    boolean canEvaluateAsymmetry = nCorners == 4;
    double[] straightMeans = new double[nCorners];
    for (int i = 0; i < nCorners; i++) {
      if (straightCounts[i] < MIN_STRAIGHT_ACTIVE_SAMPLES) {
        canEvaluateAsymmetry = false;
      } else {
        straightMeans[i] = straightSums[i] / straightCounts[i];
      }
    }

    double rawMedian = 0.0;
    if (canEvaluateAsymmetry) {
      double[] sorted = Arrays.copyOf(straightMeans, 4);
      Arrays.sort(sorted);
      rawMedian = 0.5 * (sorted[1] + sorted[2]);
    }
    double medianMean = Math.max(1.0, rawMedian);

    List<CornerMetrics> result = new ArrayList<>(nCorners);
    for (int i = 0; i < nCorners; i++) {
      RawCorner c = rawCorners.get(i);
      double asymPct = 0.0;
      if (canEvaluateAsymmetry && !(rawMedian < 1.0 && straightMeans[i] < 1.0)) {
        asymPct = ((straightMeans[i] - medianMean) / medianMean) * 100.0;
      }
      String status = "PASS";
      if (canEvaluateAsymmetry && Math.abs(asymPct) > ASYMMETRY_FAIL_PCT) {
        status = "FAIL";
      } else if ((canEvaluateAsymmetry && Math.abs(asymPct) > ASYMMETRY_WARN_PCT)
          || c.peakDriveStator() > DRIVE_STATOR_LIMIT_AMPS) {
        status = "WARN";
      }
      result.add(
          new CornerMetrics(
              c.key(),
              c.driveId(),
              c.steerId(),
              c.meanDriveStator(),
              c.peakDriveStator(),
              c.meanDriveSupply(),
              c.peakDriveVel(),
              c.meanSteerStator(),
              c.peakSteerStator(),
              asymPct,
              status,
              straightCounts[i],
              canEvaluateAsymmetry));
    }
    return result;
  }

  private static boolean isStraightAt(
      long tsUs, YawRateSeries yawRate, List<BooleanSample> gyroConnected) {
    if (gyroConnected != null
        && !gyroConnected.isEmpty()
        && !sampleBooleanHold(gyroConnected, tsUs)) {
      return false;
    }
    double rate = sampleHold(yawRate.samples(), tsUs, yawRate.maxHoldUs());
    return Double.isFinite(rate) && Math.abs(rate) <= MAX_STRAIGHT_YAW_RATE_RAD_PER_SEC;
  }

  private static YawRateSeries resolveYawRateRadPerSec(
      RobotProfile profile, List<ParsedLog> allLogs, ParsedLog driveLog, long maxTsUs) {
    List<DoubleSample> radPerSec =
        ensureSorted(
            LogSeries.findDoubleSeries(
                allLogs,
                driveLog,
                List.of(
                    "/Drive/Gyro/YawVelocityRadPerSec",
                    "Drive/Gyro/YawVelocityRadPerSec",
                    "/AdvantageKit/Drive/Gyro/YawVelocityRadPerSec",
                    "/RealOutputs/Drive/Gyro/YawVelocityRadPerSec",
                    "/AdvantageKit/RealOutputs/Drive/Gyro/YawVelocityRadPerSec",
                    "/Gyro/YawVelocityRadPerSec",
                    "Gyro/YawVelocityRadPerSec")));
    if (hasSampleAtOrBefore(radPerSec, maxTsUs)) {
      return new YawRateSeries(radPerSec, Long.MAX_VALUE);
    }
    if (profile != null && profile.pigeonId() >= 0) {
      String p6Rate = "Phoenix6/Pigeon2-" + profile.pigeonId() + "/AngularVelocityZWorld";
      List<DoubleSample> degPerSec =
          ensureSorted(
              LogSeries.findDoubleSeries(allLogs, driveLog, List.of(p6Rate, "/" + p6Rate)));
      if (hasSampleAtOrBefore(degPerSec, maxTsUs)) {
        List<DoubleSample> converted = new ArrayList<>(degPerSec.size());
        for (DoubleSample s : degPerSec) {
          converted.add(new DoubleSample(s.timestampUs(), Math.toRadians(s.value())));
        }
        return new YawRateSeries(converted, Long.MAX_VALUE);
      }
    }
    List<DoubleSample> yawRad =
        ensureSorted(
            LogSeries.findDoubleSeries(
                allLogs,
                driveLog,
                List.of(
                    "/Drive/Gyro/YawPositionRad",
                    "Drive/Gyro/YawPositionRad",
                    "/AdvantageKit/Drive/Gyro/YawPositionRad")));
    if (yawRad.size() >= 2) {
      List<DoubleSample> derived = differentiateWrappedYaw(yawRad, false);
      if (hasSampleAtOrBefore(derived, maxTsUs)) {
        return new YawRateSeries(derived, DERIVED_YAW_MAX_HOLD_US);
      }
    }
    if (profile != null && profile.pigeonId() >= 0) {
      String p6Yaw = "Phoenix6/Pigeon2-" + profile.pigeonId() + "/Yaw";
      List<DoubleSample> yawDeg =
          ensureSorted(LogSeries.findDoubleSeries(allLogs, driveLog, List.of(p6Yaw, "/" + p6Yaw)));
      if (yawDeg.size() >= 2) {
        List<DoubleSample> derived = differentiateWrappedYaw(yawDeg, true);
        if (hasSampleAtOrBefore(derived, maxTsUs)) {
          return new YawRateSeries(derived, DERIVED_YAW_MAX_HOLD_US);
        }
      }
    }
    return new YawRateSeries(Collections.emptyList(), Long.MAX_VALUE);
  }

  private static List<DoubleSample> differentiateWrappedYaw(
      List<DoubleSample> yawSeries, boolean inDegrees) {
    List<DoubleSample> rates = new ArrayList<>(yawSeries.size() - 1);
    for (int i = 1; i < yawSeries.size(); i++) {
      DoubleSample prev = yawSeries.get(i - 1);
      DoubleSample curr = yawSeries.get(i);
      double dtSec = (curr.timestampUs() - prev.timestampUs()) / 1_000_000.0;
      if (dtSec <= 0.0
          || dtSec > MAX_YAW_DIFF_DT_SEC
          || !Double.isFinite(prev.value())
          || !Double.isFinite(curr.value())) {
        continue;
      }
      double y0 = inDegrees ? Math.toRadians(prev.value()) : prev.value();
      double y1 = inDegrees ? Math.toRadians(curr.value()) : curr.value();
      double delta = Math.IEEEremainder(y1 - y0, 2.0 * Math.PI);
      rates.add(new DoubleSample(curr.timestampUs(), delta / dtSec));
    }
    return rates;
  }

  private static boolean hasSampleAtOrBefore(List<DoubleSample> sorted, long maxTsUs) {
    return sorted != null && !sorted.isEmpty() && sorted.get(0).timestampUs() <= maxTsUs;
  }

  private static List<DoubleSample> ensureSorted(List<DoubleSample> series) {
    if (series == null || series.size() < 2) {
      return series == null ? Collections.emptyList() : series;
    }
    for (int i = 1; i < series.size(); i++) {
      if (series.get(i).timestampUs() < series.get(i - 1).timestampUs()) {
        List<DoubleSample> copy = new ArrayList<>(series);
        copy.sort(Comparator.comparingLong(DoubleSample::timestampUs));
        return copy;
      }
    }
    return series;
  }

  private static List<BooleanSample> ensureSortedBool(List<BooleanSample> series) {
    if (series == null || series.size() < 2) {
      return series == null ? Collections.emptyList() : series;
    }
    for (int i = 1; i < series.size(); i++) {
      if (series.get(i).timestampUs() < series.get(i - 1).timestampUs()) {
        List<BooleanSample> copy = new ArrayList<>(series);
        copy.sort(Comparator.comparingLong(BooleanSample::timestampUs));
        return copy;
      }
    }
    return series;
  }

  private static double sampleHold(List<DoubleSample> sorted, long tsUs, long maxHoldUs) {
    if (sorted == null || sorted.isEmpty()) {
      return Double.NaN;
    }
    int lo = 0;
    int hi = sorted.size() - 1;
    int best = -1;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (sorted.get(mid).timestampUs() <= tsUs) {
        best = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    if (best < 0) {
      return Double.NaN;
    }
    DoubleSample sample = sorted.get(best);
    if (maxHoldUs < Long.MAX_VALUE && tsUs - sample.timestampUs() > maxHoldUs) {
      return Double.NaN;
    }
    return sample.value();
  }

  private static boolean sampleBooleanHold(List<BooleanSample> sorted, long tsUs) {
    int lo = 0;
    int hi = sorted.size() - 1;
    int best = -1;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (sorted.get(mid).timestampUs() <= tsUs) {
        best = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    return best >= 0 && sorted.get(best).value();
  }
}
