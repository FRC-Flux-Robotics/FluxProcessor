package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.lib.fluxfig.FluxWpiLogCodec.BooleanSample;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.LongSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/** Pure I/O-free time-series lookup, binary-search sampling, and windowed aggregation helpers. */
public final class LogSeries {

  private LogSeries() {}

  /**
   * Returns {@code true} when Phoenix 6 swerve drive {@code TalonFX/Velocity} and {@code Position}
   * signals are already in wheel rotations via {@code SensorToMechanismRatio = driveGearRatio}
   * (2027 {@code ModuleIOTalonFX} profiles and logs).
   */
  public static boolean isPhoenix6DriveWheelScale(RobotProfile profile, List<ParsedLog> allLogs) {
    String name =
        profile != null && profile.robotName() != null
            ? profile.robotName().toUpperCase(Locale.ROOT)
            : "";
    if (name.contains("2027") || "CHASSIS_3".equals(name)) {
      return true;
    }
    if ("FUEL".equals(name) || "CORAL".equals(name)) {
      return false;
    }
    if (allLogs != null) {
      for (ParsedLog log : allLogs) {
        for (String key : log.entriesByName().keySet()) {
          if (key.contains("RealMetadata/ConfigSHA256")
              || key.contains("RealMetadata/RobotIdentity")
              || key.contains("RealOutputs/FluxFig/EffectiveSnapshot")
              || key.contains("Drive/Module0/DriveVelocityRadPerSec")) {
            return true;
          }
        }
      }
    }
    return false;
  }

  public static List<DoubleSample> findDoubleSeriesByTopic(
      List<ParsedLog> allLogs, ParsedLog preferred, String rawTopic) {
    if (rawTopic == null || rawTopic.isBlank()) {
      return Collections.emptyList();
    }
    String clean = rawTopic.startsWith("/") ? rawTopic.substring(1) : rawTopic;
    return findDoubleSeries(
        allLogs,
        preferred,
        List.of(
            rawTopic,
            clean,
            "/" + clean,
            "/AdvantageKit/" + clean,
            "/AdvantageKit/RealOutputs/" + clean,
            "/RealOutputs/" + clean));
  }

  public static List<DoubleSample> findDoubleSeries(
      List<ParsedLog> allLogs, ParsedLog preferred, List<String> candidates) {
    if (preferred != null) {
      for (String c : candidates) {
        List<DoubleSample> s = preferred.getDoubleSeries(c);
        if (!s.isEmpty()) {
          return s;
        }
      }
    }
    if (allLogs != null) {
      for (ParsedLog log : allLogs) {
        if (log == preferred) {
          continue;
        }
        for (String c : candidates) {
          List<DoubleSample> s = log.getDoubleSeries(c);
          if (!s.isEmpty()) {
            return s;
          }
        }
      }
    }
    return Collections.emptyList();
  }

  public static List<BooleanSample> findBooleanSeries(
      List<ParsedLog> allLogs, ParsedLog preferred, List<String> candidates) {
    if (preferred != null) {
      for (String c : candidates) {
        List<BooleanSample> s = preferred.getBooleanSeries(c);
        if (!s.isEmpty()) {
          return s;
        }
      }
    }
    if (allLogs != null) {
      for (ParsedLog log : allLogs) {
        if (log == preferred) {
          continue;
        }
        for (String c : candidates) {
          List<BooleanSample> s = log.getBooleanSeries(c);
          if (!s.isEmpty()) {
            return s;
          }
        }
      }
    }
    return Collections.emptyList();
  }

  public static List<LongSample> findIntSeries(
      List<ParsedLog> allLogs, ParsedLog preferred, List<String> candidates) {
    if (preferred != null) {
      for (String c : candidates) {
        List<LongSample> s = preferred.getIntSeries(c);
        if (!s.isEmpty()) {
          return s;
        }
      }
    }
    if (allLogs != null) {
      for (ParsedLog log : allLogs) {
        if (log == preferred) {
          continue;
        }
        for (String c : candidates) {
          List<LongSample> s = log.getIntSeries(c);
          if (!s.isEmpty()) {
            return s;
          }
        }
      }
    }
    return Collections.emptyList();
  }

  public static List<StringSample> findStringSeries(
      List<ParsedLog> allLogs, ParsedLog preferred, List<String> candidates) {
    if (preferred != null) {
      for (String c : candidates) {
        List<StringSample> s = preferred.getStringSeries(c);
        if (!s.isEmpty()) {
          return s;
        }
      }
    }
    if (allLogs != null) {
      for (ParsedLog log : allLogs) {
        if (log == preferred) {
          continue;
        }
        for (String c : candidates) {
          List<StringSample> s = log.getStringSeries(c);
          if (!s.isEmpty()) {
            return s;
          }
        }
      }
    }
    return Collections.emptyList();
  }

  public static double sampleDoubleAt(List<DoubleSample> series, long tsUs, double fallback) {
    if (series == null || series.isEmpty()) {
      return fallback;
    }
    int lo = 0;
    int hi = series.size() - 1;
    int best = 0;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      long midTs = series.get(mid).timestampUs();
      if (midTs <= tsUs) {
        best = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    return series.get(best).value();
  }

  public static double minInWindowOrSample(
      List<DoubleSample> series, long minTsUs, long maxTsUs, long tsUs, double fallback) {
    if (series == null || series.isEmpty()) {
      return fallback;
    }
    int lo = 0;
    int hi = series.size() - 1;
    int start = series.size();
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (series.get(mid).timestampUs() >= minTsUs) {
        start = mid;
        hi = mid - 1;
      } else {
        lo = mid + 1;
      }
    }
    double min = Double.POSITIVE_INFINITY;
    for (int i = start; i < series.size(); i++) {
      DoubleSample s = series.get(i);
      if (s.timestampUs() > maxTsUs) {
        break;
      }
      if (s.value() > 3.0 && s.value() < min) {
        min = s.value();
      }
    }
    if (min != Double.POSITIVE_INFINITY) {
      return min;
    }
    return sampleDoubleAt(series, tsUs, fallback);
  }

  public static double maxAbsInWindowOrSample(
      List<DoubleSample> series, long minTsUs, long maxTsUs, long tsUs, double fallback) {
    if (series == null || series.isEmpty()) {
      return fallback;
    }
    int lo = 0;
    int hi = series.size() - 1;
    int start = series.size();
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      if (series.get(mid).timestampUs() >= minTsUs) {
        start = mid;
        hi = mid - 1;
      } else {
        lo = mid + 1;
      }
    }
    double max = -1.0;
    for (int i = start; i < series.size(); i++) {
      DoubleSample s = series.get(i);
      if (s.timestampUs() > maxTsUs) {
        break;
      }
      double v = Math.abs(s.value());
      if (v > max) {
        max = v;
      }
    }
    if (max >= 0.0) {
      return max;
    }
    return Math.abs(sampleDoubleAt(series, tsUs, fallback));
  }

  public static boolean sampleBooleanAt(List<BooleanSample> series, long tsUs, boolean fallback) {
    if (series == null || series.isEmpty()) {
      return fallback;
    }
    int lo = 0;
    int hi = series.size() - 1;
    int best = 0;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      long midTs = series.get(mid).timestampUs();
      if (midTs <= tsUs) {
        best = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    return series.get(best).value();
  }

  public static String sampleStringAt(List<StringSample> series, long tsUs, String fallback) {
    if (series == null || series.isEmpty()) {
      return fallback;
    }
    int lo = 0;
    int hi = series.size() - 1;
    int best = 0;
    while (lo <= hi) {
      int mid = (lo + hi) >>> 1;
      long midTs = series.get(mid).timestampUs();
      if (midTs <= tsUs) {
        best = mid;
        lo = mid + 1;
      } else {
        hi = mid - 1;
      }
    }
    return series.get(best).value();
  }

  public static double meanAbsActive(
      List<DoubleSample> series, double minThreshold, long minTsUs, long maxTsUs) {
    if (series == null || series.isEmpty()) {
      return 0.0;
    }
    double sum = 0.0;
    int count = 0;
    for (DoubleSample s : series) {
      if (s.timestampUs() < minTsUs || s.timestampUs() > maxTsUs) {
        continue;
      }
      double v = Math.abs(s.value());
      if (v >= minThreshold) {
        sum += v;
        count++;
      }
    }
    return count > 0 ? sum / count : 0.0;
  }

  public static double maxAbs(List<DoubleSample> series, long minTsUs, long maxTsUs) {
    if (series == null || series.isEmpty()) {
      return 0.0;
    }
    double max = 0.0;
    for (DoubleSample s : series) {
      if (s.timestampUs() < minTsUs || s.timestampUs() > maxTsUs) {
        continue;
      }
      double v = Math.abs(s.value());
      if (v > max) {
        max = v;
      }
    }
    return max;
  }

  public static double maxAbsOrNaN(List<DoubleSample> series, long minTsUs, long maxTsUs) {
    if (series == null || series.isEmpty()) {
      return Double.NaN;
    }
    double max = -1.0;
    for (DoubleSample s : series) {
      if (s.timestampUs() < minTsUs || s.timestampUs() > maxTsUs || !Double.isFinite(s.value())) {
        continue;
      }
      double v = Math.abs(s.value());
      if (v > max) {
        max = v;
      }
    }
    return max >= 0.0 ? max : Double.NaN;
  }

  public static double minVal(List<DoubleSample> series, long minTsUs, long maxTsUs) {
    if (series == null || series.isEmpty()) {
      return 0.0;
    }
    double min = Double.POSITIVE_INFINITY;
    for (DoubleSample s : series) {
      if (s.timestampUs() < minTsUs || s.timestampUs() > maxTsUs) {
        continue;
      }
      if (s.value() < min) {
        min = s.value();
      }
    }
    return min == Double.POSITIVE_INFINITY ? 0.0 : min;
  }

  public static double maxVal(List<DoubleSample> series, long minTsUs, long maxTsUs) {
    if (series == null || series.isEmpty()) {
      return 0.0;
    }
    double max = Double.NEGATIVE_INFINITY;
    for (DoubleSample s : series) {
      if (s.timestampUs() < minTsUs || s.timestampUs() > maxTsUs) {
        continue;
      }
      if (s.value() > max) {
        max = s.value();
      }
    }
    return max == Double.NEGATIVE_INFINITY ? 0.0 : max;
  }

  public static boolean hasInWindowSample(List<DoubleSample> samples, long minTsUs, long maxTsUs) {
    if (samples == null || samples.isEmpty()) {
      return false;
    }
    for (DoubleSample s : samples) {
      if (s.timestampUs() >= minTsUs && s.timestampUs() <= maxTsUs && Double.isFinite(s.value())) {
        return true;
      }
    }
    return false;
  }
}
