package frc.flux.processor.analysis;

import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Shared vision and odometry signal extractor for offline camera-extrinsic calibration and AprilTag
 * field-map SLAM. Parses 6-DOF {@code Vision/Camera*&#47;TagObs*} and {@code PoseObs*} scalar Euler
 * or {@code struct:Transform3d} observations plus gyro/odometry series.
 */
public final class VisionObservationExtractor {

  public static final long FIELD_SYNC_TOLERANCE_US = 5_000L;
  public static final long ODOM_SYNC_TOLERANCE_US = 50_000L;

  private static final Pattern TAG_OBS_FIELD_PATTERN =
      Pattern.compile(
          "(?:^|/)(?:RealOutputs/)?Vision/([^/]+)/(?:TagObs|PoseObs)(\\d*)/"
              + "(TagId|CamToTagX|CamToTagY|CamToTagZ|CamToTagRollRad|CamToTagPitchRad|"
              + "CamToTagYawRad|CamToTagRollDeg|CamToTagPitchDeg|CamToTagYawDeg|"
              + "Ambiguity|CamToTag\\.(?:x|y|z|qw|qx|qy|qz))$");
  private static final Pattern CAM_NAME_PATTERN =
      Pattern.compile("(?:^|/)(?:RealOutputs/)?Vision/([^/]+)/CameraName$");
  private static final Pattern CAM_COUNT_PATTERN =
      Pattern.compile("(?:^|/)(?:RealOutputs/)?Vision/([^/]+)/(?:TagObservationCount|TagCount)$");

  /** Parsed raw 6-DOF {@code Camera -> Tag} observation prior to sign/extrinsic lifting. */
  public record RawTagObservation(
      String cameraKey,
      String displayName,
      long timestampUs,
      int tagId,
      double tx,
      double ty,
      double tz,
      double rollRad,
      double pitchRad,
      double yawRad,
      double distanceMeters,
      double weight) {}

  private VisionObservationExtractor() {}

  /** Extracts camera display names logged under {@code Vision/<cam>/CameraName}. */
  public static Map<String, String> extractCameraDisplayNames(List<ParsedLog> logs) {
    Map<String, String> names = new LinkedHashMap<>();
    for (ParsedLog log : logs) {
      for (Map.Entry<String, List<StringSample>> e : log.stringSeries().entrySet()) {
        Matcher m = CAM_NAME_PATTERN.matcher(e.getKey());
        if (m.find() && !e.getValue().isEmpty()) {
          String val = e.getValue().get(e.getValue().size() - 1).value().trim();
          if (!val.isBlank()) {
            names.put(m.group(1), val);
          }
        }
      }
    }
    return names;
  }

  /** Extracts gyro or odometry heading in radians, converting degree series automatically. */
  public static List<DoubleSample> extractGyroYawRad(List<ParsedLog> logs) {
    List<DoubleSample> best = List.of();
    String[] radCandidates = {
      "Drive/GyroYawRad",
      "Drive/Gyro/YawPositionRad",
      "Gyro/YawRad",
      "Drive/Pose.rotRad",
      "Odometry/Robot.rotRad",
      "Gyro/Yaw"
    };
    for (String candidate : radCandidates) {
      List<DoubleSample> series = LogSeries.findDoubleSeriesByTopic(logs, null, candidate);
      if (series.size() > best.size()) {
        best = series;
      }
    }
    if (!best.isEmpty()) {
      double maxAbs = 0.0;
      for (DoubleSample s : best) {
        maxAbs = Math.max(maxAbs, Math.abs(s.value()));
      }
      if (maxAbs <= 2.0 * Math.PI + 1.5) {
        return best;
      }
      return toRadiansSeries(best);
    }

    for (ParsedLog log : logs) {
      for (Map.Entry<String, List<DoubleSample>> e : log.doubleSeries().entrySet()) {
        String key = e.getKey();
        if ((key.contains("Pigeon2") && key.endsWith("/Yaw"))
            || key.endsWith("Gyro/YawDeg")
            || key.endsWith("Drive/GyroYawDeg")) {
          if (!e.getValue().isEmpty()) {
            return toRadiansSeries(e.getValue());
          }
        }
      }
    }
    return List.of();
  }

  /** Extracts all valid 6-DOF {@code Camera -> Tag} observations grouped by camera key. */
  public static Map<String, List<RawTagObservation>> extractObservationsByCamera(
      List<ParsedLog> logs, boolean requireTagId, double maxAmbiguity) {
    Map<String, String> displayNames = extractCameraDisplayNames(logs);
    Map<String, Map<String, Map<String, List<DoubleSample>>>> grouped = new LinkedHashMap<>();
    Map<String, List<DoubleSample>> countByCam = new LinkedHashMap<>();

    for (ParsedLog log : logs) {
      for (Map.Entry<String, List<DoubleSample>> e : log.doubleSeries().entrySet()) {
        String topic = e.getKey();
        Matcher cm = CAM_COUNT_PATTERN.matcher(topic);
        if (cm.find()) {
          countByCam.putIfAbsent(cm.group(1), e.getValue());
        }
        Matcher m = TAG_OBS_FIELD_PATTERN.matcher(topic);
        if (!m.find()) {
          continue;
        }
        String camKey = m.group(1);
        String slotKey = m.group(2).isEmpty() ? "0" : m.group(2);
        grouped
            .computeIfAbsent(camKey, k -> new LinkedHashMap<>())
            .computeIfAbsent(slotKey, k -> new LinkedHashMap<>())
            .put(m.group(3), e.getValue());
      }
    }

    Map<String, List<RawTagObservation>> result = new LinkedHashMap<>();
    for (Map.Entry<String, Map<String, Map<String, List<DoubleSample>>>> camEntry :
        grouped.entrySet()) {
      String camKey = camEntry.getKey();
      String dispName = displayNames.getOrDefault(camKey, camKey);
      List<DoubleSample> countSeries = countByCam.getOrDefault(camKey, List.of());
      List<RawTagObservation> obsList = new ArrayList<>();

      for (Map<String, List<DoubleSample>> fields : camEntry.getValue().values()) {
        List<DoubleSample> xSeries = firstPresent(fields, "CamToTagX", "CamToTag.x");
        List<DoubleSample> ySeries = firstPresent(fields, "CamToTagY", "CamToTag.y");
        List<DoubleSample> zSeries = firstPresent(fields, "CamToTagZ", "CamToTag.z");
        if (xSeries == null || ySeries == null || zSeries == null) {
          continue;
        }
        List<DoubleSample> idSeries = fields.get("TagId");
        if (requireTagId && idSeries == null) {
          continue;
        }

        for (DoubleSample sx : xSeries) {
          long ts = sx.timestampUs();
          if (!countSeries.isEmpty()) {
            double c = sampleNearestWithin(countSeries, ts, FIELD_SYNC_TOLERANCE_US);
            if (Double.isFinite(c) && c <= 0.5) {
              continue;
            }
          }
          int tagId = -1;
          if (idSeries != null) {
            double rawId = sampleNearestWithin(idSeries, ts, FIELD_SYNC_TOLERANCE_US);
            if (!Double.isFinite(rawId)) {
              if (requireTagId) {
                continue;
              }
            } else {
              tagId = (int) Math.round(rawId);
              if (tagId < 0) {
                continue;
              }
            }
          }

          double tx = sx.value();
          double ty = sampleNearestWithin(ySeries, ts, FIELD_SYNC_TOLERANCE_US);
          double tz = sampleNearestWithin(zSeries, ts, FIELD_SYNC_TOLERANCE_US);
          if (!Double.isFinite(tx) || !Double.isFinite(ty) || !Double.isFinite(tz)) {
            continue;
          }
          double dist = Math.sqrt(tx * tx + ty * ty + tz * tz);
          if (dist < 0.05 || dist > 20.0) {
            continue;
          }
          double[] rpy = extractCamToTagRpyRad(fields, ts);
          if (rpy == null) {
            continue;
          }

          double amb = 0.05;
          if (fields.containsKey("Ambiguity")) {
            double rawAmb =
                sampleNearestWithin(fields.get("Ambiguity"), ts, FIELD_SYNC_TOLERANCE_US);
            if (Double.isFinite(rawAmb)) {
              if (rawAmb > maxAmbiguity) {
                continue;
              }
              amb = Math.max(0.01, rawAmb);
            }
          }
          double weight = 1.0 / (0.1 + amb * 4.0);
          obsList.add(
              new RawTagObservation(
                  camKey, dispName, ts, tagId, tx, ty, tz, rpy[0], rpy[1], rpy[2], dist, weight));
        }
      }

      if (!obsList.isEmpty()) {
        obsList.sort(Comparator.comparingLong(RawTagObservation::timestampUs));
        result.put(camKey, obsList);
      }
    }
    return result;
  }

  public static List<DoubleSample> findBestSeries(List<ParsedLog> logs, String... names) {
    List<DoubleSample> best = List.of();
    for (String name : names) {
      List<DoubleSample> s = LogSeries.findDoubleSeriesByTopic(logs, null, name);
      if (s.size() > best.size()) {
        best = s;
      }
    }
    return best;
  }

  public static double sampleNearestWithin(
      List<DoubleSample> series, long targetUs, long maxDeltaUs) {
    if (series == null || series.isEmpty()) {
      return Double.NaN;
    }
    int lo = 0;
    int hi = series.size() - 1;
    while (lo < hi) {
      int mid = (lo + hi) >>> 1;
      if (series.get(mid).timestampUs() < targetUs) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    DoubleSample best = series.get(lo);
    long bestDelta = Math.abs(best.timestampUs() - targetUs);
    if (lo > 0) {
      DoubleSample prev = series.get(lo - 1);
      long prevDelta = Math.abs(prev.timestampUs() - targetUs);
      if (prevDelta < bestDelta) {
        best = prev;
        bestDelta = prevDelta;
      }
    }
    return bestDelta <= maxDeltaUs ? best.value() : Double.NaN;
  }

  public static double interpolateLinear(
      List<DoubleSample> series, long targetUs, long maxDeltaUs) {
    if (series == null || series.isEmpty()) {
      return Double.NaN;
    }
    int lo = lowerBound(series, targetUs);
    DoubleSample cur = series.get(lo);
    if (cur.timestampUs() == targetUs || lo == 0) {
      return Math.abs(cur.timestampUs() - targetUs) <= maxDeltaUs ? cur.value() : Double.NaN;
    }
    DoubleSample prev = series.get(lo - 1);
    long span = cur.timestampUs() - prev.timestampUs();
    if (span <= 0
        || (targetUs - prev.timestampUs()) > maxDeltaUs
        || (cur.timestampUs() - targetUs) > maxDeltaUs) {
      return sampleNearestWithin(series, targetUs, maxDeltaUs);
    }
    double alpha = (double) (targetUs - prev.timestampUs()) / (double) span;
    return prev.value() + alpha * (cur.value() - prev.value());
  }

  public static double interpolateAngleRad(
      List<DoubleSample> series, long targetUs, long maxDeltaUs) {
    if (series == null || series.isEmpty()) {
      return Double.NaN;
    }
    int lo = lowerBound(series, targetUs);
    DoubleSample cur = series.get(lo);
    if (cur.timestampUs() == targetUs || lo == 0) {
      return Math.abs(cur.timestampUs() - targetUs) <= maxDeltaUs ? cur.value() : Double.NaN;
    }
    DoubleSample prev = series.get(lo - 1);
    long span = cur.timestampUs() - prev.timestampUs();
    if (span <= 0
        || (targetUs - prev.timestampUs()) > maxDeltaUs
        || (cur.timestampUs() - targetUs) > maxDeltaUs) {
      return sampleNearestWithin(series, targetUs, maxDeltaUs);
    }
    double alpha = (double) (targetUs - prev.timestampUs()) / (double) span;
    double delta = Se3Math.wrapAngleRad(cur.value() - prev.value());
    return Se3Math.wrapAngleRad(prev.value() + alpha * delta);
  }

  private static double[] extractCamToTagRpyRad(Map<String, List<DoubleSample>> fields, long ts) {
    if (fields.containsKey("CamToTagRollRad")
        && fields.containsKey("CamToTagPitchRad")
        && fields.containsKey("CamToTagYawRad")) {
      double r = sampleNearestWithin(fields.get("CamToTagRollRad"), ts, FIELD_SYNC_TOLERANCE_US);
      double p = sampleNearestWithin(fields.get("CamToTagPitchRad"), ts, FIELD_SYNC_TOLERANCE_US);
      double y = sampleNearestWithin(fields.get("CamToTagYawRad"), ts, FIELD_SYNC_TOLERANCE_US);
      if (Double.isFinite(r) && Double.isFinite(p) && Double.isFinite(y)) {
        return new double[] {r, p, y};
      }
    }
    if (fields.containsKey("CamToTagRollDeg")
        && fields.containsKey("CamToTagPitchDeg")
        && fields.containsKey("CamToTagYawDeg")) {
      double r = sampleNearestWithin(fields.get("CamToTagRollDeg"), ts, FIELD_SYNC_TOLERANCE_US);
      double p = sampleNearestWithin(fields.get("CamToTagPitchDeg"), ts, FIELD_SYNC_TOLERANCE_US);
      double y = sampleNearestWithin(fields.get("CamToTagYawDeg"), ts, FIELD_SYNC_TOLERANCE_US);
      if (Double.isFinite(r) && Double.isFinite(p) && Double.isFinite(y)) {
        return new double[] {Math.toRadians(r), Math.toRadians(p), Math.toRadians(y)};
      }
    }
    if (fields.containsKey("CamToTag.qw")
        && fields.containsKey("CamToTag.qx")
        && fields.containsKey("CamToTag.qy")
        && fields.containsKey("CamToTag.qz")) {
      double qw = sampleNearestWithin(fields.get("CamToTag.qw"), ts, FIELD_SYNC_TOLERANCE_US);
      double qx = sampleNearestWithin(fields.get("CamToTag.qx"), ts, FIELD_SYNC_TOLERANCE_US);
      double qy = sampleNearestWithin(fields.get("CamToTag.qy"), ts, FIELD_SYNC_TOLERANCE_US);
      double qz = sampleNearestWithin(fields.get("CamToTag.qz"), ts, FIELD_SYNC_TOLERANCE_US);
      if (Double.isFinite(qw)
          && Double.isFinite(qx)
          && Double.isFinite(qy)
          && Double.isFinite(qz)) {
        return Se3Math.toEulerZyx(Se3Math.fromQuaternion(qw, qx, qy, qz));
      }
    }
    return null;
  }

  private static List<DoubleSample> firstPresent(
      Map<String, List<DoubleSample>> map, String k1, String k2) {
    return map.containsKey(k1) ? map.get(k1) : map.get(k2);
  }

  private static List<DoubleSample> toRadiansSeries(List<DoubleSample> degSeries) {
    List<DoubleSample> converted = new ArrayList<>(degSeries.size());
    for (DoubleSample s : degSeries) {
      converted.add(new DoubleSample(s.timestampUs(), Math.toRadians(s.value())));
    }
    return converted;
  }

  private static int lowerBound(List<DoubleSample> series, long targetUs) {
    int lo = 0;
    int hi = series.size() - 1;
    while (lo < hi) {
      int mid = (lo + hi) >>> 1;
      if (series.get(mid).timestampUs() < targetUs) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    return lo;
  }
}
