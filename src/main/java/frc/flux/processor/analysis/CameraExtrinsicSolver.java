package frc.flux.processor.analysis;

import frc.flux.processor.analysis.VisionObservationExtractor.RawTagObservation;
import frc.flux.processor.ingest.RunBundleReader;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxWpiLogCodec;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Offline {@code .wpilog} 6-DOF robot-to-camera extrinsic solver ({@code --solve-cameras}) using
 * 4-heading / 360-degree spin-in-place observations facing one flat wall AprilTag at {@code
 * --tag-dist} with lens height {@code --lens-z}. Detects hand-cover occlusion windows ({@code >=
 * 1.0 s}), corrects WPILib NWU pitch/yaw sign inversions ({@code -Pitch} = up, {@code +Pitch} =
 * down), and writes strictly validated {@code cameras.csv}.
 */
public final class CameraExtrinsicSolver {

  private static final double MIN_OCCLUSION_DURATION_SEC = 1.0;
  private static final double MAX_STATIONARY_YAW_DRIFT_RAD = Math.toRadians(15.0);
  private static final Pattern TRAILING_DIGITS = Pattern.compile("(\\d+)$");

  /** Detected stationary hand-cover occlusion window identifying a physical camera lens. */
  public record OcclusionWindow(
      String cameraKey, double startSec, double endSec, double durationSec) {}

  /** Solved 6-DOF camera mount transform and fit diagnostics for one physical camera. */
  public record SolvedCamera(
      String cameraKey,
      String cameraName,
      int portIndex,
      int occlusionOrder,
      int observationCount,
      double xMeters,
      double yMeters,
      double zMeters,
      double rollDeg,
      double pitchDeg,
      double yawDeg,
      double stdDevScalar,
      double translationRmsMeters,
      double rotationRmsDeg,
      List<OcclusionWindow> occlusions) {
    public SolvedCamera {
      occlusions = occlusions == null ? List.of() : List.copyOf(occlusions);
    }
  }

  /** Complete camera-extrinsic calibration result including validated {@code cameras.csv}. */
  public record CalibrationResult(
      String robotProfile,
      double lensZMeters,
      double tagDistMeters,
      double estimatedTagZMeters,
      boolean pitchSignInverted,
      boolean yawSignInverted,
      double meanTranslationRmsMeters,
      double meanRotationRmsDeg,
      List<SolvedCamera> cameras,
      String camerasCsvContent,
      Path outputCsvPath) {
    public CalibrationResult {
      cameras = cameras == null ? List.of() : List.copyOf(cameras);
    }
  }

  record SpinObs(RawTagObservation raw, double gyroYawRad) {}

  record CameraEstimate(
      String cameraKey,
      double x,
      double y,
      double z,
      double[][] r,
      double estTagZ,
      double transRmsMeters,
      double rotRmsRad,
      int count) {}

  record HypothesisFit(
      int sPitch,
      int sYaw,
      double score,
      double estimatedTagZ,
      Map<String, CameraEstimate> perCamera) {}

  private CameraExtrinsicSolver() {}

  /**
   * Solves camera extrinsics from a run directory or {@code .zip} bundle and writes a strictly
   * validated {@code cameras.csv} into {@code outputDir}. ZIP archives extract into a temporary
   * directory deleted in {@code finally}.
   */
  public static CalibrationResult solveFromPath(
      Path inputPath, double lensZMeters, double tagDistMeters, Path outputDir, String robotProfile)
      throws IOException {
    if (inputPath == null || !Files.exists(inputPath)) {
      throw new IllegalArgumentException("Spin run input path does not exist: " + inputPath);
    }
    validatePhysicalArgs(lensZMeters, tagDistMeters);

    Path tempExtractDir = null;
    try {
      Path workingRoot = inputPath;
      boolean inputWasZip =
          Files.isRegularFile(inputPath)
              && inputPath.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".zip");
      if (inputWasZip) {
        tempExtractDir = Files.createTempDirectory("flux-cam-solve-");
        RunBundleReader.extractZipArchive(inputPath, tempExtractDir);
        workingRoot = tempExtractDir;
      }

      List<Path> wpilogs = RunBundleReader.discoverWpilogFiles(workingRoot, null);
      if (wpilogs.isEmpty()) {
        throw new IOException("No .wpilog files found under: " + inputPath);
      }
      List<ParsedLog> logs = new ArrayList<>();
      for (Path p : wpilogs) {
        logs.add(FluxWpiLogCodec.read(p));
      }

      String effectiveRobot = resolveRobotProfileName(logs, robotProfile);
      Path resolvedOutDir =
          outputDir != null
              ? outputDir
              : (inputWasZip ? Files.createTempDirectory("flux-cam-out-") : workingRoot);
      Files.createDirectories(resolvedOutDir);

      CalibrationResult solved = solve(logs, lensZMeters, tagDistMeters, effectiveRobot);
      Path csvPath = resolvedOutDir.resolve("cameras.csv");
      Files.writeString(csvPath, solved.camerasCsvContent(), StandardCharsets.UTF_8);
      return new CalibrationResult(
          solved.robotProfile(),
          solved.lensZMeters(),
          solved.tagDistMeters(),
          solved.estimatedTagZMeters(),
          solved.pitchSignInverted(),
          solved.yawSignInverted(),
          solved.meanTranslationRmsMeters(),
          solved.meanRotationRmsDeg(),
          solved.cameras(),
          solved.camerasCsvContent(),
          csvPath);
    } finally {
      RunBundleReader.deleteDirectoryRecursively(tempExtractDir);
    }
  }

  /** Pure I/O-free solver operating directly on parsed {@code .wpilog} series. */
  public static CalibrationResult solve(
      List<ParsedLog> logs, double lensZMeters, double tagDistMeters, String robotProfile) {
    validatePhysicalArgs(lensZMeters, tagDistMeters);
    if (logs == null || logs.isEmpty()) {
      throw new IllegalArgumentException("No parsed logs supplied to CameraExtrinsicSolver.");
    }

    String effectiveRobot = resolveRobotProfileName(logs, robotProfile);
    List<DoubleSample> gyroYawRad = VisionObservationExtractor.extractGyroYawRad(logs);
    if (gyroYawRad.isEmpty()) {
      throw new IllegalArgumentException(
          "No gyro/odometry heading series found (expected Drive/Pose, Drive/GyroYawRad, or"
              + " Gyro/Yaw).");
    }

    Map<String, List<RawTagObservation>> rawByCam =
        VisionObservationExtractor.extractObservationsByCamera(logs, false, 0.35);
    Map<String, List<SpinObs>> obsByCamera = new LinkedHashMap<>();
    Map<String, String> displayNames = new LinkedHashMap<>();
    for (Map.Entry<String, List<RawTagObservation>> e : rawByCam.entrySet()) {
      List<SpinObs> synced = new ArrayList<>();
      for (RawTagObservation obs : e.getValue()) {
        double psi =
            VisionObservationExtractor.interpolateAngleRad(
                gyroYawRad, obs.timestampUs(), VisionObservationExtractor.ODOM_SYNC_TOLERANCE_US);
        if (Double.isFinite(psi)) {
          synced.add(new SpinObs(obs, psi));
          displayNames.putIfAbsent(e.getKey(), obs.displayName());
        }
      }
      if (!synced.isEmpty()) {
        obsByCamera.put(e.getKey(), synced);
      }
    }
    if (obsByCamera.isEmpty()) {
      throw new IllegalArgumentException(
          "No gyro-aligned 6-DOF Vision/Camera*/TagObs* CamToTag observations found.");
    }

    Map<String, List<OcclusionWindow>> occlusionsByCamera = new LinkedHashMap<>();
    for (Map.Entry<String, List<SpinObs>> e : obsByCamera.entrySet()) {
      occlusionsByCamera.put(
          e.getKey(), detectHandCoverOcclusions(e.getKey(), e.getValue(), gyroYawRad));
    }

    int[][] signCandidates = {{1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
    HypothesisFit bestFit = null;
    for (int[] signs : signCandidates) {
      HypothesisFit fit =
          evaluateSignHypothesis(obsByCamera, lensZMeters, tagDistMeters, signs[0], signs[1]);
      if (bestFit == null || fit.score() < bestFit.score()) {
        bestFit = fit;
      }
    }
    HypothesisFit refined =
        CameraExtrinsicRefiner.refineWithGaussNewton(
            obsByCamera, bestFit, lensZMeters, tagDistMeters);

    List<String> orderedKeys = orderCameras(obsByCamera.keySet(), occlusionsByCamera);
    Map<String, Integer> portAssignments = assignUniquePorts(orderedKeys, occlusionsByCamera);
    Map<String, Integer> occlusionRank = computeOcclusionOrder(orderedKeys, occlusionsByCamera);

    List<SolvedCamera> solvedCameras = new ArrayList<>();
    double sumTransRms = 0.0;
    double sumRotRmsDeg = 0.0;
    for (String camKey : orderedKeys) {
      CameraEstimate est = refined.perCamera().get(camKey);
      if (est == null) {
        continue;
      }
      double[] euler = Se3Math.toEulerZyx(est.r());
      double rotRmsDeg = Math.toDegrees(est.rotRmsRad());
      double stdDevScalar = Se3Math.clamp(1.0 + est.transRmsMeters() * 15.0, 1.00, 2.50);
      solvedCameras.add(
          new SolvedCamera(
              camKey,
              displayNames.getOrDefault(camKey, camKey),
              portAssignments.getOrDefault(camKey, solvedCameras.size()),
              occlusionRank.getOrDefault(camKey, -1),
              est.count(),
              est.x(),
              est.y(),
              est.z(),
              Se3Math.wrapAngleDeg(Math.toDegrees(euler[0])),
              Se3Math.wrapAngleDeg(Math.toDegrees(euler[1])),
              Se3Math.wrapAngleDeg(Math.toDegrees(euler[2])),
              stdDevScalar,
              est.transRmsMeters(),
              rotRmsDeg,
              occlusionsByCamera.getOrDefault(camKey, List.of())));
      sumTransRms += est.transRmsMeters();
      sumRotRmsDeg += rotRmsDeg;
    }

    String csv = buildAndValidateCamerasCsv(effectiveRobot, solvedCameras);
    int n = Math.max(1, solvedCameras.size());
    return new CalibrationResult(
        effectiveRobot,
        lensZMeters,
        tagDistMeters,
        refined.estimatedTagZ(),
        refined.sPitch() < 0,
        refined.sYaw() < 0,
        sumTransRms / n,
        sumRotRmsDeg / n,
        solvedCameras,
        csv,
        null);
  }

  private static void validatePhysicalArgs(double lensZMeters, double tagDistMeters) {
    if (!Double.isFinite(lensZMeters) || lensZMeters <= 0.0 || lensZMeters > 3.0) {
      throw new IllegalArgumentException(
          "--lens-z must be finite and in (0.0, 3.0] meters (got " + lensZMeters + ").");
    }
    if (!Double.isFinite(tagDistMeters) || tagDistMeters <= 0.2 || tagDistMeters > 20.0) {
      throw new IllegalArgumentException(
          "--tag-dist must be finite and in (0.2, 20.0] meters (got " + tagDistMeters + ").");
    }
  }

  private static String resolveRobotProfileName(List<ParsedLog> logs, String requested) {
    if (requested != null && !requested.isBlank() && !"AUTO".equalsIgnoreCase(requested)) {
      return requested.trim().toUpperCase(Locale.ROOT);
    }
    for (ParsedLog log : logs) {
      for (Map.Entry<String, List<StringSample>> e : log.stringSeries().entrySet()) {
        String key = e.getKey();
        if (key.endsWith("FluxFig/RobotProfile")
            || key.endsWith("FluxFig/ActiveProfile")
            || key.endsWith("RobotIdentity/Profile")) {
          List<StringSample> list = e.getValue();
          if (!list.isEmpty() && !list.get(list.size() - 1).value().isBlank()) {
            return list.get(list.size() - 1).value().trim().toUpperCase(Locale.ROOT);
          }
        }
      }
    }
    return "COMP_2027";
  }

  private static List<OcclusionWindow> detectHandCoverOcclusions(
      String cameraKey, List<SpinObs> obs, List<DoubleSample> gyroYawRad) {
    List<OcclusionWindow> windows = new ArrayList<>();
    if (obs.size() < 2) {
      return windows;
    }
    long t0 = obs.get(0).raw().timestampUs();
    for (int i = 0; i < obs.size() - 1; i++) {
      long tsA = obs.get(i).raw().timestampUs();
      long tsB = obs.get(i + 1).raw().timestampUs();
      double gapSec = (tsB - tsA) / 1_000_000.0;
      if (gapSec < MIN_OCCLUSION_DURATION_SEC) {
        continue;
      }
      double startYaw = obs.get(i).gyroYawRad();
      double maxYawDrift = Math.abs(Se3Math.wrapAngleRad(obs.get(i + 1).gyroYawRad() - startYaw));
      for (DoubleSample g : gyroYawRad) {
        if (g.timestampUs() < tsA) {
          continue;
        }
        if (g.timestampUs() > tsB) {
          break;
        }
        maxYawDrift = Math.max(maxYawDrift, Math.abs(Se3Math.wrapAngleRad(g.value() - startYaw)));
      }
      if (maxYawDrift <= MAX_STATIONARY_YAW_DRIFT_RAD) {
        windows.add(
            new OcclusionWindow(
                cameraKey, (tsA - t0) / 1_000_000.0, (tsB - t0) / 1_000_000.0, gapSec));
      }
    }
    return windows;
  }

  private static HypothesisFit evaluateSignHypothesis(
      Map<String, List<SpinObs>> obsByCamera,
      double lensZMeters,
      double tagDistMeters,
      int sPitch,
      int sYaw) {
    Map<String, CameraEstimate> estimates = new LinkedHashMap<>();
    double sumTagZWeight = 0.0;
    double sumTagZ = 0.0;

    for (Map.Entry<String, List<SpinObs>> e : obsByCamera.entrySet()) {
      String camKey = e.getKey();
      List<SpinObs> list = e.getValue();
      double[][] rAccum = new double[3][3];
      for (SpinObs s : list) {
        RawTagObservation obs = s.raw();
        double[][] rCt =
            Se3Math.fromEulerZyx(obs.rollRad(), sPitch * obs.pitchRad(), sYaw * obs.yawRad());
        double[][] rCam =
            Se3Math.matMul(
                Se3Math.fromEulerZyx(0.0, 0.0, Math.PI - s.gyroYawRad()), Se3Math.transpose(rCt));
        for (int r = 0; r < 3; r++) {
          for (int c = 0; c < 3; c++) {
            rAccum[r][c] += obs.weight() * rCam[r][c];
          }
        }
      }
      double[][] rMean = Se3Math.projectToSo3(rAccum);

      double wSum = 0.0;
      double xSum = 0.0;
      double ySum = 0.0;
      double zTagSum = 0.0;
      double rotSqSum = 0.0;
      double[] xs = new double[list.size()];
      double[] ys = new double[list.size()];
      double[] zTags = new double[list.size()];

      for (int i = 0; i < list.size(); i++) {
        SpinObs s = list.get(i);
        RawTagObservation obs = s.raw();
        double[][] rCt =
            Se3Math.fromEulerZyx(obs.rollRad(), sPitch * obs.pitchRad(), sYaw * obs.yawRad());
        double[][] rCamObs =
            Se3Math.matMul(
                Se3Math.fromEulerZyx(0.0, 0.0, Math.PI - s.gyroYawRad()), Se3Math.transpose(rCt));
        double rotErr = Se3Math.rotationErrorRad(rMean, rCamObs);
        rotSqSum += obs.weight() * rotErr * rotErr;

        double[] v = Se3Math.matVec(rMean, obs.tx(), obs.ty(), obs.tz());
        xs[i] = tagDistMeters * Math.cos(s.gyroYawRad()) - v[0];
        ys[i] = -tagDistMeters * Math.sin(s.gyroYawRad()) - v[1];
        zTags[i] = lensZMeters + v[2];
        wSum += obs.weight();
        xSum += obs.weight() * xs[i];
        ySum += obs.weight() * ys[i];
        zTagSum += obs.weight() * zTags[i];
      }

      double xMean = xSum / wSum;
      double yMean = ySum / wSum;
      double zTagMean = zTagSum / wSum;
      double transSqSum = 0.0;
      for (int i = 0; i < list.size(); i++) {
        double dx = xs[i] - xMean;
        double dy = ys[i] - yMean;
        double dz = zTags[i] - zTagMean;
        transSqSum += list.get(i).raw().weight() * (dx * dx + dy * dy + dz * dz);
      }

      estimates.put(
          camKey,
          new CameraEstimate(
              camKey,
              xMean,
              yMean,
              lensZMeters,
              rMean,
              zTagMean,
              Math.sqrt(transSqSum / wSum),
              Math.sqrt(rotSqSum / wSum),
              list.size()));
      sumTagZ += wSum * zTagMean;
      sumTagZWeight += wSum;
    }

    double globalTagZ = sumTagZWeight > 0.0 ? sumTagZ / sumTagZWeight : 1.0;
    double meanRotSq = 0.0;
    double meanTransSq = 0.0;
    double zSpreadSq = 0.0;
    double penalty = (globalTagZ < 0.05 || globalTagZ > 3.5) ? 10.0 : 0.0;
    for (CameraEstimate est : estimates.values()) {
      meanRotSq += est.rotRmsRad() * est.rotRmsRad();
      meanTransSq += est.transRmsMeters() * est.transRmsMeters();
      double dz = est.estTagZ() - globalTagZ;
      zSpreadSq += dz * dz;
      if (Math.abs(est.x()) > 1.5 || Math.abs(est.y()) > 1.5) {
        penalty += 10.0;
      }
    }
    int n = Math.max(1, estimates.size());
    double score =
        (meanRotSq / n) * 4.0
            + (meanTransSq / n) * 100.0
            + (zSpreadSq / n) * 100.0
            + penalty
            + ((sPitch == 1 && sYaw == 1) ? 0.0 : 1e-6);
    return new HypothesisFit(sPitch, sYaw, score, globalTagZ, estimates);
  }

  private static List<String> orderCameras(
      Set<String> camKeys, Map<String, List<OcclusionWindow>> occlusions) {
    List<String> list = new ArrayList<>(camKeys);
    list.sort(
        Comparator.comparingDouble((String k) -> {
              List<OcclusionWindow> w = occlusions.getOrDefault(k, List.of());
              return w.isEmpty() ? Double.POSITIVE_INFINITY : w.get(0).startSec();
            })
            .thenComparing(k -> k));
    return list;
  }

  private static Map<String, Integer> computeOcclusionOrder(
      List<String> orderedKeys, Map<String, List<OcclusionWindow>> occlusions) {
    Map<String, Integer> rank = new LinkedHashMap<>();
    int idx = 0;
    for (String key : orderedKeys) {
      rank.put(key, occlusions.getOrDefault(key, List.of()).isEmpty() ? -1 : idx++);
    }
    return rank;
  }

  private static Map<String, Integer> assignUniquePorts(
      List<String> orderedKeys, Map<String, List<OcclusionWindow>> occlusions) {
    Map<String, Integer> assigned = new LinkedHashMap<>();
    boolean anyOcclusion =
        orderedKeys.stream().anyMatch(k -> !occlusions.getOrDefault(k, List.of()).isEmpty());
    if (anyOcclusion) {
      int port = 0;
      for (String k : orderedKeys) {
        assigned.put(k, port++);
      }
      return assigned;
    }
    Set<Integer> used = new LinkedHashSet<>();
    for (String k : orderedKeys) {
      Matcher m = TRAILING_DIGITS.matcher(k);
      if (m.find()) {
        int parsed = Integer.parseInt(m.group(1));
        if (parsed >= 0 && parsed <= 3 && used.add(parsed)) {
          assigned.put(k, parsed);
        }
      }
    }
    int next = 0;
    for (String k : orderedKeys) {
      if (!assigned.containsKey(k)) {
        while (used.contains(next)) {
          next++;
        }
        used.add(next);
        assigned.put(k, next);
      }
    }
    return assigned;
  }

  private static String buildAndValidateCamerasCsv(
      String robotProfile, List<SolvedCamera> cameras) {
    StringBuilder sb = new StringBuilder();
    sb.append(
        "robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar\n");
    for (SolvedCamera cam : cameras) {
      sb.append(
          String.format(
              Locale.US,
              "%s,%s,%d,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f%n",
              robotProfile,
              cam.cameraName(),
              cam.portIndex(),
              cam.xMeters(),
              cam.yMeters(),
              cam.zMeters(),
              cam.rollDeg(),
              cam.pitchDeg(),
              cam.yawDeg(),
              cam.stdDevScalar()));
    }
    String csv = sb.toString();
    String controller = cameras.size() <= 4 ? "SYSTEMCORE_2027" : "ROBORIO_2027";
    String paramsCsv =
        "key,DEFAULT,"
            + robotProfile
            + "\ncontrollerProfile,"
            + controller
            + ","
            + controller
            + "\n";
    FluxFig.fromCsvMap(Map.of("parameters.csv", paramsCsv, "cameras.csv", csv), robotProfile)
        .validateStrict();
    return csv;
  }
}
