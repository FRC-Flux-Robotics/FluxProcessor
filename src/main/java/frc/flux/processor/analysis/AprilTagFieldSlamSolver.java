package frc.flux.processor.analysis;

import frc.flux.processor.analysis.Se3Math.Se3;
import frc.flux.processor.analysis.VisionObservationExtractor.RawTagObservation;
import frc.flux.processor.ingest.RunBundleReader;
import frc.flux.processor.model.RobotProfile;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxWpiLogCodec;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Deque;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Offline deterministic SE(3) pose-graph / Levenberg-Marquardt AprilTag field-map SLAM solver
 * ({@code --solve-field-map}) for unknown shop/practice rooms. Fuses logged 6-DOF {@code Camera ->
 * Tag} transforms, 250 Hz odometry relative-pose priors, and a gravity {@code Roll = 0} prior while
 * anchoring {@code --anchor-tag}. Fails closed when {@code --check-dist} residual reaches {@code >=
 * 0.03 m}, computes custom carpet bounds, and validates {@code apriltags.csv} with {@link FluxFig}.
 */
public final class AprilTagFieldSlamSolver {

  public static final double MAX_CHECK_DIST_ERROR_METERS = 0.03;
  private static final double CARPET_MARGIN_METERS = 0.50;
  private static final int MAX_KEYFRAMES = 96;
  private static final Pattern CHECK_DIST_PATTERN =
      Pattern.compile("^\\s*(\\d+)\\s*[:\\-]\\s*(\\d+)\\s*=\\s*([0-9]+(?:\\.[0-9]+)?)\\s*$");

  /** Parsed {@code --check-dist idA:idB=meters} tape-measure verification constraint. */
  public record CheckDistanceSpec(int tagIdA, int tagIdB, double expectedMeters) {
    public static CheckDistanceSpec parse(String raw) {
      if (raw == null || raw.isBlank()) {
        throw new IllegalArgumentException(
            "Missing --check-dist specification (expected format: <idA>:<idB>=<meters>).");
      }
      Matcher m = CHECK_DIST_PATTERN.matcher(raw);
      if (!m.matches()) {
        throw new IllegalArgumentException(
            "Invalid --check-dist '" + raw + "' (expected format: <idA>:<idB>=<meters>).");
      }
      int a = Integer.parseInt(m.group(1));
      int b = Integer.parseInt(m.group(2));
      double dist = Double.parseDouble(m.group(3));
      if (a == b || !Double.isFinite(dist) || dist <= 0.05 || dist > 50.0) {
        throw new IllegalArgumentException(
            "Invalid --check-dist '" + raw + "': distinct tag IDs and positive distance required.");
      }
      return new CheckDistanceSpec(a, b, dist);
    }
  }

  /** Solved planar robot trajectory point in the anchored field frame. */
  public record TrajectoryPose(
      double timestampSec, double xMeters, double yMeters, double yawRad) {}

  /** Custom shop/practice carpet envelope derived from solved tags and robot trajectory. */
  public record CarpetBounds(
      double shopMinX,
      double shopMaxX,
      double shopMinY,
      double shopMaxY,
      double fieldLengthMeters,
      double fieldWidthMeters) {}

  /** Complete unknown-field SLAM solution and verification metrics. */
  public record SlamResult(
      int anchorTagId,
      CheckDistanceSpec checkSpec,
      double solvedCheckDistanceMeters,
      double checkDistanceErrorMeters,
      double translationRmsMeters,
      double rotationRmsDeg,
      int keyframeCount,
      int observationCount,
      CarpetBounds carpetBounds,
      List<AprilTagSpec> aprilTags,
      List<TrajectoryPose> trajectory,
      String aprilTagsCsvContent,
      Path aprilTagsCsvPath) {
    public SlamResult {
      aprilTags = aprilTags == null ? List.of() : List.copyOf(aprilTags);
      trajectory = trajectory == null ? List.of() : List.copyOf(trajectory);
    }
  }

  record RobotToTagObs(
      long timestampUs, int tagId, Se3 robotToTag, double weight, double distanceMeters) {}

  record PlanarPose(double x, double y, double yaw) {}

  record Keyframe(long timestampUs, PlanarPose rawOdom, List<RobotToTagObs> observations) {}

  record OdomEdge(
      int fromIdx, int toIdx, double dx, double dy, double dYaw, double sigmaXy, double sigmaYaw) {}

  private AprilTagFieldSlamSolver() {}

  /**
   * Solves an unknown-field AprilTag layout from a survey directory or {@code .zip} bundle and
   * writes validated {@code apriltags.csv} into {@code outputDir}. ZIP archives extract into a
   * temporary directory deleted in {@code finally}.
   */
  public static SlamResult solveFromPath(
      Path inputPath,
      int anchorTagId,
      CheckDistanceSpec checkSpec,
      Path camerasCsvPath,
      Path outputDir,
      String robotProfile)
      throws IOException {
    if (inputPath == null || !Files.exists(inputPath)) {
      throw new IllegalArgumentException("Survey run input path does not exist: " + inputPath);
    }
    if (anchorTagId < 0) {
      throw new IllegalArgumentException("--anchor-tag must be >= 0 (got " + anchorTagId + ").");
    }

    Path tempExtractDir = null;
    try {
      Path workingRoot = inputPath;
      boolean inputWasZip =
          Files.isRegularFile(inputPath)
              && inputPath.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".zip");
      if (inputWasZip) {
        tempExtractDir = Files.createTempDirectory("flux-slam-solve-");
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

      Map<String, Se3> cameraExtrinsics =
          loadCameraExtrinsics(camerasCsvPath, workingRoot, logs, robotProfile);
      SlamResult solved = solve(logs, anchorTagId, checkSpec, cameraExtrinsics);

      Path resolvedOut =
          outputDir != null
              ? outputDir
              : (inputWasZip ? Files.createTempDirectory("flux-slam-out-") : workingRoot);
      Files.createDirectories(resolvedOut);
      Path csvPath = resolvedOut.resolve("apriltags.csv");
      Files.writeString(csvPath, solved.aprilTagsCsvContent(), StandardCharsets.UTF_8);

      return new SlamResult(
          solved.anchorTagId(),
          solved.checkSpec(),
          solved.solvedCheckDistanceMeters(),
          solved.checkDistanceErrorMeters(),
          solved.translationRmsMeters(),
          solved.rotationRmsDeg(),
          solved.keyframeCount(),
          solved.observationCount(),
          solved.carpetBounds(),
          solved.aprilTags(),
          solved.trajectory(),
          solved.aprilTagsCsvContent(),
          csvPath);
    } finally {
      RunBundleReader.deleteDirectoryRecursively(tempExtractDir);
    }
  }

  /** Pure I/O-free SE(3) pose-graph SLAM solver over parsed {@code .wpilog} observations. */
  public static SlamResult solve(
      List<ParsedLog> logs,
      int anchorTagId,
      CheckDistanceSpec checkSpec,
      Map<String, Se3> cameraExtrinsics) {
    if (logs == null || logs.isEmpty()) {
      throw new IllegalArgumentException("No parsed logs supplied to AprilTagFieldSlamSolver.");
    }
    if (anchorTagId < 0) {
      throw new IllegalArgumentException("--anchor-tag must be >= 0 (got " + anchorTagId + ").");
    }
    if (checkSpec == null) {
      throw new IllegalArgumentException("Missing --check-dist constraint.");
    }

    List<DoubleSample> odomX =
        VisionObservationExtractor.findBestSeries(logs, "Drive/Pose.x", "Odometry/Robot.x");
    List<DoubleSample> odomY =
        VisionObservationExtractor.findBestSeries(logs, "Drive/Pose.y", "Odometry/Robot.y");
    List<DoubleSample> odomYaw = VisionObservationExtractor.extractGyroYawRad(logs);
    if (odomX.isEmpty() || odomY.isEmpty() || odomYaw.isEmpty()) {
      throw new IllegalArgumentException(
          "Missing odometry pose series (expected Drive/Pose or Odometry/Robot + gyro yaw).");
    }

    Map<Long, List<RobotToTagObs>> obsByTimestamp = liftObservations(logs, cameraExtrinsics);
    if (obsByTimestamp.isEmpty()) {
      throw new IllegalArgumentException("No valid Vision/Camera*/TagObs* observations found.");
    }

    List<Keyframe> keyframes = buildKeyframes(obsByTimestamp, odomX, odomY, odomYaw);
    if (keyframes.isEmpty()) {
      throw new IllegalArgumentException("No odometry-aligned keyframes could be constructed.");
    }

    List<Integer> tagIds = collectSortedTagIds(keyframes);
    Map<Integer, Integer> tagIndexById = new LinkedHashMap<>();
    for (int i = 0; i < tagIds.size(); i++) {
      tagIndexById.put(tagIds.get(i), i);
    }
    Integer anchorIdx = tagIndexById.get(anchorTagId);
    if (anchorIdx == null) {
      throw new IllegalArgumentException(
          "Anchor tag ID " + anchorTagId + " was never observed in the survey log.");
    }
    if (!tagIndexById.containsKey(checkSpec.tagIdA())
        || !tagIndexById.containsKey(checkSpec.tagIdB())) {
      throw new IllegalArgumentException(
          "Check-distance tags "
              + checkSpec.tagIdA()
              + "/"
              + checkSpec.tagIdB()
              + " were not observed in the survey log (observed="
              + tagIds
              + ").");
    }

    List<OdomEdge> odomEdges = buildOdomEdges(keyframes);
    PlanarPose[] robotPoses = new PlanarPose[keyframes.size()];
    Se3[] tagPoses = new Se3[tagIds.size()];
    initializeGraphBfs(keyframes, odomEdges, tagIndexById, anchorIdx, robotPoses, tagPoses);
    AprilTagSlamOptimizer.optimizeLevenbergMarquardt(
        keyframes, odomEdges, tagIndexById, anchorIdx, robotPoses, tagPoses);

    Se3 tagA = tagPoses[tagIndexById.get(checkSpec.tagIdA())];
    Se3 tagB = tagPoses[tagIndexById.get(checkSpec.tagIdB())];
    double solvedCheckDist =
        Math.sqrt(
            Math.pow(tagA.x() - tagB.x(), 2)
                + Math.pow(tagA.y() - tagB.y(), 2)
                + Math.pow(tagA.z() - tagB.z(), 2));
    double checkErr = Math.abs(solvedCheckDist - checkSpec.expectedMeters());
    if (checkErr >= MAX_CHECK_DIST_ERROR_METERS) {
      throw new IllegalArgumentException(
          String.format(
              Locale.US,
              "Check-distance verification FAILED for tags %d:%d — solved=%.4f m vs expected=%.4f m"
                  + " (error=%.1f cm >= 3.0 cm threshold).",
              checkSpec.tagIdA(),
              checkSpec.tagIdB(),
              solvedCheckDist,
              checkSpec.expectedMeters(),
              checkErr * 100.0));
    }

    List<AprilTagSpec> solvedTags = new ArrayList<>(tagIds.size());
    for (int j = 0; j < tagIds.size(); j++) {
      double[] rpy = tagPoses[j].eulerZyxRad();
      solvedTags.add(
          new AprilTagSpec(
              tagIds.get(j),
              tagPoses[j].x(),
              tagPoses[j].y(),
              tagPoses[j].z(),
              Se3Math.wrapAngleDeg(Math.toDegrees(rpy[0])),
              Se3Math.wrapAngleDeg(Math.toDegrees(rpy[1])),
              Se3Math.wrapAngleDeg(Math.toDegrees(rpy[2]))));
    }

    long t0Us = keyframes.get(0).timestampUs();
    List<TrajectoryPose> trajectory = new ArrayList<>(keyframes.size());
    for (int k = 0; k < keyframes.size(); k++) {
      trajectory.add(
          new TrajectoryPose(
              (keyframes.get(k).timestampUs() - t0Us) / 1_000_000.0,
              robotPoses[k].x(),
              robotPoses[k].y(),
              robotPoses[k].yaw()));
    }

    CarpetBounds bounds = computeCarpetBounds(solvedTags, trajectory);
    double[] rms =
        AprilTagSlamOptimizer.computeObservationRms(keyframes, tagIndexById, robotPoses, tagPoses);
    String csv = buildAndValidateAprilTagsCsv(solvedTags, bounds);
    int totalObs = keyframes.stream().mapToInt(k -> k.observations().size()).sum();

    return new SlamResult(
        anchorTagId,
        checkSpec,
        solvedCheckDist,
        checkErr,
        rms[0],
        Math.toDegrees(rms[1]),
        keyframes.size(),
        totalObs,
        bounds,
        solvedTags,
        trajectory,
        csv,
        null);
  }

  /**
   * Parses {@code cameras.csv} into a normalized lookup map from camera name/index to {@link Se3}.
   */
  public static Map<String, Se3> parseCamerasCsv(String camerasCsvText, String robotProfile) {
    FluxFig fig =
        FluxFig.fromCsvMap(
            Map.of("parameters.csv", "key,DEFAULT\n", "cameras.csv", camerasCsvText));
    List<CameraSpec> specs =
        (robotProfile != null && !robotProfile.isBlank() && !"AUTO".equalsIgnoreCase(robotProfile))
            ? fig.getCamerasForRobot(robotProfile)
            : fig.bindTable("cameras", CameraSpec.class);
    if (specs.isEmpty()) {
      specs = fig.bindTable("cameras", CameraSpec.class);
    }
    return indexCameraSpecs(specs);
  }

  private static Map<String, Se3> loadCameraExtrinsics(
      Path explicitCamerasCsv, Path workingRoot, List<ParsedLog> logs, String robotProfile)
      throws IOException {
    if (explicitCamerasCsv != null) {
      if (!Files.isRegularFile(explicitCamerasCsv)) {
        throw new IllegalArgumentException("--cameras file does not exist: " + explicitCamerasCsv);
      }
      return parseCamerasCsv(
          Files.readString(explicitCamerasCsv, StandardCharsets.UTF_8), robotProfile);
    }
    for (Path candidate :
        List.of(
            workingRoot.resolve("cameras.csv"),
            workingRoot.resolve("configs").resolve("cameras.csv"))) {
      if (Files.isRegularFile(candidate)) {
        return parseCamerasCsv(Files.readString(candidate, StandardCharsets.UTF_8), robotProfile);
      }
    }
    String snapshot = RobotProfile.extractFluxFigSnapshotFromLogs(logs);
    if (snapshot != null && !snapshot.isBlank()) {
      try {
        FluxFig fig = FluxFig.fromEffectiveSnapshot(snapshot);
        List<CameraSpec> specs =
            (robotProfile != null
                    && !robotProfile.isBlank()
                    && !"AUTO".equalsIgnoreCase(robotProfile))
                ? fig.getCamerasForRobot(robotProfile)
                : fig.getCamerasForActiveProfile();
        if (!specs.isEmpty()) {
          return indexCameraSpecs(specs);
        }
      } catch (IllegalArgumentException ignored) {
        // Fall back to identity camera extrinsics if snapshot lacks cameras table.
      }
    }
    return Map.of();
  }

  private static Map<String, Se3> indexCameraSpecs(List<CameraSpec> specs) {
    Map<String, Se3> map = new LinkedHashMap<>();
    for (CameraSpec s : specs) {
      Se3 tf =
          Se3.fromTranslationEuler(
              s.xMeters(),
              s.yMeters(),
              s.zMeters(),
              Math.toRadians(s.rollDeg()),
              Math.toRadians(s.pitchDeg()),
              Math.toRadians(s.yawDeg()));
      map.put(s.cameraName().toLowerCase(Locale.ROOT), tf);
      map.put("camera" + s.portIndex(), tf);
    }
    return map;
  }

  private static Map<Long, List<RobotToTagObs>> liftObservations(
      List<ParsedLog> logs, Map<String, Se3> cameraExtrinsics) {
    Map<String, List<RawTagObservation>> rawByCam =
        VisionObservationExtractor.extractObservationsByCamera(logs, true, 0.30);
    Map<Long, List<RobotToTagObs>> byTimestamp = new TreeMap<>();
    for (Map.Entry<String, List<RawTagObservation>> e : rawByCam.entrySet()) {
      String camKey = e.getKey();
      for (RawTagObservation obs : e.getValue()) {
        Se3 camInRobot = resolveCameraExtrinsic(camKey, obs.displayName(), cameraExtrinsics);
        Se3 camToTag =
            Se3.fromTranslationEuler(
                obs.tx(), obs.ty(), obs.tz(), obs.rollRad(), obs.pitchRad(), obs.yawRad());
        byTimestamp
            .computeIfAbsent(obs.timestampUs(), k -> new ArrayList<>())
            .add(
                new RobotToTagObs(
                    obs.timestampUs(),
                    obs.tagId(),
                    camInRobot.compose(camToTag),
                    obs.weight(),
                    obs.distanceMeters()));
      }
    }
    return byTimestamp;
  }

  private static Se3 resolveCameraExtrinsic(
      String camKey, String dispName, Map<String, Se3> extrinsics) {
    if (extrinsics == null || extrinsics.isEmpty()) {
      return Se3.IDENTITY;
    }
    Se3 exact = extrinsics.get(dispName.toLowerCase(Locale.ROOT));
    return exact != null
        ? exact
        : extrinsics.getOrDefault(camKey.toLowerCase(Locale.ROOT), Se3.IDENTITY);
  }

  private static List<Keyframe> buildKeyframes(
      Map<Long, List<RobotToTagObs>> obsByTimestamp,
      List<DoubleSample> odomX,
      List<DoubleSample> odomY,
      List<DoubleSample> odomYaw) {
    List<Keyframe> all = new ArrayList<>();
    for (Map.Entry<Long, List<RobotToTagObs>> e : obsByTimestamp.entrySet()) {
      long ts = e.getKey();
      double x =
          VisionObservationExtractor.interpolateLinear(
              odomX, ts, VisionObservationExtractor.ODOM_SYNC_TOLERANCE_US);
      double y =
          VisionObservationExtractor.interpolateLinear(
              odomY, ts, VisionObservationExtractor.ODOM_SYNC_TOLERANCE_US);
      double yaw =
          VisionObservationExtractor.interpolateAngleRad(
              odomYaw, ts, VisionObservationExtractor.ODOM_SYNC_TOLERANCE_US);
      if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(yaw)) {
        all.add(new Keyframe(ts, new PlanarPose(x, y, yaw), List.copyOf(e.getValue())));
      }
    }
    if (all.size() <= MAX_KEYFRAMES) {
      return all;
    }
    int stride = (int) Math.ceil((double) all.size() / MAX_KEYFRAMES);
    Map<Integer, Integer> firstIdxByTag = new LinkedHashMap<>();
    for (int i = 0; i < all.size(); i++) {
      for (RobotToTagObs obs : all.get(i).observations()) {
        firstIdxByTag.putIfAbsent(obs.tagId(), i);
      }
    }
    List<Keyframe> sampled = new ArrayList<>();
    for (int i = 0; i < all.size(); i++) {
      if (i == 0 || i == all.size() - 1 || i % stride == 0 || firstIdxByTag.containsValue(i)) {
        sampled.add(all.get(i));
      }
    }
    return sampled;
  }

  private static List<Integer> collectSortedTagIds(List<Keyframe> keyframes) {
    TreeMap<Integer, Boolean> ids = new TreeMap<>();
    for (Keyframe kf : keyframes) {
      for (RobotToTagObs obs : kf.observations()) {
        ids.put(obs.tagId(), Boolean.TRUE);
      }
    }
    return new ArrayList<>(ids.keySet());
  }

  private static List<OdomEdge> buildOdomEdges(List<Keyframe> keyframes) {
    List<OdomEdge> edges = new ArrayList<>(Math.max(0, keyframes.size() - 1));
    for (int k = 0; k < keyframes.size() - 1; k++) {
      PlanarPose p0 = keyframes.get(k).rawOdom();
      PlanarPose p1 = keyframes.get(k + 1).rawOdom();
      double c = Math.cos(p0.yaw());
      double s = Math.sin(p0.yaw());
      double gx = p1.x() - p0.x();
      double gy = p1.y() - p0.y();
      double dx = c * gx + s * gy;
      double dy = -s * gx + c * gy;
      double dYaw = Se3Math.wrapAngleRad(p1.yaw() - p0.yaw());
      double dist = Math.hypot(dx, dy);
      double dt =
          Math.max(
              0.05, (keyframes.get(k + 1).timestampUs() - keyframes.get(k).timestampUs()) / 1e6);
      edges.add(
          new OdomEdge(
              k,
              k + 1,
              dx,
              dy,
              dYaw,
              Math.max(0.015, 0.04 * dist + 0.004 * dt),
              Math.max(0.006, 0.02 * dist + 0.01 * Math.abs(dYaw))));
    }
    return edges;
  }

  private static void initializeGraphBfs(
      List<Keyframe> keyframes,
      List<OdomEdge> edges,
      Map<Integer, Integer> tagIndexById,
      int anchorIdx,
      PlanarPose[] robotPoses,
      Se3[] tagPoses) {
    List<Double> anchorZs = new ArrayList<>();
    List<Double> anchorPitches = new ArrayList<>();
    for (Keyframe kf : keyframes) {
      for (RobotToTagObs obs : kf.observations()) {
        if (tagIndexById.get(obs.tagId()) == anchorIdx) {
          anchorZs.add(obs.robotToTag().z());
          anchorPitches.add(obs.robotToTag().eulerZyxRad()[1]);
        }
      }
    }
    tagPoses[anchorIdx] =
        Se3.fromTranslationEuler(
            0.0, 0.0, median(anchorZs, 1.0), 0.0, median(anchorPitches, 0.0), 0.0);

    Deque<Integer> queue = new ArrayDeque<>();
    for (int k = 0; k < keyframes.size(); k++) {
      for (RobotToTagObs obs : keyframes.get(k).observations()) {
        if (tagIndexById.get(obs.tagId()) == anchorIdx && robotPoses[k] == null) {
          Se3 robotInWorld = tagPoses[anchorIdx].compose(obs.robotToTag().inverse());
          robotPoses[k] =
              new PlanarPose(robotInWorld.x(), robotInWorld.y(), robotInWorld.eulerZyxRad()[2]);
          queue.add(k);
          break;
        }
      }
    }

    while (!queue.isEmpty()) {
      int k = queue.poll();
      Se3 robotSe3 = Se3.fromPlanar(robotPoses[k].x(), robotPoses[k].y(), robotPoses[k].yaw());
      for (RobotToTagObs obs : keyframes.get(k).observations()) {
        int j = tagIndexById.get(obs.tagId());
        if (tagPoses[j] == null) {
          tagPoses[j] = robotSe3.compose(obs.robotToTag());
        }
      }
      if (k + 1 < keyframes.size() && robotPoses[k + 1] == null) {
        OdomEdge e = edges.get(k);
        robotPoses[k + 1] = composePlanar(robotPoses[k], e.dx(), e.dy(), e.dYaw());
        queue.add(k + 1);
      }
      if (k - 1 >= 0 && robotPoses[k - 1] == null) {
        OdomEdge e = edges.get(k - 1);
        double c = Math.cos(e.dYaw());
        double s = Math.sin(e.dYaw());
        robotPoses[k - 1] =
            composePlanar(
                robotPoses[k], -(c * e.dx() + s * e.dy()), -(-s * e.dx() + c * e.dy()), -e.dYaw());
        queue.add(k - 1);
      }
    }
  }

  private static CarpetBounds computeCarpetBounds(
      List<AprilTagSpec> tags, List<TrajectoryPose> trajectory) {
    double minX = Double.POSITIVE_INFINITY;
    double maxX = Double.NEGATIVE_INFINITY;
    double minY = Double.POSITIVE_INFINITY;
    double maxY = Double.NEGATIVE_INFINITY;
    for (AprilTagSpec t : tags) {
      minX = Math.min(minX, t.xMeters());
      maxX = Math.max(maxX, t.xMeters());
      minY = Math.min(minY, t.yMeters());
      maxY = Math.max(maxY, t.yMeters());
    }
    for (TrajectoryPose p : trajectory) {
      minX = Math.min(minX, p.xMeters());
      maxX = Math.max(maxX, p.xMeters());
      minY = Math.min(minY, p.yMeters());
      maxY = Math.max(maxY, p.yMeters());
    }
    double shopMinX = minX - CARPET_MARGIN_METERS;
    double shopMaxX = maxX + CARPET_MARGIN_METERS;
    double shopMinY = minY - CARPET_MARGIN_METERS;
    double shopMaxY = maxY + CARPET_MARGIN_METERS;
    return new CarpetBounds(
        shopMinX, shopMaxX, shopMinY, shopMaxY, shopMaxX - shopMinX, shopMaxY - shopMinY);
  }

  private static String buildAndValidateAprilTagsCsv(List<AprilTagSpec> tags, CarpetBounds bounds) {
    StringBuilder sb = new StringBuilder();
    sb.append("id,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg\n");
    for (AprilTagSpec t : tags) {
      sb.append(
          String.format(
              Locale.US,
              "%d,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f%n",
              t.id(),
              t.xMeters(),
              t.yMeters(),
              t.zMeters(),
              t.rollDeg(),
              t.pitchDeg(),
              t.yawDeg()));
    }
    String csv = sb.toString();
    String paramsCsv =
        String.format(
            Locale.US,
            "key,DEFAULT%nfieldLengthMeters,%.4f%nfieldWidthMeters,%.4f%n"
                + "shopMinX,%.4f%nshopMaxX,%.4f%nshopMinY,%.4f%nshopMaxY,%.4f%n",
            bounds.fieldLengthMeters(),
            bounds.fieldWidthMeters(),
            bounds.shopMinX(),
            bounds.shopMaxX(),
            bounds.shopMinY(),
            bounds.shopMaxY());
    FluxFig.fromCsvMap(Map.of("parameters.csv", paramsCsv, "apriltags.csv", csv), "DEFAULT")
        .validateStrict();
    return csv;
  }

  private static PlanarPose composePlanar(PlanarPose base, double dx, double dy, double dYaw) {
    double c = Math.cos(base.yaw());
    double s = Math.sin(base.yaw());
    return new PlanarPose(
        base.x() + c * dx - s * dy,
        base.y() + s * dx + c * dy,
        Se3Math.wrapAngleRad(base.yaw() + dYaw));
  }

  private static double median(List<Double> values, double fallback) {
    if (values.isEmpty()) {
      return fallback;
    }
    List<Double> sorted = new ArrayList<>(values);
    sorted.sort(Comparator.naturalOrder());
    int n = sorted.size();
    return (n % 2 == 1) ? sorted.get(n / 2) : 0.5 * (sorted.get(n / 2 - 1) + sorted.get(n / 2));
  }
}
