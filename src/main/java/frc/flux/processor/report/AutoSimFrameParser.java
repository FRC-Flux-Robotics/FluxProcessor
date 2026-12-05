package frc.flux.processor.report;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.report.AutoSimVideoRenderer.AutoFrame;
import frc.flux.processor.report.AutoSimVideoRenderer.AutoSimPayload;
import frc.flux.processor.report.AutoSimVideoRenderer.FloorFuelBall;
import frc.flux.processor.report.AutoSimVideoRenderer.ShotArc;
import frc.lib.fluxfig.FluxJson;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * JSON serializer and parser for {@code student-auto-frames.json} backed by shared {@link
 * FluxJson}.
 */
public final class AutoSimFrameParser {

  private AutoSimFrameParser() {}

  /** Parses {@code student-auto-frames.json} into an {@link AutoSimPayload}. */
  public static AutoSimPayload parseFramesJson(String json) {
    Map<String, String> root = FluxJson.parseFlatObject(json);
    String routineName =
        FluxJson.optionalString(root, "routineName", "STUDENT: Default Autonomous");
    String robotName = FluxJson.optionalString(root, "robotName", "COMP_2027");
    String fieldMode = FluxJson.optionalString(root, "fieldMode", "EMPTY_FIELD_2027");
    String autoWarning = FluxJson.optionalString(root, "autoWarning", "");
    boolean field2026 = "REBUILT_2026_SHOOTING".equalsIgnoreCase(fieldMode);

    List<FloorFuelBall> floorBalls = new ArrayList<>();
    String floorRaw = root.get("floorBalls");
    if (floorRaw != null && !floorRaw.isBlank()) {
      for (String objStr : RobotProfile.splitJsonObjectArray(floorRaw)) {
        Map<String, String> obj = FluxJson.parseFlatObject(objStr);
        floorBalls.add(
            new FloorFuelBall(
                FluxJson.optionalDouble(obj, "x", 0.0),
                FluxJson.optionalDouble(obj, "y", 0.0),
                FluxJson.optionalDouble(obj, "tPick", 99.0)));
      }
    }

    List<ShotArc> shots = new ArrayList<>();
    String shotsRaw = root.get("shots");
    if (shotsRaw != null && !shotsRaw.isBlank()) {
      for (String objStr : RobotProfile.splitJsonObjectArray(shotsRaw)) {
        Map<String, String> obj = FluxJson.parseFlatObject(objStr);
        shots.add(
            new ShotArc(
                (int) Math.round(FluxJson.optionalDouble(obj, "id", shots.size() + 1)),
                FluxJson.optionalDouble(obj, "t0", 0.0),
                FluxJson.optionalDouble(obj, "tof", 0.65),
                FluxJson.optionalDouble(obj, "x0", 0.0),
                FluxJson.optionalDouble(obj, "y0", 0.0),
                FluxJson.optionalDouble(obj, "z0", 0.52),
                FluxJson.optionalDouble(obj, "x1", AutoSimVideoRenderer.HUB_BLUE_X),
                FluxJson.optionalDouble(obj, "y1", AutoSimVideoRenderer.HUB_BLUE_Y),
                FluxJson.optionalDouble(obj, "z1", AutoSimVideoRenderer.HUB_TOP_Z),
                FluxJson.optionalDouble(obj, "apexZ", 2.45),
                parseOptionalBoolean(obj, "scored", true)));
      }
    }

    List<AutoFrame> frames = new ArrayList<>();
    String framesRaw = root.get("frames");
    if (framesRaw != null && !framesRaw.isBlank()) {
      for (String objStr : RobotProfile.splitJsonObjectArray(framesRaw)) {
        Map<String, String> obj = FluxJson.parseFlatObject(objStr);
        frames.add(
            new AutoFrame(
                FluxJson.optionalDouble(obj, "t", 0.0),
                FluxJson.optionalDouble(obj, "x", 0.0),
                FluxJson.optionalDouble(obj, "y", 0.0),
                FluxJson.optionalDouble(obj, "h", 0.0),
                FluxJson.optionalDouble(obj, "vx", 0.0),
                FluxJson.optionalDouble(obj, "vy", 0.0),
                FluxJson.optionalDouble(obj, "om", 0.0),
                FluxJson.optionalDouble(obj, "elev", 0.0),
                FluxJson.optionalDouble(obj, "arm", 0.0),
                FluxJson.optionalDouble(obj, "rol", 0.0),
                FluxJson.optionalDouble(obj, "vBat", 12.5),
                FluxJson.optionalDouble(obj, "iDrv", 0.0),
                FluxJson.optionalDouble(obj, "scale", 1.0),
                FluxJson.optionalString(obj, "st", "IDLE")));
      }
    }

    return new AutoSimPayload(
        routineName, robotName, field2026, frames, shots, floorBalls, autoWarning);
  }

  /** Serializes autonomous simulation frames into {@code student-auto-frames.json}. */
  public static void writeFramesJson(
      Path jsonFile,
      String routineName,
      String robotName,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026,
      String autoWarning)
      throws IOException {
    StringBuilder sb = new StringBuilder(32768);
    sb.append("{\n");
    sb.append("  \"routineName\": ").append(FluxJson.quote(routineName)).append(",\n");
    sb.append("  \"robotName\": ").append(FluxJson.quote(robotName)).append(",\n");
    sb.append("  \"fieldMode\": ")
        .append(FluxJson.quote(field2026 ? "REBUILT_2026_SHOOTING" : "EMPTY_FIELD_2027"))
        .append(",\n");
    if (autoWarning != null && !autoWarning.isBlank()) {
      sb.append("  \"autoWarning\": ").append(FluxJson.quote(autoWarning)).append(",\n");
    }
    sb.append("  \"fps\": ").append(AutoSimVideoRenderer.FPS).append(",\n");
    sb.append("  \"floorBalls\": [\n");
    for (int i = 0; i < floorBalls.size(); i++) {
      FloorFuelBall b = floorBalls.get(i);
      sb.append(
          String.format(
              Locale.US,
              "    {\"x\":%.3f,\"y\":%.3f,\"tPick\":%.3f}",
              b.xMeters(),
              b.yMeters(),
              b.pickedUpTimeSec()));
      if (i + 1 < floorBalls.size()) {
        sb.append(",");
      }
      sb.append("\n");
    }
    sb.append("  ],\n");
    sb.append("  \"shots\": [\n");
    for (int i = 0; i < shots.size(); i++) {
      ShotArc s = shots.get(i);
      sb.append(
          String.format(
              Locale.US,
              "    {\"id\":%d,\"t0\":%.3f,\"tof\":%.3f,\"x0\":%.3f,\"y0\":%.3f,\"z0\":%.3f,\"x1\":%.3f,\"y1\":%.3f,\"z1\":%.3f,\"apexZ\":%.3f,\"scored\":%s}",
              s.shotId(),
              s.launchTimeSec(),
              s.flightTimeSec(),
              s.startX(),
              s.startY(),
              s.startZ(),
              s.targetX(),
              s.targetY(),
              s.targetZ(),
              s.apexZ(),
              s.scored() ? "true" : "false"));
      if (i + 1 < shots.size()) {
        sb.append(",");
      }
      sb.append("\n");
    }
    sb.append("  ],\n");
    sb.append("  \"frames\": [\n");
    for (int i = 0; i < frames.size(); i++) {
      AutoFrame f = frames.get(i);
      sb.append(
          String.format(
              Locale.US,
              "    {\"t\":%.3f,\"x\":%.4f,\"y\":%.4f,\"h\":%.4f,\"vx\":%.3f,\"vy\":%.3f,\"om\":%.3f,\"elev\":%.3f,\"arm\":%.3f,\"rol\":%.2f,\"vBat\":%.2f,\"iDrv\":%.1f,\"scale\":%.2f,\"st\":%s}",
              f.timeSec(),
              f.xMeters(),
              f.yMeters(),
              f.headingRad(),
              f.vxMps(),
              f.vyMps(),
              f.omegaRadPerSec(),
              f.elevatorHeightM(),
              f.armAngleRad(),
              f.intakeRollerRps(),
              f.batteryVoltage(),
              f.driveStatorAmps(),
              f.accelScale(),
              FluxJson.quote(f.stateLabel())));
      if (i + 1 < frames.size()) {
        sb.append(",");
      }
      sb.append("\n");
    }
    sb.append("  ]\n}\n");
    if (jsonFile.getParent() != null) {
      Files.createDirectories(jsonFile.getParent());
    }
    Files.writeString(jsonFile, sb.toString(), StandardCharsets.UTF_8);
  }

  private static boolean parseOptionalBoolean(
      Map<String, String> obj, String key, boolean defaultVal) {
    String raw = obj.get(key);
    if (raw == null || raw.isBlank()) {
      return defaultVal;
    }
    if ("true".equalsIgnoreCase(raw.trim())) {
      return true;
    }
    if ("false".equalsIgnoreCase(raw.trim())) {
      return false;
    }
    return defaultVal;
  }
}
