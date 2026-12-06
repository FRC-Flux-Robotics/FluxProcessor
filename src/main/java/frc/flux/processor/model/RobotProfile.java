package frc.flux.processor.model;

import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxJson;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Hardware CAN ID and telemetry topic mapping for FRC robots.
 *
 * <p>Supports {@link FluxFig} hydration, built-in Team 10413 presets ({@link #COMP_2027}, {@link
 * #PRACTICE_2027}, {@link #CHASSIS_3}, {@link #FUEL}, {@link #CORAL}), external JSON profiles, and
 * truthful profile resolution via {@link RobotProfileResolver}.
 */
public record RobotProfile(
    String robotName,
    int pigeonId,
    double wheelRadiusMeters,
    double driveGearRatio,
    Map<String, CornerConfig> corners,
    List<MechMotorSpec> mechanisms) {

  public record CornerConfig(
      String corner,
      int driveMotorId,
      int steerMotorId,
      int cancoderId,
      String driveStatorTopic,
      String driveSupplyTopic,
      String driveVelocityTopic,
      String steerStatorTopic) {

    public CornerConfig(String corner, int driveMotorId, int steerMotorId, int cancoderId) {
      this(
          corner,
          driveMotorId,
          steerMotorId,
          cancoderId,
          "Phoenix6/TalonFX-" + driveMotorId + "/StatorCurrent",
          "Phoenix6/TalonFX-" + driveMotorId + "/SupplyCurrent",
          "Phoenix6/TalonFX-" + driveMotorId + "/Velocity",
          steerMotorId > 0 ? "Phoenix6/TalonFX-" + steerMotorId + "/StatorCurrent" : "");
    }
  }

  public record MechMotorSpec(
      String name,
      int motorId,
      String role,
      double currentLimitAmps,
      boolean isShooter,
      String statorTopic,
      String supplyTopic,
      String velocityTopic,
      String positionTopic,
      String resetTopic) {

    public MechMotorSpec(
        String name, int motorId, String role, double currentLimitAmps, boolean isShooter) {
      this(
          name,
          motorId,
          role,
          currentLimitAmps,
          isShooter,
          "Phoenix6/TalonFX-" + motorId + "/StatorCurrent",
          "Phoenix6/TalonFX-" + motorId + "/SupplyCurrent",
          "Phoenix6/TalonFX-" + motorId + "/Velocity",
          "Phoenix6/TalonFX-" + motorId + "/Position",
          "Phoenix6/TalonFX-" + motorId + "/ResetCount");
    }
  }

  /** Official 2026 {@code FUEL} robot CAN configuration. */
  public static final RobotProfile FUEL =
      new RobotProfile(
          "FUEL",
          20,
          0.0508,
          6.394736842105262,
          Map.of(
              "FL", new CornerConfig("FL", 2, 1, 21),
              "FR", new CornerConfig("FR", 4, 3, 22),
              "BL", new CornerConfig("BL", 6, 5, 23),
              "BR", new CornerConfig("BR", 8, 7, 24)),
          List.of(
              new MechMotorSpec("Intake", 1, "Velocity Roller", 40.0, false),
              new MechMotorSpec("Feeder", 3, "Velocity Mecanum", 40.0, false),
              new MechMotorSpec("Indexer", 4, "Velocity Roller", 40.0, false),
              new MechMotorSpec("Shooter Right", 10, "Flywheel Follower", 40.0, true),
              new MechMotorSpec("Shooter Left", 11, "Flywheel Leader", 40.0, true),
              new MechMotorSpec("Hood", 12, "Position Tilt", 40.0, false),
              new MechMotorSpec("Tilter", 20, "Intake Deploy", 40.0, false)));

  /** Official 2026 {@code CORAL} robot CAN configuration. */
  public static final RobotProfile CORAL =
      new RobotProfile(
          "CORAL",
          24,
          0.0508,
          6.394736842105262,
          Map.of(
              "FL", new CornerConfig("FL", 7, 8, 23),
              "FR", new CornerConfig("FR", 1, 2, 20),
              "BL", new CornerConfig("BL", 5, 6, 22),
              "BR", new CornerConfig("BR", 3, 4, 21)),
          List.of());

  /** Official 2027 SystemCore competition chassis profile ({@code COMP_2027}). */
  public static final RobotProfile COMP_2027 =
      new RobotProfile(
          "COMP_2027",
          20,
          0.0508,
          6.394736842105262,
          Map.of(
              "FL", new CornerConfig("FL", 2, 1, 21),
              "FR", new CornerConfig("FR", 4, 3, 22),
              "BL", new CornerConfig("BL", 6, 5, 23),
              "BR", new CornerConfig("BR", 8, 7, 24)),
          List.of(
              new MechMotorSpec("ElevatorLeader", 10, "Position Elevator", 60.0, false),
              new MechMotorSpec("ArmPivot", 12, "Position Arm/Pivot", 50.0, false),
              new MechMotorSpec("IntakeRoller", 14, "Velocity Roller", 50.0, false)));

  /** Official 2027 SystemCore practice chassis profile ({@code PRACTICE_2027}). */
  public static final RobotProfile PRACTICE_2027 =
      new RobotProfile(
          "PRACTICE_2027",
          20,
          0.0508,
          6.394736842105262,
          Map.of(
              "FL", new CornerConfig("FL", 2, 1, 21),
              "FR", new CornerConfig("FR", 4, 3, 22),
              "BL", new CornerConfig("BL", 6, 5, 23),
              "BR", new CornerConfig("BR", 8, 7, 24)),
          List.of());

  /** Official 2027 Connecticut roboRIO bare-drivetrain chassis profile ({@code CHASSIS_3}). */
  public static final RobotProfile CHASSIS_3 =
      new RobotProfile(
          "CHASSIS_3",
          12,
          0.0508,
          6.394736842105262,
          Map.of(
              "FL", new CornerConfig("FL", 5, 4, 3),
              "FR", new CornerConfig("FR", 2, 1, 0),
              "BL", new CornerConfig("BL", 11, 10, 9),
              "BR", new CornerConfig("BR", 8, 7, 6)),
          List.of());

  /** Sentinel profile requesting automatic profile resolution via {@link RobotProfileResolver}. */
  public static final RobotProfile AUTO =
      new RobotProfile("AUTO", -1, 0.0508, 6.394736842105262, Map.of(), List.of());

  /** Resolves a named built-in preset or creates a custom-named placeholder profile. */
  public static RobotProfile fromPresetName(String rawName) {
    if (rawName == null || rawName.isBlank()) {
      return AUTO;
    }
    String trimmed = rawName.trim();
    return switch (trimmed.toUpperCase(Locale.ROOT)) {
      case "AUTO" -> AUTO;
      case "FUEL" -> FUEL;
      case "CORAL" -> CORAL;
      case "COMP_2027" -> COMP_2027;
      case "PRACTICE_2027" -> PRACTICE_2027;
      case "CHASSIS_3" -> CHASSIS_3;
      default ->
          new RobotProfile(
              trimmed,
              AUTO.pigeonId(),
              AUTO.wheelRadiusMeters(),
              AUTO.driveGearRatio(),
              Map.of(),
              List.of());
    };
  }

  /** Hydrates a {@link RobotProfile} directly from a {@link FluxFig} instance. */
  public static RobotProfile fromFluxFig(FluxFig fig, String requestedRobot) {
    return fromFluxFig(fig, requestedRobot, Set.of());
  }

  /** Hydrates a {@link RobotProfile} from {@link FluxFig} and binds topics present in logs. */
  public static RobotProfile fromFluxFig(
      FluxFig fig, String requestedRobot, Set<String> availableTopics) {
    String profile = RobotProfileFluxFigBinder.resolveFluxFigProfileName(fig, requestedRobot);
    fig.setActiveProfile(profile);

    int defaultPigeon =
        "CHASSIS_3".equalsIgnoreCase(profile)
            ? CHASSIS_3.pigeonId()
            : ("CORAL".equalsIgnoreCase(profile) ? CORAL.pigeonId() : FUEL.pigeonId());
    int pigeonId = getIntOrDefault(fig, "pigeonId", defaultPigeon);
    double wheelRadius = getDoubleOrDefault(fig, "wheelRadiusMeters", 0.0508);
    double gearRatio = getDoubleOrDefault(fig, "driveGearRatio", 6.394736842105262);

    Map<String, CornerConfig> defaultCorners =
        "CHASSIS_3".equalsIgnoreCase(profile)
            ? CHASSIS_3.corners()
            : ("CORAL".equalsIgnoreCase(profile) ? CORAL.corners() : FUEL.corners());
    Map<String, int[]> swerveModuleIdsByCorner =
        RobotProfileFluxFigBinder.loadSwerveModuleIds(fig, profile);
    Map<String, CornerConfig> corners = new LinkedHashMap<>();
    String[][] cornerDefs = {
      {"FL", "flDriveId", "flSteerId", "flCancoderId", "0", "FrontLeft"},
      {"FR", "frDriveId", "frSteerId", "frCancoderId", "1", "FrontRight"},
      {"BL", "blDriveId", "blSteerId", "blCancoderId", "2", "BackLeft"},
      {"BR", "brDriveId", "brSteerId", "brCancoderId", "3", "BackRight"}
    };

    for (String[] def : cornerDefs) {
      String cKey = def[0];
      CornerConfig fallback = defaultCorners.get(cKey);
      int[] csvIds = swerveModuleIdsByCorner.get(cKey);
      int dId =
          csvIds != null
              ? csvIds[0]
              : getIntOrDefault(fig, def[1], fallback != null ? fallback.driveMotorId() : 1);
      int sId =
          csvIds != null
              ? csvIds[1]
              : getIntOrDefault(fig, def[2], fallback != null ? fallback.steerMotorId() : 2);
      int cId =
          csvIds != null
              ? csvIds[2]
              : getIntOrDefault(fig, def[3], fallback != null ? fallback.cancoderId() : 21);

      String idx = def[4];
      String longName = def[5];
      String dStator =
          resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  "Drive/Module" + idx + "/DriveStatorCurrentAmps",
                  "Drive/Module" + cKey + "/DriveStatorCurrentAmps",
                  "Drive/Module" + longName + "/DriveStatorCurrentAmps",
                  "Phoenix6/TalonFX-" + dId + "/StatorCurrent",
                  "Drive/Module" + idx + "/DriveCurrentAmps",
                  "Drive/Module" + cKey + "/DriveCurrentAmps",
                  "Drive/Module" + longName + "/DriveCurrentAmps"),
              "Phoenix6/TalonFX-" + dId + "/StatorCurrent");
      String dSupply =
          resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  "Drive/Module" + idx + "/DriveSupplyCurrentAmps",
                  "Drive/Module" + cKey + "/DriveSupplyCurrentAmps",
                  "Drive/Module" + longName + "/DriveSupplyCurrentAmps",
                  "Phoenix6/TalonFX-" + dId + "/SupplyCurrent"),
              "Phoenix6/TalonFX-" + dId + "/SupplyCurrent");
      String dVel =
          resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  "Drive/Module" + idx + "/DriveVelocityRadPerSec",
                  "Drive/Module" + idx + "/DriveVelocityMetersPerSec",
                  "Drive/Module" + idx + "/DriveVelocityRps",
                  "Drive/Module" + cKey + "/DriveVelocityRadPerSec",
                  "Drive/Module" + longName + "/DriveVelocityRadPerSec",
                  "Phoenix6/TalonFX-" + dId + "/Velocity"),
              "Phoenix6/TalonFX-" + dId + "/Velocity");
      String sStator =
          resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  "Drive/Module" + idx + "/TurnStatorCurrentAmps",
                  "Drive/Module" + cKey + "/TurnStatorCurrentAmps",
                  "Drive/Module" + longName + "/TurnStatorCurrentAmps",
                  "Phoenix6/TalonFX-" + sId + "/StatorCurrent",
                  "Drive/Module" + idx + "/TurnCurrentAmps",
                  "Drive/Module" + idx + "/SteerCurrentAmps",
                  "Drive/Module" + cKey + "/TurnCurrentAmps"),
              sId > 0 ? "Phoenix6/TalonFX-" + sId + "/StatorCurrent" : "");

      corners.put(cKey, new CornerConfig(cKey, dId, sId, cId, dStator, dSupply, dVel, sStator));
    }

    List<MechMotorSpec> mechanisms =
        RobotProfileFluxFigBinder.buildMechanismsFromFluxFig(fig, profile, availableTopics);
    return new RobotProfile(profile, pigeonId, wheelRadius, gearRatio, corners, mechanisms);
  }

  public static RobotProfile fromFluxFigDirectory(Path configDir, String requestedRobot) {
    FluxFig fig =
        (requestedRobot != null
                && !requestedRobot.isBlank()
                && !"AUTO".equalsIgnoreCase(requestedRobot))
            ? FluxFig.load(configDir, requestedRobot)
            : FluxFig.load(configDir);
    return fromFluxFig(fig, requestedRobot, Set.of());
  }

  /** Loads a custom {@link RobotProfile} from a JSON file using {@link FluxJson}. */
  public static RobotProfile fromJson(Path jsonPath) throws IOException {
    String json = Files.readString(jsonPath, StandardCharsets.UTF_8);
    return fromJsonString(json);
  }

  /** Parses a {@code robot-profile.json} payload using {@link FluxJson}. */
  public static RobotProfile fromJsonString(String json) {
    Map<String, String> root = FluxJson.parseFlatObject(json);
    String robotName = FluxJson.optionalString(root, "robotName", "CUSTOM_ROBOT");
    int pigeonId = (int) Math.round(FluxJson.optionalDouble(root, "pigeonId", 0.0));
    double wheelRadius = FluxJson.optionalDouble(root, "wheelRadiusMeters", 0.0508);
    double gearRatio = FluxJson.optionalDouble(root, "driveGearRatio", 6.12);

    Map<String, CornerConfig> corners = new LinkedHashMap<>();
    String cornersRaw = root.get("corners");
    if (cornersRaw != null && !cornersRaw.isBlank()) {
      Map<String, String> cornersMap = FluxJson.parseFlatObject(cornersRaw);
      for (Map.Entry<String, String> e : cornersMap.entrySet()) {
        String normKey = RobotProfileFluxFigBinder.normalizeCornerKey(e.getKey());
        if (normKey == null || e.getValue() == null || e.getValue().isBlank()) {
          continue;
        }
        Map<String, String> body = FluxJson.parseFlatObject(e.getValue());
        int dId =
            (int)
                Math.round(
                    FluxJson.optionalDouble(
                        body, "driveId", FluxJson.optionalDouble(body, "driveMotorId", 0.0)));
        int sId =
            (int)
                Math.round(
                    FluxJson.optionalDouble(
                        body, "steerId", FluxJson.optionalDouble(body, "steerMotorId", 0.0)));
        int cId = (int) Math.round(FluxJson.optionalDouble(body, "cancoderId", 0.0));
        String dStator =
            FluxJson.optionalString(
                body, "driveStatorTopic", "Phoenix6/TalonFX-" + dId + "/StatorCurrent");
        String dSupply =
            FluxJson.optionalString(
                body, "driveSupplyTopic", "Phoenix6/TalonFX-" + dId + "/SupplyCurrent");
        String dVel =
            FluxJson.optionalString(
                body, "driveVelocityTopic", "Phoenix6/TalonFX-" + dId + "/Velocity");
        String sStator =
            FluxJson.optionalString(
                body,
                "steerStatorTopic",
                sId > 0 ? "Phoenix6/TalonFX-" + sId + "/StatorCurrent" : "");
        corners.put(
            normKey, new CornerConfig(normKey, dId, sId, cId, dStator, dSupply, dVel, sStator));
      }
    }

    List<MechMotorSpec> mechanisms = new ArrayList<>();
    String mechsRaw = root.get("mechanisms");
    if (mechsRaw != null && !mechsRaw.isBlank()) {
      int idx = 1;
      for (String objJson : splitJsonObjectArray(mechsRaw)) {
        Map<String, String> body = FluxJson.parseFlatObject(objJson);
        String name = FluxJson.optionalString(body, "name", "Mechanism-" + idx);
        int mId =
            (int)
                Math.round(
                    FluxJson.optionalDouble(
                        body, "motorId", FluxJson.optionalDouble(body, "id", idx)));
        String role = FluxJson.optionalString(body, "role", "Mechanism");
        double limit = FluxJson.optionalDouble(body, "currentLimitAmps", 40.0);
        boolean defaultShooter =
            role.toLowerCase(Locale.ROOT).contains("shooter")
                || role.toLowerCase(Locale.ROOT).contains("flywheel")
                || name.toLowerCase(Locale.ROOT).contains("shooter");
        boolean isShooter = parseOptionalBoolean(body, "isShooter", defaultShooter);
        String statorT =
            FluxJson.optionalString(
                body, "statorTopic", "Phoenix6/TalonFX-" + mId + "/StatorCurrent");
        String supplyT =
            FluxJson.optionalString(
                body, "supplyTopic", "Phoenix6/TalonFX-" + mId + "/SupplyCurrent");
        String velT =
            FluxJson.optionalString(body, "velocityTopic", "Phoenix6/TalonFX-" + mId + "/Velocity");
        String posT =
            FluxJson.optionalString(body, "positionTopic", "Phoenix6/TalonFX-" + mId + "/Position");
        String resetT =
            FluxJson.optionalString(body, "resetTopic", "Phoenix6/TalonFX-" + mId + "/ResetCount");
        mechanisms.add(
            new MechMotorSpec(
                name, mId, role, limit, isShooter, statorT, supplyT, velT, posT, resetT));
        idx++;
      }
    }

    return new RobotProfile(robotName, pigeonId, wheelRadius, gearRatio, corners, mechanisms);
  }

  /** Convenience delegation to {@link RobotProfileResolver#resolveForLogs}. */
  public static RobotProfile resolveForLogs(
      RobotProfile requested, List<ParsedLog> allLogs, Path runDir) {
    return RobotProfileResolver.resolveForLogs(requested, allLogs, runDir).profile();
  }

  public static String extractFluxFigSnapshotFromLogs(List<ParsedLog> allLogs) {
    String[] keys = {
      "/FluxFig/EffectiveSnapshot",
      "FluxFig/EffectiveSnapshot",
      "/AdvantageKit/RealOutputs/FluxFig/EffectiveSnapshot",
      "/RealOutputs/FluxFig/EffectiveSnapshot"
    };
    for (ParsedLog log : allLogs) {
      for (String k : keys) {
        List<StringSample> s = log.getStringSeries(k);
        if (!s.isEmpty() && !s.get(s.size() - 1).value().isBlank()) {
          return s.get(s.size() - 1).value();
        }
      }
    }
    return null;
  }

  public static int getIntOrDefault(FluxFig fig, String key, int fallback) {
    if (fig == null || !fig.hasParameter(key)) {
      return fallback;
    }
    try {
      return fig.getInt(key);
    } catch (IllegalArgumentException e) {
      return fallback;
    }
  }

  public static double getDoubleOrDefault(FluxFig fig, String key, double fallback) {
    if (fig == null || !fig.hasParameter(key)) {
      return fallback;
    }
    try {
      return fig.getDouble(key);
    } catch (IllegalArgumentException e) {
      return fallback;
    }
  }

  static String resolveFirstAvailableOrDefault(
      Set<String> availableTopics, List<String> candidates, String defaultTopic) {
    if (availableTopics != null && !availableTopics.isEmpty()) {
      String found = findFirstMatchingTopic(availableTopics, candidates);
      if (found != null) {
        return found;
      }
    }
    return defaultTopic;
  }

  static String findFirstMatchingTopic(Set<String> allTopics, List<String> suffixes) {
    for (String suffix : suffixes) {
      if (allTopics.contains(suffix)) {
        return suffix;
      }
      if (allTopics.contains("/" + suffix)) {
        return "/" + suffix;
      }
      if (allTopics.contains("/AdvantageKit/" + suffix)) {
        return "/AdvantageKit/" + suffix;
      }
      if (allTopics.contains("/AdvantageKit/RealOutputs/" + suffix)) {
        return "/AdvantageKit/RealOutputs/" + suffix;
      }
      if (allTopics.contains("/RealOutputs/" + suffix)) {
        return "/RealOutputs/" + suffix;
      }
    }
    return null;
  }

  /** Splits a JSON array of object literals {@code [{...}, {...}]} into balanced object slices. */
  public static List<String> splitJsonObjectArray(String arrayJson) {
    List<String> objects = new ArrayList<>();
    if (arrayJson == null) {
      return objects;
    }
    String trimmed = arrayJson.trim();
    if (trimmed.length() < 2 || trimmed.charAt(0) != '[' || !trimmed.endsWith("]")) {
      return objects;
    }
    int depth = 0;
    boolean inString = false;
    int objStart = -1;
    for (int i = 1; i < trimmed.length() - 1; i++) {
      char ch = trimmed.charAt(i);
      if (inString) {
        if (ch == '\\' && i + 1 < trimmed.length() - 1) {
          i++;
        } else if (ch == '"') {
          inString = false;
        }
        continue;
      }
      if (ch == '"') {
        inString = true;
      } else if (ch == '{') {
        if (depth == 0) {
          objStart = i;
        }
        depth++;
      } else if (ch == '}') {
        depth--;
        if (depth == 0 && objStart >= 0) {
          objects.add(trimmed.substring(objStart, i + 1));
          objStart = -1;
        }
      }
    }
    return objects;
  }

  private static boolean parseOptionalBoolean(
      Map<String, String> obj, String key, boolean fallback) {
    String raw = obj.get(key);
    if (raw == null || raw.isBlank()) {
      return fallback;
    }
    if ("true".equalsIgnoreCase(raw.trim())) {
      return true;
    }
    if ("false".equalsIgnoreCase(raw.trim())) {
      return false;
    }
    return fallback;
  }
}
