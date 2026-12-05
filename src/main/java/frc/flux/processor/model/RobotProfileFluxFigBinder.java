package frc.flux.processor.model;

import frc.flux.processor.model.RobotProfile.MechMotorSpec;
import frc.lib.fluxfig.FluxFig;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Package-private helper binding {@link FluxFig} relational tables ({@code mechanisms.csv} and
 * {@code swerve_modules.csv}) into {@link RobotProfile} structures.
 */
final class RobotProfileFluxFigBinder {

  private RobotProfileFluxFigBinder() {}

  static List<MechMotorSpec> buildMechanismsFromFluxFig(
      FluxFig fig, String profile, Set<String> availableTopics) {
    List<MechMotorSpec> mechanisms = new ArrayList<>();
    if (!fig.getTableNames().contains("mechanisms")) {
      return mechanisms;
    }
    List<FluxFig.MechanismSpec> specs =
        fig.bindTable("mechanisms", profile, FluxFig.MechanismSpec.class);
    for (FluxFig.MechanismSpec m : specs) {
      String name = m.mechanism();
      String lower = name.toLowerCase(Locale.ROOT);
      if (lower.startsWith("swervedrive")) {
        continue;
      }
      boolean isShooter =
          lower.contains("shooter") || lower.contains("flywheel") || lower.contains("launcher");
      String role =
          isShooter
              ? (m.followerMotorId() > 0 ? "Flywheel Leader" : "Shooter / Flywheel")
              : ("Elevator_Static".equalsIgnoreCase(m.gravityType())
                  ? "Position Elevator"
                  : ("Arm_Cosine".equalsIgnoreCase(m.gravityType())
                      ? "Position Arm/Pivot"
                      : "Mechanism"));

      List<String> statorCandidates = new ArrayList<>();
      if (m.followerMotorId() > 0) {
        statorCandidates.add(name + "/LeaderStatorCurrentA");
        statorCandidates.add(name + "/LeaderStatorCurrentAmps");
      }
      statorCandidates.add(name + "/StatorCurrentAmps");
      statorCandidates.add(name + "/StatorCurrentA");
      statorCandidates.add(name + "/LeaderStatorCurrentA");
      statorCandidates.add("Mechanisms/" + name + "/LeaderStatorAmps");
      statorCandidates.add("Mechanisms/" + name + "/StatorCurrentAmps");
      statorCandidates.add("Mechanisms/" + name + "/StatorCurrentA");
      statorCandidates.add(name + "/LeaderStatorAmps");
      statorCandidates.add(name + "/CurrentAmps");
      statorCandidates.add("Phoenix6/TalonFX-" + m.motorId() + "/StatorCurrent");

      String statorT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              statorCandidates,
              "Phoenix6/TalonFX-" + m.motorId() + "/StatorCurrent");
      String supplyT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  name + "/SupplyCurrentAmps",
                  name + "/SupplyCurrentA",
                  "Mechanisms/" + name + "/SupplyCurrentAmps",
                  "Mechanisms/" + name + "/SupplyCurrentA",
                  "Mechanisms/" + name + "/LeaderSupplyAmps",
                  name + "/LeaderSupplyAmps",
                  "Phoenix6/TalonFX-" + m.motorId() + "/SupplyCurrent"),
              "Phoenix6/TalonFX-" + m.motorId() + "/SupplyCurrent");
      String velT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  name + "/VelocityRPS",
                  name + "/VelocityRps",
                  "Mechanisms/" + name + "/VelocityRPS",
                  "Mechanisms/" + name + "/VelocityRps",
                  "Mechanisms/" + name + "/LeaderVelocityRps",
                  "Phoenix6/TalonFX-" + m.motorId() + "/Velocity"),
              "Phoenix6/TalonFX-" + m.motorId() + "/Velocity");
      String posT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  name + "/PositionRotations",
                  name + "/PositionRot",
                  "Mechanisms/" + name + "/PositionRotations",
                  "Mechanisms/" + name + "/PositionRot",
                  "Phoenix6/TalonFX-" + m.motorId() + "/Position"),
              "Phoenix6/TalonFX-" + m.motorId() + "/Position");
      String resetT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  name + "/ResetCount",
                  "Mechanisms/" + name + "/ResetCount",
                  "Phoenix6/TalonFX-" + m.motorId() + "/ResetCount"),
              "Phoenix6/TalonFX-" + m.motorId() + "/ResetCount");

      mechanisms.add(
          new MechMotorSpec(
              name,
              m.motorId(),
              role,
              m.statorLimitAmps(),
              isShooter,
              statorT,
              supplyT,
              velT,
              posT,
              resetT));

      if (m.followerMotorId() > 0) {
        String fName = name + " Follower";
        String fStator =
            RobotProfile.resolveFirstAvailableOrDefault(
                availableTopics,
                List.of(
                    name + "/FollowerStatorCurrentA",
                    name + "/FollowerStatorCurrentAmps",
                    "Mechanisms/" + name + "/FollowerStatorAmps",
                    "Phoenix6/TalonFX-" + m.followerMotorId() + "/StatorCurrent"),
                "Phoenix6/TalonFX-" + m.followerMotorId() + "/StatorCurrent");
        String fSupply =
            RobotProfile.resolveFirstAvailableOrDefault(
                availableTopics,
                List.of(
                    name + "/FollowerSupplyCurrentA",
                    name + "/FollowerSupplyCurrentAmps",
                    "Mechanisms/" + name + "/FollowerSupplyAmps",
                    "Phoenix6/TalonFX-" + m.followerMotorId() + "/SupplyCurrent"),
                "Phoenix6/TalonFX-" + m.followerMotorId() + "/SupplyCurrent");
        String fVel =
            RobotProfile.resolveFirstAvailableOrDefault(
                availableTopics,
                List.of(
                    name + "/FollowerVelocityRPS",
                    name + "/FollowerVelocityRps",
                    "Mechanisms/" + name + "/FollowerVelocityRps",
                    "Phoenix6/TalonFX-" + m.followerMotorId() + "/Velocity",
                    velT),
                "Phoenix6/TalonFX-" + m.followerMotorId() + "/Velocity");
        mechanisms.add(
            new MechMotorSpec(
                fName,
                m.followerMotorId(),
                isShooter ? "Flywheel Follower" : "Mechanism Follower",
                m.statorLimitAmps(),
                isShooter,
                fStator,
                fSupply,
                fVel,
                posT,
                resetT));
      }
    }
    return mechanisms;
  }

  static Map<String, int[]> loadSwerveModuleIds(FluxFig fig, String profile) {
    Map<String, int[]> idsByCorner = new LinkedHashMap<>();
    if (fig == null || !fig.getTableNames().contains("swerve_modules")) {
      return idsByCorner;
    }
    List<Map<String, String>> rows = fig.getTableForProfile("swerve_modules", profile);
    for (Map<String, String> row : rows) {
      String corner = findCellIgnoreCase(row, "corner");
      if (corner == null || corner.isBlank()) {
        continue;
      }
      String normCorner = normalizeCornerKey(corner);
      int driveId = parseIntCell(row, "driveMotorId", parseIntCell(row, "driveId", -1));
      int turnId = parseIntCell(row, "turnMotorId", parseIntCell(row, "steerMotorId", -1));
      int cancoderId = parseIntCell(row, "cancoderId", 0);
      if (normCorner != null && driveId > 0) {
        idsByCorner.put(
            normCorner, new int[] {driveId, Math.max(0, turnId), Math.max(0, cancoderId)});
      }
    }
    return idsByCorner;
  }

  static String resolveFluxFigProfileName(FluxFig fig, String requestedRobot) {
    if (requestedRobot != null
        && !requestedRobot.isBlank()
        && !"AUTO".equalsIgnoreCase(requestedRobot)) {
      return requestedRobot;
    }
    String active = fig.getActiveProfile();
    if (active != null && !active.isBlank() && !"DEFAULT".equalsIgnoreCase(active)) {
      return active;
    }
    if (fig.getTableNames().contains("mechanisms")) {
      for (Map<String, String> row : fig.getTable("mechanisms")) {
        String r = row.get("robot");
        if (r != null && !r.isBlank()) {
          return r.trim();
        }
      }
    }
    return "COMP_2027";
  }

  private static String findCellIgnoreCase(Map<String, String> row, String key) {
    if (row.containsKey(key)) {
      return row.get(key);
    }
    String target = key.replace("_", "").toLowerCase(Locale.ROOT);
    for (Map.Entry<String, String> e : row.entrySet()) {
      if (e.getKey().replace("_", "").toLowerCase(Locale.ROOT).equals(target)) {
        return e.getValue();
      }
    }
    return null;
  }

  private static int parseIntCell(Map<String, String> row, String key, int fallback) {
    String raw = findCellIgnoreCase(row, key);
    if (raw == null || raw.isBlank()) {
      return fallback;
    }
    try {
      return Integer.parseInt(raw.trim());
    } catch (NumberFormatException e) {
      return fallback;
    }
  }

  static String normalizeCornerKey(String raw) {
    if (raw == null) {
      return null;
    }
    String u =
        raw.trim().toUpperCase(Locale.ROOT).replace("_", "").replace("-", "").replace(" ", "");
    return switch (u) {
      case "FL", "FRONTLEFT", "0", "MODULE0" -> "FL";
      case "FR", "FRONTRIGHT", "1", "MODULE1" -> "FR";
      case "BL", "BACKLEFT", "REARLEFT", "2", "MODULE2" -> "BL";
      case "BR", "BACKRIGHT", "REARRIGHT", "3", "MODULE3" -> "BR";
      default -> null;
    };
  }
}
