package frc.flux.processor.model;

import frc.flux.processor.model.RobotProfile.CornerConfig;
import frc.flux.processor.model.RobotProfile.MechMotorSpec;
import frc.flux.processor.model.RobotProfileResolver.ResolvedProfile;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.util.ArrayList;
import java.util.Collections;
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
 * Package-private AdvantageKit and Phoenix 6 topic-adaptation and auto-discovery helper for {@link
 * RobotProfileResolver}.
 */
final class RobotProfileTopicDiscovery {

  private static final Pattern TALON_PATTERN =
      Pattern.compile("(?:^|/)Phoenix6/TalonFX-(\\d+)/([A-Za-z0-9_]+)$");
  private static final Pattern PIGEON_PATTERN =
      Pattern.compile("(?:^|/)Phoenix6/Pigeon2-(\\d+)/SupplyVoltage$");

  private RobotProfileTopicDiscovery() {}

  static RobotProfile adaptProfileToTopics(RobotProfile base, Set<String> availableTopics) {
    if (availableTopics == null || availableTopics.isEmpty()) {
      return base;
    }
    Map<String, CornerConfig> adaptedCorners = new LinkedHashMap<>();
    String[][] defs = {
      {"FL", "0", "FrontLeft"},
      {"FR", "1", "FrontRight"},
      {"BL", "2", "BackLeft"},
      {"BR", "3", "BackRight"}
    };
    for (String[] def : defs) {
      String cKey = def[0];
      CornerConfig orig = base.corners().get(cKey);
      if (orig == null) {
        continue;
      }
      String idx = def[1];
      String longName = def[2];
      String dStator =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.driveStatorTopic(),
                  "Drive/Module" + idx + "/DriveStatorCurrentAmps",
                  "Drive/Module" + cKey + "/DriveStatorCurrentAmps",
                  "Drive/Module" + longName + "/DriveStatorCurrentAmps",
                  "Drive/Module" + idx + "/DriveCurrentAmps",
                  "Phoenix6/TalonFX-" + orig.driveMotorId() + "/StatorCurrent"),
              orig.driveStatorTopic());
      String dSupply =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.driveSupplyTopic(),
                  "Drive/Module" + idx + "/DriveSupplyCurrentAmps",
                  "Drive/Module" + cKey + "/DriveSupplyCurrentAmps",
                  "Drive/Module" + longName + "/DriveSupplyCurrentAmps",
                  "Phoenix6/TalonFX-" + orig.driveMotorId() + "/SupplyCurrent"),
              orig.driveSupplyTopic());
      String dVel =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.driveVelocityTopic(),
                  "Drive/Module" + idx + "/DriveVelocityRadPerSec",
                  "Drive/Module" + idx + "/DriveVelocityMetersPerSec",
                  "Drive/Module" + idx + "/DriveVelocityRps",
                  "Drive/Module" + cKey + "/DriveVelocityRadPerSec",
                  "Phoenix6/TalonFX-" + orig.driveMotorId() + "/Velocity"),
              orig.driveVelocityTopic());
      String sStator =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.steerStatorTopic(),
                  "Drive/Module" + idx + "/TurnStatorCurrentAmps",
                  "Drive/Module" + cKey + "/TurnStatorCurrentAmps",
                  "Drive/Module" + longName + "/TurnStatorCurrentAmps",
                  "Drive/Module" + idx + "/TurnCurrentAmps",
                  "Phoenix6/TalonFX-" + orig.steerMotorId() + "/StatorCurrent"),
              orig.steerStatorTopic());
      adaptedCorners.put(
          cKey,
          new CornerConfig(
              cKey,
              orig.driveMotorId(),
              orig.steerMotorId(),
              orig.cancoderId(),
              dStator,
              dSupply,
              dVel,
              sStator));
    }

    List<MechMotorSpec> adaptedMechs = new ArrayList<>();
    for (MechMotorSpec orig : base.mechanisms()) {
      String name = orig.name();
      String statorT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.statorTopic(),
                  name + "/StatorCurrentAmps",
                  name + "/StatorCurrentA",
                  name + "/LeaderStatorCurrentA",
                  "Mechanisms/" + name + "/StatorCurrentAmps",
                  "Mechanisms/" + name + "/LeaderStatorAmps"),
              orig.statorTopic());
      String supplyT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.supplyTopic(),
                  name + "/SupplyCurrentAmps",
                  name + "/SupplyCurrentA",
                  "Mechanisms/" + name + "/SupplyCurrentAmps",
                  "Mechanisms/" + name + "/LeaderSupplyAmps"),
              orig.supplyTopic());
      String velT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.velocityTopic(),
                  name + "/VelocityRPS",
                  name + "/VelocityRps",
                  "Mechanisms/" + name + "/VelocityRPS",
                  "Mechanisms/" + name + "/VelocityRps"),
              orig.velocityTopic());
      String posT =
          RobotProfile.resolveFirstAvailableOrDefault(
              availableTopics,
              List.of(
                  orig.positionTopic(),
                  name + "/PositionRotations",
                  name + "/PositionRot",
                  "Mechanisms/" + name + "/PositionRotations",
                  "Mechanisms/" + name + "/PositionRot"),
              orig.positionTopic());
      adaptedMechs.add(
          new MechMotorSpec(
              orig.name(),
              orig.motorId(),
              orig.role(),
              orig.currentLimitAmps(),
              orig.isShooter(),
              statorT,
              supplyT,
              velT,
              posT,
              orig.resetTopic()));
    }
    if (adaptedMechs.isEmpty()) {
      adaptedMechs.addAll(discoverGenericMechanisms(availableTopics));
    }
    return new RobotProfile(
        base.robotName(),
        base.pigeonId(),
        base.wheelRadiusMeters(),
        base.driveGearRatio(),
        adaptedCorners,
        adaptedMechs);
  }

  static boolean matchesAnyCornerTopic(RobotProfile profile, Set<String> allTopics) {
    for (CornerConfig c : profile.corners().values()) {
      if (topicPresent(allTopics, c.driveStatorTopic())
          || topicPresent(allTopics, c.driveVelocityTopic())) {
        return true;
      }
    }
    return false;
  }

  static ResolvedProfile autoDiscoverProfile(
      String robotName,
      boolean explicitRobotSpecified,
      List<ParsedLog> allLogs,
      Set<String> allTopics,
      List<String> warnings) {
    int pigeonId = 0;
    for (String t : allTopics) {
      Matcher pm = PIGEON_PATTERN.matcher(t);
      if (pm.find()) {
        pigeonId = Integer.parseInt(pm.group(1));
        break;
      }
    }

    Map<String, CornerConfig> akitCorners = discoverAdvantageKitCorners(allTopics);
    if (akitCorners.size() == 4) {
      List<MechMotorSpec> mechs = discoverGenericMechanisms(allTopics);
      RobotProfile profile =
          new RobotProfile(robotName, pigeonId, 0.0508, 6.12, akitCorners, mechs);
      String src =
          explicitRobotSpecified
              ? "Preset:" + robotName + " (AdvantageKit-topics)"
              : "AutoDiscover:AdvantageKit (" + robotName + ")";
      return new ResolvedProfile(profile, src, warnings);
    }

    Set<Integer> driveBusTalons = new LinkedHashSet<>();
    Set<Integer> allTalons = new LinkedHashSet<>();
    for (ParsedLog log : allLogs) {
      String fName = log.sourcePath().getFileName().toString().toLowerCase(Locale.ROOT);
      boolean isDriveFile = fName.contains("drive") || fName.contains("swerve");
      for (String t : log.allDoubleSeries().keySet()) {
        Matcher tm = TALON_PATTERN.matcher(t);
        if (tm.find()) {
          int id = Integer.parseInt(tm.group(1));
          allTalons.add(id);
          if (isDriveFile) {
            driveBusTalons.add(id);
          }
        }
      }
    }

    Set<Integer> candidateDriveBus = driveBusTalons.size() >= 4 ? driveBusTalons : allTalons;
    Map<String, CornerConfig> corners = new LinkedHashMap<>();
    Set<Integer> usedCornerIds = new LinkedHashSet<>();

    if (candidateDriveBus.size() >= 4) {
      List<Integer> sortedByVel = new ArrayList<>(candidateDriveBus);
      sortedByVel.sort(
          Comparator.comparingDouble(
                  (Integer id) -> -maxSeriesValue(allLogs, "Phoenix6/TalonFX-" + id + "/Velocity"))
              .thenComparingInt(Integer::intValue));

      List<Integer> driveIds = new ArrayList<>(sortedByVel.subList(0, 4));
      Collections.sort(driveIds);
      List<Integer> remaining = new ArrayList<>(candidateDriveBus);
      remaining.removeAll(driveIds);
      Collections.sort(remaining);

      String[] cornerNames = {"FL", "FR", "BL", "BR"};
      for (int i = 0; i < 4; i++) {
        int dId = driveIds.get(i);
        int sId = i < remaining.size() ? remaining.get(i) : 0;
        usedCornerIds.add(dId);
        if (sId > 0) {
          usedCornerIds.add(sId);
        }
        corners.put(cornerNames[i], new CornerConfig(cornerNames[i], dId, sId, 0));
      }
    }

    List<MechMotorSpec> mechanisms = new ArrayList<>();
    List<Integer> mechIds = new ArrayList<>(allTalons);
    mechIds.removeAll(usedCornerIds);
    Collections.sort(mechIds);
    for (int mId : mechIds) {
      double peakVel = maxSeriesValue(allLogs, "Phoenix6/TalonFX-" + mId + "/Velocity");
      boolean isFastFlywheel = peakVel > 35.0;
      String role = isFastFlywheel ? "High-Speed Roller / Shooter" : "Mechanism Motor";
      mechanisms.add(new MechMotorSpec("Motor " + mId, mId, role, 40.0, isFastFlywheel));
    }

    if (mechanisms.isEmpty()) {
      mechanisms.addAll(discoverGenericMechanisms(allTopics));
    }

    RobotProfile profile = new RobotProfile(robotName, pigeonId, 0.0508, 6.12, corners, mechanisms);
    String src =
        explicitRobotSpecified
            ? "Preset:" + robotName + " (fallback)"
            : (corners.isEmpty()
                ? "AutoDiscover:Minimal (" + robotName + ")"
                : "AutoDiscover:Phoenix6 (" + robotName + ")");
    return new ResolvedProfile(profile, src, warnings);
  }

  private static boolean topicPresent(Set<String> allTopics, String topic) {
    if (topic == null || topic.isBlank()) {
      return false;
    }
    String clean = topic.startsWith("/") ? topic.substring(1) : topic;
    return allTopics.contains(topic)
        || allTopics.contains(clean)
        || allTopics.contains("/" + clean)
        || allTopics.contains("/AdvantageKit/" + clean)
        || allTopics.contains("/AdvantageKit/RealOutputs/" + clean)
        || allTopics.contains("/RealOutputs/" + clean);
  }

  private static Map<String, CornerConfig> discoverAdvantageKitCorners(Set<String> allTopics) {
    Map<String, CornerConfig> corners = new LinkedHashMap<>();
    String[][] mappings = {
      {"FL", "0", "FL", "FrontLeft"},
      {"FR", "1", "FR", "FrontRight"},
      {"BL", "2", "BL", "BackLeft"},
      {"BR", "3", "BR", "BackRight"}
    };
    for (int idx = 0; idx < mappings.length; idx++) {
      String corner = mappings[idx][0];
      String dStator =
          RobotProfile.findFirstMatchingTopic(
              allTopics,
              List.of(
                  "Drive/Module" + idx + "/DriveStatorCurrentAmps",
                  "Drive/Module" + corner + "/DriveStatorCurrentAmps",
                  "Drive/Module" + mappings[idx][3] + "/DriveStatorCurrentAmps",
                  "Drive/Module" + idx + "/DriveCurrentAmps",
                  "Drive/Module" + corner + "/DriveCurrentAmps",
                  "Drive/Module" + mappings[idx][3] + "/DriveCurrentAmps",
                  "Swerve/Module" + idx + "/DriveStatorCurrentAmps",
                  "Swerve/Module" + idx + "/DriveCurrentAmps",
                  "Drive/DriveCurrentAmps[" + idx + "]"));
      String dSupply =
          RobotProfile.findFirstMatchingTopic(
              allTopics,
              List.of(
                  "Drive/Module" + idx + "/DriveSupplyCurrentAmps",
                  "Drive/Module" + corner + "/DriveSupplyCurrentAmps",
                  "Drive/Module" + mappings[idx][3] + "/DriveSupplyCurrentAmps",
                  "Drive/DriveSupplyCurrentAmps[" + idx + "]"));
      String dVel =
          RobotProfile.findFirstMatchingTopic(
              allTopics,
              List.of(
                  "Drive/Module" + idx + "/DriveVelocityRadPerSec",
                  "Drive/Module" + idx + "/DriveVelocityMetersPerSec",
                  "Drive/Module" + idx + "/DriveVelocityRps",
                  "Drive/Module" + corner + "/DriveVelocityRadPerSec",
                  "Drive/Module" + corner + "/DriveVelocityMetersPerSec",
                  "Drive/Module" + mappings[idx][3] + "/DriveVelocityRadPerSec"));
      String sStator =
          RobotProfile.findFirstMatchingTopic(
              allTopics,
              List.of(
                  "Drive/Module" + idx + "/TurnStatorCurrentAmps",
                  "Drive/Module" + corner + "/TurnStatorCurrentAmps",
                  "Drive/Module" + mappings[idx][3] + "/TurnStatorCurrentAmps",
                  "Drive/Module" + idx + "/TurnCurrentAmps",
                  "Drive/Module" + idx + "/SteerCurrentAmps",
                  "Drive/Module" + corner + "/TurnCurrentAmps",
                  "Drive/TurnCurrentAmps[" + idx + "]"));
      if (dStator != null || dVel != null) {
        corners.put(
            corner,
            new CornerConfig(
                corner,
                idx + 1,
                idx + 5,
                idx + 9,
                dStator != null ? dStator : "",
                dSupply != null ? dSupply : "",
                dVel != null ? dVel : "",
                sStator != null ? sStator : ""));
      }
    }
    return corners;
  }

  private static List<MechMotorSpec> discoverGenericMechanisms(Set<String> allTopics) {
    List<MechMotorSpec> mechs = new ArrayList<>();
    Map<String, String> statorBySubsys = new LinkedHashMap<>();
    Map<String, String> supplyBySubsys = new LinkedHashMap<>();
    Map<String, String> velBySubsys = new LinkedHashMap<>();
    Map<String, String> posBySubsys = new LinkedHashMap<>();

    for (String t : allTopics) {
      String lower = t.toLowerCase(Locale.ROOT);
      if (lower.contains("drive")
          || lower.contains("swerve")
          || lower.contains("module")
          || lower.contains("systemstats")
          || lower.contains("powerdistribution")
          || lower.contains("battery")
          || lower.contains("driverstation")
          || lower.contains("performance")
          || lower.contains("loggedrobot")
          || lower.contains("logger")
          || lower.contains("vision")
          || lower.contains("prematch")
          || lower.contains("fluxfig")
          || lower.contains("radiostatus")
          || lower.contains("phoenix")
          || lower.contains("networkinputs")
          || lower.contains("realmetadata")
          || lower.contains("superstructure")
          || lower.contains("odometry")
          || lower.contains("fuelsim")
          || lower.contains("fluxaudit")
          || lower.contains("shopstress")
          || lower.contains("geofence")) {
        continue;
      }
      int lastSlash = t.lastIndexOf('/');
      if (lastSlash <= 0) {
        continue;
      }
      String prefix = t.substring(0, lastSlash);
      String leaf = t.substring(lastSlash + 1).toLowerCase(Locale.ROOT);
      if (leaf.contains("supply")) {
        supplyBySubsys.putIfAbsent(prefix, t);
      } else if (leaf.contains("stator") || leaf.contains("current") || leaf.contains("amps")) {
        if (!leaf.contains("follower")) {
          statorBySubsys.putIfAbsent(prefix, t);
        }
      } else if ((leaf.contains("velocity") || leaf.contains("rpm") || leaf.contains("rps"))
          && !leaf.startsWith("target")) {
        velBySubsys.putIfAbsent(prefix, t);
      } else if ((leaf.contains("position") || leaf.contains("angle") || leaf.contains("height"))
          && !leaf.startsWith("target")) {
        posBySubsys.putIfAbsent(prefix, t);
      }
    }

    int syntheticId = 1;
    for (Map.Entry<String, String> e : statorBySubsys.entrySet()) {
      String prefix = e.getKey();
      String cleanName = prefix.startsWith("/") ? prefix.substring(1) : prefix;
      cleanName =
          cleanName
              .replace("AdvantageKit/RealOutputs/", "")
              .replace("AdvantageKit/", "")
              .replace("RealOutputs/", "")
              .replace("Mechanisms/", "");
      boolean isShooter =
          cleanName.toLowerCase(Locale.ROOT).contains("shoot")
              || cleanName.toLowerCase(Locale.ROOT).contains("flywheel")
              || cleanName.toLowerCase(Locale.ROOT).contains("launcher");
      mechs.add(
          new MechMotorSpec(
              cleanName,
              syntheticId++,
              isShooter ? "Shooter / Launcher" : "Subsystem",
              40.0,
              isShooter,
              e.getValue(),
              supplyBySubsys.getOrDefault(prefix, ""),
              velBySubsys.getOrDefault(prefix, ""),
              posBySubsys.getOrDefault(prefix, ""),
              ""));
    }
    return mechs;
  }

  private static double maxSeriesValue(List<ParsedLog> logs, String topic) {
    double max = 0.0;
    for (ParsedLog log : logs) {
      for (var s : log.getDoubleSeries(topic)) {
        double v = Math.abs(s.value());
        if (v > max) {
          max = v;
        }
      }
    }
    return max;
  }
}
