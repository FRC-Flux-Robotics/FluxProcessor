package frc.flux.processor.model;

import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import frc.lib.fluxfig.FluxWpiLogCodec.StringSample;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Truthful {@link RobotProfile} resolver that reports exact provenance ({@link ResolvedProfile})
 * and fails closed when a present configuration directory is invalid unless explicitly overridden
 * via {@code --robot}.
 */
public final class RobotProfileResolver {

  /**
   * Thrown when a present configuration directory fails strict validation without {@code --robot}.
   */
  public static final class InvalidConfigException extends IllegalArgumentException {
    public InvalidConfigException(String message, Throwable cause) {
      super(message, cause);
    }

    public InvalidConfigException(String message) {
      super(message);
    }
  }

  /** Resolved robot profile paired with its provenance source label and any non-fatal warnings. */
  public record ResolvedProfile(RobotProfile profile, String source, List<String> warnings) {
    public ResolvedProfile {
      source = (source == null || source.isBlank()) ? "Unknown" : source;
      warnings = warnings == null ? List.of() : List.copyOf(warnings);
    }
  }

  private RobotProfileResolver() {}

  /** Resolves the effective profile for {@code allLogs} and {@code runDir}. */
  public static ResolvedProfile resolveForLogs(
      RobotProfile requested, List<ParsedLog> allLogs, Path runDir) {
    return resolve(requested, null, null, null, null, null, allLogs, runDir);
  }

  /**
   * Resolves the effective {@link RobotProfile} with explicit provenance tracking across CLI {@code
   * --config-dir}, CLI {@code --profile}, embedded {@code /FluxFig/EffectiveSnapshot}, local {@code
   * configs/} or {@code parameters.csv}, local/parent {@code robot-profile.json}, explicit {@code
   * --robot} preset, and topic auto-discovery.
   */
  public static ResolvedProfile resolve(
      RobotProfile requested,
      Path explicitConfigDir,
      Path explicitProfileJson,
      Path localConfigsDir,
      String localProfileJsonText,
      String parentProfileJsonText,
      List<ParsedLog> allLogs,
      Path runDir) {
    Set<String> allTopics = collectAllTopics(allLogs);
    List<String> warnings = new ArrayList<>();

    boolean explicitRobotSpecified =
        requested != null && !"AUTO".equalsIgnoreCase(requested.robotName());
    String requestedName = explicitRobotSpecified ? requested.robotName() : null;

    if (explicitConfigDir != null) {
      FluxFig fig = loadAndValidateStrictConfigDir(explicitConfigDir, requestedName);
      RobotProfile profile = RobotProfile.fromFluxFig(fig, requestedName, allTopics);
      return new ResolvedProfile(
          profile,
          "CLI:--config-dir ("
              + explicitConfigDir.getFileName()
              + " -> "
              + profile.robotName()
              + ")",
          warnings);
    }

    if (explicitProfileJson != null) {
      try {
        RobotProfile loaded = RobotProfile.fromJson(explicitProfileJson);
        RobotProfile adapted = RobotProfileTopicDiscovery.adaptProfileToTopics(loaded, allTopics);
        return new ResolvedProfile(
            adapted,
            "CLI:--profile ("
                + explicitProfileJson.getFileName()
                + " -> "
                + adapted.robotName()
                + ")",
            warnings);
      } catch (IOException | IllegalArgumentException ex) {
        throw new InvalidConfigException(
            "Invalid --profile JSON file '" + explicitProfileJson + "': " + ex.getMessage(), ex);
      }
    }

    String snapshotText = RobotProfile.extractFluxFigSnapshotFromLogs(allLogs);
    if (snapshotText != null && !snapshotText.isBlank()) {
      try {
        FluxFig fig = FluxFig.fromEffectiveSnapshot(snapshotText);
        String explicitLogRobot = extractRobotIdentityFromLogs(allLogs);
        String targetProfile = requestedName != null ? requestedName : explicitLogRobot;
        RobotProfile profile = RobotProfile.fromFluxFig(fig, targetProfile, allTopics);
        return new ResolvedProfile(
            profile, "Log:/FluxFig/EffectiveSnapshot (" + profile.robotName() + ")", warnings);
      } catch (RuntimeException ex) {
        if (!explicitRobotSpecified) {
          throw new InvalidConfigException(
              "Invalid /FluxFig/EffectiveSnapshot in .wpilog: " + ex.getMessage(), ex);
        }
        warnings.add(
            "Ignoring unreadable /FluxFig/EffectiveSnapshot because --robot "
                + requestedName
                + " was explicitly specified ("
                + ex.getMessage()
                + ").");
      }
    }

    Path candidateCfgDir = localConfigsDir;
    if (candidateCfgDir == null && runDir != null) {
      candidateCfgDir = detectLocalConfigDir(runDir);
    }
    if (candidateCfgDir != null) {
      try {
        FluxFig fig = loadAndValidateStrictConfigDir(candidateCfgDir, requestedName);
        RobotProfile profile = RobotProfile.fromFluxFig(fig, requestedName, allTopics);
        String label =
            (runDir != null && candidateCfgDir.equals(runDir))
                ? "RunDir:parameters.csv"
                : "RunDir:" + candidateCfgDir.getFileName() + "/";
        return new ResolvedProfile(profile, label + " (" + profile.robotName() + ")", warnings);
      } catch (RuntimeException ex) {
        if (!explicitRobotSpecified) {
          throw new InvalidConfigException(
              "Invalid FluxFig config directory at '" + candidateCfgDir + "': " + ex.getMessage(),
              ex);
        }
        warnings.add(
            "Config directory '"
                + candidateCfgDir.getFileName()
                + "' failed validation and was bypassed because --robot "
                + requestedName
                + " was specified: "
                + ex.getMessage());
      }
    }

    String jsonPayload = localProfileJsonText;
    String jsonSourceLabel = "RunDir:robot-profile.json";
    if (jsonPayload == null && runDir != null) {
      Path localProfile = runDir.resolve("robot-profile.json");
      if (Files.isRegularFile(localProfile)) {
        try {
          jsonPayload = Files.readString(localProfile);
        } catch (IOException ex) {
          if (!explicitRobotSpecified) {
            throw new InvalidConfigException(
                "Unreadable robot-profile.json at '" + localProfile + "': " + ex.getMessage(), ex);
          }
          warnings.add(
              "Unreadable robot-profile.json ignored due to explicit --robot: " + ex.getMessage());
        }
      }
    }
    if (jsonPayload == null && !explicitRobotSpecified) {
      if (parentProfileJsonText != null) {
        jsonPayload = parentProfileJsonText;
        jsonSourceLabel = "ParentDir:robot-profile.json";
      } else if (runDir != null && runDir.getParent() != null) {
        Path parentProfile = runDir.getParent().resolve("robot-profile.json");
        if (Files.isRegularFile(parentProfile)) {
          try {
            jsonPayload = Files.readString(parentProfile);
            jsonSourceLabel = "ParentDir:robot-profile.json";
          } catch (IOException ex) {
            throw new InvalidConfigException(
                "Unreadable parent robot-profile.json at '"
                    + parentProfile
                    + "': "
                    + ex.getMessage(),
                ex);
          }
        }
      }
    }
    if (jsonPayload != null) {
      try {
        RobotProfile parsed = RobotProfile.fromJsonString(jsonPayload);
        return new ResolvedProfile(
            parsed, jsonSourceLabel + " (" + parsed.robotName() + ")", warnings);
      } catch (IllegalArgumentException ex) {
        if (!explicitRobotSpecified) {
          throw new InvalidConfigException(
              "Invalid " + jsonSourceLabel + ": " + ex.getMessage(), ex);
        }
        warnings.add(
            "Invalid "
                + jsonSourceLabel
                + " bypassed because --robot "
                + requestedName
                + " was specified: "
                + ex.getMessage());
      }
    }

    if (explicitRobotSpecified && !requested.corners().isEmpty()) {
      RobotProfile adapted = RobotProfileTopicDiscovery.adaptProfileToTopics(requested, allTopics);
      if (RobotProfileTopicDiscovery.matchesAnyCornerTopic(adapted, allTopics)) {
        return new ResolvedProfile(
            adapted, "Preset:" + adapted.robotName() + " (topic-matched)", warnings);
      }
    }

    if (allTopics.contains("Phoenix6/Pigeon2-12/Yaw")
        || allTopics.contains("Phoenix6/Pigeon2-12/SupplyVoltage")) {
      String customName =
          explicitRobotSpecified ? requested.robotName() : RobotProfile.CHASSIS_3.robotName();
      RobotProfile profile =
          new RobotProfile(
              customName,
              RobotProfile.CHASSIS_3.pigeonId(),
              RobotProfile.CHASSIS_3.wheelRadiusMeters(),
              RobotProfile.CHASSIS_3.driveGearRatio(),
              RobotProfile.CHASSIS_3.corners(),
              RobotProfile.CHASSIS_3.mechanisms());
      String src =
          explicitRobotSpecified
              ? "Preset:" + customName + " (Phoenix6-12)"
              : "AutoDiscover:Phoenix6(CHASSIS_3)";
      return new ResolvedProfile(profile, src, warnings);
    }

    if (allTopics.contains("Phoenix6/Pigeon2-20/Yaw")
        || allTopics.contains("Phoenix6/Pigeon2-20/SupplyVoltage")
        || (allTopics.contains("Phoenix6/TalonFX-2/StatorCurrent")
            && allTopics.contains("Phoenix6/TalonFX-11/Velocity"))) {
      String customName =
          explicitRobotSpecified ? requested.robotName() : RobotProfile.FUEL.robotName();
      RobotProfile profile =
          new RobotProfile(
              customName,
              RobotProfile.FUEL.pigeonId(),
              RobotProfile.FUEL.wheelRadiusMeters(),
              RobotProfile.FUEL.driveGearRatio(),
              RobotProfile.FUEL.corners(),
              RobotProfile.FUEL.mechanisms());
      String src =
          explicitRobotSpecified
              ? "Preset:" + customName + " (Phoenix6-20)"
              : "AutoDiscover:Phoenix6(FUEL)";
      return new ResolvedProfile(profile, src, warnings);
    }

    if (allTopics.contains("Phoenix6/Pigeon2-24/Yaw")
        || allTopics.contains("Phoenix6/Pigeon2-24/SupplyVoltage")) {
      String customName =
          explicitRobotSpecified ? requested.robotName() : RobotProfile.CORAL.robotName();
      RobotProfile profile =
          new RobotProfile(
              customName,
              RobotProfile.CORAL.pigeonId(),
              RobotProfile.CORAL.wheelRadiusMeters(),
              RobotProfile.CORAL.driveGearRatio(),
              RobotProfile.CORAL.corners(),
              RobotProfile.CORAL.mechanisms());
      String src =
          explicitRobotSpecified
              ? "Preset:" + customName + " (Phoenix6-24)"
              : "AutoDiscover:Phoenix6(CORAL)";
      return new ResolvedProfile(profile, src, warnings);
    }

    String inferredName =
        explicitRobotSpecified ? requested.robotName() : inferRobotNameFromLogs(allLogs, runDir);
    return RobotProfileTopicDiscovery.autoDiscoverProfile(
        inferredName, explicitRobotSpecified, allLogs, allTopics, warnings);
  }

  /** Detects a present FluxFig config directory inside {@code runDir}, if any. */
  public static Path detectLocalConfigDir(Path runDir) {
    if (runDir == null || !Files.isDirectory(runDir)) {
      return null;
    }
    Path configsSubdir = runDir.resolve("configs");
    if (Files.isDirectory(configsSubdir) && hasAnyCsvFile(configsSubdir)) {
      return configsSubdir;
    }
    if (Files.isRegularFile(runDir.resolve("parameters.csv"))) {
      return runDir;
    }
    return null;
  }

  /**
   * Loads and runs {@link FluxFig#validateStrict()} on {@code configDir}, failing closed on error.
   */
  public static FluxFig loadAndValidateStrictConfigDir(Path configDir, String requestedName) {
    if (configDir == null || !Files.isDirectory(configDir)) {
      throw new InvalidConfigException("Config directory does not exist: " + configDir);
    }
    final FluxFig fig;
    try {
      fig =
          (requestedName != null
                  && !requestedName.isBlank()
                  && !"AUTO".equalsIgnoreCase(requestedName))
              ? FluxFig.load(configDir, requestedName)
              : FluxFig.load(configDir);
    } catch (RuntimeException ex) {
      throw new InvalidConfigException(
          "Failed to load FluxFig config directory '" + configDir + "': " + ex.getMessage(), ex);
    }
    List<String> errors = fig.validateStrict();
    if (!errors.isEmpty()) {
      throw new InvalidConfigException(
          "FluxFig strict validation failed ("
              + errors.size()
              + " error(s)): "
              + String.join("; ", errors));
    }
    return fig;
  }

  private static boolean hasAnyCsvFile(Path dir) {
    try (var s = Files.list(dir)) {
      return s.filter(Files::isRegularFile)
          .anyMatch(p -> p.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".csv"));
    } catch (IOException ex) {
      return false;
    }
  }

  private static Set<String> collectAllTopics(List<ParsedLog> allLogs) {
    Set<String> allTopics = new LinkedHashSet<>();
    if (allLogs != null) {
      for (ParsedLog log : allLogs) {
        allTopics.addAll(log.entriesByName().keySet());
        allTopics.addAll(log.allDoubleSeries().keySet());
      }
    }
    return allTopics;
  }

  private static String extractRobotIdentityFromLogs(List<ParsedLog> allLogs) {
    String[] keys = {
      "/FluxFig/ActiveProfile",
      "FluxFig/ActiveProfile",
      "/AdvantageKit/RealOutputs/FluxFig/ActiveProfile",
      "/RealOutputs/FluxFig/ActiveProfile",
      "/RealMetadata/FluxFigProfile",
      "/AdvantageKit/RealMetadata/FluxFigProfile",
      "/RealMetadata/RobotIdentity",
      "/AdvantageKit/RealMetadata/RobotIdentity",
      "/RobotIdentity/Id",
      "RobotIdentity/Id",
      "/AdvantageKit/Robot",
      "/RealOutputs/Robot",
      "Robot"
    };
    for (ParsedLog log : allLogs) {
      for (String k : keys) {
        List<StringSample> s = log.getStringSeries(k);
        if (!s.isEmpty() && !s.get(0).value().isBlank()) {
          return s.get(0).value().trim();
        }
      }
    }
    return null;
  }

  private static String inferRobotNameFromLogs(List<ParsedLog> allLogs, Path runDir) {
    String[] metaKeys = {
      "/RealMetadata/RobotIdentity",
      "/AdvantageKit/RealMetadata/RobotIdentity",
      "/RealMetadata/FluxFigProfile",
      "/AdvantageKit/RealMetadata/FluxFigProfile",
      "/AdvantageKit/Robot",
      "/RealOutputs/Robot",
      "Robot",
      "/Metadata/Robot",
      "/Metadata/ProjectName",
      "ProjectName"
    };
    for (ParsedLog log : allLogs) {
      for (String k : metaKeys) {
        List<StringSample> s = log.getStringSeries(k);
        if (!s.isEmpty() && !s.get(0).value().isBlank()) {
          return s.get(0).value().trim();
        }
      }
    }
    if (runDir != null && runDir.getFileName() != null) {
      String folder = runDir.getFileName().toString().toUpperCase(Locale.ROOT);
      if (folder.contains("CHASSIS_3")) {
        return "CHASSIS_3";
      }
      if (folder.contains("PRACTICE_2027")) {
        return "PRACTICE_2027";
      }
      if (folder.contains("COMP_2027")) {
        return "COMP_2027";
      }
      if (folder.contains("CORAL")) {
        return "CORAL";
      }
      if (folder.contains("FUEL")) {
        return "FUEL";
      }
    }
    return "FRC-ROBOT";
  }
}
