package frc.flux.processor.ingest;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RobotProfileResolver;
import frc.flux.processor.model.RunAnalysisReport.AudioRecordingRef;
import frc.flux.processor.model.RunAnalysisReport.CameraSnapshotRef;
import frc.flux.processor.model.RunAnalysisReport.VoiceUtterance;
import frc.lib.fluxfig.FluxContracts;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxJson;
import frc.lib.fluxfig.FluxWpiLogCodec;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * Disk and ZIP bundle ingestion Adapter that discovers and reads all run artifacts ({@code
 * .wpilog}, {@code run-meta.json}, {@code tray-run-meta.json}, {@code system-snapshot.txt}, {@code
 * tuned-snapshot.txt}, {@code mentor-audio.wav}, {@code audio-sync.json}, {@code cam-snapshots/*},
 * and local config directories) into an immutable {@link RunInputs} payload for I/O-free analysis.
 */
public final class RunBundleReader {

  private static final String AUDIO_SYNC_FILENAME = "audio-sync.json";
  private static final String DEFAULT_MENTOR_AUDIO_FILENAME = "mentor-audio.wav";

  /** Immutable bundle of all pre-read inputs for a single match or practice run. */
  public record RunInputs(
      String runId,
      Path runDir,
      Path outRunDir,
      Path configDir,
      Path explicitProfileJson,
      Path localConfigsDir,
      String localProfileJsonText,
      String parentProfileJsonText,
      List<ParsedLog> allLogs,
      List<String> skippedLogWarnings,
      String metaBatteryName,
      String metaGitSha,
      String metaConfigSha,
      String metaVideoUrl,
      double metaVideoOffsetSec,
      int metaLoopPeriodMs,
      List<VoiceUtterance> voiceUtterances,
      AudioRecordingRef audioRecording,
      String systemSnapshotText,
      String tunedSnapshotText,
      String tunedSnapshotSourcePath,
      List<CameraSnapshotRef> cameraSnapshots,
      FluxFig stableBaseFig) {

    public RunInputs {
      allLogs = allLogs == null ? List.of() : List.copyOf(allLogs);
      skippedLogWarnings = skippedLogWarnings == null ? List.of() : List.copyOf(skippedLogWarnings);
      voiceUtterances = voiceUtterances == null ? List.of() : List.copyOf(voiceUtterances);
      cameraSnapshots = cameraSnapshots == null ? List.of() : List.copyOf(cameraSnapshots);
    }
  }

  private RunBundleReader() {}

  /** Reads all files in {@code runDir} into an immutable {@link RunInputs} bundle. */
  public static RunInputs read(
      Path runDir,
      Path outRunDir,
      Path inputRoot,
      Path configDir,
      Path explicitProfileJson,
      String requestedRobotName)
      throws IOException {
    List<Path> wpilogs = discoverWpilogFiles(runDir, outRunDir);
    if (wpilogs.isEmpty()) {
      throw new IOException("No .wpilog files found in " + runDir);
    }

    List<ParsedLog> allLogs = new ArrayList<>();
    List<String> skippedLogWarnings = new ArrayList<>();
    for (Path p : wpilogs) {
      try {
        allLogs.add(FluxWpiLogCodec.read(p));
      } catch (IOException | IllegalArgumentException ex) {
        String reason =
            (ex.getMessage() != null && !ex.getMessage().isBlank())
                ? ex.getMessage()
                : ex.getClass().getSimpleName();
        skippedLogWarnings.add(
            "Skipped unreadable .wpilog: " + p.getFileName() + " (" + reason + ")");
      }
    }
    if (allLogs.isEmpty()) {
      throw new IOException(
          "No readable .wpilog files found in "
              + runDir
              + (skippedLogWarnings.isEmpty() ? "" : ": " + String.join("; ", skippedLogWarnings)));
    }

    String runId = runDir.getFileName() != null ? runDir.getFileName().toString() : "run";
    MetaBundle meta = readRunMetaAndVoice(runDir);
    AudioRecordingRef audioRecording = readAudioRecording(runDir, outRunDir);
    String systemSnapshotText = readSystemSnapshotRecursively(runDir);

    Path foundTuned = RunArchiveDiscovery.findTunedSnapshot(runDir, inputRoot);
    String tunedSnapshotText = null;
    String tunedSnapshotPathStr = null;
    if (foundTuned != null) {
      String raw = Files.readString(foundTuned, StandardCharsets.UTF_8);
      if (!raw.isBlank()) {
        tunedSnapshotText = raw;
        Path effectivePath = foundTuned;
        if (outRunDir != null && !outRunDir.equals(foundTuned.getParent())) {
          Files.createDirectories(outRunDir);
          Path copied = outRunDir.resolve("tuned-snapshot.txt");
          Files.copy(foundTuned, copied, StandardCopyOption.REPLACE_EXISTING);
          effectivePath = copied;
        }
        tunedSnapshotPathStr = effectivePath.toString();
      }
    }

    List<CameraSnapshotRef> cameraSnapshots = discoverCameraSnapshots(runDir);
    Path localConfigsDir = RobotProfileResolver.detectLocalConfigDir(runDir);
    String localProfileJsonText = readOptionalFile(runDir.resolve("robot-profile.json"));
    String parentProfileJsonText =
        runDir.getParent() != null
            ? readOptionalFile(runDir.getParent().resolve("robot-profile.json"))
            : null;

    FluxFig stableBaseFig = null;
    if (configDir != null
        && Files.isDirectory(configDir)
        && Files.isRegularFile(configDir.resolve("parameters.csv"))) {
      try {
        stableBaseFig =
            (requestedRobotName != null
                    && !requestedRobotName.isBlank()
                    && !"AUTO".equalsIgnoreCase(requestedRobotName))
                ? FluxFig.load(configDir, requestedRobotName)
                : FluxFig.load(configDir);
      } catch (IllegalArgumentException ignored) {
        // Validation errors on explicit --config-dir are reported fail-closed by
        // RobotProfileResolver.
      }
    }

    return new RunInputs(
        runId,
        runDir,
        outRunDir,
        configDir,
        explicitProfileJson,
        localConfigsDir,
        localProfileJsonText,
        parentProfileJsonText,
        allLogs,
        skippedLogWarnings,
        meta.batteryName(),
        meta.gitSha(),
        meta.configSha(),
        meta.videoUrl(),
        meta.videoOffsetSec(),
        meta.loopPeriodMs(),
        meta.utterances(),
        audioRecording,
        systemSnapshotText,
        tunedSnapshotText,
        tunedSnapshotPathStr,
        cameraSnapshots,
        stableBaseFig);
  }

  /** Discovers one or more run directories under {@code root}. */
  public static List<Path> discoverRunDirectories(Path root) throws IOException {
    return RunArchiveDiscovery.discoverRunDirectories(root);
  }

  /** Discovers all raw (non-{@code merged.wpilog}) {@code .wpilog} files in a run directory. */
  public static List<Path> discoverWpilogFiles(Path runDir, Path outRunDir) throws IOException {
    return RunArchiveDiscovery.discoverWpilogFiles(runDir, outRunDir);
  }

  /** Extracts a ZIP archive into {@code targetDir} with strict zip-slip path containment checks. */
  public static void extractZipArchive(Path zipFile, Path targetDir) throws IOException {
    RunArchiveDiscovery.extractZipArchive(zipFile, targetDir);
  }

  /** Recursively deletes a temporary extraction directory without throwing on cleanup errors. */
  public static void deleteDirectoryRecursively(Path dir) {
    RunArchiveDiscovery.deleteDirectoryRecursively(dir);
  }

  /** Recursively locates {@code system-snapshot*.txt} inside {@code runDir}. */
  public static Path findSystemSnapshotRecursively(Path runDir) {
    return RunArchiveDiscovery.findSystemSnapshotRecursively(runDir);
  }

  private static String readSystemSnapshotRecursively(Path runDir) {
    Path snap = findSystemSnapshotRecursively(runDir);
    if (snap == null) {
      return null;
    }
    try {
      String text = Files.readString(snap, StandardCharsets.UTF_8);
      return text.isBlank() ? null : text;
    } catch (IOException e) {
      return null;
    }
  }

  private record MetaBundle(
      String batteryName,
      String gitSha,
      String configSha,
      String videoUrl,
      double videoOffsetSec,
      int loopPeriodMs,
      List<VoiceUtterance> utterances) {}

  private static MetaBundle readRunMetaAndVoice(Path runDir) throws IOException {
    String battery = "";
    String gitSha = "";
    String configSha = "";
    String videoUrl = "";
    double videoOffsetSec = 0.0;
    int loopPeriodMs = 0;
    List<VoiceUtterance> utterances = new ArrayList<>();

    if (runDir != null && Files.isDirectory(runDir)) {
      List<Path> metaFiles = new ArrayList<>();
      Path primaryMeta = runDir.resolve(FluxContracts.RUN_META_FILENAME);
      if (Files.isRegularFile(primaryMeta)) {
        metaFiles.add(primaryMeta);
      }
      Path trayMeta = runDir.resolve(FluxContracts.TRAY_RUN_META_FILENAME);
      if (Files.isRegularFile(trayMeta) && !metaFiles.contains(trayMeta)) {
        metaFiles.add(trayMeta);
      }
      try (Stream<Path> s = Files.list(runDir)) {
        for (Path p : s.filter(Files::isRegularFile).sorted().toList()) {
          String fn = p.getFileName().toString();
          if (fn.endsWith(".meta.json") && !metaFiles.contains(p)) {
            metaFiles.add(p);
          }
        }
      }

      for (Path metaFile : metaFiles) {
        String json = Files.readString(metaFile, StandardCharsets.UTF_8);
        Map<String, String> obj;
        try {
          obj = FluxJson.parseFlatObject(json);
        } catch (IllegalArgumentException ignored) {
          continue;
        }
        if (battery.isBlank()) {
          String battName = FluxJson.optionalString(obj, "batteryName", "");
          String namedBatt = FluxJson.optionalString(obj, "namedBattery", "");
          if (!battName.isBlank() && !"UNSET".equalsIgnoreCase(battName)) {
            battery = battName.trim();
          } else if (!namedBatt.isBlank() && !"UNSET".equalsIgnoreCase(namedBatt)) {
            battery = namedBatt.trim();
          }
        }
        if (gitSha.isBlank()) {
          gitSha = FluxJson.optionalString(obj, "gitSha", "");
        }
        if (configSha.isBlank()) {
          configSha =
              FluxJson.optionalString(
                  obj,
                  FluxContracts.CONFIG_SHA256_KEY,
                  FluxJson.optionalString(obj, FluxContracts.CONFIG_SHA_KEY, ""));
        }
        if (videoUrl.isBlank()) {
          videoUrl = FluxJson.optionalString(obj, "videoUrl", "");
        }
        if (videoOffsetSec == 0.0) {
          try {
            videoOffsetSec = FluxJson.optionalDouble(obj, "videoOffsetSec", 0.0);
          } catch (IllegalArgumentException ignored) {
          }
        }
        if (loopPeriodMs <= 0) {
          try {
            long lp = FluxJson.optionalLong(obj, "loopPeriodMs", 0L);
            if (lp > 0L && lp <= 200L) {
              loopPeriodMs = (int) lp;
            }
          } catch (IllegalArgumentException ignored) {
          }
        }
        String voiceNotesRaw = obj.get("voiceNotes");
        if (voiceNotesRaw != null && !voiceNotesRaw.isBlank()) {
          utterances.addAll(parseJsonVoiceNotesArray(voiceNotesRaw));
        }
      }

      Map<String, String> roleFiles = new LinkedHashMap<>();
      roleFiles.put("voice-notes.txt", "DRIVER");
      roleFiles.put("audio-driver.txt", "DRIVER");
      roleFiles.put("audio-operator.txt", "OPERATOR");
      roleFiles.put("audio-coach.txt", "COACH");
      for (Map.Entry<String, String> entry : roleFiles.entrySet()) {
        Path f = runDir.resolve(entry.getKey());
        if (Files.isRegularFile(f)) {
          for (String line : Files.readAllLines(f, StandardCharsets.UTF_8)) {
            parseVoiceLine(line, entry.getValue(), utterances);
          }
        }
      }

      Path oggFile = runDir.resolve("driver-audio.ogg");
      if (utterances.isEmpty() && Files.isRegularFile(oggFile) && isLegacyTextCueStub(oggFile)) {
        try {
          for (String line : Files.readAllLines(oggFile, StandardCharsets.UTF_8)) {
            String trimmed = line.trim();
            if (trimmed.startsWith("CUE|")) {
              String role = "DRIVER";
              double t = 0.0;
              String text = "";
              for (String token : trimmed.substring(4).split("\\|", 3)) {
                if (token.startsWith("role=")) {
                  role = token.substring(5).trim();
                } else if (token.startsWith("t=")) {
                  try {
                    t = Double.parseDouble(token.substring(2).trim());
                  } catch (NumberFormatException ignored) {
                  }
                } else if (token.startsWith("text=")) {
                  text = token.substring(5).trim();
                }
              }
              if (!text.isBlank()) {
                utterances.add(new VoiceUtterance(role, t, text));
              }
            }
          }
        } catch (java.nio.charset.CharacterCodingException ignored) {
          // Real binary audio container; do not parse as text cues.
        }
      }
    }

    utterances.sort(Comparator.comparingDouble(VoiceUtterance::timeSec));
    return new MetaBundle(
        battery, gitSha, configSha, videoUrl, videoOffsetSec, loopPeriodMs, utterances);
  }

  private static AudioRecordingRef readAudioRecording(Path runDir, Path outRunDir)
      throws IOException {
    if (runDir == null || !Files.isDirectory(runDir)) {
      return null;
    }
    Path syncFile = runDir.resolve(AUDIO_SYNC_FILENAME);
    boolean syncPresent = Files.isRegularFile(syncFile);
    String audioFileName = DEFAULT_MENTOR_AUDIO_FILENAME;
    long enableEpochMs = 0L;
    long disableEpochMs = 0L;
    double durationSec = Double.NaN;
    int sampleRateHz = 16000;
    long pcmBytes = 0L;
    boolean micAvailable = true;

    if (syncPresent) {
      String raw = Files.readString(syncFile, StandardCharsets.UTF_8);
      try {
        Map<String, String> obj = FluxJson.parseFlatObject(raw);
        String declared = FluxJson.optionalString(obj, "audioFile", DEFAULT_MENTOR_AUDIO_FILENAME);
        if (isSafeSingleFileName(declared)) {
          audioFileName = declared;
        }
        enableEpochMs = FluxJson.optionalLong(obj, "enableEpochMs", 0L);
        disableEpochMs = FluxJson.optionalLong(obj, "disableEpochMs", 0L);
        sampleRateHz = (int) FluxJson.optionalLong(obj, "sampleRateHz", 16000L);
        pcmBytes = FluxJson.optionalLong(obj, "pcmBytes", 0L);
        durationSec = FluxJson.optionalDouble(obj, "durationSec", Double.NaN);
        String micRaw = obj.get("micAvailable");
        if (micRaw != null && "false".equalsIgnoreCase(micRaw.trim())) {
          micAvailable = false;
        }
      } catch (IllegalArgumentException ignored) {
        // Malformed audio-sync.json falls back to checking mentor-audio.wav directly.
      }
    }

    Path audioPath = runDir.resolve(audioFileName);
    if (!Files.isRegularFile(audioPath)) {
      Path fallbackWav = runDir.resolve(DEFAULT_MENTOR_AUDIO_FILENAME);
      if (Files.isRegularFile(fallbackWav)) {
        audioPath = fallbackWav;
        audioFileName = DEFAULT_MENTOR_AUDIO_FILENAME;
      } else {
        return null;
      }
    }

    long fileSize = Files.size(audioPath);
    if (pcmBytes <= 0L && fileSize > 44L) {
      pcmBytes = fileSize - 44L;
    }
    if (!Double.isFinite(durationSec)) {
      if (pcmBytes > 0L && sampleRateHz > 0) {
        durationSec = pcmBytes / (sampleRateHz * 2.0);
      } else if (enableEpochMs > 0L && disableEpochMs >= enableEpochMs) {
        durationSec = (disableEpochMs - enableEpochMs) / 1000.0;
      } else {
        durationSec = 0.0;
      }
    }

    if (outRunDir != null && !outRunDir.equals(runDir)) {
      Files.createDirectories(outRunDir);
      Files.copy(audioPath, outRunDir.resolve(audioFileName), StandardCopyOption.REPLACE_EXISTING);
      if (syncPresent) {
        Files.copy(
            syncFile, outRunDir.resolve(AUDIO_SYNC_FILENAME), StandardCopyOption.REPLACE_EXISTING);
      }
    }

    return new AudioRecordingRef(
        audioFileName,
        audioFileName,
        enableEpochMs,
        disableEpochMs,
        durationSec,
        sampleRateHz,
        pcmBytes,
        micAvailable,
        syncPresent);
  }

  private static boolean isSafeSingleFileName(String name) {
    if (name == null || name.isBlank()) {
      return false;
    }
    return !name.contains("/")
        && !name.contains("\\")
        && !name.contains("..")
        && !name.contains(":");
  }

  private static List<VoiceUtterance> parseJsonVoiceNotesArray(String arrayJson) {
    List<VoiceUtterance> list = new ArrayList<>();
    List<String> objects = RobotProfile.splitJsonObjectArray(arrayJson);
    if (!objects.isEmpty()) {
      for (String objStr : objects) {
        try {
          Map<String, String> obj = FluxJson.parseFlatObject(objStr);
          String role =
              FluxJson.optionalString(
                  obj, "role", FluxJson.optionalString(obj, "speaker", "DRIVER"));
          double t =
              FluxJson.optionalDouble(
                  obj,
                  "timeSec",
                  FluxJson.optionalDouble(
                      obj, "timestampSec", FluxJson.optionalDouble(obj, "t", 0.0)));
          String text =
              FluxJson.optionalString(obj, "text", FluxJson.optionalString(obj, "transcript", ""));
          if (!text.isBlank()) {
            list.add(new VoiceUtterance(role, t, text));
          }
        } catch (IllegalArgumentException ignored) {
        }
      }
      return list;
    }
    // Fallback: array of plain strings ["6.2 | DRIVER | Felt a hard battery sag"]
    Pattern strP = Pattern.compile("\"((?:\\\\.|[^\"\\\\])+)\"");
    Matcher m = strP.matcher(arrayJson);
    while (m.find()) {
      parseVoiceLine(m.group(1).replace("\\\"", "\"").replace("\\\\", "\\"), "DRIVER", list);
    }
    return list;
  }

  private static void parseVoiceLine(
      String rawLine, String defaultRole, List<VoiceUtterance> target) {
    String trimmed = rawLine.trim();
    if (trimmed.isEmpty() || trimmed.startsWith("#")) {
      return;
    }
    String[] parts = trimmed.split("\\|", 3);
    if (parts.length == 3) {
      try {
        double t = Double.parseDouble(parts[0].trim());
        target.add(new VoiceUtterance(parts[1].trim(), t, parts[2].trim()));
      } catch (NumberFormatException ignored) {
      }
    } else {
      int colon = trimmed.indexOf(':');
      if (colon > 0) {
        try {
          double t = Double.parseDouble(trimmed.substring(0, colon).trim());
          target.add(new VoiceUtterance(defaultRole, t, trimmed.substring(colon + 1).trim()));
        } catch (NumberFormatException ignored) {
        }
      }
    }
  }

  private static boolean isLegacyTextCueStub(Path file) {
    byte[] magic = "OggS-FLUX-3MIC-V1".getBytes(StandardCharsets.US_ASCII);
    try (InputStream in = Files.newInputStream(file)) {
      byte[] head = in.readNBytes(magic.length);
      if (head.length < magic.length) {
        return false;
      }
      for (int i = 0; i < magic.length; i++) {
        if (head[i] != magic[i]) {
          return false;
        }
      }
      return true;
    } catch (IOException e) {
      return false;
    }
  }

  /**
   * Discovers event-triggered camera snapshots under {@code cam-snapshots/} or {@code snapshots/}.
   */
  public static List<CameraSnapshotRef> discoverCameraSnapshots(Path runDir) {
    return RunArchiveDiscovery.discoverCameraSnapshots(runDir);
  }

  private static String readOptionalFile(Path file) throws IOException {
    if (file == null || !Files.isRegularFile(file)) {
      return null;
    }
    return Files.readString(file, StandardCharsets.UTF_8);
  }
}
