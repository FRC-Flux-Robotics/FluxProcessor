package frc.flux.processor.ingest;

import frc.flux.processor.model.RunAnalysisReport.CameraSnapshotRef;
import frc.lib.fluxfig.FluxContracts;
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
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;

/**
 * Archive extraction, run/log discovery, snapshot lookup, and temporary-directory cleanup Adapter
 * shared by {@link RunBundleReader} and offline calibration/SLAM tools.
 */
public final class RunArchiveDiscovery {

  private static final String AUDIO_SYNC_FILENAME = "audio-sync.json";
  private static final Pattern SNAPSHOT_TIME_PATTERN =
      Pattern.compile("(?i)(?:t|ts|time)[_-]?([0-9]+(?:\\.[0-9]+)?)s?");
  private static final Pattern GENERIC_FLOAT_PATTERN = Pattern.compile("([0-9]+\\.[0-9]+)");

  private RunArchiveDiscovery() {}

  /** Discovers one or more run directories under {@code root}. */
  public static List<Path> discoverRunDirectories(Path root) throws IOException {
    if (!Files.isDirectory(root)) {
      return List.of();
    }
    if (hasDirectLogFiles(root) || (hasRunMarkerFile(root) && hasRecursiveLogFiles(root))) {
      return List.of(root);
    }
    List<Path> subDirs;
    try (Stream<Path> s = Files.list(root)) {
      subDirs =
          s.filter(Files::isDirectory)
              .sorted(Comparator.comparing(p -> p.getFileName().toString()))
              .toList();
    }
    List<Path> valid = new ArrayList<>();
    for (Path sub : subDirs) {
      if (hasRecursiveLogFiles(sub)) {
        valid.add(sub);
      }
    }
    if (!valid.isEmpty()) {
      return valid;
    }
    return hasRecursiveLogFiles(root) ? List.of(root) : List.of();
  }

  /** Discovers all raw (non-{@code merged.wpilog}) {@code .wpilog} files in a run directory. */
  public static List<Path> discoverWpilogFiles(Path runDir, Path outRunDir) throws IOException {
    Map<String, Path> byRelKey = new LinkedHashMap<>();
    collectWpilogs(runDir, byRelKey);
    if (outRunDir != null && !outRunDir.equals(runDir)) {
      collectWpilogs(outRunDir, byRelKey);
    }
    return new ArrayList<>(byRelKey.values());
  }

  private static void collectWpilogs(Path dir, Map<String, Path> target) throws IOException {
    if (dir == null || !Files.isDirectory(dir)) {
      return;
    }
    try (Stream<Path> s = Files.walk(dir)) {
      for (Path p : s.filter(Files::isRegularFile).sorted().toList()) {
        String lower = p.getFileName().toString().toLowerCase(Locale.ROOT);
        if (lower.endsWith(".wpilog") && !lower.equals("merged.wpilog")) {
          String key = dir.relativize(p).toString().replace('\\', '/');
          target.put(key, p);
        }
      }
    }
  }

  /** Extracts a ZIP archive into {@code targetDir} with strict zip-slip path containment checks. */
  public static void extractZipArchive(Path zipFile, Path targetDir) throws IOException {
    Files.createDirectories(targetDir);
    Path normalizedRoot = targetDir.toAbsolutePath().normalize();
    try (InputStream fis = Files.newInputStream(zipFile);
        ZipInputStream zis = new ZipInputStream(fis, StandardCharsets.UTF_8)) {
      ZipEntry entry;
      while ((entry = zis.getNextEntry()) != null) {
        Path outPath = normalizedRoot.resolve(entry.getName()).normalize();
        if (!outPath.startsWith(normalizedRoot)) {
          throw new IOException(
              "Blocked zip-slip entry outside target directory: " + entry.getName());
        }
        if (entry.isDirectory()) {
          Files.createDirectories(outPath);
        } else {
          if (outPath.getParent() != null) {
            Files.createDirectories(outPath.getParent());
          }
          Files.copy(zis, outPath, StandardCopyOption.REPLACE_EXISTING);
        }
        zis.closeEntry();
      }
    }
  }

  /** Recursively deletes a temporary extraction directory without throwing on cleanup errors. */
  public static void deleteDirectoryRecursively(Path dir) {
    if (dir == null || !Files.exists(dir)) {
      return;
    }
    try (Stream<Path> walk = Files.walk(dir)) {
      walk.sorted(Comparator.reverseOrder())
          .forEach(p -> {
            try {
              Files.deleteIfExists(p);
            } catch (IOException ignored) {
            }
          });
    } catch (IOException ignored) {
    }
  }

  /** Recursively locates {@code system-snapshot*.txt} inside {@code runDir}. */
  public static Path findSystemSnapshotRecursively(Path runDir) {
    if (runDir == null || !Files.isDirectory(runDir)) {
      return null;
    }
    Path direct = runDir.resolve(FluxContracts.SYSTEM_SNAPSHOT_FILENAME);
    if (Files.isRegularFile(direct)) {
      return direct;
    }
    try (Stream<Path> s = Files.walk(runDir)) {
      return s.filter(Files::isRegularFile)
          .filter(p -> {
            String n = p.getFileName().toString().toLowerCase(Locale.ROOT);
            return n.equals(FluxContracts.SYSTEM_SNAPSHOT_FILENAME)
                || (n.startsWith("system-snapshot") && n.endsWith(".txt"));
          })
          .sorted(Comparator.comparing(Path::toString))
          .findFirst()
          .orElse(null);
    } catch (IOException e) {
      return null;
    }
  }

  /** Recursively locates {@code tuned-snapshot.txt} inside {@code runDir} or {@code inputRoot}. */
  public static Path findTunedSnapshot(Path runDir, Path inputRoot) {
    List<String> names = List.of("tuned-snapshot.txt", "fluxfig-tuned-snapshot.txt");
    if (runDir != null && Files.isDirectory(runDir)) {
      for (String name : names) {
        Path direct = runDir.resolve(name);
        if (Files.isRegularFile(direct)) {
          return direct;
        }
      }
      try (Stream<Path> walk = Files.walk(runDir)) {
        Path nested =
            walk.filter(Files::isRegularFile)
                .filter(p -> {
                  String fn = p.getFileName().toString().toLowerCase(Locale.ROOT);
                  return fn.equals("tuned-snapshot.txt") || fn.equals("fluxfig-tuned-snapshot.txt");
                })
                .sorted(Comparator.comparing(Path::toString))
                .findFirst()
                .orElse(null);
        if (nested != null) {
          return nested;
        }
      } catch (IOException ignored) {
      }
    }
    if (inputRoot != null && Files.isDirectory(inputRoot) && !inputRoot.equals(runDir)) {
      for (String name : names) {
        Path direct = inputRoot.resolve(name);
        if (Files.isRegularFile(direct)) {
          return direct;
        }
      }
    }
    return null;
  }

  /**
   * Discovers event-triggered camera snapshots under {@code cam-snapshots/} or {@code snapshots/}.
   */
  public static List<CameraSnapshotRef> discoverCameraSnapshots(Path runDir) {
    if (runDir == null || !Files.isDirectory(runDir)) {
      return List.of();
    }
    List<CameraSnapshotRef> refs = new ArrayList<>();
    for (String sub : new String[] {"cam-snapshots", "snapshots"}) {
      Path dir = runDir.resolve(sub);
      if (!Files.isDirectory(dir)) {
        continue;
      }
      try (Stream<Path> s = Files.list(dir)) {
        for (Path p : s.sorted(Comparator.comparing(x -> x.getFileName().toString())).toList()) {
          String fn = p.getFileName().toString();
          String lower = fn.toLowerCase(Locale.ROOT);
          if (!lower.endsWith(".jpg") && !lower.endsWith(".jpeg") && !lower.endsWith(".png")) {
            continue;
          }
          refs.add(
              new CameraSnapshotRef(
                  fn,
                  inferCameraName(fn),
                  inferSnapshotTimestamp(fn),
                  inferTriggerReason(fn),
                  sub + "/" + fn));
        }
      } catch (IOException ignored) {
      }
    }
    refs.sort(Comparator.comparingDouble(CameraSnapshotRef::timestampSec));
    return List.copyOf(refs);
  }

  private static String inferCameraName(String fileName) {
    String lower = fileName.toLowerCase(Locale.ROOT);
    for (int i = 0; i <= 3; i++) {
      if (lower.contains("limelightsc" + i)) {
        return "limelightsc" + i;
      }
      if (lower.contains("usb" + i)) {
        return "USB-" + i;
      }
      if (lower.contains("ov9281-" + (i + 1)) || lower.contains("ov9281_" + (i + 1))) {
        return "OV9281-" + (i + 1);
      }
    }
    int us = fileName.indexOf('_');
    return us > 0 ? fileName.substring(0, us) : "Camera-0";
  }

  private static double inferSnapshotTimestamp(String fileName) {
    Matcher m = SNAPSHOT_TIME_PATTERN.matcher(fileName);
    if (m.find()) {
      try {
        return Double.parseDouble(m.group(1));
      } catch (NumberFormatException ignored) {
      }
    }
    Matcher nm = GENERIC_FLOAT_PATTERN.matcher(fileName);
    if (nm.find()) {
      try {
        return Double.parseDouble(nm.group(1));
      } catch (NumberFormatException ignored) {
      }
    }
    return 0.0;
  }

  private static String inferTriggerReason(String fileName) {
    String lower = fileName.toLowerCase(Locale.ROOT);
    if (lower.contains("prematch") || lower.contains("lock") || lower.contains("seed")) {
      return "PRE_MATCH_LOCK";
    }
    if (lower.contains("jump") || lower.contains("handoff") || lower.contains("reject")) {
      return "POSE_JUMP";
    }
    if (lower.contains("shot") || lower.contains("score") || lower.contains("cycle")) {
      return "SHOT_OR_SCORE";
    }
    if (lower.contains("voice") || lower.contains("audio")) {
      return "VOICE_NOTE";
    }
    return "EVENT_BURST";
  }

  private static boolean hasRunMarkerFile(Path dir) {
    return Files.isRegularFile(dir.resolve(FluxContracts.RUN_META_FILENAME))
        || Files.isRegularFile(dir.resolve(FluxContracts.TRAY_RUN_META_FILENAME))
        || Files.isRegularFile(dir.resolve(FluxContracts.SYSTEM_SNAPSHOT_FILENAME))
        || Files.isRegularFile(dir.resolve(AUDIO_SYNC_FILENAME));
  }

  private static boolean hasDirectLogFiles(Path dir) throws IOException {
    try (Stream<Path> s = Files.list(dir)) {
      return s.filter(Files::isRegularFile).anyMatch(RunArchiveDiscovery::isRawLogFile);
    }
  }

  private static boolean hasRecursiveLogFiles(Path dir) throws IOException {
    try (Stream<Path> s = Files.walk(dir, 5)) {
      return s.filter(Files::isRegularFile).anyMatch(RunArchiveDiscovery::isRawLogFile);
    }
  }

  private static boolean isRawLogFile(Path p) {
    String n = p.getFileName().toString().toLowerCase(Locale.ROOT);
    return (n.endsWith(".wpilog") && !n.equals("merged.wpilog")) || n.endsWith(".hoot");
  }
}
