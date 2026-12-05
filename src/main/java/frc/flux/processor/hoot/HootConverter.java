package frc.flux.processor.hoot;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.InvalidPathException;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * Automatically converts CTRE Phoenix 6 {@code .hoot} files into WPILib {@code .wpilog} files using
 * the {@code owlet} CLI when present.
 *
 * <p>Uses {@code owlet -S -F} (full scan) to extract the essential telemetry signal IDs across the
 * entire {@code .hoot} file without {@code -e} truncation. Supports injectable {@link
 * ProcessRunner} Ports for cross-platform unit tests without POSIX shell dependencies.
 */
public final class HootConverter {

  /** Process execution Port for {@code owlet} CLI invocations. */
  @FunctionalInterface
  public interface ProcessRunner {
    ProcessResult run(List<String> command) throws IOException, InterruptedException;
  }

  /** Captured exit code and combined stdout/stderr output from an external command. */
  public record ProcessResult(int exitCode, String output) {}

  private static final ProcessRunner SYSTEM_RUNNER =
      command -> {
        ProcessBuilder pb = new ProcessBuilder(command);
        pb.redirectErrorStream(true);
        Process p = pb.start();
        String output = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        int code = p.waitFor();
        return new ProcessResult(code, output);
      };

  private static final List<String> ESSENTIAL_SIGNAL_KEYWORDS =
      List.of(
          "RobotEnable",
          "SupplyVoltage",
          "MotorVoltage",
          "StatorCurrent",
          "SupplyCurrent",
          "Velocity",
          "Position",
          "Yaw",
          "Pitch",
          "Roll",
          "AngularVelocityZWorld",
          "DeviceTemp",
          "Temperature",
          "FaultField",
          "StickyFaultField",
          "ResetCount",
          "ClosedLoopReference",
          "ClosedLoopError");

  private static final Pattern SCAN_ID_PATTERN = Pattern.compile(":\\s*([0-9a-fA-F]+)\\s*$");

  private HootConverter() {}

  /**
   * Locates the {@code owlet} executable on disk or in {@code PATH}. Never searches world-writable
   * temporary directories (CWE-426/427).
   */
  public static Path findOwlet(Path explicitPath) {
    if (isUsableExecutable(explicitPath)) {
      return explicitPath;
    }
    String userHome = System.getProperty("user.home", "");
    List<Path> candidates = new ArrayList<>();
    if (!userHome.isBlank()) {
      candidates.add(Paths.get(userHome, ".flux", "owlet"));
      candidates.add(Paths.get(userHome, ".flux", "owlet.exe"));
      candidates.add(Paths.get(userHome, "bin", "owlet"));
      candidates.add(Paths.get(userHome, "bin", "owlet.exe"));
    }
    candidates.add(Paths.get("/usr/local/bin/owlet"));
    for (Path c : candidates) {
      if (isUsableExecutable(c)) {
        return c;
      }
    }
    return findOwletInPath(System.getenv("PATH"), File.pathSeparator);
  }

  /**
   * Searches a {@code PATH}-style string for {@code owlet} or {@code owlet.exe}, safely stripping
   * Windows quotes and ignoring malformed entries without throwing {@link InvalidPathException}.
   */
  public static Path findOwletInPath(String pathEnv, String pathSeparator) {
    if (pathEnv == null || pathEnv.isBlank()) {
      return null;
    }
    String sep =
        (pathSeparator == null || pathSeparator.isEmpty()) ? File.pathSeparator : pathSeparator;
    for (String rawDir : pathEnv.split(Pattern.quote(sep))) {
      String cleaned = stripSurroundingQuotes(rawDir.trim());
      if (cleaned.isEmpty()) {
        continue;
      }
      try {
        Path baseDir = Paths.get(cleaned);
        Path bin = baseDir.resolve("owlet");
        if (isUsableExecutable(bin)) {
          return bin;
        }
        Path binExe = baseDir.resolve("owlet.exe");
        if (isUsableExecutable(binExe)) {
          return binExe;
        }
      } catch (InvalidPathException ignored) {
        // Malformed PATH segments (e.g., stray quotes or invalid Windows chars) are skipped safely.
      }
    }
    return null;
  }

  /**
   * Converts any {@code .hoot} files in {@code runDir} into {@code targetOutDir} using the system
   * process runner.
   */
  public static List<Path> convertDirectoryIfNeeded(
      Path runDir, Path targetOutDir, Path owletBinary) throws IOException, InterruptedException {
    return convertDirectoryIfNeeded(runDir, targetOutDir, owletBinary, SYSTEM_RUNNER);
  }

  /**
   * Converts any {@code .hoot} files in {@code runDir} into {@code targetOutDir} using the supplied
   * {@link ProcessRunner} Port.
   */
  public static List<Path> convertDirectoryIfNeeded(
      Path runDir, Path targetOutDir, Path owletBinary, ProcessRunner runner)
      throws IOException, InterruptedException {
    List<Path> produced = new ArrayList<>();
    if (!Files.isDirectory(runDir)) {
      return produced;
    }
    List<Path> hootFiles;
    try (Stream<Path> s = Files.walk(runDir)) {
      hootFiles =
          s.filter(Files::isRegularFile)
              .filter(p -> p.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".hoot"))
              .sorted()
              .toList();
    }
    if (hootFiles.isEmpty()) {
      return produced;
    }
    Files.createDirectories(targetOutDir);
    ProcessRunner effectiveRunner = runner != null ? runner : SYSTEM_RUNNER;
    Path owlet =
        (runner != null && runner != SYSTEM_RUNNER && owletBinary != null)
            ? owletBinary
            : findOwlet(owletBinary);

    for (Path hoot : hootFiles) {
      String fileName = hoot.getFileName().toString();
      String baseName = fileName.substring(0, fileName.length() - 5);
      Path relHoot = runDir.relativize(hoot);
      String outBaseName;
      if (relHoot.getParent() != null) {
        String parentPrefix = relHoot.getParent().toString().replace('\\', '_').replace('/', '_');
        outBaseName = parentPrefix + "_" + baseName;
      } else {
        outBaseName = baseName;
      }
      Path existingInSameDir = hoot.getParent().resolve(baseName + ".wpilog");
      Path existingInRunDir = runDir.resolve(outBaseName + ".wpilog");
      Path outWpilog = targetOutDir.resolve(outBaseName + ".wpilog");

      if (Files.exists(outWpilog) && Files.size(outWpilog) > 1000) {
        produced.add(outWpilog);
        continue;
      }
      if (Files.exists(existingInRunDir) && Files.size(existingInRunDir) > 1000) {
        produced.add(existingInRunDir);
        continue;
      }
      if (Files.exists(existingInSameDir) && Files.size(existingInSameDir) > 1000) {
        produced.add(existingInSameDir);
        continue;
      }
      if (owlet == null) {
        System.err.printf(
            Locale.US,
            " [WARN] Found unconverted .hoot file (%s) in %s, but 'owlet' CLI was not found in PATH"
                + " or ~/.flux/owlet (pass --owlet /path/to/owlet).%n",
            fileName,
            runDir);
        continue;
      }

      List<String> signalIds = scanEssentialSignalIds(owlet, hoot, effectiveRunner);
      List<String> cmd = new ArrayList<>();
      cmd.add(owlet.toAbsolutePath().toString());
      cmd.add(hoot.toAbsolutePath().toString());
      cmd.add(outWpilog.toAbsolutePath().toString());
      cmd.add("-f");
      cmd.add("wpilog");
      cmd.add("--unlicensed");
      if (!signalIds.isEmpty()) {
        cmd.add("-s");
        cmd.add(String.join(",", signalIds));
      }

      effectiveRunner.run(cmd);

      // owlet may return exit code 1 at 100% if the final frame of the .hoot file was truncated at
      // robot power-off; verify that the output .wpilog file was written and non-empty.
      if (Files.exists(outWpilog) && Files.size(outWpilog) > 1000) {
        produced.add(outWpilog);
      }
    }
    return produced;
  }

  /** Backward-compatible overload writing into {@code runDir}. */
  public static List<Path> convertDirectoryIfNeeded(Path runDir, Path owletBinary)
      throws IOException, InterruptedException {
    return convertDirectoryIfNeeded(runDir, runDir, owletBinary, SYSTEM_RUNNER);
  }

  private static List<String> scanEssentialSignalIds(Path owlet, Path hoot, ProcessRunner runner)
      throws IOException, InterruptedException {
    ProcessResult res =
        runner.run(
            List.of(
                owlet.toAbsolutePath().toString(), hoot.toAbsolutePath().toString(), "-S", "-F"));
    String out = res.output() != null ? res.output() : "";

    List<String> ids = new ArrayList<>();
    for (String line : out.split("\\R")) {
      boolean match = false;
      for (String kw : ESSENTIAL_SIGNAL_KEYWORDS) {
        if (line.contains(kw)) {
          match = true;
          break;
        }
      }
      if (match) {
        Matcher m = SCAN_ID_PATTERN.matcher(line);
        if (m.find()) {
          ids.add(m.group(1));
        }
      }
    }
    return ids;
  }

  private static boolean isUsableExecutable(Path p) {
    return p != null && Files.isRegularFile(p) && Files.isExecutable(p);
  }

  private static String stripSurroundingQuotes(String raw) {
    String s = raw;
    while (s.length() >= 2 && s.startsWith("\"") && s.endsWith("\"")) {
      s = s.substring(1, s.length() - 1).trim();
    }
    return s;
  }
}
