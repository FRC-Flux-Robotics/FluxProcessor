package frc.flux.processor.report;

import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;
import java.awt.image.DataBufferByte;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Standalone Headless 3D Autonomous Simulation Video ({@code .mp4}) and Interactive Canvas ({@code
 * .html}) Renderer inside {@code FluxProcessor} ({@code --render-auto}).
 *
 * <p>Delegates JSON serialization/parsing to {@link AutoSimFrameParser}, HTML template generation
 * to {@link AutoSimHtmlTemplate}, and 3D Java2D painting to {@link AutoSimScenePainter}.
 */
public final class AutoSimVideoRenderer {

  public static final int WIDTH = 960;
  public static final int HEIGHT = 540;
  public static final int FPS = 25;

  /** Canonical 2026 REBUILT Blue Alliance Hub center in WPILib Blue coordinates. */
  public static final double HUB_BLUE_X = 4.626;

  public static final double HUB_BLUE_Y = 4.035;
  public static final double HUB_TOP_Z = 1.83;
  public static final double HUB_RADIUS_M = 0.62;

  private static volatile Boolean ffmpegAvailable = null;

  private AutoSimVideoRenderer() {}

  /** Single 25 Hz (40 ms) snapshot of the simulated robot during an autonomous run. */
  public record AutoFrame(
      double timeSec,
      double xMeters,
      double yMeters,
      double headingRad,
      double vxMps,
      double vyMps,
      double omegaRadPerSec,
      double elevatorHeightM,
      double armAngleRad,
      double intakeRollerRps,
      double batteryVoltage,
      double driveStatorAmps,
      double accelScale,
      String stateLabel) {
    /** 2026 FUEL shooter velocity in RPS (stored in the shared telemetry slot). */
    public double shooterRps() {
      return accelScale;
    }

    /** 2026 FUEL hood angle in motor rotations (stored in the shared telemetry slot). */
    public double hoodRotations() {
      return elevatorHeightM;
    }
  }

  /** 3D parabolic ballistic trajectory of a fired 2026 {@code FUEL} game piece. */
  public record ShotArc(
      int shotId,
      double launchTimeSec,
      double flightTimeSec,
      double startX,
      double startY,
      double startZ,
      double targetX,
      double targetY,
      double targetZ,
      double apexZ,
      boolean scored) {

    /** Evaluates the 3D ball position {@code {x, y, z}} at normalized flight fraction {@code u}. */
    public double[] positionAt(double u) {
      double clamped = Math.max(0.0, Math.min(1.0, u));
      double x = startX + clamped * (targetX - startX);
      double y = startY + clamped * (targetY - startY);
      double midLinearZ = 0.5 * (startZ + targetZ);
      double z =
          (1.0 - clamped) * startZ
              + clamped * targetZ
              + 4.0 * clamped * (1.0 - clamped) * (apexZ - midLinearZ);
      return new double[] {x, y, z};
    }
  }

  /** Floor {@code FUEL} game piece that disappears once picked up at {@code pickedUpTimeSec}. */
  public record FloorFuelBall(double xMeters, double yMeters, double pickedUpTimeSec) {}

  /** Parsed payload from {@code student-auto-frames.json}. */
  public record AutoSimPayload(
      String routineName,
      String robotName,
      boolean field2026Shooting,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      String autoWarning) {
    public AutoSimPayload(
        String routineName,
        String robotName,
        boolean field2026Shooting,
        List<AutoFrame> frames,
        List<ShotArc> shots,
        List<FloorFuelBall> floorBalls) {
      this(routineName, robotName, field2026Shooting, frames, shots, floorBalls, "");
    }
  }

  /** Checks once per JVM process whether {@code ffmpeg} is available on {@code PATH}. */
  public static boolean isFfmpegAvailable() {
    Boolean cached = ffmpegAvailable;
    if (cached != null) {
      return cached;
    }
    try {
      Process p =
          new ProcessBuilder("ffmpeg", "-version")
              .redirectOutput(ProcessBuilder.Redirect.DISCARD)
              .redirectError(ProcessBuilder.Redirect.DISCARD)
              .start();
      boolean finished = p.waitFor(3, TimeUnit.SECONDS);
      if (!finished) {
        p.destroyForcibly();
      }
      boolean ok = finished && p.exitValue() == 0;
      ffmpegAvailable = ok;
      return ok;
    } catch (Exception e) {
      ffmpegAvailable = false;
      return false;
    }
  }

  /** Reads {@code student-auto-frames.json} and renders {@code .html} and {@code .mp4}. */
  public static AutoSimPayload renderFromJson(Path jsonFile, Path outputDir) throws IOException {
    String raw = Files.readString(jsonFile, StandardCharsets.UTF_8);
    AutoSimPayload payload = AutoSimFrameParser.parseFramesJson(raw);
    if (payload.autoWarning() != null && !payload.autoWarning().isBlank()) {
      System.out.println("[renderAuto] WARNING: " + payload.autoWarning());
    }
    Files.createDirectories(outputDir);
    Path targetJson = outputDir.resolve("student-auto-frames.json");
    if (!jsonFile.toAbsolutePath().normalize().equals(targetJson.toAbsolutePath().normalize())) {
      AutoSimFrameParser.writeFramesJson(
          targetJson,
          payload.routineName(),
          payload.robotName(),
          payload.frames(),
          payload.shots(),
          payload.floorBalls(),
          payload.field2026Shooting(),
          payload.autoWarning());
    }
    AutoSimHtmlTemplate.writeInteractiveHtml(
        outputDir.resolve("student-auto.html"),
        payload.routineName(),
        payload.robotName(),
        payload.frames(),
        payload.shots(),
        payload.floorBalls(),
        payload.field2026Shooting(),
        payload.autoWarning());
    renderMp4(
        outputDir.resolve("student-auto.mp4"),
        payload.routineName(),
        payload.robotName(),
        payload.frames(),
        payload.shots(),
        payload.floorBalls(),
        payload.field2026Shooting(),
        payload.autoWarning());
    return payload;
  }

  /** Renders frames JSON, interactive HTML, and optional MP4 into {@code outputDir}. */
  public static void renderAll(
      Path outputDir,
      String routineName,
      String robotName,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026Shooting)
      throws IOException {
    Files.createDirectories(outputDir);
    AutoSimFrameParser.writeFramesJson(
        outputDir.resolve("student-auto-frames.json"),
        routineName,
        robotName,
        frames,
        shots,
        floorBalls,
        field2026Shooting,
        "");
    AutoSimHtmlTemplate.writeInteractiveHtml(
        outputDir.resolve("student-auto.html"),
        routineName,
        robotName,
        frames,
        shots,
        floorBalls,
        field2026Shooting,
        "");
    renderMp4(
        outputDir.resolve("student-auto.mp4"),
        routineName,
        robotName,
        frames,
        shots,
        floorBalls,
        field2026Shooting,
        "");
  }

  public static AutoSimPayload parseFramesJson(String json) {
    return AutoSimFrameParser.parseFramesJson(json);
  }

  public static void writeFramesJson(
      Path jsonFile,
      String routineName,
      String robotName,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026)
      throws IOException {
    AutoSimFrameParser.writeFramesJson(
        jsonFile, routineName, robotName, frames, shots, floorBalls, field2026, "");
  }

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
    AutoSimFrameParser.writeFramesJson(
        jsonFile, routineName, robotName, frames, shots, floorBalls, field2026, autoWarning);
  }

  static boolean isEmptyStudentStarter(
      String routineName, List<AutoFrame> frames, List<ShotArc> shots) {
    if (routineName == null
        || !routineName.toUpperCase(Locale.US).startsWith("STUDENT")
        || !shots.isEmpty()) {
      return false;
    }
    double pathLengthM = 0.0;
    for (int i = 1; i < frames.size(); i++) {
      pathLengthM +=
          Math.hypot(
              frames.get(i).xMeters() - frames.get(i - 1).xMeters(),
              frames.get(i).yMeters() - frames.get(i - 1).yMeters());
    }
    return pathLengthM < 0.02;
  }

  private static void renderMp4(
      Path mp4File,
      String routineName,
      String robotName,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026Shooting,
      String autoWarning)
      throws IOException {
    if (frames.isEmpty()) {
      return;
    }
    if (!isFfmpegAvailable()) {
      System.out.println(
          "[renderAuto] Info: ffmpeg not found on PATH — skipped student-auto.mp4 (open"
              + " student-auto.html in your browser for the full 3D viewer).");
      return;
    }

    ProcessBuilder pb =
        new ProcessBuilder(
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "bgr24",
            "-s",
            WIDTH + "x" + HEIGHT,
            "-r",
            String.valueOf(FPS),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-crf",
            "22",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            mp4File.toAbsolutePath().toString());
    pb.redirectOutput(ProcessBuilder.Redirect.DISCARD);
    pb.redirectError(ProcessBuilder.Redirect.DISCARD);

    try {
      Process proc = pb.start();
      BufferedImage img = new BufferedImage(WIDTH, HEIGHT, BufferedImage.TYPE_3BYTE_BGR);
      byte[] bgrBytes = ((DataBufferByte) img.getRaster().getDataBuffer()).getData();
      Graphics2D g = img.createGraphics();
      g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
      g.setRenderingHint(
          RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);

      double camX = 0.4;
      double camY = 0.2;
      double totalDuration = frames.get(frames.size() - 1).timeSec();

      try (OutputStream stdin = proc.getOutputStream()) {
        for (int idx = 0; idx < frames.size(); idx++) {
          AutoFrame f = frames.get(idx);
          if (field2026Shooting) {
            camX = 3.15;
            camY = 4.10;
          } else if (idx == 0) {
            camX = f.xMeters() * 0.35;
            camY = f.yMeters() * 0.35;
          } else {
            camX = camX * 0.90 + (f.xMeters() * 0.35) * 0.10;
            camY = camY * 0.90 + (f.yMeters() * 0.35) * 0.10;
          }
          AutoSimScenePainter.renderFrame(
              g,
              routineName,
              robotName,
              frames,
              shots,
              floorBalls,
              field2026Shooting,
              idx,
              camX,
              camY,
              totalDuration,
              autoWarning);
          stdin.write(bgrBytes);
        }
        stdin.flush();
      } finally {
        g.dispose();
      }

      if (!proc.waitFor(60, TimeUnit.SECONDS)) {
        proc.destroyForcibly();
      }
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
