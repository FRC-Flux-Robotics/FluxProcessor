package frc.flux.processor.report;

import static frc.flux.processor.report.AutoSimVideoRenderer.HEIGHT;
import static frc.flux.processor.report.AutoSimVideoRenderer.HUB_BLUE_X;
import static frc.flux.processor.report.AutoSimVideoRenderer.HUB_BLUE_Y;
import static frc.flux.processor.report.AutoSimVideoRenderer.WIDTH;

import frc.flux.processor.report.AutoSimVideoRenderer.AutoFrame;
import frc.flux.processor.report.AutoSimVideoRenderer.FloorFuelBall;
import frc.flux.processor.report.AutoSimVideoRenderer.ShotArc;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.util.List;
import java.util.Locale;

/**
 * Package-private 2D HUD banner, telemetry footer, and top-down minimap overlay painter for {@link
 * AutoSimScenePainter}.
 */
final class AutoSimHudPainter {

  private AutoSimHudPainter() {}

  static void drawHudOverlay(
      Graphics2D g,
      String routineName,
      String robotName,
      AutoFrame f,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      boolean field2026,
      double totalDuration,
      String autoWarning) {
    g.setColor(new Color(15, 23, 42, 235));
    g.fillRect(0, 0, WIDTH, 46);
    g.setColor(new Color(56, 189, 248));
    g.fillRect(0, 44, WIDTH, 2);

    g.setFont(new Font("SansSerif", Font.BOLD, 13));
    g.setColor(Color.WHITE);
    String headerTitle = "FLUX 10413 • " + routineName + " (" + robotName + ")";
    while (headerTitle.length() > 24 && g.getFontMetrics().stringWidth(headerTitle) > 528) {
      headerTitle = headerTitle.substring(0, headerTitle.length() - 4) + "...";
    }
    g.drawString(headerTitle, 16, 28);

    if (autoWarning != null && !autoWarning.isBlank()) {
      g.setColor(new Color(185, 28, 28, 235));
      g.fillRoundRect(16, 54, 700, 26, 8, 8);
      g.setFont(new Font("SansSerif", Font.BOLD, 11));
      g.setColor(Color.WHITE);
      String clipped =
          autoWarning.length() > 96 ? autoWarning.substring(0, 93) + "..." : autoWarning;
      g.drawString("SafeAuto Warning: " + clipped, 26, 71);
    } else if (AutoSimVideoRenderer.isEmptyStudentStarter(routineName, frames, shots)) {
      g.setColor(new Color(29, 78, 216, 232));
      g.fillRoundRect(16, 56, 706, 26, 8, 8);
      g.setFont(new Font("SansSerif", Font.BOLD, 11));
      g.setColor(Color.WHITE);
      g.drawString(
          "STUDENT NOTE: Empty starter — edit createStudentDefaultAuto() & run ./gradlew"
              + " renderAuto",
          26,
          73);
    }

    g.setFont(new Font("Monospaced", Font.BOLD, 15));
    g.setColor(new Color(56, 189, 248));
    g.drawString(
        String.format(Locale.US, "T = %5.2fs / %4.1fs", f.timeSec(), totalDuration), 560, 29);

    g.setColor(stateColor(f.stateLabel(), 230));
    g.fillRoundRect(745, 10, 195, 26, 8, 8);
    g.setFont(new Font("SansSerif", Font.BOLD, 12));
    g.setColor(new Color(15, 23, 42));
    g.drawString("STATE: " + f.stateLabel(), 757, 27);

    g.setColor(new Color(15, 23, 42, 238));
    g.fillRect(0, HEIGHT - 56, WIDTH, 56);
    g.setColor(new Color(51, 65, 85));
    g.fillRect(0, HEIGHT - 56, WIDTH, 1);

    double speedMps = Math.hypot(f.vxMps(), f.vyMps());
    g.setFont(new Font("Monospaced", Font.BOLD, 13));
    g.setColor(new Color(226, 232, 240));
    g.drawString(
        String.format(
            Locale.US,
            "POSE: X=%+5.2fm  Y=%+5.2fm  Yaw=%+6.1f°   |   SPEED: %4.2f m/s (ω=%+4.2f rad/s)",
            f.xMeters(),
            f.yMeters(),
            Math.toDegrees(f.headingRad()),
            speedMps,
            f.omegaRadPerSec()),
        16,
        HEIGHT - 32);

    g.setColor(new Color(148, 163, 184));
    if (field2026) {
      long scoredSoFar =
          shots.stream()
              .filter(s -> s.scored() && (s.launchTimeSec() + s.flightTimeSec()) <= f.timeSec())
              .count();
      long launchedSoFar = shots.stream().filter(s -> s.launchTimeSec() <= f.timeSec()).count();
      g.drawString(
          String.format(
              Locale.US,
              "SHOOTER: %5.1f RPS  Hood=%4.2f rot  Intake=%+5.1f RPS  |  BATT: %5.2fV (%3.0fA)  HUB"
                  + " SCORES: %d / %d",
              f.shooterRps(),
              f.hoodRotations(),
              f.intakeRollerRps(),
              f.batteryVoltage(),
              f.driveStatorAmps(),
              scoredSoFar,
              launchedSoFar),
          16,
          HEIGHT - 12);
    } else {
      g.drawString(
          String.format(
              Locale.US,
              "SUPERSTRUCTURE: Elev=%4.2fm  Arm=%+5.1f°  Roller=%+5.1f RPS   |   BATT: %5.2fV"
                  + " (%3.0fA)  CG Scale: %3.2fx",
              f.elevatorHeightM(),
              Math.toDegrees(f.armAngleRad()),
              f.intakeRollerRps(),
              f.batteryVoltage(),
              f.driveStatorAmps(),
              f.accelScale()),
          16,
          HEIGHT - 12);
    }
  }

  static void drawTopDownMiniMap(
      Graphics2D g,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026,
      int idx) {
    int mapW = 210;
    int mapH = 140;
    int mapX = WIDTH - mapW - 14;
    int mapY = 58;

    g.setColor(new Color(15, 23, 42, 225));
    g.fillRoundRect(mapX, mapY, mapW, mapH, 10, 10);
    g.setColor(new Color(71, 85, 105));
    g.setStroke(new BasicStroke(1.4f));
    g.drawRoundRect(mapX, mapY, mapW, mapH, 10, 10);

    g.setFont(new Font("SansSerif", Font.BOLD, 10));
    g.setColor(new Color(148, 163, 184));
    g.drawString(
        field2026 ? "2D TOP-DOWN (2026 Blue Wing)" : "2D TOP-DOWN MAP (5m × 3m)",
        mapX + 12,
        mapY + 15);

    AutoFrame cur = frames.get(idx);
    if (field2026) {
      double scale = 19.0;
      double ox = mapX + 18.0;
      double oy = mapY + mapH - 12.0;
      g.setColor(new Color(59, 130, 246, 90));
      g.drawRect((int) ox, (int) (oy - 6.0 * scale), (int) (5.5 * scale), (int) (5.5 * scale));
      int hx = (int) Math.round(ox + HUB_BLUE_X * scale);
      int hy = (int) Math.round(oy - (HUB_BLUE_Y - 1.2) * scale);
      g.setColor(new Color(250, 204, 21));
      g.fillOval(hx - 5, hy - 5, 10, 10);
      for (FloorFuelBall b : floorBalls) {
        if (cur.timeSec() <= b.pickedUpTimeSec()) {
          int bx = (int) Math.round(ox + b.xMeters() * scale);
          int by = (int) Math.round(oy - (b.yMeters() - 1.2) * scale);
          g.setColor(new Color(250, 204, 21, 180));
          g.fillOval(bx - 2, by - 2, 5, 5);
        }
      }
      g.setStroke(new BasicStroke(1.8f));
      for (int i = 1; i <= idx; i++) {
        AutoFrame a = frames.get(i - 1);
        AutoFrame b = frames.get(i);
        g.setColor(stateColor(b.stateLabel(), 220));
        g.drawLine(
            (int) Math.round(ox + a.xMeters() * scale),
            (int) Math.round(oy - (a.yMeters() - 1.2) * scale),
            (int) Math.round(ox + b.xMeters() * scale),
            (int) Math.round(oy - (b.yMeters() - 1.2) * scale));
      }
      int rx = (int) Math.round(ox + cur.xMeters() * scale);
      int ry = (int) Math.round(oy - (cur.yMeters() - 1.2) * scale);
      g.setColor(new Color(56, 189, 248));
      g.fillOval(rx - 4, ry - 4, 8, 8);
      return;
    }

    double cx = mapX + mapW * 0.46;
    double cy = mapY + mapH * 0.56;
    double scale = 28.0;
    int boxW = (int) Math.round(5.0 * scale);
    int boxH = (int) Math.round(3.0 * scale);
    g.setColor(new Color(56, 189, 248, 70));
    g.drawRect((int) Math.round(cx - boxW / 2.0), (int) Math.round(cy - boxH / 2.0), boxW, boxH);
    g.setStroke(new BasicStroke(2.0f));
    for (int i = 1; i <= idx; i++) {
      AutoFrame a = frames.get(i - 1);
      AutoFrame b = frames.get(i);
      g.setColor(stateColor(b.stateLabel(), 220));
      g.drawLine(
          (int) Math.round(cx + a.xMeters() * scale),
          (int) Math.round(cy - a.yMeters() * scale),
          (int) Math.round(cx + b.xMeters() * scale),
          (int) Math.round(cy - b.yMeters() * scale));
    }
    int rx = (int) Math.round(cx + cur.xMeters() * scale);
    int ry = (int) Math.round(cy - cur.yMeters() * scale);
    g.setColor(new Color(250, 204, 21));
    g.fillOval(rx - 4, ry - 4, 8, 8);
    g.drawLine(
        rx,
        ry,
        (int) Math.round(rx + Math.cos(cur.headingRad()) * 10.0),
        (int) Math.round(ry - Math.sin(cur.headingRad()) * 10.0));
  }

  static Color stateColor(String stateLabel, int alpha) {
    if (stateLabel == null) {
      return new Color(56, 189, 248, alpha);
    }
    return switch (stateLabel) {
      case "INTAKING" -> new Color(52, 211, 153, alpha);
      case "SCORING_LOW", "PREPPING_SHOT" -> new Color(56, 189, 248, alpha);
      case "SCORING_HIGH", "SHOOTING" -> new Color(250, 204, 21, alpha);
      case "EJECTING", "OUTTAKING" -> new Color(248, 113, 113, alpha);
      default -> new Color(129, 140, 248, alpha);
    };
  }
}
