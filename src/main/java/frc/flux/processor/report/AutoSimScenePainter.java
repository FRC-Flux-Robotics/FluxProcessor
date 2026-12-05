package frc.flux.processor.report;

import static frc.flux.processor.report.AutoSimVideoRenderer.HEIGHT;
import static frc.flux.processor.report.AutoSimVideoRenderer.HUB_BLUE_X;
import static frc.flux.processor.report.AutoSimVideoRenderer.HUB_BLUE_Y;
import static frc.flux.processor.report.AutoSimVideoRenderer.HUB_RADIUS_M;
import static frc.flux.processor.report.AutoSimVideoRenderer.HUB_TOP_Z;
import static frc.flux.processor.report.AutoSimVideoRenderer.WIDTH;

import frc.flux.processor.report.AutoSimVideoRenderer.AutoFrame;
import frc.flux.processor.report.AutoSimVideoRenderer.FloorFuelBall;
import frc.flux.processor.report.AutoSimVideoRenderer.ShotArc;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.geom.Path2D;
import java.util.List;

/** Headless Java2D isometric scene painter for {@link AutoSimVideoRenderer}. */
final class AutoSimScenePainter {

  private AutoSimScenePainter() {}

  static void renderFrame(
      Graphics2D g,
      String routineName,
      String robotName,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026,
      int idx,
      double camX,
      double camY,
      double totalDuration,
      String autoWarning) {
    AutoFrame f = frames.get(idx);

    g.setColor(new Color(10, 14, 23));
    g.fillRect(0, 0, WIDTH, HEIGHT);

    if (field2026) {
      draw2026RebuiltField3D(g, f, frames, shots, floorBalls, idx, camX, camY);
    } else {
      draw2027EmptyField3D(g, f, frames, idx, camX, camY);
    }

    AutoSimHudPainter.drawTopDownMiniMap(g, frames, shots, floorBalls, field2026, idx);
    AutoSimHudPainter.drawHudOverlay(
        g, routineName, robotName, f, frames, shots, field2026, totalDuration, autoWarning);
  }

  private static double[] project(
      double wx, double wy, double wz, double camX, double camY, boolean field2026) {
    double dx = wx - camX;
    double dy = wy - camY;
    double az = Math.toRadians(-38.0);
    double el = Math.toRadians(34.0);
    double rx = dx * Math.cos(az) - dy * Math.sin(az);
    double ry = dx * Math.sin(az) + dy * Math.cos(az);
    double scale = field2026 ? 96.0 : 128.0;
    double sx = (WIDTH * 0.45) + rx * scale;
    double sy = (HEIGHT * 0.56) - (ry * Math.sin(el) + wz * Math.cos(el)) * scale;
    return new double[] {sx, sy};
  }

  private static void drawLine3D(
      Graphics2D g,
      double x0,
      double y0,
      double z0,
      double x1,
      double y1,
      double z1,
      double camX,
      double camY,
      boolean field2026) {
    double[] p0 = project(x0, y0, z0, camX, camY, field2026);
    double[] p1 = project(x1, y1, z1, camX, camY, field2026);
    g.drawLine(
        (int) Math.round(p0[0]),
        (int) Math.round(p0[1]),
        (int) Math.round(p1[0]),
        (int) Math.round(p1[1]));
  }

  private static void fillQuad3D(
      Graphics2D g,
      double x0,
      double y0,
      double z0,
      double x1,
      double y1,
      double z1,
      double x2,
      double y2,
      double z2,
      double x3,
      double y3,
      double z3,
      double camX,
      double camY,
      boolean field2026,
      Color fill,
      Color stroke) {
    double[] p0 = project(x0, y0, z0, camX, camY, field2026);
    double[] p1 = project(x1, y1, z1, camX, camY, field2026);
    double[] p2 = project(x2, y2, z2, camX, camY, field2026);
    double[] p3 = project(x3, y3, z3, camX, camY, field2026);
    Path2D path = new Path2D.Double();
    path.moveTo(p0[0], p0[1]);
    path.lineTo(p1[0], p1[1]);
    path.lineTo(p2[0], p2[1]);
    path.lineTo(p3[0], p3[1]);
    path.closePath();
    if (fill != null) {
      g.setColor(fill);
      g.fill(path);
    }
    if (stroke != null) {
      g.setColor(stroke);
      g.draw(path);
    }
  }

  private static void draw2027EmptyField3D(
      Graphics2D g, AutoFrame f, List<AutoFrame> frames, int idx, double camX, double camY) {
    fillQuad3D(
        g,
        -6.0,
        -4.0,
        0.0,
        6.0,
        -4.0,
        0.0,
        6.0,
        4.0,
        0.0,
        -6.0,
        4.0,
        0.0,
        camX,
        camY,
        false,
        new Color(18, 25, 38),
        new Color(45, 58, 82));

    g.setStroke(new BasicStroke(1.0f));
    for (int gx = -6; gx <= 6; gx++) {
      g.setColor(gx == 0 ? new Color(56, 189, 248, 120) : new Color(51, 65, 85, 110));
      drawLine3D(g, gx, -4.0, 0.0, gx, 4.0, 0.0, camX, camY, false);
    }
    for (int gy = -4; gy <= 4; gy++) {
      g.setColor(gy == 0 ? new Color(52, 211, 153, 120) : new Color(51, 65, 85, 110));
      drawLine3D(g, -6.0, gy, 0.0, 6.0, gy, 0.0, camX, camY, false);
    }

    g.setColor(new Color(56, 189, 248, 95));
    g.setStroke(
        new BasicStroke(
            1.5f,
            BasicStroke.CAP_BUTT,
            BasicStroke.JOIN_MITER,
            10.0f,
            new float[] {6.0f, 6.0f},
            0.0f));
    drawLine3D(g, -2.5, -1.5, 0.01, 2.5, -1.5, 0.01, camX, camY, false);
    drawLine3D(g, 2.5, -1.5, 0.01, 2.5, 1.5, 0.01, camX, camY, false);
    drawLine3D(g, 2.5, 1.5, 0.01, -2.5, 1.5, 0.01, camX, camY, false);
    drawLine3D(g, -2.5, 1.5, 0.01, -2.5, -1.5, 0.01, camX, camY, false);

    g.setStroke(new BasicStroke(2.5f));
    g.setColor(new Color(56, 189, 248));
    drawLine3D(g, 0.0, 0.0, 0.01, 1.0, 0.0, 0.01, camX, camY, false);
    g.setColor(new Color(52, 211, 153));
    drawLine3D(g, 0.0, 0.0, 0.01, 0.0, 1.0, 0.01, camX, camY, false);
    double[] originScreen = project(0.0, 0.0, 0.0, camX, camY, false);
    g.setColor(new Color(250, 204, 21));
    g.fillOval((int) originScreen[0] - 5, (int) originScreen[1] - 5, 10, 10);
    g.setFont(new Font("Monospaced", Font.BOLD, 12));
    g.drawString("(0,0)", (int) originScreen[0] - 18, (int) originScreen[1] + 18);

    drawTrajectoryRibbons(g, frames, idx, camX, camY, false);
    drawSystemCoreRobot3D(g, f, camX, camY);
  }

  private static void draw2026RebuiltField3D(
      Graphics2D g,
      AutoFrame f,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      int idx,
      double camX,
      double camY) {
    fillQuad3D(
        g,
        0.0,
        0.5,
        0.0,
        8.3,
        0.5,
        0.0,
        8.3,
        7.7,
        0.0,
        0.0,
        7.7,
        0.0,
        camX,
        camY,
        true,
        new Color(18, 25, 38),
        new Color(59, 130, 246, 150));

    g.setStroke(new BasicStroke(1.0f));
    for (int gx = 0; gx <= 8; gx++) {
      g.setColor(gx == 5 ? new Color(59, 130, 246, 130) : new Color(51, 65, 85, 100));
      drawLine3D(g, gx, 0.5, 0.0, gx, 7.7, 0.0, camX, camY, true);
    }
    for (int gy = 1; gy <= 7; gy++) {
      g.setColor(new Color(51, 65, 85, 100));
      drawLine3D(g, 0.0, gy, 0.0, 8.3, gy, 0.0, camX, camY, true);
    }

    fillQuad3D(
        g,
        0.0,
        0.5,
        0.0,
        0.0,
        7.7,
        0.0,
        0.0,
        7.7,
        0.65,
        0.0,
        0.5,
        0.65,
        camX,
        camY,
        true,
        new Color(30, 64, 175, 110),
        new Color(96, 165, 250, 180));
    fillQuad3D(
        g,
        0.55,
        5.32,
        0.005,
        1.18,
        5.32,
        0.005,
        1.18,
        6.52,
        0.005,
        0.55,
        6.52,
        0.005,
        camX,
        camY,
        true,
        new Color(16, 185, 129, 55),
        new Color(52, 211, 153, 185));
    double[] depotLbl = project(0.86, 6.62, 0.14, camX, camY, true);
    g.setFont(new Font("SansSerif", Font.BOLD, 10));
    g.setColor(new Color(110, 231, 183));
    g.drawString("BLUE DEPOT", (int) depotLbl[0] - 32, (int) depotLbl[1]);

    for (FloorFuelBall ball : floorBalls) {
      if (f.timeSec() <= ball.pickedUpTimeSec()) {
        double[] bp = project(ball.xMeters(), ball.yMeters(), 0.08, camX, camY, true);
        g.setColor(new Color(0, 0, 0, 120));
        g.fillOval((int) bp[0] - 6, (int) bp[1] - 3, 12, 7);
        g.setColor(new Color(250, 204, 21));
        g.fillOval((int) bp[0] - 6, (int) bp[1] - 6, 12, 12);
        g.setColor(new Color(202, 138, 4));
        g.setStroke(new BasicStroke(1.2f));
        g.drawOval((int) bp[0] - 6, (int) bp[1] - 6, 12, 12);
      }
    }

    drawTrajectoryRibbons(g, frames, idx, camX, camY, true);

    if ("PREPPING_SHOT".equals(f.stateLabel()) || "SHOOTING".equals(f.stateLabel())) {
      g.setColor(new Color(56, 189, 248, 130));
      g.setStroke(
          new BasicStroke(
              1.6f,
              BasicStroke.CAP_ROUND,
              BasicStroke.JOIN_ROUND,
              10.0f,
              new float[] {5.0f, 5.0f},
              0.0f));
      drawLine3D(
          g, f.xMeters(), f.yMeters(), 0.45, HUB_BLUE_X, HUB_BLUE_Y, HUB_TOP_Z, camX, camY, true);
    }

    draw2026FuelRobot3D(g, f, camX, camY);
    draw2026HexHub3D(g, camX, camY);
    drawShotArcs3D(g, f, shots, camX, camY);
  }

  private static void drawTrajectoryRibbons(
      Graphics2D g, List<AutoFrame> frames, int idx, double camX, double camY, boolean field2026) {
    g.setColor(new Color(148, 163, 184, 70));
    g.setStroke(
        new BasicStroke(
            1.4f,
            BasicStroke.CAP_ROUND,
            BasicStroke.JOIN_ROUND,
            10.0f,
            new float[] {4.0f, 5.0f},
            0.0f));
    for (int i = 1; i < frames.size(); i++) {
      AutoFrame a = frames.get(i - 1);
      AutoFrame b = frames.get(i);
      drawLine3D(
          g, a.xMeters(), a.yMeters(), 0.01, b.xMeters(), b.yMeters(), 0.01, camX, camY, field2026);
    }
    g.setStroke(new BasicStroke(3.2f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
    for (int i = 1; i <= idx; i++) {
      AutoFrame a = frames.get(i - 1);
      AutoFrame b = frames.get(i);
      g.setColor(AutoSimHudPainter.stateColor(b.stateLabel(), 215));
      drawLine3D(
          g, a.xMeters(), a.yMeters(), 0.02, b.xMeters(), b.yMeters(), 0.02, camX, camY, field2026);
    }
  }

  private static void drawShotArcs3D(
      Graphics2D g, AutoFrame f, List<ShotArc> shots, double camX, double camY) {
    for (ShotArc shot : shots) {
      if (f.timeSec() < shot.launchTimeSec()) {
        continue;
      }
      double elapsed = f.timeSec() - shot.launchTimeSec();
      double progress = Math.min(1.0, elapsed / Math.max(0.05, shot.flightTimeSec()));
      int segments = 24;
      int maxSeg = Math.max(1, (int) Math.round(progress * segments));
      g.setStroke(new BasicStroke(progress < 1.0 ? 2.8f : 1.8f));
      g.setColor(
          progress < 1.0
              ? new Color(250, 204, 21, 235)
              : (shot.scored() ? new Color(52, 211, 153, 150) : new Color(248, 113, 113, 150)));
      double[] prev = shot.positionAt(0.0);
      for (int s = 1; s <= maxSeg; s++) {
        double u = Math.min(progress, (double) s / segments);
        double[] cur = shot.positionAt(u);
        drawLine3D(g, prev[0], prev[1], prev[2], cur[0], cur[1], cur[2], camX, camY, true);
        prev = cur;
      }
      if (progress < 1.0) {
        double[] ballPos = shot.positionAt(progress);
        double[] shadowPt = project(ballPos[0], ballPos[1], 0.01, camX, camY, true);
        g.setColor(new Color(0, 0, 0, 110));
        g.fillOval((int) shadowPt[0] - 5, (int) shadowPt[1] - 3, 10, 6);
        double[] ballPt = project(ballPos[0], ballPos[1], ballPos[2], camX, camY, true);
        g.setColor(new Color(250, 204, 21));
        g.fillOval((int) ballPt[0] - 7, (int) ballPt[1] - 7, 14, 14);
        g.setColor(new Color(254, 240, 138));
        g.fillOval((int) ballPt[0] - 4, (int) ballPt[1] - 5, 5, 5);
      } else if (elapsed < shot.flightTimeSec() + 0.65 && shot.scored()) {
        double[] hubTop = project(HUB_BLUE_X, HUB_BLUE_Y, HUB_TOP_Z + 0.08, camX, camY, true);
        g.setColor(new Color(52, 211, 153, 210));
        g.setStroke(new BasicStroke(2.5f));
        g.drawOval((int) hubTop[0] - 18, (int) hubTop[1] - 10, 36, 20);
      }
    }
  }

  private static void draw2026HexHub3D(Graphics2D g, double camX, double camY) {
    double rBase = 0.78;
    double zMid = 1.15;
    double[][] baseHex = new double[6][2];
    double[][] midHex = new double[6][2];
    double[][] topHex = new double[6][2];
    for (int i = 0; i < 6; i++) {
      double a = Math.toRadians(60.0 * i + 30.0);
      baseHex[i][0] = HUB_BLUE_X + rBase * Math.cos(a);
      baseHex[i][1] = HUB_BLUE_Y + rBase * Math.sin(a);
      midHex[i][0] = HUB_BLUE_X + (rBase * 0.72) * Math.cos(a);
      midHex[i][1] = HUB_BLUE_Y + (rBase * 0.72) * Math.sin(a);
      topHex[i][0] = HUB_BLUE_X + HUB_RADIUS_M * Math.cos(a);
      topHex[i][1] = HUB_BLUE_Y + HUB_RADIUS_M * Math.sin(a);
    }

    g.setStroke(new BasicStroke(1.3f));
    for (int i = 0; i < 6; i++) {
      int n = (i + 1) % 6;
      fillQuad3D(
          g,
          baseHex[i][0],
          baseHex[i][1],
          0.0,
          baseHex[n][0],
          baseHex[n][1],
          0.0,
          midHex[n][0],
          midHex[n][1],
          zMid,
          midHex[i][0],
          midHex[i][1],
          zMid,
          camX,
          camY,
          true,
          new Color(30, 58, 138, 125),
          new Color(59, 130, 246, 170));
      fillQuad3D(
          g,
          midHex[i][0],
          midHex[i][1],
          zMid,
          midHex[n][0],
          midHex[n][1],
          zMid,
          topHex[n][0],
          topHex[n][1],
          HUB_TOP_Z,
          topHex[i][0],
          topHex[i][1],
          HUB_TOP_Z,
          camX,
          camY,
          true,
          new Color(37, 99, 235, 115),
          new Color(96, 165, 250, 210));
    }

    g.setColor(new Color(250, 204, 21, 230));
    g.setStroke(new BasicStroke(2.6f));
    for (int i = 0; i < 6; i++) {
      int n = (i + 1) % 6;
      drawLine3D(
          g,
          topHex[i][0],
          topHex[i][1],
          HUB_TOP_Z,
          topHex[n][0],
          topHex[n][1],
          HUB_TOP_Z,
          camX,
          camY,
          true);
    }
    double[] lbl = project(HUB_BLUE_X, HUB_BLUE_Y, HUB_TOP_Z + 0.28, camX, camY, true);
    g.setFont(new Font("SansSerif", Font.BOLD, 11));
    g.setColor(new Color(147, 197, 253));
    g.drawString("2026 BLUE HUB (Z=1.83m)", (int) lbl[0] - 64, (int) lbl[1]);
  }

  private static void draw2026FuelRobot3D(Graphics2D g, AutoFrame f, double camX, double camY) {
    double rx = f.xMeters();
    double ry = f.yMeters();
    double cos = Math.cos(f.headingRad());
    double sin = Math.sin(f.headingRad());
    drawBumperBox3D(g, rx, ry, cos, sin, camX, camY, true);

    boolean intaking = Math.abs(f.intakeRollerRps()) > 5.0 || "INTAKING".equals(f.stateLabel());
    double intakeExt = intaking ? 0.62 : 0.44;
    double ixL = rx + intakeExt * cos - (-0.28) * sin;
    double iyL = ry + intakeExt * sin + (-0.28) * cos;
    double ixR = rx + intakeExt * cos - 0.28 * sin;
    double iyR = ry + intakeExt * sin + 0.28 * cos;
    g.setColor(intaking ? new Color(52, 211, 153) : new Color(148, 163, 184));
    g.setStroke(new BasicStroke(3.2f));
    drawLine3D(g, ixL, iyL, 0.12, ixR, iyR, 0.12, camX, camY, true);

    g.setColor(new Color(56, 189, 248));
    g.setStroke(new BasicStroke(2.6f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
    drawLine3D(
        g,
        rx + 0.08 * cos,
        ry + 0.08 * sin,
        0.22,
        rx + 0.48 * cos,
        ry + 0.48 * sin,
        0.22,
        camX,
        camY,
        true);

    double sx0 = rx - 0.10 * cos;
    double sy0 = ry - 0.10 * sin;
    double hoodPitchRad =
        Math.toRadians(52.0) - (f.elevatorHeightM() / 10.0) * Math.toRadians(24.0);
    double sx1 = sx0 + 0.36 * Math.cos(hoodPitchRad) * cos;
    double sy1 = sy0 + 0.36 * Math.cos(hoodPitchRad) * sin;
    double sz1 = 0.25 + 0.36 * Math.sin(hoodPitchRad);
    g.setColor(new Color(250, 204, 21));
    g.setStroke(new BasicStroke(4.0f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
    drawLine3D(g, sx0, sy0, 0.22, sx1, sy1, sz1, camX, camY, true);

    double[] muzzlePt = project(sx1, sy1, sz1, camX, camY, true);
    g.setColor(f.accelScale() > 25.0 ? new Color(250, 204, 21) : new Color(148, 163, 184));
    g.fillOval((int) muzzlePt[0] - 5, (int) muzzlePt[1] - 5, 10, 10);
  }

  private static void drawSystemCoreRobot3D(Graphics2D g, AutoFrame f, double camX, double camY) {
    double rx = f.xMeters();
    double ry = f.yMeters();
    double cos = Math.cos(f.headingRad());
    double sin = Math.sin(f.headingRad());
    drawBumperBox3D(g, rx, ry, cos, sin, camX, camY, false);

    double zTop = 0.20;
    g.setColor(new Color(250, 204, 21));
    g.setStroke(new BasicStroke(3.0f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
    drawLine3D(
        g,
        rx + 0.10 * cos,
        ry + 0.10 * sin,
        zTop + 0.02,
        rx + 0.52 * cos,
        ry + 0.52 * sin,
        zTop + 0.02,
        camX,
        camY,
        false);

    double mastLeftX = rx - 0.12 * sin;
    double mastLeftY = ry + 0.12 * cos;
    double mastRightX = rx + 0.12 * sin;
    double mastRightY = ry - 0.12 * cos;
    double fixedMastTopZ = zTop + 0.65;
    g.setColor(new Color(148, 163, 184));
    g.setStroke(new BasicStroke(2.6f));
    drawLine3D(
        g, mastLeftX, mastLeftY, zTop, mastLeftX, mastLeftY, fixedMastTopZ, camX, camY, false);
    drawLine3D(
        g, mastRightX, mastRightY, zTop, mastRightX, mastRightY, fixedMastTopZ, camX, camY, false);
    drawLine3D(
        g,
        mastLeftX,
        mastLeftY,
        fixedMastTopZ,
        mastRightX,
        mastRightY,
        fixedMastTopZ,
        camX,
        camY,
        false);

    double carriageZ = zTop + 0.18 + Math.max(0.0, f.elevatorHeightM());
    g.setColor(new Color(56, 189, 248));
    g.setStroke(new BasicStroke(3.4f));
    drawLine3D(g, rx, ry, zTop, rx, ry, carriageZ, camX, camY, false);
    drawLine3D(
        g, mastLeftX, mastLeftY, carriageZ, mastRightX, mastRightY, carriageZ, camX, camY, false);

    double armEndX = rx + (0.42 * Math.cos(f.armAngleRad())) * cos;
    double armEndY = ry + (0.42 * Math.cos(f.armAngleRad())) * sin;
    double armEndZ = carriageZ + 0.42 * Math.sin(f.armAngleRad());
    g.setColor(new Color(250, 204, 21));
    g.setStroke(new BasicStroke(3.8f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
    drawLine3D(g, rx, ry, carriageZ, armEndX, armEndY, armEndZ, camX, camY, false);

    double[] rollerPt = project(armEndX, armEndY, armEndZ, camX, camY, false);
    Color rollerCol =
        Math.abs(f.intakeRollerRps()) > 1.0
            ? (f.intakeRollerRps() > 0 ? new Color(52, 211, 153) : new Color(248, 113, 113))
            : new Color(226, 232, 240);
    g.setColor(rollerCol);
    g.fillOval((int) rollerPt[0] - 7, (int) rollerPt[1] - 7, 14, 14);
  }

  private static void drawBumperBox3D(
      Graphics2D g,
      double rx,
      double ry,
      double cos,
      double sin,
      double camX,
      double camY,
      boolean field2026) {
    double half = 0.42;
    double zBottom = 0.05;
    double zTop = 0.20;
    double[][] lc = {{-half, -half}, {half, -half}, {half, half}, {-half, half}};
    double[][] wc = new double[4][2];
    for (int i = 0; i < 4; i++) {
      wc[i][0] = rx + lc[i][0] * cos - lc[i][1] * sin;
      wc[i][1] = ry + lc[i][0] * sin + lc[i][1] * cos;
    }
    Color bumperFill = new Color(37, 99, 235, 225);
    Color bumperStroke = new Color(147, 197, 253);
    g.setStroke(new BasicStroke(1.5f));
    for (int i = 0; i < 4; i++) {
      int n = (i + 1) % 4;
      fillQuad3D(
          g,
          wc[i][0],
          wc[i][1],
          zBottom,
          wc[n][0],
          wc[n][1],
          zBottom,
          wc[n][0],
          wc[n][1],
          zTop,
          wc[i][0],
          wc[i][1],
          zTop,
          camX,
          camY,
          field2026,
          bumperFill,
          bumperStroke);
    }
    fillQuad3D(
        g,
        wc[0][0],
        wc[0][1],
        zTop,
        wc[1][0],
        wc[1][1],
        zTop,
        wc[2][0],
        wc[2][1],
        zTop,
        wc[3][0],
        wc[3][1],
        zTop,
        camX,
        camY,
        field2026,
        new Color(30, 41, 59, 235),
        bumperStroke);
  }
}
