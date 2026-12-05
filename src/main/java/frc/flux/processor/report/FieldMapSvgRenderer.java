package frc.flux.processor.report;

import frc.flux.processor.analysis.AprilTagFieldSlamSolver.CarpetBounds;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.CheckDistanceSpec;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.SlamResult;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.TrajectoryPose;
import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;

/**
 * Renders an offline-safe, {@code xmllint}-clean top-down AprilTag field-map SVG ({@code
 * field-map.svg}) and self-contained HTML inspection page ({@code field-map.html}) from a solved
 * {@link SlamResult}.
 */
public final class FieldMapSvgRenderer {

  private static final double SVG_W = 1100.0;
  private static final double SVG_H = 760.0;
  private static final double PAD_L = 86.0;
  private static final double PAD_R = 64.0;
  private static final double PAD_T = 92.0;
  private static final double PAD_B = 78.0;

  /** Paths written by {@link #writeFieldMap}. */
  public record RenderedMapPaths(Path svgPath, Path htmlPath) {}

  private FieldMapSvgRenderer() {}

  /** Writes {@code field-map.svg} and {@code field-map.html} into {@code outputDir}. */
  public static RenderedMapPaths writeFieldMap(SlamResult result, Path outputDir)
      throws IOException {
    Files.createDirectories(outputDir);
    String svg = renderSvg(result);
    String html = renderHtml(result, svg);
    Path svgPath = outputDir.resolve("field-map.svg");
    Path htmlPath = outputDir.resolve("field-map.html");
    Files.writeString(svgPath, svg, StandardCharsets.UTF_8);
    Files.writeString(htmlPath, html, StandardCharsets.UTF_8);
    return new RenderedMapPaths(svgPath, htmlPath);
  }

  /** Renders a strictly valid XML 1.0 SVG 1.1 top-down map of tags, trajectory, and bounds. */
  public static String renderSvg(SlamResult result) {
    CarpetBounds b = result.carpetBounds();
    double plotW = SVG_W - PAD_L - PAD_R;
    double plotH = SVG_H - PAD_T - PAD_B;
    double scale =
        Math.min(
            plotW / Math.max(0.5, b.fieldLengthMeters()),
            plotH / Math.max(0.5, b.fieldWidthMeters()));
    double drawW = Math.max(0.5, b.fieldLengthMeters()) * scale;
    double drawH = Math.max(0.5, b.fieldWidthMeters()) * scale;
    double ox = PAD_L + 0.5 * (plotW - drawW);
    double oy = PAD_T + 0.5 * (plotH - drawH);

    StringBuilder sb = new StringBuilder(6144);
    sb.append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    sb.append(
        fmt(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 %.0f %.0f\" width=\"%.0f\""
                + " height=\"%.0f\">\n",
            SVG_W, SVG_H, SVG_W, SVG_H));
    sb.append(
        """
          <defs>
            <marker id="tag-arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
              <path d="M 0 1 L 10 5 L 0 9 z" fill="#f59e0b"/>
            </marker>
            <marker id="anchor-arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
              <path d="M 0 1 L 10 5 L 0 9 z" fill="#22c55e"/>
            </marker>
          </defs>
        """);
    sb.append(
        fmt(
            "  <rect x=\"0\" y=\"0\" width=\"%.0f\" height=\"%.0f\" fill=\"#0f172a\"/>\n",
            SVG_W, SVG_H));

    String title =
        fmt(
            "FluxProcessor AprilTag Field SLAM Map — Anchor Tag #%d | Check %d:%d = %.3fm (err %.1f"
                + " cm)",
            result.anchorTagId(),
            result.checkSpec().tagIdA(),
            result.checkSpec().tagIdB(),
            result.solvedCheckDistanceMeters(),
            result.checkDistanceErrorMeters() * 100.0);
    String subtitle =
        fmt(
            "Carpet Bounds: X=[%.2f, %.2f]m, Y=[%.2f, %.2f]m (%.2fm x %.2fm) | Tags: %d |"
                + " Keyframes: %d | RMS: %.1f mm / %.2f deg",
            b.shopMinX(),
            b.shopMaxX(),
            b.shopMinY(),
            b.shopMaxY(),
            b.fieldLengthMeters(),
            b.fieldWidthMeters(),
            result.aprilTags().size(),
            result.keyframeCount(),
            result.translationRmsMeters() * 1000.0,
            result.rotationRmsDeg());
    sb.append(
            "  <text x=\"42\" y=\"38\" fill=\"#f8fafc\" font-family=\"sans-serif\" font-size=\"20\""
                + " font-weight=\"bold\">")
        .append(xmlEscape(title))
        .append("</text>\n");
    sb.append(
            "  <text x=\"42\" y=\"64\" fill=\"#94a3b8\" font-family=\"sans-serif\""
                + " font-size=\"13\">")
        .append(xmlEscape(subtitle))
        .append("</text>\n");
    sb.append(
        fmt(
            "  <rect x=\"%.2f\" y=\"%.2f\" width=\"%.2f\" height=\"%.2f\" fill=\"#1e293b\""
                + " stroke=\"#38bdf8\" stroke-width=\"2\" stroke-dasharray=\"8,5\"/>\n",
            ox, oy, drawW, drawH));

    appendGrid(sb, b, ox, oy, drawW, drawH, scale);
    appendTrajectory(sb, result.trajectory(), b, ox, oy, drawH, scale);
    appendCheckLine(sb, result, b, ox, oy, drawH, scale);
    appendTags(sb, result.aprilTags(), result.anchorTagId(), b, ox, oy, drawH, scale);
    appendLegend(sb);
    sb.append("</svg>\n");
    return sb.toString();
  }

  private static void appendGrid(
      StringBuilder sb,
      CarpetBounds b,
      double ox,
      double oy,
      double drawW,
      double drawH,
      double s) {
    sb.append("  <g stroke=\"#334155\" stroke-width=\"1\">\n");
    for (double gx = Math.ceil(b.shopMinX()); gx <= b.shopMaxX() + 1e-6; gx += 1.0) {
      double sx = toSvgX(gx, b, ox, s);
      sb.append(
          fmt(
              "    <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\"/>\n",
              sx, oy, sx, oy + drawH));
    }
    for (double gy = Math.ceil(b.shopMinY()); gy <= b.shopMaxY() + 1e-6; gy += 1.0) {
      double sy = toSvgY(gy, b, oy, drawH, s);
      sb.append(
          fmt(
              "    <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\"/>\n",
              ox, sy, ox + drawW, sy));
    }
    sb.append("  </g>\n  <g fill=\"#94a3b8\" font-family=\"monospace\" font-size=\"11\">\n");
    for (double gx = Math.ceil(b.shopMinX()); gx <= b.shopMaxX() + 1e-6; gx += 1.0) {
      sb.append(
          fmt(
              "    <text x=\"%.2f\" y=\"%.2f\" text-anchor=\"middle\">%.0fm</text>\n",
              toSvgX(gx, b, ox, s), oy + drawH + 18.0, gx));
    }
    for (double gy = Math.ceil(b.shopMinY()); gy <= b.shopMaxY() + 1e-6; gy += 1.0) {
      sb.append(
          fmt(
              "    <text x=\"%.2f\" y=\"%.2f\" text-anchor=\"end\">%.0fm</text>\n",
              ox - 8.0, toSvgY(gy, b, oy, drawH, s) + 4.0, gy));
    }
    sb.append("  </g>\n");
  }

  private static void appendTrajectory(
      StringBuilder sb,
      List<TrajectoryPose> traj,
      CarpetBounds b,
      double ox,
      double oy,
      double drawH,
      double s) {
    if (traj.isEmpty()) {
      return;
    }
    StringBuilder pts = new StringBuilder();
    for (int i = 0; i < traj.size(); i++) {
      if (i > 0) {
        pts.append(' ');
      }
      pts.append(
          fmt(
              "%.2f,%.2f",
              toSvgX(traj.get(i).xMeters(), b, ox, s),
              toSvgY(traj.get(i).yMeters(), b, oy, drawH, s)));
    }
    TrajectoryPose first = traj.get(0);
    TrajectoryPose last = traj.get(traj.size() - 1);
    sb.append("  <g id=\"robot-trajectory\">\n")
        .append(
            "    <polyline fill=\"none\" stroke=\"#38bdf8\" stroke-width=\"2.5\""
                + " stroke-linejoin=\"round\" points=\"")
        .append(pts)
        .append("\"/>\n")
        .append(
            fmt(
                "    <circle cx=\"%.2f\" cy=\"%.2f\" r=\"5\" fill=\"#10b981\" stroke=\"#f8fafc\""
                    + " stroke-width=\"1.5\"/>\n",
                toSvgX(first.xMeters(), b, ox, s), toSvgY(first.yMeters(), b, oy, drawH, s)))
        .append(
            fmt(
                "    <circle cx=\"%.2f\" cy=\"%.2f\" r=\"5\" fill=\"#ef4444\" stroke=\"#f8fafc\""
                    + " stroke-width=\"1.5\"/>\n",
                toSvgX(last.xMeters(), b, ox, s), toSvgY(last.yMeters(), b, oy, drawH, s)))
        .append("  </g>\n");
  }

  private static void appendCheckLine(
      StringBuilder sb,
      SlamResult res,
      CarpetBounds b,
      double ox,
      double oy,
      double drawH,
      double s) {
    CheckDistanceSpec spec = res.checkSpec();
    AprilTagSpec tagA = findTag(res.aprilTags(), spec.tagIdA());
    AprilTagSpec tagB = findTag(res.aprilTags(), spec.tagIdB());
    if (tagA == null || tagB == null) {
      return;
    }
    double ax = toSvgX(tagA.xMeters(), b, ox, s);
    double ay = toSvgY(tagA.yMeters(), b, oy, drawH, s);
    double bx = toSvgX(tagB.xMeters(), b, ox, s);
    double by = toSvgY(tagB.yMeters(), b, oy, drawH, s);
    double mx = 0.5 * (ax + bx);
    double my = 0.5 * (ay + by);
    String label =
        fmt(
            "Check %d-%d: %.3fm (exp %.3fm, err %.1fcm)",
            spec.tagIdA(),
            spec.tagIdB(),
            res.solvedCheckDistanceMeters(),
            spec.expectedMeters(),
            res.checkDistanceErrorMeters() * 100.0);
    sb.append("  <g id=\"check-distance\">\n")
        .append(
            fmt(
                "    <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"#f472b6\""
                    + " stroke-width=\"2.2\" stroke-dasharray=\"6,4\"/>\n",
                ax, ay, bx, by))
        .append(
            fmt(
                "    <rect x=\"%.2f\" y=\"%.2f\" width=\"250\" height=\"22\" rx=\"4\""
                    + " fill=\"#0f172a\" fill-opacity=\"0.88\" stroke=\"#f472b6\""
                    + " stroke-width=\"1\"/>\n",
                mx - 125.0, my - 13.0))
        .append(
            fmt(
                "    <text x=\"%.2f\" y=\"%.2f\" text-anchor=\"middle\" fill=\"#fbcfe8\""
                    + " font-family=\"monospace\" font-size=\"11\">%s</text>\n",
                mx, my + 2.0, xmlEscape(label)))
        .append("  </g>\n");
  }

  private static void appendTags(
      StringBuilder sb,
      List<AprilTagSpec> tags,
      int anchorId,
      CarpetBounds b,
      double ox,
      double oy,
      double drawH,
      double s) {
    sb.append("  <g id=\"apriltags\">\n");
    for (AprilTagSpec t : tags) {
      boolean anchor = t.id() == anchorId;
      double sx = toSvgX(t.xMeters(), b, ox, s);
      double sy = toSvgY(t.yMeters(), b, oy, drawH, s);
      double yaw = Math.toRadians(t.yawDeg());
      String color = anchor ? "#22c55e" : "#f59e0b";
      String marker = anchor ? "url(#anchor-arrow)" : "url(#tag-arrow)";
      String label = anchor ? ("#" + t.id() + " [ANCHOR]") : ("#" + t.id());
      String sub =
          fmt("(%.2f, %.2f, z=%.2f) %.0fdeg", t.xMeters(), t.yMeters(), t.zMeters(), t.yawDeg());
      sb.append(
              fmt(
                  "    <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"%s\""
                      + " stroke-width=\"2.4\" marker-end=\"%s\"/>\n",
                  sx, sy, sx + Math.cos(yaw) * 28.0, sy - Math.sin(yaw) * 28.0, color, marker))
          .append(
              fmt(
                  "    <circle cx=\"%.2f\" cy=\"%.2f\" r=\"8\" fill=\"%s\" stroke=\"#0f172a\""
                      + " stroke-width=\"2\"/>\n",
                  sx, sy, color))
          .append(
              fmt(
                  "    <text x=\"%.2f\" y=\"%.2f\" fill=\"#f8fafc\" font-family=\"monospace\""
                      + " font-size=\"12\" font-weight=\"bold\">%s</text>\n",
                  sx + 11.0, sy - 9.0, xmlEscape(label)))
          .append(
              fmt(
                  "    <text x=\"%.2f\" y=\"%.2f\" fill=\"#cbd5e1\" font-family=\"monospace\""
                      + " font-size=\"10\">%s</text>\n",
                  sx + 11.0, sy + 5.0, xmlEscape(sub)));
    }
    sb.append("  </g>\n");
  }

  private static void appendLegend(StringBuilder sb) {
    double y = SVG_H - 24.0;
    sb.append("  <g font-family=\"sans-serif\" font-size=\"12\" fill=\"#cbd5e1\">\n")
        .append(
            fmt(
                "    <circle cx=\"56\" cy=\"%.1f\" r=\"5\" fill=\"#22c55e\"/><text x=\"67\""
                    + " y=\"%.1f\">Anchor Tag</text>\n",
                y - 4.0, y))
        .append(
            fmt(
                "    <circle cx=\"168\" cy=\"%.1f\" r=\"5\" fill=\"#f59e0b\"/><text x=\"179\""
                    + " y=\"%.1f\">Solved AprilTag + Normal</text>\n",
                y - 4.0, y))
        .append(
            fmt(
                "    <line x1=\"362\" y1=\"%.1f\" x2=\"388\" y2=\"%.1f\" stroke=\"#38bdf8\""
                    + " stroke-width=\"2.5\"/><text x=\"396\" y=\"%.1f\">Robot Trajectory</text>\n",
                y - 4.0, y - 4.0, y))
        .append(
            fmt(
                "    <line x1=\"526\" y1=\"%.1f\" x2=\"552\" y2=\"%.1f\" stroke=\"#f472b6\""
                    + " stroke-width=\"2.2\" stroke-dasharray=\"6,4\"/><text x=\"560\""
                    + " y=\"%.1f\">Check-Distance Verification</text>\n",
                y - 4.0, y - 4.0, y))
        .append(
            fmt(
                "    <rect x=\"758\" y=\"%.1f\" width=\"18\" height=\"10\" fill=\"none\""
                    + " stroke=\"#38bdf8\" stroke-dasharray=\"4,2\"/><text x=\"784\""
                    + " y=\"%.1f\">Carpet Bounds (+0.5m)</text>\n",
                y - 9.0, y))
        .append("  </g>\n");
  }

  private static String renderHtml(SlamResult res, String svgContent) {
    String inlineSvg = svgContent.replaceFirst("^<\\?xml[^>]*\\?>\\s*", "");
    CarpetBounds b = res.carpetBounds();
    StringBuilder rows = new StringBuilder();
    for (AprilTagSpec t : res.aprilTags()) {
      rows.append(
          fmt(
              "<tr><td>%d%s</td><td>%.4f</td><td>%.4f</td><td>%.4f</td><td>%.2f</td><td>%.2f</td><td>%.2f</td></tr>\n",
              t.id(),
              t.id() == res.anchorTagId() ? " <strong>(ANCHOR)</strong>" : "",
              t.xMeters(),
              t.yMeters(),
              t.zMeters(),
              t.rollDeg(),
              t.pitchDeg(),
              t.yawDeg()));
    }
    return String.format(
        Locale.US,
        """
        <!DOCTYPE html>
        <html lang="en">
        <head>
          <meta charset="UTF-8">
          <title>FluxProcessor Field SLAM Map</title>
          <style>
            body{margin:0;padding:24px;background:#0b1120;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif}
            .wrap{max-width:1140px;margin:0 auto}.card{background:#111827;border:1px solid #334155;border-radius:10px;padding:18px;margin-bottom:18px}
            .meta{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:12px;margin-bottom:14px}
            .pill{background:#1e293b;border:1px solid #334155;border-radius:8px;padding:10px 12px;font-size:13px}.ok{color:#4ade80;font-weight:700}
            svg{width:100%%;height:auto;border-radius:8px;border:1px solid #334155;display:block}
            table{width:100%%;border-collapse:collapse;font-family:monospace;font-size:13px}
            th,td{border-bottom:1px solid #334155;padding:8px 10px;text-align:right}th:first-child,td:first-child{text-align:left}th{color:#94a3b8}
          </style>
        </head>
        <body>
          <div class="wrap">
            <div class="card">
              <div class="meta">
                <div class="pill">Anchor Tag: <strong>#%d</strong></div>
                <div class="pill">Check %d:%d: <span class="ok">%.4fm</span> (exp %.4fm, err %.1f cm &lt; 3.0 cm)</div>
                <div class="pill">Carpet: <strong>%.2fm x %.2fm</strong> (X=[%.2f, %.2f], Y=[%.2f, %.2f])</div>
                <div class="pill">Obs RMS: <strong>%.1f mm</strong> / <strong>%.2f deg</strong> (%d obs, %d kf)</div>
              </div>
              %s
            </div>
            <div class="card">
              <h3>Solved AprilTags (apriltags.csv)</h3>
              <table><thead><tr><th>ID</th><th>X (m)</th><th>Y (m)</th><th>Z (m)</th><th>Roll (deg)</th><th>Pitch (deg)</th><th>Yaw (deg)</th></tr></thead>
              <tbody>%s</tbody></table>
            </div>
          </div>
        </body>
        </html>
        """,
        res.anchorTagId(),
        res.checkSpec().tagIdA(),
        res.checkSpec().tagIdB(),
        res.solvedCheckDistanceMeters(),
        res.checkSpec().expectedMeters(),
        res.checkDistanceErrorMeters() * 100.0,
        b.fieldLengthMeters(),
        b.fieldWidthMeters(),
        b.shopMinX(),
        b.shopMaxX(),
        b.shopMinY(),
        b.shopMaxY(),
        res.translationRmsMeters() * 1000.0,
        res.rotationRmsDeg(),
        res.observationCount(),
        res.keyframeCount(),
        inlineSvg,
        rows.toString());
  }

  private static AprilTagSpec findTag(List<AprilTagSpec> tags, int id) {
    for (AprilTagSpec t : tags) {
      if (t.id() == id) {
        return t;
      }
    }
    return null;
  }

  private static double toSvgX(double wx, CarpetBounds b, double ox, double scale) {
    return ox + (wx - b.shopMinX()) * scale;
  }

  private static double toSvgY(double wy, CarpetBounds b, double oy, double drawH, double scale) {
    return oy + drawH - (wy - b.shopMinY()) * scale;
  }

  private static String fmt(String pattern, Object... args) {
    return String.format(Locale.US, pattern, args);
  }

  private static String xmlEscape(String raw) {
    if (raw == null) {
      return "";
    }
    StringBuilder sb = new StringBuilder(raw.length() + 16);
    for (int i = 0; i < raw.length(); i++) {
      char c = raw.charAt(i);
      switch (c) {
        case '&' -> sb.append("&amp;");
        case '<' -> sb.append("&lt;");
        case '>' -> sb.append("&gt;");
        case '"' -> sb.append("&quot;");
        case '\'' -> sb.append("&apos;");
        default -> sb.append(c);
      }
    }
    return sb.toString();
  }
}
