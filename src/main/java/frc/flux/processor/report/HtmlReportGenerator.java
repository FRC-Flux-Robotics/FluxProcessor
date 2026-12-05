package frc.flux.processor.report;

import static frc.flux.processor.report.HtmlReportStyles.FLUX_LOGO_SVG;
import static frc.flux.processor.report.HtmlReportStyles.INDEX_CSS;
import static frc.flux.processor.report.HtmlReportStyles.REPORT_CSS;
import static frc.flux.processor.report.HtmlReportStyles.csvQuote;
import static frc.flux.processor.report.HtmlReportStyles.fmtFinite;
import static frc.flux.processor.report.HtmlReportStyles.htmlEscape;
import static frc.flux.processor.report.HtmlReportStyles.kpiCard;

import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.model.RunAnalysisReport.BatteryMetrics;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;

/**
 * Generates 100% offline-safe, XSS-clean 1-page HTML reports ({@code report.html}), season summary
 * index ({@code runs-index.html} and {@code runs-index.csv}), and Named Battery Leaderboard ({@code
 * batteries-health.csv}) styled in FRC Team 10413 (FLUX Robotics) official colors.
 */
public final class HtmlReportGenerator {

  private HtmlReportGenerator() {}

  /** Writes {@code report.html} for a single analyzed run. */
  public static void writeRunReport(RunAnalysisReport r, Path outputHtml) throws IOException {
    StringBuilder sb = new StringBuilder(24576);
    BatteryMetrics b = r.battery();

    String verdictBg =
        "CRITICAL".equals(r.overallVerdict())
            ? "#DC2626"
            : ("WARN".equals(r.overallVerdict())
                ? "#D97706"
                : ("NO DATA".equals(r.overallVerdict()) ? "#64748B" : "#16A34A"));

    sb.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n")
        .append("  <meta charset=\"UTF-8\">\n")
        .append("  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n")
        .append("  <title>FLUX 10413 Report — ")
        .append(htmlEscape(r.runId()))
        .append("</title>\n")
        .append("  <style>\n")
        .append(REPORT_CSS)
        .append("  </style>\n")
        .append("</head>\n<body>\n<div class=\"container\">\n");

    sb.append("  <div class=\"header\">\n")
        .append("    <div class=\"header-left\">\n")
        .append("      ")
        .append(FLUX_LOGO_SVG)
        .append("\n")
        .append("      <div>\n")
        .append("        <div class=\"title\">")
        .append(htmlEscape(r.runId()))
        .append(" — Automated Post-Run Audit</div>\n")
        .append("        <div class=\"subtitle\">Robot: <strong>")
        .append(htmlEscape(r.robotName()))
        .append("</strong>  •  Profile Source: <code>")
        .append(htmlEscape(r.profileSource()))
        .append("</code>  •  Mode: ")
        .append(htmlEscape(r.matchType()))
        .append(" (")
        .append(htmlEscape(r.allianceStation()))
        .append(")  •  Named Battery: <strong>")
        .append(htmlEscape(r.namedBattery()))
        .append("</strong>  •  Git: <code>")
        .append(htmlEscape(r.gitSha()))
        .append("</code>  •  Config: <code>")
        .append(htmlEscape(r.configSha()))
        .append("</code></div>\n")
        .append("      </div>\n")
        .append("    </div>\n")
        .append("    <div class=\"badge\" style=\"background:")
        .append(verdictBg)
        .append("\">VERDICT: ")
        .append(htmlEscape(r.overallVerdict()))
        .append("</div>\n")
        .append("  </div>\n");

    sb.append("  <div class=\"alerts\">\n")
        .append("    <h3>Key Audit Findings</h3>\n")
        .append("    <ul>\n");
    for (String alert : r.keyAlerts()) {
      sb.append("      <li>").append(htmlEscape(alert)).append("</li>\n");
    }
    sb.append("    </ul>\n  </div>\n");

    int totalCycles =
        r.shots().size() + (r.elevatorCycles() != null ? r.elevatorCycles().size() : 0);
    String cyclesLabel =
        (r.elevatorCycles() != null && !r.elevatorCycles().isEmpty() && r.shots().isEmpty())
            ? "Elevator Cycles"
            : "Detected Shots / Cycles";

    sb.append("  <div class=\"kpis\">\n")
        .append(
            kpiCard(
                "Named Battery",
                b.batteryName(),
                String.format(
                    Locale.US,
                    "Est. R_int: %s (%s)",
                    fmtFinite(b.estimatedRintMilliOhms(), "%.1f mΩ", "N/A"),
                    b.healthGrade())))
        .append(
            kpiCard(
                "Min Battery Voltage",
                fmtFinite(b.minVoltage(), "%.2f V", "N/A"),
                String.format(
                    Locale.US,
                    "Rest: %s | Sag @ %.1fs",
                    fmtFinite(b.restingVoltage(), "%.2f V", "N/A"),
                    b.minVoltageTimeSec())))
        .append(
            kpiCard(
                "Peak Drive Stator",
                String.format(Locale.US, "%.0f A", b.peakDriveStatorAmps()),
                String.format(Locale.US, "Peak Supply: %.0f A", b.peakSupplyCurrentAmps())))
        .append(
            kpiCard(
                "Brownout / Dropouts",
                b.enableDropouts() + " dropouts",
                String.format(Locale.US, "< 6.8V for %.1fs", b.brownoutCriticalSeconds())))
        .append(
            kpiCard(
                "Distance & Speed",
                String.format(Locale.US, "%.1f m", r.totalDistanceMeters()),
                String.format(Locale.US, "Peak Speed: %.2f m/s", r.peakSpeedMps())))
        .append(
            kpiCard(
                cyclesLabel,
                String.valueOf(totalCycles),
                String.format(
                    Locale.US,
                    "Enabled: %.1fs / %.1fs",
                    r.enabledDurationSec(),
                    r.totalDurationSec())))
        .append("  </div>\n");

    HtmlReportSections.appendCandidateTuningCard(sb, r.candidateTuning());

    sb.append("  <div class=\"card\">\n")
        .append(
            "    <h2><span>Battery Voltage (V), Total Drive Stator Current (A) &amp; Shooter Speed"
                + " (RPS)</span>")
        .append(
            "<span style=\"font-size:12px;font-weight:400;color:var(--muted)\"> Green = Voltage (V)"
                + " • Blue = Total Stator Current (A) • Gold = Shot Events • Red Dashed = 6.8V"
                + " Brownout</span></h2>\n")
        .append("    <canvas id=\"timelineCanvas\" width=\"1180\" height=\"220\"></canvas>\n")
        .append("  </div>\n");

    HtmlReportSections.appendShopStressCard(sb, r.shopStressGate());
    HtmlReportSections.appendVoiceAndAudioCard(sb, r);
    HtmlReportSections.appendSwerveAndMechanismGrid(sb, r);
    HtmlReportSections.appendDrivetrainDiagnosticsCard(sb, r.drivetrainDiagnostics());
    HtmlReportSections.appendElevatorCyclesCard(sb, r);
    HtmlReportSections.appendShotsCard(sb, r);
    HtmlReportSections.appendCameraSnapshotsCard(sb, r);
    HtmlReportSections.appendSystemHealthCard(sb, r.systemHealth());

    sb.append("</div>\n");
    HtmlReportSections.appendTimelineScript(sb, r);
    sb.append("</body>\n</html>\n");

    if (outputHtml.getParent() != null) {
      Files.createDirectories(outputHtml.getParent());
    }
    Files.writeString(outputHtml, sb.toString(), StandardCharsets.UTF_8);
  }

  /**
   * Writes {@code runs-index.html}, {@code runs-index.csv}, and {@code batteries-health.csv} across
   * all analyzed runs.
   */
  public static void writeBatchSummary(List<RunAnalysisReport> reports, Path outDir)
      throws IOException {
    Files.createDirectories(outDir);

    StringBuilder csv = new StringBuilder();
    csv.append(
        "RunId,Robot,ProfileSource,MatchType,Alliance,NamedBattery,EstRintMilliOhms,MinVoltageV,PeakDriveStatorA,BrownoutCritSec,EnableDropouts,DistanceM,PeakSpeedMps,ShotsCount,OverallVerdict\n");
    for (RunAnalysisReport r : reports) {
      BatteryMetrics b = r.battery();
      csv.append(
          String.format(
              Locale.US,
              "%s,%s,%s,%s,%s,%s,%s,%s,%.0f,%.2f,%d,%.1f,%.2f,%d,%s\n",
              csvQuote(r.runId()),
              csvQuote(r.robotName()),
              csvQuote(r.profileSource()),
              csvQuote(r.matchType()),
              csvQuote(r.allianceStation()),
              csvQuote(b.batteryName()),
              fmtFinite(b.estimatedRintMilliOhms(), "%.1f", "NO_DATA"),
              fmtFinite(b.minVoltage(), "%.2f", "NO_DATA"),
              b.peakDriveStatorAmps(),
              b.brownoutCriticalSeconds(),
              b.enableDropouts(),
              r.totalDistanceMeters(),
              r.peakSpeedMps(),
              r.shots().size(),
              csvQuote(r.overallVerdict())));
    }
    Files.writeString(outDir.resolve("runs-index.csv"), csv.toString(), StandardCharsets.UTF_8);

    StringBuilder bcsv = new StringBuilder();
    bcsv.append(
        "NamedBattery,RunId,RestingVoltageV,MinVoltageUnderLoadV,EstimatedRintMilliOhms,PeakSupplyAmps,EnableDropouts,HealthGrade\n");
    for (RunAnalysisReport r : reports) {
      BatteryMetrics b = r.battery();
      bcsv.append(
          String.format(
              Locale.US,
              "%s,%s,%s,%s,%s,%.0f,%d,%s\n",
              csvQuote(b.batteryName()),
              csvQuote(r.runId()),
              fmtFinite(b.restingVoltage(), "%.2f", "NO_DATA"),
              fmtFinite(b.minVoltage(), "%.2f", "NO_DATA"),
              fmtFinite(b.estimatedRintMilliOhms(), "%.1f", "NO_DATA"),
              b.peakSupplyCurrentAmps(),
              b.enableDropouts(),
              csvQuote(b.healthGrade())));
    }
    Files.writeString(
        outDir.resolve("batteries-health.csv"), bcsv.toString(), StandardCharsets.UTF_8);

    StringBuilder html = new StringBuilder(16384);
    html.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n")
        .append("  <meta charset=\"UTF-8\">\n")
        .append("  <title>FLUX 10413 — Season Log &amp; Battery Leaderboard</title>\n")
        .append("  <style>\n")
        .append(INDEX_CSS)
        .append("  </style>\n</head>\n<body>\n<div class=\"container\">\n")
        .append("  <div class=\"header\">\n")
        .append("    <div style=\"display:flex;align-items:center;gap:16px;\">\n")
        .append("      ")
        .append(FLUX_LOGO_SVG)
        .append("\n")
        .append(
            "      <div><h1 style=\"font-size:21px;\">FRC Team 10413 (FLUX Robotics) —"
                + " FluxProcessor Index</h1>\n")
        .append(
            "      <div style=\"font-size:12px;color:#5A606E;\">Automated Match &amp; Practice"
                + " Audit • Battery Internal Resistance Leaderboard • Swerve"
                + " Symmetry</div></div>\n")
        .append("    </div>\n  </div>\n")
        .append("  <div class=\"card\">\n")
        .append("    <h2>Analyzed Matches &amp; Practice Sessions (")
        .append(reports.size())
        .append(")</h2>\n")
        .append("    <table>\n")
        .append(
            "      <thead><tr><th>Run / Match</th><th>Alliance</th><th>Profile"
                + " Source</th><th>Battery</th><th>Est. R_int</th><th>Min Volt</th><th>Peak Drive"
                + " Stator</th><th>Dropouts</th><th>Distance</th><th>Shots</th><th>Verdict</th><th>Report</th></tr></thead>\n")
        .append("      <tbody>\n");

    for (RunAnalysisReport r : reports) {
      BatteryMetrics b = r.battery();
      String pill =
          "CRITICAL".equals(r.overallVerdict())
              ? "pill-fail"
              : ("WARN".equals(r.overallVerdict())
                  ? "pill-warn"
                  : ("NO DATA".equals(r.overallVerdict()) ? "pill-nodata" : "pill-pass"));
      String safeRunDir = HtmlReportStyles.sanitizeRelativePath(r.runId());
      html.append("        <tr>\n")
          .append("          <td><strong>")
          .append(htmlEscape(r.runId()))
          .append("</strong></td>\n")
          .append("          <td>")
          .append(htmlEscape(r.allianceStation()))
          .append("</td>\n")
          .append("          <td><code>")
          .append(htmlEscape(r.profileSource()))
          .append("</code></td>\n")
          .append("          <td>")
          .append(htmlEscape(b.batteryName()))
          .append("</td>\n")
          .append("          <td><strong>")
          .append(htmlEscape(fmtFinite(b.estimatedRintMilliOhms(), "%.1f mΩ", "NO DATA")))
          .append("</strong></td>\n")
          .append("          <td>")
          .append(htmlEscape(fmtFinite(b.minVoltage(), "%.2f V", "N/A")))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.0f A", b.peakDriveStatorAmps()))
          .append("</td>\n")
          .append("          <td>")
          .append(b.enableDropouts())
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f m", r.totalDistanceMeters()))
          .append("</td>\n")
          .append("          <td>")
          .append(r.shots().size())
          .append("</td>\n")
          .append("          <td><span class=\"pill ")
          .append(pill)
          .append("\">")
          .append(htmlEscape(r.overallVerdict()))
          .append("</span></td>\n")
          .append("          <td>")
          .append(
              !safeRunDir.isEmpty()
                  ? "<a class=\"btn\" href=\""
                      + htmlEscape(safeRunDir)
                      + "/report.html\">Open Report</a>"
                  : "—")
          .append("</td>\n")
          .append("        </tr>\n");
    }
    html.append("      </tbody>\n    </table>\n  </div>\n</div>\n</body>\n</html>\n");
    Files.writeString(outDir.resolve("runs-index.html"), html.toString(), StandardCharsets.UTF_8);
  }

  /** Sanitizes external URLs for HTML {@code href} attributes. */
  public static String sanitizeExternalUrl(String rawUrl) {
    return HtmlReportStyles.sanitizeExternalUrl(rawUrl);
  }

  /** Sanitizes local relative paths for {@code href}/{@code src} attributes. */
  public static String sanitizeRelativePath(String rawPath) {
    return HtmlReportStyles.sanitizeRelativePath(rawPath);
  }
}
