package frc.flux.processor.report;

import static frc.flux.processor.report.HtmlReportStyles.fmtFinite;
import static frc.flux.processor.report.HtmlReportStyles.htmlEscape;
import static frc.flux.processor.report.HtmlReportStyles.jsNum;
import static frc.flux.processor.report.HtmlReportStyles.sanitizeExternalUrl;
import static frc.flux.processor.report.HtmlReportStyles.sanitizeRelativePath;

import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.model.RunAnalysisReport.CameraSnapshotRef;
import frc.flux.processor.model.RunAnalysisReport.ElevatorCycleEvent;
import frc.flux.processor.model.RunAnalysisReport.ShotEvent;
import frc.flux.processor.model.RunAnalysisReport.SystemHealthMetrics;
import frc.flux.processor.model.RunAnalysisReport.SystemWatchDecision;
import frc.flux.processor.model.RunAnalysisReport.TimelinePoint;
import java.util.Locale;

/**
 * Package-private HTML detail card builders (elevator cycles, shot events, camera snapshots,
 * controller watch audit, and offline timeline canvas script) extracted from {@link
 * HtmlReportSections}.
 */
final class HtmlReportDetailSections {

  private HtmlReportDetailSections() {}

  static void appendElevatorCyclesCard(StringBuilder sb, RunAnalysisReport r) {
    if (r.elevatorCycles() == null || r.elevatorCycles().isEmpty()) {
      return;
    }
    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>2027 Elevator + Arm Scoring Cycles (")
        .append(r.elevatorCycles().size())
        .append(
            ")</span><span style=\"font-size:12px;font-weight:400;color:var(--muted)\">L1..L4 /"
                + " SCORING Extension &amp; Keep-Out Interlock Audit</span></h2>\n")
        .append("    <table>\n")
        .append(
            "      <thead><tr><th>Cycle #</th><th>Level</th><th>Start"
                + " (s)</th><th>Duration</th><th>Peak Elevator (rot)</th><th>Peak Arm"
                + " (rot)</th><th>Peak Stator (A)</th><th>Min Battery (V)</th><th>Keep-Out"
                + " Interlock</th><th>Status</th></tr></thead>\n")
        .append("      <tbody>\n");
    for (ElevatorCycleEvent ec : r.elevatorCycles()) {
      String pill = "NOMINAL".equals(ec.status()) ? "pill-pass" : "pill-warn";
      sb.append("        <tr>\n")
          .append("          <td><strong>#")
          .append(ec.cycleNumber())
          .append("</strong></td>\n")
          .append("          <td><strong>")
          .append(htmlEscape(ec.targetLevel()))
          .append("</strong></td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1fs", ec.startTimeSec()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.2fs", ec.durationSec()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f", ec.peakElevatorPosRot()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.2f", ec.peakArmPosRot()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f A", ec.peakStatorAmps()))
          .append("</td>\n")
          .append("          <td>")
          .append(htmlEscape(fmtFinite(ec.minBatteryVoltage(), "%.2f V", "N/A")))
          .append("</td>\n")
          .append("          <td>")
          .append(ec.keepOutInterlockTriggered() ? "TRIGGERED" : "CLEAR")
          .append("</td>\n")
          .append("          <td><span class=\"pill ")
          .append(pill)
          .append("\">")
          .append(htmlEscape(ec.status()))
          .append("</span></td>\n")
          .append("        </tr>\n");
    }
    sb.append("      </tbody>\n    </table>\n  </div>\n");
  }

  static void appendShotsCard(StringBuilder sb, RunAnalysisReport r) {
    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>Detected Shot / Feed Events (")
        .append(r.shots().size())
        .append(
            ")</span><span style=\"font-size:12px;font-weight:400;color:var(--muted)\">Triggered"
                + " when Feeder + Shooter Flywheels are active simultaneously</span></h2>\n")
        .append("    <table>\n")
        .append(
            "      <thead><tr><th>Shot #</th><th>Time (s)</th><th>Duration</th><th>Shooter Left"
                + " (RPS)</th><th>Shooter Right (RPS)</th><th>L/R Δ (RPS)</th><th>Hood Pos"
                + " (rot)</th><th>Feeder Peak (A)</th><th>Min Battery"
                + " (V)</th><th>Status</th><th>Video</th></tr></thead>\n")
        .append("      <tbody>\n");
    for (ShotEvent s : r.shots()) {
      String pill = "NOMINAL".equals(s.status()) ? "pill-pass" : "pill-warn";
      String safeShotLink = sanitizeExternalUrl(s.videoLink());
      sb.append("        <tr>\n")
          .append("          <td><strong>#")
          .append(s.shotNumber())
          .append("</strong></td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1fs", s.timestampSec()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.2fs", s.durationSec()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f", s.shooterLeftRps()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f", s.shooterRightRps()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f", s.shooterAsymmetryRps()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.2f", s.hoodPositionRot()))
          .append("</td>\n")
          .append("          <td>")
          .append(String.format(Locale.US, "%.1f A", s.feederPeakStatorAmps()))
          .append("</td>\n")
          .append("          <td>")
          .append(htmlEscape(fmtFinite(s.minBatteryVoltageDuringShot(), "%.2f V", "N/A")))
          .append("</td>\n")
          .append("          <td><span class=\"pill ")
          .append(pill)
          .append("\">")
          .append(htmlEscape(s.status()))
          .append("</span></td>\n")
          .append("          <td>")
          .append(
              !safeShotLink.isEmpty()
                  ? "<a class=\"btn-link\" target=\"_blank\" rel=\"noopener noreferrer\" href=\""
                      + htmlEscape(safeShotLink)
                      + "\">Clip</a>"
                  : "—")
          .append("</td>\n")
          .append("        </tr>\n");
    }
    sb.append("      </tbody>\n    </table>\n  </div>\n");
  }

  static void appendCameraSnapshotsCard(StringBuilder sb, RunAnalysisReport r) {
    if (r.cameraSnapshots() == null || r.cameraSnapshots().isEmpty()) {
      return;
    }
    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>Event-Triggered Camera Snapshots (")
        .append(r.cameraSnapshots().size())
        .append(
            ")</span><span style=\"font-size:12px;font-weight:400;color:var(--muted)\">On-robot"
                + " cam-snapshots/*.jpg correlated to match timeline</span></h2>\n")
        .append("    <table>\n")
        .append(
            "      <thead><tr><th>Timestamp</th><th>Camera</th><th>Trigger"
                + " Reason</th><th>File</th><th>Preview</th></tr></thead>\n")
        .append("      <tbody>\n");
    for (CameraSnapshotRef snap : r.cameraSnapshots()) {
      String safeSnapHref = sanitizeRelativePath(snap.relativePath());
      sb.append("        <tr>\n")
          .append("          <td><strong>")
          .append(String.format(Locale.US, "%.2fs", snap.timestampSec()))
          .append("</strong></td>\n")
          .append("          <td>")
          .append(htmlEscape(snap.cameraName()))
          .append("</td>\n")
          .append("          <td><span class=\"pill pill-pass\">")
          .append(htmlEscape(snap.triggerReason()))
          .append("</span></td>\n")
          .append("          <td><code>")
          .append(htmlEscape(snap.fileName()))
          .append("</code></td>\n")
          .append("          <td>")
          .append(
              !safeSnapHref.isEmpty()
                  ? "<a class=\"btn-link\" target=\"_blank\" rel=\"noopener noreferrer\" href=\""
                      + htmlEscape(safeSnapHref)
                      + "\">View Frame</a>"
                  : "—")
          .append("</td>\n")
          .append("        </tr>\n");
    }
    sb.append("      </tbody>\n    </table>\n  </div>\n");
  }

  static void appendSystemHealthCard(StringBuilder sb, SystemHealthMetrics sh) {
    if (sh == null) {
      return;
    }
    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>SystemCore &amp; Controller Offline Watch Audit (")
        .append(htmlEscape(sh.controllerType()))
        .append(")</span><span style=\"font-size:12px;font-weight:400;color:var(--muted)\">")
        .append(
            htmlEscape(
                String.format(
                    Locale.US,
                    "Period=%s • Loop p50=%s / p99=%s • CPU=%s (Java %s / Vision %s) • Temp=%s •"
                        + " CAN Drops=%d • Free=%s",
                    fmtFinite(sh.loopPeriodMs(), "%.1fms", "N/A"),
                    fmtFinite(sh.loopMedianMs(), "%.2fms", "NOT MEASURED"),
                    fmtFinite(sh.loopP99Ms(), "%.2fms", "NOT MEASURED"),
                    fmtFinite(sh.totalCpuPct(), "%.1f%%", "NOT MEASURED"),
                    fmtFinite(sh.javaProcessCpuPct(), "%.1f%%", "NOT MEASURED"),
                    fmtFinite(sh.visionDaemonCpuPct(), "%.1f%%", "NOT MEASURED"),
                    fmtFinite(sh.cpuTempC(), "%.1f°C", "NOT MEASURED"),
                    sh.socketCanDropsAndOverruns(),
                    fmtFinite(sh.freeStorageMb(), "%.0fMB", "NOT MEASURED"))))
        .append("</span></h2>\n");
    if (sh.watchDecisions().isEmpty()) {
      boolean hasAnyMeasuredMetric =
          Double.isFinite(sh.loopMedianMs())
              || Double.isFinite(sh.loopP99Ms())
              || Double.isFinite(sh.loopMaxMs())
              || Double.isFinite(sh.totalCpuPct())
              || Double.isFinite(sh.javaProcessCpuPct())
              || Double.isFinite(sh.cpuTempC())
              || Double.isFinite(sh.freeStorageMb());
      if (!hasAnyMeasuredMetric) {
        sb.append(
            "    <div style=\"font-size:13px;color:var(--muted);font-weight:600;\">No controller"
                + " watch metrics were captured in this run (NOT MEASURED).</div>\n");
      } else if (sh.controllerType() != null
          && sh.controllerType().toUpperCase(Locale.ROOT).contains("ROBORIO")) {
        sb.append(
            "    <div style=\"font-size:13px;color:#166534;font-weight:600;\">Measured roboRIO"
                + " watch metrics are within nominal thresholds (0 warnings; SystemCore-only"
                + " thermal/PMU fields are N/A).</div>\n");
      } else {
        sb.append(
            "    <div style=\"font-size:13px;color:#166534;font-weight:600;\">All offline"
                + " SystemCore / Controller watch metrics are within nominal thresholds (0"
                + " warnings).</div>\n");
      }
    } else {
      sb.append("    <table>\n")
          .append(
              "      <thead><tr><th>Severity</th><th>Category</th><th>Watch Metric</th><th>Measured"
                  + " Value</th><th>Threshold</th><th>Actionable Engineering / Pit"
                  + " Decision</th></tr></thead>\n")
          .append("      <tbody>\n");
      for (SystemWatchDecision wd : sh.watchDecisions()) {
        String pill = "CRITICAL".equals(wd.severity()) ? "pill-fail" : "pill-warn";
        sb.append("        <tr>\n")
            .append("          <td><span class=\"pill ")
            .append(pill)
            .append("\">")
            .append(htmlEscape(wd.severity()))
            .append("</span></td>\n")
            .append("          <td>")
            .append(htmlEscape(wd.category()))
            .append("</td>\n")
            .append("          <td><strong>")
            .append(htmlEscape(wd.metricName()))
            .append("</strong></td>\n")
            .append("          <td><code>")
            .append(htmlEscape(wd.measuredValue()))
            .append("</code></td>\n")
            .append("          <td>")
            .append(htmlEscape(wd.threshold()))
            .append("</td>\n")
            .append("          <td>")
            .append(htmlEscape(wd.actionableDecision()))
            .append("</td>\n")
            .append("        </tr>\n");
      }
      sb.append("      </tbody>\n    </table>\n");
    }
    sb.append("  </div>\n");
  }

  static void appendTimelineScript(StringBuilder sb, RunAnalysisReport r) {
    sb.append("<script>\n")
        .append("(function(){\n")
        .append("  const copyBtn = document.getElementById('copyPromoteBtn');\n")
        .append("  const cmdEl = document.getElementById('promoteCmdText');\n")
        .append("  if (copyBtn && cmdEl && navigator.clipboard) {\n")
        .append("    copyBtn.addEventListener('click', () => {\n")
        .append("      navigator.clipboard.writeText(cmdEl.textContent || '').then(() => {\n")
        .append("        copyBtn.textContent = 'Copied';\n")
        .append("        setTimeout(() => { copyBtn.textContent = 'Copy Command'; }, 1600);\n")
        .append("      });\n")
        .append("    });\n")
        .append("  }\n")
        .append("})();\n")
        .append("const timeline = [\n");
    for (int i = 0; i < r.timeline().size(); i++) {
      TimelinePoint pt = r.timeline().get(i);
      sb.append(
          String.format(
              Locale.US,
              "[%s,%s,%s,%s,%d]%s",
              jsNum(pt.timeSec(), "%.2f"),
              jsNum(pt.batteryVoltage(), "%.2f"),
              jsNum(pt.totalDriveStatorAmps(), "%.1f"),
              jsNum(pt.shooterLeftRps(), "%.1f"),
              pt.enabled() ? 1 : 0,
              (i + 1 < r.timeline().size()) ? "," : ""));
    }
    sb.append("\n];\nconst shots = [");
    for (int i = 0; i < r.shots().size(); i++) {
      sb.append(
          String.format(
              Locale.US,
              "%s%s",
              jsNum(r.shots().get(i).timestampSec(), "%.2f"),
              (i + 1 < r.shots().size()) ? "," : ""));
    }
    sb.append("];\n")
        .append("(function(){\n")
        .append("  const c = document.getElementById('timelineCanvas');\n")
        .append("  if (!c || timeline.length < 2) return;\n")
        .append("  const ctx = c.getContext('2d');\n")
        .append("  const W = c.width, H = c.height, padL = 48, padR = 48, padT = 18, padB = 26;\n")
        .append("  const plotW = W - padL - padR, plotH = H - padT - padB;\n")
        .append("  const maxT = timeline[timeline.length - 1][0] || 1;\n")
        .append("  const xOf = t => padL + (t / maxT) * plotW;\n")
        .append(
            "  const yVolt = v => padT + (1 - (Math.max(4, Math.min(14, v)) - 4) / 10) * plotH;\n")
        .append("  const yAmps = a => padT + (1 - Math.min(600, a) / 600) * plotH;\n")
        .append("  ctx.strokeStyle = '#EF4444'; ctx.setLineDash([5, 5]); ctx.lineWidth = 1;\n")
        .append(
            "  ctx.beginPath(); ctx.moveTo(padL, yVolt(6.8)); ctx.lineTo(W - padR, yVolt(6.8));"
                + " ctx.stroke();\n")
        .append("  ctx.setLineDash([]);\n")
        .append("  ctx.strokeStyle = '#2B7BFF'; ctx.lineWidth = 1.5; ctx.beginPath();\n")
        .append("  let startedA = false;\n")
        .append("  timeline.forEach(p => {\n")
        .append("    if (p[2] === null) { startedA = false; return; }\n")
        .append("    const x = xOf(p[0]), y = yAmps(p[2]);\n")
        .append(
            "    if (!startedA) { ctx.moveTo(x, y); startedA = true; } else { ctx.lineTo(x, y);"
                + " }\n")
        .append("  });\n")
        .append("  ctx.stroke();\n")
        .append("  ctx.strokeStyle = '#22C55E'; ctx.lineWidth = 2; ctx.beginPath();\n")
        .append("  let startedV = false;\n")
        .append("  timeline.forEach(p => {\n")
        .append("    if (p[1] === null) { startedV = false; return; }\n")
        .append("    const x = xOf(p[0]), y = yVolt(p[1]);\n")
        .append(
            "    if (!startedV) { ctx.moveTo(x, y); startedV = true; } else { ctx.lineTo(x, y);"
                + " }\n")
        .append("  });\n")
        .append("  ctx.stroke();\n")
        .append("  ctx.fillStyle = '#F59E0B';\n")
        .append(
            "  shots.forEach(t => { if (t === null) return; const x = xOf(t); ctx.beginPath();"
                + " ctx.arc(x, padT + 8, 4, 0, Math.PI*2); ctx.fill(); });\n")
        .append("  ctx.fillStyle = '#A1A1AA'; ctx.font = '11px sans-serif';\n")
        .append(
            "  ctx.fillText('14V', 12, yVolt(14)+4); ctx.fillText('10V', 12, yVolt(10)+4);"
                + " ctx.fillText('6.8V', 8, yVolt(6.8)+4);\n")
        .append(
            "  ctx.fillText('600A', W-42, yAmps(600)+4); ctx.fillText('300A', W-42, yAmps(300)+4);"
                + " ctx.fillText('0A', W-42, yAmps(0)+4);\n")
        .append("})();\n")
        .append("</script>\n");
  }
}
