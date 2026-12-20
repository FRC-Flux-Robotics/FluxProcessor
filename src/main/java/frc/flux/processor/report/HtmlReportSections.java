package frc.flux.processor.report;

import static frc.flux.processor.report.HtmlReportStyles.fmtFinite;
import static frc.flux.processor.report.HtmlReportStyles.htmlEscape;
import static frc.flux.processor.report.HtmlReportStyles.sanitizeExternalUrl;
import static frc.flux.processor.report.HtmlReportStyles.sanitizeRelativePath;

import frc.flux.processor.model.RunAnalysisReport;
import frc.flux.processor.model.RunAnalysisReport.AudioRecordingRef;
import frc.flux.processor.model.RunAnalysisReport.CandidateTuningReview;
import frc.flux.processor.model.RunAnalysisReport.CornerMetrics;
import frc.flux.processor.model.RunAnalysisReport.CornerSlipMetrics;
import frc.flux.processor.model.RunAnalysisReport.DrivetrainDiagnostics;
import frc.flux.processor.model.RunAnalysisReport.MechanismMetrics;
import frc.flux.processor.model.RunAnalysisReport.ShopStressGateMetrics;
import frc.flux.processor.model.RunAnalysisReport.SysIdRoutineSummary;
import frc.flux.processor.model.RunAnalysisReport.SystemHealthMetrics;
import frc.flux.processor.model.RunAnalysisReport.TuningDiffEntry;
import frc.flux.processor.model.RunAnalysisReport.VoiceCorrelation;
import java.util.Locale;

/** Renders individual HTML cards and offline Canvas scripts for {@link HtmlReportGenerator}. */
final class HtmlReportSections {

  private HtmlReportSections() {}

  static void appendCandidateTuningCard(StringBuilder sb, CandidateTuningReview ct) {
    if (ct == null || !ct.present()) {
      return;
    }
    String ctPill =
        "DO_NOT_PROMOTE".equals(ct.verdict())
            ? "pill-fail"
            : ("REVIEW_WARNINGS".equals(ct.verdict()) ? "pill-warn" : "pill-pass");
    String borderCol =
        "DO_NOT_PROMOTE".equals(ct.verdict())
            ? "#DC2626"
            : ("REVIEW_WARNINGS".equals(ct.verdict()) ? "#D97706" : "#16A34A");
    sb.append("  <div class=\"card\" id=\"candidateTuningCard\" style=\"border-left: 5px solid ")
        .append(borderCol)
        .append("\">\n")
        .append("    <h2><span>Candidate Practice Tuning Diff (Unmerged)</span>")
        .append("<span class=\"pill ")
        .append(ctPill)
        .append("\">")
        .append(htmlEscape(ct.verdict()))
        .append("</span></h2>\n")
        .append("    <div class=\"subtitle\" style=\"margin-bottom:8px;\">Snapshot: <code>")
        .append(htmlEscape(ct.sourceFilePath()))
        .append("</code>  •  Profile: <strong>")
        .append(htmlEscape(ct.activeProfile()))
        .append("</strong>  •  STABLE Base SHA: <code>")
        .append(htmlEscape(ct.baseConfigSha()))
        .append("</code>  •  Overrides: <strong>")
        .append(ct.entries().size())
        .append("</strong></div>\n");

    if (!ct.verdictReasons().isEmpty()) {
      sb.append("    <ul class=\"tuning-reasons\">\n");
      for (String reason : ct.verdictReasons()) {
        sb.append("      <li>").append(htmlEscape(reason)).append("</li>\n");
      }
      sb.append("    </ul>\n");
    }

    if (!ct.entries().isEmpty()) {
      sb.append("    <table>\n")
          .append(
              "      <thead><tr><th>Scope</th><th>Parameter / Cell</th><th>STABLE"
                  + " Base</th><th>Candidate Value</th><th>Safety Gate</th></tr></thead>\n")
          .append("      <tbody>\n");
      for (TuningDiffEntry entry : ct.entries()) {
        String gatePill = entry.structural() ? "pill-fail" : "pill-pass";
        String gateLabel = entry.structural() ? "STRUCTURAL (BLOCKED)" : "TUNABLE";
        sb.append("        <tr>\n")
            .append("          <td><code>")
            .append(htmlEscape(entry.scope()))
            .append("</code></td>\n")
            .append("          <td><strong><code>")
            .append(htmlEscape(entry.key()))
            .append("</code></strong></td>\n")
            .append("          <td><code>")
            .append(htmlEscape(entry.baseValue()))
            .append("</code></td>\n")
            .append("          <td><code>")
            .append(htmlEscape(entry.candidateValue()))
            .append("</code></td>\n")
            .append("          <td><span class=\"pill ")
            .append(gatePill)
            .append("\">")
            .append(gateLabel)
            .append("</span></td>\n")
            .append("        </tr>\n");
      }
      sb.append("      </tbody>\n    </table>\n");
    }

    String cmdLabel =
        "DO_NOT_PROMOTE".equals(ct.verdict())
            ? "Blocked — Do Not Promote Until Findings Are Resolved (Reference CLI):"
            : "Promote Gate CLI (Run Manually After Review):";
    sb.append(
            "    <div"
                + " style=\"font-size:12px;font-weight:700;margin-top:12px;color:var(--muted);\">")
        .append(htmlEscape(cmdLabel))
        .append("</div>\n")
        .append("    <div class=\"cmd-box\"><code id=\"promoteCmdText\">")
        .append(htmlEscape(ct.promoteCommand()))
        .append(
            "</code><button id=\"copyPromoteBtn\" class=\"btn-link\" type=\"button\""
                + " style=\"border:none;cursor:pointer;padding:5px 10px;\">Copy"
                + " Command</button></div>\n")
        .append("  </div>\n");
  }

  static void appendShopStressCard(StringBuilder sb, ShopStressGateMetrics sg) {
    if (sg == null || !sg.present()) {
      return;
    }
    String sgPill =
        "FAIL".equals(sg.overallGateStatus())
            ? "pill-fail"
            : ("WARN".equals(sg.overallGateStatus())
                ? "pill-warn"
                : ("NO DATA".equals(sg.overallGateStatus()) ? "pill-nodata" : "pill-pass"));
    String breachDisplay =
        sg.geofenceBreachCount() >= 0 ? String.valueOf(sg.geofenceBreachCount()) : "NO DATA";
    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>5m x 3m ShopStressSuiteCmd &amp; VirtualGeofence Pass Gate</span>")
        .append("<span class=\"pill ")
        .append(sgPill)
        .append("\">GATE: ")
        .append(htmlEscape(sg.overallGateStatus()))
        .append("</span></h2>\n")
        .append("    <table>\n")
        .append(
            "      <thead><tr><th>VirtualGeofence Breaches</th><th>Figure-8 Loop Closure"
                + " Drift</th><th>Max Camera Handoff Step</th><th>Box-Step 4-Corner"
                + " Spread</th><th>Overall Gate</th></tr></thead>\n")
        .append("      <tbody><tr>\n")
        .append("        <td><strong>")
        .append(htmlEscape(breachDisplay))
        .append("</strong> (limit: 0)</td>\n")
        .append("        <td><strong>")
        .append(htmlEscape(fmtFinite(sg.figure8LoopClosureDriftCm(), "%.2f cm", "NO DATA")))
        .append("</strong> (&le; 4.0 cm)</td>\n")
        .append("        <td><strong>")
        .append(htmlEscape(fmtFinite(sg.maxCameraHandoffStepCm(), "%.2f cm", "NO DATA")))
        .append("</strong> (&le; 3.0 cm)</td>\n")
        .append("        <td><strong>")
        .append(htmlEscape(fmtFinite(sg.cornerCurrentSpreadPct(), "%.1f%%", "NO DATA")))
        .append("</strong> (&le; 12.0%)</td>\n")
        .append("        <td><span class=\"pill ")
        .append(sgPill)
        .append("\">")
        .append(htmlEscape(sg.overallGateStatus()))
        .append("</span></td>\n")
        .append("      </tr></tbody>\n    </table>\n")
        .append("  </div>\n");
  }

  static void appendVoiceAndAudioCard(StringBuilder sb, RunAnalysisReport r) {
    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>Voice Feedback, Mentor Audio &amp; 6-Second Sensor Lookback</span>")
        .append(
            "<span style=\"font-size:12px;font-weight:400;color:var(--muted)\">Recorded Driver /"
                + " Operator / Coach Audio &amp; Transcripts</span></h2>\n");

    AudioRecordingRef audio = r.audioRecording();
    if (audio != null) {
      String safeAudioPath = sanitizeRelativePath(audio.relativePath());
      if (!safeAudioPath.isEmpty()) {
        sb.append("    <div class=\"audio-box\">\n")
            .append("      <div><strong>Recorded Audio:</strong> <code>")
            .append(htmlEscape(audio.audioFileName()))
            .append("</code> (")
            .append(htmlEscape(fmtFinite(audio.durationSec(), "%.1fs", "0.0s")))
            .append(", ")
            .append(audio.sampleRateHz())
            .append(" Hz");
        if (audio.syncPresent() && audio.enableEpochMs() > 0L) {
          sb.append(", sync enable=").append(audio.enableEpochMs()).append("ms");
        }
        sb.append(")</div>\n")
            .append("      <audio controls preload=\"metadata\" src=\"")
            .append(htmlEscape(safeAudioPath))
            .append("\"></audio>\n")
            .append("      <a class=\"btn-link\" download href=\"")
            .append(htmlEscape(safeAudioPath))
            .append("\">Download WAV</a>\n")
            .append("    </div>\n");
      }
    }

    if (r.voiceCorrelations().isEmpty()) {
      sb.append(
              "    <div style=\"font-size:12px;color:var(--muted);\">No transcribed voice notes"
                  + " recorded for this run.</div>\n")
          .append("  </div>\n");
      return;
    }

    sb.append("    <table>\n")
        .append(
            "      <thead><tr><th>Speaker / Role</th><th>Spoken Time</th><th>Spoken"
                + " Comment</th><th>6-Sec Lookback Event</th><th>Sensor Root-Cause"
                + " Diagnosis</th><th>Video</th></tr></thead>\n")
        .append("      <tbody>\n");
    for (VoiceCorrelation vc : r.voiceCorrelations()) {
      String pillClass =
          "CRITICAL".equals(vc.severity())
              ? "pill-fail"
              : ("WARN".equals(vc.severity()) ? "pill-warn" : "pill-pass");
      String safeVideoLink = sanitizeExternalUrl(vc.videoLink());
      sb.append("        <tr>\n")
          .append("          <td><span class=\"pill ")
          .append(pillClass)
          .append("\">")
          .append(htmlEscape(vc.speakerRole()))
          .append("</span></td>\n")
          .append("          <td><strong>")
          .append(String.format(Locale.US, "%.1fs", vc.spokenTimeSec()))
          .append("</strong></td>\n")
          .append("          <td>\"")
          .append(htmlEscape(vc.transcript()))
          .append("\"</td>\n")
          .append("          <td>")
          .append(htmlEscape(vc.correlatedEventSummary()))
          .append("</td>\n")
          .append("          <td>")
          .append(htmlEscape(vc.sensorDiagnosis()))
          .append("</td>\n")
          .append("          <td>")
          .append(
              !safeVideoLink.isEmpty()
                  ? "<a class=\"btn-link\" target=\"_blank\" rel=\"noopener noreferrer\" href=\""
                      + htmlEscape(safeVideoLink)
                      + "\">Watch</a>"
                  : "—")
          .append("</td>\n")
          .append("        </tr>\n");
    }
    sb.append("      </tbody>\n    </table>\n  </div>\n");
  }

  static void appendSwerveAndMechanismGrid(StringBuilder sb, RunAnalysisReport r) {
    sb.append("  <div class=\"grid-2\">\n")
        .append("    <div class=\"card\">\n")
        .append("      <h2>4-Corner Swerve Symmetry Audit</h2>\n")
        .append("      <table>\n")
        .append(
            "        <thead><tr><th>Corner</th><th>CAN IDs</th><th>Mean Drive (A)</th><th>Peak"
                + " Drive (A)</th><th>Peak Vel (RPS)</th><th>Mean Steer"
                + " (A)</th><th>Asymmetry</th><th>Status</th></tr></thead>\n")
        .append("        <tbody>\n");
    for (CornerMetrics c : r.swerveCorners()) {
      String pill =
          "FAIL".equals(c.status())
              ? "pill-fail"
              : ("WARN".equals(c.status()) ? "pill-warn" : "pill-pass");
      sb.append("          <tr>\n")
          .append("            <td><strong>")
          .append(htmlEscape(c.corner()))
          .append("</strong></td>\n")
          .append("            <td>D:")
          .append(c.driveId())
          .append(" / S:")
          .append(c.steerId())
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.1f A", c.meanDriveStatorAmps()))
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.0f A", c.peakDriveStatorAmps()))
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.1f", c.peakDriveVelocityRps()))
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.1f A", c.meanSteerStatorAmps()))
          .append("</td>\n")
          .append("            <td>")
          .append(
              c.asymmetryEvaluated()
                  ? String.format(
                      Locale.US, "%+.1f%% (n=%d)", c.driveAsymmetryPct(), c.asymmetrySampleCount())
                  : String.format(Locale.US, "N/A (n=%d)", c.asymmetrySampleCount()))
          .append("</td>\n")
          .append("            <td><span class=\"pill ")
          .append(pill)
          .append("\">")
          .append(htmlEscape(c.status()))
          .append("</span></td>\n")
          .append("          </tr>\n");
    }
    sb.append("        </tbody>\n      </table>\n    </div>\n");

    sb.append("    <div class=\"card\">\n")
        .append("      <h2>Mechanism Health Audit</h2>\n")
        .append("      <table>\n")
        .append(
            "        <thead><tr><th>Mechanism</th><th>ID</th><th>Mean (A)</th><th>Peak"
                + " (A)</th><th>Peak Vel (RPS)</th><th>Pos"
                + " Range</th><th>Resets</th><th>Status</th></tr></thead>\n")
        .append("        <tbody>\n");
    for (MechanismMetrics m : r.mechanisms()) {
      String pill = "WARN".equals(m.status()) ? "pill-warn" : "pill-pass";
      sb.append("          <tr>\n")
          .append("            <td><strong>")
          .append(htmlEscape(m.name()))
          .append("</strong></td>\n")
          .append("            <td>")
          .append(m.motorId())
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.1f A", m.meanStatorAmps()))
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.0f A", m.peakStatorAmps()))
          .append("</td>\n")
          .append("            <td>")
          .append(String.format(Locale.US, "%.1f", m.peakVelocityRps()))
          .append("</td>\n")
          .append("            <td>")
          .append(
              String.format(Locale.US, "[%.1f .. %.1f]", m.minPositionRot(), m.maxPositionRot()))
          .append("</td>\n")
          .append("            <td>")
          .append(m.resetCount())
          .append("</td>\n")
          .append("            <td><span class=\"pill ")
          .append(pill)
          .append("\">")
          .append(htmlEscape(m.status()))
          .append("</span></td>\n")
          .append("          </tr>\n");
    }
    sb.append("        </tbody>\n      </table>\n    </div>\n  </div>\n");
  }

  static void appendDrivetrainDiagnosticsCard(StringBuilder sb, DrivetrainDiagnostics dd) {
    if (dd == null) {
      return;
    }
    boolean anySignal =
        dd.slipDataPresent()
            || dd.wheelRadiusPresent()
            || !dd.sysIdRoutines().isEmpty()
            || dd.canDataPresent();
    String pillClass =
        "WARN".equals(dd.canStatus()) ? "pill-warn" : (anySignal ? "pill-pass" : "pill-nodata");
    String pillText = "WARN".equals(dd.canStatus()) ? "WARN" : (anySignal ? "TRACKED" : "NO DATA");

    sb.append("  <div class=\"card\">\n")
        .append("    <h2><span>Drivetrain Wheel-Slip, SysId &amp; CAN Bus Diagnostics</span>")
        .append("<span class=\"pill ")
        .append(pillClass)
        .append("\">")
        .append(htmlEscape(pillText))
        .append("</span></h2>\n")
        .append("    <div class=\"grid-2\">\n")
        .append("      <div>\n");

    if (dd.slipDataPresent()) {
      sb.append("        <div style=\"font-size:12px;margin-bottom:8px;\">")
          .append("<strong>Wheel-Slip Tracking (&ge; 0.30 m/s setpoint):</strong> RMS ")
          .append(htmlEscape(fmtFinite(dd.overallRmsErrorMps(), "%.3f m/s", "NO DATA")))
          .append(" &bull; Peak ")
          .append(htmlEscape(fmtFinite(dd.peakSpeedErrorMps(), "%.3f m/s", "NO DATA")))
          .append(" &bull; High-Slip Events (&gt; 0.4 m/s @ &ge; 35 A): <strong>")
          .append(dd.highSlipEventCount())
          .append("</strong> (")
          .append(dd.slipSampleCount())
          .append(" samples)</div>\n")
          .append("        <table>\n")
          .append(
              "          <thead><tr><th>Corner</th><th>Samples</th><th>RMS Err (m/s)</th><th>Peak"
                  + " Err (m/s)</th><th>High-Slip Events</th></tr></thead>\n")
          .append("          <tbody>\n");
      for (CornerSlipMetrics cs : dd.corners()) {
        sb.append("            <tr><td><strong>")
            .append(htmlEscape(cs.corner()))
            .append("</strong></td><td>")
            .append(cs.sampleCount())
            .append("</td><td>")
            .append(htmlEscape(fmtFinite(cs.rmsErrorMps(), "%.3f", "NO DATA")))
            .append("</td><td>")
            .append(htmlEscape(fmtFinite(cs.peakErrorMps(), "%.3f", "NO DATA")))
            .append("</td><td>")
            .append(cs.highSlipEventCount())
            .append("</td></tr>\n");
      }
      sb.append("          </tbody>\n        </table>\n");
    } else {
      sb.append(
          "        <div style=\"font-size:12px;color:var(--muted);\"><strong>Wheel-Slip"
              + " Tracking:</strong> NO DATA (0 moving setpoint samples &ge; 0.30 m/s).</div>\n");
    }

    sb.append("      </div>\n      <div>\n");

    if (dd.canDataPresent()) {
      String canPill =
          "WARN".equals(dd.canStatus())
              ? "pill-warn"
              : ("PASS".equals(dd.canStatus()) ? "pill-pass" : "pill-nodata");
      sb.append("        <div style=\"font-size:12px;margin-bottom:8px;\">")
          .append("<strong>CAN Bus Utilization:</strong> <span class=\"pill ")
          .append(canPill)
          .append("\">")
          .append(htmlEscape(dd.canStatus()))
          .append("</span> Swerve Avg/Peak: <strong>")
          .append(htmlEscape(fmtFinite(dd.canBusAvgPct(), "%.1f%%", "NO DATA")))
          .append(" / ")
          .append(htmlEscape(fmtFinite(dd.canBusPeakPct(), "%.1f%%", "NO DATA")))
          .append("</strong> &bull; RIO Avg/Peak: <strong>")
          .append(htmlEscape(fmtFinite(dd.rioCanAvgPct(), "%.1f%%", "NO DATA")))
          .append(" / ")
          .append(htmlEscape(fmtFinite(dd.rioCanPeakPct(), "%.1f%%", "NO DATA")))
          .append("</strong> &bull; BusOff=")
          .append(dd.canBusOffMax())
          .append(", TxFull=")
          .append(dd.canTxFullMax())
          .append("</div>\n");
    } else {
      sb.append(
          "        <div style=\"font-size:12px;color:var(--muted);margin-bottom:8px;\"><strong>CAN"
              + " Bus Utilization:</strong> NO DATA</div>\n");
    }

    if (dd.wheelRadiusPresent()) {
      double latestIn = dd.wheelRadiusLatestMeters() / 0.0254;
      double medianIn = dd.wheelRadiusMedianMeters() / 0.0254;
      sb.append("        <div style=\"font-size:12px;margin-bottom:8px;\">")
          .append("<strong>Wheel Radius Characterization:</strong> Latest ")
          .append(
              String.format(Locale.US, "%.5f m (%.3f in)", dd.wheelRadiusLatestMeters(), latestIn))
          .append(" &bull; Median ")
          .append(
              String.format(Locale.US, "%.5f m (%.3f in)", dd.wheelRadiusMedianMeters(), medianIn))
          .append(" &bull; GyroDelta=")
          .append(htmlEscape(fmtFinite(dd.wheelRadiusGyroDeltaRad(), "%.2f rad", "N/A")))
          .append(", WheelDelta=")
          .append(htmlEscape(fmtFinite(dd.wheelRadiusAvgWheelDeltaRad(), "%.2f rad", "N/A")))
          .append("</div>\n");
    } else {
      sb.append(
          "        <div"
              + " style=\"font-size:12px;color:var(--muted);margin-bottom:8px;\"><strong>Wheel"
              + " Radius Characterization:</strong> NO DATA</div>\n");
    }

    if (!dd.sysIdRoutines().isEmpty()) {
      sb.append("        <table>\n")
          .append(
              "          <thead><tr><th>SysId Routine</th><th>States"
                  + " Seen</th><th>Samples</th><th>Peak Voltage</th></tr></thead>\n")
          .append("          <tbody>\n");
      for (SysIdRoutineSummary sr : dd.sysIdRoutines()) {
        sb.append("            <tr><td><strong>")
            .append(htmlEscape(sr.routineName()))
            .append("</strong></td><td>")
            .append(htmlEscape(sr.statesSeen()))
            .append("</td><td>")
            .append(sr.sampleCount())
            .append("</td><td>")
            .append(htmlEscape(fmtFinite(sr.peakVolts(), "%.2f V", "NO DATA")))
            .append("</td></tr>\n");
      }
      sb.append("          </tbody>\n        </table>\n");
    } else {
      sb.append(
          "        <div style=\"font-size:12px;color:var(--muted);\"><strong>SysId Sweeps:</strong>"
              + " NO DATA</div>\n");
    }

    sb.append("      </div>\n    </div>\n  </div>\n");
  }

  static void appendElevatorCyclesCard(StringBuilder sb, RunAnalysisReport r) {
    HtmlReportDetailSections.appendElevatorCyclesCard(sb, r);
  }

  static void appendShotsCard(StringBuilder sb, RunAnalysisReport r) {
    HtmlReportDetailSections.appendShotsCard(sb, r);
  }

  static void appendCameraSnapshotsCard(StringBuilder sb, RunAnalysisReport r) {
    HtmlReportDetailSections.appendCameraSnapshotsCard(sb, r);
  }

  static void appendSystemHealthCard(StringBuilder sb, SystemHealthMetrics sh) {
    HtmlReportDetailSections.appendSystemHealthCard(sb, sh);
  }

  static void appendTimelineScript(StringBuilder sb, RunAnalysisReport r) {
    HtmlReportDetailSections.appendTimelineScript(sb, r);
  }
}
