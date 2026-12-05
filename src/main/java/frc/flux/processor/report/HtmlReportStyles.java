package frc.flux.processor.report;

import frc.flux.processor.analysis.RunAnalyzer;
import frc.lib.fluxfig.FluxJson;
import java.util.Locale;

/**
 * Shared offline CSS stylesheets, inline SVG branding, and XSS-safe HTML/JS/CSV formatting helpers
 * for {@link HtmlReportGenerator} and {@link HtmlReportSections}.
 */
final class HtmlReportStyles {

  static final String FLUX_LOGO_SVG =
      "<svg class=\"logo\" viewBox=\"0 0 120 48\" width=\"120\" height=\"48\" role=\"img\""
          + " aria-label=\"FLUX Robotics 10413\"><rect x=\"1\" y=\"1\" width=\"118\" height=\"46\""
          + " rx=\"8\" fill=\"#212020\" stroke=\"#254BA0\" stroke-width=\"2\"/><polygon"
          + " points=\"14,34 24,12 36,12 29,24 38,24 20,40 24,28 16,28\" fill=\"#2B7BFF\"/><text"
          + " x=\"46\" y=\"25\" fill=\"#FFFFFF\" font-family=\"system-ui,-apple-system,sans-serif\""
          + " font-size=\"15\" font-weight=\"800\" letter-spacing=\"1\">FLUX</text><text x=\"46\""
          + " y=\"39\" fill=\"#93C5FD\" font-family=\"ui-monospace,SFMono-Regular,monospace\""
          + " font-size=\"11\" font-weight=\"700\">FRC 10413</text></svg>";

  static final String REPORT_CSS =
      """
          :root {
            --black: #212020;
            --royal: #254BA0;
            --flux-blue: #2B7BFF;
            --bg: #F2F3F5;
            --card: #FFFFFF;
            --silver: #E4E7EC;
            --muted: #5A606E;
          }
          * { box-sizing: border-box; margin: 0; padding: 0; }
          body { font-family: 'Segoe UI', system-ui, -apple-system, BlinkMacSystemFont, sans-serif; background: var(--bg); color: var(--black); padding: 20px; line-height: 1.45; }
          code, pre { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
          .container { max-width: 1240px; margin: 0 auto; display: flex; flex-direction: column; gap: 18px; }
          .header { background: var(--card); border-top: 6px solid var(--royal); border-radius: 10px; padding: 16px 22px; display: flex; align-items: center; justify-content: space-between; gap: 14px; box-shadow: 0 2px 6px rgba(0,0,0,0.06); }
          .header-left { display: flex; align-items: center; gap: 16px; }
          .logo { height: 48px; width: auto; flex-shrink: 0; }
          .title { font-size: 20px; font-weight: 700; color: var(--black); }
          .subtitle { font-size: 12px; color: var(--muted); margin-top: 2px; }
          .badge { padding: 6px 14px; border-radius: 6px; font-weight: 700; font-size: 13px; color: #FFF; white-space: nowrap; }
          .kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(160px, 1fr)); gap: 12px; }
          .kpi { background: var(--card); border-radius: 8px; padding: 12px 14px; border-left: 4px solid var(--royal); box-shadow: 0 1px 4px rgba(0,0,0,0.05); }
          .kpi-label { font-size: 11px; text-transform: uppercase; letter-spacing: 0.04em; color: var(--muted); font-weight: 600; }
          .kpi-val { font-size: 20px; font-weight: 700; margin-top: 4px; color: var(--black); }
          .kpi-sub { font-size: 11px; color: var(--muted); margin-top: 2px; }
          .alerts { background: var(--black); color: #FFF; border-radius: 8px; padding: 14px 18px; border-left: 5px solid var(--flux-blue); }
          .alerts h3 { font-size: 13px; color: var(--flux-blue); text-transform: uppercase; margin-bottom: 6px; }
          .alerts ul { margin-left: 18px; font-size: 13px; }
          .alerts li { margin-bottom: 4px; }
          .card { background: var(--card); border-radius: 10px; padding: 16px 20px; box-shadow: 0 1px 4px rgba(0,0,0,0.05); }
          .card h2 { font-size: 16px; font-weight: 700; color: var(--black); margin-bottom: 10px; padding-bottom: 6px; border-bottom: 2px solid var(--silver); display: flex; justify-content: space-between; align-items: center; gap: 10px; flex-wrap: wrap; }
          .grid-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; }
          @media (max-width: 900px) { .grid-2 { grid-template-columns: 1fr; } }
          table { width: 100%; border-collapse: collapse; font-size: 12px; }
          th { background: var(--black); color: #FFF; text-align: left; padding: 8px 10px; font-weight: 600; }
          td { padding: 7px 10px; border-bottom: 1px solid var(--silver); }
          tr:nth-child(even) td { background: #F8F9FB; }
          .pill { display: inline-block; padding: 2px 8px; border-radius: 4px; font-weight: 700; font-size: 10px; }
          .pill-pass { background: #DCFCE7; color: #166534; }
          .pill-warn { background: #FEF3C7; color: #92400E; }
          .pill-nodata { background: #E2E8F0; color: #334155; }
          .pill-fail { background: #FEE2E2; color: #991B1B; }
          .btn-link { display: inline-block; background: var(--royal); color: #FFF; text-decoration: none; padding: 3px 8px; border-radius: 4px; font-size: 11px; font-weight: 600; }
          .btn-link:hover { background: var(--flux-blue); }
          .cmd-box { background: #0F172A; color: #E2E8F0; border-radius: 6px; padding: 10px 12px; margin-top: 10px; display: flex; justify-content: space-between; align-items: center; gap: 10px; flex-wrap: wrap; font-size: 12px; }
          .cmd-box code { white-space: pre-wrap; word-break: break-all; }
          .audio-box { background: #F8F9FB; border: 1px solid var(--silver); border-radius: 8px; padding: 10px 14px; margin-bottom: 12px; display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 12px; }
          .audio-box audio { flex: 1; min-width: 240px; height: 36px; }
          .tuning-reasons { margin: 8px 0 12px 18px; font-size: 12px; color: var(--black); }
          .tuning-reasons li { margin-bottom: 4px; }
          canvas { width: 100%; height: 220px; background: #18181B; border-radius: 8px; display: block; }
      """;

  static final String INDEX_CSS =
      """
          body { font-family: 'Segoe UI', system-ui, -apple-system, BlinkMacSystemFont, sans-serif; background: #F2F3F5; color: #212020; padding: 24px; }
          .container { max-width: 1240px; margin: 0 auto; display: flex; flex-direction: column; gap: 20px; }
          .header { background: #FFF; border-top: 6px solid #254BA0; border-radius: 10px; padding: 18px 24px; display: flex; align-items: center; justify-content: space-between; box-shadow: 0 2px 6px rgba(0,0,0,0.06); }
          .logo { height: 50px; width: auto; flex-shrink: 0; }
          .card { background: #FFF; border-radius: 10px; padding: 18px 22px; box-shadow: 0 1px 4px rgba(0,0,0,0.05); }
          h2 { font-size: 17px; margin-bottom: 12px; border-bottom: 2px solid #E4E7EC; padding-bottom: 6px; }
          table { width: 100%; border-collapse: collapse; font-size: 13px; }
          th { background: #212020; color: #FFF; text-align: left; padding: 9px 12px; }
          td { padding: 8px 12px; border-bottom: 1px solid #E4E7EC; }
          tr:nth-child(even) td { background: #F8F9FB; }
          .pill { padding: 3px 8px; border-radius: 4px; font-weight: 700; font-size: 11px; }
          .pill-pass { background: #DCFCE7; color: #166534; }
          .pill-warn { background: #FEF3C7; color: #92400E; }
          .pill-nodata { background: #E2E8F0; color: #334155; }
          .pill-fail { background: #FEE2E2; color: #991B1B; }
          a.btn { background: #254BA0; color: #FFF; text-decoration: none; padding: 4px 10px; border-radius: 4px; font-size: 12px; font-weight: 600; }
      """;

  private HtmlReportStyles() {}

  static String sanitizeExternalUrl(String rawUrl) {
    return RunAnalyzer.isSafeHttpUrl(rawUrl) ? rawUrl.trim() : "";
  }

  static String sanitizeRelativePath(String rawPath) {
    if (rawPath == null) {
      return "";
    }
    String clean = rawPath.trim().replace('\\', '/');
    if (clean.isEmpty() || clean.startsWith("/") || clean.contains("..") || clean.contains(":")) {
      return "";
    }
    for (int i = 0; i < clean.length(); i++) {
      char ch = clean.charAt(i);
      if (ch <= 0x1F || ch == '"' || ch == '\'' || ch == '<' || ch == '>') {
        return "";
      }
    }
    return clean;
  }

  static String fmtFinite(double val, String format, String fallback) {
    return Double.isFinite(val) ? String.format(Locale.US, format, val) : fallback;
  }

  static String jsNum(double val, String format) {
    return Double.isFinite(val) ? String.format(Locale.US, format, val) : "null";
  }

  static String kpiCard(String label, String val, String sub) {
    return "    <div class=\"kpi\"><div class=\"kpi-label\">"
        + htmlEscape(label)
        + "</div><div class=\"kpi-val\">"
        + htmlEscape(val)
        + "</div><div class=\"kpi-sub\">"
        + htmlEscape(sub)
        + "</div></div>\n";
  }

  static String htmlEscape(String s) {
    if (s == null) {
      return "";
    }
    return s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace("\"", "&quot;")
        .replace("'", "&#39;");
  }

  static String jsStringEscape(String s) {
    if (s == null) {
      return "";
    }
    return FluxJson.escape(s)
        .replace("'", "\\'")
        .replace("</", "<\\/")
        .replace("<", "\\u003c")
        .replace(">", "\\u003e")
        .replace("\u2028", "\\u2028")
        .replace("\u2029", "\\u2029");
  }

  static String csvQuote(String s) {
    if (s == null) {
      return "";
    }
    if (s.contains(",") || s.contains("\"") || s.contains("\n") || s.contains("\r")) {
      return "\"" + s.replace("\"", "\"\"") + "\"";
    }
    return s;
  }
}
