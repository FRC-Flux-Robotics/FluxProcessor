package frc.flux.processor.report;

import frc.flux.processor.report.AutoSimVideoRenderer.AutoFrame;
import frc.flux.processor.report.AutoSimVideoRenderer.FloorFuelBall;
import frc.flux.processor.report.AutoSimVideoRenderer.ShotArc;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;

/** Generates the standalone offline 3D interactive Canvas viewer {@code student-auto.html}. */
final class AutoSimHtmlTemplate {

  private static final String FAVICON_DATA_URI =
      "data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'%3E%3Crect"
          + " width='64' height='64' rx='14' fill='%230f172a' stroke='%2338bdf8'"
          + " stroke-width='4'/%3E%3Cpolygon points='36,8 16,35 30,35 26,56 48,28 34,28'"
          + " fill='%23facc15'/%3E%3C/svg%3E";

  private AutoSimHtmlTemplate() {}

  static void writeInteractiveHtml(
      Path htmlFile,
      String routineName,
      String robotName,
      List<AutoFrame> frames,
      List<ShotArc> shots,
      List<FloorFuelBall> floorBalls,
      boolean field2026,
      String autoWarning)
      throws IOException {
    StringBuilder framesJs = new StringBuilder(24576);
    framesJs.append("[");
    for (int i = 0; i < frames.size(); i++) {
      AutoFrame f = frames.get(i);
      framesJs.append(
          String.format(
              Locale.US,
              "{t:%.3f,x:%.4f,y:%.4f,h:%.4f,vx:%.3f,vy:%.3f,om:%.3f,elev:%.3f,arm:%.3f,rol:%.2f,vBat:%.2f,iDrv:%.1f,scale:%.2f,st:\"%s\"}",
              f.timeSec(),
              f.xMeters(),
              f.yMeters(),
              f.headingRad(),
              f.vxMps(),
              f.vyMps(),
              f.omegaRadPerSec(),
              f.elevatorHeightM(),
              f.armAngleRad(),
              f.intakeRollerRps(),
              f.batteryVoltage(),
              f.driveStatorAmps(),
              f.accelScale(),
              HtmlReportStyles.jsStringEscape(f.stateLabel())));
      if (i + 1 < frames.size()) {
        framesJs.append(",");
      }
    }
    framesJs.append("]");

    StringBuilder shotsJs = new StringBuilder(4096);
    shotsJs.append("[");
    for (int i = 0; i < shots.size(); i++) {
      ShotArc s = shots.get(i);
      shotsJs.append(
          String.format(
              Locale.US,
              "{id:%d,t0:%.3f,tof:%.3f,x0:%.3f,y0:%.3f,z0:%.3f,x1:%.3f,y1:%.3f,z1:%.3f,apex:%.3f,scored:%s}",
              s.shotId(),
              s.launchTimeSec(),
              s.flightTimeSec(),
              s.startX(),
              s.startY(),
              s.startZ(),
              s.targetX(),
              s.targetY(),
              s.targetZ(),
              s.apexZ(),
              s.scored() ? "true" : "false"));
      if (i + 1 < shots.size()) {
        shotsJs.append(",");
      }
    }
    shotsJs.append("]");

    StringBuilder ballsJs = new StringBuilder(2048);
    ballsJs.append("[");
    for (int i = 0; i < floorBalls.size(); i++) {
      FloorFuelBall b = floorBalls.get(i);
      ballsJs.append(
          String.format(
              Locale.US,
              "{x:%.3f,y:%.3f,tPick:%.3f}",
              b.xMeters(),
              b.yMeters(),
              b.pickedUpTimeSec()));
      if (i + 1 < floorBalls.size()) {
        ballsJs.append(",");
      }
    }
    ballsJs.append("]");

    boolean emptyStudentStarter =
        AutoSimVideoRenderer.isEmptyStudentStarter(routineName, frames, shots);
    String warningBannerHtml =
        (autoWarning != null && !autoWarning.isBlank())
            ? "<div class=\"warn-banner\">SafeAuto Warning: "
                + HtmlReportStyles.htmlEscape(autoWarning)
                + "</div>\n"
            : (emptyStudentStarter
                ? "<div class=\"student-banner\">STUDENT NOTE: Empty starter auto — open"
                    + " <code>src/main/java/frc/robot/autos/StudentAutoRoutines.java</code>"
                    + " (<code>createStudentDefaultAuto</code>), add your commands, and re-run"
                    + " <code>./gradlew renderAuto</code>!</div>\n"
                : "");

    String hubConstJs =
        String.format(
            Locale.US,
            "const HUB_X = %.3f, HUB_Y = %.3f, HUB_Z = %.2f, HUB_R = %.2f;\n",
            AutoSimVideoRenderer.HUB_BLUE_X,
            AutoSimVideoRenderer.HUB_BLUE_Y,
            AutoSimVideoRenderer.HUB_TOP_Z,
            AutoSimVideoRenderer.HUB_RADIUS_M);

    StringBuilder html = new StringBuilder(32768);
    html.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n")
        .append("<meta charset=\"UTF-8\">\n")
        .append("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n")
        .append("<link rel=\"icon\" type=\"image/svg+xml\" href=\"")
        .append(FAVICON_DATA_URI)
        .append("\">\n")
        .append("<title>FLUX 10413 — ")
        .append(HtmlReportStyles.htmlEscape(routineName))
        .append("</title>\n<style>\n")
        .append(
            "  body{margin:0;background:#0a0e17;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;display:flex;flex-direction:column;height:100vh;overflow:hidden;}\n")
        .append(
            "  header{padding:10px 18px;background:#0f172a;border-bottom:2px solid"
                + " #38bdf8;display:flex;justify-content:space-between;align-items:center;gap:12px;}\n")
        .append(
            "  .warn-banner{background:#991b1b;color:#fff;padding:7px"
                + " 18px;font-size:12.5px;font-weight:700;border-bottom:1px solid #f87171;}\n")
        .append(
            "  .student-banner{background:#1e3a8a;color:#e0f2fe;padding:7px"
                + " 18px;font-size:12.5px;font-weight:700;border-bottom:1px solid #38bdf8;}\n")
        .append(
            "  .student-banner code{background:rgba(15,23,42,0.55);padding:1px"
                + " 5px;border-radius:4px;color:#facc15;}\n")
        .append(
            "  .badge{padding:4px"
                + " 12px;border-radius:6px;background:#38bdf8;color:#0f172a;font-weight:800;font-size:12.5px;letter-spacing:0.02em;}\n")
        .append(
            "  #viewport{flex:1;position:relative;display:flex;justify-content:center;align-items:center;min-height:0;}\n")
        .append("  canvas{width:100%;height:100%;display:block;cursor:grab;}\n")
        .append("  canvas:active{cursor:grabbing;}\n")
        .append(
            "  .hint{position:absolute;left:16px;top:12px;background:rgba(15,23,42,0.82);border:1px"
                + " solid #334155;border-radius:7px;padding:5px"
                + " 10px;font-size:11.5px;color:#94a3b8;pointer-events:none;}\n")
        .append(
            "  footer{padding:9px 18px 11px 18px;background:#0f172a;border-top:1px solid"
                + " #334155;display:flex;flex-direction:column;gap:7px;font-family:ui-monospace,SFMono-Regular,monospace;font-size:12.5px;}\n")
        .append("  .controls-row{display:flex;gap:10px;align-items:center;}\n")
        .append(
            "  .telem-row{display:flex;justify-content:space-between;flex-wrap:wrap;gap:10px;color:#cbd5e1;}\n")
        .append(
            "  button{background:#2563eb;color:#fff;border:1px solid #3b82f6;padding:5px"
                + " 12px;border-radius:6px;font-weight:700;font-size:12px;cursor:pointer;}\n")
        .append("  button.secondary{background:#1e293b;border-color:#475569;color:#e2e8f0;}\n")
        .append("  button:hover{filter:brightness(1.1);}\n")
        .append("  input[type=range]{flex:1;accent-color:#38bdf8;cursor:pointer;}\n")
        .append("</style>\n</head>\n<body>\n<header>\n")
        .append("  <div><strong>FLUX 10413 • ")
        .append(HtmlReportStyles.htmlEscape(routineName))
        .append("</strong> <span style=\"color:#94a3b8;margin-left:8px;\">(")
        .append(HtmlReportStyles.htmlEscape(robotName))
        .append(")</span></div>\n")
        .append("  <div id=\"stateBadge\" class=\"badge\">STATE: IDLE</div>\n")
        .append("</header>\n")
        .append(warningBannerHtml)
        .append("<div id=\"viewport\">\n")
        .append("  <canvas id=\"simCanvas\"></canvas>\n")
        .append(
            "  <div class=\"hint\">Drag to orbit 3D • Scroll to zoom • Space: Play/Pause • ←/→:"
                + " Step frame</div>\n")
        .append("</div>\n<footer>\n  <div class=\"controls-row\">\n")
        .append("    <button id=\"playBtn\">Pause</button>\n")
        .append("    <button id=\"speedBtn\" class=\"secondary\">1.0x</button>\n")
        .append("    <button id=\"resetCamBtn\" class=\"secondary\">Reset View</button>\n")
        .append(
            "    <span id=\"timeLbl\" style=\"color:#38bdf8;font-weight:700;min-width:128px;\">T ="
                + " 0.00s / 15.00s</span>\n")
        .append("    <input id=\"scrubber\" type=\"range\" min=\"0\" max=\"")
        .append(Math.max(0, frames.size() - 1))
        .append("\" value=\"0\">\n  </div>\n  <div class=\"telem-row\">\n")
        .append("    <span id=\"poseLbl\">POSE: X=+0.00m Y=+0.00m Yaw=+0.0°</span>\n")
        .append("    <span id=\"mechLbl\" style=\"color:#94a3b8;\">HUB SCORES: 0 / 0</span>\n")
        .append("  </div>\n</footer>\n<script>\n")
        .append("const FRAMES = ")
        .append(framesJs)
        .append(";\nconst SHOTS = ")
        .append(shotsJs)
        .append(";\nconst FLOOR_BALLS = ")
        .append(ballsJs)
        .append(";\nconst FIELD_2026 = ")
        .append(field2026 ? "true" : "false")
        .append(";\n")
        .append(hubConstJs)
        .append(VIEWER_JS)
        .append("</script>\n</body>\n</html>\n");

    if (htmlFile.getParent() != null) {
      Files.createDirectories(htmlFile.getParent());
    }
    Files.writeString(htmlFile, html.toString(), StandardCharsets.UTF_8);
  }

  private static final String VIEWER_JS =
      """
      const canvas = document.getElementById('simCanvas');
      const ctx = canvas.getContext('2d');
      const SPEEDS = [1.0, 0.5, 2.0];
      let idx = 0, playing = true, speedIdx = 0, tickAcc = 0;
      let az = -0.663, el = 0.593, zoom = FIELD_2026 ? 98 : 130, panX = 0, panY = 0;
      let dragging = false, lx = 0, ly = 0;
      canvas.addEventListener('mousedown', e => { dragging = true; lx = e.clientX; ly = e.clientY; });
      window.addEventListener('mouseup', () => dragging = false);
      window.addEventListener('mousemove', e => {
        if(!dragging) return;
        az += (e.clientX - lx) * 0.007;
        el = Math.max(0.18, Math.min(1.42, el + (e.clientY - ly) * 0.007));
        lx = e.clientX; ly = e.clientY; draw();
      });
      canvas.addEventListener('wheel', e => { e.preventDefault(); zoom = Math.max(48, Math.min(280, zoom - e.deltaY * 0.11)); draw(); }, {passive:false});
      const scrubber = document.getElementById('scrubber');
      const playBtn = document.getElementById('playBtn');
      const speedBtn = document.getElementById('speedBtn');
      const resetCamBtn = document.getElementById('resetCamBtn');
      playBtn.onclick = () => { playing = !playing; playBtn.textContent = playing ? 'Pause' : 'Play'; };
      speedBtn.onclick = () => { speedIdx = (speedIdx + 1) % SPEEDS.length; speedBtn.textContent = SPEEDS[speedIdx].toFixed(1) + 'x'; };
      resetCamBtn.onclick = () => { az = -0.663; el = 0.593; zoom = FIELD_2026 ? 98 : 130; panX = 0; panY = 0; draw(); };
      scrubber.oninput = e => { playing = false; playBtn.textContent = 'Play'; idx = parseInt(e.target.value, 10); draw(); };
      window.addEventListener('keydown', e => {
        if(e.code === 'Space') { e.preventDefault(); playBtn.click(); }
        else if(e.code === 'ArrowRight' && FRAMES.length) { playing = false; playBtn.textContent = 'Play'; idx = (idx + 1) % FRAMES.length; draw(); }
        else if(e.code === 'ArrowLeft' && FRAMES.length) { playing = false; playBtn.textContent = 'Play'; idx = (idx - 1 + FRAMES.length) % FRAMES.length; draw(); }
      });
      function stateColor(st, alpha) {
        const a = alpha === undefined ? 1.0 : alpha;
        if(st === 'INTAKING') return `rgba(52,211,153,${a})`;
        if(st === 'SCORING_LOW' || st === 'PREPPING_SHOT') return `rgba(56,189,248,${a})`;
        if(st === 'SCORING_HIGH' || st === 'SHOOTING') return `rgba(250,204,21,${a})`;
        if(st === 'EJECTING' || st === 'OUTTAKING') return `rgba(248,113,113,${a})`;
        return `rgba(129,140,248,${a})`;
      }
      function proj(wx, wy, wz, cx, cy) {
        const dx = wx - cx, dy = wy - cy;
        const rx = dx * Math.cos(az) - dy * Math.sin(az);
        const ry = dx * Math.sin(az) + dy * Math.cos(az);
        return [canvas.clientWidth * 0.44 + panX + rx * zoom, canvas.clientHeight * 0.56 + panY - (ry * Math.sin(el) + wz * Math.cos(el)) * zoom];
      }
      function line3D(x0,y0,z0,x1,y1,z1,cx,cy) {
        const p0 = proj(x0,y0,z0,cx,cy), p1 = proj(x1,y1,z1,cx,cy);
        ctx.beginPath(); ctx.moveTo(p0[0],p0[1]); ctx.lineTo(p1[0],p1[1]); ctx.stroke();
      }
      function quad3D(pts, cx, cy, fill, stroke, lw) {
        const pr = pts.map(p => proj(p[0],p[1],p[2],cx,cy));
        ctx.beginPath(); ctx.moveTo(pr[0][0],pr[0][1]);
        for(let i=1;i<pr.length;i++) ctx.lineTo(pr[i][0],pr[i][1]);
        ctx.closePath();
        if(fill) { ctx.fillStyle = fill; ctx.fill(); }
        if(stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw || 1.3; ctx.stroke(); }
      }
      function draw2026Field(f, cx, cy) {
        quad3D([[0,0.5,0],[8.3,0.5,0],[8.3,7.7,0],[0,7.7,0]], cx, cy, '#121926', 'rgba(59,130,246,0.6)', 1.5);
        for(let gx=0; gx<=8; gx++) {
          ctx.strokeStyle = gx === 5 ? 'rgba(59,130,246,0.55)' : 'rgba(51,65,85,0.45)'; ctx.lineWidth = 1;
          line3D(gx,0.5,0, gx,7.7,0, cx,cy);
        }
        for(let gy=1; gy<=7; gy++) {
          ctx.strokeStyle = 'rgba(51,65,85,0.45)'; ctx.lineWidth = 1;
          line3D(0,gy,0, 8.3,gy,0, cx,cy);
        }
        quad3D([[0,0.5,0],[0,7.7,0],[0,7.7,0.65],[0,0.5,0.65]], cx, cy, 'rgba(30,64,175,0.42)', 'rgba(96,165,250,0.75)', 1.5);
        quad3D([[0.55,5.32,0.005],[1.18,5.32,0.005],[1.18,6.52,0.005],[0.55,6.52,0.005]], cx, cy, 'rgba(16,185,129,0.22)', 'rgba(52,211,153,0.78)', 1.6);
        const dLbl = proj(0.86, 6.62, 0.14, cx, cy);
        ctx.fillStyle = '#6ee7b7'; ctx.font = 'bold 11px system-ui,sans-serif'; ctx.fillText('BLUE DEPOT', dLbl[0]-34, dLbl[1]);
        for(const b of FLOOR_BALLS) {
          if(f.t <= b.tPick) {
            const bp = proj(b.x, b.y, 0.08, cx, cy);
            ctx.fillStyle = 'rgba(0,0,0,0.45)'; ctx.beginPath(); ctx.ellipse(bp[0], bp[1]+2, 6, 3.5, 0, 0, Math.PI*2); ctx.fill();
            ctx.fillStyle = '#facc15'; ctx.beginPath(); ctx.arc(bp[0], bp[1]-1, 6, 0, Math.PI*2); ctx.fill();
            ctx.strokeStyle = '#ca8a04'; ctx.lineWidth = 1.2; ctx.stroke();
          }
        }
        ctx.setLineDash([4,5]); ctx.strokeStyle = 'rgba(148,163,184,0.3)'; ctx.lineWidth = 1.3;
        ctx.beginPath();
        for(let i=0;i<FRAMES.length;i++) { const p = proj(FRAMES[i].x, FRAMES[i].y, 0.01, cx, cy); if(i===0) ctx.moveTo(p[0],p[1]); else ctx.lineTo(p[0],p[1]); }
        ctx.stroke(); ctx.setLineDash([]);
        ctx.lineWidth = 3.2; ctx.lineCap = 'round';
        for(let i=1;i<=idx;i++) {
          ctx.strokeStyle = stateColor(FRAMES[i].st, 0.88);
          line3D(FRAMES[i-1].x, FRAMES[i-1].y, 0.02, FRAMES[i].x, FRAMES[i].y, 0.02, cx, cy);
        }
        if(f.st === 'PREPPING_SHOT' || f.st === 'SHOOTING') {
          ctx.setLineDash([5,5]); ctx.strokeStyle = 'rgba(56,189,248,0.6)'; ctx.lineWidth = 1.7;
          line3D(f.x, f.y, 0.45, HUB_X, HUB_Y, HUB_Z, cx, cy);
          ctx.setLineDash([]);
        }
        draw2026Robot(f, cx, cy);
        draw2026HexHub(cx, cy);
        for(const s of SHOTS) {
          if(f.t < s.t0) continue;
          const elapsed = f.t - s.t0;
          const prog = Math.min(1.0, elapsed / Math.max(0.05, s.tof));
          ctx.strokeStyle = prog < 1.0 ? 'rgba(250,204,21,0.92)' : (s.scored ? 'rgba(52,211,153,0.6)' : 'rgba(248,113,113,0.6)');
          ctx.lineWidth = prog < 1.0 ? 2.8 : 1.8; ctx.beginPath();
          const maxSeg = Math.max(1, Math.round(prog * 24));
          for(let k=0; k<=maxSeg; k++) {
            const u = Math.min(prog, k / 24.0);
            const bx = s.x0 + u*(s.x1-s.x0), by = s.y0 + u*(s.y1-s.y0);
            const bz = (1-u)*s.z0 + u*s.z1 + 4*u*(1-u)*(s.apex - 0.5*(s.z0+s.z1));
            const sp = proj(bx, by, bz, cx, cy);
            if(k===0) ctx.moveTo(sp[0],sp[1]); else ctx.lineTo(sp[0],sp[1]);
          }
          ctx.stroke();
          if(prog < 1.0) {
            const bx = s.x0 + prog*(s.x1-s.x0), by = s.y0 + prog*(s.y1-s.y0);
            const bz = (1-prog)*s.z0 + prog*s.z1 + 4*prog*(1-prog)*(s.apex - 0.5*(s.z0+s.z1));
            const sh = proj(bx, by, 0.01, cx, cy), bp = proj(bx, by, bz, cx, cy);
            ctx.fillStyle = 'rgba(0,0,0,0.45)'; ctx.beginPath(); ctx.ellipse(sh[0], sh[1], 5, 3, 0, 0, Math.PI*2); ctx.fill();
            ctx.fillStyle = '#facc15'; ctx.beginPath(); ctx.arc(bp[0], bp[1], 7, 0, Math.PI*2); ctx.fill();
            ctx.fillStyle = '#fef08a'; ctx.beginPath(); ctx.arc(bp[0]-2, bp[1]-2, 2.5, 0, Math.PI*2); ctx.fill();
          } else if(elapsed < s.tof + 0.65 && s.scored) {
            const ht = proj(HUB_X, HUB_Y, HUB_Z + 0.08, cx, cy);
            ctx.strokeStyle = 'rgba(52,211,153,0.88)'; ctx.lineWidth = 2.6;
            ctx.beginPath(); ctx.ellipse(ht[0], ht[1], 19, 10, 0, 0, Math.PI*2); ctx.stroke();
          }
        }
      }
      function draw2026HexHub(cx, cy) {
        const rBase = 0.78, zMid = 1.15, baseH = [], midH = [], topH = [];
        for(let i=0;i<6;i++) {
          const a = (60*i + 30) * Math.PI / 180.0;
          baseH.push([HUB_X + rBase*Math.cos(a), HUB_Y + rBase*Math.sin(a)]);
          midH.push([HUB_X + rBase*0.72*Math.cos(a), HUB_Y + rBase*0.72*Math.sin(a)]);
          topH.push([HUB_X + HUB_R*Math.cos(a), HUB_Y + HUB_R*Math.sin(a)]);
        }
        for(let i=0;i<6;i++) {
          const n = (i+1)%6;
          quad3D([[baseH[i][0],baseH[i][1],0],[baseH[n][0],baseH[n][1],0],[midH[n][0],midH[n][1],zMid],[midH[i][0],midH[i][1],zMid]], cx, cy, 'rgba(30,58,138,0.48)', 'rgba(59,130,246,0.68)', 1.2);
          quad3D([[midH[i][0],midH[i][1],zMid],[midH[n][0],midH[n][1],zMid],[topH[n][0],topH[n][1],HUB_Z],[topH[i][0],topH[i][1],HUB_Z]], cx, cy, 'rgba(37,99,235,0.45)', 'rgba(96,165,250,0.82)', 1.3);
        }
        ctx.strokeStyle = 'rgba(250,204,21,0.92)'; ctx.lineWidth = 2.6;
        for(let i=0;i<6;i++) { const n=(i+1)%6; line3D(topH[i][0],topH[i][1],HUB_Z, topH[n][0],topH[n][1],HUB_Z, cx,cy); }
        const lbl = proj(HUB_X, HUB_Y, HUB_Z + 0.28, cx, cy);
        ctx.fillStyle = '#93c5fd'; ctx.font = 'bold 11.5px system-ui,sans-serif'; ctx.fillText('2026 BLUE HUB (Z=1.83m)', lbl[0]-66, lbl[1]);
      }
      function draw2026Robot(f, cx, cy) {
        const rx = f.x, ry = f.y, c = Math.cos(f.h), sn = Math.sin(f.h), half = 0.42, zb = 0.05, zt = 0.20;
        const lc = [[-half,-half],[half,-half],[half,half],[-half,half]];
        const wc = lc.map(p => [rx + p[0]*c - p[1]*sn, ry + p[0]*sn + p[1]*c]);
        for(let i=0;i<4;i++) {
          const n = (i+1)%4;
          quad3D([[wc[i][0],wc[i][1],zb],[wc[n][0],wc[n][1],zb],[wc[n][0],wc[n][1],zt],[wc[i][0],wc[i][1],zt]], cx, cy, 'rgba(37,99,235,0.88)', '#93c5fd', 1.4);
        }
        quad3D([[wc[0][0],wc[0][1],zt],[wc[1][0],wc[1][1],zt],[wc[2][0],wc[2][1],zt],[wc[3][0],wc[3][1],zt]], cx, cy, 'rgba(30,41,59,0.92)', '#93c5fd', 1.3);
        const intaking = Math.abs(f.rol) > 5.0 || f.st === 'INTAKING';
        const ext = intaking ? 0.62 : 0.44;
        const ixL = rx + ext*c - (-0.28)*sn, iyL = ry + ext*sn + (-0.28)*c;
        const ixR = rx + ext*c - (0.28)*sn, iyR = ry + ext*sn + (0.28)*c;
        ctx.strokeStyle = intaking ? '#34d399' : '#94a3b8'; ctx.lineWidth = 3.4;
        line3D(ixL,iyL,0.12, ixR,iyR,0.12, cx,cy);
        ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 2.8;
        line3D(rx + 0.08*c, ry + 0.08*sn, zt+0.02, rx + 0.48*c, ry + 0.48*sn, zt+0.02, cx, cy);
        const sx0 = rx - 0.10*c, sy0 = ry - 0.10*sn;
        const pitch = (52.0 - (f.elev / 10.0) * 24.0) * Math.PI / 180.0;
        const sx1 = sx0 + 0.36*Math.cos(pitch)*c, sy1 = sy0 + 0.36*Math.cos(pitch)*sn, sz1 = 0.25 + 0.36*Math.sin(pitch);
        ctx.strokeStyle = '#facc15'; ctx.lineWidth = 4.0;
        line3D(sx0,sy0,0.22, sx1,sy1,sz1, cx,cy);
        const mz = proj(sx1, sy1, sz1, cx, cy);
        ctx.fillStyle = f.scale > 25.0 ? '#facc15' : '#94a3b8'; ctx.beginPath(); ctx.arc(mz[0], mz[1], 5, 0, Math.PI*2); ctx.fill();
      }
      function draw2027EmptyField(f, cx, cy) {
        quad3D([[-6,-4,0],[6,-4,0],[6,4,0],[-6,4,0]], cx, cy, '#121926', '#2d3a52', 1.4);
        for(let gx=-6; gx<=6; gx++) { ctx.strokeStyle = gx===0 ? 'rgba(56,189,248,0.5)' : 'rgba(51,65,85,0.45)'; ctx.lineWidth = 1; line3D(gx,-4,0, gx,4,0, cx,cy); }
        for(let gy=-4; gy<=4; gy++) { ctx.strokeStyle = gy===0 ? 'rgba(52,211,153,0.5)' : 'rgba(51,65,85,0.45)'; ctx.lineWidth = 1; line3D(-6,gy,0, 6,gy,0, cx,cy); }
        ctx.setLineDash([6,6]); ctx.strokeStyle = 'rgba(56,189,248,0.45)'; ctx.lineWidth = 1.5;
        line3D(-2.5,-1.5,0.01, 2.5,-1.5,0.01, cx,cy); line3D(2.5,-1.5,0.01, 2.5,1.5,0.01, cx,cy);
        line3D(2.5,1.5,0.01, -2.5,1.5,0.01, cx,cy); line3D(-2.5,1.5,0.01, -2.5,-1.5,0.01, cx,cy);
        ctx.setLineDash([]);
        ctx.lineWidth = 3.2;
        for(let i=1;i<=idx;i++) { ctx.strokeStyle = stateColor(FRAMES[i].st, 0.88); line3D(FRAMES[i-1].x, FRAMES[i-1].y, 0.02, FRAMES[i].x, FRAMES[i].y, 0.02, cx, cy); }
        const rx = f.x, ry = f.y, c = Math.cos(f.h), sn = Math.sin(f.h), half = 0.42, zb = 0.05, zt = 0.20;
        const lc = [[-half,-half],[half,-half],[half,half],[-half,half]];
        const wc = lc.map(p => [rx + p[0]*c - p[1]*sn, ry + p[0]*sn + p[1]*c]);
        for(let i=0;i<4;i++) { const n=(i+1)%4; quad3D([[wc[i][0],wc[i][1],zb],[wc[n][0],wc[n][1],zb],[wc[n][0],wc[n][1],zt],[wc[i][0],wc[i][1],zt]], cx, cy, 'rgba(37,99,235,0.88)', '#93c5fd', 1.4); }
        quad3D([[wc[0][0],wc[0][1],zt],[wc[1][0],wc[1][1],zt],[wc[2][0],wc[2][1],zt],[wc[3][0],wc[3][1],zt]], cx, cy, 'rgba(30,41,59,0.92)', '#93c5fd', 1.3);
        ctx.strokeStyle = '#facc15'; ctx.lineWidth = 3.0; line3D(rx+0.10*c, ry+0.10*sn, zt+0.02, rx+0.52*c, ry+0.52*sn, zt+0.02, cx, cy);
        const cz = zt + 0.18 + Math.max(0.0, f.elev);
        ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 3.5; line3D(rx, ry, zt, rx, ry, cz, cx, cy);
        const ax = rx + 0.42*Math.cos(f.arm)*c, ay = ry + 0.42*Math.cos(f.arm)*sn, azPt = cz + 0.42*Math.sin(f.arm);
        ctx.strokeStyle = '#facc15'; ctx.lineWidth = 3.8; line3D(rx, ry, cz, ax, ay, azPt, cx, cy);
        const rp = proj(ax, ay, azPt, cx, cy);
        ctx.fillStyle = Math.abs(f.rol) > 1.0 ? (f.rol > 0 ? '#34d399' : '#f87171') : '#e2e8f0';
        ctx.beginPath(); ctx.arc(rp[0], rp[1], 6.5, 0, Math.PI*2); ctx.fill();
      }
      function drawMiniMap(f) {
        const cw = canvas.clientWidth, mw = 215, mh = 144, mx = cw - mw - 16, my = 14;
        if(cw < 560) return;
        ctx.fillStyle = 'rgba(15,23,42,0.9)'; ctx.strokeStyle = '#475569'; ctx.lineWidth = 1.4;
        ctx.beginPath(); ctx.roundRect(mx, my, mw, mh, 10); ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#94a3b8'; ctx.font = 'bold 10.5px system-ui,sans-serif';
        ctx.fillText(FIELD_2026 ? '2D TOP-DOWN (2026 Blue Wing)' : '2D TOP-DOWN MAP (5m × 3m)', mx + 12, my + 16);
        if(FIELD_2026) {
          const sc = 19.0, ox = mx + 18.0, oy = my + mh - 12.0;
          ctx.strokeStyle = 'rgba(59,130,246,0.4)'; ctx.strokeRect(ox, oy - 6.0*sc, 5.5*sc, 5.5*sc);
          ctx.fillStyle = 'rgba(16,185,129,0.28)'; ctx.fillRect(ox + 0.55*sc, oy - (6.52-1.2)*sc, 0.63*sc, 1.20*sc);
          const hx = ox + HUB_X*sc, hy = oy - (HUB_Y - 1.2)*sc;
          ctx.fillStyle = '#facc15'; ctx.beginPath(); ctx.arc(hx, hy, 5, 0, Math.PI*2); ctx.fill();
          for(const b of FLOOR_BALLS) {
            if(f.t <= b.tPick) { ctx.fillStyle = 'rgba(250,204,21,0.8)'; ctx.beginPath(); ctx.arc(ox + b.x*sc, oy - (b.y-1.2)*sc, 2.6, 0, Math.PI*2); ctx.fill(); }
          }
          ctx.lineWidth = 1.8;
          for(let i=1;i<=idx;i++) {
            ctx.strokeStyle = stateColor(FRAMES[i].st, 0.9);
            ctx.beginPath(); ctx.moveTo(ox + FRAMES[i-1].x*sc, oy - (FRAMES[i-1].y-1.2)*sc); ctx.lineTo(ox + FRAMES[i].x*sc, oy - (FRAMES[i].y-1.2)*sc); ctx.stroke();
          }
          ctx.strokeStyle = 'rgba(250,204,21,0.5)'; ctx.lineWidth = 1.1;
          for(const s of SHOTS) { if(f.t >= s.t0) { ctx.beginPath(); ctx.moveTo(ox + s.x0*sc, oy - (s.y0-1.2)*sc); ctx.lineTo(hx, hy); ctx.stroke(); } }
          const rx = ox + f.x*sc, ry = oy - (f.y-1.2)*sc;
          ctx.fillStyle = '#38bdf8'; ctx.beginPath(); ctx.arc(rx, ry, 4.2, 0, Math.PI*2); ctx.fill();
          ctx.strokeStyle = '#facc15'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(rx + Math.cos(f.h)*9, ry - Math.sin(f.h)*9); ctx.stroke();
        } else {
          const cx = mx + mw*0.48, cy = my + mh*0.58, sc = 26.0;
          ctx.strokeStyle = 'rgba(56,189,248,0.35)'; ctx.strokeRect(cx - 2.5*sc, cy - 1.5*sc, 5.0*sc, 3.0*sc);
          ctx.lineWidth = 2.0;
          for(let i=1;i<=idx;i++) { ctx.strokeStyle = stateColor(FRAMES[i].st, 0.9); ctx.beginPath(); ctx.moveTo(cx + FRAMES[i-1].x*sc, cy - FRAMES[i-1].y*sc); ctx.lineTo(cx + FRAMES[i].x*sc, cy - FRAMES[i].y*sc); ctx.stroke(); }
          const rx = cx + f.x*sc, ry = cy - f.y*sc;
          ctx.fillStyle = '#facc15'; ctx.beginPath(); ctx.arc(rx, ry, 4.2, 0, Math.PI*2); ctx.fill();
          ctx.strokeStyle = '#facc15'; ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(rx + Math.cos(f.h)*9, ry - Math.sin(f.h)*9); ctx.stroke();
        }
      }
      function draw() {
        const dpr = window.devicePixelRatio || 1;
        const cw = Math.max(1, canvas.clientWidth), ch = Math.max(1, canvas.clientHeight);
        canvas.width = Math.floor(cw * dpr); canvas.height = Math.floor(ch * dpr);
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        ctx.fillStyle = '#0a0e17'; ctx.fillRect(0, 0, cw, ch);
        if (!FRAMES.length) return;
        const f = FRAMES[idx];
        const cx = FIELD_2026 ? 3.15 : f.x * 0.35, cy = FIELD_2026 ? 4.10 : f.y * 0.35;
        if(FIELD_2026) draw2026Field(f, cx, cy); else draw2027EmptyField(f, cx, cy);
        drawMiniMap(f);
        const spd = Math.hypot(f.vx, f.vy);
        document.getElementById('timeLbl').textContent = `T = ${f.t.toFixed(2)}s / ${FRAMES[FRAMES.length-1].t.toFixed(2)}s`;
        document.getElementById('poseLbl').textContent = `POSE: X=${(f.x>=0?'+':'')+f.x.toFixed(2)}m Y=${(f.y>=0?'+':'')+f.y.toFixed(2)}m Yaw=${(f.h*180/Math.PI).toFixed(1)}°  |  SPEED: ${spd.toFixed(2)} m/s (ω=${f.om.toFixed(2)} rad/s)`;
        if(FIELD_2026) {
          const scored = SHOTS.filter(s => s.scored && (s.t0 + s.tof) <= f.t).length;
          const launched = SHOTS.filter(s => s.t0 <= f.t).length;
          document.getElementById('mechLbl').textContent = `SHOOTER: ${f.scale.toFixed(1)} RPS  Hood=${f.elev.toFixed(2)} rot  Intake=${f.rol.toFixed(1)} RPS  |  BATT: ${f.vBat.toFixed(2)}V (${f.iDrv.toFixed(0)}A)  |  HUB SCORES: ${scored} / ${launched}`;
        } else {
          document.getElementById('mechLbl').textContent = `ELEV: ${f.elev.toFixed(2)}m  Arm=${(f.arm*180/Math.PI).toFixed(1)}°  Roller=${f.rol.toFixed(1)} RPS  |  BATT: ${f.vBat.toFixed(2)}V (${f.iDrv.toFixed(0)}A)  CG Scale=${f.scale.toFixed(2)}x`;
        }
        const badge = document.getElementById('stateBadge');
        badge.textContent = 'STATE: ' + f.st;
        badge.style.background = stateColor(f.st, 1.0);
        scrubber.value = idx;
      }
      setInterval(() => {
        if(playing && FRAMES.length) {
          tickAcc += SPEEDS[speedIdx];
          while(tickAcc >= 1.0) { idx = (idx + 1) % FRAMES.length; tickAcc -= 1.0; }
          draw();
        }
      }, 40);
      window.addEventListener('resize', draw);
      draw();
      """;
}
