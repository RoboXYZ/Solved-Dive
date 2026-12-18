// SPDX-License-Identifier: GPL-3.0-only
import { clamp } from "./projection.mjs";
import { plus, scale, sub } from "./kinematics.mjs";

export function createDial(project, anchor, basis) {
  // Azimuthal equidistant map. Keep the virtual target on the cursor's XY projection.
  function discGeometry() {
    const [x, y] = project(anchor(), 0);
    return { x, y, r: clamp(Math.min(x, 720 - x, y, 540 - y) - 76, 86, 151) };
  }
  function discTarget(p) {
    const { x, y, r } = discGeometry();
    const dx = p[0] - x,
      dy = p[1] - y,
      n = Math.hypot(dx, dy);
    const d = Math.min(n, r),
      angle = ((d / r) * Math.PI) / 2;
    const dz = d < 1e-6 ? (2 * r) / Math.PI : d / Math.tan(angle);
    const k = d / Math.max(n, 1e-9);
    return plus(anchor(), scale([dy * k, dx * k, -dz], 1 / 1080));
  }
  function discAngles(q) {
    const [x, y, z] = q[1] ? sub(q[1], q[0]) : basis().map((row) => row[2]);
    const tilt = (Math.atan2(Math.hypot(x, y), -z) * 180) / Math.PI;
    const heading = ((Math.atan2(y, -x) * 180) / Math.PI + 360) % 360;
    return { tilt, heading };
  }
  function rollText(deg) {
    return (deg > 0 ? "+" : "") + Number(deg.toFixed(1)) + "°";
  }
  function ringZone(p) {
    const { x, y, r } = discGeometry(),
      d = Math.hypot(p[0] - x, p[1] - y);
    return d <= r + 9 ? "disc" : d <= r + 70 ? "ring" : null;
  }
  function ringAngle(p) {
    const { x, y, r } = discGeometry(),
      dx = p[0] - x,
      dy = p[1] - y;
    return Math.hypot(dx, dy) < r * 0.25 ? null : Math.atan2(dy, dx);
  }
  function paintRoll(g, r, deg, highlight) {
    const a = (deg * Math.PI) / 180;
    const R = r + 36;
    const ink = highlight ? "#7fffe6" : "#55e7d2";
    g.save();
    g.lineCap = "butt";
    function track(rad, w, c) {
      g.beginPath();
      g.arc(0, 0, rad, 0, 2 * Math.PI);
      g.lineWidth = w;
      g.strokeStyle = c;
      g.stroke();
    }
    track(R, 50, highlight ? "#0e2633e8" : "#121d2bd9");
    track(R + 25, 1.4, "#ffffff8a");
    track(R - 25, 1.5, "#ffffff8a");
    g.save();
    for (let k = 0; k < 72; k++) {
      const major = k % 9 === 0;
      g.beginPath();
      g.moveTo(0, -R - 23);
      g.lineTo(0, -R - (major ? 10 : 17));
      g.strokeStyle = major ? "#fff" : "#ffffff94";
      g.lineWidth = major ? 2.5 : 1.6;
      g.stroke();
      g.rotate(Math.PI / 36);
    }
    g.restore();
    g.font = "600 " + (r < 105 ? 16 : 18) + "px system-ui";
    g.textAlign = "center";
    g.textBaseline = "middle";
    for (let k = -3; k <= 4; k++) {
      const angle = (k * Math.PI) / 4;
      g.fillStyle = k === 0 ? ink : "white";
      g.fillText(
        k === 4 ? "±180°" : rollText(45 * k),
        Math.sin(angle) * (R - 5),
        -Math.cos(angle) * (R - 5),
      );
    }
    g.beginPath();
    g.arc(0, 0, R + 23, -Math.PI / 2, a - Math.PI / 2, a < 0);
    g.strokeStyle = ink;
    g.lineWidth = 5;
    g.lineCap = "round";
    g.stroke();
    g.rotate(a);
    g.beginPath();
    g.arc(0, -R - 22, highlight ? 11 : 9, 0, 2 * Math.PI);
    g.fillStyle = ink;
    g.fill();
    g.strokeStyle = "white";
    g.lineWidth = 3;
    g.stroke();
    g.restore();
  }
  function paintDisc(g, q, blocked, roll, highlight) {
    const { x, y, r } = discGeometry(),
      { tilt, heading } = discAngles(q);
    const theta = ((heading - 90) * Math.PI) / 180;
    const len = r * Math.min(1, tilt / 90);
    const tint = blocked ? "#ff8c26" : "#087df6";
    g.save();
    g.translate(x, y);
    paintRoll(g, r, roll, highlight);
    function circle(radius) {
      g.beginPath();
      g.arc(0, 0, radius, 0, 2 * Math.PI);
    }
    circle(r);
    g.fillStyle = "rgba(8,29,57,.17)";
    g.fill();
    g.lineWidth = 5;
    g.strokeStyle = "#0c263f66";
    g.stroke();
    g.lineWidth = 2.3;
    g.strokeStyle = "#ffffffed";
    g.stroke();
    g.setLineDash([5, 6]);
    g.lineWidth = 1.6;
    g.strokeStyle = "#ffffffbe";
    for (const rr of [r / 3, (r * 2) / 3]) {
      circle(rr);
      g.stroke();
    }
    g.setLineDash([]);
    for (let j = 0; j < 36; j++) {
      g.beginPath();
      g.moveTo(r - 2, 0);
      g.lineTo(r - (j % 9 ? 7 : 16), 0);
      g.strokeStyle = "white";
      g.lineWidth = j % 9 ? 1.5 : 3;
      g.stroke();
      g.rotate(Math.PI / 18);
    }
    if (r >= 130) {
      g.save();
      g.textAlign = "center";
      g.textBaseline = "middle";
      g.font = "600 17px system-ui";
      g.shadowColor = "#0c1726";
      g.shadowBlur = 5;
      g.fillStyle = "white";
      for (const n of [1, 2, 3]) {
        const rr = (n * r) / 3,
          tx = rr * 0.63,
          ty = -rr * 0.777;
        if (
          Math.hypot(tx - len * Math.cos(theta), ty - len * Math.sin(theta)) <
          36
        )
          continue;
        g.fillText(n * 30 + "°", tx, ty);
      }
      g.restore();
    }
    g.rotate(theta);
    if (len > 2) {
      g.beginPath();
      g.moveTo(0, 0);
      g.lineTo(len, 0);
      g.lineCap = "round";
      g.lineWidth = 8;
      g.strokeStyle = "white";
      g.stroke();
      g.lineWidth = 5;
      g.strokeStyle = tint;
      g.stroke();
    }
    g.translate(len, 0);
    circle(12);
    g.fillStyle = tint;
    g.fill();
    g.lineWidth = 4;
    g.strokeStyle = "white";
    g.stroke();
    g.restore();
    g.save();
    g.beginPath();
    g.arc(x, y, len > 16 ? 8 : 4, 0, Math.PI * 2);
    g.fillStyle = "#162a43";
    g.fill();
    g.lineWidth = 3;
    g.strokeStyle = "white";
    g.stroke();
    g.restore();
  }
  return {
    discGeometry,
    discTarget,
    discAngles,
    rollText,
    ringZone,
    ringAngle,
    paintDisc,
  };
}
