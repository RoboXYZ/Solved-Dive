// SPDX-License-Identifier: GPL-3.0-only
import { createDial } from "./dial.mjs";
import { rgbReceiver } from "./rgb-stream.mjs";
import { icons } from "./icons.mjs";
import { C, S, clamp, projection, overhead, sideHeight, triangulate } from "./projection.mjs";
import { dist, sample, atIndex, strokesFor } from "./trajectory.mjs";
import { plus, sub, scale, dot, cross, transpose, mv, mmul, spin, inverse } from "./kinematics.mjs";
import { makeRenderer } from "./renderer.mjs";
const $ = (id) => document.getElementById(id),
  canv = [$("xy"), $("xz")],
  imgs = [new Image(), new Image()];
let target = null,
  drawFrame = 0,
  state,
  mode = 0,
  strokes = [],
  active = null,
  path = [],
  sending = false,
  cur = [360, 270],
  loading = false;
let hover = null;
const rgb = document.body.hasAttribute("data-rgb");
if (rgb) {
  document.querySelector("dialog h3:last-of-type").textContent = "RGB 操作";
  document.querySelector("dialog p:last-of-type").textContent =
    "在俯视图选定水平位置，侧视图确定高度。移动前确认路径与周围物体留有间隙。";
  $("ghost").title = "机器人模型的目标姿态，仅作对位参考，不判断遮挡或碰撞";
  document.querySelector(".crumb").textContent =
    (document.body.dataset.title ? "LIBERO Goal" : "LIBERO Spatial") +
    "   /   RGB 相机" +
    (document.body.dataset.speed === "2" ? "　·　仿真 2×" : "");
  document.querySelector("h1").textContent = document.body.dataset.title || "双视角抓取与搬运";
  for (const id of ["demo", "xray"]) $(id).hidden = true;
}
const views = projection(rgb);
const { project, solve, changeZ } = views;
const { drawXY, drawSide } = strokesFor(rgb, views);
let carry = false,
  route = [],
  historyStack = [],
  pendingRoute = null,
  selected = -1,
  previewFrame = 0,
  warning = "",
  recovery = false;
const copy = (a) => a.map((p) => p.slice());
const len = (a) => a.slice(1).reduce((s, p, k) => s + Math.hypot(...p.map((x, i) => x - a[k][i])), 0);
function remember() {
  historyStack.push(copy(route));
  if (historyStack.length > 30) historyStack.shift();
}
function halt() {
  cancelAnimationFrame(previewFrame);
  previewFrame = 0;
  selected = -1;
  $("play").textContent = "预览";
}
function nearest(i, p) {
  let k = -1,
    d = 24;
  for (let j = route.length - 1; j > 0; j--) {
    let v = dist(project(route[j], i), p);
    if (v < d) {
      k = j;
      d = v;
    }
  }
  return k;
}
function startEdit(i, p) {
  if (!state || !online || state.busy || sending) return;
  halt();
  warning = "";
  let origin = project(state.pos, i),
    k = nearest(i, p);
  if (dist(p, origin) < 20) k = -1;
  if (!route.length && i === 1) k = -1;
  active = { i, k, base: copy(route), first: p, pts: [origin, p], moved: false };
}
function updateEdit(p) {
  const { i, k, base, first, pts } = active;
  if (dist(p, first) > 4) active.moved = true;
  if (dist(pts.at(-1), p) > 1) pts.push(p);
  if (carry && i === 1 && base.length && (!active.moved || k === base.length - 1)) {
    route = copy(base);
    const q = route.at(-1);
    route[route.length - 1] = changeZ(q, p[1]);
    selected = route.length - 1;
  } else if (k > 0) {
    let center = project(base[k], i),
      dx = p[0] - first[0],
      dy = p[1] - first[1];
    let radius = Math.max(3, Math.round(base.length * 0.17));
    route = base.map((q, j) => {
      if (!j || Math.abs(j - k) >= radius) return q.slice();
      let w = (1 + Math.cos((Math.PI * (j - k)) / radius)) / 2;
      if (i === 1) return [q[0], q[1], clamp(q[2] - (w * dy) / (1080 * C), 0.875, 1.32)];
      return [clamp(q[0] + (w * dy) / 1080, -0.28, 0.22), clamp(q[1] + (w * dx) / 1080, -0.2, 0.4), q[2]];
    });
    selected = k;
  } else if (i === 0) {
    route = drawXY(pts, base, state.pos);
  } else if (!base.length) {
    route = [state.pos.slice(), changeZ(state.pos, p[1])];
  } else if (!active.moved) {
    let q = base.at(-1);
    route = [...base, changeZ(q, p[1])];
    if (route.length > 120) route = route.filter((_, j) => j % 2 === 0 || j === route.length - 1);
  } else route = drawSide(pts, base, state.pos);
}
function endEdit(p) {
  if (!active) return;
  updateEdit(p);
  if (active.k > 0 && !active.moved && !(carry && active.i === 1)) {
    selected = active.k;
    active = null;
    render();
    return;
  }
  const next = route;
  route = active.base;
  remember();
  route = next;
  active = null;
  selected = -1;
  render();
}
function editCancel() {
  if (active?.aim) {
    if (active.ring) $("roll").value = active.before;
    aimDone = active.done;
    hover = null;
  }
  if (active && active.base) route = active.base;
  active = null;
  halt();
  render();
}
function preset(kind) {
  if (!route.length || active) return;
  halt();
  remember();
  warning = "";
  const z = state.pos[2],
    end = route.at(-1)[2];
  if (kind === "flat") route = route.map(([x, y]) => [x, y, z]);
  if (kind === "lift") {
    const release = state.grip === 1 && Math.abs(z - end) < 0.001 ? Math.min(z + 0.035, 1.27) : end;
    const high = Math.max(z, release, Math.min(1.27, Math.max(z, release) + 0.09));
    const mid = route.map(([x, y]) => [x, y, high]);
    route = [
      state.pos.slice(),
      ...mid.filter((p, j) => !j || dist(p, mid[j - 1]) > 0.0002),
      [...mid.at(-1).slice(0, 2), release],
    ];
  }
  render();
}
$("flat").onclick = () => preset("flat");
$("lift").onclick = () => preset("lift");
$("play").onclick = () => {
  if (previewFrame) {
    halt();
    render();
    return;
  }
  const start = performance.now(),
    ms = clamp(len(route) * 3600, 1250, 4200);
  $("play").textContent = "暂停";
  function frame(t) {
    let f = (t - start) / ms;
    selected = Math.round((route.length - 1) * clamp(f, 0, 1));
    render();
    if (f < 1) previewFrame = requestAnimationFrame(frame);
    else {
      halt();
      render();
    }
  }
  previewFrame = requestAnimationFrame(frame);
};
function editStatus(busy) {
  if (!mode) {
    pointStatus(busy);
    return;
  }
  $("editbar").hidden = false;
  $("flat").hidden = $("lift").hidden = false;
  $("auto").parentNode.hidden = true;
  $("undo").disabled = busy || !historyStack.length;
  $("clear").disabled = busy || !route.length;
  for (let id of ["flat", "lift", "play"]) $(id).disabled = busy || route.length < 2;
  $("topview").classList.toggle("current", !route.length || active?.i === 0);
  $("sideview").classList.toggle("current", active?.i === 1);
  $("step").textContent = busy ? "…" : warning ? "!" : route.length ? "✓" : 1;
  let tooLong = len(route) > 2;
  $("go").disabled = busy || !route.length || tooLong || !!active || !online;
  if (busy) return;
  if (carry && route.length && !tooLong && !warning) {
    $("hint").textContent = "在右图点选放置高度，确认后搬运";
    $("info").textContent = "蓝线为预览，可拖高中间节点。到达后双击白圈松开。";
    return;
  }
  $("hint").textContent = tooLong
    ? "路径超过 2 米，请缩短或分段"
    : warning || (route.length ? "拖动蓝线微调，或预览后执行" : "在左图画一条线，即可等高移动");
  $("info").textContent = route.length
    ? "拖蓝线微调。点右图空白处可在终点升降。"
    : "也可以从白圈出发画第二笔，或选「抬起搬运」自动加上升降段。";
  $("count").textContent = route.length
    ? Math.round(len(route) * 1000) + " mm · " + route.length + " 点"
    : "";
  if (!warning && !tooLong && selected >= 0 && route[selected])
    $("hint").textContent =
      "路径 " +
      Math.round((selected / (route.length - 1)) * 100) +
      "%　Z " +
      Math.round(route[selected][2] * 1000) +
      " mm";
}

function rayProject(p, i) {
  if (i !== 2) return project(p, i);
  const [x, y, z] = sub(p, [-0.24, 0.04, 1.23]),
    s = 540 / 1.12 / (rgb ? 1 - (0.6 * Math.sqrt(0.75) * x + 0.8 * Math.sqrt(0.75) * y + 0.5 * z) / 2 : 1);
  return [360 + s * (-0.8 * x + 0.6 * y), 270 + s * (0.3 * x + 0.4 * y - Math.sqrt(0.75) * z)];
}
function drawRay(g, i, o, basis, reach, color, dashed = false) {
  const dir = basis.map((row) => row[2]);
  const a = rayProject(o, i),
    b = rayProject(plus(o, scale(dir, reach)), i);
  const dx = b[0] - a[0],
    dy = b[1] - a[1],
    length = Math.hypot(dx, dy);
  g.save();
  g.lineCap = "round";
  g.lineJoin = "round";
  if (length < 5) {
    g.beginPath();
    g.arc(a[0], a[1], 16, 0, 2 * Math.PI);
  } else {
    g.translate(...a);
    g.rotate(Math.atan2(dy, dx));
    g.beginPath();
    g.moveTo(0, 0);
    g.lineTo(length, 0);
    if (dashed) g.setLineDash([9, 9]);
  }
  g.strokeStyle = dashed ? "#161e2b99" : "#ffffffdf";
  g.lineWidth = dashed ? 6 : 8;
  g.stroke();
  g.strokeStyle = color;
  g.lineWidth = dashed ? 3 : 4.5;
  g.stroke();
  if (length >= 13) {
    g.setLineDash([]);
    g.beginPath();
    g.moveTo(length - 12, -7);
    g.lineTo(length, 0);
    g.lineTo(length - 12, 7);
    g.strokeStyle = "#ffffffea";
    g.lineWidth = 7;
    g.stroke();
    g.strokeStyle = color;
    g.lineWidth = 4;
    g.stroke();
  }
  g.restore();
}
function aimRays(g, i, a, blocked = false) {
  const live = state.basis,
    origin = state.pos;
  const preview = a?.basis && !state.busy && !aimSent && (!aimDone || turnAmount);
  const reach = a?.point ? Math.max(0.23, Math.hypot(...sub(a.point, a.origin)) + 0.085) : 0.28;
  drawRay(g, i, origin, live, reach, preview ? "#fff" : "#007aff", !!preview);
  if (preview) drawRay(g, i, a.origin || origin, a.basis, reach, blocked ? "#f08515" : "#007aff");
}
function wideRays(preview) {
  const c = $("wideRay");
  c.hidden = !preview;
  if (!preview) return;
  const g = c.getContext("2d");
  g.clearRect(0, 0, 720, 540);
  aimRays(g, 2, preview.a, preview.blocked);
  if (!disc && preview.a?.point) {
    const p = rayProject(preview.a.point, 2);
    g.beginPath();
    g.arc(...p, 11, 0, 2 * Math.PI);
    g.fillStyle = preview.blocked ? "#f08515" : "#007aff";
    g.fill();
    g.strokeStyle = "#fff";
    g.lineWidth = 4;
    g.stroke();
  }
}

const aimIndex = 2;
let aimDone = false;
// In direction mode only B is editable. A is sampled once on entry.
let sight = [null, null],
  draftB = null,
  aimNote = "",
  pairHistory = [];
const pairReady = () => !!sight[0] && !!sight[1] && !draftB;
function pick3D(i, p, reference) {
  if (rgb && !i) return overhead(p, reference[2]);
  return i ? changeZ(reference, p[1]) : [...solve(p, 270).slice(0, 2), reference[2]];
}
function rememberPair() {
  aimDone = false;
  pairHistory.push({ point: sight[1], draftB, roll: $("roll").value });
  if (pairHistory.length > 32) pairHistory.shift();
}
function pairHit(i, p) {
  const pt = draftB || sight[1];
  return pt && dist(project(pt, i), p) < 22 ? 1 : -1;
}
let disc = true;
function chooseAim(single) {
  if (active || state?.busy || sending || single === disc) return;
  disc = single;
  resetAim(sight[0]);
  render();
}
$("discMode").onclick = () => chooseAim(true);
$("pairMode").onclick = () => chooseAim(false);
const { discGeometry, discTarget, discAngles, rollText, ringZone, ringAngle, paintDisc } = createDial(
  project,
  () => sight[0],
  () => state.basis,
);
function rollTarget() {
  return (
    sight[1] ||
    plus(
      sight[0],
      scale(
        state.basis.map((row) => row[2]),
        0.14,
      ),
    )
  );
}
function ringMove(p) {
  const angle = ringAngle(p);
  if (angle !== null && active.last !== null) {
    const d = angle - active.last;
    active.degrees = clamp(
      active.degrees + (Math.atan2(Math.sin(d), Math.cos(d)) * 180) / Math.PI,
      -180,
      180,
    );
    $("roll").value = active.degrees;
  }
  active.last = angle;
}
// A double tap must consist of two completed, stationary gestures on the
// same dial and pose. Never infer execution from a browser dblclick after a drag.
let lastDialTap = null;
function endDialTap(e, p) {
  const d = active.dialTap,
    prev = lastDialTap;
  lastDialTap = null;
  if (
    !d ||
    d.moved ||
    !online ||
    sending ||
    state.busy ||
    state.version !== d.v ||
    Math.hypot(e.clientX - d.x, e.clientY - d.y) > 5 ||
    ringZone(p) !== d.zone
  )
    return false;
  const now = performance.now();
  if (
    !prev ||
    now - prev.t > 360 ||
    prev.v !== d.v ||
    prev.zone !== d.zone ||
    prev.type !== d.type ||
    Math.hypot(e.clientX - prev.x, e.clientY - prev.y) > 9
  ) {
    lastDialTap = { ...d, t: now };
    return false;
  }
  // The first tap already committed the preview to history.
  if (active.ring) {
    $("roll").value = active.before;
    active = null;
    hover = null;
    rememberPair();
    $("roll").value = 0;
    sight[1] = rollTarget();
    render();
    return true;
  }
  const { x, y } = discGeometry();
  active = null;
  hover = null;
  sight[1] = discTarget(dist(p, [x, y]) <= 9 ? [x, y] : p);
  render();
  if (!$("go").disabled) $("go").click();
  return true;
}
function pairDraft(i, p) {
  if (disc) return [sight[0], active?.ring ? rollTarget() : discTarget(p)];
  const ref = draftB || sight[1] || sight[0];
  // Preserve the grab offset so the handle does not jump on pointer down.
  if (active?.grab) p = p.map((v, k) => v - active.grab[k]);
  if (!i) return [sight[0], pick3D(0, p, ref)];
  // B is a direction reference. The travel limits for the gripper do not apply.
  const z = rgb ? sideHeight(ref[0], p[1]) : ref[2] + (project(ref, 1)[1] - clamp(p[1], 0, 540)) / (1080 * C);
  return [sight[0], [ref[0], ref[1], z]];
}
function pairEnd(p) {
  if (!active?.aim) return;
  const { i } = active;
  if (active.ring) {
    ringMove(p);
    const start = active.before,
      done = active.done,
      angle = $("roll").value;
    active = null;
    hover = null;
    if (start === angle) {
      aimDone = done;
      render();
      return;
    }
    $("roll").value = start;
    rememberPair();
    $("roll").value = angle;
    sight[1] = rollTarget();
    render();
    return;
  }
  if (active.grab && dist(active.start, p) < 3) active.grab = null;
  const pt = pairDraft(i, p)[1];
  active = null;
  hover = null;
  rememberPair();
  if (disc || i || sight[1]) {
    sight[1] = pt;
    draftB = null;
  } else draftB = pt;
  render();
}
function nudgeB(i, d, mm) {
  if (disc) {
    if (i || active || sending || state.busy) return;
    const { x, y, r } = discGeometry(),
      { heading, tilt } = discAngles(sight);
    const theta = ((heading - 90) * Math.PI) / 180,
      n = Math.min(1, tilt / 90) * r;
    rememberPair();
    sight[1] = discTarget([
      x + n * Math.cos(theta) + (d[0] * mm * r) / 90,
      y + n * Math.sin(theta) + (d[1] * mm * r) / 90,
    ]);
    hover = null;
    aimNote = "";
    render();
    return;
  }
  if (active || sending || state.busy || (!draftB && !sight[1]) || (i && !d[1])) return;
  const pt = draftB || sight[1];
  const [x, y] = project(pt, i);
  const next = pairDraft(i, [
    clamp(x + d[0] * 1.08 * mm, 36, 684),
    clamp(y + d[1] * 1.08 * mm * (i ? C : 1), 0, 540),
  ])[1];
  rememberPair();
  if (draftB && !i) draftB = next;
  else {
    sight[1] = next;
    draftB = null;
  }
  hover = null;
  aimNote = "";
  render();
}
function pairLevel() {
  if (!draftB) return;
  rememberPair();
  sight[1] = draftB;
  draftB = null;
  hover = null;
  render();
}
function previewAim(q) {
  if (!q[0] || !q[1]) return null;
  const [origin, point] = q,
    d = sub(point, origin),
    n = Math.hypot(...d);
  if (n < 0.001) return { error: "A 和 B 太近，请拉开至少 1 mm" };
  const a = state.basis.map((row) => row[aimIndex]),
    b = scale(d, 1 / n);
  let axis = cross(a, b),
    l = Math.hypot(...axis);
  const angle = Math.atan2(l, dot(a, b));
  axis = l < 1e-10 ? state.basis.map((row) => row[(aimIndex + 1) % 3]) : scale(axis, 1 / l);
  const roll = Number($("roll").value);
  const basis = mmul(spin(b, (roll * Math.PI) / 180), mmul(spin(axis, angle), state.basis));
  return { origin, point, basis, angle: (angle * 180) / Math.PI, roll };
}
function resetAim(anchor = state?.pos) {
  aimDone = false;
  sight = [anchor?.slice() || null, null];
  draftB = null;
  pairHistory = [];
  aimNote = "";
  $("roll").value = 0;
  active = null;
  hover = null;
}
function undoPair() {
  const last = pairHistory.pop();
  if (!last) return;
  aimDone = false;
  sight[1] = last.point;
  draftB = last.draftB;
  aimNote = "";
  $("roll").value = last.roll;
  active = null;
  hover = null;
  render();
}
$("roll").oninput = () => {
  if (disc && !sight[1]) sight[1] = rollTarget();
  aimDone = false;
  aimNote = "";
  render();
};
$("aimTab").onclick = () => {
  if (mode === 2 || !state || state.busy || sending) return;
  halt();
  setTurn(0, false);
  resetAim(state.pos);
  axisFrame = "tool";
  drawAxes = true;
  mode = 2;
  render();
};
let checkedKey = "",
  checkedIK = null;
function checkPivot(a) {
  if (!a?.basis || !model || !state.q || state.busy) return null;
  const key = JSON.stringify([state.version, a.origin, a.basis, a.roll]);
  if (key !== checkedKey) {
    checkedKey = key;
    // Follow the signed twist through intermediate poses, including at ±180°.
    const segments = Math.abs(a.roll) > 90 ? 4 : 1;
    let seed = state.q;
    for (let j = 1; j <= segments; j++) {
      const B =
        j === segments
          ? a.basis
          : mmul(
              spin(
                a.basis.map((row) => row[2]),
                ((j / segments - 1) * a.roll * Math.PI) / 180,
              ),
              a.basis,
            );
      checkedIK = ik(a.origin, B, seed);
      checkedIK.miss = Math.hypot(...sub(checkedIK.p, a.origin));
      checkedIK.blocked = checkedIK.miss > 0.003 || checkedIK.error > 0.008;
      if (checkedIK.blocked) break;
      seed = checkedIK.joints;
    }
  }
  return checkedIK;
}
function aimPanel(busy, mm) {
  const partial = draftB,
    ready = pairReady();
  let q = [sight[0], draftB || sight[1]];
  if (active?.aim) q = pairDraft(active.i, active.p);
  else if (partial && hover?.i === 1) q = pairDraft(1, hover.p);
  const choosingHeight = !!partial && (active?.i === 1 || hover?.i === 1);
  const a = ready || choosingHeight || (disc && active?.aim) ? previewAim(q) : null;
  const fit = !aimDone && !turnAmount && !busy ? checkPivot(a) : null;
  const blocked = !!fit?.blocked;
  $("editbar").hidden = true;
  $("topview").classList.toggle("current", disc || (!ready && !partial));
  $("sideview").classList.toggle("current", !!partial);
  const drift = Math.hypot(...sub(state.pos, sight[0]));
  $("go").disabled =
    busy || !online || !!active || !ready || !a?.basis || blocked || aimDone || drift > 0.003;
  $("undo").disabled = busy || !pairHistory.length;
  $("clear").disabled = busy || (!draftB && !sight[1]);
  $("level").hidden = !partial;
  $("level").textContent = "与 A 等高";
  $("swapAB").hidden = true;
  $("swapAB").disabled = busy;
  $("roll").disabled = busy || !!active || (!disc && (!ready || !a?.basis));
  $("axisDetail").textContent = "指尖方向 · 夹爪 +Z";
  $("twist").textContent = rollText(Number($("roll").value));
  $("count").textContent = a?.basis
    ? "A → B　" + Math.round(Math.hypot(...sub(q[0], q[1])) * 1000) + " mm · " + a.angle.toFixed(1) + "°"
    : "";
  $("goal").hidden = false;
  $("goal").textContent =
    "A  " + mm(q[0]) + " mm\nB  " + (!q[1] ? "待选" : !a ? mm(q[1].slice(0, 2)) + " / —" : mm(q[1]) + " mm");
  $("aimAngles").textContent = "当前世界角度 · 沿夹爪轴微调";
  if (busy && aimSent) $("info").textContent = "保持 A，正在转向 B";
  if (!busy) {
    $("step").textContent = blocked || a?.error ? "!" : ready ? "✓" : partial ? "2" : "1";
    $("hint").textContent = ready
      ? a?.error ||
        (aimDone
          ? "位置误差 " +
            (1000 * Math.hypot(...sub(state.pos, q[0]))).toFixed(1) +
            " mm · 方向误差 " +
            a.angle.toFixed(2) +
            "°"
          : "保持 A，指尖对准 B")
      : partial
        ? "右图上下移动，点击确定高度"
        : "左图选择 B 的水平位置";
    $("info").classList.toggle("error", !!(ready && a?.error) || (!!aimNote && state.note !== "OK"));
    $("info").textContent =
      aimNote ||
      (partial
        ? "蓝色虚线标出 B 的位置，右图只取鼠标高度。"
        : ready
          ? "左图改水平位置，右图改高度。点击或拖动即可调整 B。"
          : "A 已固定在当前夹爪中心。要移动夹爪，请切回「点选」。");
    if (disc) {
      const { tilt, heading } = discAngles(q);
      const angles =
        "倾角 " + tilt.toFixed(1) + "°   ·   方位 " + (tilt < 0.05 ? "—" : (Math.round(heading) % 360) + "°");
      $("step").textContent = blocked ? "!" : "↗";
      $("count").textContent = angles;
      $("goal").textContent = "A  " + mm(q[0]) + " mm";
      if (!aimDone) $("hint").textContent = q[1] ? angles : "内圆双击转向，外环拖动自转";
      $("info").textContent = aimNote || "内圆单击预览，双击转向，双击圆心朝下。外环拖动自转，双击归零。";
      if (q[1] && !aimDone) $("count").textContent = "自转 " + rollText(Number($("roll").value));
      if (active?.ring) $("hint").textContent = "自转 " + rollText(Number($("roll").value)) + " · 指向已锁定";
    }
    if (blocked) {
      $("hint").textContent = "未找到能固定 A 的姿态";
      $("info").textContent = disc ? "请减小自转角度或调整内圆指向。" : "移动 B 调整方向，射线变蓝后可确认。";
      $("info").classList.add("error");
    }
    if (drift > 0.003) {
      $("hint").textContent = "夹爪已偏离 A";
      $("info").textContent = "请切回「点选」定位，再进入「指向」。";
    }
  }
  if (turnAmount && !busy) {
    $("go").disabled = true;
    $("hint").textContent = "手腕微调 · R" + turnAxis + " " + (turnAmount > 0 ? "+" : "") + turnAmount + "°";
    $("info").textContent = "点右栏同一行的「旋转」执行，或点刻度 0° 返回指向。";
    return { q, a: { basis: dialBasis() } };
  }
  return { q, a, fit, blocked };
}
function paintAim(g, i, preview, line, ring) {
  const { q, a } = preview,
    o = project(state.pos, i);
  const color = a?.error || preview.blocked ? "#ff831e" : "#007aff";
  if (disc && !i && !turnAmount) {
    paintDisc(
      g,
      q,
      preview.blocked,
      Number($("roll").value),
      active?.ring || (!active && hover?.i === 0 && ringZone(hover.p) === "ring"),
    );
    return;
  }
  aimRays(g, i, a, preview.blocked);
  if (disc) {
    ring(o, "white");
    return;
  }
  if (i && q[1] && (draftB || active?.aim || hover?.i === 1)) {
    const [x, y] = project(q[1], 1);
    g.save();
    g.setLineDash([7, 7]);
    line(
      [
        [x, 0],
        [x, 540],
      ],
      "#ffffffbb",
      5,
    );
    line(
      [
        [x, 0],
        [x, 540],
      ],
      "#007aff",
      2.5,
    );
    if (hover?.i === 1) {
      const h = active?.grab ? y : hover.p[1];
      line(
        [
          [x, h],
          [hover.p[0], h],
        ],
        "#ffffffdf",
        2,
      );
      g.setLineDash([]);
      line(
        [
          [x - 16, h],
          [x + 16, h],
        ],
        "#ffffff",
        5,
      );
      line(
        [
          [x - 16, h],
          [x + 16, h],
        ],
        "#007aff",
        2,
      );
    }
    g.restore();
  }
  const destination = !aimDone && !turnAmount && !state.busy && !aimSent && q[0];
  armAxes(g, i, destination || turnAmount ? a?.basis || state.basis : state.basis, destination || state.pos);
  ring(o, "white");
  q.forEach((pt, k) => {
    if (!pt || (i && k === 1 && !a)) return;
    let [x, y] = project(pt, i);
    if (k) {
      g.beginPath();
      g.arc(x, y, 15, 0, 2 * Math.PI);
      g.fillStyle = color + "45";
      g.fill();
    }
    ring([x, y], k ? color : "#fff");
    let tx = clamp(x + (k ? 23 : -23), 17, 703),
      ty = clamp(y - 23, 17, 523);
    g.fillStyle = "#121822e8";
    g.beginPath();
    g.arc(tx, ty, 15, 0, Math.PI * 2);
    g.fill();
    g.textAlign = "center";
    g.textBaseline = "middle";
    g.fillStyle = "white";
    g.font = "bold 18px system-ui";
    g.fillText("AB"[k], tx, ty);
    if (i && k === 1) {
      const bx = clamp(x > 540 ? x - 153 : x + 17, 5, 575),
        by = clamp(y > 481 ? y - 65 : y + 18, 4, 500);
      g.fillStyle = "#121822dc";
      g.beginPath();
      g.roundRect(bx, by, 135, 33, 9);
      g.fill();
      g.fillStyle = "white";
      g.font = "500 17px system-ui";
      g.fillText("Z  " + Math.round(pt[2] * 1000) + " mm", bx + 67, by + 17);
    }
  });
}

let pointHistory = [];
function savePoint() {
  pointHistory.push({ line: copy(route), picks: strokes.map(copy) });
  if (pointHistory.length > 30) pointHistory.shift();
}
function straight(p) {
  return Array.from({ length: 33 }, (_, j) => atIndex([state.pos, p], j / 32));
}
function fitHeight(base, z) {
  const delta = z - base.at(-1)[2];
  return base.map(([x, y, h], j) => [x, y, clamp(h + (delta * j) / (base.length - 1), 0.875, 1.32)]);
}
function pickLine(i, p, base) {
  if (!i) return straight(pick3D(0, p, state.pos));
  const q = base.at(-1) || state.pos;
  if (rgb && base.length && strokes.length === 1) return straight(triangulate(project(q, 0), p[1]));
  const end = pick3D(1, p, q);
  return base.length ? fitHeight(base, end[2]) : straight(end);
}
function pointHit(i, p) {
  if (!route.length) return -1;
  let end = route.length - 1;
  if (strokes.length === 2 && dist(p, project(route[end], i)) < 16) return end;
  if (dist(project(route[0], i), project(route[end], i)) < 24 && len(route) < 0.02) return -1;
  let k = -1,
    d = 18;
  for (let j = 1; j < 4; j++) {
    let idx = Math.round((end * j) / 4),
      r = dist(project(route[idx], i), p);
    if (r < d) {
      d = r;
      k = idx;
    }
  }
  if (k > 0) return k;
  let n = nearest(i, p);
  return n > 0 && n < end && dist(project(route[n], i), p) < 13 ? n : -1;
}
function pointStart(i, p) {
  halt();
  warning = "";
  let k = pointHit(i, p);
  active = { point: true, i, k, base: copy(route), first: p, pts: [p], moved: false };
  if (k > 0) selected = k;
  else route = pickLine(i, p, active.base);
}
function pointDrag(p) {
  let { i, k, base, first } = active;
  if (k < 0) {
    active.pts[0] = p;
    route = pickLine(i, p, base);
    return;
  }
  if (dist(first, p) < 3 && !active.moved) return;
  active.moved = true;
  let last = base.length - 1,
    dx = p[0] - first[0],
    dy = p[1] - first[1];
  route = base.map(([x, y, z], j) => {
    if (!j || (j === last && k !== last)) return [x, y, z];
    const t = k === last ? j / last : j <= k ? j / k : (last - j) / (last - k);
    const w = k === last ? t : t * t * (3 - 2 * t);
    return i
      ? [x, y, clamp(z - (w * dy) / (1080 * C), 0.875, 1.32)]
      : [clamp(x + (w * dy) / 1080, -0.28, 0.22), clamp(y + (w * dx) / 1080, -0.2, 0.4), z];
  });
}
function pointEnd(p) {
  if (!active?.point) return;
  pointDrag(p);
  let { base, i, k, moved } = active;
  let next = route;
  route = base;
  active = null;
  hover = null;
  if (k > 0 && !moved && !(i && strokes.length === 1)) {
    render();
    return;
  }
  savePoint();
  if (i && k > 0 && !moved) next = pickLine(i, p, base);
  route = next;
  let complete = k < 0 ? i === 1 : strokes.length === 2 || (i === 1 && !moved);
  const goal = route.at(-1);
  strokes = [[project(goal, 0)]];
  if (complete) strokes.push([project(goal, 1)]);
  selected = -1;
  render();
  if (complete && !moved && $("auto").checked && !state.busy && !sending) send("move");
}
function pointStatus(busy) {
  let ready = strokes.length === 2,
    show = !!route.length && !busy;
  $("editbar").hidden = !show;
  $("flat").hidden = $("lift").hidden = true;
  $("play").disabled = !show || !!active;
  $("undo").disabled = !pointHistory.length || !!active;
  $("go").disabled = busy || !online || !ready || !!active || len(route) > 2;
  if (!show) {
    if (rgb && !busy && state.grip === 1 && !active)
      $("info").textContent = "从左图白圈拖到落点，预览抬起搬运。双击白圈可松开。";
    return;
  }
  $("hint").textContent = ready ? "拖动蓝线调整路径，或直接执行" : "右图选择终点高度，或保持高度";
  $("info").textContent = "左图拖动可绕开物体，右图上下拖动可调整高度。";
  $("count").textContent = Math.round(len(route) * 1000) + " mm  ·  " + state.steps + " 步";
  if (warning) $("info").textContent = warning;
  if (selected >= 0 && route[selected])
    $("hint").textContent =
      "路径 " +
      Math.round((selected / (route.length - 1)) * 100) +
      "%　Z " +
      Math.round(route[selected][2] * 1000) +
      " mm";
}

function plan() {
  return mode === 2 ? [] : route;
}
let axisFrame = "world",
  drawAxes = true;
const axisColors = ["#ec3934", "#00a656", "#007aff"];
const cameraWidths = [0, 0],
  resizeViews = new ResizeObserver((entries) => {
    for (let e of entries) cameraWidths[canv.indexOf(e.target)] = e.contentRect.width;
  });
canv.forEach((el) => resizeViews.observe(el));
function armAxes(g, i, preview, center = state.pos) {
  if (!drawAxes || !state.basis) return;
  let m = preview || state.basis,
    [cx, cy] = project(center, i);
  g.save();
  g.lineCap = "round";
  g.lineJoin = "round";
  const dir = axisColors.map((color, k) => {
    const [x, y, z] =
      preview || axisFrame === "tool" ? m.map((row) => row[k]) : [+(k === 0), +(k === 1), +(k === 2)];
    const u = y,
      v = i ? S * x - C * z : x;
    return { u, v, d: i ? C * x + S * z : z, color, k };
  });
  let size = clamp(720 / (cameraWidths[i] || 480), 1, 2);
  const labels = [];
  for (let { u, v, d, color, k } of dir.sort((a, b) => a.d - b.d)) {
    const r = Math.hypot(u, v),
      a = Math.atan2(v, u);
    let x = cx + u * 51 * size,
      y = cy + v * 51 * size;
    let label = "XYZ"[k];
    if (r < 0.12) {
      label += d > 0 ? "⊙" : "⊗";
      x = cx - 24 * size;
      y = cy - 22 * size;
    } else {
      g.save();
      g.translate(cx, cy);
      g.rotate(a);
      const h = Math.max(13 * size, 51 * size * r);
      g.beginPath();
      g.moveTo(10, 0);
      g.lineTo(h, 0);
      g.lineTo(h - 6 * size, -4 * size);
      g.moveTo(h, 0);
      g.lineTo(h - 6 * size, 4 * size);
      g.strokeStyle = "rgba(255,255,255,.9)";
      g.lineWidth = 4.6 * size;
      g.stroke();
      g.strokeStyle = color;
      g.lineWidth = 2.6 * size;
      g.stroke();
      g.restore();
      x = cx + Math.cos(a) * (h + 11 * size);
      y = cy + Math.sin(a) * (h + 11 * size);
    }
    const tx = x,
      ty = y;
    for (const offset of [0, 18, -18, 34, -34]) {
      x = clamp(tx - Math.sin(a) * offset * size, 17 * size, 720 - 17 * size);
      y = clamp(ty + Math.cos(a) * offset * size, 11 * size, 540 - 11 * size);
      if (labels.every((t) => dist(t, [x, y]) > 19 * size)) break;
    }
    labels.push([x, y, label, color]);
  }
  for (const [x, y, label, color] of labels) {
    g.font = "bold " + 14 * size + "px system-ui";
    g.textBaseline = "middle";
    g.textAlign = "center";
    g.lineWidth = 3 * size;
    g.strokeStyle = "white";
    g.fillStyle = color;
    g.strokeText(label, x, y);
    g.fillText(label, x, y);
  }
  g.restore();
}

const turnAxes = [...document.querySelectorAll(".turnLine")];
const wristLimit = 90,
  wristScale = Math.log1p(wristLimit * 2);
const wristPosition = (d) => (Math.sign(d) * Math.log1p(Math.abs(d) * 2)) / wristScale;
let turnAmount = 0,
  turnAxis = "x";
function setTurn(v, draw = true) {
  $("deg" + turnAxis).value = v;
  $("deg" + turnAxis).sync(draw);
}
for (const row of turnAxes) {
  const axis = row.dataset.turn,
    degField = $("deg" + axis),
    degScale = $("scale" + axis),
    apply = $("apply" + axis);
  function signed(d) {
    return (d > 0 ? "+" : "") + Number(d.toFixed(3)) + "°";
  }
  function dialSync(draw = true) {
    const d = degField.valueAsNumber,
      valid = Number.isFinite(d) && Math.abs(d) <= wristLimit && (!d || Math.abs(d) >= 0.1);
    degField.setCustomValidity(valid ? "" : "请输入 ±0.1° 到 ±90°，或 0° 归零");
    if (turnAxis !== axis) {
      const old = turnAxis;
      $("deg" + old).value = 0;
      $("scale" + old).value = 0;
      $("scale" + old).style.setProperty("--lo", "50%");
      $("scale" + old).style.setProperty("--hi", "50%");
      $("scale" + old).setAttribute("aria-valuetext", "0°");
      $("apply" + old).disabled = true;
    }
    turnAxis = axis;
    turnAmount = valid ? d : 0;
    const t = wristPosition(turnAmount);
    degScale.value = t;
    const x = "calc(50% + " + t * 50 + "% - " + t * 9.5 + "px)";
    degScale.style.setProperty("--lo", t < 0 ? x : "50%");
    degScale.style.setProperty("--hi", t > 0 ? x : "50%");
    degScale.setAttribute("aria-valuetext", signed(turnAmount));
    apply.disabled = !turnAmount || !state || state.busy || sending || !online;
    if (draw && !drawFrame)
      drawFrame = requestAnimationFrame(() => {
        drawFrame = 0;
        render();
      });
  }
  function setTurn(v, draw = true) {
    degField.value = Number(v.toFixed(3));
    dialSync(draw);
  }
  function adjustTurn(t) {
    t = clamp(t, -1, 1);
    let v = Math.expm1(Math.abs(t) * wristScale) / 2;
    setTurn(Math.sign(t) * (v < 0.05 ? 0 : Math.max(0.1, v)));
  }
  degScale.oninput = () => adjustTurn(degScale.valueAsNumber);
  degScale.onkeydown = (e) => {
    const dir = { ArrowLeft: -1, ArrowDown: -1, ArrowRight: 1, ArrowUp: 1 }[e.key];
    if (dir) {
      e.preventDefault();
      const t = degScale.valueAsNumber;
      if (dir * t < 0 && Math.abs(turnAmount) <= 0.1) setTurn(0);
      else adjustTurn(t + dir * (e.shiftKey ? 0.1 : 0.035));
    }
    if (e.key === "Escape") setTurn(0);
  };
  degField.oninput = () => dialSync();
  degField.onkeydown = (e) => {
    if (e.key === "Enter") {
      e.preventDefault();
      if (degField.reportValidity()) degField.blur();
    }
    if (e.key === "Escape") {
      setTurn(0);
      degField.blur();
    }
  };

  degField.sync = dialSync;
  for (const tick of row.querySelectorAll("[data-deg]")) {
    const degrees = Number(tick.dataset.deg);
    tick.style.left = 50 + 50 * wristPosition(degrees) + "%";
    tick.onclick = () => setTurn(degrees);
  }
  apply.onclick = () => {
    if (turnAxis !== axis || !turnAmount || !degField.reportValidity() || !online || sending || state.busy)
      return;
    const spec = { axis, frame: mode === 2 ? "tool" : axisFrame, deg: turnAmount };
    setTurn(0, false);
    aimNote = "";
    aimDone = false;
    send("rotate", spec);
  };
}
function dialBasis() {
  if (!turnAmount || state.busy || sending) return null;
  const D = spin(
    [+("x" === turnAxis), +("y" === turnAxis), +("z" === turnAxis)],
    (turnAmount * Math.PI) / 180,
  );
  return mode !== 2 && axisFrame === "world" ? mmul(D, state.basis) : mmul(state.basis, D);
}

function angles(busy) {
  let m = state.basis;
  if (m) {
    let h = Math.hypot(m[0][0], m[1][0]);
    let e = [
      h > 1e-6 ? Math.atan2(m[2][1], m[2][2]) : Math.atan2(-m[1][2], m[1][1]),
      Math.atan2(-m[2][0], h),
      h > 1e-6 ? Math.atan2(m[1][0], m[0][0]) : 0,
    ];
    e.forEach(
      (v, i) =>
        ($("angle" + "xyz"[i]).textContent = Number(((v * 180) / Math.PI).toFixed(1)).toFixed(1) + "°"),
    );
  }
  for (const row of turnAxes) {
    const axis = row.dataset.turn;
    $("scale" + axis).disabled = $("deg" + axis).disabled = busy;
    $("apply" + axis).disabled = busy || !online || !turnAmount || turnAxis !== axis;
    for (const tick of row.querySelectorAll("[data-deg]")) tick.disabled = busy;
  }
  for (let id of ["world", "tool"]) $(id).setAttribute("aria-pressed", id === axisFrame);
  $("axesBtn").setAttribute("aria-pressed", drawAxes);
}
for (let id of ["world", "tool"])
  $(id).onclick = () => {
    axisFrame = id;
    drawAxes = true;
    render();
  };
$("axesBtn").onclick = () => {
  drawAxes = !drawAxes;
  render();
};

let model = null,
  ghostKey = "",
  layers = [],
  ghostStatus = "";
fetch(rgb ? "/robot-model" : "/model?mesh=panda23v1")
  .then((r) => r.json())
  .then((m) => {
    model = m;
    render();
  })
  .catch(() => {
    $("ghost").disabled = true;
    $("ghost").textContent = "预览不可用";
  });
function ik(p, B, seed = state.q) {
  return inverse(model, p, B, seed, mode === 2 ? Number($("roll").value) : 0);
}
let sceneZ = [],
  depthVersion = -1,
  xray = false;
function surface(i) {
  return !xray && (depthVersion === state?.version || state?.busy) ? sceneZ[i] : null;
}
$("xray").onclick = () => {
  xray = !xray;
  $("xray").setAttribute("aria-pressed", xray);
  render();
};
function routeLine(g, i, points, color, width) {
  if (points.length < 2) return;
  let map = surface(i),
    solid = new Path2D(),
    behind = new Path2D();
  let depth = (p) => 1000 * (i ? C * (p[0] + 0.03) + S * (p[2] - 1.076) : p[2] - 1.076);
  let a = project(points[0], i),
    z = depth(points[0]),
    last = null;
  for (let j = 1; j < points.length; j++) {
    let b = project(points[j], i),
      end = depth(points[j]);
    let n = map ? Math.max(1, Math.ceil(dist(a, b) / 1.5)) : 1;
    for (let k = 0; k < n; k++) {
      let t = (k + 0.5) / n,
        x = Math.floor((a[0] + (b[0] - a[0]) * t) / 1.5),
        y = Math.floor((a[1] + (b[1] - a[1]) * t) / 1.5);
      let hidden = map && x >= 0 && x < 480 && y >= 0 && y < 360 && map[480 * y + x] > z + (end - z) * t + 2;
      let path = hidden ? behind : solid;
      if (path !== last) path.moveTo(a[0] + ((b[0] - a[0]) * k) / n, a[1] + ((b[1] - a[1]) * k) / n);
      path.lineTo(a[0] + ((b[0] - a[0]) * (k + 1)) / n, a[1] + ((b[1] - a[1]) * (k + 1)) / n);
      last = path;
    }
    a = b;
    z = end;
  }
  g.save();
  g.strokeStyle = color;
  g.lineWidth = width;
  g.stroke(solid);
  g.globalAlpha = 0.44;
  g.setLineDash([6, 6]);
  g.stroke(behind);
  g.restore();
}

function raster(f, view) {
  let width = 480,
    height = 360,
    L = layers[view];
  if (!L) {
    let canvas = document.createElement("canvas");
    canvas.width = width;
    canvas.height = height;
    let g = canvas.getContext("2d");
    L = layers[view] = {
      canvas,
      g,
      img: g.createImageData(width, height),
      depth: new Float32Array(width * height),
    };
  }
  let { depth, img, g } = L,
    out = img.data;
  depth.fill(-Infinity);
  out.fill(0);
  let cam = [
    [
      [0, 1, 0],
      [1, 0, 0],
      [0, 0, 1],
    ],
    [
      [0, 1, 0],
      [S, 0, -C],
      [C, 0, S],
    ],
    [
      [-0.8, 0.6, 0],
      [0.3, 0.4, -Math.sqrt(0.75)],
      [0.6 * Math.sqrt(0.75), 0.8 * Math.sqrt(0.75), 0.5],
    ],
  ][view];
  let origin = view === 2 ? [-0.24, 0.04, 1.23] : [-0.03, 0.1, 1.076],
    zoom = view === 2 ? height / 1.12 : height / 0.5;
  for (let part of model.parts) {
    let [joint, v, faces] = part,
      [R, t] = f.parts[joint],
      M = mmul(cam, R),
      o = mv(cam, sub(t, origin));
    if (joint === 0 || (rgb && view < 2 && joint < 7)) continue;
    let a = (part.buf ??= new Float32Array(v.length));
    for (let k = 0; k < v.length; k += 3) {
      let x = v[k],
        y = v[k + 1],
        z = v[k + 2];
      for (let j = 0; j < 3; j++)
        a[k + j] =
          (j === 0 ? 239.5 : j === 1 ? 179.5 : 0) + zoom * (M[j][0] * x + M[j][1] * y + M[j][2] * z + o[j]);
      if (rgb) {
        const factor = 1 / Math.max(0.05, 1 - a[k + 2] / (zoom * (view === 2 ? 2 : 1.5)));
        a[k] = 239.5 + (a[k] - 239.5) * factor;
        a[k + 1] = 179.5 + (a[k + 1] - 179.5) * factor;
      }
    }
    for (let k = 0; k < faces.length; k += 3) {
      let i = 3 * faces[k],
        j = 3 * faces[k + 1],
        h = 3 * faces[k + 2],
        x = a[i],
        y = a[i + 1],
        z = a[i + 2];
      let x0 = Math.max(0, Math.ceil(Math.min(x, a[j], a[h]))),
        x1 = Math.min(width - 1, Math.floor(Math.max(x, a[j], a[h])));
      let y0 = Math.max(0, Math.ceil(Math.min(y, a[j + 1], a[h + 1]))),
        y1 = Math.min(height - 1, Math.floor(Math.max(y, a[j + 1], a[h + 1])));
      if (x1 < x0 || y1 < y0) continue;
      let u = a[j] - x,
        vv = a[j + 1] - y,
        w = a[j + 2] - z,
        b = a[h] - x,
        c = a[h + 1] - y,
        d = a[h + 2] - z;
      let det = u * c - vv * b;
      if (Math.abs(det) < 0.001) continue;
      let nx = (vv * d - w * c) / det,
        ny = (w * b - u * d) / det;
      let light = clamp((0.7 - 0.35 * nx - 0.62 * ny) / Math.sqrt(1 + nx * nx + ny * ny), 0, 1);
      for (let Y = y0; Y <= y1; Y++)
        for (let X = x0; X <= x1; X++) {
          let l = ((X - x) * c - (Y - y) * b) / det,
            r = ((Y - y) * u - (X - x) * vv) / det;
          if (l < 0 || r < 0 || l + r > 1) continue;
          let Z = z + l * w + r * d,
            ix = Y * width + X;
          if (Z <= depth[ix]) continue;
          depth[ix] = Z;
          let n = ix * 4,
            bad = f.error > 0.008;
          out[n] = bad ? 255 : 10 + 72 * light;
          out[n + 1] = (bad ? 85 : 92) + 118 * light;
          out[n + 2] = bad ? 27 : 255;
          out[n + 3] = joint >= 7 ? 155 : joint <= 3 ? 72 : 114;
        }
    }
  }
  for (let k = width; k < depth.length - width; k++)
    if (depth[k] > -Infinity) {
      let z = depth[k] - 0.055 * zoom;
      if (depth[k + 1] < z || depth[k - 1] < z || depth[k + width] < z || depth[k - width] < z) {
        out[k * 4] = 205;
        out[k * 4 + 1] = 250;
        out[k * 4 + 2] = 255;
        out[k * 4 + 3] = Math.min(232, 2 * out[k * 4 + 3]);
      }
    }
  if (rgb) {
    const overlap = dist(rayProject(f.p, view), rayProject(state.pos, view));
    const alpha = 0.36 + 0.48 * clamp(overlap / 75, 0, 1);
    for (let n = 3; n < out.length; n += 4) out[n] *= alpha;
  }
  let map = surface(view);
  if (map) {
    let factor = 1000 / zoom;
    for (let k = 0; k < depth.length; k++) {
      if (depth[k] === -Infinity) continue;
      let gap = depth[k] * factor - map[k];
      let x = clamp((gap - 2) / 30, 0, 1),
        y = clamp((gap - 30) / 56, 0, 1);
      out[k * 4 + 3] *= x * x * (3 - 2 * x) * (0.58 + 0.42 * y * y * (3 - 2 * y));
    }
  }
  if (map) {
    const alpha = (L.mask ??= new Uint8Array(depth.length));
    for (let k = 0; k < alpha.length; k++) alpha[k] = out[k * 4 + 3];
    for (let k = width + 1; k < depth.length - width - 1; k++) {
      if (!alpha[k] || alpha[k] > 130 || k % width === 0 || k % width === width - 1) continue;
      const v =
        (4 * alpha[k] +
          2 * (alpha[k - 1] + alpha[k + 1] + alpha[k - width] + alpha[k + width]) +
          alpha[k - width - 1] +
          alpha[k - width + 1] +
          alpha[k + width - 1] +
          alpha[k + width + 1]) /
        16;
      out[k * 4 + 3] = Math.min(alpha[k] * 1.15, v);
    }
  }
  g.putImageData(img, 0, 0);
  return L.canvas;
}
let showGhost = true;
$("ghost").onclick = () => {
  showGhost = !showGhost;
  $("ghost").setAttribute("aria-pressed", showGhost);
  render();
};
function updateGhost(preview) {
  let p,
    B = state.basis;
  if (model && showGhost && !state.busy && !sending && state.q) {
    if (mode === 2) {
      let a = aimDone || preview.blocked ? null : preview.a;
      if (a?.basis) {
        p = a.origin || state.pos;
        B = a.basis;
      }
    }
    if (mode !== 2 && route.length) p = route[selected] || route.at(-1);
    if (
      !mode &&
      !active?.carry &&
      route.length &&
      strokes.length === 1 &&
      !active &&
      hover?.i === 1 &&
      selected < 0
    )
      p = rgb ? triangulate(project(route.at(-1), 0), hover.p[1]) : changeZ(route.at(-1), hover.p[1]);
    if (mode === 0 && !route.length) {
      p = path.at(-1);
      if (active || (!p && hover)) {
        let i = active?.i ?? hover.i,
          v = active?.pts[0] || hover.p;
        p = rgb
          ? i
            ? changeZ(state.pos, v[1])
            : overhead(v, state.pos[2])
          : i
            ? solve(strokes[0]?.[0] || project(state.pos, 0), v[1])
            : [...solve(v, 270).slice(0, 2), state.pos[2]];
      } else if (!p && strokes.length) p = [...solve(strokes[0][0], 270).slice(0, 2), state.pos[2]];
    }
  }
  if (model && showGhost && state.q && dialBasis()) {
    p = state.pos;
    B = dialBasis();
  }
  let key =
    p && (rgb || xray || depthVersion === state.version || liveRenderer)
      ? JSON.stringify([state.version, p, B, xray, depthVersion, shown])
      : "";
  if (key !== ghostKey) {
    ghostKey = key;
    let ctx = $("wideGhost").getContext("2d");
    ctx.clearRect(0, 0, 480, 360);
    ghostStatus = "";
    if (
      !p &&
      localMesh &&
      liveRenderer &&
      shown < state.version &&
      localPose === state.version &&
      !state.busy
    )
      liveRenderer.views.forEach((r, i) => r.draw(i, localMesh));
    if (p) {
      let f = preview?.fit || ik(p, B);
      if (f.error > 0.008) ghostStatus = "近似姿态";
      if (liveRenderer && !liveRenderer.views.some((r) => r.gl.isContextLost())) {
        const pose = f.parts.map(([r, t]) => [transpose(r).flat(), t]);
        liveRenderer.views.forEach((r, i) => r.draw(i, pose, f, shown < state.version ? localMesh : null));
      } else {
        raster(f, 0);
        raster(f, 1);
        ctx.drawImage(raster(f, 2), 0, 0);
      }
    }
    $("ghost").textContent = ghostStatus || "Ghost";
    $("ghost").classList.toggle("approx", !!ghostStatus);
  }
  return !!key;
}

let lastPanel = "",
  lastPanelAt = -Infinity;
function render() {
  if (!state) return;
  if (!rgb && model && !liveLoading && cacheReady) loadLive();
  if (!shown && !liveRenderer) {
    $("status").textContent = "加载画面…";
    return;
  }
  if (!rgb && shown && model && !liveLoading) loadLive();
  let local = paintLocal();
  path = plan();
  const panel = [
    mode,
    strokes.length,
    route.length,
    !!state.busy,
    sending,
    online,
    state.version === shown,
    axisFrame,
    drawAxes,
  ].join(":");
  const moving = state.busy && !active && mode !== 2;
  let preview = null;
  if (!moving || panel !== lastPanel || performance.now() - lastPanelAt > 75) {
    lastPanel = panel;
    lastPanelAt = performance.now();
    const step = strokes.length;
    $("info").classList.toggle("error", !["OK", "Moving", ""].includes(state.note));
    $("hint").textContent = mode
      ? ["在俯视图画出水平路径", "在侧视图画出高度变化", "可回到俯视图修正路径", "路径已修正，可以执行"][step]
      : ["先选水平位置，或单独调高度", "在侧视图选择高度", "目标已选定，可以执行"][step];
    $("step").textContent = path.length ? "✓" : step + 1;
    $("auto").disabled = !!mode;
    $("swapAB").hidden = mode !== 2;
    $("level").textContent = "保持高度";
    $("level").hidden = !!mode || step !== 1;
    $("level").disabled = state.busy || sending;
    $("topview").classList.toggle("current", step === 0 || (mode && step === 2));
    $("sideview").classList.toggle("current", step === 1);
    $("clear").disabled = !step;
    if (path.length && !state.busy && !sending)
      $("info").textContent = mode
        ? "第三笔仅调整水平位置，保留已选高度。"
        : "按「执行航点」移动到目标位置。";
    else if (!state.busy && !sending && ["", "OK"].includes(state.note))
      $("info").textContent = mode
        ? step
          ? "从白圈开始绘制高度变化。"
          : "按住并拖动，画出夹爪的移动路径。"
        : step
          ? "沿蓝线选高度，或点「保持高度」平移。"
          : "左图点选位置，右图定高度。直接点右图可原地升降。";
    $("point").setAttribute("aria-pressed", !mode);
    $("draw").setAttribute("aria-pressed", !!mode);
    let busy = state.busy || sending;
    angles(busy);
    $("status").textContent = online
      ? busy
        ? "运动中"
        : state.success
          ? "任务成功"
          : "仿真在线"
      : "重新连接…";
    $("status").dataset.phase = online ? (busy ? "busy" : "ready") : "";
    if (busy) {
      $("step").textContent = "…";
      $("hint").textContent = state.success ? "任务成功，正在收尾" : "机械臂运动中";
    }
    if (!busy && state.success && !step) {
      $("hint").textContent = "已将黑碗放到盘子上";
      $("step").textContent = "✓";
    }
    for (let id of ["go", "open", "close", "demo", "reset"])
      $(id).disabled = busy || (id === "go" && !path.length);
    $("demo").disabled = busy || state.steps !== 12;
    $("demo").title = "重置后可运行固定航点演示";
    $("undo").disabled = !strokes.length;
    $("stop").disabled = !busy;
    if (state.success && !step && !busy && !mode) $("info").textContent = "重置场景后可再次练习。";
    let mm = (p) => p.map((x) => Math.round(x * 1000)).join(" / ");
    document
      .querySelectorAll("#xyz b")
      .forEach((el, i) => (el.textContent = Math.round(state.pos[i] * 1000)));
    $("goal").hidden = !path.length;
    if (path.length) $("goal").textContent = "目标  " + mm(path.at(-1)) + " mm";
    $("count").textContent = (path.length ? path.length + " 个航点   ·   " : "") + state.steps + " 步";
    $("gripCue").textContent =
      mode === 2
        ? "夹爪中心"
        : !route.length && !busy && online
          ? "双击白圈" + (state.grip === 1 ? "松开" : "夹紧")
          : "夹爪中心";
    $("grip").textContent = state.grip === 1 ? "指令 · 夹紧" : "指令 · 松开";
    $("auto").parentNode.hidden = !!mode;
    for (let id of ["world", "tool"]) $(id).disabled = mode === 2;
    for (let id of ["aimTab", "point", "draw"]) $(id).disabled = busy;

    $("aimTab").setAttribute("aria-pressed", mode === 2);
    $("draw").setAttribute("aria-pressed", mode === 1);
    $("aimChoice").hidden = mode !== 2;
    $("discMode").disabled = $("pairMode").disabled = busy;
    $("discMode").setAttribute("aria-pressed", disc);
    $("pairMode").setAttribute("aria-pressed", !disc);
    $("rollbar").hidden = mode !== 2;
    document.querySelector(".rot").classList.toggle("aiming", mode === 2);

    $("rollText").textContent = "绕射线自转";
    $("goText").textContent = mode === 2 ? "原地转向" : mode ? "执行轨迹" : "执行航点";
    document.querySelector(".legend span:nth-child(2)").textContent =
      mode === 2 ? (disc ? "指尖朝向" : "A → B") : "规划路径";
    preview = mode === 2 ? aimPanel(busy, mm) : null;
    if (mode !== 2) editStatus(busy);
    if (!busy && state.success && mode === 1 && !route.length && !warning) {
      $("hint").textContent = "已将黑碗放到盘子上";
      $("info").textContent = "可继续移动夹爪，或重置场景。";
      $("step").textContent = "✓";
    }
    $("above").hidden = !rgb || !!mode || !route.length || step !== 2 || busy;
    if (carry) $("goText").textContent = "确认搬运";
    if (!mode && !busy && state.elbow && !strokes.length)
      $("info").textContent = "接近关节限位，下次移动前会自动屈肘。";
  }
  wideRays(preview);
  const useGL = liveRenderer && !liveRenderer.views.some((v) => v.gl.isContextLost());
  const showTarget = updateGhost(preview);
  if (liveRenderer)
    liveRenderer.views.forEach(({ canvas }, i) => {
      const b = liveRenderer.bg[i];
      b.hidden = !local;
      canvas.hidden = !useGL || !(local || showTarget);
      if (i < 2 && imgs[i].naturalWidth) {
        imgs[i].className = "renderLayer";
        if (!imgs[i].parentNode) b.before(imgs[i]);
        imgs[i].hidden = !!local;
      }
    });
  canv.forEach((el, i) => {
    let g = el.getContext("2d");
    if (!local && !imgs[i].naturalWidth) return;
    g.setTransform(el.width / 720, 0, 0, el.height / 540, 0, 0);
    if (liveRenderer) g.clearRect(0, 0, 720, 540);
    else g.drawImage(imgs[i], 0, 0, 720, 540);
    if (showTarget && !useGL) g.drawImage(layers[i].canvas, 0, 0, 720, 540);
    function line(arr, c, w = 4) {
      g.beginPath();
      arr.forEach(([x, y]) => g.lineTo(x, y));
      g.strokeStyle = c;
      g.lineWidth = w;
      g.stroke();
    }
    function ring([x, y], c) {
      g.beginPath();
      g.arc(x, y, 10, 0, 7);
      g.strokeStyle = "#172536";
      g.lineWidth = 6;
      g.stroke();
      g.strokeStyle = c;
      g.lineWidth = 3;
      g.stroke();
    }
    routeLine(g, i, state.trace, "#008966", 3);
    if (preview) {
      paintAim(g, i, preview, line, ring);
      return;
    }
    const xy = strokes[0]?.at(-1) || project(state.pos, 0);
    const aim =
      !mode && strokes.length < 2 && !active && selected < 0 && hover && !sending && !state.busy
        ? hover
        : null;
    const ref = aim?.i === 0 ? aim.p : xy;
    if (!mode && i && strokes.length < 2 && (strokes.length || aim)) {
      const x = (strokes[2]?.at(-1) || ref)[0];
      g.setLineDash([7, 6]);
      line(
        rgb
          ? [project(overhead(ref, 0.875), 1), project(overhead(ref, 1.32), 1)]
          : [
              [x, 0],
              [x, 540],
            ],
        "#006de9",
        2,
      );
      g.setLineDash([]);
    }
    if (aim) {
      let p = solve(ref, aim.p[1]);
      if (rgb)
        p = aim.i
          ? strokes.length
            ? triangulate(ref, aim.p[1])
            : changeZ(state.pos, aim.p[1])
          : overhead(ref, state.pos[2]);
      else if (!aim.i) p[2] = state.pos[2];
      const [x, y] = project(p, i);
      if (i) {
        line(
          [
            [x - 40, y],
            [x + 40, y],
          ],
          "#006de9",
          2,
        );
        let tx = clamp(x + 20, 6, 575),
          ty = clamp(y - 54, 8, 480);
        if (x > 555) tx = x - 156;
        g.fillStyle = "#132435e8";
        g.beginPath();
        g.roundRect(tx, ty, 138, 36, 10);
        g.fill();
        g.fillStyle = "white";
        g.font = "500 19px system-ui";
        g.fillText("Z  " + Math.round(p[2] * 1000) + " mm", tx + 11, ty + 25);
      }
      ring([x, y], "#49ceff");
    }
    if (pendingRoute) routeLine(g, i, pendingRoute, "#f7951a", 4);
    if (path.length) {
      routeLine(g, i, [state.pos, ...path], "#ffffffac", 7);
      routeLine(g, i, [state.pos, ...path], "#005aff", 4);
      ring(project(path.at(-1), i), "#63deff");
    } else if (!i && strokes.length) {
      line(strokes[0], "#005aff");
      ring(strokes[0].at(-1), "#63deff");
    }
    if (target) ring(project(target, i), "#ffac22");
    if (route.length) {
      for (let j = 1; j <= 4; j++) {
        const idx = Math.round(((route.length - 1) * j) / 4);
        const [x, y] = project(route[idx], i);
        g.beginPath();
        g.arc(x, y, j === 4 ? 10 : 7, 0, Math.PI * 2);
        g.fillStyle = "#006aff";
        g.fill();
        g.lineWidth = 3;
        g.strokeStyle = "white";
        g.stroke();
      }
      if (i && !mode && !route[selected] && strokes.length === 2 && !aim && !state.busy) {
        const [x, y] = project(route.at(-1), i),
          bx = clamp(x > 510 ? x - 173 : x + 21, 5, 548),
          by = clamp(y - 44, 4, 493);
        g.save();
        g.fillStyle = "#122137e6";
        g.beginPath();
        g.roundRect(bx, by, 155, 36, 9);
        g.fill();
        g.fillStyle = "white";
        g.textAlign = "center";
        g.font = "500 19px system-ui";
        g.fillText("Z  " + Math.round(route.at(-1)[2] * 1000) + " mm", bx + 77, by + 25);
        g.restore();
      }
      if (route[selected]) {
        let [x, y] = project(route[selected], i);
        g.beginPath();
        g.arc(x, y, 12, 0, Math.PI * 2);
        g.fillStyle = "#ff9500";
        g.fill();
        g.lineWidth = 4;
        g.strokeStyle = "white";
        g.stroke();
        g.fillStyle = "#162536e8";
        let bx = clamp(x + 16, 6, 578),
          by = clamp(y - 50, 8, 490);
        g.beginPath();
        g.roundRect(bx, by, 135, 34, 9);
        g.fill();
        g.fillStyle = "white";
        g.font = "500 19px system-ui";
        g.fillText("Z  " + Math.round(route[selected][2] * 1000) + " mm", bx + 11, by + 24);
      }
    }

    armAxes(g, i, dialBasis());
    ring(project(state.pos, i), "white");
    if (document.activeElement === el && el.matches(":focus-visible")) ring(cur, "yellow");
  });
}
function begin(i, p) {
  if (turnAmount) setTurn(0, false);
  if (!state || !online || (!shown && !liveRenderer)) return;
  if (mode === 2) {
    if (sending || state.busy) return;
    if (disc) {
      if (i) return;
      const zone = ringZone(p);
      if (!zone) return;
      if (zone === "ring") {
        const before = $("roll").value;
        active = {
          aim: true,
          ring: true,
          i,
          p,
          before,
          degrees: Number(before),
          last: ringAngle(p),
          done: aimDone,
        };
        aimDone = false;
        aimNote = "";
        render();
        return;
      }
    }
    if (i && !sight[1] && !draftB) {
      aimNote = "请先在左图选择水平位置，再到右图定高度。";
      render();
      return;
    }
    const k = disc ? -1 : pairHit(i, p),
      grab = k === 1 && !draftB ? sub(p, project(sight[1], i)) : null;
    active = { aim: true, i, p, k, grab, start: p, done: aimDone };
    aimDone = false;
    aimNote = "";
    return;
  }
  if (mode) {
    startEdit(i, p);
    return;
  }
  pointStart(i, p);
}
// Generated entirely from the measured TCP and pointer. Use a separate
// preview phase even when automatic point execution is enabled.
function carryPlan(p) {
  const start = state.pos,
    end = overhead(p, Math.min(1.27, start[2] + 0.045));
  const high = Math.min(1.3, Math.max(start[2] + 0.16, end[2] + 0.05));
  const a = [start[0], start[1], high],
    b = [end[0], end[1], high];
  return [start.slice(), ...Array.from({ length: 31 }, (_, k) => atIndex([a, b], k / 30)), end];
}
function finish(p) {
  if (active?.carry) {
    const first = active.first;
    active = null;
    hover = null;
    halt();
    if (dist(first, p) < 14) {
      route = [];
      render();
      return;
    }
    route = carryPlan(p);
    carry = true;
    mode = 1;
    warning = "";
    historyStack = [[]];
    render();
    return;
  }
  if (mode === 2) {
    pairEnd(p);
    return;
  }
  if (mode) {
    endEdit(p);
    return;
  }
  pointEnd(p);
}
let lastGripTap = null;
document.addEventListener(
  "keydown",
  () => {
    lastDialTap = null;
  },
  true,
);
document.addEventListener(
  "pointerdown",
  (e) => {
    if (e.target !== lastGripTap?.el) lastGripTap = null;
    if (e.target !== canv[0] || e.button !== 0 || !e.isPrimary) lastDialTap = null;
  },
  true,
);
canv.forEach((el, i) => {
  let tap = null;
  function centerHit(e) {
    if (!state || !online || mode === 2 || route.length || turnAmount || previewFrame) return false;
    const r = el.getBoundingClientRect(),
      [x, y] = project(state.pos, i);
    return (
      Math.hypot(e.clientX - r.left - (x * r.width) / 720, e.clientY - r.top - (y * r.height) / 540) <
      (e.pointerType === "touch" ? 21 : 13)
    );
  }
  function at(e) {
    let r = el.getBoundingClientRect();
    if (mode === 2 && disc)
      return [(720 * (e.clientX - r.left)) / r.width, (540 * (e.clientY - r.top)) / r.height];
    return [
      clamp((720 * (e.clientX - r.left)) / r.width, 36, 684),
      clamp((540 * (e.clientY - r.top)) / r.height, 0, 540),
    ];
  }
  if (i === 0)
    el.ondblclick = (e) => {
      if (mode === 2 && disc) e.preventDefault();
    };
  el.onpointerleave = () => {
    hover = null;
    if (!active && !previewFrame) selected = -1;
    render();
  };
  el.onpointerdown = (e) => {
    if (active || !e.isPrimary || e.button !== 0) return;
    el.setPointerCapture(e.pointerId);
    hover = { i, p: at(e) };
    if (centerHit(e)) {
      tap = {
        id: e.pointerId,
        x: e.clientX,
        y: e.clientY,
        p: hover.p,
        mode,
        v: state.version,
        blocked: sending || state.busy,
      };
      return;
    }
    lastGripTap = null;
    begin(i, hover.p);
    if (mode === 2 && disc && active?.aim && i === 0) {
      active.dialTap = {
        zone: active.ring ? "ring" : "disc",
        v: state.version,
        type: e.pointerType,
        x: e.clientX,
        y: e.clientY,
      };
    } else lastDialTap = null;
    render();
  };
  el.onpointermove = (e) => {
    if (!state || !e.isPrimary) return;
    hover = { i, p: at(e) };
    if (tap && tap.id === e.pointerId) {
      if (Math.hypot(e.clientX - tap.x, e.clientY - tap.y) < 5) return;
      const down = tap;
      tap = null;
      if (down.blocked || down.mode !== mode || down.v !== state.version || state.busy || sending) return;
      lastGripTap = null;
      if (rgb && !mode && i === 0 && state.grip === 1 && !route.length) {
        active = { i, carry: true, first: down.p, base: [] };
      } else begin(i, down.p);
    }
    if (active?.i === i) {
      const d = active.dialTap;
      if (d && Math.hypot(e.clientX - d.x, e.clientY - d.y) > 5) d.moved = true;
      if (active.carry) {
        route = carryPlan(hover.p);
      } else if (active.aim) {
        active.p = hover.p;
        if (active.ring) ringMove(hover.p);
      } else if (mode) updateEdit(hover.p);
      else pointDrag(hover.p);
    } else if (mode === 2) {
      el.style.cursor = disc
        ? i
          ? "default"
          : { ring: "grab", disc: "crosshair" }[ringZone(hover.p)] || "default"
        : i
          ? sight[1] || draftB
            ? "ns-resize"
            : "not-allowed"
          : pairHit(i, hover.p) >= 0
            ? "move"
            : "crosshair";
    } else if (mode !== 2 && !previewFrame) {
      selected = mode ? nearest(i, hover.p) : pointHit(i, hover.p);
      el.style.cursor = centerHit(e) ? "pointer" : selected > 0 ? (i ? "ns-resize" : "move") : "crosshair";
    }
    if (!drawFrame)
      drawFrame = requestAnimationFrame(() => {
        drawFrame = 0;
        render();
      });
  };
  el.onpointerup = (e) => {
    if (tap && tap.id === e.pointerId) {
      const down = tap;
      tap = null;
      if (
        !down.blocked &&
        down.mode === mode &&
        down.v === state.version &&
        centerHit(e) &&
        !sending &&
        !state.busy
      ) {
        const now = performance.now();
        if (
          lastGripTap &&
          lastGripTap.el === el &&
          lastGripTap.v === down.v &&
          lastGripTap.mode === mode &&
          now - lastGripTap.t < 360 &&
          Math.hypot(e.clientX - lastGripTap.x, e.clientY - lastGripTap.y) < 9
        ) {
          lastGripTap = null;
          $(state.grip === 1 ? "open" : "close").click();
        } else lastGripTap = { el, v: down.v, mode, t: now, x: e.clientX, y: e.clientY };
      }
      return;
    }
    if (active?.i === i && e.isPrimary) {
      const p = at(e);
      if (active.dialTap && endDialTap(e, p)) return;
      finish(p);
    }
  };
  el.onpointercancel = () => {
    lastDialTap = null;
    lastGripTap = null;
    tap = null;
    editCancel();
  };
  el.onkeydown = (e) => {
    let d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[e.key];
    if (d) {
      e.preventDefault();
      if (mode === 2) {
        nudgeB(i, d, e.shiftKey ? 10 : 1);
        return;
      }
      cur = cur.map((v, j) =>
        Math.max(j ? 0 : 36, Math.min(j ? 540 : 684, v + d[j] * (e.shiftKey ? 10 : 1))),
      );
      render();
    }
    if (e.key === "Enter") {
      e.preventDefault();
      if (mode === 2) {
        if (draftB) pairLevel();
        else $("go").click();
        return;
      }
      begin(i, cur.slice());
      finish(cur.slice());
    }
  };
});
$("above").onclick = () => {
  if (mode || !route.length || state.busy || sending) return;
  savePoint();
  const [x, y, z] = route.at(-1);
  route = straight([x, y, Math.min(1.32, z + 0.12)]);
  strokes = [project(route.at(-1), 0), project(route.at(-1), 1)].map((p) => [p]);
  render();
};
$("level").onclick = () => {
  if (mode === 2) {
    pairLevel();
    return;
  }
  if (!route.length) return;
  savePoint();
  strokes.push([project(route.at(-1), 1)]);
  render();
  if ($("auto").checked) send("move");
};
function clearAll() {
  if (carry && mode === 1) mode = 0;
  carry = false;
  setTurn(0, false);
  pointHistory = [];
  resetAim();
  halt();
  warning = "";
  hover = null;
  route = [];
  historyStack = [];
  strokes = [];
  active = null;
  render();
}
$("clear").onclick = () => {
  if (mode === 2) {
    setTurn(0, false);
    resetAim(sight[0]);
    render();
    return;
  }
  if (carry) {
    clearAll();
    return;
  }
  if (mode) {
    halt();
    remember();
    route = [];
    warning = "";
    render();
  } else clearAll();
};
$("undo").onclick = () => {
  if (mode === 2) {
    setTurn(0, false);
    undoPair();
    return;
  }
  if (mode) {
    halt();
    route = historyStack.pop() || [];
    if (carry && !route.length) {
      clearAll();
      return;
    }
    warning = "";
  } else {
    halt();
    let prev = pointHistory.pop();
    route = prev?.line || [];
    strokes = prev?.picks || [];
    hover = null;
  }
  render();
};
$("point").onclick = () => {
  if (mode === 2) {
    setTurn(0, false);
    mode = 0;
    if (!strokes.length) route = [];
    historyStack = [];
    resetAim();
    render();
  } else {
    mode = 0;
    clearAll();
  }
};
$("draw").onclick = () => {
  if (mode === 2 || (!mode && route.length)) {
    setTurn(0, false);
    halt();
    mode = 1;
    pointHistory = [];
    strokes = [];
    resetAim();
    render();
  } else {
    mode = 1;
    clearAll();
  }
};

let localMesh = null,
  liveRenderer = null,
  localPose = 0,
  liveLoading = false;
let cacheReady = false;
if (!rgb)
  fetch("/live-scene?rev=23h", { mode: "same-origin", cache: "only-if-cached" })
    .then((r) => {
      if (r.ok) {
        cacheReady = true;
        render();
      }
    })
    .catch(() => {});
async function loadLive() {
  if (rgb || !model || liveLoading || liveRenderer || document.hidden) return;
  liveLoading = true;
  try {
    let data = await (await fetch("/live-scene?rev=23h", { priority: "low", cache: "force-cache" })).json();
    function unpack(s, factor) {
      const raw = atob(s),
        bytes = Uint8Array.from(raw, (c) => c.charCodeAt(0));
      const a = new Int16Array(bytes.buffer);
      return Array.from(a, (x) => x / factor);
    }
    for (let v of data.meshes) {
      v[3] = unpack(v[3], 20000);
      v[4] = unpack(v[4], 1);
      if (v[5]) v[5] = unpack(v[5], 10000);
    }
    const decode = async (s) => {
      let im = new Image();
      im.src = "data:image/webp;base64," + s;
      await im.decode();
      return im;
    };
    let textures = await Promise.all(data.textures.map(decode));
    let bg = await Promise.all(data.backgrounds.map(decode));
    const views = [];
    for (let i = 0; i < 3; i++) {
      await new Promise(requestAnimationFrame);
      const view = makeRenderer(data, textures, i, model, surface, () => xray);
      views.push(view);
      const warm = state.live.map((v) => [
        [v[0], v[3], v[6], v[1], v[4], v[7], v[2], v[5], v[8]],
        v.slice(9),
      ]);
      view.draw(i, warm);
      view.draw(i, warm, { error: 0 });
      view.gl.flush();
    }
    views.forEach(({ canvas }, i) => {
      let node = canv[i] || $("wideGhost");
      bg[i].className = "renderLayer";
      node.before(bg[i], canvas);
    });
    liveRenderer = { views, bg };
    ghostKey = "";
    render();
  } catch (e) {
    console.warn(e);
    liveLoading = true;
  }
}
function paintLocal() {
  if (
    !liveRenderer ||
    liveRenderer.views.some((v) => v.gl.isContextLost()) ||
    !state.live ||
    (!state.busy && shown >= state.version)
  )
    return false;
  if (localPose !== state.version) {
    let pose = state.live.map((v) => [[v[0], v[3], v[6], v[1], v[4], v[7], v[2], v[5], v[8]], v.slice(9)]);
    localMesh = pose;
    liveRenderer.views.forEach((r, i) => r.draw(i, pose));
    localPose = state.version;
    ghostKey = "";
  }
  return true;
}

let frameTimer,
  link,
  online = false,
  frameBusy = false,
  wanted = 0,
  shown = 0;
async function unpackDelta(blob) {
  const z = new Int16Array(
    await new Response(blob.stream().pipeThrough(new DecompressionStream("deflate"))).arrayBuffer(),
  );
  if (z.length !== 480 * 360) throw Error("Invalid depth");
  for (let k = 0; k < z.length; k += 480) for (let j = k + 1; j < k + 480; j++) z[j] += z[j - 1];
  return z;
}
async function requestFrame() {
  if (frameBusy || document.hidden || shown >= wanted) return;
  frameBusy = true;
  try {
    const res = await fetch("/frame", { cache: "no-store" });
    if (!res.ok) throw Error();
    const version = Number(res.headers.get("X-Frame")),
      buf = await res.arrayBuffer();
    let offset = 24;
    const parts = Array.from(new Uint32Array(buf, 0, 6), (len) => {
      const blob = new Blob([new Uint8Array(buf, offset, len)], { type: "image/webp" });
      offset += len;
      return blob;
    });
    const trio = parts.slice(0, 3).map((b) => {
      let im = new Image();
      im.src = URL.createObjectURL(b);
      return im;
    });
    const depth = Promise.all(
      parts
        .slice(3)
        .filter((b) => b.size)
        .map(unpackDelta),
    ).catch(() => []);
    try {
      await Promise.all(trio.map((im) => im.decode()));
      if (version <= shown || (version < wanted && !state.busy)) return;
      imgs.splice(0, 2, ...trio.slice(0, 2));
      const old = $("persp");
      trio[2].id = "persp";
      trio[2].alt = old.alt;
      old.replaceWith(trio[2]);
      sceneZ = [];
      depthVersion = -1;
      shown = version;
      render();
      sceneZ = await depth;
      depthVersion = sceneZ.length === 3 ? version : -1;
      if (!sceneZ.length) {
        $("xray").textContent = "深度不可用";
        if (!xray) $("xray").click();
      }
      render();
    } finally {
      trio.forEach((im) => URL.revokeObjectURL(im.src));
    }
  } catch (e) {
    console.warn("重试刷新画面", e);
    await new Promise((resolve) => setTimeout(resolve, 500));
  } finally {
    frameBusy = false;
    if (shown < wanted && !document.hidden) setTimeout(requestFrame, 10);
  }
}
const receiveRGB = rgb
  ? rgbReceiver(imgs, (msg) => {
      shown = msg.version;
      receive({ data: JSON.stringify(msg) });
    })
  : null;
function connect() {
  if (link) link.close();
  if (document.hidden) {
    online = false;
    clearTimeout(frameTimer);
    resetPoses();
    return;
  }
  link = new EventSource(rgb ? "/events?view=rgb" : "/events?view=fluid");
  link.onerror = () => {
    online = false;
    $("status").dataset.phase = "";
    $("status").textContent = "重新连接…";
  };
  link.onmessage = rgb ? receiveRGB : receive;
}
document.addEventListener("visibilitychange", connect);
var lastFallback = 0;

let poseQueue = [],
  poseRAF = 0,
  epoch = 0,
  lastPoseTime = 0,
  drawnTime = 0,
  prevPaint = 0;
function poseRows(raw) {
  let bytes = atob(raw),
    data = new Int16Array(Uint8Array.from(bytes, (c) => c.charCodeAt(0)).buffer);
  const rows = [];
  for (let j = 0; j < data.length; j += 7)
    rows.push([
      data[j] / 32767,
      data[j + 1] / 32767,
      data[j + 2] / 32767,
      data[j + 3] / 32767,
      data[j + 4] / 10000,
      data[j + 5] / 10000,
      data[j + 6] / 10000,
    ]);
  return rows;
}
function mixPose(a, b, t) {
  let s = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -t : t;
  let u = 1 - t,
    w = u * a[0] + s * b[0],
    x = u * a[1] + s * b[1],
    y = u * a[2] + s * b[2],
    z = u * a[3] + s * b[3];
  const k = 2 / (w * w + x * x + y * y + z * z);
  return [
    1 - k * (y * y + z * z),
    k * (x * y - z * w),
    k * (x * z + y * w),
    k * (x * y + z * w),
    1 - k * (x * x + z * z),
    k * (y * z - x * w),
    k * (x * z - y * w),
    k * (y * z + x * w),
    1 - k * (x * x + y * y),
    u * a[4] + t * b[4],
    u * a[5] + t * b[5],
    u * a[6] + t * b[6],
  ];
}
function poseFrame(now) {
  poseRAF = 0;
  if (!poseQueue.length || !state.busy) return;
  const end = poseQueue.at(-1);
  // Play only within the received time interval. Catch up after long stalls.
  const dt = clamp(now - prevPaint, 1, 45);
  prevPaint = now;
  const left = end.time - drawnTime;
  const speed = clamp(1 + (now - epoch - 62 - drawnTime) / 110, 0.6, 1.55);
  const advance = Math.min(dt * speed, left * (1 - Math.exp(-dt / 24)));
  const time = left < 1 ? end.time : Math.min(end.time, Math.max(drawnTime + advance, end.time - 148));
  while (poseQueue.length > 1 && poseQueue[1].time <= time) poseQueue.shift();
  const a = poseQueue[0],
    b = poseQueue[1] || a;
  const t = b === a ? 0 : clamp((time - a.time) / (b.time - a.time), 0, 1);
  if (time !== drawnTime || !localPose) {
    drawnTime = time;
    const rows = a.rows.map((r, j) => mixPose(r, b.rows[j], t)),
      eef = rows.pop();
    const pose = state;
    state = {
      ...pose,
      version: Math.round(time * 1000),
      live: rows,
      pos: eef.slice(9),
      basis: [eef.slice(0, 3), eef.slice(3, 6), eef.slice(6, 9)],
    };
    try {
      render();
    } finally {
      state = pose;
    }
  }
  if (time < end.time) poseRAF = requestAnimationFrame(poseFrame);
}
function enqueuePose(s) {
  const rows = poseRows(s.pose),
    now = performance.now(),
    time = s.version / 1000;
  if (!poseQueue.length || time - lastPoseTime > 350) {
    poseQueue = [];
    epoch = now - time;
    drawnTime = time - 1;
    prevPaint = now;
  }
  epoch = Math.min(epoch, now - time);
  lastPoseTime = time;
  poseQueue.push({ rows, time });
  if (poseQueue.length > 12) poseQueue.shift();
  const current = rows.map((q) => mixPose(q, q, 0)),
    eef = current.pop();
  state = {
    ...state,
    busy: true,
    live: current,
    pos: eef.slice(9),
    version: s.version,
    steps: s.steps,
    note: "Moving",
    basis: [eef.slice(0, 3), eef.slice(3, 6), eef.slice(6, 9)],
    trace: [...state.trace.slice(-79), eef.slice(9)],
  };
  if (!poseRAF) poseRAF = requestAnimationFrame(poseFrame);
}
function resetPoses() {
  cancelAnimationFrame(poseRAF);
  poseRAF = 0;
  poseQueue = [];
}

function receive(e) {
  const s = JSON.parse(e.data);
  online = true;
  if (s.frame) {
    wanted = s.frame;
    clearTimeout(frameTimer);
    if (!shown || !liveRenderer || s.busy) requestFrame();
    else frameTimer = setTimeout(requestFrame, 300);
  }
  if (s.pose && state) {
    if (s.version > state.version) enqueuePose(s);
    return;
  }
  resetPoses();
  if (!state || s.version >= state.version) {
    if (!s.trace && state) s.trace = [...state.trace.slice(-79), s.pos];
    state = { ...state, ...s };
    if (!s.busy) {
      if (!mode && route.length && !active) route[0] = s.pos.slice();
      if (aimSent && s.version > aimSent) {
        aimSent = 0;
        if (mode === 2) {
          if (s.note === "OK") {
            aimDone = true;
            $("roll").value = 0;
            aimNote = s.contact
              ? "夹爪已接触物体或桌面，请检查位置。"
              : disc
                ? "A 保持锁定，可继续拖动调整方向。"
                : "A 保持锁定，可以继续选 B。";
          } else
            aimNote =
              {
                Stopped: "已停止",
                "Rotation blocked": s.contact
                  ? "夹爪接触物体，已停止转向。"
                  : "无法保持 A，已停止转向。请减小转角。",
                "Rotation timed out": "本次转向超时，请核对当前角度。",
                "Rotation stalled": "转向受阻，已停止。请检查周边空间。",
                "Anchor changed": "夹爪已偏离 A，已停止转向。",
              }[s.note] || s.note;
        }
      }
      sending = false;
      target = null;
      if (pendingRoute) {
        if (s.note !== "OK" && (mode || !strokes.length)) {
          const j = clamp(s.index || 0, 0, pendingRoute.length - 1);
          route = [s.pos.slice(), ...pendingRoute.slice(j)];
          if (!mode) {
            strokes = [[project(route.at(-1), 0)], [project(route.at(-1), 1)]];
            route = Array.from({ length: 33 }, (_, k) => atIndex(route, ((route.length - 1) * k) / 32));
          }
          warning = "第 " + (j + 1) + " 个航点未到达，已保留剩余路径";
          if (s.note === "Arm extension limit") warning = "已到伸展边界，向俯视图上方收短蓝线";
          if (s.note === "Stopped") warning = "已停止，可修改剩余路径";
          if (s.note === "Elbow recovery blocked") warning = "屈肘受阻，请先检查夹爪周围";
        }
        pendingRoute = null;
      }
    }
    $("info").textContent =
      {
        OK: "已完成上一步操作。",
        Moving: "正在跟踪航点",
        Stopped: "已停止",
        "Rotation timed out": "转腕超时，请检查当前姿态。",
        "Rotation stalled": "转角未继续减小，已停止转腕。",
        "Anchor changed": "夹爪中心偏移过大，已停止转腕。",
        "Rotation blocked": "旋转受阻，试试减小步长或抬高夹爪",
        "Target blocked or unreachable": "受阻或不可达，请调整路径",
        "Outside workspace": "超出工作空间",
      }[s.note] ||
      s.note ||
      "先确定水平位置，再从侧视图选择高度。";
  }
  if (s.busy) {
    if (!drawFrame)
      drawFrame = requestAnimationFrame(() => {
        drawFrame = 0;
        render();
      });
  } else render();
}
let aimSent = 0;
async function send(cmd, spec) {
  if (
    !rgb &&
    (!liveRenderer || liveRenderer.views.some((v) => v.gl.isContextLost())) &&
    Date.now() - lastFallback > 30000 &&
    cmd !== "stop"
  ) {
    lastFallback = Date.now();
    fetch("/fallback").catch(() => {});
  }
  if (!state || !online || ((sending || state.busy) && cmd !== "stop")) return;
  if (cmd === "move" && mode === 2) {
    if (active || turnAmount || !pairReady()) return;
    const a = previewAim(sight);
    if (!a?.basis || aimDone || checkPivot(a)?.blocked || Math.hypot(...sub(state.pos, sight[0])) > 0.003)
      return;
    spec = { origin: a.origin, point: a.point, roll: a.roll, axis: "z" };
    cmd = "pivot";
    aimSent = state.version;
  }
  const pending = ["pivot", "rotate"].includes(cmd) ? spec : path;
  if (cmd === "move") {
    if ((!mode && strokes.length !== 2) || active || !path.length) return;
    pendingRoute = copy(path);
  }
  target = cmd === "move" ? pending.at(-1) : null;
  if (cmd !== "stop") sending = true;
  if (liveRenderer) clearTimeout(frameTimer);
  if (aimSent || cmd === "rotate" || (mode && ["close", "open"].includes(cmd))) {
    halt();
    render();
  } else clearAll();
  $("info").textContent = target ? "橙圈为目标，白圈为实测位置，可继续点选下一目标" : "已发送指令";
  const v = state.version;
  try {
    let r = await fetch("/action", {
      method: "POST",
      headers: { "X-Arm": "1", "X-View": "side15" },
      body: JSON.stringify({ cmd, path: pending, version: v }),
    });
    if (!r.ok) throw Error();
  } catch {
    requestFrame();
    aimSent = 0;
    sending = false;
    target = null;
    if (pendingRoute) {
      route = pendingRoute;
      if (!mode) strokes = [[project(route.at(-1), 0)], [project(route.at(-1), 1)]];
    }
    pendingRoute = null;
    render();
    $("info").textContent = "状态已变化，请重新操作";
  }
}
for (let id of ["go", "open", "close", "demo", "stop", "reset"])
  $(id).onclick = () => send(id === "go" ? "move" : id);

function togglePanel() {
  const aside = $("inspector");
  aside.hidden = !aside.hidden;
  $("panel").setAttribute("aria-expanded", !aside.hidden);
  if (!aside.hidden && matchMedia("(max-width:1000px)").matches) aside.scrollIntoView({ block: "nearest" });
}
$("panel").onclick = togglePanel;
$("help").onclick = () => $("tips").showModal();
$("dismiss").onclick = () => $("tips").close();
for (let z of document.querySelectorAll(".zoom")) {
  const title = z.title;
  z.onclick = () => {
    const large = z.parentElement.classList.toggle("large");
    z.setAttribute("aria-label", (z.title = large ? "缩小画面" : title));
    z.innerHTML = large ? icons.X : icons.Maximize2;
    if (!large) z.focus({ preventScroll: true });
  };
}
document.addEventListener(
  "click",
  (e) => {
    const big = document.querySelector("article.large");
    if (big && !big.contains(e.target)) {
      e.preventDefault();
      big.querySelector(".zoom").click();
      e.stopPropagation();
    }
  },
  true,
);
document.addEventListener("keydown", (e) => {
  if ($("tips").open) {
    if (e.key === "Escape" && (state?.busy || sending)) send("stop");
    return;
  }
  const zoom = document.querySelector("article.large .zoom");
  if (e.key === "Escape") {
    if (zoom) zoom.click();
    else if (mode === 2 && !active && draftB && !state?.busy && !sending) {
      resetAim(sight[0]);
      render();
    }
    if (state?.busy || sending) send("stop");
    else if (active || previewFrame) editCancel();
  }
  if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === "b") {
    e.preventDefault();
    togglePanel();
  }
  if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === "z") {
    e.preventDefault();
    $("undo").click();
  }
  if (e.key === "Enter" && e.target === document.body) $("go").click();
});
for (let id of ["go", "open", "close", "demo", "reset", "clear", "undo"]) $(id).disabled = true;

connect();

// Optional pointer halo for GUI screen recordings. It receives no input.
if (new URLSearchParams(location.search).has("present")) {
  const halo = document.createElement("div");
  halo.id = "halo";
  halo.setAttribute("aria-hidden", "true");
  document.body.append(halo);
  function mark(e) {
    halo.style.transform = "translate3d(" + e.clientX + "px," + e.clientY + "px,0)";
  }
  document.addEventListener("pointermove", mark, { passive: true });
  document.addEventListener(
    "pointerdown",
    (e) => {
      mark(e);
      halo.classList.add("down");
      halo.animate([{ opacity: 0.6 }, { opacity: 1 }], { duration: 180 });
    },
    { passive: true },
  );
  for (const k of ["pointerup", "pointercancel"])
    document.addEventListener(k, () => halo.classList.remove("down"), { passive: true });
}
