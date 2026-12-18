// SPDX-License-Identifier: GPL-3.0-only
import { clamp } from "./projection.mjs";
const plus = (a, b) => a.map((v, i) => v + b[i]),
  sub = (a, b) => a.map((v, i) => v - b[i]),
  scale = (a, k) => a.map((v) => v * k);
const dot = (a, b) => a.reduce((v, x, i) => v + x * b[i], 0),
  cross = ([a, b, c], [x, y, z]) => [
    b * z - c * y,
    c * x - a * z,
    a * y - b * x,
  ];
const transpose = (a) => a[0].map((_, k) => a.map((r) => r[k])),
  mv = (m, v) => m.map((row) => dot(row, v)),
  mmul = (a, b) => transpose(transpose(b).map((v) => mv(a, v)));
function spin([x, y, z], r) {
  let c = Math.cos(r),
    s = Math.sin(r),
    d = 1 - c;
  return [
    [c + d * x * x, d * x * y - s * z, d * x * z + s * y],
    [d * y * x + s * z, c + d * y * y, d * y * z - s * x],
    [d * z * x - s * y, d * z * y + s * x, c + d * z * z],
  ];
}
function fk(model, q) {
  let R = [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
    t = [0, 0, 0],
    parts = [[R, t]],
    axes = [],
    anchors = [];
  for (let i = 0; i < 7; i++) {
    let a = model.anchors[i],
      o = plus(mv(R, a), t);
    axes.push(mv(R, model.axes[i]));
    anchors.push(o);
    R = mmul(R, spin(model.axes[i], q[i] - model.q[i]));
    t = sub(o, mv(R, a));
    parts.push([R, t]);
  }
  for (let i = 7; i < 9; i++)
    parts.push([R, plus(t, scale(mv(R, model.axes[i]), q[i] - model.q[i]))]);
  return {
    parts,
    axes,
    anchors,
    p: plus(mv(R, model.pos), t),
    B: mmul(R, model.basis),
  };
}
// Damped least squares with active joint limits. No writes to simulation state.
function inverse(model, p, B, seed, roll) {
  let q = seed.slice(),
    best,
    score = Infinity;
  for (let iter = 0; iter < 30; iter++) {
    let f = fk(model, q),
      dp = sub(p, f.p),
      r = mmul(B, transpose(f.B));
    let w = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    let angle = Math.acos(clamp((r[0][0] + r[1][1] + r[2][2] - 1) / 2, -1, 1));
    if (angle > Math.PI - 1e-6) {
      const k = [0, 1, 2].sort((i, j) => r[j][j] - r[i][i])[0];
      const axis = r.map((row, j) => row[k] + Number(j === k));
      const sign =
        Math.abs(roll) === 180
          ? dot(
              axis,
              B.map((row) => row[2]),
            ) * roll
          : dot(axis, w);
      w = scale(axis, sign < 0 ? -1 : 1);
    }
    let err = [
      ...dp,
      ...scale(w, (0.26 * angle) / Math.max(1e-10, Math.hypot(...w))),
    ];
    let loss = dot(err, err);
    if (loss < score) {
      best = f;
      best.joints = q.slice();
      score = loss;
    }
    if (loss < 0.000001) break;
    let J = f.axes.map((v, k) => [
      ...cross(v, sub(f.p, f.anchors[k])),
      ...scale(v, 0.26),
    ]);
    let A = J.map((v, i) => [
      ...J.map((u, j) => dot(v, u) + (i === j ? 0.0016 : 0)),
      dot(v, err),
    ]);
    for (let i = 0; i < 7; i++) {
      let a = A[i],
        inv = 1 / a[i];
      for (let j = i; j < 8; j++) a[j] *= inv;
      for (let k = 0; k < 7; k++)
        if (k !== i) {
          let m = A[k][i];
          for (let j = i; j < 8; j++) A[k][j] -= m * a[j];
        }
    }
    let s = 0.24 / Math.max(0.24, ...A.map((row) => Math.abs(row[7])));
    A.forEach(
      (row, k) => (q[k] = clamp(q[k] + row[7] * s, ...model.limits[k])),
    );
  }
  best.error = Math.sqrt(score);
  return best;
}

export { plus, sub, scale, dot, cross, transpose, mv, mmul, spin, inverse };
