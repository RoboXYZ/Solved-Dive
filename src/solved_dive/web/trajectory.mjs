// SPDX-License-Identifier: GPL-3.0-only
import { clamp, overhead } from "./projection.mjs";
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
function sample(line, n) {
  let s = [0];
  for (let i = 1; i < line.length; i++)
    s.push(s[i - 1] + dist(line[i], line[i - 1]));
  let j = 1;
  return Array.from({ length: n }, (_, k) => {
    let d = (k * s.at(-1)) / (n - 1);
    while (j < s.length - 1 && s[j] < d) j++;
    let t = (d - s[j - 1]) / (s[j] - s[j - 1] || 1);
    return line[j - 1].map((v, i) => v + t * (line[j][i] - v));
  });
}
function atIndex(a, k) {
  k = clamp(k, 0, a.length - 1);
  const i = Math.floor(k),
    j = Math.min(i + 1, a.length - 1);
  return a[i].map((v, d) => v + (a[j][d] - v) * (k - i));
}
export { dist, sample, atIndex };
export function strokesFor(rgb, { project, changeZ }) {
  function drawXY(line, base, origin) {
    const n = base.length || 33;
    let xy = sample(line, n);
    if (rgb)
      return xy.map((p, i) =>
        i ? overhead(p, base[i]?.[2] ?? origin[2]) : origin.slice(),
      );
    return xy.map(([x, y], i) =>
      i
        ? [
            (y - 270) / 1080 - 0.03,
            0.1 + (x - 360) / 1080,
            base[i]?.[2] ?? origin[2],
          ]
        : origin.slice(),
    );
  }
  // Match the side stroke to the shared horizontal coordinate. Vertical strokes
  // can pause XY motion. Use progress only when the projection is ambiguous.
  function drawSide(line, base, origin) {
    const side = sample(line, 49),
      u = base.map((p) => project(p, 1)[0]);
    const span = Math.max(...u) - Math.min(...u),
      m = base.length - 1;
    if (span < 12)
      return side.map(([x, h], j) =>
        j ? changeZ(atIndex(base, (m * j) / 48), h) : origin.slice(),
      );
    let costs = u.map((_, i) => (i ? Infinity : 0)),
      prev = [];
    for (let j = 1; j < 49; j++) {
      let best = Infinity,
        idx = 0,
        back = [];
      costs = u.map((x, i) => {
        if (costs[i] < best) {
          best = costs[i];
          idx = i;
        }
        back.push(idx);
        return best + (x - side[j][0]) ** 2 + (10 * (i / m - j / 48)) ** 2;
      });
      prev.push(back);
    }
    let i = m,
      indices = [m];
    for (let j = 47; j >= 0; j--) {
      i = prev[j][i];
      indices.unshift(i);
    }
    let out = [origin.slice()];
    for (let j = 1; j <= 48; j++) {
      let a = indices[j - 1],
        b = indices[j];
      for (let k = a + 1; k < b; k++)
        out.push(
          changeZ(
            base[k],
            side[j - 1][1] +
              ((side[j][1] - side[j - 1][1]) * (k - a)) / (b - a),
          ),
        );
      out.push(changeZ(base[b], side[j][1]));
    }
    return out.length <= 100
      ? out
      : Array.from({ length: 81 }, (_, i) =>
          atIndex(out, (i * (out.length - 1)) / 80),
        );
  }
  return { drawXY, drawSide };
}
