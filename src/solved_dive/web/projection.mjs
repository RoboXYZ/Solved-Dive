// SPDX-License-Identifier: GPL-3.0-only
export const C = Math.cos(Math.PI / 12),
  S = Math.sin(Math.PI / 12),
  clamp = (v, a, b) => Math.max(a, Math.min(b, v));
// Fixed calibrated perspective cameras, 720 x 540 reference image, focal length 1620 px.
const D = 1.5;
function overhead([u, v], z) {
  const m = (1 - (z - 1.076) / D) / 1080;
  return [(v - 270) * m - 0.03, (u - 360) * m + 0.1, z];
}
function sideHeight(x, h) {
  const X = x + 0.03,
    b = (h - 270) / 1080;
  return 1.076 + (S * X - b * (1 - (C * X) / D)) / (C - (b * S) / D);
}
function triangulate([u, v], h) {
  const t = (v - 270) / 1080,
    b = (h - 270) / 1080;
  const Z =
    (t * S - b * (1 - (C * t) / D)) /
    (C + (S * t) / D + (b * ((C * t) / D - S)) / D);
  return overhead([u, v], clamp(1.076 + Z, 0.875, 1.32));
}
export { overhead, sideHeight, triangulate };
export function projection(rgb) {
  const project = ([x, y, z], i) => {
    if (rgb) {
      const X = x + 0.03,
        Z = z - 1.076,
        f = 1080 / (1 - (i ? C * X + S * Z : Z) / D);
      return [360 + f * (y - 0.1), 270 + f * (i ? S * X - C * Z : X)];
    }
    return [
      360 + 1080 * (y - 0.1),
      270 + 1080 * (i ? (x + 0.03) * S + (1.076 - z) * C : x + 0.03),
    ];
  };
  function solve([u, v], h) {
    if (rgb) return triangulate([u, v], h);
    return [
      (v - 270) / 1080 - 0.03,
      0.1 + (u - 360) / 1080,
      clamp(1.076 + (270 - h + S * (v - 270)) / (1080 * C), 0.875, 1.32),
    ];
  }
  function changeZ(p, h) {
    if (rgb) return [p[0], p[1], clamp(sideHeight(p[0], h), 0.875, 1.32)];
    return [p[0], p[1], solve(project(p, 0), h)[2]];
  }
  return { project, solve, changeZ };
}
