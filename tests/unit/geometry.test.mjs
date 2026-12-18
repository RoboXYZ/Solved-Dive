// SPDX-License-Identifier: GPL-3.0-only
import test from "node:test";
import assert from "node:assert/strict";
import { projection } from "../../src/solved_dive/web/projection.mjs";
import { strokesFor } from "../../src/solved_dive/web/trajectory.mjs";

function near(actual, expected) {
  assert.equal(actual.length, expected.length);
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-9, actual.join(", ")));
}

for (const rgb of [true, false]) {
  const mode = rgb ? "RGB" : "depth";
  const views = projection(rgb);
  const { project, solve, changeZ } = views;
  const { drawXY, drawSide } = strokesFor(rgb, views);
  const start = [0.04, 0.057, 1.101];
  const end = [-0.046, 0.126, 0.911];

  test(mode + " reconstructs 3D waypoints from two camera picks", () => {
    for (const p of [start, end, [-0.1, 0.03, 1.22]]) {
      near(solve(project(p, 0), project(p, 1)[1]), p);
      const lifted = [p[0], p[1], 1.17];
      near(changeZ(p, project(lifted, 1)[1]), lifted);
    }
  });

  test(mode + " keeps the gripper fixed at the start of both strokes", () => {
    const horizontal = [end[0], end[1], start[2]];
    const base = drawXY([project(start, 0), project(horizontal, 0)], [], start);
    near(base[0], start);
    near(base.at(-1), horizontal);
    const path = drawSide([project(start, 1), project(end, 1)], base, start);
    near(path[0], start);
    near(path.at(-1), end);
    assert.ok(path.flat().every(Number.isFinite));
  });
}

import { createDial } from "../../src/solved_dive/web/dial.mjs";

test("dial center points down and the rim points sideways at a fixed anchor", () => {
  const start = [-0.03, 0.1, 1.076];
  const dial = createDial(
    projection(true).project,
    () => start,
    () => [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, -1],
    ],
  );
  const { x, y, r } = dial.discGeometry();
  const down = dial.discTarget([x, y]);
  assert.ok(down[2] < start[2]);
  near(down.slice(0, 2), start.slice(0, 2));
  const right = dial.discTarget([x + r, y]);
  near([right[0], right[2]], [start[0], start[2]]);
  assert.ok(right[1] > start[1]);
  assert.equal(dial.ringZone([x + r + 36, y]), "ring");
  near(start, [-0.03, 0.1, 1.076]);
});
