// SPDX-License-Identifier: GPL-3.0-only
const { chromium } = require("playwright"),
  fs = require("fs");
(async () => {
  fs.mkdirSync(".tmp/gui", { recursive: true });
  const name = ".tmp/gui/drawer",
    record = true,
    w = 1600,
    h = 1000;
  const browser = await chromium.launch({ args: ["--enable-gpu"] });
  const c = await browser.newContext({
    viewport: { width: w, height: h },
    deviceScaleFactor: 1,
    colorScheme: "dark",
  });
  try {
    const p = await c.newPage();
    p.setDefaultTimeout(8000);
    p.on("pageerror", (e) => console.error("ERROR", e.message));
    const start = Date.now(),
      stamp = (...v) =>
        console.log(((Date.now() - start) / 1000).toFixed(2), ...v);
    await p.goto(
      "http://127.0.0.1:" + (process.env.PORT || 8805) + "/?present=1&stats=1",
      { waitUntil: "domcontentloaded" },
    );
    const wait = (ms) => p.waitForTimeout(ms),
      el = (id) => p.locator("#" + id),
      txt = async (id) => (await el(id).innerText()).trim();
    const ready = async () => {
      await p
        .getByText(/^(仿真在线|任务成功)$/)
        .first()
        .waitFor({ timeout: 95000 });
      await wait(105);
    };
    await ready();
    let x = 850,
      y = 90;
    const move = async (a, b, t = 400) => {
      let n = record ? Math.max(1, Math.round(t / 30)) : 1;
      for (let j = 1; j <= n; j++) {
        let z = j / n;
        z = z * z * (3 - 2 * z);
        await p.mouse.move(x + (a - x) * z, y + (b - y) * z);
        if (n > 1) await wait(16);
      }
      x = a;
      y = b;
    };
    const pos = async (id, u = 0.5, v = 0.5) => {
      let r = await el(id).boundingBox();
      if (!r) throw Error("missing " + id);
      return [r.x + u * r.width, r.y + v * r.height];
    };
    const click = async (id, u, v) => {
      if (typeof id === "string") {
        if (await el(id).isDisabled()) throw Error("disabled " + id);
        await move(...(await pos(id, u, v)));
      } else await move(id, u);
      await wait(record ? 92 : 35);
      await p.mouse.down();
      await wait(record ? 64 : 20);
      await p.mouse.up();
      await wait(record ? 135 : 140);
    };
    const shot = async (label) => {
      await wait(70);
      await p.screenshot({ path: name + "-" + label + ".png" });
    };
    const info = async () =>
      stamp(
        await txt("status"),
        await txt("hint"),
        await txt("info"),
        await txt("goal"),
        await txt("frameStats"),
      );
    const run = async (id = "go") => {
      stamp("press", id);
      await click(id);
      await wait(260);
      await ready();
      await info();
    };
    const toggleGrip = async (a, b, expected) => {
      await move(a, b, 220);
      await wait(140);
      stamp("double", a, b);
      await p.mouse.dblclick(a, b, { delay: 75 });
      await wait(290);
      await ready();
      await info();
      await shot(expected);
      if (!(await txt("grip")).includes(expected))
        throw Error("double failed " + (await txt("grip")));
    };
    await run("reset");
    await move(720, 118);
    await wait(500);
    stamp("BEGIN");
    await wait(950);
    const done = async () => {
      await wait(230);
      await ready();
      await info();
    };
    async function checkAngle() {
      const match = /方向误差 ([0-9.]+)°/.exec(await txt("hint"));
      if (!match || +match[1] > 0.15) throw Error("Unexpected pivot error");
    }
    const turn = async (a, b) => {
      await move(a, b);
      await wait(200);
      stamp("turn", a, b);
      await p.mouse.dblclick(a, b, { delay: 65 });
      await wait(250);
      await ready();
      await info();
    };
    await click("auto");
    await click(294, 514);
    await click(897, 445);
    await done();
    await click("aimTab");
    await shot("dial");
    await turn(212, 515);
    await checkAngle();
    await shot("rot");
    await click("point");
    await click(220, 507);
    await click(810, 520);
    await done();
    await shot("approach");
    await click(132, 505);
    await click("level");
    await done();
    await shot("handle");
    stamp("handle");
    await toggleGrip(711, 520, "夹紧");
    await shot("grip");
    await click(235, 505);
    await click("level");
    await done();
    await shot("pull");
    await toggleGrip(831, 520, "松开");
    await click(328, 505);
    await click("level");
    await done();
    await click(934, 425);
    await done();
    await click("aimTab");
    await shot("backdial");
    stamp("dial");
    await turn(328, 509);
    await checkAngle();
    await shot("corrected");
    stamp("cheese");
    await click("point");
    await click(355, 437);
    await click(960, 488);
    await done();
    await click(960, 585);
    await done();
    await shot("reach");
    await toggleGrip(960, 585, "夹紧");
    await click(960, 343);
    await done();
    await move(753, 135);
    await shot("lift");
    stamp("transfer");
    await click(146, 505);
    await click("level");
    await done();
    await move(760, 118);
    await shot("over");
    stamp("release");
    await click(756, 391);
    await done();
    await shot("drop");
    await toggleGrip(756, 391, "松开");
    await shot("released");
    await click(756, 322);
    await done();
    await click(412, 364);
    await click("level");
    await done();
    await move(770, 108);
    await shot("result");
    await wait(2600);
    stamp("END");
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
