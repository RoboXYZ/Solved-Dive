// SPDX-License-Identifier: GPL-3.0-only
// Decode synchronized views and acknowledge only applied frames.
export function rgbReceiver(imgs, onFrame) {
  // Optional diagnostic counts applied frames, never raw socket messages.
  const meter = new URLSearchParams(location.search).has("stats")
    ? document.createElement("output")
    : null;
  if (meter) {
    meter.id = "frameStats";
    meter.style =
      "position:fixed;bottom:12px;left:32px;font:13px system-ui;color:#65bafa;pointer-events:none";
    document.body.append(meter);
  }
  let renderTimes = [];
  function frameMeter(moving) {
    if (!meter) return;
    if (moving) renderTimes.push(performance.now());
    if (!moving && renderTimes.length) {
      const duration = renderTimes.at(-1) - renderTimes[0];
      meter.textContent =
        renderTimes.length +
        " 帧 · " +
        (duration
          ? ((1000 * (renderTimes.length - 1)) / duration).toFixed(1)
          : "—") +
        " fps";
      renderTimes = [];
    }
  }
  let shown = 0;
  return async function receiveRGB(e) {
    const msg = JSON.parse(e.data),
      frames = msg.rgb.map((s) => {
        const im = new Image();
        im.src = "data:image/webp;base64," + s;
        return im;
      });
    delete msg.rgb;
    try {
      await Promise.all(frames.map((im) => im.decode()));
    } catch {
      return;
    }
    if (msg.version < shown) return;
    imgs.splice(0, 2, ...frames.slice(0, 2));
    let wide = document.getElementById("persp");
    if (wide.tagName === "IMG") {
      let canvas = document.createElement("canvas");
      canvas.id = "persp";
      canvas.width = frames[2].naturalWidth;
      canvas.height = frames[2].naturalHeight;
      canvas.setAttribute("aria-label", wide.alt);
      wide.replaceWith(canvas);
      wide = canvas;
    }
    wide.getContext("2d").drawImage(frames[2], 0, 0, wide.width, wide.height);
    shown = msg.version;
    if (msg.busy && e.lastEventId) {
      fetch("/ack", {
        method: "POST",
        headers: { "X-Arm": "1" },
        body: JSON.stringify({ stream: e.lastEventId, version: msg.version }),
      }).catch(() => {});
    }
    frameMeter(msg.busy);
    onFrame(msg);
  };
}
