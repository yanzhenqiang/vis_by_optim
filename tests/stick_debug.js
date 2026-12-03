// Stickman scene deep-check: numeric pose assertions + record the real canvas
// draw ops of a frame, dump to JSON for offline rasterization (render_ops.py).
"use strict";

const registry = new Map();
function fakeElement(id) {
  if (registry.has(id)) return registry.get(id);
  const el = {
    id, value: "1", checked: true, textContent: "", innerHTML: "",
    disabled: false, style: {},
    classList: { toggle() {}, add() {}, remove() {} },
    dataset: {},
    listeners: {},
    addEventListener(t, f) { (this.listeners[t] ??= []).push(f); },
    setAttribute() {},
    click() { (this.listeners.click || []).forEach((f) => f({ target: this })); },
  };
  registry.set(id, el);
  return el;
}
Object.assign(fakeElement("scaleInput"), { value: "1" });
Object.assign(fakeElement("fieldInput"), { value: "1" });
Object.assign(fakeElement("muInput"), { value: "0.2" });
Object.assign(fakeElement("forceInput"), { value: "2" });
Object.assign(fakeElement("springKInput"), { value: "1.2" });
Object.assign(fakeElement("massRatioInput"), { value: "1.5" });
Object.assign(fakeElement("gameEInput"), { value: "4" });
Object.assign(fakeElement("gameBInput"), { value: "1" });
Object.assign(fakeElement("stickSpeedInput"), { value: "1" });
Object.assign(fakeElement("stickWaveInput"), { checked: false });

// 录制型 2D 上下文:把每一帧的图元存下来
let ops = [];
let path = null;
const ctx = {
  canvas: null,
  fillStyle: "#000", strokeStyle: "#000", lineWidth: 1, font: "", textAlign: "start", textBaseline: "alphabetic",
  setTransform() {}, clearRect() { ops = []; },
  beginPath() { path = []; },
  moveTo(x, y) { path.push(["M", x, y]); },
  lineTo(x, y) { path.push(["L", x, y]); },
  arc(x, y, r) { path.push(["A", x, y, r]); },
  closePath() {},
  stroke() { ops.push({ t: "path", d: path, style: ctx.strokeStyle, w: ctx.lineWidth }); path = null; },
  fill() { ops.push({ t: "fillpath", d: path, style: ctx.fillStyle }); path = null; },
  fillRect(x, y, w, h) { ops.push({ t: "rect", x, y, w, h, style: ctx.fillStyle, fill: true }); },
  strokeRect(x, y, w, h) { ops.push({ t: "rect", x, y, w, h, style: ctx.strokeStyle, fill: false }); },
  fillText(text, x, y) { ops.push({ t: "text", text, x, y, style: ctx.fillStyle }); },
  setLineDash() {},
};
const canvas = fakeElement("physicsCanvas");
canvas.width = 960;
canvas.height = 600;
canvas.getContext = () => ctx;
canvas.getBoundingClientRect = () => ({ left: 0, top: 0, width: 960, height: 600 });
canvas.setPointerCapture = () => {};
canvas.releasePointerCapture = () => {};
ctx.canvas = canvas;

const sceneNames = ["accel", "orbit", "field", "friction", "induction",
  "projectile", "spring", "collision", "helix", "stickman", "game", "tower"];
const tabs = sceneNames.map((name) => {
  const tab = fakeElement(`tab-${name}`);
  tab.dataset = { scene: name };
  return tab;
});

global.document = {
  getElementById: (id) => fakeElement(id),
  querySelectorAll: (sel) => (sel === ".scene-tab" ? tabs : []),
  querySelector: () => fakeElement("live-status"),
};
global.window = global;
global.location = { search: "" };
global.devicePixelRatio = 1;
global.addEventListener = () => {};
let rafCallback = null;
global.requestAnimationFrame = (cb) => { rafCallback = cb; };
let simTime = 0;
global.performance = { now: () => simTime };
global.katex = { render() {} };

require("../engine.js");
require("../physics.js");

tabs.find((t) => t.dataset.scene === "stickman").click();

// 跑 4 秒,期间抓 3 个采样帧的图元
const snapshots = [];
for (let i = 0; i < 240; i += 1) {
  simTime += 16.7;
  rafCallback(simTime);
  if (i === 60 || i === 150 || i === 239) snapshots.push(JSON.parse(JSON.stringify(ops)));
}

// 从录制的图元里反推火柴人姿态(bone 线段的 id 在物理层不可见,
// 直接断言图元数量与坐标范围即可;骨长在 verify_scenes 级另测)
const fs = require("fs");
fs.writeFileSync(__dirname + "/out_stick_frames.json", JSON.stringify(snapshots));

// 数值层面:scene 状态不可达,但可以用图元坐标验证:最后一帧应包含
// 10 根骨头(躯干+四肢),坐标都在画布内,头部是圆
const last = snapshots[2];
const lines = last.filter((o) => o.t === "path" && o.d && o.d.length === 2);
const circles = last.filter((o) => o.t === "path" && o.d && o.d[0] && o.d[0][0] === "A");
const inCanvas = (x, y) => x >= -5 && x <= 965 && y >= -5 && y <= 605;
const boneLines = lines.filter((o) => {
  const [, x1, y1] = o.d[0];
  const [, x2, y2] = o.d[1];
  const len = Math.hypot(x2 - x1, y2 - y1);
  return len > 15 && len < 60 && inCanvas(x1, y1) && inCanvas(x2, y2);
});
console.log(`frames dumped: ${snapshots.length}`);
console.log(`last frame: ${last.length} ops, ${boneLines.length} bone-like segments, ${circles.length} circles`);
if (boneLines.length < 8) {
  console.log("FAIL: 骨头线段不足,火柴人没画出来");
  process.exit(1);
}
const ys = boneLines.flatMap((o) => [o.d[0][2], o.d[1][2]]);
console.log(`bone y range: ${Math.min(...ys).toFixed(0)} .. ${Math.max(...ys).toFixed(0)} (地面 480)`);
console.log("OK");
