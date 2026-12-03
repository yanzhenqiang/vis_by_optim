// 守卫战验证: 模拟指针放三个技能场, 跑 4 秒, 录制帧图元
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
for (const [id, props] of Object.entries({
  scaleInput: { value: "1" }, fieldInput: { value: "1" }, muInput: { value: "0.2" },
  forceInput: { value: "2" }, springKInput: { value: "1.2" }, massRatioInput: { value: "1.5" },
  gameEInput: { value: "4" }, gameBInput: { value: "1" }, stickSpeedInput: { value: "1" },
})) Object.assign(fakeElement(id), props);

let ops = [];
let path = null;
const ctx = {
  canvas: null, fillStyle: "#000", strokeStyle: "#000", lineWidth: 1,
  font: "", textAlign: "start", textBaseline: "alphabetic",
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
  "projectile", "spring", "collision", "helix", "stickman", "stickwar", "game", "tower"];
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
require("../stick.js");
require("../engine.js");
require("../physics.js");

tabs.find((t) => t.dataset.scene === "stickwar").click();

// 模拟指针: pointerdown 事件(放置技能场用 warSkill="B" 默认)
function pointer(type, x, y) {
  const evt = {
    clientX: x, clientY: y, pointerType: "touch", pointerId: 1, button: 0,
    preventDefault() {},
  };
  (canvas.listeners[type] || []).forEach((f) => f(evt));
}

const snapshots = [];
for (let i = 0; i < 240; i += 1) {
  simTime += 16.7;
  rafCallback(simTime);
  if (i === 30) pointer("pointerdown", 620, 300);   // B 磁场区
  if (i === 45) { /* 技能冷却中, 只能一个 */ }
  if (i === 90 || i === 180) snapshots.push(JSON.parse(JSON.stringify(ops)));
}

require("fs").writeFileSync(__dirname + "/out_war_frames.json", JSON.stringify(snapshots));
console.log("war frames:", snapshots.length, "ops last:", snapshots[1].length);
console.log("OK");
