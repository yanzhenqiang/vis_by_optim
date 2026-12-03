// Headless smoke test: mock just enough DOM/Canvas to run every scene's
// step+solve+build pipeline for a few hundred frames.
"use strict";

const registry = new Map();

function fakeElement(id) {
  if (registry.has(id)) return registry.get(id);
  const el = {
    id,
    value: "1",
    checked: true,
    textContent: "",
    innerHTML: "",
    disabled: false,
    style: {},
    classList: { toggle() {}, add() {}, remove() {} },
    listeners: {},
    addEventListener(type, fn) { (this.listeners[type] ??= []).push(fn); },
    setAttribute() {},
    click() { (this.listeners.click || []).forEach((f) => f({ target: this })); },
  };
  registry.set(id, el);
  return el;
}

// input defaults
const defaults = {
  scaleInput: { value: "1" },
  fieldInput: { value: "1" },
  muInput: { value: "0.2" },
  forceInput: { value: "2" },
  springKInput: { value: "1.2" },
  massRatioInput: { value: "1.5" },
  gameEInput: { value: "4" },
  gameBInput: { value: "1" },
  stickSpeedInput: { value: "1" },
  wedgeMuFaceInput: { value: "0" },
  wedgeMuGroundInput: { value: "0.15" },
  atwoodRatioInput: { value: "1.5" },
};
for (const [id, props] of Object.entries(defaults)) Object.assign(fakeElement(id), props);

const ctx = new Proxy({}, {
  get(target, prop) {
    if (prop === "canvas") return canvas;
    if (!(prop in target)) target[prop] = typeof prop === "string" ? () => {} : undefined;
    return target[prop];
  },
  set(target, prop, value) { target[prop] = value; return true; },
});

const canvas = fakeElement("physicsCanvas");
canvas.width = 960;
canvas.height = 600;
canvas.getContext = () => ctx;
canvas.getBoundingClientRect = () => ({ left: 0, top: 0, width: 960, height: 600 });
canvas.setPointerCapture = () => {};
canvas.releasePointerCapture = () => {};

const sceneNames = ["accel", "orbit", "field", "friction", "induction",
  "projectile", "spring", "collision", "helix", "stickman", "stickwar", "wedge", "atwood", "game", "tower"];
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
global.performance = { now: () => simTime };

let simTime = 0;

global.katex = { render() {} };
require("../stick.js");
require("../engine.js");
require("../physics.js");

const scenes = process.argv[2] ? [process.argv[2]] : sceneNames;
let failures = 0;

for (const name of scenes) {
  const tab = tabs.find((t) => t.dataset.scene === name);
  try {
    tab.click(); // switchScene
    for (let i = 0; i < 400; i += 1) {
      simTime += 16.7;
      rafCallback(simTime);
    }
    const t = fakeElement("ro-t").innerHTML;
    const solve = fakeElement("solveTime").textContent;
    console.log(`${name.padEnd(11)} OK   t=${t.padEnd(12)} ${solve}`);
  } catch (error) {
    failures += 1;
    console.log(`${name.padEnd(11)} FAIL ${error.message}`);
    console.log(error.stack.split("\n").slice(1, 4).join("\n"));
  }
}
process.exit(failures ? 1 : 0);
