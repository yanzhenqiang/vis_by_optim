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
  "projectile", "spring", "collision", "helix", "tower"];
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
global.devicePixelRatio = 1;
global.addEventListener = () => {};
let rafCallback = null;
global.requestAnimationFrame = (cb) => { rafCallback = cb; };
global.performance = { now: () => simTime };

let simTime = 0;

require("./engine.js");
require("./physics.js");


function run(name, frames) {
  const tab = tabs.find((t) => t.dataset.scene === name);
  tab.click();
  for (let i = 0; i < frames; i += 1) { simTime += 16.7; rafCallback(simTime); }
  return (k) => fakeElement(`ro-${k}`).innerHTML.replace(/<em>.*<\/em>/, "");
}

let read = run("spring", 1);
console.log("spring start   x=", read("x"));
read = run("spring", 86);
console.log("spring T/4     x=", read("x"), "(expect ~0)  v=", read("v"), "(expect ~-1.53)");
read = run("spring", 86);
console.log("spring T/2     x=", read("x"), "(expect ~-1.4)");

read = run("collision", 300);
console.log("collision      v1=", read("v1"), "(expect -0.64) v2=", read("v2"), "(expect 2.56)  P=", read("P"), "K=", read("K"));

read = run("projectile", 30);
console.log("projectile     vx=", read("vx"), "(expect 5.16) vy=", read("vy"), "y=", read("y"));
read = run("projectile", 40);
console.log("projectile+40  vy=", read("vy"), "y=", read("y"));

read = run("helix", 200);
console.log("helix          r=", read("r"), "(expect ~1.04) T=", read("T"), "(expect 3.35) v||=", read("vp"));
