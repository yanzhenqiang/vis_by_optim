// 逐动作验证:动作关键帧 → 求解器姿态 → 骨架图元,输出 JSON 供 render_ops.py 重放
"use strict";
global.window = global;
require("../engine.js");
require("../stick.js");

const { StickmanSolver } = window.OptiEngine;
const { Player, ACTIONS } = window.StickActions;

const GROUND = 480;
const ROOT_X = 480;
const LEG = 84;
const solver = new StickmanSolver();

const BONES = [[0, 1], [1, 2], [1, 3], [3, 4], [1, 5], [5, 6], [0, 7], [7, 8], [0, 9], [9, 10]];

function bonesToOps(pose) {
  const ops = [];
  // 地面
  ops.push({ t: "path", d: [["M", 60, GROUND], ["L", 900, GROUND]], style: "#3a4854", w: 2 });
  for (const [a, b] of BONES) {
    ops.push({
      t: "path",
      d: [["M", pose[a * 2], pose[a * 2 + 1]], ["L", pose[b * 2], pose[b * 2 + 1]]],
      style: "rgba(232,238,243,.9)", w: 2,
    });
  }
  ops.push({ t: "path", d: [["A", pose[2 * 2], pose[2 * 2 + 1], 12]], style: "rgba(232,238,243,.9)", w: 2 });
  return ops;
}

function seed(pelvis) {
  return new Float64Array([
    pelvis.x, pelvis.y, pelvis.x, pelvis.y - 40, pelvis.x, pelvis.y - 72,
    pelvis.x - 4, pelvis.y + 2, pelvis.x - 6, pelvis.y + 40,
    pelvis.x + 4, pelvis.y + 2, pelvis.x + 6, pelvis.y + 40,
    pelvis.x + 4, pelvis.y + 42, pelvis.x - 20, GROUND,
    pelvis.x - 4, pelvis.y + 42, pelvis.x + 20, GROUND,
  ]);
}

const result = {};
const report = [];

for (const key of Object.keys(ACTIONS)) {
  const player = new Player(key === "attack" || key === "jump" || key === "hurt" ? "idle" : key);
  if (player.base === "idle" && key !== "idle") player.trigger(key);
  let pose = null;
  const frames = [];
  let maxFootPen = 0;   // 接触脚陷入地面深度
  let minBoneErr = 99;
  const dur = ACTIONS[key].dur + 0.4;
  for (let t = 0; t < dur; t += 1 / 60) {
    const { targets } = player.advance(1 / 60);
    const toWorld = (p) => ({ x: ROOT_X + p[0], y: GROUND + p[1] });
    const rawL = toWorld(targets.footL);
    const rawR = toWorld(targets.footR);
    const contactL = rawL.y >= GROUND - 1;
    const contactR = rawR.y >= GROUND - 1;
    const footL = { x: rawL.x, y: contactL ? GROUND : rawL.y, contact: contactL };
    const footR = { x: rawR.x, y: contactR ? GROUND : rawR.y, contact: contactR };
    const pelvisRaw = toWorld(targets.pelvis);
    let pelvisY = pelvisRaw.y;
    if (contactL || contactR) {
      const spread = Math.max(contactL ? Math.abs(footL.x - pelvisRaw.x) : 0,
        contactR ? Math.abs(footR.x - pelvisRaw.x) : 0);
      pelvisY = Math.max(pelvisY, GROUND - Math.sqrt(Math.max(LEG * LEG - spread * spread, 900)));
    }
    const contactXs = [contactL ? footL.x : null, contactR ? footR.x : null].filter((v) => v !== null);
    const solved = solver.solve({
      footL, footR,
      pelvis: { x: pelvisRaw.x, y: pelvisY },
      handL: toWorld(targets.handL),
      handR: toWorld(targets.handR),
      supportX: contactXs.length ? contactXs.reduce((a, b) => a + b) / contactXs.length : pelvisRaw.x,
      forward: 1,
      seed: pose || seed({ x: pelvisRaw.x, y: pelvisY }),
    }, pose);
    pose = solved.x;
    // 骨长误差
    for (const [a, b] of BONES) {
      const len = Math.hypot(pose[a * 2] - pose[b * 2], pose[a * 2 + 1] - pose[b * 2 + 1]);
      minBoneErr = Math.min(minBoneErr, Math.abs(len - [40, 32, 30, 26, 30, 26, 42, 42, 42, 42][BONES.indexOf([a, b])]));
    }
    if (contactL) maxFootPen = Math.max(maxFootPen, Math.abs(pose[8 * 2 + 1] - GROUND));
    if (contactR) maxFootPen = Math.max(maxFootPen, Math.abs(pose[10 * 2 + 1] - GROUND));
    frames.push(bonesToOps(pose));
  }
  // 取动作中段两帧
  result[key] = [frames[Math.floor(frames.length * 0.35)], frames[Math.floor(frames.length * 0.75)]];
  report.push(`${key.padEnd(7)} 脚贴地误差=${maxFootPen.toFixed(1)}px`);
}

require("fs").writeFileSync(__dirname + "/out_actions.json", JSON.stringify(result));
console.log(report.join("\n"));
console.log("frames written");
