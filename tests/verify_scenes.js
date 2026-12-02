// Solver-level numeric checks against analytic solutions (no DOM needed).
"use strict";

global.window = {};
require("../engine.js");
const E = window.OptiEngine;

let failures = 0;
function check(label, actual, expected, tolerance) {
  const ok = Math.abs(actual - expected) <= tolerance;
  if (!ok) failures += 1;
  console.log(`${ok ? "ok  " : "FAIL"} ${label}: ${actual.toFixed(3)} (expect ${expected.toFixed(3)} ±${tolerance})`);
}

// spring: x0=1.4, v0=0, k=1.2 → x(t) = 1.4·cos(√1.2·t)
{
  const solver = new E.SpringSolver();
  const r = solver.solve({ x: 1.4, v: 0 }, { stiffness: 1.2, mass: 1 }, null);
  const omega = Math.sqrt(1.2);
  check("spring x(0.8s)", r.trajectory[16].x, 1.4 * Math.cos(omega * 0.8), 0.08);
}

// projectile: vy decreases by exactly g per second
{
  const solver = new E.ProjectileSolver();
  const r = solver.solve(
    { position: { x: 0, y: 0 }, velocity: { x: 5.16, y: 7.37 } },
    { gravity: 9.8 }, null,
  );
  check("projectile ay", (r.x[1] - 7.37) / 0.05, -9.8, 0.15);
  check("projectile ax", (r.x[0] - 5.16) / 0.05, 0, 0.02);
}

// collision: m1=1, m2=1.5 elastic exchange via paired contact force,
// integrated with the same substepping the page uses
{
  const solver = new E.CollisionSolver({});
  const st = { x1: 1.2, x2: 5.2, v1: 3.2, v2: 0 };
  let warm = null;
  const dt = 1 / 60;
  const sub = dt / 4;
  for (let f = 0; f < 360; f += 1) {
    for (let s = 0; s < 4; s += 1) {
      const r = solver.solve(st, { mass1: 1, mass2: 1.5, minGap: 0.7, stiffness: 260 }, warm);
      warm = r.x;
      st.v1 += ((r.x[0] - st.v1) / 0.05) * sub;
      st.v2 += ((r.x[1] - st.v2) / 0.05) * sub;
      st.x1 += st.v1 * sub;
      st.x2 += st.v2 * sub;
    }
  }
  check("collision v1", st.v1, -0.64, 0.1);
  check("collision v2", st.v2, 2.56, 0.1);
  check("collision momentum", st.v1 + 1.5 * st.v2, 3.2, 0.1);
  check("collision kinetic", 0.5 * st.v1 ** 2 + 0.75 * st.v2 ** 2, 5.12, 0.3);
}

// helix: z advances at v∥, in-plane speed stays v⊥
{
  const solver = new E.HelixSolver();
  const r = solver.solve(
    { position: { x: 1, y: 0, z: 0 }, velocity: { x: 0, y: 100, z: 80 } },
    { omega: 1.2 }, null,
  );
  check("helix z(0.5s)", r.trajectory[10].z, 40, 0.5);
  check("helix |v|", Math.hypot(r.x[0], r.x[1], r.x[2]), Math.hypot(100, 80), 1);
}

process.exit(failures ? 1 : 0);
