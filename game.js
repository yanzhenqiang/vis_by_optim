(() => {
  "use strict";

  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
  const { MotionProblem, optimizeLayout, optimizePickup, optimizeLabels } = window.OptiEngine;
  const WIDTH = 960;
  const HEIGHT = 600;
  const canvas = document.getElementById("gameCanvas");
  const ctx = canvas.getContext("2d");
  const motionProblem = new MotionProblem({ horizon: 12, timeStep: 0.05 });

  const ui = {
    reset: document.getElementById("resetBtn"),
    pause: document.getElementById("pauseBtn"),
    auto: document.getElementById("autoInput"),
    plan: document.getElementById("planInput"),
    labels: document.getElementById("labelsInput"),
    speed: document.getElementById("speedInput"),
    speedValue: document.getElementById("speedValue"),
    constraint: document.getElementById("constraintInput"),
    constraintValue: document.getElementById("constraintValue"),
    status: document.getElementById("engineStatus"),
    statusWrap: document.querySelector(".live-status"),
    modeCaption: document.getElementById("modeCaption"),
    solveTime: document.getElementById("solveTime"),
    energy: {
      motion: document.getElementById("energyMotion"),
      constraints: document.getElementById("energyConstraints"),
      behavior: document.getElementById("energyBehavior"),
      game: document.getElementById("energyGame"),
      labels: document.getElementById("energyLabels"),
      layout: document.getElementById("energyLayout"),
    },
    bars: {
      motion: document.getElementById("barMotion"),
      constraints: document.getElementById("barConstraints"),
      behavior: document.getElementById("barBehavior"),
      game: document.getElementById("barGame"),
      labels: document.getElementById("barLabels"),
    },
  };

  const obstacleBlueprints = [
    { x: 302, y: 174, hw: 58, hh: 24 },
    { x: 500, y: 405, hw: 76, hh: 25 },
    { x: 694, y: 190, hw: 28, hh: 66 },
    { x: 188, y: 430, hw: 34, hh: 55 },
  ];

  const agentBlueprints = [
    { role: "player", x: 82, y: 290, radius: 11, cruiseSpeed: 78, maxSpeed: 108 },
    { role: "chaser", x: 866, y: 510, radius: 11, cruiseSpeed: 43, maxSpeed: 72 },
    { role: "chaser", x: 842, y: 84, radius: 10, cruiseSpeed: 47, maxSpeed: 75 },
    { role: "orbiter", x: 525, y: 530, radius: 10, cruiseSpeed: 50, maxSpeed: 78 },
  ];

  const pickupAnchors = [
    { x: 165, y: 96 },
    { x: 462, y: 105 },
    { x: 815, y: 405 },
    { x: 408, y: 292 },
    { x: 808, y: 535 },
  ];

  const hudItems = [
    { id: "mode", w: 154, h: 34, anchorX: 95, anchorY: 31 },
    { id: "time", w: 112, h: 34, anchorX: 540, anchorY: 31 },
    { id: "lives", w: 112, h: 34, anchorX: 685, anchorY: 31 },
    { id: "score", w: 120, h: 34, anchorX: 846, anchorY: 31 },
  ];

  let agents = [];
  let obstacles = [];
  let pickups = [];
  let warmStart = null;
  let solution = null;
  let layout = null;
  let running = true;
  let gameOver = false;
  let score = 0;
  let lives = 3;
  let elapsed = 0;
  let invulnerable = 0;
  let solveMilliseconds = 0;
  let lastDirection = { x: 1, y: 0 };
  let trail = [];
  let trailClock = 0;
  let labelLayout = null;
  let labelScene = null;
  let labelWarmStart = null;
  const keys = new Set();

  function normalized(x, y, fallback = { x: 1, y: 0 }) {
    const length = Math.hypot(x, y);
    if (length < 1e-6) return { ...fallback };
    return { x: x / length, y: y / length };
  }

  function createAgents() {
    return agentBlueprints.map((blueprint) => ({
      role: blueprint.role,
      position: { x: blueprint.x, y: blueprint.y },
      velocity: { x: 0, y: 0 },
      desired: { x: 0, y: 0 },
      radius: blueprint.radius,
      cruiseSpeed: blueprint.cruiseSpeed,
      maxSpeed: blueprint.maxSpeed,
    }));
  }

  function updateLayout() {
    layout = optimizeLayout(hudItems, WIDTH, HEIGHT);
    ui.energy.layout.value = layout.energy.toFixed(2);
  }

  function resetAgentPositions() {
    const fresh = createAgents();
    agents.forEach((agent, index) => {
      agent.position = fresh[index].position;
      agent.velocity = fresh[index].velocity;
      agent.desired = fresh[index].desired;
    });
    warmStart = null;
    solution = null;
    trail = [];
    invulnerable = 1.4;
  }

  function resetGame() {
    agents = createAgents();
    // Obstacle shape primitives (width/height) are declared; only their placement
    // is solved, so even the arrangement of shapes is an optimization object.
    const solvedObstacles = optimizeLayout(
      obstacleBlueprints.map((obstacle, index) => ({
        id: `obstacle-${index}`,
        w: obstacle.hw * 2,
        h: obstacle.hh * 2,
        anchorX: obstacle.x,
        anchorY: obstacle.y,
      })),
      WIDTH,
      HEIGHT,
    );
    obstacles = solvedObstacles.positions.map((item) => ({
      x: item.x,
      y: item.y,
      hw: item.w / 2,
      hh: item.h / 2,
    }));
    pickups = [];
    pickupAnchors.forEach((anchor) => {
      const position = optimizePickup(anchor, obstacles, agents, pickups, WIDTH, HEIGHT);
      pickups.push({ position, radius: 7 });
    });
    warmStart = null;
    labelWarmStart = null;
    solution = null;
    score = 0;
    lives = 3;
    elapsed = 0;
    invulnerable = 1.2;
    trail = [];
    trailClock = 0;
    gameOver = false;
    running = true;
    lastDirection = { x: 1, y: 0 };
    updateDesiredVelocities();
    updateLayout();
    updateInterfaceState();
    updateEnergy({ motion: 0, constraints: 0, behavior: 0, game: 0, labels: 0 });
  }

  function nearestPickup(position) {
    let nearest = null;
    let nearestDistance = Infinity;
    for (const pickup of pickups) {
      const distance = Math.hypot(pickup.position.x - position.x, pickup.position.y - position.y);
      if (distance < nearestDistance) {
        nearestDistance = distance;
        nearest = pickup;
      }
    }
    return nearest;
  }

  function updateDesiredVelocities() {
    if (!agents.length) return;
    const player = agents[0];
    const speed = Number(ui.speed.value);
    player.cruiseSpeed = speed;
    player.maxSpeed = Math.max(102, speed * 1.35);

    if (ui.auto.checked) {
      const target = nearestPickup(player.position);
      if (target) {
        const direction = normalized(target.position.x - player.position.x, target.position.y - player.position.y, lastDirection);
        lastDirection = direction;
      }
    } else {
      const left = keys.has("arrowleft") || keys.has("a");
      const right = keys.has("arrowright") || keys.has("d");
      const up = keys.has("arrowup") || keys.has("w");
      const down = keys.has("arrowdown") || keys.has("s");
      const x = Number(right) - Number(left);
      const y = Number(down) - Number(up);
      if (x !== 0 || y !== 0) lastDirection = normalized(x, y, lastDirection);
    }
    player.desired.x = lastDirection.x * speed;
    player.desired.y = lastDirection.y * speed;

    for (let i = 1; i < agents.length; i += 1) {
      const agent = agents[i];
      const dx = player.position.x - agent.position.x;
      const dy = player.position.y - agent.position.y;
      const direction = normalized(dx, dy);
      if (agent.role === "orbiter") {
        const distance = Math.hypot(dx, dy);
        const radial = Math.max(-0.5, Math.min(0.65, (distance - 145) / 130));
        agent.desired.x = (direction.x * radial - direction.y * 0.9) * agent.cruiseSpeed;
        agent.desired.y = (direction.y * radial + direction.x * 0.9) * agent.cruiseSpeed;
      } else {
        agent.desired.x = direction.x * agent.cruiseSpeed;
        agent.desired.y = direction.y * agent.cruiseSpeed;
      }
    }
  }

  function updateEnergy(parts) {
    for (const name of ["motion", "constraints", "behavior", "game", "labels"]) {
      const value = parts[name] || 0;
      ui.energy[name].value = value < 100 ? value.toFixed(2) : value.toFixed(0);
      const percentage = Math.min(100, Math.log1p(value) / Math.log1p(4000) * 100);
      ui.bars[name].style.width = `${percentage}%`;
    }
  }

  function updateInterfaceState() {
    ui.pause.textContent = gameOver ? "已结束" : running ? "暂停" : "继续";
    ui.pause.disabled = gameOver;
    ui.status.textContent = gameOver ? "GAME OVER" : running ? "OPTIMIZER LIVE" : "OPTIMIZER PAUSED";
    ui.statusWrap.classList.toggle("paused", !running || gameOver);
    ui.modeCaption.textContent = ui.auto.checked ? "AUTO NAVIGATION" : "MANUAL CONTROL";
  }

  function relocatePickup(pickup) {
    const anchor = {
      x: 45 + Math.random() * (WIDTH - 90),
      y: 72 + Math.random() * (HEIGHT - 115),
    };
    const others = pickups.filter((candidate) => candidate !== pickup);
    pickup.position = optimizePickup(anchor, obstacles, agents, others, WIDTH, HEIGHT);
  }

  function applyGameRules(dt) {
    elapsed += dt;
    invulnerable = Math.max(0, invulnerable - dt);
    const player = agents[0];

    for (const pickup of pickups) {
      const distance = Math.hypot(player.position.x - pickup.position.x, player.position.y - pickup.position.y);
      if (distance < player.radius + pickup.radius + 4) {
        score += 1;
        relocatePickup(pickup);
      }
    }

    if (invulnerable <= 0) {
      for (let i = 1; i < agents.length; i += 1) {
        const enemy = agents[i];
        const distance = Math.hypot(player.position.x - enemy.position.x, player.position.y - enemy.position.y);
        if (distance < player.radius + enemy.radius + 1) {
          lives -= 1;
          if (lives <= 0) {
            gameOver = true;
            updateInterfaceState();
          } else {
            resetAgentPositions();
          }
          break;
        }
      }
    }

    trailClock += dt;
    if (trailClock >= 0.025) {
      trail.push({ x: player.position.x, y: player.position.y });
      if (trail.length > 95) trail.shift();
      trailClock = 0;
    }
  }

  function drawGrid() {
    ctx.fillStyle = "#0b1117";
    ctx.fillRect(0, 0, WIDTH, HEIGHT);
    ctx.strokeStyle = "rgba(104, 132, 148, .065)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= WIDTH; x += 40) { ctx.moveTo(x, 0); ctx.lineTo(x, HEIGHT); }
    for (let y = 0; y <= HEIGHT; y += 40) { ctx.moveTo(0, y); ctx.lineTo(WIDTH, y); }
    ctx.stroke();
    ctx.strokeStyle = "rgba(126, 153, 169, .18)";
    ctx.strokeRect(14.5, 14.5, WIDTH - 29, HEIGHT - 29);
  }

  function drawTrail() {
    if (trail.length < 2) return;
    ctx.beginPath();
    ctx.moveTo(trail[0].x, trail[0].y);
    for (let i = 1; i < trail.length; i += 1) ctx.lineTo(trail[i].x, trail[i].y);
    ctx.strokeStyle = "rgba(99, 230, 212, .18)";
    ctx.lineWidth = 2;
    ctx.stroke();
  }

  function drawPlans() {
    if (!solution) return;
    solution.trajectories.forEach((points, agentIndex) => {
      const player = agentIndex === 0;
      ctx.beginPath();
      ctx.moveTo(points[0].x, points[0].y);
      for (let i = 1; i < points.length; i += 1) ctx.lineTo(points[i].x, points[i].y);
      ctx.strokeStyle = player ? "rgba(99, 230, 212, .42)" : "rgba(255, 120, 109, .14)";
      ctx.lineWidth = player ? 1.4 : 1;
      ctx.setLineDash(player ? [5, 6] : [2, 7]);
      ctx.stroke();
      ctx.setLineDash([]);
      if (player) {
        points.slice(1).forEach((point, index) => {
          ctx.globalAlpha = 0.18 + index / points.length * 0.5;
          ctx.fillStyle = "#63e6d4";
          ctx.fillRect(point.x - 1.5, point.y - 1.5, 3, 3);
        });
        ctx.globalAlpha = 1;
      }
    });
  }

  function drawArrow(x, y, vx, vy, color, dashed = false) {
    const endX = x + vx * 0.38;
    const endY = y + vy * 0.38;
    const angle = Math.atan2(vy, vx);
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(endX, endY);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.4;
    if (dashed) ctx.setLineDash([3, 4]);
    ctx.stroke();
    ctx.setLineDash([]);
    if (Math.hypot(vx, vy) < 1) return;
    ctx.beginPath();
    ctx.moveTo(endX, endY);
    ctx.lineTo(endX - 7 * Math.cos(angle - 0.48), endY - 7 * Math.sin(angle - 0.48));
    ctx.lineTo(endX - 7 * Math.cos(angle + 0.48), endY - 7 * Math.sin(angle + 0.48));
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  // Compute a target position for a label so its box clears the parent shape's
  // axis-aligned bounding box along the placement direction (L-infinity gap),
  // then let the optimizer trade that anchor against collisions with other shapes.
  function makeLabel(text, px, py, shapeHw, shapeHh, dx, dy, parentShapeIndex, color) {
    const w = Math.max(34, text.length * 5.7 + 12);
    const h = 18;
    const length = Math.hypot(dx, dy) || 1;
    const nx = dx / length;
    const ny = dy / length;
    const needX = Math.abs(nx) > 1e-3 ? (shapeHw + w / 2) / Math.abs(nx) : Infinity;
    const needY = Math.abs(ny) > 1e-3 ? (shapeHh + h / 2) / Math.abs(ny) : Infinity;
    const distance = Math.min(needX, needY) + 9;
    return {
      id: `${text}-${parentShapeIndex}`,
      text,
      w,
      h,
      color,
      parentShapeIndex,
      target: { x: px + nx * distance, y: py + ny * distance },
    };
  }

  // Build the full set of shapes that labels must avoid, plus a label attached to
  // every visible object. The label text and the shape primitive are declared;
  // only each label's (x, y) position is a decision variable.
  function buildLabelScene() {
    const shapes = [];
    const labels = [];

    obstacles.forEach((obstacle, index) => {
      shapes.push({ x: obstacle.x, y: obstacle.y, hw: obstacle.hw, hh: obstacle.hh });
      labels.push(makeLabel(
        `WALL-${String.fromCharCode(65 + index)}`,
        obstacle.x, obstacle.y, obstacle.hw, obstacle.hh,
        0, -1, shapes.length - 1, "#8fa3b2",
      ));
    });

    agents.forEach((agent, index) => {
      shapes.push({ x: agent.position.x, y: agent.position.y, hw: agent.radius, hh: agent.radius });
      const text = index === 0 ? "YOU" : agent.role === "orbiter" ? "ORBIT" : `CHASE-${index}`;
      const dir = index === 0 ? [-1, -1] : index === 1 ? [1, 1] : index === 2 ? [1, -1] : [-1, 1];
      const color = index === 0 ? "#63e6d4" : agent.role === "orbiter" ? "#ff9b78" : "#ff786d";
      labels.push(makeLabel(
        text, agent.position.x, agent.position.y, agent.radius, agent.radius,
        dir[0], dir[1], shapes.length - 1, color,
      ));
    });

    pickups.forEach((pickup, index) => {
      shapes.push({ x: pickup.position.x, y: pickup.position.y, hw: pickup.radius, hh: pickup.radius });
      labels.push(makeLabel(
        `C${index + 1}`, pickup.position.x, pickup.position.y, pickup.radius, pickup.radius,
        0, 1, shapes.length - 1, "#f3c969",
      ));
    });

    return { labels, shapes };
  }

  function drawLabels() {
    if (!ui.labels.checked || !labelLayout || !labelScene) return;
    ctx.font = "9px ui-monospace, SFMono-Regular, Consolas, monospace";
    ctx.textBaseline = "middle";
    for (const position of labelLayout.positions) {
      const definition = labelScene.labels.find((label) => label.id === position.id);
      if (!definition) continue;
      const parent = labelScene.shapes[definition.parentShapeIndex];
      const dx = parent.x - position.x;
      const dy = parent.y - position.y;
      const edgeX = position.x + clamp(dx, -position.w / 2, position.w / 2);
      const edgeY = position.y + clamp(dy, -position.h / 2, position.h / 2);
      ctx.beginPath();
      ctx.moveTo(parent.x, parent.y);
      ctx.lineTo(edgeX, edgeY);
      ctx.strokeStyle = "rgba(125, 145, 160, .22)";
      ctx.lineWidth = 1;
      ctx.stroke();

      const x = position.x - position.w / 2;
      const y = position.y - position.h / 2;
      ctx.fillStyle = "rgba(10, 15, 20, .9)";
      ctx.fillRect(x, y, position.w, position.h);
      ctx.strokeStyle = definition.color;
      ctx.globalAlpha = 0.55;
      ctx.strokeRect(x + 0.5, y + 0.5, position.w - 1, position.h - 1);
      ctx.globalAlpha = 1;
      ctx.fillStyle = definition.color;
      ctx.textAlign = "center";
      ctx.fillText(definition.text, position.x, position.y + 0.5);
    }
    ctx.textAlign = "start";
  }

  function drawWorld() {
    for (const obstacle of obstacles) {
      ctx.fillStyle = "#222d37";
      ctx.fillRect(obstacle.x - obstacle.hw, obstacle.y - obstacle.hh, obstacle.hw * 2, obstacle.hh * 2);
      ctx.strokeStyle = "#3a4854";
      ctx.strokeRect(obstacle.x - obstacle.hw + 0.5, obstacle.y - obstacle.hh + 0.5, obstacle.hw * 2 - 1, obstacle.hh * 2 - 1);
      ctx.fillStyle = "rgba(128, 148, 161, .22)";
      for (let x = obstacle.x - obstacle.hw + 8; x < obstacle.x + obstacle.hw; x += 13) {
        ctx.fillRect(x, obstacle.y - obstacle.hh + 5, 1, obstacle.hh * 2 - 10);
      }
    }

    for (const pickup of pickups) {
      const { x, y } = pickup.position;
      ctx.fillStyle = "rgba(243, 201, 105, .10)";
      ctx.fillRect(x - 12, y - 12, 24, 24);
      ctx.fillStyle = "#f3c969";
      ctx.fillRect(x - 6, y - 6, 12, 12);
      ctx.fillStyle = "#fff0ba";
      ctx.fillRect(x - 2, y - 2, 4, 4);
    }

    agents.forEach((agent, index) => {
      const { x, y } = agent.position;
      const size = agent.radius * 2;
      if (index === 0) {
        ctx.globalAlpha = invulnerable > 0 && Math.floor(invulnerable * 10) % 2 === 0 ? 0.42 : 1;
        ctx.fillStyle = "rgba(99, 230, 212, .12)";
        ctx.fillRect(x - agent.radius - 6, y - agent.radius - 6, size + 12, size + 12);
        ctx.fillStyle = "#63e6d4";
        ctx.fillRect(x - agent.radius, y - agent.radius, size, size);
        ctx.fillStyle = "#102c29";
        ctx.fillRect(x - 4, y - 4, 8, 8);
        ctx.globalAlpha = 1;
      } else {
        ctx.fillStyle = agent.role === "orbiter" ? "#ff9b78" : "#ff786d";
        ctx.fillRect(x - agent.radius, y - agent.radius, size, size);
        ctx.fillStyle = "#4b201f";
        if (agent.role === "orbiter") {
          ctx.fillRect(x - 5, y - 2, 10, 4);
        } else {
          ctx.fillRect(x - 4, y - 4, 8, 8);
        }
      }
    });

    if (ui.plan.checked && agents.length) {
      const player = agents[0];
      drawArrow(player.position.x, player.position.y, player.desired.x, player.desired.y, "rgba(232, 238, 243, .38)", true);
      drawArrow(player.position.x, player.position.y, player.velocity.x, player.velocity.y, "#63e6d4");
    }
  }

  function drawHud() {
    if (!layout) return;
    const values = {
      mode: ui.auto.checked ? "AUTO / NAV" : "MANUAL / NAV",
      time: `TIME  ${elapsed.toFixed(1).padStart(5, "0")}`,
      lives: `LIVES  ${Math.max(0, lives)}`,
      score: `CORES  ${String(score).padStart(2, "0")}`,
    };
    ctx.font = "10px ui-monospace, SFMono-Regular, Consolas, monospace";
    ctx.textBaseline = "middle";
    for (const item of layout.positions) {
      ctx.fillStyle = "rgba(11, 17, 23, .84)";
      ctx.fillRect(item.x - item.w / 2, item.y - item.h / 2, item.w, item.h);
      ctx.strokeStyle = "rgba(80, 103, 118, .42)";
      ctx.strokeRect(item.x - item.w / 2 + 0.5, item.y - item.h / 2 + 0.5, item.w - 1, item.h - 1);
      ctx.fillStyle = item.id === "score" ? "#f3c969" : "#9baeb9";
      ctx.textAlign = "center";
      ctx.fillText(values[item.id], item.x, item.y + 0.5);
    }
    ctx.textAlign = "start";
  }

  function drawOverlay() {
    if (running && !gameOver) return;
    ctx.fillStyle = "rgba(7, 11, 15, .64)";
    ctx.fillRect(0, 0, WIDTH, HEIGHT);
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillStyle = gameOver ? "#ff786d" : "#e8eef3";
    ctx.font = "500 28px system-ui, sans-serif";
    ctx.fillText(gameOver ? "优化终止" : "已暂停", WIDTH / 2, HEIGHT / 2 - 12);
    ctx.fillStyle = "#8796a2";
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillText(gameOver ? `采集 ${score} 个能量块 · 点击“重置”重新求解` : "点击“继续”恢复实时优化", WIDTH / 2, HEIGHT / 2 + 25);
    ctx.textAlign = "start";
  }

  function render() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, WIDTH, HEIGHT);
    drawGrid();
    drawTrail();
    if (ui.plan.checked) drawPlans();
    drawWorld();
    drawLabels();
    drawHud();
    drawOverlay();
  }

  function resizeCanvas() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = WIDTH * dpr;
    canvas.height = HEIGHT * dpr;
    render();
  }

  function solveLabels() {
    if (!ui.labels.checked) {
      labelLayout = null;
      labelWarmStart = null;
      return 0;
    }
    labelScene = buildLabelScene();
    const nextLabels = optimizeLabels(labelScene.labels, labelScene.shapes, WIDTH, HEIGHT, labelWarmStart);
    const labelsValid = nextLabels.positions.every(
      (point) => Number.isFinite(point.x) && Number.isFinite(point.y),
    );
    if (!labelsValid) {
      labelWarmStart = null;
      return 0;
    }
    labelLayout = nextLabels;
    labelWarmStart = new Float64Array(nextLabels.positions.length * 2);
    nextLabels.positions.forEach((point, index) => {
      labelWarmStart[index * 2] = point.x;
      labelWarmStart[index * 2 + 1] = point.y;
    });
    return Number.isFinite(nextLabels.energy) ? nextLabels.energy : 0;
  }

  let previousTime = performance.now();
  function frame(now) {
    const dt = Math.min(0.033, Math.max(0.001, (now - previousTime) / 1000));
    previousTime = now;

    if (running && !gameOver) {
      updateDesiredVelocities();
      const start = performance.now();
      const nextSolution = motionProblem.solve(agents, obstacles, {
        width: WIDTH,
        height: HEIGHT,
        constraintWeight: Number(ui.constraint.value),
        auto: ui.auto.checked,
      }, warmStart);
      solveMilliseconds = solveMilliseconds * 0.9 + (performance.now() - start) * 0.1;
      ui.solveTime.textContent = `${solveMilliseconds.toFixed(1)} ms / solve`;

      const solutionValid = nextSolution
        && ArrayBuffer.isView(nextSolution.x)
        && Number.isFinite(nextSolution.total)
        && nextSolution.x.every(Number.isFinite);

      if (solutionValid) {
        solution = nextSolution;
        warmStart = solution.x;
        agents.forEach((agent, index) => {
          const variable = motionProblem.variableIndex(index, 0, 0);
          agent.velocity.x = solution.x[variable];
          agent.velocity.y = solution.x[variable + 1];
          agent.position.x += agent.velocity.x * dt;
          agent.position.y += agent.velocity.y * dt;
        });
        applyGameRules(dt);

        const labelEnergy = solveLabels();
        updateEnergy({ ...(solution.parts || {}), labels: labelEnergy });
      } else {
        warmStart = null;
      }
    }
    render();
    requestAnimationFrame(frame);
  }

  function takeManualControl() {
    if (!ui.auto.checked) return;
    ui.auto.checked = false;
    const velocity = agents[0]?.velocity;
    if (velocity && Math.hypot(velocity.x, velocity.y) > 1) lastDirection = normalized(velocity.x, velocity.y);
    updateInterfaceState();
  }

  ui.reset.addEventListener("click", resetGame);
  ui.pause.addEventListener("click", () => {
    if (gameOver) return;
    running = !running;
    updateInterfaceState();
  });
  ui.auto.addEventListener("change", () => {
    if (!ui.auto.checked && agents.length) {
      const velocity = agents[0].velocity;
      if (Math.hypot(velocity.x, velocity.y) > 1) lastDirection = normalized(velocity.x, velocity.y);
    }
    warmStart = null;
    updateDesiredVelocities();
    updateInterfaceState();
  });
  ui.plan.addEventListener("change", render);
  ui.labels.addEventListener("change", () => {
    if (!running) {
      const labelEnergy = solveLabels();
      updateEnergy({ motion: 0, constraints: 0, behavior: 0, game: 0, labels: labelEnergy });
    }
    render();
  });
  ui.speed.addEventListener("input", () => {
    ui.speedValue.value = `${ui.speed.value} px/s`;
    updateDesiredVelocities();
  });
  ui.constraint.addEventListener("input", () => {
    ui.constraintValue.value = Number(ui.constraint.value).toFixed(1);
  });

  window.addEventListener("keydown", (event) => {
    const key = event.key.toLowerCase();
    const movementKeys = ["arrowleft", "arrowright", "arrowup", "arrowdown", "w", "a", "s", "d"];
    if (movementKeys.includes(key)) {
      if (event.target instanceof HTMLInputElement) return;
      event.preventDefault();
      takeManualControl();
      keys.add(key);
    }
    if (event.code === "Space" && !(event.target instanceof HTMLInputElement) && !(event.target instanceof HTMLButtonElement)) {
      event.preventDefault();
      running = !running;
      updateInterfaceState();
    }
  });
  window.addEventListener("keyup", (event) => keys.delete(event.key.toLowerCase()));
  window.addEventListener("blur", () => keys.clear());
  window.addEventListener("resize", resizeCanvas);

  canvas.addEventListener("pointerdown", (event) => {
    if (!agents.length || gameOver) return;
    const bounds = canvas.getBoundingClientRect();
    const x = (event.clientX - bounds.left) / bounds.width * WIDTH;
    const y = (event.clientY - bounds.top) / bounds.height * HEIGHT;
    const player = agents[0];
    takeManualControl();
    lastDirection = normalized(x - player.position.x, y - player.position.y, lastDirection);
    updateDesiredVelocities();
    canvas.focus({ preventScroll: true });
  });

  resizeCanvas();
  resetGame();
  requestAnimationFrame(frame);
})();
