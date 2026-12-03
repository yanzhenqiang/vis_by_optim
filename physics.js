(() => {
  "use strict";

  const {
    AccelSolver, OrbitSolver, LorentzSolver, FrictionSolver, InductionSolver,
    ProjectileSolver, SpringSolver, CollisionSolver, HelixSolver, ChargeSolver, StickmanSolver,
    WedgeSolver, AtwoodSolver, solveScene,
  } = window.OptiEngine;
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

  const WIDTH = 960;
  const HEIGHT = 600;
  const PX_PER_M = 68;
  const canvas = document.getElementById("physicsCanvas");
  const ctx = canvas.getContext("2d");

  const ui = {
    reset: document.getElementById("resetBtn"),
    pause: document.getElementById("pauseBtn"),
    status: document.getElementById("engineStatus"),
    statusWrap: document.querySelector(".live-status"),
    title: document.getElementById("sceneTitle"),
    copy: document.getElementById("sceneCopy"),
    formula: document.getElementById("formulaText"),
    keys: document.getElementById("keyText"),
    caption: document.getElementById("modeCaption"),
    solveTime: document.getElementById("solveTime"),
    scale: document.getElementById("scaleInput"),
    scaleValue: document.getElementById("scaleValue"),
    field: document.getElementById("fieldInput"),
    fieldValue: document.getElementById("fieldValue"),
    charge: document.getElementById("chargeInput"),
    mu: document.getElementById("muInput"),
    muValue: document.getElementById("muValue"),
    force: document.getElementById("forceInput"),
    forceValue: document.getElementById("forceValue"),
    switchInput: document.getElementById("switchInput"),
    springK: document.getElementById("springKInput"),
    springKValue: document.getElementById("springKValue"),
    massRatio: document.getElementById("massRatioInput"),
    massRatioValue: document.getElementById("massRatioValue"),
    gameE: document.getElementById("gameEInput"),
    gameEValue: document.getElementById("gameEValue"),
    gameB: document.getElementById("gameBInput"),
    gameBValue: document.getElementById("gameBValue"),
    stickSpeed: document.getElementById("stickSpeedInput"),
    stickSpeedValue: document.getElementById("stickSpeedValue"),
    stickActions: Array.from(document.querySelectorAll(".stick-action")),
    warSkills: Array.from(document.querySelectorAll(".war-skill")),
    wedgeMuFace: document.getElementById("wedgeMuFaceInput"),
    wedgeMuFaceValue: document.getElementById("wedgeMuFaceValue"),
    wedgeMuGround: document.getElementById("wedgeMuGroundInput"),
    wedgeMuGroundValue: document.getElementById("wedgeMuGroundValue"),
    atwoodRatio: document.getElementById("atwoodRatioInput"),
    atwoodRatioValue: document.getElementById("atwoodRatioValue"),
    vectors: document.getElementById("vectorsInput"),
    labels: document.getElementById("labelsInput"),
    graph: document.getElementById("graphInput"),
    tabs: Array.from(document.querySelectorAll(".scene-tab")),
  };

  const TRACK = { x0: 92, x1: 880, y: 430, distance: 40 };
  const CIRCLE = { x: 470, y: 330, radius: 170, meters: 2.5, speed: 2.0 };
  const ACCEL = { v0: 2.0, a: 1.5 };
  const ORBIT_SPEED_PX = CIRCLE.speed * PX_PER_M;
  const GRAPH = { x: 712, y: 92, w: 192, h: 122, tMax: 8 };

  const FIELD = { x: 220, y: 120, w: 520, h: 390 };
  const ENTRY = { x: 70, y: 300 };
  const FIELD_SPEED = 150;
  const OMEGA_BASE = FIELD_SPEED / 80;

  const FRICTION = {
    massBlock: 1, massBoard: 2, gravity: 9.8,
    blockWidth: 0.8, blockHeight: 0.5, boardWidth: 4.0, boardHeight: 0.2,
    originX: 96, groundY: 430, initialSpeed: 3.0, startBoardX: 5.0,
  };

  const INDUCTION = {
    railTop: 300, railBottom: 400, leftX: 110, rightX: 906,
    rodStartX: 420, pxPerMeter: 36, maxX: 12.5,
    mass: 1, capacitance: 2, field: 1, length: 1, resistance: 1,
  };

  const TD = {
    path: [
      { x: 56, y: 520 }, { x: 800, y: 520 }, { x: 800, y: 424 },
      { x: 250, y: 424 }, { x: 250, y: 536 }, { x: 884, y: 536 },
    ],
    enemyR: 15, baseHp: 5, towerR: 16, launchSpeed: 560, gravity: 420,
    spawnInterval: 1.45, fireInterval: 0.95, maxTowers: 4,
    fieldZone: { x: 356, y: 396, w: 310, h: 158 },
    damping: 0.22,
    defaultTowers: [{ x: 300, y: 330 }, { x: 650, y: 300 }],
  };
  TD.segLengths = [];
  TD.totalLength = 0;
  for (let i = 1; i < TD.path.length; i += 1) {
    const length = Math.hypot(TD.path[i].x - TD.path[i - 1].x, TD.path[i].y - TD.path[i - 1].y);
    TD.segLengths.push(length);
    TD.totalLength += length;
  }

  // 折线上的点：按走过的弧长取坐标
  function pathPointAt(distance) {
    let remain = clamp(distance, 0, TD.totalLength);
    for (let i = 0; i < TD.segLengths.length; i += 1) {
      if (remain <= TD.segLengths[i] || i === TD.segLengths.length - 1) {
        const from = TD.path[i];
        const to = TD.path[i + 1];
        const k = TD.segLengths[i] > 0 ? remain / TD.segLengths[i] : 0;
        return { x: from.x + (to.x - from.x) * k, y: from.y + (to.y - from.y) * k };
      }
      remain -= TD.segLengths[i];
    }
    return { ...TD.path[TD.path.length - 1] };
  }

  const PROJECTILE = {
    originX: 100, groundY: 520, pxPerMeter: 60,
    speed: 9, angle: 55 * Math.PI / 180, gravity: 9.8,
  };

  const SPRING = {
    wallX: 120, groundY: 430, equilibrium: 4.2, amplitude: 1.4,
    mass: 1, pxPerMeter: 68,
  };

  const COLLISION = {
    originX: 96, groundY: 430, mass1: 1, v1: 3.2, v2: 0,
    start1: 1.2, start2: 5.2, bodyW: 0.7, pxPerMeter: 68,
  };

  const HELIX = {
    center: { x: 480, y: 320 }, axisHalf: 170,
    speed: 150, pitchAngle: 62 * Math.PI / 180,
  };

  // 搬运挑战:内层求解器只管 F=ma 残差,玩家是外层优化器
  const GAME = { eScale: 42, bScale: 1.15, hitRadius: 26 };
  const GAME_LEVELS = [
    {
      name: "第 1 关 · 电场偏转",
      hint: "带电小球水平射入平行板电场区。调电场强度 E,让它拐进目标旗。",
      start: { x: 96, y: 150 }, v0: { x: 290, y: 0 },
      target: { x: 836, y: 428 },
      regions: [{ type: "E", x: 370, y: 70, w: 280, h: 460, dirX: 0, dirY: 1 }],
    },
    {
      name: "第 2 关 · 磁场圆弧",
      hint: "匀强磁场里洛伦兹力只拐弯不加速。调 B(注意符号!),让圆弧的终点落在旗上。",
      start: { x: 96, y: 270 }, v0: { x: 300, y: 0 },
      target: { x: 700, y: 480 },
      regions: [{ type: "B", x: 280, y: 90, w: 470, h: 470 }],
    },
    {
      name: "第 3 关 · 电磁接力",
      hint: "先过电场区,再进磁场区。两个参数互相耦合——这就是调参的感觉。",
      start: { x: 80, y: 120 }, v0: { x: 300, y: 0 },
      target: { x: 700, y: 470 },
      regions: [
        { type: "E", x: 210, y: 60, w: 210, h: 380, dirX: 0, dirY: 1 },
        { type: "B", x: 470, y: 180, w: 330, h: 360 },
      ],
    },
  ];

  const FONT_SMALL = "9px ui-monospace, SFMono-Regular, Consolas, monospace";
  const FONT_TAG = "10px ui-monospace, SFMono-Regular, Consolas, monospace";

  const CONFIG = {
    accel: {
      title: "匀变速直线运动",
      caption: "UNIFORM ACCELERATION",
      copy: "小车以 v₀ = 2.0 m/s 出发，加速度 a = 1.5 m/s²。求解器不知道公式，只知道“加速度应当恒定”。",
      formula: String.raw`\min\ \sum_k w_1\left\lVert\frac{v_{k+1}-v_k}{\Delta t}-a_0\right\rVert^2 + w_2\lVert v_k-v_{\mathrm{ref}}\rVert^2 + w_3\cdot\text{越界}`,
      keys: [["motion", "加速度项"], ["constraint", "参考速度"], ["behavior", "终点"]],
    },
    orbit: {
      title: "匀速圆周运动",
      caption: "UNIFORM CIRCULAR MOTION",
      copy: "半径 R = 2.5 m，速率 v = 2.0 m/s。目标只有三条：到圆心距离恒定、速率恒定、速度沿切线。✦ 提示：开启“显示矢量”后，拖动半径线中点即可改变 R。",
      formula: String.raw`\min\ \sum_k w_1(\lVert p_k-c\rVert-R)^2 + w_2(\lVert v_k\rVert-v_0)^2 + w_3(v_k\cdot u_r)^2`,
      keys: [["constraint", "圆约束"], ["behavior", "速率"], ["plan", "切向"]],
    },
    field: {
      title: "磁场中的偏转",
      caption: "MAGNETIC DEFLECTION",
      copy: "带电粒子垂直进入匀强磁场。求解器只知道：速度每一步都要绕固定角度旋转，速率保持不变；离场后不再受力。",
      formula: String.raw`\min\ \sum_k w_1\lVert v_{k+1}-R(\Delta\theta)\,v_k\rVert^2 + w_2(\lVert v_k\rVert-v_0)^2`,
      keys: [["constraint", "速度旋转"], ["behavior", "速率不变"], ["plan", "离场匀速"]],
    },
    friction: {
      title: "木板与滑块的摩擦",
      caption: "TWO-BODY FRICTION",
      copy: "滑块以 v₀ 滑上木板，木板放在光滑地面上。两者之间的摩擦力总与相对滑动反向；求解器不解共同速度，只让两个受力残差尽可能小。✦ 提示：开启“显示矢量”后可直接拖拽滑块上的蓝色手柄，给滑块施加水平外力，观察摩擦力如何随之改变。",
      formula: String.raw`\min\ \sum_k \lVert m_1 a_1-f_k-F_{\mathrm{ext}}\rVert^2 + \lVert m_2 a_2+f_k\rVert^2 \\ f_k=-\mu m_1 g\tanh\frac{v_1-v_2}{\varepsilon}`,
      keys: [["motion", "滑块受力"], ["constraint", "木板受力"], ["behavior", "摩擦方向"]],
    },
    induction: {
      title: "电磁感应 · 2024 全国甲卷 12 题",
      caption: "ELECTROMAGNETIC INDUCTION",
      copy: "金属棒在恒力 F 下切割磁感线：安培力随速度增大，合力最终归零。求解器不知道 v₀ = FR/(B²L²)，只知道每一步“力 = ma”和回路的残差要最小。断开 S 后电容串入回路，棒将一直加速。✦ 提示：开启“显示矢量”后可直接拖拽左侧力箭头的小手柄改变 F。",
      formula: String.raw`\min\ \text{S 闭合：}\ \sum_k \left\lVert m a_k-\left(F-\frac{B^2L^2 v_k}{R}\right)\right\rVert^2 \\ \text{S 断开：}\ \sum_k \left[\text{力残差}^2 + 0.3\left(R\dot I_k+\frac{I_k}{C}-BL\,a_k\right)^2\right]`,
      keys: [["motion", "恒力 F"], ["constraint", "安培阻力"], ["behavior", "电容充电"]],
    },
    projectile: {
      title: "斜抛运动",
      caption: "PROJECTILE MOTION",
      copy: "小球以 v₀ 斜向上抛出。求解器只知道两条：水平方向加速度为零，竖直方向加速度恒为 g 向下。抛物线、射程、最高点，全都是这两条目标的优化结果。✦ 提示：开启“显示矢量”后拖拽蓝色速度箭头的手柄，可改变初速度的大小与方向。",
      formula: String.raw`\min\ \sum_k w_1\left\lVert\frac{v_{k+1,x}-v_{k,x}}{\Delta t}\right\rVert^2 + w_2\left\lVert\frac{v_{k+1,y}-v_{k,y}}{\Delta t}+g\right\rVert^2`,
      keys: [["motion", "水平匀速"], ["constraint", "竖直匀加速"], ["plan", "抛物线"]],
    },
    spring: {
      title: "弹簧振子 · 简谐振动",
      caption: "SIMPLE HARMONIC MOTION",
      copy: "振子拴在弹簧上，拉开后松手。求解器只知道：加速度总与位移成正比、方向相反（a = −(k/m)x），而位移又由速度积分而来。正弦曲线从未出现，它只是这条回复力目标的解。",
      formula: String.raw`\min\ \sum_k w_1\left\lVert\frac{v_{k+1}-v_k}{\Delta t}+\frac{k}{m}x_k\right\rVert^2,\quad x_k=\int v\,\mathrm{d}t`,
      keys: [["motion", "回复力"], ["constraint", "位移反馈"], ["plan", "正弦曲线"]],
    },
    collision: {
      title: "弹性碰撞 · 动量与动能",
      caption: "ELASTIC COLLISION",
      copy: "光滑轨道上，滑块 1 以 v₁ 撞向静止的滑块 2。没有任何碰撞分支：求解器只知道接触处有排斥力，且力总是成对反向。盯住右侧测量值——动量 P 与动能 K 全程不变，但它们是接触力的涌现结果，不是输入目标。",
      formula: String.raw`\min\ \sum_k \lVert m_1 a_1+F_c\rVert^2 + \lVert m_2 a_2-F_c\rVert^2 \\ F_c=k\max(0,\ \text{重叠量})\ \text{（成对反向）}`,
      keys: [["motion", "接触排斥"], ["constraint", "成对反向"], ["behavior", "守恒涌现"]],
    },
    helix: {
      title: "螺旋运动 · 3D 磁场",
      caption: "HELICAL MOTION IN 3D",
      copy: "带电粒子的初速度有沿磁场方向的分量：垂直分量绕 B 旋转，平行分量不受力——两个分量叠加出螺旋线。这是磁场偏转场景的三维版本，用同一个“速度绕轴旋转”目标解出。✦ 拖动画布可旋转视角，B 与电荷符号用右侧面板调节。",
      formula: String.raw`\min\ \sum_k w_1\lVert v_{k+1}-R(\hat B,\Delta\theta)\,v_k\rVert^2 + w_2(\lVert v_k\rVert-v_0)^2`,
      keys: [["constraint", "绕轴旋转"], ["behavior", "速率不变"], ["plan", "螺旋线"]],
    },
    stickman: {
      title: "火柴人 · 走出来的姿态",
      caption: "STICKMAN · POSE AS OPTIMUM",
      copy: "动作是固定关键帧序列（待机/走/跑/挥手循环，攻击/跳跃/受击触发插入），腿与地面的接触、重心、平滑全是求解器的目标。关键帧只给五个点的意图，姿态由求解器完成。✦ 试试边走边点「攻击」——动作直接组合。",
      formula: String.raw`\min\ \sum_k \left(w_f\lVert F_i-T_i\rVert^2 + w_b(\bar x_{com}-x_{\text{支撑}})^2 + w_u\lVert\text{直立}\rVert^2 + w_s\lVert J-J_{\text{上帧}}\rVert^2\right)`,
      keys: [["motion", "脚落点"], ["constraint", "重心平衡"], ["plan", "平滑连续"]],
    },
    wedge: {
      title: "楔块与斜面滑块",
      caption: "WEDGE + BLOCK · GENERALIZED COORDINATES",
      copy: "写出每个物体的笛卡尔坐标会有 4 个未知数加 1 个约束；换成广义坐标（楔子 X、块沿斜面 s）只剩 2 个未知数，约束力直接消失。斜面摩擦和地面摩擦分别调：μ=0 时总动量守恒（盯住 P），μ 大到超过 tanθ 时块粘在斜面上。这就是拉格朗日的做法，只不过让求解器数值解残差。",
      formula: String.raw`\min\ \sum_k \lVert m(\ddot s + \ddot X\cos\theta) - mg\sin\theta + f_{\text{面}}\rVert^2 + \lVert (M{+}m)\ddot X + m\ddot s\cos\theta + F_{\text{地}}\rVert^2`,
      keys: [["motion", "沿斜面方向"], ["constraint", "水平方向"], ["plan", "动量涌现"]],
    },
    atwood: {
      title: "阿特伍德机 · 自由度",
      caption: "ATWOOD · DEGREES OF FREEDOM",
      copy: "两个物体各有一个坐标，但绳长约束把它们锁成一个自由度 w。拉力 T 从头到尾不出现——它在做功允许的方向上恒为零，所以根本不需要被解出来。2 个坐标 − 1 个约束 = 1 个自由度，这就是分析力学数自由度的方法。",
      formula: String.raw`\min\ \sum_k \left\lVert (m_1{+}m_2)\frac{w_{k+1}-w_k}{\Delta t} - (m_1-m_2)g \right\rVert^2`,
      keys: [["motion", "唯一自由度 w"], ["constraint", "绳长约束消失"], ["plan", "拉力不出现"]],
    },
    stickwar: {
      title: "火柴人守卫 · 技能场",
      caption: "STICKMAN DEFENSE",
      copy: "带电粒子从右侧直线冲向你。点空地放技能场：磁场区让粒子画弧线偏走，电场区把它们向上推飞，吸收区直接湮灭。拖动火柴人横向躲闪。姿态仍由求解器驱动——被击中触发受击动作，血空就倒地。",
      formula: String.raw`\min\ \sum_k \lVert m\frac{v_{k+1}-v_k}{\Delta t}-q(E+v_k\times B)\rVert^2`,
      keys: [["motion", "磁场偏转"], ["constraint", "电场推走"], ["plan", "吸收湮灭"]],
    },
    game: {
      title: "搬运挑战 · A 到 B",
      caption: "A → B COURIER",
      copy: "小球自动重复发射，轨迹由求解器实时解出。调场强参数，让轨迹的终点落到目标旗上——调几次，手感就来了。",
      formula: String.raw`\min\ \sum_k \left\lVert m\frac{v_{k+1}-v_k}{\Delta t}-q(E+v_k\times B)\right\rVert^2`,
      keys: [["motion", "电场力"], ["constraint", "洛伦兹力"], ["plan", "你的调参"]],
    },
    tower: {
      title: "物理塔防 · 抛体拦截",
      caption: "PHYSICS TOWER DEFENSE",
      copy: "敌人沿折线轨道推进，炮塔用抛体运动拦截：发射速率固定，只解一个时间 t，让抛物线正好落在移动目标上。敌人是金属导体，穿过磁场区时受涡流阻尼减速（B 越强减速越快）。✦ 点击空地加塔，拖动炮塔换位置。",
      formula: String.raw`x(t)=x_0+v_x t,\quad y(t)=y_0+v_y t-\tfrac12 g t^2 \\ \text{阻尼：}\ F=-\frac{B^2L^2 v}{R}`,
      keys: [["motion", "抛体运动"], ["constraint", "命中约束"], ["plan", "拦截时间"]],
    },
  };

  const accelSolver = new AccelSolver({ horizon: 10, timeStep: 0.05 });
  const orbitSolver = new OrbitSolver({ horizon: 12, timeStep: 0.05 });
  const lorentzSolver = new LorentzSolver({ horizon: 12, timeStep: 0.05 });
  const frictionSolver = new FrictionSolver({ horizon: 8, timeStep: 0.05 });
  const inductionSolver = new InductionSolver({ horizon: 10, timeStep: 0.05 });
  const projectileSolver = new ProjectileSolver({ horizon: 14, timeStep: 0.05 });
  const springSolver = new SpringSolver({ horizon: 16, timeStep: 0.05 });
  const collisionSolver = new CollisionSolver({ horizon: 16, timeStep: 0.05 });
  const helixSolver = new HelixSolver({ horizon: 14, timeStep: 0.05 });
  const chargeSolver = new ChargeSolver({ horizon: 16, timeStep: 0.05 });
  const stickmanSolver = new StickmanSolver();
  const wedgeSolver = new WedgeSolver({ horizon: 12, timeStep: 0.05 });
  const atwoodSolver = new AtwoodSolver({ horizon: 12, timeStep: 0.05 });

  let scene = "accel";
  let accelState = null;
  let orbitState = null;
  let fieldState = null;
  let frictionState = null;
  let inductionState = null;
  let towerState = null;
  let projectileState = null;
  let springState = null;
  let collisionState = null;
  let helixState = null;
  let gameState = null;
  let stickState = null;
  let warState = null;
  let wedgeState = null;
  let atwoodState = null;
  let warmWedge = null;
  let warmAtwood = null;
  let warSkill = "B";
  let currentGameLevel = 0;
  let warmAccel = null;
  let warmOrbit = null;
  let warmField = null;
  let warmInduction = null;
  let warmProjectile = null;
  let warmSpring = null;
  let warmCollision = null;
  let warmHelix = null;
  let warmGame = null;
  const helixCamera = { yaw: -0.65, pitch: 0.5, auto: true };
  let solution = null;
  let running = true;
  let solveMs = 0;
  let previousTime = performance.now();
  let frames = 0;

  let dynamicWarm = null;
  let staticCache = { key: "", result: null };

  const interaction = {
    dragging: null,   // { handle: string, dx: number, dy: number }
    hover: null,      // handle id under cursor
  };

  function getInductionForceBase() {
    const rodPx = INDUCTION.rodStartX + inductionState.x * INDUCTION.pxPerMeter;
    return { x: rodPx, y: 268 };
  }

  function getInductionForceFromDrag() {
    if (!interaction.dragging || interaction.dragging.handle !== "induction-force-tip") return null;
    const base = getInductionForceBase();
    const dx = interaction.dragging.dx;
    const dxClamped = clamp(dx, -108, 108);
    return dxClamped / 18;  // 18 px per N
  }

  function getFrictionForceBase() {
    const boardH = FRICTION.boardHeight * PX_PER_M;
    const blockH = FRICTION.blockHeight * PX_PER_M;
    const blockCenter = frictionX(frictionState.blockX);
    const blockMidY = FRICTION.groundY - boardH - blockH / 2;
    return { x: blockCenter, y: blockMidY };
  }

  // 摩擦场景的外力在拖拽松开后保持（存于 frictionState.externalForce），
  // 拖回原点附近自动归零，重置按钮也会清零。
  function getFrictionExternalForce() {
    if (interaction.dragging && interaction.dragging.handle === "friction-force-tip") {
      const dx = clamp(interaction.dragging.dx, -120, 120);
      frictionState.externalForce = dx / 24;  // 24 px per N, 范围 ±5 N
    }
    return frictionState.externalForce;
  }

  const trackX = (meters) => TRACK.x0 + (meters / TRACK.distance) * (TRACK.x1 - TRACK.x0);
  const graphValueMax = () => {
    if (scene === "accel") return 14;
    if (scene === "friction") return 4;
    if (scene === "induction") return 6;
    if (scene === "projectile") return 10;
    if (scene === "wedge") return 6;
    if (scene === "atwood") return 5;
    if (scene === "spring") return 2;
    if (scene === "collision") return 4;
    return 3;
  };
  const graphBipolar = () => scene === "projectile" || scene === "spring"
    || scene === "collision" || scene === "wedge" || scene === "atwood";
  const graphTitle = () => {
    if (scene === "projectile") return "vy–t";
    if (scene === "spring") return "x–t";
    return "v–t";
  };
  const chargeSign = () => (ui.charge.checked ? 1 : -1);
  const fieldStrength = () => Number(ui.field.value || 1);
  const pointInField = (point) => point.x >= FIELD.x && point.x <= FIELD.x + FIELD.w
    && point.y >= FIELD.y && point.y <= FIELD.y + FIELD.h;

  const frictionX = (meters) => FRICTION.originX + meters * PX_PER_M;
  const inductionRodX = (meters) => INDUCTION.rodStartX + meters * INDUCTION.pxPerMeter;

  function createFrictionState() {
    const blockX = FRICTION.startBoardX - FRICTION.boardWidth / 2
      + FRICTION.blockWidth / 2 + 0.15;
    return {
      t: 0,
      blockX,
      boardX: FRICTION.startBoardX,
      velocityBlock: FRICTION.initialSpeed,
      velocityBoard: 0,
      srel: 0,
      friction: 0,
      externalForce: 0,
      historyBlock: [],
      historyBoard: [],
      lastSample: -1,
    };
  }

  function createInductionState() {
    return {
      t: 0,
      x: 0,
      v: 0,
      a: 0,
      current: 0,
      ampere: 0,
      powerF: 0,
      powerR: 0,
      history: [],
      lastSample: -1,
    };
  }

  function createFieldState() {
    return {
      t: 0,
      position: { x: ENTRY.x, y: ENTRY.y },
      velocity: { x: FIELD_SPEED, y: 0 },
      speed: FIELD_SPEED,
      omega: chargeSign() * OMEGA_BASE * fieldStrength(),
      angle: 0,
      radius: 0,
      history: [],
      lastSample: -1,
    };
  }
  const graphX = (t) => GRAPH.x + (t / GRAPH.tMax) * GRAPH.w;
  const graphY = (v) => GRAPH.y + GRAPH.h - (v / graphValueMax()) * GRAPH.h;
  // 双极性场景的映射：零线在图框中线，负值向下
  const graphYS = (v) => GRAPH.y + GRAPH.h / 2 - (v / graphValueMax()) * (GRAPH.h / 2);
  const graphYOf = (v) => (graphBipolar() ? graphYS(v) : graphY(v));
  const labelWidth = (text) => Math.max(38, text.length * 6 + 14);

  function createTowerState() {
    return {
      t: 0,
      wave: 1,
      baseHp: TD.baseHp,
      enemies: [],
      projectiles: [],
      towers: TD.defaultTowers.map((point) => ({ x: point.x, y: point.y, cooldown: 0.5 })),
      spawnTimer: 0.5,
      spawned: 0,
      shots: 0,
      hits: 0,
      aim: null,
    };
  }

  // 已知发射速率与重力，解一个时间 t，使抛体在 t 时刻恰好到达目标预测位置
  function towerRequiredSpeed(tower, enemy, t) {
    const target = pathPointAt(enemy.dist + enemy.speed * t);
    const vx = (target.x - tower.x) / t;
    const vy = (target.y - (tower.y - 6) + 0.5 * TD.gravity * t * t) / t;
    return { vx, vy, speed: Math.hypot(vx, vy) };
  }

  function towerAim(tower, enemy) {
    let best = null;
    for (let t = 0.18; t <= 2.0; t += 0.005) {
      const solution = towerRequiredSpeed(tower, enemy, t);
      const err = Math.abs(solution.speed - TD.launchSpeed);
      if (!best || err < best.err) best = { err, vx: solution.vx, vy: solution.vy };
      if (err < 0.2) break;
    }
    if (!best || best.err > 3) return null;
    return { vx: best.vx, vy: best.vy };
  }

  const projectileX = (meters) => PROJECTILE.originX + meters * PROJECTILE.pxPerMeter;
  const projectileY = (meters) => PROJECTILE.groundY - meters * PROJECTILE.pxPerMeter;
  const springX = (meters) => SPRING.wallX + (SPRING.equilibrium + meters) * SPRING.pxPerMeter;
  const collisionX = (meters) => COLLISION.originX + meters * COLLISION.pxPerMeter;

  function createProjectileState() {
    return {
      t: 0,
      x: 0,
      y: 0,
      vx: PROJECTILE.speed * Math.cos(PROJECTILE.angle),
      vy: PROJECTILE.speed * Math.sin(PROJECTILE.angle),
      history: [],
      trail: [],
      lastSample: -1,
    };
  }

  function createSpringState() {
    return {
      t: 0,
      x: SPRING.amplitude,
      v: 0,
      a: 0,
      history: [],
      lastSample: -1,
    };
  }

  function createCollisionState() {
    return {
      t: 0,
      x1: COLLISION.start1,
      x2: COLLISION.start2,
      v1: COLLISION.v1,
      v2: COLLISION.v2,
      history1: [],
      history2: [],
      lastSample: -1,
    };
  }

  // 3D world: helix axis along +z (up on screen), B parallel to it.
  function createHelixState() {
    const omega = chargeSign() * OMEGA_BASE * fieldStrength();
    const vPerp = HELIX.speed * Math.sin(HELIX.pitchAngle);
    const vPara = HELIX.speed * Math.cos(HELIX.pitchAngle);
    // 初始位置在 +x 轴上；正 omega 旋转 x→y，切向为 +y，负号反之
    return {
      t: 0,
      position: { x: vPerp / (Math.abs(omega) || OMEGA_BASE), y: 0, z: -HELIX.axisHalf },
      velocity: { x: 0, y: vPerp * Math.sign(omega || 1), z: vPara },
      speed: HELIX.speed,
      turns: 0,
      trail: [],
    };
  }

  function createGameState(levelIndex) {
    const level = GAME_LEVELS[levelIndex];
    return {
      t: 0,
      position: { ...level.start },
      velocity: { ...level.v0 },
      trail: [],
      status: "flying",   // flying | hit
      hitT: 0,
    };
  }

  // 当前关卡的场区,强度取自面板滑杆
  function gameRegions() {
    return GAME_LEVELS[currentGameLevel].regions.map((region) => (
      region.type === "E"
        ? { ...region, strength: Number(ui.gameE.value || 0) * GAME.eScale }
        : { ...region, strength: Number(ui.gameB.value || 0) * GAME.bScale }
    ));
  }

  // 楔块+斜面上的块: 广义坐标(X 楔子, s 块沿斜面), 约束被变量选取消掉
  const WEDGE = {
    groundY: 470, baseX: 240, height: 180, width: 260, // px, 斜面 AB 从右上到左下
    massWedge: 3, massBlock: 1, pxPerMeter: 68, s0: 0.8,
  };
  WEDGE.hypot = Math.hypot(WEDGE.width, WEDGE.height);
  WEDGE.sinT = WEDGE.height / WEDGE.hypot;
  WEDGE.cosT = WEDGE.width / WEDGE.hypot;
  WEDGE.maxS = WEDGE.hypot / WEDGE.pxPerMeter - 0.3;

  // 阿特伍德机: 2 坐标 1 约束 → 1 自由度
  const ATWOOD = {
    pulleyX: 480, pulleyY: 150, pulleyR: 34, topY: 190, pxPerMeter: 120,
    mass1: 1, maxDrop: 1.6,
  };

  // 火柴人:动作是固定关键帧序列(stick.js),播放速率由步速滑杆控制,
  // 腿与地面的接触、重心、平滑全部由求解器保证。跑步机模式:人定中间,地面滚动。
  const STICK = {
    groundY: 480, legLength: 84, rootX: 480,
  };

  function createStickState() {
    return {
      t: 0,
      scroll: 0,
      player: new window.StickActions.Player("walk"),
      pose: null,
    };
  }

  // 守卫战: 敌人带电粒子直线冲向你; 你放磁场(偏转)/电场(推走)/吸收区(湮灭)
  const WAR = {
    rootMin: 100, rootMax: 520, spawnBase: 2.2, hpBase: 5,
    fieldLife: 5, cooldown: 4,
    eStrength: 160, bStrength: 2.6,
  };

  function createWarState() {
    return {
      t: 0,
      hp: WAR.hpBase,
      status: "fighting",   // fighting | down
      player: new window.StickActions.Player("idle"),
      pose: null,
      rootX: 240,
      particles: [],        // { x, y, vx, vy, q, trail }
      seeds: [],            // 射出的技能种子 { type, x, y, tx, ty, vx, vy }
      fields: [],           // { type: "B"|"E"|"A", x, y, born, r, grow }
      cooldowns: { B: 0, E: 0, A: 0 },
      spawnTimer: 1.2,
      spawnInterval: WAR.spawnBase,
      score: { absorb: 0, deflect: 0 },
      wave: 1,
    };
  }

  // Hand-rolled perspective projection; the camera orbits the z axis.
  function project3D(point) {
    const cy = Math.cos(helixCamera.yaw);
    const sy = Math.sin(helixCamera.yaw);
    const x1 = point.x * cy - point.y * sy;
    const y1 = point.x * sy + point.y * cy;
    const cp = Math.cos(helixCamera.pitch);
    const sp = Math.sin(helixCamera.pitch);
    const y2 = y1 * cp - point.z * sp;
    const z2 = y1 * sp + point.z * cp;
    const scale = 900 / (900 + y2);
    return {
      x: HELIX.center.x + x1 * scale,
      y: HELIX.center.y - z2 * scale,
      s: scale,
    };
  }

  function stepTower(dt) {
    const state = towerState;
    state.t += dt;

    state.spawnTimer -= dt;
    if (state.spawnTimer <= 0) {
      const speed = 40 + state.wave * 3;
      state.enemies.push({ dist: 0, hp: 3, speed, baseSpeed: speed });
      state.spawned += 1;
      if (state.spawned % 5 === 0) state.wave += 1;
      state.spawnTimer = TD.spawnInterval;
    }

    const zone = TD.fieldZone;
    const fieldB = fieldStrength();
    for (const enemy of state.enemies) {
      const point = pathPointAt(enemy.dist);
      const inside = point.x >= zone.x && point.x <= zone.x + zone.w
        && point.y >= zone.y && point.y <= zone.y + zone.h;
      if (inside) {
        // 涡流阻尼：导体在磁场中受到的阻力正比于速度，B² 越强衰减越快
        enemy.speed = Math.max(12, enemy.speed * Math.exp(-TD.damping * fieldB * fieldB * dt));
      }
      enemy.dist += enemy.speed * dt;
    }
    for (let i = state.enemies.length - 1; i >= 0; i -= 1) {
      if (state.enemies[i].dist >= TD.totalLength - 6) {
        state.enemies.splice(i, 1);
        state.baseHp -= 1;
      }
    }
    if (state.baseHp <= 0) {
      const wave = state.wave;
      towerState = createTowerState();
      towerState.wave = wave;
      return;
    }

    state.aim = null;
    const claimed = new Set();
    for (const shot of state.projectiles) {
      if (shot.target) claimed.add(shot.target);
    }
    for (const tower of state.towers) {
      tower.cooldown -= dt;
      if (tower.cooldown > 0) continue;
      let target = null;
      for (const enemy of state.enemies) {
        if (claimed.has(enemy)) continue;
        if (!target || enemy.dist > target.dist) target = enemy;
      }
      if (!target) continue;
      const shot = towerAim(tower, target);
      if (!shot) continue;
      state.projectiles.push({
        x: tower.x, y: tower.y - 6, vx: shot.vx, vy: shot.vy, trail: [], life: 0, target,
      });
      claimed.add(target);
      tower.cooldown = TD.fireInterval;
      state.shots += 1;
      if (!state.aim) state.aim = { tower, vx: shot.vx, vy: shot.vy };
    }

    for (let i = state.projectiles.length - 1; i >= 0; i -= 1) {
      const shot = state.projectiles[i];
      shot.vy += TD.gravity * dt;
      shot.x += shot.vx * dt;
      shot.y += shot.vy * dt;
      shot.life += dt;
      shot.trail.push({ x: shot.x, y: shot.y });
      if (shot.trail.length > 16) shot.trail.shift();

      let hit = false;
      for (let j = state.enemies.length - 1; j >= 0; j -= 1) {
        const enemy = state.enemies[j];
        const point = pathPointAt(enemy.dist);
        if (Math.hypot(point.x - shot.x, point.y - shot.y) <= TD.enemyR + 3) {
          enemy.hp -= 1;
          state.hits += 1;
          if (enemy.hp <= 0) state.enemies.splice(j, 1);
          hit = true;
          break;
        }
      }
      if (hit || shot.life > 3 || shot.y > HEIGHT + 60) state.projectiles.splice(i, 1);
    }

    solution = {
      parts: {
        spawn: state.spawned,
        hit: state.hits,
        miss: Math.max(0, state.shots - state.hits),
      },
    };
  }

  function resetStates() {
    CIRCLE.radius = 170;
    CIRCLE.meters = 2.5;
    accelState = {
      t: 0, x: 0, v: ACCEL.v0, a: ACCEL.a, finished: false, history: [], lastSample: -1,
    };
    orbitState = {
      t: 0, theta: 0, thetaRaw: 0,
      position: { x: CIRCLE.x + CIRCLE.radius, y: CIRCLE.y },
      velocity: { x: 0, y: -ORBIT_SPEED_PX },
      speed: ORBIT_SPEED_PX, history: [], lastSample: -1,
      omega: ORBIT_SPEED_PX / CIRCLE.radius,
    };
    fieldState = createFieldState();
    frictionState = createFrictionState();
    inductionState = createInductionState();
    towerState = createTowerState();
    projectileState = createProjectileState();
    springState = createSpringState();
    collisionState = createCollisionState();
    helixState = createHelixState();
    gameState = createGameState(currentGameLevel);
    stickState = createStickState();
    warState = createWarState();
    wedgeState = { t: 0, X: 0, s: WEDGE.s0, V: 0, u: 0, historyV: [], historyU: [], lastSample: -1 };
    atwoodState = { t: 0, y: 0, w: 0, history: [], lastSample: -1 };
    warmWedge = null;
    warmAtwood = null;
    warmAccel = null;
    warmOrbit = null;
    warmField = null;
    warmInduction = null;
    warmProjectile = null;
    warmSpring = null;
    warmCollision = null;
    warmHelix = null;
    warmGame = null;
    interaction.dragging = null;
    interaction.hover = null;
    solution = null;
    dynamicWarm = null;
    running = true;
    updateInterface();
  }

  function record(state, value) {
    if (state.t - state.lastSample < 0.04) return;
    state.lastSample = state.t;
    state.history.push({ t: state.t, v: value });
    if (state.history.length > 900) state.history.shift();
  }

  function stepAccel(dt) {
    if (accelState.finished) return;
    const start = performance.now();
    const solved = accelSolver.solve(
      { x: accelState.x, v: accelState.v },
      { acceleration: ACCEL.a, maxDistance: 200 },
      warmAccel,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmAccel = solved.x;

    const impliedAccel = (solved.x[0] - accelState.v) / 0.05;
    const nextV = Math.max(0, accelState.v + impliedAccel * dt);
    accelState.x += 0.5 * (accelState.v + nextV) * dt;
    accelState.v = nextV;
    accelState.t += dt;
    accelState.a = accelState.a * 0.9 + impliedAccel * 0.1;

    record(accelState, accelState.v);
    if (accelState.x >= TRACK.distance) {
      accelState.x = TRACK.distance;
      accelState.finished = true;
      running = false;
      updateInterface();
    }
  }

  function stepOrbit(dt) {
    const start = performance.now();
    const solved = orbitSolver.solve(
      { position: orbitState.position, velocity: orbitState.velocity },
      { center: { x: CIRCLE.x, y: CIRCLE.y }, radius: CIRCLE.radius, targetSpeed: ORBIT_SPEED_PX },
      warmOrbit,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmOrbit = solved.x;

    const ax = (solved.x[0] - orbitState.velocity.x) / 0.05;
    const ay = (solved.x[1] - orbitState.velocity.y) / 0.05;
    const nextX = orbitState.velocity.x + ax * dt;
    const nextY = orbitState.velocity.y + ay * dt;
    orbitState.position.x += 0.5 * (orbitState.velocity.x + nextX) * dt;
    orbitState.position.y += 0.5 * (orbitState.velocity.y + nextY) * dt;
    orbitState.velocity = { x: nextX, y: nextY };
    orbitState.speed = Math.hypot(nextX, nextY);
    orbitState.t += dt;

    const raw = Math.atan2(-(orbitState.position.y - CIRCLE.y), orbitState.position.x - CIRCLE.x);
    let delta = raw - orbitState.thetaRaw;
    if (delta > Math.PI) delta -= Math.PI * 2;
    if (delta < -Math.PI) delta += Math.PI * 2;
    orbitState.theta += delta;
    orbitState.thetaRaw = raw;
    orbitState.omega = orbitState.speed / CIRCLE.radius;

    record(orbitState, orbitState.speed / PX_PER_M);
  }

  // The previous horizon slides forward by one step before it is reused as a
  // warm start, so the seed stays consistent with the new velocity.
  function shiftFieldWarm(warm, omega, dt) {
    if (!warm || warm.length !== lorentzSolver.horizon * 2) return null;
    const theta = omega * dt;
    const cos = Math.cos(theta);
    const sin = Math.sin(theta);
    const seed = new Float64Array(warm.length);
    const last = warm.length - 2;
    for (let offset = 0; offset < last; offset += 2) {
      seed[offset] = warm[offset + 2];
      seed[offset + 1] = warm[offset + 3];
    }
    seed[last] = cos * warm[last] - sin * warm[last + 1];
    seed[last + 1] = sin * warm[last] + cos * warm[last + 1];
    return seed;
  }

  function stepField(dt) {
    const inside = pointInField(fieldState.position);
    let nextX = fieldState.velocity.x;
    let nextY = fieldState.velocity.y;
    let stepAngle = 0;

    if (inside) {
      const omega = chargeSign() * OMEGA_BASE * fieldStrength();
      const start = performance.now();
      const solved = lorentzSolver.solve(
        { position: fieldState.position, velocity: fieldState.velocity },
        { omega },
        shiftFieldWarm(warmField, omega, lorentzSolver.timeStep),
      );
      solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
      solution = solved;
      warmField = solved.x;

      const solvedX = solved.x[0];
      const solvedY = solved.x[1];
      const cross = fieldState.velocity.x * solvedY - fieldState.velocity.y * solvedX;
      const dot = fieldState.velocity.x * solvedX + fieldState.velocity.y * solvedY;
      stepAngle = Math.atan2(cross, dot);
      const impliedOmega = stepAngle / lorentzSolver.timeStep;
      const turn = impliedOmega * dt;
      const turnCos = Math.cos(turn);
      const turnSin = Math.sin(turn);
      nextX = turnCos * fieldState.velocity.x - turnSin * fieldState.velocity.y;
      nextY = turnSin * fieldState.velocity.x + turnCos * fieldState.velocity.y;
      fieldState.omega = impliedOmega;
      fieldState.angle += turn;
    } else {
      solution = null;
      warmField = null;
      fieldState.omega = 0;
    }

    fieldState.position.x += 0.5 * (fieldState.velocity.x + nextX) * dt;
    fieldState.position.y += 0.5 * (fieldState.velocity.y + nextY) * dt;
    fieldState.velocity = { x: nextX, y: nextY };
    fieldState.speed = Math.hypot(nextX, nextY);
    fieldState.t += dt;
    if (inside && Math.abs(fieldState.omega) > 1e-3) {
      fieldState.radius = fieldState.speed / Math.abs(fieldState.omega);
    }

    if (fieldState.t - fieldState.lastSample >= 0.04) {
      fieldState.lastSample = fieldState.t;
      fieldState.history.push({
        t: fieldState.t,
        v: fieldState.speed / PX_PER_M,
        x: fieldState.position.x,
        y: fieldState.position.y,
      });
      if (fieldState.history.length > 900) fieldState.history.shift();
    }

    const { x, y } = fieldState.position;
    if (x < -80 || x > WIDTH + 80 || y < -80 || y > HEIGHT + 80) {
      fieldState = createFieldState();
      warmField = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepFriction(dt) {
    const start = performance.now();
    const solved = frictionSolver.solve(
      {
        velocityBlock: frictionState.velocityBlock,
        velocityBoard: frictionState.velocityBoard,
        blockX: frictionState.blockX,
        boardX: frictionState.boardX,
      },
      {
        mu: Number(ui.mu.value || 0.2),
        massBlock: FRICTION.massBlock,
        massBoard: FRICTION.massBoard,
        gravity: FRICTION.gravity,
        smoothing: 0.1,
        externalForce: getFrictionExternalForce(),
      },
      null,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;

    const accelBlock = (solved.x[0] - frictionState.velocityBlock) / 0.05;
    const accelBoard = (solved.x[1] - frictionState.velocityBoard) / 0.05;
    const nextBlock = clamp(frictionState.velocityBlock + accelBlock * dt, -40, 40);
    const nextBoard = clamp(frictionState.velocityBoard + accelBoard * dt, -40, 40);

    frictionState.blockX += 0.5 * (frictionState.velocityBlock + nextBlock) * dt;
    frictionState.boardX += 0.5 * (frictionState.velocityBoard + nextBoard) * dt;
    frictionState.srel += 0.5 * (
      (frictionState.velocityBlock - frictionState.velocityBoard)
      + (nextBlock - nextBoard)
    ) * dt;
    frictionState.velocityBlock = nextBlock;
    frictionState.velocityBoard = nextBoard;
    frictionState.friction = FRICTION.massBoard * accelBoard;
    frictionState.t += dt;

    if (frictionState.t - frictionState.lastSample >= 0.04) {
      frictionState.lastSample = frictionState.t;
      frictionState.historyBlock.push({ t: frictionState.t, v: nextBlock });
      frictionState.historyBoard.push({ t: frictionState.t, v: nextBoard });
      if (frictionState.historyBlock.length > 900) {
        frictionState.historyBlock.shift();
        frictionState.historyBoard.shift();
      }
    }

    const boardRight = frictionX(frictionState.boardX + FRICTION.boardWidth / 2);
    const boardLeft = frictionX(frictionState.boardX - FRICTION.boardWidth / 2);
    if (frictionState.t > 9 || boardRight > WIDTH - 40
      || frictionX(frictionState.blockX) > WIDTH - 30
      || frictionX(frictionState.blockX) < 50 || boardLeft < 20) {
      frictionState = createFrictionState();
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepInduction(dt) {
    const dragForce = getInductionForceFromDrag();
    let force;
    if (dragForce !== null) {
      force = dragForce;
      const clamped = clamp(force, 0.5, 6);
      if (Math.abs(clamped - Number(ui.force.value || 2)) > 0.01) {
        ui.force.value = String(Number(clamped.toFixed(1)));
        ui.forceValue.textContent = `${Number(clamped.toFixed(1))} N`;
      }
    } else {
      force = Number(ui.force.value || 2);
    }
    const switchClosed = ui.switchInput.checked;
    const start = performance.now();
    const solved = inductionSolver.solve(
      { v: inductionState.v, x: inductionState.x, current: inductionState.current },
      {
        force,
        switchClosed,
        mass: INDUCTION.mass,
        capacitance: INDUCTION.capacitance,
        field: INDUCTION.field,
        length: INDUCTION.length,
        resistance: INDUCTION.resistance,
      },
      warmInduction,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmInduction = solved.x;

    const acceleration = (solved.x[0] - inductionState.v) / 0.05;
    const nextV = Math.max(0, inductionState.v + acceleration * dt);
    inductionState.x += 0.5 * (inductionState.v + nextV) * dt;
    inductionState.v = nextV;
    inductionState.t += dt;
    inductionState.a = acceleration;

    const flux = INDUCTION.field * INDUCTION.length;
    const current = switchClosed
      ? flux * inductionState.v / INDUCTION.resistance
      : inductionState.current + dt * (
        flux * acceleration - inductionState.current / INDUCTION.capacitance
      ) / INDUCTION.resistance;
    inductionState.current = current;
    inductionState.ampere = flux * current;
    inductionState.powerF = force * inductionState.v;
    inductionState.powerR = current * current * INDUCTION.resistance;

    record(inductionState, inductionState.v);

    if (inductionState.x >= INDUCTION.maxX) {
      inductionState = createInductionState();
      warmInduction = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepProjectile(dt) {
    const start = performance.now();
    const solved = projectileSolver.solve(
      {
        position: { x: projectileState.x, y: projectileState.y },
        velocity: { x: projectileState.vx, y: projectileState.vy },
      },
      { gravity: PROJECTILE.gravity },
      warmProjectile,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmProjectile = solved.x;

    const ax = (solved.x[0] - projectileState.vx) / 0.05;
    const ay = (solved.x[1] - projectileState.vy) / 0.05;
    const nextVx = projectileState.vx + ax * dt;
    const nextVy = projectileState.vy + ay * dt;
    projectileState.x += 0.5 * (projectileState.vx + nextVx) * dt;
    projectileState.y += 0.5 * (projectileState.vy + nextVy) * dt;
    projectileState.vx = nextVx;
    projectileState.vy = nextVy;
    projectileState.t += dt;

    record(projectileState, projectileState.vy);
    projectileState.trail.push({ x: projectileState.x, y: projectileState.y });
    if (projectileState.trail.length > 260) projectileState.trail.shift();
    if (projectileState.y <= 0 && projectileState.t > 0.2) {
      // 落地：用当前面板上的初速度设置重新抛出
      const fresh = createProjectileState();
      fresh.history = projectileState.history.slice(-80);
      fresh.lastSample = projectileState.lastSample;
      projectileState = fresh;
      warmProjectile = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepSpring(dt) {
    const start = performance.now();
    const solved = springSolver.solve(
      { x: springState.x, v: springState.v },
      { stiffness: Number(ui.springK.value || 1.2), mass: SPRING.mass },
      warmSpring,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmSpring = solved.x;

    const implied = (solved.x[0] - springState.v) / 0.05;
    const nextV = clamp(springState.v + implied * dt, -60, 60);
    springState.x += 0.5 * (springState.v + nextV) * dt;
    springState.v = nextV;
    springState.a = springState.a * 0.9 + implied * 0.1;
    springState.t += dt;

    record(springState, springState.x);
  }

  function stepCollision(dt) {
    const mass2 = COLLISION.mass1 * Number(ui.massRatio.value || 1.5);
    // 接触瞬态很快：每个渲染帧拆 4 个子步，子步间重新求解接触力，
    // 用辛欧拉（先速度后位置）保证碰撞前后动能稳定
    const substeps = 4;
    const sub = dt / substeps;
    for (let s = 0; s < substeps; s += 1) {
      const start = performance.now();
      const solved = collisionSolver.solve(
        {
          x1: collisionState.x1, x2: collisionState.x2,
          v1: collisionState.v1, v2: collisionState.v2,
        },
        { mass1: COLLISION.mass1, mass2, minGap: COLLISION.bodyW },
        warmCollision,
      );
      solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
      solution = solved;
      warmCollision = solved.x;

      const a1 = (solved.x[0] - collisionState.v1) / 0.05;
      const a2 = (solved.x[1] - collisionState.v2) / 0.05;
      collisionState.v1 = clamp(collisionState.v1 + a1 * sub, -40, 40);
      collisionState.v2 = clamp(collisionState.v2 + a2 * sub, -40, 40);
      collisionState.x1 += collisionState.v1 * sub;
      collisionState.x2 += collisionState.v2 * sub;
    }
    collisionState.t += dt;

    if (collisionState.t - collisionState.lastSample >= 0.04) {
      collisionState.lastSample = collisionState.t;
      collisionState.history1.push({ t: collisionState.t, v: collisionState.v1 });
      collisionState.history2.push({ t: collisionState.t, v: collisionState.v2 });
      if (collisionState.history1.length > 900) {
        collisionState.history1.shift();
        collisionState.history2.shift();
      }
    }

    const far1 = collisionX(collisionState.x1) < 20 || collisionX(collisionState.x1) > WIDTH - 20;
    const far2 = collisionX(collisionState.x2) < 20 || collisionX(collisionState.x2) > WIDTH - 20;
    if (collisionState.t > 14 || (collisionState.t > 2 && far1 && far2)) {
      collisionState = createCollisionState();
      warmCollision = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepHelix(dt) {
    const omega = chargeSign() * OMEGA_BASE * fieldStrength();
    const start = performance.now();
    const solved = helixSolver.solve(
      { position: helixState.position, velocity: helixState.velocity },
      { omega },
      warmHelix,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmHelix = solved.x;

    // 取解出的第一步旋转，作用到当前速度上（与 2D 偏转场景同一套路）
    const sx = solved.x[0];
    const sy = solved.x[1];
    const sz = solved.x[2];
    const v = helixState.velocity;
    const cross = v.x * sy - v.y * sx;
    const dot = v.x * sx + v.y * sy;
    const stepAngle = Math.atan2(cross, dot);
    const impliedOmega = stepAngle / helixSolver.timeStep;
    const turn = impliedOmega * dt;
    const turnCos = Math.cos(turn);
    const turnSin = Math.sin(turn);
    const next = {
      x: turnCos * v.x - turnSin * v.y,
      y: turnSin * v.x + turnCos * v.y,
      z: v.z + (sz - v.z) / helixSolver.timeStep * dt,
    };
    helixState.position.x += 0.5 * (v.x + next.x) * dt;
    helixState.position.y += 0.5 * (v.y + next.y) * dt;
    helixState.position.z += 0.5 * (v.z + next.z) * dt;
    helixState.velocity = next;
    helixState.t += dt;
    helixState.turns += Math.abs(turn) / (Math.PI * 2);

    helixState.trail.push({ ...helixState.position });
    if (helixState.trail.length > 460) helixState.trail.shift();

    if (helixCamera.auto && !interaction.dragging) helixCamera.yaw += 0.1 * dt;

    if (helixState.position.z > HELIX.axisHalf + 30) {
      helixState = createHelixState();
      warmHelix = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepGame(dt) {
    const level = GAME_LEVELS[currentGameLevel];

    if (gameState.status === "hit") {
      gameState.hitT += dt;
      if (gameState.hitT > 2.2) {
        currentGameLevel = (currentGameLevel + 1) % GAME_LEVELS.length;
        gameState = createGameState(currentGameLevel);
        warmGame = null;
        solution = null;
        dynamicWarm = null;
        staticCache = { key: "", result: null };
      }
      return;
    }

    const start = performance.now();
    const solved = chargeSolver.solve(
      { position: gameState.position, velocity: gameState.velocity },
      { mass: 1, charge: 1, regions: gameRegions() },
      warmGame,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmGame = solved.x;

    const ax = (solved.x[0] - gameState.velocity.x) / 0.05;
    const ay = (solved.x[1] - gameState.velocity.y) / 0.05;
    const nextX = gameState.velocity.x + ax * dt;
    const nextY = gameState.velocity.y + ay * dt;
    gameState.position.x += 0.5 * (gameState.velocity.x + nextX) * dt;
    gameState.position.y += 0.5 * (gameState.velocity.y + nextY) * dt;
    gameState.velocity = { x: nextX, y: nextY };
    gameState.t += dt;
    gameState.trail.push({ ...gameState.position });
    if (gameState.trail.length > 300) gameState.trail.shift();

    const hitDistance = Math.hypot(
      gameState.position.x - level.target.x,
      gameState.position.y - level.target.y,
    );
    if (hitDistance <= GAME.hitRadius) {
      gameState.status = "hit";
      gameState.hitT = 0;
      return;
    }

    const { x, y } = gameState.position;
    if (x < -60 || x > WIDTH + 60 || y < -60 || y > HEIGHT + 60) {
      // 没打中:自动重发,玩家接着调参
      gameState = createGameState(currentGameLevel);
      warmGame = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepStick(dt) {
    const state = stickState;
    const rate = Number(ui.stickSpeed.value || 1);
    const step = dt * rate;
    const { key, targets } = state.player.advance(step);
    state.t += step;
    if (key === "walk" || key === "run") state.scroll += step * 130;

    const rootY = STICK.groundY;
    const toWorld = (p) => ({ x: STICK.rootX + p[0], y: rootY + p[1] });
    const rawFootL = toWorld(targets.footL);
    const rawFootR = toWorld(targets.footR);

    // 腿-地面接触目标: 脚的目标点落在地面上时, 必须精确踩在地面(不许悬浮/陷入)
    const contactL = rawFootL.y >= rootY - 1;
    const contactR = rawFootR.y >= rootY - 1;
    const footL = { x: rawFootL.x, y: contactL ? rootY : rawFootL.y, contact: contactL };
    const footR = { x: rawFootR.x, y: contactR ? rootY : rawFootR.y, contact: contactR };

    // 有脚踩地时, 骨盆不能高于腿长允许的几何上限(否则求解器两头打架)
    const pelvisRaw = toWorld(targets.pelvis);
    let pelvisY = pelvisRaw.y;
    if (contactL || contactR) {
      const spread = Math.max(
        contactL ? Math.abs(footL.x - pelvisRaw.x) : 0,
        contactR ? Math.abs(footR.x - pelvisRaw.x) : 0,
      );
      const hipMax = Math.sqrt(Math.max(STICK.legLength ** 2 - spread ** 2, 30 ** 2));
      pelvisY = Math.max(pelvisY, rootY - hipMax);
    }
    const pelvis = { x: pelvisRaw.x, y: pelvisY };

    const contactFeet = [
      ...(contactL ? [footL.x] : []),
      ...(contactR ? [footR.x] : []),
    ];
    const supportX = contactFeet.length > 0
      ? contactFeet.reduce((a, b) => a + b, 0) / contactFeet.length
      : pelvis.x;

    const start = performance.now();
    const solved = stickmanSolver.solve({
      footL,
      footR,
      pelvis,
      handL: toWorld(targets.handL),
      handR: toWorld(targets.handR),
      supportX,
      forward: 1,
      seed: state.pose || stickSeed(pelvis),
    }, state.pose);
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    state.pose = solved.x;
  }


  function stepWedge(dt) {
    const start = performance.now();
    const solved = wedgeSolver.solve(
      { V: wedgeState.V, u: wedgeState.u },
      {
        massWedge: WEDGE.massWedge, massBlock: WEDGE.massBlock,
        sin: WEDGE.sinT, cos: WEDGE.cosT,
        muFace: Number(ui.wedgeMuFace.value || 0),
        muGround: Number(ui.wedgeMuGround.value || 0),
      },
      warmWedge,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmWedge = solved.x;

    const aX = (solved.x[0] - wedgeState.V) / 0.05;
    const aS = (solved.x[1] - wedgeState.u) / 0.05;
    wedgeState.V = clamp(wedgeState.V + aX * dt, -60, 60);
    wedgeState.u = clamp(wedgeState.u + aS * dt, -60, 60);
    wedgeState.X += wedgeState.V * dt;
    wedgeState.s += wedgeState.u * dt;
    wedgeState.t += dt;

    if (wedgeState.t - wedgeState.lastSample >= 0.04) {
      wedgeState.lastSample = wedgeState.t;
      wedgeState.historyV.push({ t: wedgeState.t, v: wedgeState.V });
      wedgeState.historyU.push({ t: wedgeState.t, v: wedgeState.u });
      if (wedgeState.historyV.length > 900) {
        wedgeState.historyV.shift();
        wedgeState.historyU.shift();
      }
    }

    const edgePx = WEDGE.baseX + wedgeState.X * WEDGE.pxPerMeter;
    if (wedgeState.s >= WEDGE.maxS || edgePx < 40 || edgePx + WEDGE.width > 920) {
      wedgeState = { t: 0, X: 0, s: WEDGE.s0, V: 0, u: 0, historyV: [], historyU: [], lastSample: -1 };
      warmWedge = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepAtwood(dt) {
    const mass2 = ATWOOD.mass1 * Number(ui.atwoodRatio.value || 1.5);
    const start = performance.now();
    const solved = atwoodSolver.solve(
      { w: atwoodState.w },
      { mass1: ATWOOD.mass1, mass2 },
      warmAtwood,
    );
    solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
    solution = solved;
    warmAtwood = solved.x;

    const accel = (solved.x[0] - atwoodState.w) / 0.05;
    atwoodState.w = clamp(atwoodState.w + accel * dt, -40, 40);
    atwoodState.y += atwoodState.w * dt;
    atwoodState.t += dt;
    atwoodState.a = accel;

    record(atwoodState, atwoodState.w);

    if (Math.abs(atwoodState.y) > ATWOOD.maxDrop) {
      atwoodState = { t: 0, y: 0, w: 0, history: [], lastSample: -1 };
      warmAtwood = null;
      solution = null;
      dynamicWarm = null;
    }
  }

  function stepWar(dt) {
    const state = warState;
    state.t += dt;

    // 姿态: 基础待机, 被击触发 hurt; 倒地后播 fall, 播完定格在躺姿
    // fighting 与 down 都持续推进姿态(down 时 base 是躺姿循环)
    if (true) {
      const { targets } = state.player.advance(dt);
      const rootY = STICK.groundY;
      const toWorld = (p) => ({ x: state.rootX + p[0], y: rootY + p[1] });
      const rawL = toWorld(targets.footL);
      const rawR = toWorld(targets.footR);
      const contactL = rawL.y >= rootY - 1;
      const contactR = rawR.y >= rootY - 1;
      const footL = { x: rawL.x, y: contactL ? rootY : rawL.y, contact: contactL };
      const footR = { x: rawR.x, y: contactR ? rootY : rawR.y, contact: contactR };
      const pelvisRaw = toWorld(targets.pelvis);
      let pelvisY = pelvisRaw.y;
      if (contactL || contactR) {
        const spread = Math.max(contactL ? Math.abs(footL.x - pelvisRaw.x) : 0,
          contactR ? Math.abs(footR.x - pelvisRaw.x) : 0);
        pelvisY = Math.max(pelvisY, rootY - Math.sqrt(Math.max(STICK.legLength ** 2 - spread ** 2, 30 ** 2)));
      }
      const contactXs = [contactL ? footL.x : null, contactR ? footR.x : null].filter((v) => v !== null);
      const start = performance.now();
      const solved = stickmanSolver.solve({
        footL, footR,
        pelvis: { x: pelvisRaw.x, y: pelvisY },
        handL: toWorld(targets.handL),
        handR: toWorld(targets.handR),
        shoulder: targets.shoulder ? toWorld(targets.shoulder) : null,
        supportX: contactXs.length ? contactXs.reduce((a, b) => a + b) / contactXs.length : pelvisRaw.x,
        forward: 1,
        seed: state.pose || stickSeed({ x: pelvisRaw.x, y: pelvisY }),
      }, state.pose);
      solveMs = solveMs * 0.9 + (performance.now() - start) * 0.1;
      solution = solved;
      state.pose = solved.x;
    }

    // 技能种子: 从火柴人射出, 飞到目标点后张开成场(半径渐大)
    for (let i = state.seeds.length - 1; i >= 0; i -= 1) {
      const seed = state.seeds[i];
      seed.x += seed.vx * dt;
      seed.y += seed.vy * dt;
      if (Math.hypot(seed.x - seed.tx, seed.y - seed.ty) < 14) {
        state.fields.push({
          type: seed.type, x: seed.tx, y: seed.ty,
          born: state.t, r: 6, grow: true,
        });
        state.seeds.splice(i, 1);
      }
    }
    for (const field of state.fields) {
      if (field.grow) {
        const full = field.type === "A" ? 56 : 84;
        field.r = Math.min(full, field.r + dt * 260);
        if (field.r >= full) field.grow = false;
      }
    }

    // 冷却与出怪
    for (const key of Object.keys(state.cooldowns)) {
      state.cooldowns[key] = Math.max(0, state.cooldowns[key] - dt);
    }
    state.spawnTimer -= dt;
    if (state.spawnTimer <= 0 && state.status === "fighting") {
      const speed = 110 + state.wave * 14 + Math.random() * 30;
      const y = 150 + Math.random() * 260;
      const dx = state.rootX - (WIDTH + 20);
      const dy = STICK.groundY - 60 - y;
      const norm = Math.hypot(dx, dy) || 1;
      state.particles.push({
        x: WIDTH + 20, y,
        vx: (dx / norm) * speed, vy: (dy / norm) * speed,
        q: Math.random() < 0.5 ? 1 : -1,
        trail: [],
      });
      state.spawnTimer = state.spawnInterval;
      if (state.wave < 9 && state.t > state.wave * 14) {
        state.wave += 1;
        state.spawnInterval = Math.max(0.7, state.spawnInterval * 0.86);
      }
    }

    // 粒子运动 + 技能场作用 + 命中
    const pelvis = state.pose ? { x: state.pose[0], y: state.pose[1] } : { x: state.rootX, y: STICK.groundY - 80 };
    const aliveFields = state.fields.filter((f) => state.t - f.born < WAR.fieldLife);
    state.fields = aliveFields;
    for (let i = state.particles.length - 1; i >= 0; i -= 1) {
      const p = state.particles[i];
      let fx = 0;
      let fy = 0;
      let absorbed = false;
      for (const field of aliveFields) {
        const dist = Math.hypot(p.x - field.x, p.y - field.y);
        if (field.type === "A") {
          if (dist < field.r) absorbed = true;
        } else if (dist < field.r) {
          if (field.type === "B") {
            // 洛伦兹力: q·v×B, B 出纸面; 正负电荷偏转方向相反
            fx += p.q * p.vy * WAR.bStrength;
            fy += -p.q * p.vx * WAR.bStrength;
          } else {
            // 匀强电场向上, 把粒子推飞出屏幕
            fy -= WAR.eStrength;
          }
        }
      }
      if (absorbed) {
        state.score.absorb += 1;
        state.particles.splice(i, 1);
        continue;
      }
      p.vx += fx * dt;
      p.vy += fy * dt;
      p.x += p.vx * dt;
      p.y += p.vy * dt;
      p.trail.push({ x: p.x, y: p.y });
      if (p.trail.length > 18) p.trail.shift();

      if (state.status === "fighting" && Math.hypot(p.x - pelvis.x, p.y - pelvis.y) < 30) {
        state.hp -= 1;
        state.particles.splice(i, 1);
        if (state.hp <= 0) {
          state.status = "down";
          state.player.setBase("down");
          state.player.queue = [];
          state.player.shot = { key: "fall", t: 0 };
        } else {
          state.player.trigger("hurt");
        }
        continue;
      }
      if (p.x < -40 || p.x > WIDTH + 60 || p.y < -40 || p.y > HEIGHT + 40) {
        state.score.deflect += 1;
        state.particles.splice(i, 1);
      }
    }
  }

  // 站立姿态的初始种子(10 关节: 无头关节, 头绘制时派生)
  function stickSeed(pelvis) {
    const g = STICK.groundY;
    return new Float64Array([
      pelvis.x, pelvis.y,                       // pelvis
      pelvis.x, pelvis.y - 52,                  // shoulder
      pelvis.x - 4, pelvis.y - 20,              // elbowL
      pelvis.x - 8, pelvis.y + 4,               // handL
      pelvis.x + 4, pelvis.y - 20,              // elbowR
      pelvis.x + 8, pelvis.y + 4,               // handR
      pelvis.x + 4, pelvis.y + 42,              // kneeL
      pelvis.x - 20, g,                         // footL
      pelvis.x - 4, pelvis.y + 42,              // kneeR
      pelvis.x + 20, g,                         // footR
    ]);
  }

  // ---------------------------------------------------------------------------
  // Scene description. Text is the only primitive that is placed by the solver;
  // geometry (lines, ticks, arcs, panels) is declared and passes straight through.
  // Both go into the same solveScene call.
  // ---------------------------------------------------------------------------

  function mkText(id, text, x, y, color, options = {}) {
    const w = options.w ?? Math.max(16, text.length * 6 + 8);
    const h = options.h ?? 14;
    return {
      id, kind: "text", text, color, w, h,
      x, y,
      anchor: { x, y },
      weight: options.weight ?? 20,
      collide: options.collide ?? true,
      boxed: options.boxed ?? false,
      avoid: options.avoid ?? [],
      font: options.font ?? FONT_SMALL,
      align: options.align ?? "center",
      baseline: options.baseline ?? "middle",
    };
  }

  function arrowElement(id, base, tipX, tipY, color, width = 2) {
    const x = clamp(tipX, 8, WIDTH - 8);
    const y = clamp(tipY, 8, HEIGHT - 8);
    return {
      id, kind: "arrow", base,
      x, y,
      anchor: { x, y },
      weight: 30,
      collide: false,
      color, lineWidth: width,
    };
  }

  function tagAnchor(x, y) {
    return { x: clamp(x, 16, WIDTH - 16), y: clamp(y, 16, HEIGHT - 16) };
  }

  function buildStaticAccel() {
    const elements = [];
    elements.push({
      id: "track", kind: "line",
      points: [{ x: TRACK.x0, y: TRACK.y }, { x: TRACK.x1, y: TRACK.y }],
      color: "#3a4854", lineWidth: 2,
    });
    elements.push({
      id: "start-line", kind: "line",
      points: [{ x: TRACK.x0, y: TRACK.y - 46 }, { x: TRACK.x0, y: TRACK.y + 4 }],
      color: "rgba(99,230,212,.45)", lineWidth: 1, dash: [4, 6],
    });
    elements.push({ id: "finish-flag", kind: "flag", x: TRACK.x1 + 2, y: TRACK.y - 42 });

    for (let meters = 0; meters <= TRACK.distance; meters += 5) {
      const x = trackX(meters);
      const major = meters % 10 === 0;
      elements.push({
        id: `tick-${meters}`, kind: "tick", x, y: TRACK.y, height: major ? 9 : 5,
        color: major ? "rgba(150,170,184,.5)" : "rgba(110,130,145,.28)", lineWidth: 1,
      });
      if (major) {
        elements.push(mkText(`tick-label-${meters}`, String(meters), x, TRACK.y + 20, "#7f8d9b", {
          weight: 40, w: 18, h: 14,
        }));
      }
    }
    elements.push(mkText("axis-x", "x / m", TRACK.x1 - 40, TRACK.y + 32, "#7f8d9b", {
      weight: 40, w: 40,
    }));
    elements.push(mkText("flag-label", "40 m", TRACK.x1 - 22, TRACK.y - 54, "#7f8d9b", {
      weight: 40, w: 34,
    }));
    return elements;
  }

  function buildStaticOrbit() {
    return [
      {
        id: "orbit", kind: "circle", center: { x: CIRCLE.x, y: CIRCLE.y }, radius: CIRCLE.radius,
        color: "rgba(126,166,255,.34)", lineWidth: 1.2, dash: [4, 7],
      },
      {
        id: "center-cross", kind: "cross", x: CIRCLE.x, y: CIRCLE.y, size: 7,
        color: "rgba(160,178,192,.5)", lineWidth: 1,
      },
      { id: "center-dot", kind: "dot", x: CIRCLE.x, y: CIRCLE.y, radius: 2.5, color: "#8fa3b2" },
      {
        id: "base-ray", kind: "line",
        points: [{ x: CIRCLE.x, y: CIRCLE.y }, { x: CIRCLE.x + 72, y: CIRCLE.y }],
        color: "rgba(243,201,105,.3)", lineWidth: 1,
      },
    ];
  }

  function buildStaticFriction() {
    return [
      {
        id: "ground", kind: "line",
        points: [{ x: 80, y: FRICTION.groundY }, { x: 900, y: FRICTION.groundY }],
        color: "#3a4854", lineWidth: 2,
      },
      {
        id: "ground-hatch", kind: "line",
        points: [
          { x: 80, y: FRICTION.groundY + 8 },
          { x: 900, y: FRICTION.groundY + 8 },
        ],
        color: "rgba(126,153,169,.18)", lineWidth: 1, dash: [10, 10],
      },
      mkText("ground-label", "光滑地面 · μ = 0", 165, FRICTION.groundY + 34, "#7f8d9b", {
        weight: 40, w: 110, h: 14,
      }),
    ];
  }

  function buildStaticField() {
    const elements = [];
    elements.push({
      id: "field-region", kind: "rect",
      x: FIELD.x, y: FIELD.y, w: FIELD.w, h: FIELD.h,
      fill: "rgba(126,166,255,.045)", stroke: "rgba(126,166,255,.32)",
      lineWidth: 1.2, dash: [6, 6],
    });

    const spacing = 58;
    for (let gy = FIELD.y + 46; gy <= FIELD.y + FIELD.h - 24; gy += spacing) {
      for (let gx = FIELD.x + 30; gx <= FIELD.x + FIELD.w - 24; gx += spacing) {
        elements.push({
          id: `bmark-${gx}-${gy}`, kind: "times",
          x: gx, y: gy, size: 7,
          color: "rgba(126,166,255,.3)", lineWidth: 1,
        });
      }
    }

    elements.push(mkText("field-title", "B ⊗ 垂直纸面向里", FIELD.x + 16, FIELD.y + 20, "#8fa3b2", {
      weight: 40, w: 116, h: 14, align: "left",
    }));
    elements.push(mkText("field-entry-label", "入射", ENTRY.x + 8, ENTRY.y - 18, "#7f8d9b", {
      weight: 40, w: 28, h: 14,
    }));
    return elements;
  }

  function buildStaticInduction() {
    const top = INDUCTION.railTop;
    const bottom = INDUCTION.railBottom;
    const elements = [];

    elements.push({
      id: "induction-field", kind: "rect",
      x: 250, y: top + 2, w: 648, h: bottom - top - 4,
      fill: "rgba(126,166,255,.04)", stroke: "rgba(126,166,255,.3)",
      lineWidth: 1.2, dash: [6, 6],
    });
    for (let gy = top + 28; gy <= bottom - 18; gy += 34) {
      for (let gx = 268; gx <= 888; gx += 52) {
        elements.push({
          id: `induction-b-${gx}-${gy}`, kind: "times",
          x: gx, y: gy, size: 6,
          color: "rgba(126,166,255,.26)", lineWidth: 1,
        });
      }
    }

    elements.push({
      id: "rail-top", kind: "line",
      points: [{ x: INDUCTION.leftX, y: top }, { x: INDUCTION.rightX, y: top }],
      color: "#4a5a68", lineWidth: 2.5,
    });
    elements.push({
      id: "rail-bottom", kind: "line",
      points: [{ x: INDUCTION.leftX, y: bottom }, { x: INDUCTION.rightX, y: bottom }],
      color: "#4a5a68", lineWidth: 2.5,
    });
    elements.push({
      id: "rod-start", kind: "line",
      points: [{ x: INDUCTION.rodStartX, y: top - 8 }, { x: INDUCTION.rodStartX, y: bottom + 8 }],
      color: "rgba(99,230,212,.28)", lineWidth: 1, dash: [4, 6],
    });

    elements.push({
      id: "bus-top", kind: "line",
      points: [{ x: INDUCTION.leftX, y: top }, { x: INDUCTION.leftX, y: 325 }],
      color: "#4a5a68", lineWidth: 2.5,
    });
    elements.push({
      id: "bus-bottom", kind: "line",
      points: [{ x: INDUCTION.leftX, y: 363 }, { x: INDUCTION.leftX, y: bottom }],
      color: "#4a5a68", lineWidth: 2.5,
    });
    elements.push({ id: "switch-contact-top", kind: "dot", x: INDUCTION.leftX, y: 325, radius: 2.4, color: "#8fa3b2" });
    elements.push({ id: "switch-contact-bottom", kind: "dot", x: INDUCTION.leftX, y: 363, radius: 2.4, color: "#8fa3b2" });
    const switchClosed = ui.switchInput.checked;
    elements.push({
      id: "switch-blade", kind: "line",
      points: switchClosed
        ? [{ x: INDUCTION.leftX, y: 363 }, { x: INDUCTION.leftX, y: 325 }]
        : [{ x: INDUCTION.leftX, y: 363 }, { x: INDUCTION.leftX + 18, y: 331 }],
      color: switchClosed ? "#63e6d4" : "#7f8d9b", lineWidth: 2,
    });
    elements.push(mkText("switch-label", switchClosed ? "S 闭合" : "S 断开", 80, 344,
      switchClosed ? "#63e6d4" : "#8fa3b2", { weight: 60, w: 58, h: 14 }));

    elements.push({
      id: "cap-lead-top", kind: "line",
      points: [{ x: 160, y: top }, { x: 160, y: 338 }],
      color: "#4a5a68", lineWidth: 2,
    });
    elements.push({
      id: "cap-lead-bottom", kind: "line",
      points: [{ x: 160, y: 352 }, { x: 160, y: bottom }],
      color: "#4a5a68", lineWidth: 2,
    });
    elements.push({
      id: "cap-plate-top", kind: "line",
      points: [{ x: 143, y: 338 }, { x: 177, y: 338 }],
      color: "#b8c6d1", lineWidth: 2.5,
    });
    elements.push({
      id: "cap-plate-bottom", kind: "line",
      points: [{ x: 143, y: 352 }, { x: 177, y: 352 }],
      color: "#b8c6d1", lineWidth: 2.5,
    });
    elements.push(mkText("cap-label", "C", 188, 346, "#b8c6d1", {
      weight: 60, w: 14, h: 14,
    }));

    elements.push({
      id: "resistor", kind: "rect",
      x: 213, y: top - 7, w: 38, h: 14,
      fill: "#1b242d", stroke: "#8fa3b2", lineWidth: 1.4,
    });
    elements.push(mkText("resistor-label", "R", 232, top - 18, "#b8c6d1", {
      weight: 60, w: 14, h: 14,
    }));

    elements.push({
      id: "rail-dimension", kind: "line",
      points: [{ x: 920, y: top }, { x: 920, y: bottom }],
      color: "rgba(126,153,169,.4)", lineWidth: 1,
    });
    elements.push({
      id: "rail-dimension-top", kind: "line",
      points: [{ x: 914, y: top }, { x: 926, y: top }],
      color: "rgba(126,153,169,.55)", lineWidth: 1,
    });
    elements.push({
      id: "rail-dimension-bottom", kind: "line",
      points: [{ x: 914, y: bottom }, { x: 926, y: bottom }],
      color: "rgba(126,153,169,.55)", lineWidth: 1,
    });
    elements.push(mkText("rail-dimension-label", "L", 938, 350, "#7f8d9b", {
      weight: 60, w: 14, h: 14,
    }));

    elements.push(mkText("induction-source", "2024 全国甲卷 · 第 12 题", 150, 54, "#7f8d9b", {
      weight: 80, w: 160, h: 14,
    }));
    elements.push(mkText("induction-params", "m = 1 kg   L = 1 m   R = 1 Ω   C = 2 F", 150, 78, "#8fa3b2", {
      weight: 80, w: 220, h: 14,
    }));
    elements.push(mkText("induction-question", "第(1)问：当 P_F = 2P_R 时，v = ?", 150, 102, "#63e6d4", {
      weight: 80, w: 220, h: 14,
    }));
    elements.push(mkText("induction-field-title", "B ⊗ 垂直纸面向里", 776, 276, "#7ea6ff", {
      weight: 60, w: 118, h: 14,
    }));
    return elements;
  }

  function buildStaticTower() {
    const elements = [];
    elements.push({
      id: "td-path", kind: "polyline", points: TD.path,
      color: "#26333e", lineWidth: 24,
    });
    elements.push({
      id: "td-path-center", kind: "polyline", points: TD.path,
      color: "rgba(126,153,169,.28)", lineWidth: 1, dash: [7, 8],
    });

    // 磁场区：金属敌人穿过时受涡流阻尼而减速
    const zone = TD.fieldZone;
    elements.push({
      id: "td-zone", kind: "rect",
      x: zone.x, y: zone.y, w: zone.w, h: zone.h,
      fill: "rgba(124,196,255,.05)", stroke: "rgba(124,196,255,.45)", lineWidth: 1.2, dash: [5, 5],
    });
    for (let gx = zone.x + 30; gx < zone.x + zone.w - 12; gx += 56) {
      for (let gy = zone.y + 22; gy < zone.y + zone.h - 10; gy += 40) {
        elements.push({ id: `td-zone-mark-${gx}-${gy}`, kind: "times", x: gx, y: gy, size: 3, color: "rgba(124,196,255,.4)", lineWidth: 1 });
      }
    }
    elements.push(mkText("td-zone-label", "×B 涡流阻尼区", zone.x + zone.w / 2, zone.y - 12, "#7cc4ff", {
      w: 110, h: 14, font: FONT_TAG, collide: false, weight: 5,
    }));

    const end = TD.path[TD.path.length - 1];
    elements.push({
      id: "td-base", kind: "rect",
      x: end.x - 2, y: end.y - 54, w: 24, h: 54,
      fill: "rgba(243,201,105,.14)", stroke: "#f3c969", lineWidth: 1.6,
    });
    elements.push(mkText("td-base-label", "BASE", end.x + 14, end.y - 68, "#f3c969", {
      w: 36, h: 14, font: FONT_TAG, collide: false, weight: 6,
    }));
    elements.push(mkText("td-hint", "点击空地放置炮塔 · 拖动炮塔换位 · 弹道受重力 g", WIDTH / 2, 62, "#8796a2", {
      w: 300, h: 16, font: FONT_TAG, collide: false, weight: 4,
    }));
    return elements;
  }

  function buildDynamicTower(avoidBase) {
    const state = towerState;
    const elements = [];

    if (state.aim && ui.vectors.checked) {
      const points = [];
      let x = state.aim.tower.x;
      let y = state.aim.tower.y - 6;
      let vy = state.aim.vy;
      const vx = state.aim.vx;
      for (let k = 0; k < 110; k += 1) {
        points.push({ x, y });
        vy += TD.gravity * 0.02;
        x += vx * 0.02;
        y += vy * 0.02;
        if (y > HEIGHT - 10) break;
      }
      if (points.length > 1) {
        elements.push({
          id: "td-preview", kind: "polyline", points,
          color: "rgba(99,230,212,.26)", lineWidth: 1.3, dash: [4, 5],
        });
      }
    }

    state.enemies.forEach((enemy, index) => {
      const point = pathPointAt(enemy.dist);
      const slowed = enemy.speed < enemy.baseSpeed - 2;
      elements.push({
        id: `td-enemy-${index}`, kind: "rect",
        x: point.x - TD.enemyR, y: point.y - TD.enemyR,
        w: TD.enemyR * 2, h: TD.enemyR * 2,
        fill: slowed ? "rgba(124,196,255,.28)" : "rgba(255,120,109,.2)",
        stroke: slowed ? "#7cc4ff" : "#ff786d", lineWidth: 1.6,
      });
      elements.push({
        id: `td-hp-${index}`, kind: "rect",
        x: point.x - TD.enemyR, y: point.y - TD.enemyR - 8,
        w: Math.max(2, TD.enemyR * 2 * Math.max(0, enemy.hp) / 3), h: 3,
        fill: "#ff786d", stroke: "rgba(0,0,0,0)", lineWidth: 0,
      });
    });

    state.towers.forEach((tower, index) => {
      const active = interaction.dragging?.kind === "tower" && interaction.dragging.index === index;
      elements.push({
        id: `td-tower-${index}`, kind: "circle",
        x: tower.x, y: tower.y - 10, radius: TD.towerR,
        fill: active ? "rgba(99,230,212,.34)" : "rgba(99,230,212,.14)",
        stroke: "#63e6d4", lineWidth: active ? 3 : 2,
      });
      elements.push({
        id: `td-tower-core-${index}`, kind: "dot",
        x: tower.x, y: tower.y - 10, radius: 4, color: "#63e6d4",
      });
    });

    state.projectiles.forEach((shot, index) => {
      if (shot.trail.length > 1) {
        elements.push({
          id: `td-trail-${index}`, kind: "polyline", points: shot.trail,
          color: "rgba(243,201,105,.4)", lineWidth: 1.4,
        });
      }
      elements.push({
        id: `td-shot-${index}`, kind: "dot",
        x: shot.x, y: shot.y, radius: 3.4, color: "#f3c969",
      });
    });

    elements.push(mkText("td-wave", `WAVE ${state.wave} · HP ${Math.max(0, state.baseHp)}/${TD.baseHp}`, 150, 92, "#b8c6d1", {
      w: 148, h: 16, font: FONT_TAG, collide: false, weight: 6,
    }));
    return elements;
  }

  function buildStaticProjectile() {
    const elements = [];
    elements.push({
      id: "proj-ground", kind: "line",
      points: [{ x: 60, y: PROJECTILE.groundY }, { x: 920, y: PROJECTILE.groundY }],
      color: "#3a4854", lineWidth: 2,
    });
    elements.push({
      id: "proj-hatch", kind: "line",
      points: [{ x: 60, y: PROJECTILE.groundY + 8 }, { x: 920, y: PROJECTILE.groundY + 8 }],
      color: "rgba(126,153,169,.18)", lineWidth: 1, dash: [10, 10],
    });
    elements.push({
      id: "proj-origin", kind: "cross", x: PROJECTILE.originX, y: PROJECTILE.groundY, size: 6,
      color: "rgba(150,170,184,.5)", lineWidth: 1,
    });
    for (let meters = 0; meters <= 12; meters += 2) {
      const x = projectileX(meters);
      if (x > 920) break;
      elements.push({
        id: `proj-tick-${meters}`, kind: "tick", x, y: PROJECTILE.groundY, height: 7,
        color: "rgba(150,170,184,.45)", lineWidth: 1,
      });
      elements.push(mkText(`proj-tick-label-${meters}`, String(meters), x, PROJECTILE.groundY + 20, "#7f8d9b", {
        weight: 40, w: 18, h: 14,
      }));
    }
    elements.push(mkText("proj-axis-x", "x / m", 900, PROJECTILE.groundY + 34, "#7f8d9b", {
      weight: 40, w: 40,
    }));
    elements.push(mkText("proj-axis-y", "y", PROJECTILE.originX - 26, PROJECTILE.groundY - 130, "#7f8d9b", {
      weight: 40, w: 14,
    }));
    elements.push({
      id: "proj-axis-y-line", kind: "line",
      points: [
        { x: PROJECTILE.originX, y: PROJECTILE.groundY },
        { x: PROJECTILE.originX, y: PROJECTILE.groundY - 124 },
      ],
      color: "rgba(126,153,169,.35)", lineWidth: 1, dash: [3, 5],
    });
    return elements;
  }

  function buildStaticSpring() {
    const elements = [];
    elements.push({
      id: "spring-ground", kind: "line",
      points: [{ x: 80, y: SPRING.groundY }, { x: 900, y: SPRING.groundY }],
      color: "#3a4854", lineWidth: 2,
    });
    // 墙面与斜纹
    elements.push({
      id: "spring-wall", kind: "rect",
      x: SPRING.wallX - 26, y: SPRING.groundY - 130, w: 12, h: 130,
      fill: "rgba(126,153,169,.16)", stroke: "rgba(126,153,169,.4)", lineWidth: 1,
    });
    for (let i = 0; i < 7; i += 1) {
      const y = SPRING.groundY - 124 + i * 18;
      elements.push({
        id: `wall-hatch-${i}`, kind: "line",
        points: [{ x: SPRING.wallX - 26, y }, { x: SPRING.wallX - 36, y: y - 10 }],
        color: "rgba(126,153,169,.3)", lineWidth: 1,
      });
    }
    // 平衡位置刻度
    const eqX = springX(0);
    elements.push({
      id: "spring-eq", kind: "line",
      points: [{ x: eqX, y: SPRING.groundY - 52 }, { x: eqX, y: SPRING.groundY + 2 }],
      color: "rgba(243,201,105,.4)", lineWidth: 1, dash: [4, 6],
    });
    elements.push(mkText("spring-eq-label", "平衡位置 x = 0", eqX, SPRING.groundY + 22, "#f3c969", {
      weight: 40, w: 96, h: 14,
    }));
    elements.push(mkText("spring-k-label", "k 用右侧滑杆调节", 760, SPRING.groundY + 22, "#7f8d9b", {
      weight: 40, w: 116, h: 14,
    }));
    return elements;
  }

  function buildStaticCollision() {
    const elements = [];
    elements.push({
      id: "col-ground", kind: "line",
      points: [{ x: 80, y: COLLISION.groundY }, { x: 900, y: COLLISION.groundY }],
      color: "#3a4854", lineWidth: 2,
    });
    elements.push({
      id: "col-hatch", kind: "line",
      points: [{ x: 80, y: COLLISION.groundY + 8 }, { x: 900, y: COLLISION.groundY + 8 }],
      color: "rgba(126,153,169,.18)", lineWidth: 1, dash: [10, 10],
    });
    elements.push(mkText("col-ground-label", "光滑轨道 · μ = 0", 165, COLLISION.groundY + 30, "#7f8d9b", {
      weight: 40, w: 110, h: 14,
    }));
    elements.push(mkText("col-m1-tag", "m₁", collisionX(COLLISION.start1), COLLISION.groundY - 74, "#63e6d4", {
      weight: 40, w: 22, h: 14,
    }));
    elements.push(mkText("col-m2-tag", "m₂", collisionX(COLLISION.start2), COLLISION.groundY - 74, "#f3c969", {
      weight: 40, w: 22, h: 14,
    }));
    return elements;
  }

  function buildStaticHelix() {
    return [
      mkText("helix-hint", "拖动旋转视角 · B 沿 +z 轴", HELIX.center.x, 566, "#7f8d9b", {
        weight: 40, w: 190, h: 14,
      }),
    ];
  }

  function buildStaticGame() {
    const level = GAME_LEVELS[currentGameLevel];
    const elements = [];

    for (const region of level.regions) {
      if (region.type === "E") {
        elements.push({
          id: "game-e-region", kind: "rect",
          x: region.x, y: region.y, w: region.w, h: region.h,
          fill: "rgba(243,201,105,.05)", stroke: "rgba(243,201,105,.35)",
          lineWidth: 1.2, dash: [6, 6],
        });
        // 平行板 + 场强方向箭头
        const dirY = region.dirY ?? 1;
        for (let gx = region.x + 36; gx <= region.x + region.w - 20; gx += 52) {
          const midY = region.y + region.h / 2;
          elements.push(arrowElement(
            `game-e-arrow-${gx}`, { x: gx, y: midY - dirY * 26 }, gx, midY + dirY * 26,
            "rgba(243,201,105,.4)", 1.4,
          ));
        }
        elements.push(mkText("game-e-label", "匀强电场 E", region.x + region.w / 2, region.y + 18, "#f3c969", {
          weight: 40, w: 90, h: 14,
        }));
      } else {
        elements.push({
          id: "game-b-region", kind: "rect",
          x: region.x, y: region.y, w: region.w, h: region.h,
          fill: "rgba(126,166,255,.045)", stroke: "rgba(126,166,255,.32)",
          lineWidth: 1.2, dash: [6, 6],
        });
        for (let gy = region.y + 42; gy <= region.y + region.h - 24; gy += 56) {
          for (let gx = region.x + 34; gx <= region.x + region.w - 24; gx += 56) {
            elements.push({
              id: `game-b-${gx}-${gy}`, kind: "times",
              x: gx, y: gy, size: 6,
              color: "rgba(126,166,255,.3)", lineWidth: 1,
            });
          }
        }
        elements.push(mkText("game-b-label", "匀强磁场 B ⊗", region.x + region.w / 2, region.y + 18, "#7ea6ff", {
          weight: 40, w: 100, h: 14,
        }));
      }
    }

    // 起点 A 与目标 B
    elements.push({
      id: "game-start", kind: "circle",
      x: level.start.x, y: level.start.y, radius: 5,
      color: "rgba(99,230,212,.8)", lineWidth: 1.5,
    });
    elements.push(mkText("game-start-label", "A", level.start.x, level.start.y - 20, "#63e6d4", {
      weight: 40, w: 14, h: 14,
    }));
    elements.push({ id: "game-target-flag", kind: "flag", x: level.target.x + 2, y: level.target.y - 36 });
    elements.push({
      id: "game-target-ring", kind: "circle",
      x: level.target.x, y: level.target.y, radius: GAME.hitRadius,
      color: "rgba(243,201,105,.4)", lineWidth: 1.2, dash: [4, 5],
    });
    elements.push(mkText("game-target-label", "B", level.target.x, level.target.y - 46, "#f3c969", {
      weight: 40, w: 14, h: 14,
    }));

    elements.push(mkText("game-level-name", level.name, 120, 40, "#b8c6d1", {
      weight: 40, w: 150, h: 16, align: "left",
    }));
    elements.push(mkText("game-level-hint", level.hint, 480, 578, "#7f8d9b", {
      weight: 40, w: 620, h: 14,
    }));
    return elements;
  }

  function buildStaticStick() {
    return [
      {
        id: "stick-ground", kind: "line",
        points: [{ x: 60, y: STICK.groundY }, { x: 900, y: STICK.groundY }],
        color: "#3a4854", lineWidth: 2,
      },
      {
        id: "stick-hatch", kind: "line",
        points: [{ x: 60, y: STICK.groundY + 8 }, { x: 900, y: STICK.groundY + 8 }],
        color: "rgba(126,153,169,.18)", lineWidth: 1, dash: [10, 10],
      },
      mkText("stick-note", "每一帧姿态都是现解的,没有关键帧", 480, 556, "#7f8d9b", {
        weight: 40, w: 220, h: 14,
      }),
    ];
  }

  function buildStaticWedge() {
    return [
      {
        id: "wedge-ground", kind: "line",
        points: [{ x: 60, y: WEDGE.groundY }, { x: 900, y: WEDGE.groundY }],
        color: "#3a4854", lineWidth: 2,
      },
      {
        id: "wedge-hatch", kind: "line",
        points: [{ x: 60, y: WEDGE.groundY + 8 }, { x: 900, y: WEDGE.groundY + 8 }],
        color: "rgba(126,153,169,.18)", lineWidth: 1, dash: [10, 10],
      },
      mkText("wedge-theta", `θ = ${(Math.atan2(WEDGE.height, WEDGE.width) * 180 / Math.PI).toFixed(1)}°`,
        WEDGE.baseX + 226, WEDGE.groundY - 34, "#7f8d9b", { weight: 40, w: 70, h: 14 }),
    ];
  }

  function buildStaticAtwood() {
    const { pulleyX, pulleyY, pulleyR } = ATWOOD;
    return [
      {
        id: "atwood-ceiling", kind: "line",
        points: [{ x: pulleyX - 90, y: 60 }, { x: pulleyX + 90, y: 60 }],
        color: "#3a4854", lineWidth: 2,
      },
      {
        id: "atwood-hanger", kind: "line",
        points: [{ x: pulleyX, y: 60 }, { x: pulleyX, y: pulleyY - pulleyR }],
        color: "#3a4854", lineWidth: 2,
      },
      {
        id: "atwood-pulley", kind: "circle",
        x: pulleyX, y: pulleyY, radius: pulleyR,
        color: "rgba(150,170,184,.6)", lineWidth: 2,
      },
      { id: "atwood-axle", kind: "dot", x: pulleyX, y: pulleyY, radius: 3, color: "#8fa3b2" },
      mkText("atwood-dof", "2 坐标 − 1 约束 = 1 自由度", pulleyX, 96, "#7f8d9b", {
        weight: 40, w: 170, h: 14,
      }),
    ];
  }

  function buildStaticWar() {
    return [
      {
        id: "war-ground", kind: "line",
        points: [{ x: 60, y: STICK.groundY }, { x: 900, y: STICK.groundY }],
        color: "#3a4854", lineWidth: 2,
      },
      mkText("war-note", "拖动火柴人躲闪 · 点空地放技能场", 480, 556, "#7f8d9b", {
        weight: 40, w: 230, h: 14,
      }),
    ];
  }

  function buildStaticGraph() {
    const box = GRAPH;
    const vMax = graphValueMax();
    const elements = [
      {
        id: "graph-panel", kind: "panel",
        x: box.x - 26, y: box.y - 26, w: box.w + 44, h: box.h + 56,
        fill: "rgba(11,17,23,.86)", stroke: "rgba(80,103,118,.4)",
      },
      {
        id: "graph-axes", kind: "polyline",
        points: [
          { x: box.x, y: box.y },
          { x: box.x, y: box.y + box.h },
          { x: box.x + box.w, y: box.y + box.h },
        ],
        color: "rgba(126,153,169,.45)", lineWidth: 1,
      },
    ];

    let reference = null;
    if (graphBipolar()) {
      elements.push({
        id: "graph-zero-line", kind: "line",
        points: [
          { x: box.x, y: box.y + box.h / 2 },
          { x: box.x + box.w, y: box.y + box.h / 2 },
        ],
        color: "rgba(126,153,169,.3)", lineWidth: 1, dash: [3, 5],
      });
    }
    if (scene === "accel") {
      reference = [
        { x: graphX(0), y: graphY(ACCEL.v0) },
        { x: graphX(box.tMax), y: graphY(ACCEL.v0 + ACCEL.a * box.tMax) },
      ];
    } else if (scene === "orbit") {
      reference = [
        { x: graphX(0), y: graphY(CIRCLE.speed) },
        { x: graphX(box.tMax), y: graphY(CIRCLE.speed) },
      ];
    } else if (scene === "field") {
      const speed = FIELD_SPEED / PX_PER_M;
      reference = [
        { x: graphX(0), y: graphY(speed) },
        { x: graphX(box.tMax), y: graphY(speed) },
      ];
    } else if (scene === "induction") {
      if (ui.switchInput.checked) {
        const terminal = Number(ui.force.value || 2) / (
          INDUCTION.field * INDUCTION.field * INDUCTION.length * INDUCTION.length / INDUCTION.resistance
        );
        elements.push({
          id: "graph-terminal", kind: "line",
          points: [
            { x: graphX(0), y: graphY(terminal) },
            { x: graphX(box.tMax), y: graphY(terminal) },
          ],
          color: "rgba(243,201,105,.6)", lineWidth: 1, dash: [4, 5],
        });
        elements.push({
          id: "graph-half", kind: "line",
          points: [
            { x: graphX(0), y: graphY(terminal / 2) },
            { x: graphX(box.tMax), y: graphY(terminal / 2) },
          ],
          color: "rgba(255,120,109,.45)", lineWidth: 1, dash: [2, 4],
        });
        elements.push(mkText("graph-terminal-label", "v₀", box.x + box.w - 2, graphY(terminal) - 9, "#f3c969", {
          weight: 20, w: 18, align: "right", baseline: "alphabetic",
        }));
        elements.push(mkText("graph-half-label", "½v₀", box.x + box.w - 2, graphY(terminal / 2) - 9, "#ff786d", {
          weight: 20, w: 26, align: "right", baseline: "alphabetic",
        }));
      } else {
        elements.push(mkText("graph-open-label", "S 断开 · 无终端速度", box.x + box.w / 2, box.y - 16, "#8fa3b2", {
          weight: 20, w: 120, baseline: "alphabetic",
        }));
      }
    }
    if (reference) {
      elements.push({
        id: "graph-reference", kind: "line", points: reference,
        color: "rgba(243,201,105,.6)", lineWidth: 1, dash: [4, 5],
      });
    }

    elements.push(mkText("graph-title", graphTitle(), box.x - 16, box.y - 14, "#7f8d9b", {
      weight: 20, w: 24, align: "left", baseline: "alphabetic",
    }));
    elements.push(mkText("graph-zero", "0",
      box.x - 10, graphBipolar() ? box.y + box.h / 2 + 3 : box.y + box.h + 4, "#7f8d9b", {
        weight: 20, w: 12, baseline: "alphabetic",
      }));
    elements.push(mkText("graph-tmax", `${box.tMax}s`, box.x + box.w - 12, box.y + box.h + 14, "#7f8d9b", {
      weight: 20, w: 24, baseline: "alphabetic",
    }));
    elements.push(mkText("graph-vmax", String(vMax), box.x - 20, box.y + 4, "#7f8d9b", {
      weight: 20, w: 20, baseline: "alphabetic",
    }));
    if (graphBipolar()) {
      elements.push(mkText("graph-vmin", `−${vMax}`, box.x - 20, box.y + box.h + 4, "#7f8d9b", {
        weight: 20, w: 20, baseline: "alphabetic",
      }));
    }
    return elements;
  }

  function graphAvoidBoxes() {
    if (!ui.graph.checked) return [];
    const w = GRAPH.w + 44;
    const h = GRAPH.h + 56;
    const x = GRAPH.x - 26;
    const y = GRAPH.y - 26;
    return [{ x: x + w / 2, y: y + h / 2, hw: w / 2, hh: h / 2 }];
  }

  function buildDynamicAccel(avoidBase) {
    const elements = [];
    const carX = trackX(accelState.x);
    const carY = TRACK.y - 14;
    const carBox = { x: carX, y: carY, hw: 16, hh: 11 };
    const avoid = [carBox, ...avoidBase];

    if (solution && solution.trajectory) {
      elements.push({
        id: "future-track", kind: "polyline",
        points: solution.trajectory.map((point) => ({
          x: trackX(clamp(point.x, 0, TRACK.distance + 3)), y: carY,
        })),
        color: "rgba(99,230,212,.35)", lineWidth: 1.4, dash: [5, 6],
      });
    }

    elements.push({
      id: "travel", kind: "line",
      points: [{ x: TRACK.x0, y: TRACK.y - 3 }, { x: carX, y: TRACK.y - 3 }],
      color: "rgba(99,230,212,.16)", lineWidth: 2,
    });
    elements.push({ id: "car", kind: "node", variant: "car", x: carX, y: carY });

    if (ui.vectors.checked) {
      const vLength = clamp(accelState.v * 8, 8, 150);
      const aLength = clamp(accelState.a * 22, 6, 60);
      const vBase = { x: carX, y: carY - 34 };
      const aBase = { x: carX, y: carY + 40 };
      const vArrow = arrowElement("vec-v", vBase, vBase.x + vLength, vBase.y, "#63e6d4");
      const aArrow = arrowElement("vec-a", aBase, aBase.x + aLength, aBase.y, "#ff786d");
      elements.push(vArrow, aArrow);
      const vTag = tagAnchor(vArrow.x + 11, vBase.y);
      const aTag = tagAnchor(aArrow.x + 11, aBase.y);
      elements.push(mkText("tag-v", "v", vTag.x, vTag.y, "#63e6d4", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));
      elements.push(mkText("tag-a", "a", aTag.x, aTag.y, "#ff786d", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));
    }

    if (ui.labels.checked) {
      const vText = `v = ${accelState.v.toFixed(2)} m/s`;
      const aText = `a = ${accelState.a.toFixed(2)} m/s²`;
      elements.push(mkText("label-v", vText, carX, carY - 62, "#63e6d4", {
        weight: 0.12, w: labelWidth(vText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-a", aText, carX, carY + 60, "#ff786d", {
        weight: 0.12, w: labelWidth(aText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicOrbit(avoidBase) {
    const elements = [];
    const bx = orbitState.position.x;
    const by = orbitState.position.y;
    const ux = (bx - CIRCLE.x) / CIRCLE.radius;
    const uy = (by - CIRCLE.y) / CIRCLE.radius;
    const ballBox = { x: bx, y: by, hw: 11, hh: 11 };
    const centerBox = { x: CIRCLE.x, y: CIRCLE.y, hw: 9, hh: 9 };
    const avoid = [ballBox, centerBox, ...avoidBase];

    if (solution && solution.trajectory) {
      elements.push({
        id: "future-orbit", kind: "polyline",
        points: solution.trajectory.map((point) => ({ x: point.x, y: point.y })),
        color: "rgba(99,230,212,.35)", lineWidth: 1.4, dash: [5, 6],
      });
    }

    elements.push({
      id: "radius-line", kind: "line",
      points: [{ x: CIRCLE.x, y: CIRCLE.y }, { x: bx, y: by }],
      color: "rgba(184,198,209,.38)", lineWidth: 1,
    });

    if (ui.vectors.checked) {
      // 半径手柄：拖动半径线中点改变 R，ω、a_c、T 随之变化
      const hx = (CIRCLE.x + bx) / 2;
      const hy = (CIRCLE.y + by) / 2;
      const rActive = interaction.dragging?.handle === "orbit-radius";
      const rHover = interaction.hover === "orbit-radius";
      elements.push({
        id: "orbit-radius-handle", kind: "circle",
        x: hx, y: hy, radius: rActive ? 9 : rHover ? 8 : 6,
        fill: rActive ? "rgba(243,201,105,.9)" : "rgba(243,201,105,.22)",
        stroke: "#f3c969", lineWidth: 1.6,
      });
    }

    const shownTheta = ((orbitState.theta % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2);
    elements.push({
      id: "theta-arc", kind: "arc",
      x: CIRCLE.x, y: CIRCLE.y, radius: 56,
      start: 0, end: -shownTheta,
      color: "rgba(243,201,105,.75)", lineWidth: 1.4,
    });

    elements.push({ id: "ball", kind: "node", variant: "ball", x: bx, y: by });

    if (ui.vectors.checked) {
      const speed = orbitState.speed || 1;
      const tx = orbitState.velocity.x / speed;
      const ty = orbitState.velocity.y / speed;
      const centripetal = orbitState.speed * orbitState.speed / CIRCLE.radius;
      const length = clamp(centripetal * 0.32, 16, 60);
      const tangent = arrowElement("vec-tangent", { x: bx, y: by }, bx + tx * 58, by + ty * 58, "#63e6d4");
      const radial = arrowElement("vec-centripetal", { x: bx, y: by }, bx - ux * length, by - uy * length, "#ff786d");
      elements.push(tangent, radial);
      const tangentTag = tagAnchor(bx + tx * 70, by + ty * 70);
      const radialTag = tagAnchor(bx - ux * (length + 20), by - uy * (length + 20));
      elements.push(mkText("tag-tangent", "v", tangentTag.x, tangentTag.y, "#63e6d4", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));
      elements.push(mkText("tag-centripetal", "a_c", radialTag.x, radialTag.y, "#ff786d", {
        weight: 10, w: 22, h: 12, font: FONT_TAG, collide: false,
      }));
    }

    if (ui.labels.checked) {
      const midX = (CIRCLE.x + bx) / 2;
      const midY = (CIRCLE.y + by) / 2;
      const arcMid = shownTheta / 2;
      const speedText = `v = ${(orbitState.speed / PX_PER_M).toFixed(2)} m/s`;
      const acText = `a_c = ${(orbitState.speed * orbitState.speed / (CIRCLE.radius * PX_PER_M)).toFixed(2)} m/s²`;
      const rText = `R = ${CIRCLE.meters.toFixed(1)} m`;
      const thetaText = `θ = ${(shownTheta * 180 / Math.PI).toFixed(1)}°`;
      elements.push(mkText("label-v", speedText, bx + ux * 52 - uy * 22, by + uy * 52 + ux * 22, "#63e6d4", {
        weight: 0.12, w: labelWidth(speedText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-ac", acText, CIRCLE.x - ux * 84, CIRCLE.y - uy * 84, "#ff786d", {
        weight: 0.12, w: labelWidth(acText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-r", rText, midX + ux * 30, midY + uy * 30, "#b8c6d1", {
        weight: 0.12, w: labelWidth(rText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-theta", thetaText, CIRCLE.x + Math.cos(arcMid) * 100, CIRCLE.y - Math.sin(arcMid) * 100, "#f3c969", {
        weight: 0.12, w: labelWidth(thetaText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicField(avoidBase) {
    const elements = [];
    const { x: px, y: py } = fieldState.position;
    const velocity = fieldState.velocity;
    const speed = fieldState.speed || 1;
    const ux = velocity.x / speed;
    const uy = velocity.y / speed;
    const inside = pointInField(fieldState.position);
    const particleBox = { x: px, y: py, hw: 11, hh: 11 };
    const avoid = [particleBox, ...avoidBase];

    if (fieldState.history.length > 1) {
      elements.push({
        id: "field-trail", kind: "polyline",
        points: fieldState.history.map((sample) => ({ x: sample.x, y: sample.y })),
        color: "rgba(99,230,212,.55)", lineWidth: 1.6,
      });
    }

    const preview = [];
    if (inside && solution && solution.trajectory) {
      for (const point of solution.trajectory) {
        if (!pointInField(point)) break;
        preview.push(point);
      }
    } else {
      for (let k = 1; k <= 12; k += 1) {
        preview.push({ x: px + velocity.x * 0.05 * k, y: py + velocity.y * 0.05 * k });
      }
    }
    if (preview.length > 1) {
      elements.push({
        id: "field-preview", kind: "polyline", points: preview,
        color: "rgba(99,230,212,.34)", lineWidth: 1.4, dash: [5, 6],
      });
    }

    elements.push({
      id: "field-particle", kind: "node", variant: "charge",
      sign: chargeSign(), x: px, y: py,
    });

    if (ui.vectors.checked) {
      const vArrow = arrowElement("field-v", { x: px, y: py }, px + ux * 58, py + uy * 58, "#63e6d4");
      elements.push(vArrow);
      const vTag = tagAnchor(vArrow.x + ux * 12, vArrow.y + uy * 12);
      elements.push(mkText("field-tag-v", "v", vTag.x, vTag.y, "#63e6d4", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));

      if (inside) {
        const sign = chargeSign();
        const fx = sign * -uy;
        const fy = sign * ux;
        const length = 46;
        const fArrow = arrowElement("field-f", { x: px, y: py }, px + fx * length, py + fy * length, "#ff786d");
        elements.push(fArrow);
        const fTag = tagAnchor(fArrow.x + fx * 12, fArrow.y + fy * 12);
        elements.push(mkText("field-tag-f", "F", fTag.x, fTag.y, "#ff786d", {
          weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
        }));
      }
    }

    if (ui.labels.checked) {
      const vText = `v = ${(fieldState.speed / PX_PER_M).toFixed(2)} m/s`;
      elements.push(mkText("field-label-v", vText, px + ux * 78 - uy * 26, py + uy * 78 + ux * 26, "#63e6d4", {
        weight: 0.12, w: labelWidth(vText), h: 18, boxed: true, avoid,
      }));
      if (inside && fieldState.radius > 0) {
        const sign = chargeSign();
        const rText = `r = ${(fieldState.radius / PX_PER_M).toFixed(2)} m`;
        elements.push(mkText("field-label-r", rText, px + sign * -uy * 56, py + sign * ux * 56, "#b8c6d1", {
          weight: 0.12, w: labelWidth(rText), h: 18, boxed: true, avoid,
        }));
      }
    }
    return elements;
  }

  function buildDynamicFriction(avoidBase) {
    const elements = [];
    const boardW = FRICTION.boardWidth * PX_PER_M;
    const boardH = FRICTION.boardHeight * PX_PER_M;
    const blockW = FRICTION.blockWidth * PX_PER_M;
    const blockH = FRICTION.blockHeight * PX_PER_M;
    const boardCenter = frictionX(frictionState.boardX);
    const boardTop = FRICTION.groundY - boardH;
    const blockCenter = frictionX(frictionState.blockX);
    const blockTop = boardTop - blockH;
    const blockBox = { x: blockCenter, y: blockTop + blockH / 2, hw: blockW / 2, hh: blockH / 2 };
    const boardBox = { x: boardCenter, y: boardTop + boardH / 2, hw: boardW / 2, hh: boardH / 2 };
    const avoid = [blockBox, boardBox, ...avoidBase];

    elements.push({
      id: "board", kind: "rect",
      x: boardCenter - boardW / 2, y: boardTop, w: boardW, h: boardH,
      fill: "#33414d", stroke: "#5b6b7a", lineWidth: 1.5,
    });
    elements.push({
      id: "block", kind: "rect",
      x: blockCenter - blockW / 2, y: blockTop, w: blockW, h: blockH,
      fill: "rgba(99,230,212,.9)", stroke: "#8ff6e8", lineWidth: 1.2,
    });

    const relative = frictionState.velocityBlock - frictionState.velocityBoard;
    const direction = Math.sign(relative) || 1;
    if (Math.abs(relative) > 0.05) {
      const blockTip = { x: blockCenter - direction * 38, y: boardTop - 6 };
      const boardTip = { x: blockCenter + direction * 38, y: boardTop + 6 };
      elements.push({
        id: "block-friction", kind: "arrow",
        base: { x: blockCenter, y: blockTop + blockH - 6 },
        x: blockTip.x, y: blockTip.y, anchor: { ...blockTip },
        weight: 30, collide: false, color: "#ff786d", lineWidth: 2,
      });
      elements.push({
        id: "board-friction", kind: "arrow",
        base: { x: blockCenter, y: boardTop + 6 },
        x: boardTip.x, y: boardTip.y, anchor: { ...boardTip },
        weight: 30, collide: false, color: "#ff786d", lineWidth: 2,
      });
    }

    if (ui.vectors.checked) {
      const blockLength = clamp(frictionState.velocityBlock * 34, 0, 140);
      const boardLength = clamp(frictionState.velocityBoard * 34, 0, 140);
      if (blockLength > 4) {
        elements.push(arrowElement(
          "block-v", { x: blockCenter, y: blockTop - 18 },
          blockCenter + blockLength, blockTop - 18, "#63e6d4",
        ));
      }
      if (boardLength > 4) {
        elements.push(arrowElement(
          "board-v", { x: boardCenter, y: FRICTION.groundY + 16 },
          boardCenter + boardLength, FRICTION.groundY + 16, "#f3c969",
        ));
      }

      // 可拖拽外力 F_ext 作用在滑块上：拖手柄改变大小与方向，松开保持
      const forceBase = getFrictionForceBase();
      let forceTip;
      if (interaction.dragging && interaction.dragging.handle === "friction-force-tip") {
        forceTip = {
          x: forceBase.x + interaction.dragging.dx,
          y: forceBase.y + interaction.dragging.dy,
        };
      } else {
        forceTip = { x: forceBase.x + frictionState.externalForce * 24, y: forceBase.y };
      }
      const fExt = frictionState.externalForce;
      if (Math.abs(fExt) > 0.05) {
        const fArrow = arrowElement("friction-ext-f", forceBase, forceTip.x, forceTip.y, "#7cc4ff");
        elements.push(fArrow);
      }
      const fLabel = `F = ${fExt.toFixed(2)} N`;
      elements.push(mkText("friction-ext-f-label", fLabel, forceBase.x, forceBase.y - 22, "#7cc4ff", {
        weight: 10, w: labelWidth(fLabel), h: 14, collide: false,
      }));
      const fHandleActive = interaction.dragging?.handle === "friction-force-tip";
      const fHandleHover = interaction.hover === "friction-force-tip";
      const fHandleR = fHandleActive ? 9 : fHandleHover ? 8 : 6;
      elements.push({
        id: "friction-force-handle", kind: "circle",
        x: forceTip.x, y: forceTip.y, radius: fHandleR,
        fill: fHandleActive ? "#7cc4ff" : "rgba(124,196,255,.45)",
        stroke: "#7cc4ff", lineWidth: 1.8,
      });
    }

    if (ui.labels.checked) {
      const v1Text = `v₁ = ${frictionState.velocityBlock.toFixed(2)} m/s`;
      const v2Text = `v₂ = ${frictionState.velocityBoard.toFixed(2)} m/s`;
      const muText = `μ = ${Number(ui.mu.value || 0.2).toFixed(2)}`;
      const relText = `相对位移 ${frictionState.srel.toFixed(2)} m`;
      elements.push(mkText("label-v1", v1Text, blockCenter, blockTop - 40, "#63e6d4", {
        weight: 0.4, w: labelWidth(v1Text), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-v2", v2Text, boardCenter, FRICTION.groundY + 40, "#f3c969", {
        weight: 0.4, w: labelWidth(v2Text), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-mu", muText, 140, 150, "#8fa3b2", {
        weight: 6, w: 74, h: 18, boxed: true,
      }));
      elements.push(mkText("label-rel", relText, 140, 182, "#b8c6d1", {
        weight: 6, w: labelWidth(relText), h: 18, boxed: true,
      }));
    }
    return elements;
  }

  function buildDynamicInduction(avoidBase) {
    const elements = [];
    const top = INDUCTION.railTop;
    const bottom = INDUCTION.railBottom;
    const rodX = inductionRodX(inductionState.x);
    const rodBox = { x: rodX, y: (top + bottom) / 2, hw: 10, hh: (bottom - top) / 2 + 4 };
    const avoid = [rodBox, ...avoidBase];

    const v = inductionState.v;
    const force = Number(ui.force.value || 2);
    const switchClosed = ui.switchInput.checked;
    const terminal = switchClosed
      ? force / (INDUCTION.field * INDUCTION.field * INDUCTION.length * INDUCTION.length / INDUCTION.resistance)
      : null;
    const ampere = inductionState.ampere;
    const current = inductionState.current;
    const ratio = inductionState.powerR > 1e-6 ? inductionState.powerF / inductionState.powerR : 0;

    elements.push({
      id: "induction-rod", kind: "line",
      points: [{ x: rodX, y: top }, { x: rodX, y: bottom }],
      color: "#e8eef3", lineWidth: 7,
    });
    elements.push({
      id: "induction-rod-cap", kind: "line",
      points: [{ x: rodX, y: top - 12 }, { x: rodX, y: top }],
      color: "rgba(232,238,243,.35)", lineWidth: 2,
    });

    if (ui.vectors.checked) {
      const vLength = clamp(v * 30, 6, 150);
      const faLength = clamp(ampere * 20, 0, 130);

      const vArrow = arrowElement("induction-v", { x: rodX, y: 350 }, rodX + vLength, 350, "#f3c969");
      elements.push(vArrow);
      const vTag = tagAnchor(vArrow.x + 12, 350);
      elements.push(mkText("induction-tag-v", "v", vTag.x, vTag.y, "#f3c969", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));

      const forceBase = { x: rodX, y: 268 };
      let forceTip;
      if (interaction.dragging && interaction.dragging.handle === "induction-force-tip") {
        forceTip = {
          x: forceBase.x + interaction.dragging.dx,
          y: forceBase.y + interaction.dragging.dy,
        };
      } else {
        const fPx = clamp(Number(ui.force.value || 2) * 18, -108, 108);
        forceTip = { x: forceBase.x + fPx, y: forceBase.y };
      }
      const forceDx = forceTip.x - forceBase.x;
      const forcePx = clamp(forceDx, -108, 108);
      const forceN = forcePx / 18;

      const fArrow = arrowElement("induction-f", forceBase, forceTip.x, forceTip.y, "#63e6d4");
      fArrow.hit = null;
      elements.push(fArrow);
      const fTag = tagAnchor(forceTip.x + 12, forceTip.y);
      const fLabel = forceN >= 0 ? "F" : "F ←";
      elements.push(mkText("induction-tag-f", fLabel, fTag.x, fTag.y, "#63e6d4", {
        weight: 10, w: 18, h: 12, font: FONT_TAG, collide: false,
      }));

      // 拖拽手柄：末端一个圆圈，可抓
      const handleActive = interaction.dragging?.handle === "induction-force-tip";
      const handleHover = interaction.hover === "induction-force-tip";
      const handleR = handleActive ? 9 : handleHover ? 8 : 6;
      elements.push({
        id: "induction-force-handle", kind: "circle",
        x: forceTip.x, y: forceTip.y, radius: handleR,
        fill: handleActive ? "#63e6d4" : "rgba(99,230,212,.45)",
        stroke: "#63e6d4", lineWidth: 1.8,
        hit: { kind: "circle", radius: 14 },
        interactive: {
          handle: "induction-force-tip",
          base: forceBase,
        },
      });
      // 水平虚线：只有 Fx 分量影响加速度，垂直分量是装饰
      if (Math.abs(forceTip.y - forceBase.y) > 4) {
        elements.push({
          id: "induction-force-proj", kind: "line",
          points: [forceTip, { x: forceTip.x, y: forceBase.y }],
          color: "rgba(99,230,212,.28)", lineWidth: 1, dash: [3, 3],
        });
      }
      const forceReadout = `F = ${forceN.toFixed(2)} N`;
      elements.push(mkText("induction-label-f-live", forceReadout, 76, 286, "#63e6d4", {
        weight: 16, w: labelWidth(forceReadout), h: 14, collide: false,
      }));

      if (faLength > 6) {
        const faArrow = arrowElement("induction-fa", { x: rodX, y: 432 }, rodX - faLength, 432, "#ff786d");
        elements.push(faArrow);
        const faTag = tagAnchor(faArrow.x - 14, 432);
        elements.push(mkText("induction-tag-fa", "F_A", faTag.x, faTag.y, "#ff786d", {
          weight: 10, w: 22, h: 12, font: FONT_TAG, collide: false,
        }));
      }

      if (current > 0.03) {
        elements.push({
          id: "induction-current", kind: "arrow",
          base: { x: rodX, y: 338 }, x: rodX, y: 362,
          anchor: { x: rodX, y: 362 },
          weight: 20, collide: false, color: "#b39ddb", lineWidth: 1.6,
        });
        elements.push(mkText("induction-tag-i", "I", rodX + 14, 350, "#b39ddb", {
          weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
        }));
      }
    }

    if (ui.labels.checked) {
      const vText = `v = ${v.toFixed(2)} m/s`;
      elements.push(mkText("induction-label-v", vText, rodX + 24, 240, "#f3c969", {
        weight: 0.12, w: labelWidth(vText), h: 18, boxed: true, avoid,
      }));
      const faText = `F_A = ${ampere.toFixed(2)} N`;
      elements.push(mkText("induction-label-fa", faText, rodX - 24, 458, "#ff786d", {
        weight: 0.12, w: labelWidth(faText), h: 18, boxed: true, avoid,
      }));
      const ratioText = `P_F / P_R = ${ratio.toFixed(2)}`;
      elements.push(mkText("induction-label-ratio", ratioText, 150, 124,
        Math.abs(ratio - 2) < 0.3 ? "#f3c969" : "#8fa3b2", {
          weight: 4, w: labelWidth(ratioText), h: 16, boxed: true,
        }));
      if (switchClosed && terminal > 0 && Math.abs(ratio - 2) < 0.3) {
        elements.push(mkText("induction-label-question", "P_F = 2P_R  →  v = v₀/2", rodX, 214, "#f3c969", {
          weight: 0.12, w: 150, h: 18, boxed: true, avoid,
        }));
      }
    }
    return elements;
  }

  function buildDynamicProjectile(avoidBase) {
    const elements = [];
    const bx = projectileX(projectileState.x);
    const by = projectileY(projectileState.y);
    const ballBox = { x: bx, y: by, hw: 11, hh: 11 };
    const avoid = [ballBox, ...avoidBase];

    if (projectileState.trail.length > 1) {
      elements.push({
        id: "proj-trail", kind: "polyline",
        points: projectileState.trail.map((p) => ({ x: projectileX(p.x), y: projectileY(p.y) })),
        color: "rgba(99,230,212,.5)", lineWidth: 1.8,
      });
    }
    if (solution && solution.trajectory) {
      elements.push({
        id: "proj-future", kind: "polyline",
        points: solution.trajectory
          .filter((p) => p.y >= -0.05)
          .map((p) => ({ x: projectileX(p.x), y: projectileY(p.y) })),
        color: "rgba(99,230,212,.35)", lineWidth: 1.4, dash: [5, 6],
      });
    }

    // 发射初速度 v0 箭头（可拖拽手柄改变大小与方向）
    if (ui.vectors.checked) {
      const v0Len = PROJECTILE.speed * 9;
      const tipX = PROJECTILE.originX + Math.cos(PROJECTILE.angle) * v0Len;
      const tipY = PROJECTILE.groundY - Math.sin(PROJECTILE.angle) * v0Len;
      elements.push(arrowElement("proj-v0", { x: PROJECTILE.originX, y: PROJECTILE.groundY }, tipX, tipY, "#f3c969", 2));
      const active = interaction.dragging?.handle === "projectile-launch";
      const hover = interaction.hover === "projectile-launch";
      elements.push({
        id: "proj-v0-handle", kind: "circle",
        x: tipX, y: tipY, radius: active ? 9 : hover ? 8 : 6,
        fill: active ? "rgba(243,201,105,.9)" : "rgba(243,201,105,.22)",
        stroke: "#f3c969", lineWidth: 1.6,
      });
      const v0Tag = tagAnchor(tipX + 12, tipY - 8);
      elements.push(mkText("tag-v0", "v₀", v0Tag.x, v0Tag.y, "#f3c969", {
        weight: 10, w: 16, h: 12, font: FONT_TAG, collide: false,
      }));
    }

    elements.push({ id: "proj-ball", kind: "node", variant: "ball", x: bx, y: by });

    if (ui.vectors.checked && projectileState.t > 0.05) {
      const vScale = 9;
      const vArrow = arrowElement("vec-v", { x: bx, y: by },
        bx + projectileState.vx * vScale, by - projectileState.vy * vScale, "#63e6d4");
      elements.push(vArrow);
      elements.push({
        id: "vec-vx", kind: "line",
        points: [{ x: bx, y: by }, { x: bx + projectileState.vx * vScale, y: by }],
        color: "rgba(126,166,255,.55)", lineWidth: 1.4, dash: [3, 3],
      });
      elements.push({
        id: "vec-vy", kind: "line",
        points: [{ x: bx + projectileState.vx * vScale, y: by },
          { x: bx + projectileState.vx * vScale, y: by - projectileState.vy * vScale }],
        color: "rgba(255,120,109,.55)", lineWidth: 1.4, dash: [3, 3],
      });
      const vTag = tagAnchor(vArrow.x + 10, vArrow.y - 6);
      elements.push(mkText("tag-pv", "v", vTag.x, vTag.y, "#63e6d4", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));
    }

    if (ui.labels.checked) {
      const vText = `v = ${Math.hypot(projectileState.vx, projectileState.vy).toFixed(2)} m/s`;
      const vyText = `v_y = ${projectileState.vy.toFixed(2)} m/s`;
      const hText = `h = ${projectileState.y.toFixed(2)} m`;
      elements.push(mkText("label-pv", vText, bx + 40, by - 40, "#63e6d4", {
        weight: 0.12, w: labelWidth(vText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-pvy", vyText, bx + 44, by + 40, "#ff786d", {
        weight: 0.12, w: labelWidth(vyText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-ph", hText, bx - 30, by - 60, "#b8c6d1", {
        weight: 0.12, w: labelWidth(hText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicSpring(avoidBase) {
    const elements = [];
    const bx = springX(springState.x);
    const by = SPRING.groundY - 22;
    const ballBox = { x: bx, y: by, hw: 16, hh: 16 };
    const avoid = [ballBox, ...avoidBase];

    // 弹簧：从墙面到振子的锯齿线，圈数固定、长度随位置拉伸
    const coil = [{ x: SPRING.wallX - 14, y: by }];
    const coils = 9;
    const endX = bx - 16;
    const span = endX - (SPRING.wallX - 14);
    for (let i = 1; i < coils; i += 1) {
      coil.push({
        x: SPRING.wallX - 14 + (span * i) / coils,
        y: by + (i % 2 === 0 ? -11 : 11),
      });
    }
    coil.push({ x: endX, y: by });
    elements.push({
      id: "spring-coil", kind: "polyline", points: coil,
      color: "#7ea6ff", lineWidth: 1.8,
    });

    // 未来位置：轨迹铺在轨道下方的参考线上
    if (solution && solution.trajectory) {
      elements.push({
        id: "spring-future", kind: "polyline",
        points: solution.trajectory.map((p) => ({
          x: springX(clamp(p.x, -2.2, 2.2)), y: SPRING.groundY + 46,
        })),
        color: "rgba(99,230,212,.3)", lineWidth: 1.4, dash: [4, 5],
      });
    }

    elements.push({ id: "spring-ball", kind: "node", variant: "car", x: bx, y: by });

    if (ui.vectors.checked) {
      const vLength = clamp(springState.v * 26, -120, 120);
      const aLength = clamp(-springState.a * 14, -70, 70);
      if (Math.abs(vLength) > 4) {
        elements.push(arrowElement("vec-sv", { x: bx, y: by - 32 }, bx + vLength, by - 32, "#63e6d4"));
        const vTag = tagAnchor(bx + vLength + Math.sign(vLength) * 12, by - 32);
        elements.push(mkText("tag-sv", "v", vTag.x, vTag.y, "#63e6d4", {
          weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
        }));
      }
      if (Math.abs(aLength) > 4) {
        elements.push(arrowElement("vec-sa", { x: bx, y: by + 34 }, bx + aLength, by + 34, "#ff786d"));
        const aTag = tagAnchor(bx + aLength + Math.sign(aLength) * 12, by + 34);
        elements.push(mkText("tag-sa", "a", aTag.x, aTag.y, "#ff786d", {
          weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
        }));
      }
    }

    if (ui.labels.checked) {
      const xText = `x = ${springState.x.toFixed(2)} m`;
      const vText = `v = ${springState.v.toFixed(2)} m/s`;
      const omega = Math.sqrt(Number(ui.springK.value || 1.2) / SPRING.mass);
      const tText = `T = ${(2 * Math.PI / omega).toFixed(2)} s`;
      elements.push(mkText("label-sx", xText, bx + 30, by - 62, "#63e6d4", {
        weight: 0.12, w: labelWidth(xText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-sv", vText, bx + 30, by + 62, "#ff786d", {
        weight: 0.12, w: labelWidth(vText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-st", tText, bx - 20, by - 88, "#f3c969", {
        weight: 0.12, w: labelWidth(tText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicCollision(avoidBase) {
    const elements = [];
    const ratio = Number(ui.massRatio.value || 1.5);
    const y1 = COLLISION.groundY - 17;
    const halfW = COLLISION.bodyW * COLLISION.pxPerMeter / 2;
    const x1 = collisionX(collisionState.x1);
    const x2 = collisionX(collisionState.x2);
    const box1 = { x: x1, y: y1, hw: halfW, hh: 18 };
    const box2 = { x: x2, y: y1, hw: halfW, hh: 18 };
    const avoid = [box1, box2, ...avoidBase];

    if (solution && solution.path1 && solution.path2) {
      elements.push({
        id: "col-future-1", kind: "polyline",
        points: solution.path1.map((p) => ({ x: collisionX(p.x), y: COLLISION.groundY + 34 })),
        color: "rgba(99,230,212,.3)", lineWidth: 1.4, dash: [4, 5],
      });
      elements.push({
        id: "col-future-2", kind: "polyline",
        points: solution.path2.map((p) => ({ x: collisionX(p.x), y: COLLISION.groundY + 44 })),
        color: "rgba(243,201,105,.3)", lineWidth: 1.4, dash: [4, 5],
      });
    }

    // 碰撞瞬间的火花标记
    if (Math.abs(collisionState.x1 + COLLISION.bodyW - collisionState.x2) < 0.03
      && collisionState.v1 - collisionState.v2 > 0.4) {
      elements.push({
        id: "col-flash", kind: "cross",
        x: (x1 + x2) / 2, y: y1 - 28, size: 10,
        color: "#f3c969", lineWidth: 2,
      });
    }

    elements.push({
      id: "col-body-1", kind: "rect",
      x: x1 - halfW, y: y1 - 18, w: halfW * 2, h: 36,
      fill: "#63e6d4", stroke: "rgba(99,230,212,.8)", lineWidth: 1,
    });
    elements.push({
      id: "col-body-2", kind: "rect",
      x: x2 - halfW, y: y1 - 18, w: halfW * 2, h: 36,
      fill: "#f3c969", stroke: "rgba(243,201,105,.8)", lineWidth: 1,
    });

    if (ui.vectors.checked) {
      const v1Len = clamp(collisionState.v1 * 26, -130, 130);
      const v2Len = clamp(collisionState.v2 * 26, -130, 130);
      if (Math.abs(v1Len) > 4) {
        elements.push(arrowElement("vec-c1", { x: x1, y: y1 - 34 }, x1 + v1Len, y1 - 34, "#63e6d4"));
      }
      if (Math.abs(v2Len) > 4) {
        elements.push(arrowElement("vec-c2", { x: x2, y: y1 - 52 }, x2 + v2Len, y1 - 52, "#f3c969"));
      }
    }

    if (ui.labels.checked) {
      const v1Text = `v₁ = ${collisionState.v1.toFixed(2)} m/s`;
      const v2Text = `v₂ = ${collisionState.v2.toFixed(2)} m/s`;
      const mass2 = COLLISION.mass1 * ratio;
      const pText = `P = ${(COLLISION.mass1 * collisionState.v1 + mass2 * collisionState.v2).toFixed(2)}`;
      const kText = `K = ${(0.5 * COLLISION.mass1 * collisionState.v1 ** 2 + 0.5 * mass2 * collisionState.v2 ** 2).toFixed(2)} J`;
      elements.push(mkText("label-c1", v1Text, x1, y1 - 66, "#63e6d4", {
        weight: 0.12, w: labelWidth(v1Text), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-c2", v2Text, x2, y1 - 84, "#f3c969", {
        weight: 0.12, w: labelWidth(v2Text), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-cp", pText, 200, 120, "#b8c6d1", {
        weight: 0.12, w: labelWidth(pText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-ck", kText, 200, 150, "#b8c6d1", {
        weight: 0.12, w: labelWidth(kText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicHelix(avoidBase) {
    const elements = [];
    const pos = helixState.position;
    const vel = helixState.velocity;
    const center = project3D(pos);
    const particleBox = { x: center.x, y: center.y, hw: 12, hh: 12 };
    const avoid = [particleBox, ...avoidBase];
    const omega = Math.abs(chargeSign() * OMEGA_BASE * fieldStrength());
    const fieldColor = "rgba(126,166,255,.22)";

    // 坐标轴：z 轴（B 方向）与过原点的 x/y 短轴
    const axisBottom = project3D({ x: 0, y: 0, z: -HELIX.axisHalf - 20 });
    const axisTop = project3D({ x: 0, y: 0, z: HELIX.axisHalf + 34 });
    elements.push({
      id: "helix-axis", kind: "line",
      points: [axisBottom, axisTop],
      color: "rgba(126,166,255,.5)", lineWidth: 1.2, dash: [6, 6],
    });
    const xAxis = project3D({ x: 150, y: 0, z: -HELIX.axisHalf });
    const yAxis = project3D({ x: 0, y: 150, z: -HELIX.axisHalf });
    const origin2d = project3D({ x: 0, y: 0, z: -HELIX.axisHalf });
    elements.push({ id: "helix-x-axis", kind: "line", points: [origin2d, xAxis], color: "rgba(255,120,109,.35)", lineWidth: 1 });
    elements.push({ id: "helix-y-axis", kind: "line", points: [origin2d, yAxis], color: "rgba(99,230,212,.3)", lineWidth: 1 });
    const zTag = tagAnchor(axisTop.x + 10, axisTop.y - 6);
    elements.push(mkText("helix-z-tag", "z · B", zTag.x, zTag.y, "#7ea6ff", {
      weight: 10, w: 26, h: 12, font: FONT_TAG, collide: false,
    }));

    // 匀强磁场线：绕轴六条，各带一支 +z 向箭头
    for (let i = 0; i < 6; i += 1) {
      const angle = (Math.PI / 3) * i + Math.PI / 6;
      const fx = Math.cos(angle) * 118;
      const fy = Math.sin(angle) * 118;
      const bottom = project3D({ x: fx, y: fy, z: -HELIX.axisHalf });
      const top = project3D({ x: fx, y: fy, z: HELIX.axisHalf });
      elements.push({
        id: `helix-field-${i}`, kind: "line", points: [bottom, top],
        color: fieldColor, lineWidth: 1,
      });
      const arrowBase = project3D({ x: fx, y: fy, z: 40 });
      const arrowTip = project3D({ x: fx, y: fy, z: 76 });
      elements.push(arrowElement(`helix-field-arrow-${i}`, arrowBase, arrowTip.x, arrowTip.y, "rgba(126,166,255,.4)", 1));
    }

    // 历史轨迹与未来轨迹
    if (helixState.trail.length > 1) {
      elements.push({
        id: "helix-trail", kind: "polyline",
        points: helixState.trail.map((p) => project3D(p)),
        color: "rgba(99,230,212,.55)", lineWidth: 2,
      });
    }
    if (solution && solution.trajectory) {
      elements.push({
        id: "helix-future", kind: "polyline",
        points: solution.trajectory.map((p) => project3D(p)),
        color: "rgba(99,230,212,.3)", lineWidth: 1.4, dash: [5, 6],
      });
    }

    // 半径参考线：轴上同高点 → 粒子
    const onAxis = project3D({ x: 0, y: 0, z: pos.z });
    elements.push({
      id: "helix-radius", kind: "line", points: [onAxis, center],
      color: "rgba(243,201,105,.5)", lineWidth: 1.2,
    });

    // 速度矢量（3D → 投影）
    if (ui.vectors.checked) {
      const tip3d = project3D({
        x: pos.x + vel.x * 0.42, y: pos.y + vel.y * 0.42, z: pos.z + vel.z * 0.42,
      });
      elements.push(arrowElement("helix-vec-v", center, tip3d.x, tip3d.y, "#63e6d4"));
      const paraTip = project3D({ x: pos.x, y: pos.y, z: pos.z + vel.z * 0.42 });
      elements.push(arrowElement("helix-vec-vp", center, paraTip.x, paraTip.y, "#f3c969", 1.4));
      const vTag = tagAnchor(tip3d.x + 10, tip3d.y - 8);
      elements.push(mkText("tag-hv", "v", vTag.x, vTag.y, "#63e6d4", {
        weight: 10, w: 12, h: 12, font: FONT_TAG, collide: false,
      }));
      const vpTag = tagAnchor(paraTip.x + 10, paraTip.y - 8);
      elements.push(mkText("tag-hvp", "v∥", vpTag.x, vpTag.y, "#f3c969", {
        weight: 10, w: 16, h: 12, font: FONT_TAG, collide: false,
      }));
    }

    elements.push({
      id: "helix-particle", kind: "node", variant: "charge",
      x: center.x, y: center.y, sign: chargeSign(),
    });

    if (ui.labels.checked) {
      const vPerp = Math.hypot(vel.x, vel.y);
      const rText = `r = ${(vPerp / (omega * PX_PER_M)).toFixed(2)} m`;
      const vpText = `v∥ = ${(vel.z / PX_PER_M).toFixed(2)} m/s`;
      const vtText = `v⊥ = ${(vPerp / PX_PER_M).toFixed(2)} m/s`;
      elements.push(mkText("label-hr", rText, (onAxis.x + center.x) / 2, (onAxis.y + center.y) / 2 - 22, "#f3c969", {
        weight: 0.12, w: labelWidth(rText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-hvp", vpText, center.x + 46, center.y - 34, "#f3c969", {
        weight: 0.12, w: labelWidth(vpText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("label-hvt", vtText, center.x + 46, center.y + 34, "#63e6d4", {
        weight: 0.12, w: labelWidth(vtText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicGame(avoidBase) {
    const level = GAME_LEVELS[currentGameLevel];
    const elements = [];
    const { x: bx, y: by } = gameState.position;
    const ballBox = { x: bx, y: by, hw: 11, hh: 11 };
    const targetBox = { x: level.target.x, y: level.target.y, hw: 16, hh: 20 };
    const avoid = [ballBox, targetBox, ...avoidBase];

    if (gameState.trail.length > 1) {
      elements.push({
        id: "game-trail", kind: "polyline",
        points: gameState.trail.map((p) => ({ x: p.x, y: p.y })),
        color: "rgba(99,230,212,.5)", lineWidth: 1.8,
      });
    }
    if (solution && solution.trajectory && gameState.status === "flying") {
      elements.push({
        id: "game-future", kind: "polyline",
        points: solution.trajectory.map((p) => ({ x: p.x, y: p.y })),
        color: "rgba(99,230,212,.32)", lineWidth: 1.4, dash: [5, 6],
      });
    }

    // 发射速度 v0(固定,不可调——能调的只有场)
    const vLen = 56;
    const vNorm = Math.hypot(level.v0.x, level.v0.y) || 1;
    elements.push(arrowElement(
      "game-v0", level.start,
      level.start.x + (level.v0.x / vNorm) * vLen,
      level.start.y + (level.v0.y / vNorm) * vLen,
      "rgba(99,230,212,.6)",
    ));
    elements.push(mkText("game-v0-tag", "v₀", level.start.x + (level.v0.x / vNorm) * (vLen + 14),
      level.start.y + (level.v0.y / vNorm) * (vLen + 14) - 6, "#63e6d4", {
        weight: 10, w: 16, h: 12, font: FONT_TAG, collide: false,
      }));

    elements.push({ id: "game-ball", kind: "node", variant: "charge", x: bx, y: by, sign: 1 });

    if (ui.labels.checked) {
      const eText = `E = ${Number(ui.gameE.value || 0).toFixed(1)}`;
      const bText = `B = ${Number(ui.gameB.value || 0).toFixed(1)}`;
      const hasE = level.regions.some((r) => r.type === "E");
      const hasB = level.regions.some((r) => r.type === "B");
      if (hasE) {
        elements.push(mkText("game-label-e", eText, 120, 74, "#f3c969", {
          weight: 0.12, w: 64, h: 18, boxed: true, avoid,
        }));
      }
      if (hasB) {
        elements.push(mkText("game-label-b", bText, 120, 100, "#7ea6ff", {
          weight: 0.12, w: 64, h: 18, boxed: true, avoid,
        }));
      }
    }

    if (gameState.status === "hit") {
      elements.push({
        id: "game-hit-panel", kind: "panel",
        x: WIDTH / 2 - 130, y: HEIGHT / 2 - 40, w: 260, h: 80,
        fill: "rgba(11,17,23,.9)", stroke: "rgba(243,201,105,.6)",
      });
      elements.push({
        id: "game-hit-text", kind: "text", text: "命中目标!", pinned: true, collide: false,
        x: WIDTH / 2, y: HEIGHT / 2 - 12, anchor: null,
        color: "#f3c969", font: "600 22px system-ui, sans-serif",
        align: "center", baseline: "middle",
      });
      elements.push({
        id: "game-hit-sub", kind: "text",
        text: currentGameLevel + 1 < GAME_LEVELS.length ? "即将进入下一关…" : "全部通关,循环重玩!", pinned: true, collide: false,
        x: WIDTH / 2, y: HEIGHT / 2 + 18, anchor: null,
        color: "#8796a2", font: "12px system-ui, sans-serif",
        align: "center", baseline: "middle",
      });
    }
    return elements;
  }

  // 火柴人骨骼:从求解器输出的 22 维关节向量画骨头
  function buildDynamicStick(avoidBase) {
    const elements = [];
    const pose = stickState.pose;
    if (!pose) return elements;
    const J = (i) => ({ x: pose[i * 2], y: pose[i * 2 + 1] });
    const pelvis = J(0);
    const shoulder = J(1);
    // 头不是关节: 坐在肩正上方的圆(经典火柴人)
    const head = { x: shoulder.x, y: shoulder.y - 13 };

    const boneColor = "rgba(232,238,243,.9)";
    const bone = (a, b, w = 2.2) => elements.push({
      id: `bone-${a}-${b}`, kind: "line", points: [J(a), J(b)], color: boneColor, lineWidth: w,
    });

    // 支撑面:从当前姿态读踩在地面上的脚 + 重心投影
    const stance = [J(7), J(9)].filter((f) => Math.abs(f.y - STICK.groundY) < 4);
    if (stance.length > 0 && ui.vectors.checked) {
      const lo = Math.min(...stance.map((f) => f.x)) - 6;
      const hi = Math.max(...stance.map((f) => f.x)) + 6;
      elements.push({
        id: "stick-support", kind: "line",
        points: [{ x: lo, y: STICK.groundY + 16 }, { x: hi, y: STICK.groundY + 16 }],
        color: "rgba(243,201,105,.5)", lineWidth: 2,
      });
      const comX = (pelvis.x + shoulder.x) / 2;
      elements.push({
        id: "stick-com", kind: "line",
        points: [{ x: comX, y: shoulder.y }, { x: comX, y: STICK.groundY + 14 }],
        color: "rgba(255,120,109,.4)", lineWidth: 1, dash: [3, 4],
      });
    }

    // 跑步机地面:刻度随动作速度滚动
    const offset = stickState.scroll % 48;
    for (let x = 60 - offset; x < 900; x += 48) {
      elements.push({
        id: `stick-tick-${Math.round(x)}`, kind: "tick", x, y: STICK.groundY, height: 6,
        color: "rgba(110,130,145,.3)", lineWidth: 1,
      });
    }

    // 骨头:躯干、双臂、双腿(头不是骨, 是肩上的圆)
    bone(0, 1, 2.6);
    bone(1, 2); bone(2, 3);
    bone(1, 4); bone(4, 5);
    bone(0, 6); bone(6, 7);
    bone(0, 8); bone(8, 9);

    elements.push({
      id: "stick-head", kind: "circle",
      x: head.x, y: head.y, radius: 13,
      color: boneColor, lineWidth: 2.2, fill: "rgba(11,17,23,.9)",
    });



    if (ui.labels.checked) {
      const feet = solution && solution.parts ? solution.parts : {};
      const text = `能量 ${(feet.feet || 0).toFixed(1)} · 平衡 ${(feet.balance || 0).toFixed(1)}`;
      elements.push(mkText("stick-energy", text, pelvis.x, pelvis.y - 96, "#8fa3b2", {
        weight: 0.12, w: 130, h: 16, boxed: true,
        avoid: [{ x: pelvis.x, y: pelvis.y - 40, hw: 30, hh: 70 }, ...avoidBase],
      }));
    }
    return elements;
  }

  function buildDynamicWedge(avoidBase) {
    const elements = [];
    const px = WEDGE.pxPerMeter;
    const wx = WEDGE.baseX + wedgeState.X * px;
    const A = { x: wx, y: WEDGE.groundY - WEDGE.height };
    const C = { x: wx, y: WEDGE.groundY };
    const B = { x: wx + WEDGE.width, y: WEDGE.groundY };
    // 斜面单位向量: 沿面向下 et, 法向 en(指向斜面外)
    const et = { x: WEDGE.cosT, y: WEDGE.sinT };
    const en = { x: -WEDGE.sinT, y: -WEDGE.cosT };

    // 楔子
    elements.push({
      id: "wedge-body", kind: "poly",
      points: [A, B, C],
      fill: "rgba(126,166,255,.12)", color: "rgba(126,166,255,.6)", lineWidth: 1.6,
    });

    // 块: 沿斜面 s 处, 法向偏移半个块高
    const cx = A.x + wedgeState.s * px * et.x + en.x * 10;
    const cy = A.y + wedgeState.s * px * et.y + en.y * 10;
    const hx = et.x * 11;
    const hy = et.y * 11;
    const nx = en.x * 9;
    const ny = en.y * 9;
    elements.push({
      id: "wedge-block", kind: "poly",
      points: [
        { x: cx - hx - nx, y: cy - hy - ny },
        { x: cx + hx - nx, y: cy + hy - ny },
        { x: cx + hx + nx, y: cy + hy + ny },
        { x: cx - hx + nx, y: cy - hy + ny },
      ],
      fill: "#63e6d4", color: "rgba(99,230,212,.8)", lineWidth: 1,
    });

    // 速度矢量: 楔子(水平)与块(楔速+沿面相对速度)
    if (ui.vectors.checked) {
      const vLen = clamp(wedgeState.V * 26, -110, 110);
      if (Math.abs(vLen) > 4) {
        elements.push(arrowElement("wedge-vec-v", { x: wx + WEDGE.width / 2, y: WEDGE.groundY + 26 },
          wx + WEDGE.width / 2 + vLen, WEDGE.groundY + 26, "#f3c969"));
      }
      const bvx = wedgeState.V + wedgeState.u * WEDGE.cosT;
      const bvy = wedgeState.u * WEDGE.sinT;
      const bl = 22;
      elements.push(arrowElement("wedge-vec-b", { x: cx, y: cy },
        cx + bvx * bl, cy + bvy * bl, "#63e6d4"));
    }

    if (ui.labels.checked) {
      const P = WEDGE.massWedge * wedgeState.V
        + WEDGE.massBlock * (wedgeState.V + wedgeState.u * WEDGE.cosT);
      const muF = Number(ui.wedgeMuFace.value || 0);
      const muG = Number(ui.wedgeMuGround.value || 0);
      const pText = `P = ${P.toFixed(2)} kg·m/s`;
      const sText = `s = ${wedgeState.s.toFixed(2)} m · V_楔 = ${wedgeState.V.toFixed(2)} m/s`;
      const muText = `μ_面 = ${muF.toFixed(2)} · μ_地 = ${muG.toFixed(2)}`;
      const avoid = [{ x: cx, y: cy, hw: 20, hh: 16 }, ...avoidBase];
      elements.push(mkText("wedge-label-p", pText, 150, 96, "#f3c969", {
        weight: 0.12, w: labelWidth(pText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("wedge-label-s", sText, 160, 122, "#63e6d4", {
        weight: 0.12, w: labelWidth(sText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("wedge-label-mu", muText, 156, 148, "#8fa3b2", {
        weight: 0.12, w: labelWidth(muText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicAtwood(avoidBase) {
    const elements = [];
    const { pulleyX, pulleyY, pulleyR, topY, pxPerMeter, mass1 } = ATWOOD;
    const ratio = Number(ui.atwoodRatio.value || 1.5);
    const mass2 = mass1 * ratio;
    const y1 = topY + atwoodState.y * pxPerMeter;
    const y2 = topY - atwoodState.y * pxPerMeter;
    const xL = pulleyX - pulleyR - 18;
    const xR = pulleyX + pulleyR + 18;
    const w1 = 26 + mass1 * 8;
    const w2 = 26 + mass2 * 8;

    // 绳: 左质量顶 → 滑轮上缘 → 右质量顶
    elements.push({
      id: "atwood-rope", kind: "polyline",
      points: [
        { x: xL, y: y1 },
        { x: xL, y: pulleyY - pulleyR * 0.4 },
        { x: pulleyX, y: pulleyY - pulleyR - 2 },
        { x: xR, y: pulleyY - pulleyR * 0.4 },
        { x: xR, y: y2 },
      ],
      color: "rgba(184,198,209,.7)", lineWidth: 1.6,
    });

    // 两个质量块
    elements.push({
      id: "atwood-m1", kind: "rect",
      x: xL - w1 / 2, y: y1, w: w1, h: 30,
      fill: "#63e6d4", stroke: "rgba(99,230,212,.8)", lineWidth: 1,
    });
    elements.push({
      id: "atwood-m2", kind: "rect",
      x: xR - w2 / 2, y: y2, w: w2, h: 30,
      fill: "#f3c969", stroke: "rgba(243,201,105,.8)", lineWidth: 1,
    });

    if (ui.vectors.checked && Math.abs(atwoodState.w) > 0.05) {
      const vLen = clamp(atwoodState.w * 22, -60, 60);
      elements.push(arrowElement("atwood-v1", { x: xL - w1 / 2 - 16, y: y1 + 15 },
        xL - w1 / 2 - 16, y1 + 15 + vLen, "#63e6d4"));
      elements.push(arrowElement("atwood-v2", { x: xR + w2 / 2 + 16, y: y2 + 15 },
        xR + w2 / 2 + 16, y2 + 15 - vLen, "#f3c969"));
    }

    if (ui.labels.checked) {
      const aText = `a = ${(atwoodState.a || 0).toFixed(2)} m/s²`;
      const mText = `m₁ = ${mass1} kg · m₂ = ${mass2.toFixed(2)} kg`;
      const wText = `w = ${atwoodState.w.toFixed(2)} m/s(两质量同此速率)`;
      const avoid = [
        { x: xL, y: y1 + 15, hw: w1 / 2 + 6, hh: 22 },
        { x: xR, y: y2 + 15, hw: w2 / 2 + 6, hh: 22 },
        ...avoidBase,
      ];
      elements.push(mkText("atwood-label-a", aText, pulleyX, pulleyY + pulleyR + 34, "#63e6d4", {
        weight: 0.12, w: labelWidth(aText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("atwood-label-m", mText, 170, 96, "#b8c6d1", {
        weight: 0.12, w: labelWidth(mText), h: 18, boxed: true, avoid,
      }));
      elements.push(mkText("atwood-label-w", wText, 180, 122, "#8fa3b2", {
        weight: 0.12, w: labelWidth(wText), h: 18, boxed: true, avoid,
      }));
    }
    return elements;
  }

  function buildDynamicWar(avoidBase) {
    const state = warState;
    const elements = [];
    const pose = state.pose;
    if (!pose) return elements;
    const J = (i) => ({ x: pose[i * 2], y: pose[i * 2 + 1] });
    const pelvis = J(0);
    const shoulder = J(1);
    const head = { x: shoulder.x, y: shoulder.y - 13 };
    const boneColor = "rgba(232,238,243,.9)";
    const bone = (a, b, w = 2.2) => elements.push({
      id: `war-bone-${a}-${b}`, kind: "line", points: [J(a), J(b)], color: boneColor, lineWidth: w,
    });

    // 飞行中的技能种子(小亮点)
    for (const seed of state.seeds) {
      const color = seed.type === "B" ? "#7ea6ff" : seed.type === "E" ? "#f3c969" : "#b39ddb";
      elements.push({
        id: "war-seed", kind: "circle",
        x: seed.x, y: seed.y, radius: 5,
        fill: color,
      });
    }

    // 技能场(带剩余寿命的淡出, 半径按张开进度)
    const fade = (f) => Math.max(0.15, 1 - (state.t - f.born) / WAR.fieldLife);
    for (const field of state.fields) {
      const a = fade(field);
      if (field.type === "B") {
        elements.push({
          id: "war-field-b", kind: "circle",
          x: field.x, y: field.y, radius: field.r,
          color: `rgba(126,166,255,${(0.5 * a).toFixed(2)})`, lineWidth: 1.4, dash: [6, 6],
        });
        for (const [ox, oy] of [[-36, -20], [24, -36], [-8, 16], [40, 20], [-44, 30]]) {
          elements.push({
            id: `war-bx-${ox}-${oy}`, kind: "times",
            x: field.x + ox, y: field.y + oy, size: 6,
            color: `rgba(126,166,255,${(0.45 * a).toFixed(2)})`, lineWidth: 1,
          });
        }
        elements.push(mkText("war-field-b-label", "B ⊗", field.x, field.y - 96, "#7ea6ff", {
          weight: 10, w: 26, h: 12, collide: false,
        }));
      } else if (field.type === "E") {
        elements.push({
          id: "war-field-e", kind: "circle",
          x: field.x, y: field.y, radius: field.r,
          color: `rgba(243,201,105,${(0.5 * a).toFixed(2)})`, lineWidth: 1.4, dash: [6, 6],
        });
        for (const oy of [-40, -8, 24]) {
          elements.push(arrowElement(
            `war-ey-${oy}`, { x: field.x, y: field.y + oy + 22 }, field.x, field.y + oy,
            `rgba(243,201,105,${(0.5 * a).toFixed(2)})`, 1.4,
          ));
        }
        elements.push(mkText("war-field-e-label", "E ↑", field.x, field.y - 96, "#f3c969", {
          weight: 10, w: 26, h: 12, collide: false,
        }));
      } else {
        elements.push({
          id: "war-field-a", kind: "circle",
          x: field.x, y: field.y, radius: field.r,
          fill: `rgba(179,157,219,${(0.12 * a).toFixed(2)})`,
          color: `rgba(179,157,219,${(0.55 * a).toFixed(2)})`, lineWidth: 1.4, dash: [4, 5],
        });
        elements.push({
          id: "war-field-a-core", kind: "circle",
          x: field.x, y: field.y, radius: 18,
          fill: `rgba(179,157,219,${(0.25 * a).toFixed(2)})`,
          color: `rgba(179,157,219,${(0.6 * a).toFixed(2)})`, lineWidth: 1,
        });
        elements.push(mkText("war-field-a-label", "吸收", field.x, field.y - 68, "#b39ddb", {
          weight: 10, w: 28, h: 12, collide: false,
        }));
      }
    }

    // 粒子(红色带短拖尾)
    for (const p of state.particles) {
      if (p.trail.length > 1) {
        elements.push({
          id: "war-p-trail", kind: "polyline",
          points: p.trail.map((t) => ({ x: t.x, y: t.y })),
          color: "rgba(255,120,109,.35)", lineWidth: 1.4,
        });
      }
      elements.push({
        id: "war-p-charge", kind: "node", variant: "charge",
        x: p.x, y: p.y, sign: p.q,
      });
    }

    // 火柴人骨架
    bone(0, 1, 2.6);
    bone(1, 2); bone(2, 3);
    bone(1, 4); bone(4, 5);
    bone(0, 6); bone(6, 7);
    bone(0, 8); bone(8, 9);
    elements.push({
      id: "war-head", kind: "circle",
      x: head.x, y: head.y, radius: 13,
      color: boneColor, lineWidth: 2.2, fill: "rgba(11,17,23,.9)",
    });

    // 血条: 火柴人头顶, 每格一滴血
    const barW = 96;
    const barH = 9;
    const bx = pelvis.x - barW / 2;
    const by = head.y - 34;
    elements.push({
      id: "war-hp-frame", kind: "rect",
      x: bx, y: by, w: barW, h: barH,
      stroke: "rgba(126,153,169,.5)", lineWidth: 1,
    });
    if (state.hp > 0) {
      elements.push({
        id: "war-hp-fill", kind: "rect",
        x: bx + 1, y: by + 1,
        w: Math.max(0, (barW - 2) * state.hp / WAR.hpBase), h: barH - 2,
        fill: "#ff786d", stroke: "rgba(0,0,0,0)",
      });
    }

    // 分数 / 冷却指示
    const avoid = [{ x: pelvis.x, y: pelvis.y - 40, hw: 30, hh: 70 }, ...avoidBase];
    const hpText = `吸收 ${state.score.absorb} · 偏出 ${state.score.deflect} · 波次 ${state.wave}`;
    elements.push(mkText("war-hp", hpText, 150, 60, "#8fa3b2", {
      weight: 0.12, w: labelWidth(hpText), h: 18, boxed: true, avoid,
    }));
    const cd = (k) => state.cooldowns[k] > 0 ? `${state.cooldowns[k].toFixed(0)}s` : "就绪";
    const cdText = `磁场 ${cd("B")} · 电场 ${cd("E")} · 吸收 ${cd("A")}`;
    elements.push(mkText("war-cd", cdText, 150, 86, "#7f8d9b", {
      weight: 0.12, w: labelWidth(cdText), h: 18, boxed: true, avoid,
    }));

    if (state.status === "down") {
      elements.push({
        id: "war-down-panel", kind: "panel",
        x: WIDTH / 2 - 150, y: HEIGHT / 2 - 40, w: 300, h: 80,
        fill: "rgba(11,17,23,.9)", stroke: "rgba(255,120,109,.6)",
      });
      elements.push({
        id: "war-down-text", kind: "text", text: "守卫失败", pinned: true, collide: false,
        x: WIDTH / 2, y: HEIGHT / 2 - 12, anchor: null,
        color: "#ff786d", font: "600 22px system-ui, sans-serif",
        align: "center", baseline: "middle",
      });
      elements.push({
        id: "war-down-sub", kind: "text", text: `坚持 ${state.t.toFixed(1)}s · 点重置再来`, pinned: true, collide: false,
        x: WIDTH / 2, y: HEIGHT / 2 + 18, anchor: null,
        color: "#8796a2", font: "12px system-ui, sans-serif",
        align: "center", baseline: "middle",
      });
    }
    return elements;
  }

  function buildGraphDynamic() {
    if (!ui.graph.checked || scene === "tower" || scene === "helix" || scene === "game" || scene === "stickman" || scene === "stickwar") return [];
    if (scene === "friction") {
      const series = [
        { id: "graph-block", history: frictionState.historyBlock, color: "#63e6d4" },
        { id: "graph-board", history: frictionState.historyBoard, color: "#f3c969" },
      ];
      const elements = [];
      series.forEach(({ id, history, color }) => {
        const points = [];
        for (const sample of history) {
          if (sample.t > GRAPH.tMax) break;
          points.push({ x: graphX(sample.t), y: graphYOf(sample.v) });
        }
        if (points.length < 2) return;
        const last = points[points.length - 1];
        elements.push({ id, kind: "polyline", points, color, lineWidth: 1.6 });
        elements.push({ id: `${id}-dot`, kind: "dot", x: last.x, y: last.y, radius: 2.6, color });
      });
      return elements;
    }
    if (scene === "wedge") {
      const series = [
        { id: "graph-wv", history: wedgeState.historyV, color: "#f3c969" },
        { id: "graph-wu", history: wedgeState.historyU, color: "#63e6d4" },
      ];
      const elements = [];
      series.forEach(({ id, history, color }) => {
        const points = [];
        for (const sample of history) {
          if (sample.t > GRAPH.tMax) break;
          points.push({ x: graphX(sample.t), y: graphYOf(sample.v) });
        }
        if (points.length < 2) return;
        const last = points[points.length - 1];
        elements.push({ id, kind: "polyline", points, color, lineWidth: 1.6 });
        elements.push({ id: `${id}-dot`, kind: "dot", x: last.x, y: last.y, radius: 2.6, color });
      });
      return elements;
    }
    if (scene === "collision") {
      const series = [
        { id: "graph-m1", history: collisionState.history1, color: "#63e6d4" },
        { id: "graph-m2", history: collisionState.history2, color: "#f3c969" },
      ];
      const elements = [];
      series.forEach(({ id, history, color }) => {
        const points = [];
        for (const sample of history) {
          if (sample.t > GRAPH.tMax) break;
          points.push({ x: graphX(sample.t), y: graphYOf(sample.v) });
        }
        if (points.length < 2) return;
        const last = points[points.length - 1];
        elements.push({ id, kind: "polyline", points, color, lineWidth: 1.6 });
        elements.push({ id: `${id}-dot`, kind: "dot", x: last.x, y: last.y, radius: 2.6, color });
      });
      return elements;
    }
    if (scene === "induction") {
      const points = [];
      for (const sample of inductionState.history) {
        if (sample.t > GRAPH.tMax) break;
        points.push({ x: graphX(sample.t), y: graphYOf(sample.v) });
      }
      if (points.length < 2) return [];
      const last = points[points.length - 1];
      return [
        { id: "graph-data", kind: "polyline", points, color: "#63e6d4", lineWidth: 1.6 },
        { id: "graph-dot", kind: "dot", x: last.x, y: last.y, radius: 2.6, color: "#63e6d4" },
      ];
    }
    const state = scene === "accel" ? accelState
      : scene === "orbit" ? orbitState
        : scene === "projectile" ? projectileState
          : scene === "spring" ? springState
            : scene === "atwood" ? atwoodState
              : fieldState;
    const points = [];
    for (const sample of state.history) {
      if (sample.t > GRAPH.tMax) break;
      points.push({ x: graphX(sample.t), y: graphYOf(sample.v) });
    }
    if (points.length < 2) return [];
    const last = points[points.length - 1];
    return [
      { id: "graph-data", kind: "polyline", points, color: "#63e6d4", lineWidth: 1.6 },
      { id: "graph-dot", kind: "dot", x: last.x, y: last.y, radius: 2.6, color: "#63e6d4" },
    ];
  }

  const DYNAMIC_BUILDERS = {
    accel: buildDynamicAccel,
    orbit: buildDynamicOrbit,
    field: buildDynamicField,
    friction: buildDynamicFriction,
    induction: buildDynamicInduction,
    projectile: buildDynamicProjectile,
    spring: buildDynamicSpring,
    collision: buildDynamicCollision,
    helix: buildDynamicHelix,
    stickman: buildDynamicStick,
    wedge: buildDynamicWedge,
    atwood: buildDynamicAtwood,
    stickwar: buildDynamicWar,
    game: buildDynamicGame,
    tower: buildDynamicTower,
  };
  const STATIC_BUILDERS = {
    accel: buildStaticAccel,
    orbit: buildStaticOrbit,
    field: buildStaticField,
    friction: buildStaticFriction,
    induction: buildStaticInduction,
    projectile: buildStaticProjectile,
    spring: buildStaticSpring,
    collision: buildStaticCollision,
    helix: buildStaticHelix,
    stickman: buildStaticStick,
    wedge: buildStaticWedge,
    atwood: buildStaticAtwood,
    stickwar: buildStaticWar,
    game: buildStaticGame,
    tower: buildStaticTower,
  };

  function buildDynamicScene() {
    const avoid = graphAvoidBoxes();
    const elements = DYNAMIC_BUILDERS[scene](avoid);
    for (const element of buildGraphDynamic()) elements.push(element);
    return elements;
  }

  function getStaticScene() {
    const variant = scene === "induction" ? `${ui.force.value}|${ui.switchInput.checked ? 1 : 0}` : scene === "game" ? String(currentGameLevel) : "";
    const key = `${scene}|${ui.graph.checked ? 1 : 0}|${variant}`;
    if (staticCache.key === key && staticCache.result) return staticCache.result;
    const elements = STATIC_BUILDERS[scene]();
    if (ui.graph.checked && scene !== "tower" && scene !== "helix" && scene !== "game" && scene !== "stickman" && scene !== "stickwar") elements.push(...buildStaticGraph());
    const result = solveScene(elements, { width: WIDTH, height: HEIGHT, margin: 6 }, null);
    staticCache = { key, result };
    return result;
  }

  function solveDynamic() {
    const result = solveScene(buildDynamicScene(), { width: WIDTH, height: HEIGHT, margin: 8 }, dynamicWarm);
    const valid = result.positions.every(
      (position) => !position.anchor || (Number.isFinite(position.x) && Number.isFinite(position.y)),
    );
    if (valid) dynamicWarm = result.variables;
    return result;
  }

  // ---------------------------------------------------------------------------
  // Rendering reads coordinates only from solved scene elements.
  // ---------------------------------------------------------------------------

  function buildPanels() {
    const config = CONFIG[scene];
    ui.title.textContent = config.title;
    ui.copy.textContent = config.copy;
    ui.caption.textContent = config.caption;
    katex.render(config.formula, ui.formula, { displayMode: true, throwOnError: false });
    ui.keys.innerHTML = config.keys
      .map(([kind, text]) => `<span><i class="key-${kind === "plan" ? "behavior" : kind}"></i>${text}</span>`)
      .join("");
    // 控制面板按场景显隐:每个控件声明自己服务哪些场景
    document.querySelectorAll(".controls-section [data-scenes]").forEach((el) => {
      const scenes = el.dataset.scenes;
      el.style.display = scenes === "all" || scenes.split(" ").includes(scene) ? "" : "none";
    });
  }

  function updateInterface() {
    const finished = scene === "accel" && accelState.finished;
    ui.pause.textContent = finished ? "已到达" : running ? "暂停" : "继续";
    ui.pause.disabled = finished;
    ui.status.textContent = finished ? "AT FINISH" : running ? "SOLVER LIVE" : "SOLVER PAUSED";
    ui.statusWrap.classList.toggle("paused", !running);
  }

  function drawBackground() {
    ctx.fillStyle = "#0b1117";
    ctx.fillRect(0, 0, WIDTH, HEIGHT);
    ctx.strokeStyle = "rgba(104, 132, 148, .06)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= WIDTH; x += 40) { ctx.moveTo(x, 0); ctx.lineTo(x, HEIGHT); }
    for (let y = 0; y <= HEIGHT; y += 40) { ctx.moveTo(0, y); ctx.lineTo(WIDTH, y); }
    ctx.stroke();
    ctx.strokeStyle = "rgba(126, 153, 169, .16)";
    ctx.strokeRect(14.5, 14.5, WIDTH - 29, HEIGHT - 29);
  }

  function strokeLine(points, color, width, dash) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width ?? 1;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    points.forEach((point, index) => {
      if (index === 0) ctx.moveTo(point.x, point.y);
      else ctx.lineTo(point.x, point.y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawText(element) {
    ctx.font = element.font;
    ctx.textAlign = element.align;
    ctx.textBaseline = element.baseline;

    if (element.anchor) {
      const dx = element.x - element.anchor.x;
      const dy = element.y - element.anchor.y;
      if (dx * dx + dy * dy > 36) {
        strokeLine([element.anchor, { x: element.x, y: element.y }], "rgba(140,160,175,.28)", 1);
        ctx.font = element.font;
      }
    }

    if (element.boxed) {
      ctx.fillStyle = "rgba(11,17,23,.88)";
      ctx.fillRect(element.x - element.w / 2, element.y - element.h / 2, element.w, element.h);
      ctx.strokeStyle = `${element.color}66`;
      ctx.lineWidth = 1;
      ctx.strokeRect(
        element.x - element.w / 2 + 0.5, element.y - element.h / 2 + 0.5,
        element.w - 1, element.h - 1,
      );
    }

    ctx.fillStyle = element.color;
    ctx.fillText(element.text, element.x, element.y + (element.boxed ? 0.5 : 0));
    ctx.textAlign = "start";
    ctx.textBaseline = "alphabetic";
  }

  function drawFlag(element) {
    ctx.fillStyle = "rgba(243, 201, 105, .85)";
    for (let row = 0; row < 6; row += 1) {
      for (let col = 0; col < 2; col += 1) {
        if ((row + col) % 2 === 0) {
          ctx.fillRect(element.x + col * 6, element.y + row * 6, 6, 6);
        }
      }
    }
  }

  function drawPanel(element) {
    ctx.fillStyle = element.fill;
    ctx.fillRect(element.x, element.y, element.w, element.h);
    ctx.strokeStyle = element.stroke;
    ctx.lineWidth = 1;
    ctx.strokeRect(element.x + 0.5, element.y + 0.5, element.w - 1, element.h - 1);
  }

  function drawArrow(element) {
    const angle = Math.atan2(element.y - element.base.y, element.x - element.base.x);
    strokeLine([element.base, { x: element.x, y: element.y }], element.color, element.lineWidth || 2);
    ctx.fillStyle = element.color;
    ctx.beginPath();
    ctx.moveTo(element.x, element.y);
    ctx.lineTo(element.x - 9 * Math.cos(angle - 0.42), element.y - 9 * Math.sin(angle - 0.42));
    ctx.lineTo(element.x - 9 * Math.cos(angle + 0.42), element.y - 9 * Math.sin(angle + 0.42));
    ctx.closePath();
    ctx.fill();
  }

  function drawRect(element) {
    if (element.fill) {
      ctx.fillStyle = element.fill;
      ctx.fillRect(element.x, element.y, element.w, element.h);
    }
    ctx.strokeStyle = element.stroke;
    ctx.lineWidth = element.lineWidth || 1;
    ctx.setLineDash(element.dash || []);
    ctx.strokeRect(element.x + 0.5, element.y + 0.5, element.w - 1, element.h - 1);
    ctx.setLineDash([]);
  }

  function drawTimes(element) {
    const half = element.size;
    strokeLine(
      [{ x: element.x - half, y: element.y - half }, { x: element.x + half, y: element.y + half }],
      element.color, element.lineWidth,
    );
    strokeLine(
      [{ x: element.x + half, y: element.y - half }, { x: element.x - half, y: element.y + half }],
      element.color, element.lineWidth,
    );
  }

  function drawNode(element) {
    if (element.variant === "car") {
      ctx.fillStyle = "#63e6d4";
      ctx.fillRect(element.x - 16, element.y - 11, 32, 22);
      ctx.fillStyle = "#102c29";
      ctx.fillRect(element.x - 7, element.y - 4, 14, 8);
      ctx.fillStyle = "#1b3b37";
      ctx.fillRect(element.x - 12, element.y + 11, 8, 4);
      ctx.fillRect(element.x + 4, element.y + 11, 8, 4);
      return;
    }
    if (element.variant === "charge") {
      const positive = element.sign >= 0;
      ctx.fillStyle = positive ? "#63e6d4" : "#ffb86d";
      ctx.beginPath();
      ctx.arc(element.x, element.y, 11, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#0b1117";
      ctx.font = "600 14px ui-monospace, SFMono-Regular, Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(positive ? "+" : "−", element.x, element.y + 1);
      ctx.textAlign = "start";
      ctx.textBaseline = "alphabetic";
      return;
    }
    ctx.fillStyle = "#63e6d4";
    ctx.fillRect(element.x - 11, element.y - 11, 22, 22);
    ctx.fillStyle = "#102c29";
    ctx.fillRect(element.x - 4, element.y - 4, 8, 8);
  }

  function drawElement(element) {
    switch (element.kind) {
      case "line":
      case "polyline":
        if (element.points && element.points.length > 1) {
          strokeLine(element.points, element.color, element.lineWidth, element.dash);
        }
        break;
      case "tick":
        strokeLine(
          [{ x: element.x, y: element.y }, { x: element.x, y: element.y + element.height }],
          element.color, element.lineWidth,
        );
        break;
      case "circle": {
        const cx = element.center ? element.center.x : element.x;
        const cy = element.center ? element.center.y : element.y;
        if (element.fill) {
          ctx.fillStyle = element.fill;
          ctx.beginPath();
          ctx.arc(cx, cy, element.radius, 0, Math.PI * 2);
          ctx.fill();
        }
        if (element.color || element.stroke) {
          ctx.strokeStyle = element.stroke || element.color;
          ctx.lineWidth = element.lineWidth || 1;
          ctx.setLineDash(element.dash || []);
          ctx.beginPath();
          ctx.arc(cx, cy, element.radius, 0, Math.PI * 2);
          ctx.stroke();
          ctx.setLineDash([]);
        }
        break;
      }
      case "arc":
        ctx.strokeStyle = element.color;
        ctx.lineWidth = element.lineWidth;
        ctx.beginPath();
        ctx.arc(element.x, element.y, element.radius, element.start, element.end, true);
        ctx.stroke();
        break;
      case "cross":
        strokeLine([{ x: element.x - element.size, y: element.y }, { x: element.x + element.size, y: element.y }], element.color, element.lineWidth);
        strokeLine([{ x: element.x, y: element.y - element.size }, { x: element.x, y: element.y + element.size }], element.color, element.lineWidth);
        break;
      case "dot":
        ctx.fillStyle = element.color;
        ctx.beginPath();
        ctx.arc(element.x, element.y, element.radius, 0, Math.PI * 2);
        ctx.fill();
        break;
      case "flag":
        drawFlag(element);
        break;
      case "panel":
        drawPanel(element);
        break;
      case "rect":
        drawRect(element);
        break;
      case "poly":
        if (element.points && element.points.length > 2) {
          ctx.beginPath();
          element.points.forEach((point, index) => {
            if (index === 0) ctx.moveTo(point.x, point.y);
            else ctx.lineTo(point.x, point.y);
          });
          ctx.closePath();
          if (element.fill) { ctx.fillStyle = element.fill; ctx.fill(); }
          if (element.color) {
            ctx.strokeStyle = element.color;
            ctx.lineWidth = element.lineWidth || 1;
            ctx.stroke();
          }
        }
        break;
      case "times":
        drawTimes(element);
        break;
      case "arrow":
        drawArrow(element);
        break;
      case "node":
        drawNode(element);
        break;
      case "text":
        drawText(element);
        break;
      default:
        break;
    }
  }

  function drawOverlay() {
    if (running) return;
    ctx.fillStyle = "rgba(7, 11, 15, .58)";
    ctx.fillRect(0, 0, WIDTH, HEIGHT);
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    const finished = scene === "accel" && accelState.finished;
    ctx.fillStyle = finished ? "#f3c969" : "#e8eef3";
    ctx.font = "500 26px system-ui, sans-serif";
    ctx.fillText(finished ? "到达终点" : "已暂停", WIDTH / 2, HEIGHT / 2 - 10);
    ctx.fillStyle = "#8796a2";
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillText(
      finished
        ? `t = ${accelState.t.toFixed(2)} s · x = 40 m · v = ${accelState.v.toFixed(2)} m/s`
        : "点击“继续”恢复求解",
      WIDTH / 2,
      HEIGHT / 2 + 26,
    );
    ctx.textAlign = "start";
    ctx.textBaseline = "alphabetic";
  }

  function render() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, WIDTH, HEIGHT);
    drawBackground();

    const staticScene = getStaticScene();
    for (const element of staticScene.positions) drawElement(element);

    const dynamicScene = solveDynamic();
    for (const element of dynamicScene.positions) drawElement(element);

    drawOverlay();
  }

  function resizeCanvas() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = WIDTH * dpr;
    canvas.height = HEIGHT * dpr;
    render();
  }

  function frame(now) {
    const realDt = clamp((now - previousTime) / 1000, 0.001, 0.05);
    previousTime = now;
    frames += 1;
    if (running) {
      const scale = Number(ui.scale.value);
      const dt = realDt * scale;
      if (scene === "accel") stepAccel(dt);
      else if (scene === "orbit") stepOrbit(dt);
      else if (scene === "field") stepField(dt);
      else if (scene === "induction") stepInduction(dt);
      else if (scene === "tower") stepTower(dt);
      else if (scene === "projectile") stepProjectile(dt);
      else if (scene === "spring") stepSpring(dt);
      else if (scene === "collision") stepCollision(dt);
      else if (scene === "helix") stepHelix(dt);
      else if (scene === "game") stepGame(dt);
      else if (scene === "stickman") stepStick(dt);
      else if (scene === "stickwar") stepWar(dt);
      else if (scene === "wedge") stepWedge(dt);
      else if (scene === "atwood") stepAtwood(dt);
      else stepFriction(dt);
      if (solveMs > 0) ui.solveTime.textContent = `${solveMs.toFixed(1)} ms / solve`;
    }
    render();
    requestAnimationFrame(frame);
  }

  function switchScene(next) {
    scene = next;
    ui.tabs.forEach((tab) => {
      const active = tab.dataset.scene === next;
      tab.classList.toggle("is-active", active);
      tab.setAttribute("aria-selected", String(active));
    });
    buildPanels();
    resetStates();
    previousTime = performance.now();
  }

  ui.tabs.forEach((tab) => {
    tab.addEventListener("click", () => {
      if (tab.dataset.scene !== scene) switchScene(tab.dataset.scene);
    });
  });
  ui.reset.addEventListener("click", resetStates);
  ui.pause.addEventListener("click", () => {
    if (scene === "accel" && accelState.finished) return;
    running = !running;
    updateInterface();
  });
  ui.scale.addEventListener("input", () => {
    ui.scaleValue.value = `${Number(ui.scale.value).toFixed(1)}×`;
  });
  ui.field.addEventListener("input", () => {
    ui.fieldValue.value = `${Number(ui.field.value).toFixed(1)}×`;
    warmField = null;
    warmHelix = null;
    render();
  });
  ui.charge.addEventListener("change", () => {
    warmField = null;
    warmHelix = null;
    render();
  });
  ui.springK.addEventListener("input", () => {
    ui.springKValue.value = Number(ui.springK.value).toFixed(2);
    render();
  });
  ui.massRatio.addEventListener("input", () => {
    ui.massRatioValue.value = Number(ui.massRatio.value).toFixed(2);
    collisionState = createCollisionState();
    warmCollision = null;
    solution = null;
    dynamicWarm = null;
    render();
  });
  ui.gameE.addEventListener("input", () => {
    ui.gameEValue.value = Number(ui.gameE.value).toFixed(1);
    warmGame = null;
    render();
  });
  ui.gameB.addEventListener("input", () => {
    ui.gameBValue.value = Number(ui.gameB.value).toFixed(1);
    warmGame = null;
    render();
  });
  ui.stickSpeed.addEventListener("input", () => {
    ui.stickSpeedValue.value = `${Number(ui.stickSpeed.value).toFixed(1)}×`;
    render();
  });
  ui.wedgeMuFace.addEventListener("input", () => {
    ui.wedgeMuFaceValue.value = Number(ui.wedgeMuFace.value).toFixed(2);
    render();
  });
  ui.wedgeMuGround.addEventListener("input", () => {
    ui.wedgeMuGroundValue.value = Number(ui.wedgeMuGround.value).toFixed(2);
    render();
  });
  ui.atwoodRatio.addEventListener("input", () => {
    ui.atwoodRatioValue.value = Number(ui.atwoodRatio.value).toFixed(2);
    atwoodState = { t: 0, y: 0, w: 0, history: [], lastSample: -1 };
    warmAtwood = null;
    solution = null;
    dynamicWarm = null;
    render();
  });
  ui.warSkills.forEach((button) => {
    button.addEventListener("click", () => {
      warSkill = button.dataset.skill;
      ui.warSkills.forEach((b) => b.classList.toggle("is-active", b === button));
    });
  });
  ui.stickActions.forEach((button) => {
    button.addEventListener("click", () => {
      const key = button.dataset.action;
      const action = window.StickActions.ACTIONS[key];
      if (!action) return;
      if (action.loop) {
        stickState.player.setBase(key);
        ui.stickActions.forEach((b) => {
          if (window.StickActions.ACTIONS[b.dataset.action]?.loop) {
            b.classList.toggle("is-active", b === button);
          }
        });
      } else {
        stickState.player.trigger(key);
      }
    });
  });
  ui.mu.addEventListener("input", () => {
    ui.muValue.value = Number(ui.mu.value).toFixed(2);
    render();
  });
  ui.force.addEventListener("input", () => {
    ui.forceValue.value = `${Number(ui.force.value).toFixed(1)} N`;
    warmInduction = null;
    staticCache = { key: "", result: null };
    render();
  });
  ui.switchInput.addEventListener("change", () => {
    inductionState = createInductionState();
    warmInduction = null;
    solution = null;
    dynamicWarm = null;
    staticCache = { key: "", result: null };
    render();
  });
  ui.vectors.addEventListener("change", () => { dynamicWarm = null; render(); });
  ui.graph.addEventListener("change", () => { dynamicWarm = null; render(); });
  ui.labels.addEventListener("change", () => { dynamicWarm = null; render(); });
  window.addEventListener("keydown", (event) => {
    if (event.code === "Space" && !(event.target instanceof HTMLButtonElement)) {
      event.preventDefault();
      if (scene === "accel" && accelState.finished) return;
      running = !running;
      updateInterface();
    }
  });

  function canvasPoint(event) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    return {
      x: (event.clientX - rect.left) * WIDTH / rect.width,
      y: (event.clientY - rect.top) * HEIGHT / rect.height,
    };
  }

  // 拖动半径手柄：改变圆周半径，并把小球按当前角度投影到新圆上
  function applyOrbitRadius(newRadius) {
    const r = clamp(newRadius, 100, 250);
    CIRCLE.radius = r;
    CIRCLE.meters = r / PX_PER_M;
    const dx = orbitState.position.x - CIRCLE.x;
    const dy = orbitState.position.y - CIRCLE.y;
    const len = Math.hypot(dx, dy) || 1;
    orbitState.position.x = CIRCLE.x + dx / len * r;
    orbitState.position.y = CIRCLE.y + dy / len * r;
    orbitState.omega = orbitState.speed / r;
    staticCache = { key: "", result: null };
  }

  // 返回手柄的 base、默认 dx（像素）与 dx 限幅；不同场景共用同一套拖拽逻辑
  function handleInfo(handle) {
    if (handle === "orbit-radius") {
      return { base: { x: CIRCLE.x, y: CIRCLE.y }, dx: CIRCLE.radius / 2, maxDx: 250 };
    }
    if (handle === "induction-force-tip") {
      return { base: getInductionForceBase(), dx: Number(ui.force.value || 2) * 18, maxDx: 108 };
    }
    if (handle === "friction-force-tip") {
      return { base: getFrictionForceBase(), dx: frictionState.externalForce * 24, maxDx: 120 };
    }
    return null;
  }

  // 抛体发射速度手柄：tip 跟随当前 v₀ 设置
  function projectileLaunchTip() {
    const length = PROJECTILE.speed * 9;
    return {
      x: PROJECTILE.originX + Math.cos(PROJECTILE.angle) * length,
      y: PROJECTILE.groundY - Math.sin(PROJECTILE.angle) * length,
    };
  }

  function findInteractiveHandle(point) {
    if (!ui.vectors.checked) return null;
    if (scene === "projectile") {
      const tip = projectileLaunchTip();
      if (Math.hypot(point.x - tip.x, point.y - tip.y) <= 16) return "projectile-launch";
      return null;
    }
    if (scene === "orbit") {
      const hx = (CIRCLE.x + orbitState.position.x) / 2;
      const hy = (CIRCLE.y + orbitState.position.y) / 2;
      if (Math.hypot(point.x - hx, point.y - hy) <= 14) return "orbit-radius";
    } else if (scene === "induction") {
      const info = handleInfo("induction-force-tip");
      const drag = interaction.dragging;
      const dx = drag ? drag.dx : info.dx;
      const dy = drag ? drag.dy : 0;
      const tip = { x: info.base.x + dx, y: info.base.y + dy };
      if (Math.hypot(point.x - tip.x, point.y - tip.y) <= 16) return "induction-force-tip";
    } else if (scene === "friction") {
      const info = handleInfo("friction-force-tip");
      const drag = interaction.dragging;
      const dx = drag ? drag.dx : info.dx;
      const dy = drag ? drag.dy : 0;
      const tip = { x: info.base.x + dx, y: info.base.y + dy };
      if (Math.hypot(point.x - tip.x, point.y - tip.y) <= 16) return "friction-force-tip";
    }
    return null;
  }

  canvas.addEventListener("pointerdown", (event) => {
    if (event.pointerType === "mouse" && event.button !== 0) return;
    const point = canvasPoint(event);
    if (scene === "tower") {
      const state = towerState;
      const hitIndex = state.towers.findIndex(
        (tower) => Math.hypot(tower.x - point.x, (tower.y - 10) - point.y) <= TD.towerR + 6,
      );
      if (hitIndex >= 0) {
        // 按住已有炮塔：拖动换位置
        const tower = state.towers[hitIndex];
        interaction.dragging = {
          handle: "tower-drag",
          kind: "tower",
          index: hitIndex,
          offsetX: point.x - tower.x,
          offsetY: point.y - tower.y,
        };
        canvas.setPointerCapture(event.pointerId);
        canvas.style.cursor = "grabbing";
        event.preventDefault();
        return;
      }
      const roomy = point.y > 120 && point.y < 380 && point.x > 96 && point.x < 860;
      const clear = state.towers.every((tower) => Math.hypot(tower.x - point.x, tower.y - point.y) > 42);
      if (roomy && clear && state.towers.length < TD.maxTowers) {
        state.towers.push({ x: point.x, y: point.y, cooldown: 0.25 });
        dynamicWarm = null;
        render();
      }
      event.preventDefault();
      return;
    }
    if (scene === "stickwar") {
      const pelvisPos = warState.pose
        ? { x: warState.pose[0], y: warState.pose[1] }
        : { x: warState.rootX, y: STICK.groundY - 80 };
      if (Math.hypot(point.x - pelvisPos.x, point.y - pelvisPos.y) <= 44) {
        interaction.dragging = { handle: "war-drag", kind: "war-drag", offsetX: point.x - warState.rootX };
        canvas.setPointerCapture(event.pointerId);
        canvas.style.cursor = "grabbing";
        event.preventDefault();
        return;
      }
      if (warState.status === "fighting" && warState.cooldowns[warSkill] <= 0) {
        // 从骨盆射出种子, 蜘蛛网一样飞过去再张开
        const pelvisPos2 = warState.pose
          ? { x: warState.pose[0], y: warState.pose[1] }
          : { x: warState.rootX, y: STICK.groundY - 80 };
        const tx = clamp(point.x, 60, WIDTH - 60);
        const ty = clamp(point.y, 120, STICK.groundY - 40);
        const dx = tx - pelvisPos2.x;
        const dy = ty - pelvisPos2.y;
        const norm = Math.hypot(dx, dy) || 1;
        warState.seeds.push({
          type: warSkill, x: pelvisPos2.x, y: pelvisPos2.y, tx, ty,
          vx: (dx / norm) * 900, vy: (dy / norm) * 900,
        });
        warState.cooldowns[warSkill] = WAR.cooldown;
      }
      event.preventDefault();
      return;
    }
    const handle = findInteractiveHandle(point);
    if (!handle) {
      // 螺旋场景：没有命中手柄时，拖动即旋转 3D 相机
      if (scene === "helix") {
        interaction.dragging = {
          handle: "helix-camera",
          kind: "camera",
          startX: point.x,
          startY: point.y,
          yawStart: helixCamera.yaw,
          pitchStart: helixCamera.pitch,
        };
        canvas.setPointerCapture(event.pointerId);
        canvas.style.cursor = "grabbing";
        event.preventDefault();
      }
      return;
    }
    if (handle === "projectile-launch") {
      interaction.dragging = { handle, kind: "launch2d" };
      canvas.setPointerCapture(event.pointerId);
      canvas.style.cursor = "grabbing";
      event.preventDefault();
      return;
    }
    if (handle === "orbit-radius") {
      // 记录起拖时的半径与指针到圆心的距离，拖动时按增量改变半径
      interaction.dragging = {
        handle,
        kind: "radius",
        radiusStart: CIRCLE.radius,
        distStart: Math.hypot(point.x - CIRCLE.x, point.y - CIRCLE.y),
      };
      canvas.setPointerCapture(event.pointerId);
      canvas.style.cursor = "grabbing";
      event.preventDefault();
      return;
    }
    const info = handleInfo(handle);
    if (info) {
      const base = info.base;
      const tip = {
        x: base.x + (interaction.dragging?.dx ?? info.dx),
        y: base.y + (interaction.dragging?.dy ?? 0),
      };
      interaction.dragging = {
        handle,
        pointerOffsetX: point.x - tip.x,
        pointerOffsetY: point.y - tip.y,
        dx: tip.x - base.x,
        dy: tip.y - base.y,
        maxDx: info.maxDx,
      };
    }
    canvas.setPointerCapture(event.pointerId);
    canvas.style.cursor = "grabbing";
    event.preventDefault();
  });

  canvas.addEventListener("pointermove", (event) => {
    const point = canvasPoint(event);
    if (interaction.dragging) {
      if (interaction.dragging.kind === "war-drag") {
        warState.rootX = clamp(point.x - interaction.dragging.offsetX, WAR.rootMin, WAR.rootMax);
        event.preventDefault();
        return;
      }
      if (interaction.dragging.kind === "camera") {
        helixCamera.yaw = interaction.dragging.yawStart + (point.x - interaction.dragging.startX) * 0.009;
        helixCamera.pitch = clamp(
          interaction.dragging.pitchStart - (point.y - interaction.dragging.startY) * 0.007,
          0.12, 1.35,
        );
        event.preventDefault();
        return;
      }
      if (interaction.dragging.kind === "launch2d") {
        // 从发射点指向当前指针的向量，就是新的 v₀
        const dx = point.x - PROJECTILE.originX;
        const dy = PROJECTILE.groundY - point.y;
        PROJECTILE.angle = clamp(Math.atan2(dy, Math.max(dx, 12)), 0.12, 1.5);
        PROJECTILE.speed = clamp(Math.hypot(dx, dy) / 9, 3, 14);
        projectileState = createProjectileState();
        warmProjectile = null;
        solution = null;
        event.preventDefault();
        return;
      }
      if (interaction.dragging.kind === "tower") {
        const tower = towerState.towers[interaction.dragging.index];
        if (tower) {
          tower.x = clamp(point.x - interaction.dragging.offsetX, 100, 858);
          tower.y = clamp(point.y - interaction.dragging.offsetY, 120, 380);
        }
        event.preventDefault();
        return;
      }
      if (interaction.dragging.kind === "radius") {
        const dist = Math.hypot(point.x - CIRCLE.x, point.y - CIRCLE.y);
        applyOrbitRadius(interaction.dragging.radiusStart + (dist - interaction.dragging.distStart));
        event.preventDefault();
        return;
      }
      const info = handleInfo(interaction.dragging.handle);
      const base = info.base;
      const rawTipX = point.x - interaction.dragging.pointerOffsetX;
      const rawTipY = point.y - interaction.dragging.pointerOffsetY;
      // 水平分量是有效力，垂直分量是装饰；dx 按场景限幅
      let dx = clamp(rawTipX - base.x, -info.maxDx, info.maxDx);
      interaction.dragging.dx = dx;
      interaction.dragging.dy = rawTipY - base.y;
      event.preventDefault();
      return;
    }
    if (scene === "stickwar") {
      const pelvisPos = warState.pose
        ? { x: warState.pose[0], y: warState.pose[1] }
        : { x: warState.rootX, y: STICK.groundY - 80 };
      if (Math.hypot(point.x - pelvisPos.x, point.y - pelvisPos.y) <= 44) {
        interaction.dragging = { handle: "war-drag", kind: "war-drag", offsetX: point.x - warState.rootX };
        canvas.setPointerCapture(event.pointerId);
        canvas.style.cursor = "grabbing";
        event.preventDefault();
        return;
      }
      if (warState.status === "fighting" && warState.cooldowns[warSkill] <= 0) {
        // 从骨盆射出种子, 蜘蛛网一样飞过去再张开
        const pelvisPos2 = warState.pose
          ? { x: warState.pose[0], y: warState.pose[1] }
          : { x: warState.rootX, y: STICK.groundY - 80 };
        const tx = clamp(point.x, 60, WIDTH - 60);
        const ty = clamp(point.y, 120, STICK.groundY - 40);
        const dx = tx - pelvisPos2.x;
        const dy = ty - pelvisPos2.y;
        const norm = Math.hypot(dx, dy) || 1;
        warState.seeds.push({
          type: warSkill, x: pelvisPos2.x, y: pelvisPos2.y, tx, ty,
          vx: (dx / norm) * 900, vy: (dy / norm) * 900,
        });
        warState.cooldowns[warSkill] = WAR.cooldown;
      }
      event.preventDefault();
      return;
    }
    const handle = findInteractiveHandle(point);
    if (handle !== interaction.hover) {
      interaction.hover = handle;
      canvas.style.cursor = handle ? "grab" : "";
      render();
    }
  });

  canvas.addEventListener("pointerup", (event) => {
    if (!interaction.dragging) return;
    interaction.dragging = null;
    canvas.releasePointerCapture?.(event.pointerId);
    canvas.style.cursor = "";
    render();
  });

  canvas.addEventListener("pointerleave", () => {
    if (!interaction.dragging) interaction.hover = null;
  });
  window.addEventListener("resize", resizeCanvas);

  buildPanels();
  resetStates();
  // 支持 ?scene=helix 之类的直达链接; ?female=1 直接女款
  const params = new URLSearchParams(window.location.search);
  const requested = params.get("scene");
  if (requested && CONFIG[requested] && requested !== scene) switchScene(requested);
  resizeCanvas();
  requestAnimationFrame(frame);
})();
