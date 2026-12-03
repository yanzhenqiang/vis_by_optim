// 火柴人动作库:每个动作是一组固定关键帧,只给"骨盆/双手/双脚"五个目标点。
// 坐标系: 相对 root(站立点), x 向右, y 向下。腿与地面的接触由求解器保证。
// 每个动作一个 key; oneShot 动作播完自动回到 base 动作, 排队可组合成序列。
(() => {
  "use strict";

  // 关节目标: [x, y] 相对 root
  const K = (t, pelvis, footL, footR, handL, handR) => ({
    t, pelvis, footL, footR, handL, handR,
  });

  const ACTIONS = {
    idle: {
      loop: true, dur: 2.4,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
        K(1.2, [0, -79], [-16, 0], [16, 0], [-27, -63], [27, -63]),
        K(2.4, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
      ],
    },
    walk: {
      loop: true, dur: 0.9,
      keys: [
        // 左前脚跟着地, 右后脚尖离地预备
        K(0.0, [0, -79], [24, 0], [-22, -4], [-28, -60], [28, -60]),
        // 左脚支撑过中线, 右脚摆动经过
        K(0.225, [0, -82], [2, 0], [0, -16], [-8, -62], [8, -62]),
        // 右前脚跟着地, 左脚准备摆
        K(0.45, [0, -79], [-22, -4], [24, 0], [28, -60], [-28, -60]),
        // 右脚支撑, 左脚摆动经过
        K(0.675, [0, -82], [0, -16], [2, 0], [8, -62], [-8, -62]),
        K(0.9, [0, -79], [24, 0], [-22, -4], [-28, -60], [28, -60]),
      ],
    },
    run: {
      loop: true, dur: 0.6,
      keys: [
        // 跑步: 前倾, 抬腿高, 双臂弯曲摆动, 有腾空
        K(0.0, [6, -78], [26, 0], [-24, -18], [-22, -66], [28, -64]),
        K(0.15, [8, -88], [6, -14], [-8, -26], [-6, -68], [10, -66]),   // 腾空
        K(0.3, [6, -78], [-24, -18], [26, 0], [28, -64], [-22, -66]),
        K(0.45, [8, -88], [-8, -26], [6, -14], [10, -66], [-6, -68]),   // 腾空
        K(0.6, [6, -78], [26, 0], [-24, -18], [-22, -66], [28, -64]),
      ],
    },
    wave: {
      loop: true, dur: 1.2,
      keys: [
        K(0.0, [0, -81], [-16, 0], [16, 0], [-26, -64], [30, -148]),
        K(0.3, [0, -80], [-16, 0], [16, 0], [-26, -64], [44, -140]),
        K(0.6, [0, -81], [-16, 0], [16, 0], [-26, -64], [30, -148]),
        K(0.9, [0, -80], [-16, 0], [16, 0], [-26, -64], [44, -140]),
        K(1.2, [0, -81], [-16, 0], [16, 0], [-26, -64], [30, -148]),
      ],
    },
    attack: {
      loop: false, dur: 0.55,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
        // 蓄力: 身体后坐, 右手后拉
        K(0.14, [-6, -79], [-20, 0], [18, 0], [-20, -62], [2, -70]),
        // 出拳: 右手直击, 骨盆前送, 后脚蹬
        K(0.3, [12, -74], [-20, 0], [24, 0], [-18, -58], [64, -108]),
        // 收
        K(0.55, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
      ],
    },
    jump: {
      loop: false, dur: 0.95,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
        // 下蹲蓄力(脚踩地, 骨盆大幅下沉 → 膝盖必然弯曲)
        K(0.22, [0, -58], [-14, 0], [14, 0], [-30, -52], [30, -52]),
        // 蹬地腾空: 脚垂在腿长可达处
        K(0.48, [0, -116], [-12, -46], [12, -46], [-26, -188], [26, -188]),
        // 落地缓冲
        K(0.72, [0, -60], [-16, 0], [16, 0], [-26, -54], [26, -54]),
        K(0.95, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
      ],
    },
    hurt: {
      loop: false, dur: 0.45,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
        // 被击: 后仰, 双手抬起挡
        K(0.16, [-14, -78], [-22, 0], [12, 0], [-26, -70], [12, -72]),
        K(0.45, [0, -82], [-16, 0], [16, 0], [-26, -64], [26, -64]),
      ],
    },
  };

  const smooth = (k) => k * k * (3 - 2 * k);
  const lerp = (a, b, k) => a + (b - a) * k;
  const lerp2 = (a, b, k) => [lerp(a[0], b[0], k), lerp(a[1], b[1], k)];

  // 采样动作 key 在时刻 t 的目标(相对 root)。oneShot 播完停在最后一帧。
  function sample(key, t) {
    const action = ACTIONS[key] || ACTIONS.idle;
    const time = action.loop ? t % action.dur : Math.min(t, action.dur);
    const keys = action.keys;
    let i = 0;
    while (i < keys.length - 2 && keys[i + 1].t <= time) i += 1;
    const a = keys[i];
    const b = keys[i + 1];
    const span = b.t - a.t;
    const k = span > 1e-6 ? smooth((time - a.t) / span) : 0;
    return {
      pelvis: lerp2(a.pelvis, b.pelvis, k),
      footL: lerp2(a.footL, b.footL, k),
      footR: lerp2(a.footR, b.footR, k),
      handL: lerp2(a.handL, b.handL, k),
      handR: lerp2(a.handR, b.handR, k),
    };
  }

  // 播放器: base 循环 + oneShot 插队 + 队列组合
  class Player {
    constructor(base = "idle") {
      this.base = base;
      this.baseT = 0;
      this.shot = null;   // { key, t }
      this.queue = [];    // 待播放的 oneShot key
    }

    setBase(key) {
      if (this.base !== key && ACTIONS[key] && ACTIONS[key].loop) {
        this.base = key;
        this.baseT = 0;
      }
    }

    // 触发一个 oneShot; 正在播就排队
    trigger(key) {
      if (!ACTIONS[key] || ACTIONS[key].loop) return;
      if (this.shot) this.queue.push(key);
      else this.shot = { key, t: 0 };
    }

    // 返回 { key, targets(相对 root), done }
    advance(dt) {
      if (this.shot) {
        this.shot.t += dt;
        const action = ACTIONS[this.shot.key];
        if (this.shot.t >= action.dur) {
          const next = this.queue.shift();
          this.shot = next ? { key: next, t: 0 } : null;
        }
        if (this.shot) return { key: this.shot.key, targets: sample(this.shot.key, this.shot.t) };
      }
      this.baseT += dt;
      return { key: this.base, targets: sample(this.base, this.baseT) };
    }
  }

  window.StickActions = { ACTIONS, sample, Player };
})();
