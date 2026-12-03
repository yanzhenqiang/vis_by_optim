// 火柴人动作库:每个动作是一组固定关键帧,只给"骨盆/双手/双脚"五个目标点。
// 坐标系: 相对 root(站立点), x 向右, y 向下。腿与地面的接触由求解器保证。
// 每个动作一个 key; oneShot 动作播完自动回到 base 动作, 排队可组合成序列。
(() => {
  "use strict";

  // 关节目标: [x, y] 相对 root
  const K = (t, pelvis, footL, footR, handL, handR, shoulder = null) => ({
    t, pelvis, footL, footR, handL, handR, shoulder,
  });

  const ACTIONS = {
    idle: {
      loop: true, dur: 2.4,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
        K(1.2, [0, -79], [-16, 0], [16, 0], [-23, -87], [23, -87]),
        K(2.4, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
      ],
    },
    walk: {
      loop: true, dur: 0.9,
      keys: [
        // 左前脚跟着地, 右后脚离地预备, 手臂反相
        K(0.0, [0, -79], [24, 0], [-22, -4], [-26, -84], [26, -84]),
        // 左脚支撑过中线, 右脚摆动经过
        K(0.225, [0, -82], [2, 0], [0, -16], [-8, -88], [8, -88]),
        // 右前脚跟着地
        K(0.45, [0, -79], [-22, -4], [24, 0], [26, -84], [-26, -84]),
        K(0.675, [0, -82], [0, -16], [2, 0], [8, -88], [-8, -88]),
        K(0.9, [0, -79], [24, 0], [-22, -4], [-26, -84], [26, -84]),
      ],
    },
    run: {
      loop: true, dur: 0.6,
      keys: [
        // 跑步: 前倾, 抬腿高, 双臂弯曲摆动, 有腾空
        K(0.0, [6, -78], [26, 0], [-24, -18], [-20, -86], [26, -86]),
        K(0.15, [8, -86], [6, -14], [-8, -26], [-6, -88], [10, -88]),   // 腾空
        K(0.3, [6, -78], [-24, -18], [26, 0], [26, -86], [-20, -86]),
        K(0.45, [8, -86], [-8, -26], [6, -14], [10, -88], [-6, -88]),   // 腾空
        K(0.6, [6, -78], [26, 0], [-24, -18], [-20, -86], [26, -86]),
      ],
    },
    wave: {
      loop: true, dur: 1.2,
      keys: [
        K(0.0, [0, -81], [-16, 0], [16, 0], [-24, -88], [30, -148]),
        K(0.3, [0, -80], [-16, 0], [16, 0], [-24, -88], [44, -140]),
        K(0.6, [0, -81], [-16, 0], [16, 0], [-24, -88], [30, -148]),
        K(0.9, [0, -80], [-16, 0], [16, 0], [-24, -88], [44, -140]),
        K(1.2, [0, -81], [-16, 0], [16, 0], [-24, -88], [30, -148]),
      ],
    },
    attack: {
      loop: false, dur: 0.55,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
        // 蓄力: 身体后坐, 右手后拉
        K(0.14, [-6, -79], [-20, 0], [18, 0], [-22, -88], [4, -90]),
        // 出拳: 右手直击肩平, 骨盆前送, 后脚蹬
        K(0.3, [12, -74], [-20, 0], [24, 0], [-10, -88], [60, -110]),
        // 收
        K(0.55, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
      ],
    },
    jump: {
      loop: false, dur: 0.95,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
        // 下蹲蓄力(脚踩地, 骨盆大幅下沉 → 膝盖必然弯曲)
        K(0.22, [0, -58], [-14, 0], [14, 0], [-28, -68], [28, -68]),
        // 蹬地腾空: 脚垂在腿长可达处, 双臂上举
        K(0.48, [0, -116], [-12, -46], [12, -46], [-26, -188], [26, -188]),
        // 落地缓冲
        K(0.72, [0, -60], [-16, 0], [16, 0], [-24, -70], [24, -70]),
        K(0.95, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
      ],
    },
    hurt: {
      loop: false, dur: 0.45,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
        // 被击: 后仰, 双手抬起挡
        K(0.16, [-14, -78], [-22, 0], [12, 0], [-24, -90], [14, -90]),
        K(0.45, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
      ],
    },
    down: {
      loop: true, dur: 1.0,
      keys: [
        K(0.0, [0, -16], [-40, -4], [44, -4], [-32, -10], [30, -12], [-46, -14]),
        K(1.0, [0, -16], [-40, -4], [44, -4], [-32, -10], [30, -12], [-46, -14]),
      ],
    },
    fall: {
      loop: false, dur: 0.9,
      keys: [
        K(0.0, [0, -82], [-16, 0], [16, 0], [-22, -88], [22, -88]),
        // 膝盖一软, 开始后倒(肩开始后移)
        K(0.3, [-6, -48], [-20, 0], [14, 0], [-26, -60], [20, -60], [-30, -60]),
        // 倒地: 躯干水平贴地, 四肢摊开
        K(0.7, [0, -16], [-40, -4], [44, -4], [-32, -10], [30, -12], [-46, -14]),
        K(0.9, [0, -16], [-40, -4], [44, -4], [-32, -10], [30, -12], [-46, -14]),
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
      shoulder: a.shoulder && b.shoulder ? lerp2(a.shoulder, b.shoulder, k) : null,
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
