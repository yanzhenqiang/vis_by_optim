(() => {
  "use strict";

  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

  class AdamOptimizer {
    constructor({ iterations = 24, learningRate = 2.4 } = {}) {
      this.iterations = iterations;
      this.learningRate = learningRate;
    }

    solve(initial, evaluate, project) {
      const x = Float64Array.from(initial);
      const gradient = new Float64Array(x.length);
      const firstMoment = new Float64Array(x.length);
      const secondMoment = new Float64Array(x.length);
      const bestX = Float64Array.from(x);
      let bestTotal = Infinity;
      let bestParts = {};
      let completedIterations = 0;

      for (let iteration = 1; iteration <= this.iterations; iteration += 1) {
        gradient.fill(0);
        const evaluation = evaluate(x, gradient);
        if (!Number.isFinite(evaluation.total)) break;

        if (evaluation.total < bestTotal) {
          bestTotal = evaluation.total;
          bestParts = { ...evaluation.parts };
          bestX.set(x);
        }
        completedIterations = iteration;

        let gradientNorm = 0;
        for (let i = 0; i < gradient.length; i += 1) {
          gradientNorm += gradient[i] * gradient[i];
        }
        gradientNorm = Math.sqrt(gradientNorm);
        const gradientScale = gradientNorm > 1e4 ? 1e4 / gradientNorm : 1;
        const correction1 = 1 - Math.pow(0.9, iteration);
        const correction2 = 1 - Math.pow(0.999, iteration);

        for (let i = 0; i < x.length; i += 1) {
          const g = gradient[i] * gradientScale;
          firstMoment[i] = 0.9 * firstMoment[i] + 0.1 * g;
          secondMoment[i] = 0.999 * secondMoment[i] + 0.001 * g * g;
          const mHat = firstMoment[i] / correction1;
          const vHat = secondMoment[i] / correction2;
          x[i] -= this.learningRate * mHat / (Math.sqrt(vHat) + 1e-8);
        }
        if (project) project(x);
      }

      return {
        x: bestX,
        total: bestTotal,
        parts: bestParts,
        iterations: completedIterations,
      };
    }
  }

  function boxDistance(px, py, box, radius) {
    const dx = px - box.x;
    const dy = py - box.y;
    const qx = Math.abs(dx) - (box.hw + radius);
    const qy = Math.abs(dy) - (box.hh + radius);

    if (qx > 0 || qy > 0) {
      const ax = Math.max(qx, 0);
      const ay = Math.max(qy, 0);
      const length = Math.hypot(ax, ay);
      if (length < 1e-9) return { distance: 0, gx: 0, gy: 0 };
      return {
        distance: length,
        gx: ax / length * Math.sign(dx),
        gy: ay / length * Math.sign(dy),
      };
    }

    if (qx > qy) {
      return { distance: qx, gx: Math.sign(dx) || 1, gy: 0 };
    }
    return { distance: qy, gx: 0, gy: Math.sign(dy) || 1 };
  }

  class MotionProblem {
    constructor({ horizon = 12, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 26, learningRate: 2.2 });
    }

    variableIndex(agentIndex, step, axis) {
      return (agentIndex * this.horizon + step) * 2 + axis;
    }

    solve(agents, obstacles, options, warmStart) {
      const primary = this.solveCandidate(agents, obstacles, options, warmStart);
      if (primary.parts.constraints < 20 && primary.parts.game < 20) return primary;

      let best = primary;
      for (const direction of [1, -1]) {
        const seed = new Float64Array(agents.length * this.horizon * 2);
        for (let i = 0; i < agents.length; i += 1) {
          const angle = direction * Math.PI * 0.5;
          const cos = Math.cos(angle);
          const sin = Math.sin(angle);
          for (let k = 0; k < this.horizon; k += 1) {
            const index = this.variableIndex(i, k, 0);
            const vx = agents[i].desired.x;
            const vy = agents[i].desired.y;
            seed[index] = vx * cos - vy * sin;
            seed[index + 1] = vx * sin + vy * cos;
          }
        }
        const candidate = this.solveCandidate(agents, obstacles, options, seed);
        if (candidate.total < best.total) best = candidate;
      }
      return best;
    }

    solveCandidate(agents, obstacles, options, warmStart) {
      const agentCount = agents.length;
      const horizon = this.horizon;
      const dt = this.timeStep;
      const variableCount = agentCount * horizon * 2;
      const initial = new Float64Array(variableCount);

      for (let i = 0; i < agentCount; i += 1) {
        for (let k = 0; k < horizon; k += 1) {
          const index = this.variableIndex(i, k, 0);
          if (warmStart && warmStart.length === variableCount) {
            initial[index] = warmStart[index];
            initial[index + 1] = warmStart[index + 1];
          } else {
            initial[index] = agents[i].desired.x;
            initial[index + 1] = agents[i].desired.y;
          }
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { motion: 0, constraints: 0, behavior: 0, game: 0 };
        const positions = Array.from({ length: agentCount }, () => new Float64Array(horizon * 2));
        const positionGradients = Array.from({ length: agentCount }, () => new Float64Array(horizon * 2));

        for (let i = 0; i < agentCount; i += 1) {
          const agent = agents[i];
          const bucket = agent.role === "player" ? "motion" : "behavior";
          const trackingWeight = agent.role === "player" ? 0.22 : 1.05;
          const speedWeight = agent.role === "player" ? 1.0 : 0;
          const smoothingWeight = agent.role === "player" ? 0.11 : 0.16;
          let x = agent.position.x;
          let y = agent.position.y;

          for (let k = 0; k < horizon; k += 1) {
            const index = this.variableIndex(i, k, 0);
            const vx = variables[index];
            const vy = variables[index + 1];
            const dx = vx - agent.desired.x;
            const dy = vy - agent.desired.y;
            parts[bucket] += trackingWeight * (dx * dx + dy * dy);
            gradient[index] += 2 * trackingWeight * dx;
            gradient[index + 1] += 2 * trackingWeight * dy;

            if (speedWeight > 0) {
              const speed = Math.hypot(vx, vy);
              const speedError = speed - agent.cruiseSpeed;
              parts[bucket] += speedWeight * speedError * speedError;
              if (speed > 1e-6) {
                const derivative = 2 * speedWeight * speedError / speed;
                gradient[index] += derivative * vx;
                gradient[index + 1] += derivative * vy;
              }
            }

            const previousIndex = this.variableIndex(i, k - 1, 0);
            const previousVx = k === 0 ? agent.velocity.x : variables[previousIndex];
            const previousVy = k === 0 ? agent.velocity.y : variables[previousIndex + 1];
            const ax = vx - previousVx;
            const ay = vy - previousVy;
            parts[bucket] += smoothingWeight * (ax * ax + ay * ay);
            gradient[index] += 2 * smoothingWeight * ax;
            gradient[index + 1] += 2 * smoothingWeight * ay;
            if (k > 0) {
              gradient[previousIndex] -= 2 * smoothingWeight * ax;
              gradient[previousIndex + 1] -= 2 * smoothingWeight * ay;
            }

            x += dt * vx;
            y += dt * vy;
            positions[i][k * 2] = x;
            positions[i][k * 2 + 1] = y;
          }
        }

        const addBoundary = (x, y, radius, pg, offset) => {
          const margin = 7;
          const violations = [
            radius + margin - x,
            radius + margin - y,
            x - (options.width - radius - margin),
            y - (options.height - radius - margin),
          ];
          const weight = options.constraintWeight * 1.6;
          for (let side = 0; side < 4; side += 1) {
            const penetration = violations[side];
            if (penetration <= 0) continue;
            parts.constraints += weight * penetration * penetration;
            const derivative = 2 * weight * penetration;
            if (side === 0) pg[offset] -= derivative;
            if (side === 1) pg[offset + 1] -= derivative;
            if (side === 2) pg[offset] += derivative;
            if (side === 3) pg[offset + 1] += derivative;
          }
        };

        for (let i = 0; i < agentCount; i += 1) {
          const agent = agents[i];
          for (let k = 0; k < horizon; k += 1) {
            const offset = k * 2;
            const x = positions[i][offset];
            const y = positions[i][offset + 1];
            const pg = positionGradients[i];
            addBoundary(x, y, agent.radius, pg, offset);

            for (const obstacle of obstacles) {
              const sdf = boxDistance(x, y, obstacle, agent.radius);
              const penetration = 5 - sdf.distance;
              if (penetration <= 0) continue;
              const weight = options.constraintWeight;
              parts.constraints += weight * penetration * penetration;
              const derivative = -2 * weight * penetration;
              pg[offset] += derivative * sdf.gx;
              pg[offset + 1] += derivative * sdf.gy;
            }
          }
        }

        for (let i = 1; i < agentCount; i += 1) {
          for (let j = i + 1; j < agentCount; j += 1) {
            for (let k = 0; k < horizon; k += 1) {
              const offset = k * 2;
              let dx = positions[i][offset] - positions[j][offset];
              let dy = positions[i][offset + 1] - positions[j][offset + 1];
              let distance = Math.hypot(dx, dy);
              if (distance < 1e-6) {
                dx = 1;
                dy = 0;
                distance = 1;
              }
              const minimum = agents[i].radius + agents[j].radius + 7;
              const penetration = minimum - distance;
              if (penetration <= 0) continue;
              const weight = options.constraintWeight * 0.8;
              parts.constraints += weight * penetration * penetration;
              const derivative = -2 * weight * penetration / distance;
              const gx = derivative * dx;
              const gy = derivative * dy;
              positionGradients[i][offset] += gx;
              positionGradients[i][offset + 1] += gy;
              positionGradients[j][offset] -= gx;
              positionGradients[j][offset + 1] -= gy;
            }
          }
        }

        if (options.auto && agentCount > 1) {
          const range = 82;
          const weight = 0.48;
          for (let enemy = 1; enemy < agentCount; enemy += 1) {
            for (let k = 0; k < horizon; k += 1) {
              const offset = k * 2;
              let dx = positions[0][offset] - positions[enemy][offset];
              let dy = positions[0][offset + 1] - positions[enemy][offset + 1];
              let distance = Math.hypot(dx, dy);
              if (distance < 1e-6) {
                dx = 1;
                dy = 0;
                distance = 1;
              }
              const penetration = range - distance;
              if (penetration <= 0) continue;
              parts.game += weight * penetration * penetration;
              const derivative = -2 * weight * penetration / distance;
              positionGradients[0][offset] += derivative * dx;
              positionGradients[0][offset + 1] += derivative * dy;
            }
          }
        }

        for (let i = 0; i < agentCount; i += 1) {
          let suffixX = 0;
          let suffixY = 0;
          for (let k = horizon - 1; k >= 0; k -= 1) {
            suffixX += positionGradients[i][k * 2];
            suffixY += positionGradients[i][k * 2 + 1];
            const index = this.variableIndex(i, k, 0);
            gradient[index] += dt * suffixX;
            gradient[index + 1] += dt * suffixY;
          }
        }

        const total = parts.motion + parts.constraints + parts.behavior + parts.game;
        return { total, parts };
      };

      const project = (variables) => {
        for (let i = 0; i < agentCount; i += 1) {
          for (let k = 0; k < horizon; k += 1) {
            const index = this.variableIndex(i, k, 0);
            const speed = Math.hypot(variables[index], variables[index + 1]);
            if (speed > agents[i].maxSpeed) {
              const scale = agents[i].maxSpeed / speed;
              variables[index] *= scale;
              variables[index + 1] *= scale;
            }
          }
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectories = agents.map((agent) => [{ x: agent.position.x, y: agent.position.y }]);
      for (let i = 0; i < agentCount; i += 1) {
        let x = agents[i].position.x;
        let y = agents[i].position.y;
        for (let k = 0; k < horizon; k += 1) {
          const index = this.variableIndex(i, k, 0);
          x += dt * result.x[index];
          y += dt * result.x[index + 1];
          trajectories[i].push({ x, y });
        }
      }

      return { ...result, trajectories };
    }
  }

  function optimizeLayout(items, width, height) {
    const initial = new Float64Array(items.length * 2);
    items.forEach((item, index) => {
      initial[index * 2] = item.x ?? item.anchorX;
      initial[index * 2 + 1] = item.y ?? item.anchorY;
    });

    const evaluate = (variables, gradient) => {
      let total = 0;
      items.forEach((item, index) => {
        const offset = index * 2;
        const dx = variables[offset] - item.anchorX;
        const dy = variables[offset + 1] - item.anchorY;
        total += 0.025 * (dx * dx + dy * dy);
        gradient[offset] += 0.05 * dx;
        gradient[offset + 1] += 0.05 * dy;

        const left = item.w / 2 + 10 - variables[offset];
        const right = variables[offset] - (width - item.w / 2 - 10);
        const top = item.h / 2 + 10 - variables[offset + 1];
        const bottom = variables[offset + 1] - (height - item.h / 2 - 10);
        if (left > 0) { total += 10 * left * left; gradient[offset] -= 20 * left; }
        if (right > 0) { total += 10 * right * right; gradient[offset] += 20 * right; }
        if (top > 0) { total += 10 * top * top; gradient[offset + 1] -= 20 * top; }
        if (bottom > 0) { total += 10 * bottom * bottom; gradient[offset + 1] += 20 * bottom; }
      });

      for (let i = 0; i < items.length; i += 1) {
        for (let j = i + 1; j < items.length; j += 1) {
          const a = items[i];
          const b = items[j];
          const ai = i * 2;
          const bi = j * 2;
          const dx = variables[ai] - variables[bi];
          const dy = variables[ai + 1] - variables[bi + 1];
          const overlapX = (a.w + b.w) / 2 + 8 - Math.abs(dx);
          const overlapY = (a.h + b.h) / 2 + 8 - Math.abs(dy);
          if (overlapX <= 0 || overlapY <= 0) continue;
          const weight = 24;
          if (overlapX < overlapY) {
            total += weight * overlapX * overlapX;
            const derivative = -2 * weight * overlapX * (Math.sign(dx) || 1);
            gradient[ai] += derivative;
            gradient[bi] -= derivative;
          } else {
            total += weight * overlapY * overlapY;
            const derivative = -2 * weight * overlapY * (Math.sign(dy) || 1);
            gradient[ai + 1] += derivative;
            gradient[bi + 1] -= derivative;
          }
        }
      }
      return { total, parts: { layout: total } };
    };

    const project = (variables) => {
      items.forEach((item, index) => {
        variables[index * 2] = clamp(variables[index * 2], item.w / 2 + 10, width - item.w / 2 - 10);
        variables[index * 2 + 1] = clamp(variables[index * 2 + 1], item.h / 2 + 10, height - item.h / 2 - 10);
      });
    };

    const optimizer = new AdamOptimizer({ iterations: 70, learningRate: 1.8 });
    const result = optimizer.solve(initial, evaluate, project);
    return {
      energy: result.total,
      positions: items.map((item, index) => ({
        id: item.id,
        x: result.x[index * 2],
        y: result.x[index * 2 + 1],
        w: item.w,
        h: item.h,
      })),
    };
  }

  function optimizePickup(anchor, obstacles, agents, otherPickups, width, height) {
    const optimizer = new AdamOptimizer({ iterations: 55, learningRate: 3.2 });
    const initial = new Float64Array([anchor.x, anchor.y]);
    const evaluate = (point, gradient) => {
      let total = 0;
      const anchorDx = point[0] - anchor.x;
      const anchorDy = point[1] - anchor.y;
      total += 0.002 * (anchorDx * anchorDx + anchorDy * anchorDy);
      gradient[0] += 0.004 * anchorDx;
      gradient[1] += 0.004 * anchorDy;

      const bounds = [18 - point[0], 18 - point[1], point[0] - (width - 18), point[1] - (height - 18)];
      for (let side = 0; side < 4; side += 1) {
        if (bounds[side] <= 0) continue;
        total += 12 * bounds[side] * bounds[side];
        const derivative = 24 * bounds[side];
        if (side === 0) gradient[0] -= derivative;
        if (side === 1) gradient[1] -= derivative;
        if (side === 2) gradient[0] += derivative;
        if (side === 3) gradient[1] += derivative;
      }

      for (const obstacle of obstacles) {
        const sdf = boxDistance(point[0], point[1], obstacle, 9);
        const penetration = 8 - sdf.distance;
        if (penetration <= 0) continue;
        total += 8 * penetration * penetration;
        gradient[0] -= 16 * penetration * sdf.gx;
        gradient[1] -= 16 * penetration * sdf.gy;
      }

      const addRepulsion = (target, minimum, weight) => {
        let dx = point[0] - target.x;
        let dy = point[1] - target.y;
        let distance = Math.hypot(dx, dy);
        if (distance < 1e-6) { dx = 1; dy = 0; distance = 1; }
        const penetration = minimum - distance;
        if (penetration <= 0) return;
        total += weight * penetration * penetration;
        const derivative = -2 * weight * penetration / distance;
        gradient[0] += derivative * dx;
        gradient[1] += derivative * dy;
      };
      agents.forEach((agent) => addRepulsion(agent.position, 78, 0.16));
      otherPickups.forEach((pickup) => addRepulsion(pickup.position, 52, 0.25));
      return { total, parts: { placement: total } };
    };
    const project = (point) => {
      point[0] = clamp(point[0], 18, width - 18);
      point[1] = clamp(point[1], 18, height - 18);
    };
    const result = optimizer.solve(initial, evaluate, project);
    return { x: result.x[0], y: result.x[1] };
  }

  function boxOverlap(ax, ay, aw, ah, bx, by, bw, bh) {
    const ox = aw + bw - Math.abs(ax - bx);
    const oy = ah + bh - Math.abs(ay - by);
    if (ox <= 0 || oy <= 0) return null;
    if (ox < oy) {
      return { axis: "x", penetration: ox, sign: Math.sign(ax - bx) || 1 };
    }
    return { axis: "y", penetration: oy, sign: Math.sign(ay - by) || 1 };
  }

  // Labels are visible annotations attached to shapes. Only their position is a
  // decision variable; the text and the shape primitive are declared. The solver
  // keeps each label near its parent, outside every shape, and away from other labels.
  function optimizeLabels(labels, shapes, width, height, warmStart) {
    const count = labels.length;
    const initial = new Float64Array(count * 2);
    for (let i = 0; i < count; i += 1) {
      const offset = i * 2;
      if (warmStart && warmStart.length === count * 2 && Number.isFinite(warmStart[offset])) {
        initial[offset] = warmStart[offset];
        initial[offset + 1] = warmStart[offset + 1];
      } else {
        initial[offset] = labels[i].target.x;
        initial[offset + 1] = labels[i].target.y;
      }
    }

    const evaluate = (variables, gradient) => {
      const parts = { labelAttach: 0, labelAvoid: 0, labelOverlap: 0, labelBounds: 0 };

      for (let i = 0; i < count; i += 1) {
        const offset = i * 2;
        const label = labels[i];
        const hw = label.w / 2;
        const hh = label.h / 2;

        const dx = variables[offset] - label.target.x;
        const dy = variables[offset + 1] - label.target.y;
        parts.labelAttach += 0.05 * (dx * dx + dy * dy);
        gradient[offset] += 0.1 * dx;
        gradient[offset + 1] += 0.1 * dy;

        const margin = 6;
        const left = hw + margin - variables[offset];
        const right = variables[offset] - (width - hw - margin);
        const top = hh + margin - variables[offset + 1];
        const bottom = variables[offset + 1] - (height - hh - margin);
        if (left > 0) { parts.labelBounds += 9 * left * left; gradient[offset] -= 18 * left; }
        if (right > 0) { parts.labelBounds += 9 * right * right; gradient[offset] += 18 * right; }
        if (top > 0) { parts.labelBounds += 9 * top * top; gradient[offset + 1] -= 18 * top; }
        if (bottom > 0) { parts.labelBounds += 9 * bottom * bottom; gradient[offset + 1] += 18 * bottom; }
      }

      const addRepulsion = (i, shape, weight, isParent) => {
        const offset = i * 2;
        const label = labels[i];
        const overlap = boxOverlap(
          variables[offset], variables[offset + 1], label.w / 2, label.h / 2,
          shape.x, shape.y, shape.hw, shape.hh,
        );
        if (!overlap) return;
        const effectiveWeight = isParent ? weight * 1.4 : weight;
        parts.labelAvoid += effectiveWeight * overlap.penetration * overlap.penetration;
        const derivative = -2 * effectiveWeight * overlap.penetration * overlap.sign;
        if (overlap.axis === "x") gradient[offset] += derivative;
        else gradient[offset + 1] += derivative;
      };

      for (let i = 0; i < count; i += 1) {
        for (let s = 0; s < shapes.length; s += 1) {
          addRepulsion(i, shapes[s], 4.5, labels[i].parentShapeIndex === s);
        }
      }

      for (let i = 0; i < count; i += 1) {
        for (let j = i + 1; j < count; j += 1) {
          const a = labels[i];
          const b = labels[j];
          const overlap = boxOverlap(
            variables[i * 2], variables[i * 2 + 1], a.w / 2, a.h / 2,
            variables[j * 2], variables[j * 2 + 1], b.w / 2, b.h / 2,
          );
          if (!overlap) continue;
          const weight = 10;
          parts.labelOverlap += weight * overlap.penetration * overlap.penetration;
          const derivative = -2 * weight * overlap.penetration * overlap.sign;
          if (overlap.axis === "x") {
            gradient[i * 2] += derivative;
            gradient[j * 2] -= derivative;
          } else {
            gradient[i * 2 + 1] += derivative;
            gradient[j * 2 + 1] -= derivative;
          }
        }
      }

      const total = parts.labelAttach + parts.labelAvoid + parts.labelOverlap + parts.labelBounds;
      return { total, parts };
    };

    const project = (variables) => {
      for (let i = 0; i < count; i += 1) {
        const label = labels[i];
        variables[i * 2] = clamp(variables[i * 2], label.w / 2 + 6, width - label.w / 2 - 6);
        variables[i * 2 + 1] = clamp(variables[i * 2 + 1], label.h / 2 + 6, height - label.h / 2 - 6);
      }
    };

    const optimizer = new AdamOptimizer({ iterations: 32, learningRate: 2.6 });
    const result = optimizer.solve(initial, evaluate, project);
    return {
      energy: result.total,
      parts: result.parts,
      positions: labels.map((label, index) => ({
        id: label.id,
        x: result.x[index * 2],
        y: result.x[index * 2 + 1],
        w: label.w,
        h: label.h,
      })),
    };
  }

  // 1D constant-acceleration scene. The decision variables are the velocities over
  // a short horizon; "acceleration is constant" is the objective, so v = v0 + at is
  // reproduced without ever integrating an equation of motion.
  class AccelSolver {
    constructor({ horizon = 10, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 60, learningRate: 0.12 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const acceleration = params.acceleration;
      const maxDistance = params.maxDistance;
      const wAccel = 1.0;
      const wRef = 0.02;
      const wBound = 400;

      const initial = new Float64Array(horizon);
      for (let k = 0; k < horizon; k += 1) {
        if (warmStart && warmStart.length === horizon && Number.isFinite(warmStart[k])) {
          initial[k] = warmStart[k];
        } else {
          initial[k] = state.v + acceleration * (k + 1) * dt;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { accel: 0, track: 0, bound: 0 };
        const positions = new Float64Array(horizon);
        let previous = state.v;
        let x = state.x;

        for (let k = 0; k < horizon; k += 1) {
          const velocity = variables[k];
          const accel = (velocity - previous) / dt;
          const error = accel - acceleration;
          parts.accel += wAccel * error * error;
          const derivative = 2 * wAccel * error / dt;
          gradient[k] += derivative;
          if (k > 0) gradient[k - 1] -= derivative;

          const reference = state.v + acceleration * (k + 1) * dt;
          parts.track += wRef * (velocity - reference) * (velocity - reference);
          gradient[k] += 2 * wRef * (velocity - reference);

          x += velocity * dt;
          positions[k] = x;
          previous = velocity;
        }

        let suffix = 0;
        for (let k = horizon - 1; k >= 0; k -= 1) {
          const penetration = positions[k] - maxDistance;
          if (penetration > 0) {
            parts.bound += wBound * penetration * penetration;
            suffix += 2 * wBound * penetration * dt;
          }
          gradient[k] += suffix;
        }

        return { total: parts.accel + parts.track + parts.bound, parts };
      };

      const project = (variables) => {
        for (let k = 0; k < horizon; k += 1) variables[k] = clamp(variables[k], 0, 60);
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.x, t: 0 }];
      let x = state.x;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k] * dt;
        trajectory.push({ x, t: (k + 1) * dt });
      }
      return { ...result, trajectory };
    }
  }

  // Uniform circular motion. Three soft objectives: distance to the centre equals
  // R, speed equals v0, and velocity has no radial component. The circle and the
  // angular velocity both emerge as the optimum of that combination.
  class OrbitSolver {
    constructor({ horizon = 12, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 45, learningRate: 1.6 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const center = params.center;
      const radius = params.radius;
      const targetSpeed = params.targetSpeed;
      const wCircle = 6;
      const wSpeed = 1.2;
      const wTangent = 1.6;
      const omega = targetSpeed / radius;

      const initial = new Float64Array(horizon * 2);
      let guessX = state.velocity.x;
      let guessY = state.velocity.y;
      if (!(Math.hypot(guessX, guessY) > 1e-3)) {
        const ux = (state.position.x - center.x) / radius;
        const uy = (state.position.y - center.y) / radius;
        guessX = -uy * targetSpeed;
        guessY = ux * targetSpeed;
      }
      const stepCos = Math.cos(omega * dt);
      const stepSin = Math.sin(omega * dt);
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 2;
        if (warmStart && warmStart.length === horizon * 2 && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
        } else {
          initial[index] = guessX;
          initial[index + 1] = guessY;
          const nextX = guessX * stepCos - guessY * stepSin;
          const nextY = guessX * stepSin + guessY * stepCos;
          guessX = nextX;
          guessY = nextY;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { circle: 0, speed: 0, tangent: 0 };
        const positionGradX = new Float64Array(horizon);
        const positionGradY = new Float64Array(horizon);
        let px = state.position.x;
        let py = state.position.y;

        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const vx = variables[index];
          const vy = variables[index + 1];
          const speed = Math.hypot(vx, vy) || 1e-6;

          const speedError = speed - targetSpeed;
          parts.speed += wSpeed * speedError * speedError;
          const speedGradient = 2 * wSpeed * speedError / speed;
          gradient[index] += speedGradient * vx;
          gradient[index + 1] += speedGradient * vy;

          px += vx * dt;
          py += vy * dt;

          const rx = px - center.x;
          const ry = py - center.y;
          const distance = Math.hypot(rx, ry) || 1e-6;
          const circleError = distance - radius;
          parts.circle += wCircle * circleError * circleError;
          const circleGradient = 2 * wCircle * circleError / distance;
          positionGradX[k] += circleGradient * rx;
          positionGradY[k] += circleGradient * ry;

          const ux = rx / distance;
          const uy = ry / distance;
          const radial = vx * ux + vy * uy;
          parts.tangent += wTangent * radial * radial;
          const tangentGradient = 2 * wTangent * radial;
          gradient[index] += tangentGradient * ux;
          gradient[index + 1] += tangentGradient * uy;
        }

        let suffixX = 0;
        let suffixY = 0;
        for (let k = horizon - 1; k >= 0; k -= 1) {
          suffixX += positionGradX[k];
          suffixY += positionGradY[k];
          gradient[k * 2] += dt * suffixX;
          gradient[k * 2 + 1] += dt * suffixY;
        }

        return { total: parts.circle + parts.speed + parts.tangent, parts };
      };

      const project = (variables) => {
        const limit = targetSpeed * 1.6;
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const speed = Math.hypot(variables[index], variables[index + 1]);
          if (speed > limit) {
            const scale = limit / speed;
            variables[index] *= scale;
            variables[index + 1] *= scale;
          }
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.position.x, y: state.position.y }];
      let x = state.position.x;
      let y = state.position.y;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k * 2] * dt;
        y += result.x[k * 2 + 1] * dt;
        trajectory.push({ x, y });
      }
      return { ...result, trajectory };
    }
  }

  // Magnetic deflection. A uniform field does no work, so the only thing it does
  // to the velocity is rotate it: v(k+1) = R(dTheta) v(k). The solver is never
  // told q, B or R = mv/qB; it just minimises how far each step is from that
  // rotation, with a light speed-preservation term. The arc, the radius and the
  // period all emerge from the optimum.
  class LorentzSolver {
    constructor({ horizon = 12, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 44, learningRate: 0.9 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const theta = (params.omega || 0) * dt;
      const cos = Math.cos(theta);
      const sin = Math.sin(theta);
      const baseSpeed = Math.hypot(state.velocity.x, state.velocity.y) || 1;
      const wRotate = 1;
      const wSpeed = 0.06;

      const initial = new Float64Array(horizon * 2);
      let guessX = state.velocity.x;
      let guessY = state.velocity.y;
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 2;
        if (warmStart && warmStart.length === horizon * 2 && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
        } else {
          const nextX = cos * guessX - sin * guessY;
          const nextY = sin * guessX + cos * guessY;
          initial[index] = nextX;
          initial[index + 1] = nextY;
          guessX = nextX;
          guessY = nextY;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { lorentz: 0, speed: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const vx = variables[index];
          const vy = variables[index + 1];
          const previousX = k === 0 ? state.velocity.x : variables[index - 2];
          const previousY = k === 0 ? state.velocity.y : variables[index - 1];
          const predictedX = cos * previousX - sin * previousY;
          const predictedY = sin * previousX + cos * previousY;
          const errorX = vx - predictedX;
          const errorY = vy - predictedY;
          parts.lorentz += wRotate * (errorX * errorX + errorY * errorY);
          gradient[index] += 2 * wRotate * errorX;
          gradient[index + 1] += 2 * wRotate * errorY;
          if (k > 0) {
            gradient[index - 2] -= 2 * wRotate * (cos * errorX + sin * errorY);
            gradient[index - 1] -= 2 * wRotate * (-sin * errorX + cos * errorY);
          }

          const speed = Math.hypot(vx, vy) || 1e-6;
          const speedError = speed - baseSpeed;
          parts.speed += wSpeed * speedError * speedError;
          const speedGradient = 2 * wSpeed * speedError / speed;
          gradient[index] += speedGradient * vx;
          gradient[index + 1] += speedGradient * vy;
        }
        return { total: parts.lorentz + parts.speed, parts };
      };

      const project = (variables) => {
        const limit = baseSpeed * 1.25;
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const speed = Math.hypot(variables[index], variables[index + 1]);
          if (speed > limit) {
            const scale = limit / speed;
            variables[index] *= scale;
            variables[index + 1] *= scale;
          }
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.position.x, y: state.position.y }];
      let x = state.position.x;
      let y = state.position.y;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k * 2] * dt;
        y += result.x[k * 2 + 1] * dt;
        trajectory.push({ x, y });
      }
      return { ...result, trajectory };
    }
  }

  // Two bodies joined by friction. A block slides on a board; the board sits on
  // smooth ground. Friction is written as a force that opposes the relative
  // velocity, smoothed with tanh so the stick phase is continuous. The solver
  // minimises the two force residuals; the common velocity is never coded in.
  class FrictionSolver {
    constructor({ horizon = 12, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 90, learningRate: 0.12 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const massBlock = params.massBlock ?? 1;
      const massBoard = params.massBoard ?? 2;
      const gravity = params.gravity ?? 9.8;
      const frictionMax = (params.mu ?? 0.2) * massBlock * gravity;
      const smoothing = params.smoothing ?? 0.1;
      const externalForce = params.externalForce ?? 0;

      // A constant seed makes the interior residuals cancel, which leaves the
      // optimiser on a flat plateau; a constant acceleration seed overshoots the
      // stick point. Integrate the smoothed friction law step by step for the
      // seed instead, so it already bends as the relative velocity vanishes.
      const initial = new Float64Array(horizon * 2);
      let guessBlock = state.velocityBlock;
      let guessBoard = state.velocityBoard;
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 2;
        if (warmStart && warmStart.length === horizon * 2 && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
        } else {
          const relative = guessBlock - guessBoard;
          const friction = -frictionMax * Math.tanh(relative / smoothing);
          guessBlock = clamp(guessBlock + (friction + externalForce) / massBlock * dt, -40, 40);
          guessBoard = clamp(guessBoard - friction / massBoard * dt, -40, 40);
          initial[index] = guessBlock;
          initial[index + 1] = guessBoard;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { block: 0, board: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const blockVelocity = variables[index];
          const boardVelocity = variables[index + 1];
          const previousBlock = k === 0 ? state.velocityBlock : variables[index - 2];
          const previousBoard = k === 0 ? state.velocityBoard : variables[index - 1];

          const relative = blockVelocity - boardVelocity;
          const tanh = Math.tanh(relative / smoothing);
          const friction = -frictionMax * tanh;
          const frictionGradient = -frictionMax * (1 - tanh * tanh) / smoothing;

          const blockResidual = massBlock * (blockVelocity - previousBlock) / dt - friction - externalForce;
          const boardResidual = massBoard * (boardVelocity - previousBoard) / dt + friction;
          parts.block += blockResidual * blockResidual;
          parts.board += boardResidual * boardResidual;

          const blockGradient = 2 * (blockResidual * massBlock / dt
            - (blockResidual + boardResidual) * frictionGradient);
          const boardGradient = 2 * (boardResidual * massBoard / dt
            + (blockResidual + boardResidual) * frictionGradient);
          gradient[index] += blockGradient;
          gradient[index + 1] += boardGradient;
          if (k > 0) {
            gradient[index - 2] -= 2 * blockResidual * massBlock / dt;
            gradient[index - 1] -= 2 * boardResidual * massBoard / dt;
          }
        }
        return { total: parts.block + parts.board, parts };
      };

      const project = (variables) => {
        for (let index = 0; index < variables.length; index += 1) {
          // 允许负速度：向左施加的外力可让滑块反向运动
          variables[index] = clamp(variables[index], -40, 40);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const blockPath = [{ x: state.blockX, v: state.velocityBlock }];
      const boardPath = [{ x: state.boardX, v: state.velocityBoard }];
      let blockX = state.blockX;
      let boardX = state.boardX;
      let blockV = state.velocityBlock;
      let boardV = state.velocityBoard;
      for (let k = 0; k < horizon; k += 1) {
        const nextBlock = result.x[k * 2];
        const nextBoard = result.x[k * 2 + 1];
        blockX += 0.5 * (blockV + nextBlock) * dt;
        boardX += 0.5 * (boardV + nextBoard) * dt;
        blockV = nextBlock;
        boardV = nextBoard;
        blockPath.push({ x: blockX, v: blockV });
        boardPath.push({ x: boardX, v: boardV });
      }
      return { ...result, blockPath, boardPath };
    }
  }

  // Electromagnetic induction on parallel rails (2024 全国甲卷 第 12 题). A rod is
  // pulled by a constant force F. With the switch closed the capacitor is shorted:
  // the only brake is the Ampere force B^2L^2 v / R, so the rod approaches a
  // terminal speed v0. With the switch open the capacitor is in series: it stores
  // charge, adds inertia and the rod keeps accelerating instead of settling. The
  // solver is never told v0 = FR/(B^2L^2); it only minimises the force and circuit
  // residuals at every step.
  class InductionSolver {
    constructor({ horizon = 10, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 70, learningRate: 0.18 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const mass = params.mass ?? 1;
      const capacitance = params.capacitance ?? 0;
      const field = params.field ?? 1;
      const length = params.length ?? 1;
      const resistance = params.resistance ?? 1;
      const force = params.force ?? 2;
      const switchClosed = params.switchClosed !== false;

      const flux = field * length;
      const fluxSquare = flux * flux;
      const drag = fluxSquare / resistance;
      const inertia = mass + (switchClosed ? 0 : capacitance * fluxSquare);
      const terminal = force / drag;
      const tau = inertia / drag;

      if (switchClosed) {
        // Short-circuited capacitor: one velocity variable per step.
        const initial = new Float64Array(horizon);
        let guess = state.v;
        const decay = Math.exp(-dt / tau);
        for (let k = 0; k < horizon; k += 1) {
          if (warmStart && warmStart.length === horizon && Number.isFinite(warmStart[k])) {
            initial[k] = warmStart[k];
            guess = warmStart[k];
          } else {
            guess = terminal + (guess - terminal) * decay;
            initial[k] = guess;
          }
        }

        const evaluate = (variables, gradient) => {
          const parts = { residual: 0 };
          for (let k = 0; k < horizon; k += 1) {
            const velocity = variables[k];
            const previous = k === 0 ? state.v : variables[k - 1];
            const residual = mass * (velocity - previous) / dt - (force - drag * velocity);
            parts.residual += residual * residual;
            gradient[k] += 2 * residual * (mass / dt + drag);
            if (k > 0) gradient[k - 1] -= 2 * residual * mass / dt;
          }
          return { total: parts.residual, parts };
        };

        const project = (variables) => {
          const cap = Math.max(terminal * 1.4, 1);
          for (let k = 0; k < horizon; k += 1) variables[k] = clamp(variables[k], 0, cap);
        };

        project(initial);
        const result = this.optimizer.solve(initial, evaluate, project);
        return { ...result, inertia, drag, terminal, tau };
      }

      // Series RC: the current is an unknown too. Every step must satisfy both
      // m a = F - BL I and R dI/dt + I/C = BL a.
      const variableCount = horizon * 2;
      const initial = new Float64Array(variableCount);
      let guessV = state.v;
      let guessI = state.current || 0;
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 2;
        if (warmStart && warmStart.length === variableCount && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
          guessV = warmStart[index];
          guessI = warmStart[index + 1];
        } else {
          const accel = (force - flux * guessI) / mass;
          guessV += accel * dt;
          guessI += dt * (flux * accel - guessI / capacitance) / resistance;
          initial[index] = guessV;
          initial[index + 1] = guessI;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { residual: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const velocity = variables[index];
          const current = variables[index + 1];
          const previousV = k === 0 ? state.v : variables[index - 2];
          const previousI = k === 0 ? (state.current || 0) : variables[index - 1];
          const accel = (velocity - previousV) / dt;

          const forceResidual = mass * accel - (force - flux * current);
          const circuitResidual = resistance * (current - previousI) / dt
            + current / capacitance - flux * accel;
          parts.residual += forceResidual * forceResidual
            + 0.3 * circuitResidual * circuitResidual;

          const gForce = 2 * forceResidual;
          const gCircuit = 0.6 * circuitResidual;
          gradient[index] += gForce * mass / dt - gCircuit * flux / dt;
          gradient[index + 1] += gForce * flux
            + gCircuit * (resistance / dt + 1 / capacitance);
          if (k > 0) {
            gradient[index - 2] += -gForce * mass / dt + gCircuit * flux / dt;
            gradient[index - 1] -= gCircuit * resistance / dt;
          }
        }
        return { total: parts.residual, parts };
      };

      const project = (variables) => {
        for (let k = 0; k < horizon; k += 1) {
          variables[k * 2] = clamp(variables[k * 2], 0, 40);
          variables[k * 2 + 1] = clamp(variables[k * 2 + 1], -200, 200);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      return {
        ...result,
        inertia,
        drag,
        terminal: null,
        tau: null,
        current: result.x[1],
      };
    }
  }

  // One scene, one solve. Every drawable in the scene — axis endpoint, tick,
  // text label, arrow tip — is an element. Elements with an anchor are decision
  // variables (their coordinates are the only things that move); elements without
  // one are declared geometry that the solver passes through. Sizes, colours and
  // primitive kinds are always constants.
  // Projectile motion. The solver is only told: horizontal acceleration is zero,
  // vertical acceleration is g pointing down. The parabola — and the fact that
  // vx stays constant while vy grows linearly — is just the optimum of that.
  class ProjectileSolver {
    constructor({ horizon = 14, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 50, learningRate: 0.6 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const g = params.gravity;
      const wGrav = 1.0;

      const initial = new Float64Array(horizon * 2);
      let guessX = state.velocity.x;
      let guessY = state.velocity.y;
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 2;
        if (warmStart && warmStart.length === horizon * 2 && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
        } else {
          guessY -= g * dt;
          initial[index] = guessX;
          initial[index + 1] = guessY;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { gravity: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const vx = variables[index];
          const vy = variables[index + 1];
          const previousX = k === 0 ? state.velocity.x : variables[index - 2];
          const previousY = k === 0 ? state.velocity.y : variables[index - 1];

          const errorX = (vx - previousX) / dt;
          const errorY = (vy - previousY) / dt + g;
          parts.gravity += wGrav * (errorX * errorX + errorY * errorY);
          const derivativeX = 2 * wGrav * errorX / dt;
          const derivativeY = 2 * wGrav * errorY / dt;
          gradient[index] += derivativeX;
          gradient[index + 1] += derivativeY;
          if (k > 0) {
            gradient[index - 2] -= derivativeX;
            gradient[index - 1] -= derivativeY;
          }
        }
        return { total: parts.gravity, parts };
      };

      const project = (variables) => {
        for (let index = 0; index < variables.length; index += 1) {
          variables[index] = clamp(variables[index], -2000, 2000);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.position.x, y: state.position.y }];
      let x = state.position.x;
      let y = state.position.y;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k * 2] * dt;
        y += result.x[k * 2 + 1] * dt;
        trajectory.push({ x, y });
      }
      return { ...result, trajectory };
    }
  }

  // Spring oscillator. The only objective is that acceleration opposes the
  // displacement: a = -(k/m)·x, where x comes from integrating the very
  // velocities being solved. The sine curve is never referenced — it emerges.
  class SpringSolver {
    constructor({ horizon = 16, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 70, learningRate: 0.08 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const omega2 = params.stiffness / params.mass;
      const wSpring = 1.0;

      // Seed from the analytic phase of the current state: x = A·cos(ωt + φ).
      const omega = Math.sqrt(omega2);
      const initial = new Float64Array(horizon);
      for (let k = 0; k < horizon; k += 1) {
        if (warmStart && warmStart.length === horizon && Number.isFinite(warmStart[k])) {
          initial[k] = warmStart[k];
        } else {
          const t = (k + 1) * dt;
          initial[k] = state.v * Math.cos(omega * t)
            - state.x * omega * Math.sin(omega * t);
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { spring: 0 };
        let x = state.x;
        let suffix = 0;
        const residuals = new Float64Array(horizon);

        for (let k = 0; k < horizon; k += 1) {
          x += variables[k] * dt;
          const previous = k === 0 ? state.v : variables[k - 1];
          const accel = (variables[k] - previous) / dt;
          const residual = accel + omega2 * x;
          residuals[k] = residual;
          parts.spring += wSpring * residual * residual;

          // x depends on every v up to k, so the residual at k contributes to
          // all earlier variables through the running suffix below.
          gradient[k] += 2 * wSpring * residual / dt;
          if (k > 0) gradient[k - 1] -= 2 * wSpring * residual / dt;
        }

        for (let k = horizon - 1; k >= 0; k -= 1) {
          suffix += 2 * wSpring * residuals[k] * omega2 * dt;
          gradient[k] += suffix;
        }
        return { total: parts.spring, parts };
      };

      const project = (variables) => {
        for (let index = 0; index < variables.length; index += 1) {
          variables[index] = clamp(variables[index], -60, 60);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.x, t: 0 }];
      let x = state.x;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k] * dt;
        trajectory.push({ x, t: (k + 1) * dt });
      }
      return { ...result, trajectory };
    }
  }

  // Elastic collision of two sliders on a smooth track. The solver is told
  // only Newton's law with a contact force: when the bodies interpenetrate, a
  // repulsion pushes them apart, always in equal-and-opposite pairs. The force
  // is evaluated from the CURRENT penetration (physics is causal — a planned
  // future contact must not change this frame's velocities), so momentum
  // conservation and the elastic exchange emerge from the paired force.
  class CollisionSolver {
    constructor({ horizon = 16, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 60, learningRate: 0.2 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const m1 = params.mass1;
      const m2 = params.mass2;
      const minGap = params.minGap;
      const stiffness = params.stiffness ?? 260;

      const penetration = Math.max(0, state.x1 + minGap - state.x2);
      const contactForce = stiffness * penetration;

      // During contact the force changes fast, so a stale warm start is worse
      // than the exact constant-acceleration seed; free flight warm-starts.
      const useWarm = contactForce === 0 && warmStart && warmStart.length === horizon * 2;
      const initial = new Float64Array(horizon * 2);
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 2;
        if (useWarm && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
        } else {
          initial[index] = state.v1 - (contactForce / m1) * (k + 1) * dt;
          initial[index + 1] = state.v2 + (contactForce / m2) * (k + 1) * dt;
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { body1: 0, body2: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const previous1 = k === 0 ? state.v1 : variables[index - 2];
          const previous2 = k === 0 ? state.v2 : variables[index - 1];

          const res1 = m1 * (variables[index] - previous1) / dt + contactForce;
          const res2 = m2 * (variables[index + 1] - previous2) / dt - contactForce;
          parts.body1 += res1 * res1;
          parts.body2 += res2 * res2;

          gradient[index] += 2 * res1 * m1 / dt;
          gradient[index + 1] += 2 * res2 * m2 / dt;
          if (k > 0) {
            gradient[index - 2] -= 2 * res1 * m1 / dt;
            gradient[index - 1] -= 2 * res2 * m2 / dt;
          }
        }
        return { total: parts.body1 + parts.body2, parts };
      };

      const project = (variables) => {
        for (let index = 0; index < variables.length; index += 1) {
          variables[index] = clamp(variables[index], -40, 40);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const path1 = [{ x: state.x1, v: state.v1 }];
      const path2 = [{ x: state.x2, v: state.v2 }];
      let x1 = state.x1;
      let x2 = state.x2;
      for (let k = 0; k < horizon; k += 1) {
        x1 += result.x[k * 2] * dt;
        x2 += result.x[k * 2 + 1] * dt;
        path1.push({ x: x1, v: result.x[k * 2] });
        path2.push({ x: x2, v: result.x[k * 2 + 1] });
      }
      return { ...result, path1, path2 };
    }
  }

  // Charged particle in a uniform magnetic field with a velocity component
  // along the field: the helix. The objective is the 3D version of the 2D
  // deflection scene — each velocity is the previous one rotated about the B
  // axis by a fixed angle, and the speed never changes. Nothing in the solver
  // knows that the parallel component survives; the helix is the optimum.
  class HelixSolver {
    constructor({ horizon = 14, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 44, learningRate: 0.9 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      // B is along +z; positive omega rotates x toward y.
      const theta = (params.omega || 0) * dt;
      const cos = Math.cos(theta);
      const sin = Math.sin(theta);
      const baseSpeed = Math.hypot(state.velocity.x, state.velocity.y, state.velocity.z) || 1;
      const wRotate = 1;
      const wSpeed = 0.06;

      const rotate = (v, out, offset) => {
        out[offset] = cos * v.x - sin * v.y;
        out[offset + 1] = sin * v.x + cos * v.y;
        out[offset + 2] = v.z;
      };

      const initial = new Float64Array(horizon * 3);
      let guess = { x: state.velocity.x, y: state.velocity.y, z: state.velocity.z };
      const stepped = new Float64Array(3);
      for (let k = 0; k < horizon; k += 1) {
        const index = k * 3;
        if (warmStart && warmStart.length === horizon * 3 && Number.isFinite(warmStart[index])) {
          initial[index] = warmStart[index];
          initial[index + 1] = warmStart[index + 1];
          initial[index + 2] = warmStart[index + 2];
        } else {
          rotate(guess, stepped, 0);
          initial[index] = stepped[0];
          initial[index + 1] = stepped[1];
          initial[index + 2] = stepped[2];
          guess = { x: stepped[0], y: stepped[1], z: stepped[2] };
        }
      }

      const evaluate = (variables, gradient) => {
        const parts = { rotate: 0, speed: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 3;
          const vx = variables[index];
          const vy = variables[index + 1];
          const vz = variables[index + 2];
          const previous = k === 0
            ? state.velocity
            : { x: variables[index - 3], y: variables[index - 2], z: variables[index - 1] };
          const predictedX = cos * previous.x - sin * previous.y;
          const predictedY = sin * previous.x + cos * previous.y;
          const predictedZ = previous.z;
          const errorX = vx - predictedX;
          const errorY = vy - predictedY;
          const errorZ = vz - predictedZ;
          parts.rotate += wRotate * (errorX * errorX + errorY * errorY + errorZ * errorZ);
          gradient[index] += 2 * wRotate * errorX;
          gradient[index + 1] += 2 * wRotate * errorY;
          gradient[index + 2] += 2 * wRotate * errorZ;
          if (k > 0) {
            gradient[index - 3] -= 2 * wRotate * (cos * errorX + sin * errorY);
            gradient[index - 2] -= 2 * wRotate * (-sin * errorX + cos * errorY);
            gradient[index - 1] -= 2 * wRotate * errorZ;
          }

          const speed = Math.hypot(vx, vy, vz) || 1e-6;
          const speedError = speed - baseSpeed;
          parts.speed += wSpeed * speedError * speedError;
          const speedGradient = 2 * wSpeed * speedError / speed;
          gradient[index] += speedGradient * vx;
          gradient[index + 1] += speedGradient * vy;
          gradient[index + 2] += speedGradient * vz;
        }
        return { total: parts.rotate + parts.speed, parts };
      };

      const project = (variables) => {
        const limit = baseSpeed * 1.25;
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 3;
          const speed = Math.hypot(variables[index], variables[index + 1], variables[index + 2]);
          if (speed > limit) {
            const scale = limit / speed;
            variables[index] *= scale;
            variables[index + 1] *= scale;
            variables[index + 2] *= scale;
          }
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.position.x, y: state.position.y, z: state.position.z }];
      let x = state.position.x;
      let y = state.position.y;
      let z = state.position.z;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k * 3] * dt;
        y += result.x[k * 3 + 1] * dt;
        z += result.x[k * 3 + 2] * dt;
        trajectory.push({ x, y, z });
      }
      return { ...result, trajectory };
    }
  }

  // Charged particle through piecewise-constant E and B regions (the A→B
  // courier game). The only objective per step is Newton's law:
  //   m·dv/dt − q·(E + v×B) = 0
  // Region membership is evaluated at the positions the current variables
  // predict; forces are constant inside a region, so no position gradients
  // are needed. The curved path emerges — it is never planned.
  class ChargeSolver {
    constructor({ horizon = 16, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 60, learningRate: 0.4 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const mass = params.mass ?? 1;
      const charge = params.charge ?? 1;
      const regions = params.regions || [];

      const fieldAt = (x, y) => {
        let ex = 0;
        let ey = 0;
        let bz = 0;
        for (const region of regions) {
          if (x < region.x || x > region.x + region.w
            || y < region.y || y > region.y + region.h) continue;
          if (region.type === "E") {
            ex += (region.dirX ?? 0) * region.strength;
            ey += (region.dirY ?? 0) * region.strength;
          } else if (region.type === "B") {
            bz += region.strength;
          }
        }
        return { ex, ey, bz };
      };

      // Seed by explicit Euler with the actual forces — the optimizer only
      // polishes region-boundary steps.
      const initial = new Float64Array(horizon * 2);
      {
        let sx = state.position.x;
        let sy = state.position.y;
        let svx = state.velocity.x;
        let svy = state.velocity.y;
        for (let k = 0; k < horizon; k += 1) {
          const f = fieldAt(sx, sy);
          const fx = charge * (f.ex + svy * f.bz);
          const fy = charge * (f.ey - svx * f.bz);
          svx += (fx / mass) * dt;
          svy += (fy / mass) * dt;
          sx += svx * dt;
          sy += svy * dt;
          initial[k * 2] = svx;
          initial[k * 2 + 1] = svy;
        }
      }
      if (warmStart && warmStart.length === horizon * 2 && Number.isFinite(warmStart[0])) {
        initial.set(warmStart);
      }

      const evaluate = (variables, gradient) => {
        const parts = { newton: 0 };
        let px = state.position.x;
        let py = state.position.y;
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const vx = variables[index];
          const vy = variables[index + 1];
          const previousX = k === 0 ? state.velocity.x : variables[index - 2];
          const previousY = k === 0 ? state.velocity.y : variables[index - 1];

          px += vx * dt;
          py += vy * dt;
          const f = fieldAt(px, py);

          // v×B with B out of page: (vy·B, −vx·B)
          const forceX = charge * (f.ex + vy * f.bz);
          const forceY = charge * (f.ey - vx * f.bz);
          const resX = mass * (vx - previousX) / dt - forceX;
          const resY = mass * (vy - previousY) / dt - forceY;
          parts.newton += resX * resX + resY * resY;

          gradient[index] += 2 * resX * mass / dt + 2 * resY * charge * f.bz;
          gradient[index + 1] += 2 * resY * mass / dt - 2 * resX * charge * f.bz;
          if (k > 0) {
            gradient[index - 2] -= 2 * resX * mass / dt;
            gradient[index - 1] -= 2 * resY * mass / dt;
          }
        }
        return { total: parts.newton, parts };
      };

      const project = (variables) => {
        for (let index = 0; index < variables.length; index += 1) {
          variables[index] = clamp(variables[index], -2000, 2000);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      const trajectory = [{ x: state.position.x, y: state.position.y }];
      let x = state.position.x;
      let y = state.position.y;
      for (let k = 0; k < horizon; k += 1) {
        x += result.x[k * 2] * dt;
        y += result.x[k * 2 + 1] * dt;
        trajectory.push({ x, y });
      }
      return { ...result, trajectory };
    }
  }

  // Stickman pose solver —— 经典火柴人结构: 没有脖子关节, 头只是坐在躯干
  // 顶端的圆(绘制时派生, 不进求解器)。10 关节 × 2 = 20 个变量。
  // 每一帧的姿态是一小组目标的最小值: 脚踩落点(接触脚权重更高)、重心在
  // 支撑面内、躯干直立、手臂摆动、与上帧平滑; 骨长由 project() 硬约束。
  //
  // 关节顺序: pelvis, shoulder, elbowL, handL, elbowR, handR,
  //           kneeL, footL, kneeR, footR
  class StickmanSolver {
    constructor() {
      this.optimizer = new AdamOptimizer({ iterations: 40, learningRate: 0.9 });
      this.jointCount = 10;
      // [parent, child, length] —— 长度单位 px
      this.bones = [
        [0, 1, 52],           // 躯干
        [1, 2, 30], [2, 3, 26],   // 左臂
        [1, 4, 30], [4, 5, 26],   // 右臂
        [0, 6, 42], [6, 7, 42],   // 左腿
        [0, 8, 42], [8, 9, 42],   // 右腿
      ];
    }

    solve(targets, warmStart) {
      const n = this.jointCount * 2;
      const initial = new Float64Array(n);
      for (let i = 0; i < n; i += 1) {
        initial[i] = warmStart && warmStart.length === n && Number.isFinite(warmStart[i])
          ? warmStart[i]
          : targets.seed[i];
      }

      const footL = 7 * 2;
      const footR = 9 * 2;
      const handL = 3 * 2;
      const handR = 5 * 2;
      const kneeL = 6 * 2;
      const kneeR = 8 * 2;
      const elbowL = 2 * 2;
      const elbowR = 4 * 2;

      const evaluate = (variables, gradient) => {
        const parts = { feet: 0, balance: 0, posture: 0, arms: 0, smooth: 0 };
        const attract = (index, target, weight, bucket) => {
          const dx = variables[index] - target.x;
          const dy = variables[index + 1] - target.y;
          parts[bucket] += weight * (dx * dx + dy * dy);
          gradient[index] += 2 * weight * dx;
          gradient[index + 1] += 2 * weight * dy;
        };

        // 接触地面的脚权重更高: 站相不许滑、不许悬
        attract(footL, targets.footL, targets.footL.contact ? 80 : 25, "feet");
        attract(footR, targets.footR, targets.footR.contact ? 80 : 25, "feet");
        attract(0, targets.pelvis, 8, "posture");

        // 重心(近似为骨盆与肩中点)落在支撑面内
        const comX = (variables[0] + variables[2]) / 2;
        const comError = comX - targets.supportX;
        parts.balance += 6 * comError * comError;
        gradient[0] += 6 * comError;
        gradient[2] += 6 * comError;

        if (targets.shoulder) {
          // 明确给了肩目标(如倒地躺姿) → 躯干直立项关闭
          attract(2, targets.shoulder, 12, "posture");
        } else {
          // 躯干直立: 肩在骨盆上方, 允许略前倾
          const upChest = variables[2] - variables[0] - 3 * targets.forward;
          parts.posture += 3 * upChest * upChest;
          gradient[2] += 6 * upChest;
          gradient[0] -= 6 * upChest;
        }

        // 手臂摆动目标(挥手时由场景给固定抬手目标)
        if (targets.handL) attract(handL, targets.handL, 1.6, "arms");
        if (targets.handR) attract(handR, targets.handR, 1.6, "arms");

        // 膝盖朝前、手肘朝后的弯曲先验(相对走行方向)
        const forward = targets.forward;
        const bend = (joint, parentIdx, childIdx, bucket, dir = 1) => {
          const ahead = (variables[joint] - (variables[parentIdx] + variables[childIdx]) / 2) * forward * dir;
          if (ahead < 0) {
            parts[bucket] += 0.8 * ahead * ahead;
            gradient[joint] += 1.6 * ahead * forward * dir;
            gradient[parentIdx] -= 0.8 * ahead * forward * dir;
            gradient[childIdx] -= 0.8 * ahead * forward * dir;
          }
        };
        bend(kneeL, 0, footL, "posture");
        bend(kneeR, 0, footR, "posture");
        bend(elbowL, 2, handL, "arms", -1);   // 手肘向后弯
        bend(elbowR, 2, handR, "arms", -1);

        if (warmStart && warmStart.length === n) {
          for (let i = 0; i < n; i += 1) {
            const d = variables[i] - warmStart[i];
            parts.smooth += 0.5 * d * d;
            gradient[i] += d;
          }
        }
        return {
          total: parts.feet + parts.balance + parts.posture + parts.arms + parts.smooth,
          parts,
        };
      };

      // 硬约束:每根骨头的长度精确不变(几轮松弛投影)
      const bones = this.bones;
      const project = (variables) => {
        for (let pass = 0; pass < 3; pass += 1) {
          for (const [a, b, length] of bones) {
            const ia = a * 2;
            const ib = b * 2;
            const dx = variables[ib] - variables[ia];
            const dy = variables[ib + 1] - variables[ia + 1];
            const dist = Math.hypot(dx, dy) || 1e-6;
            const fix = (dist - length) / dist / 2;
            variables[ia] += dx * fix;
            variables[ia + 1] += dy * fix;
            variables[ib] -= dx * fix;
            variables[ib + 1] -= dy * fix;
          }
        }
      };

      project(initial);
      return this.optimizer.solve(initial, evaluate, project);
    }
  }


  // Wedge + block on the incline, both with friction. Generalized coordinates
  // do the Lagrange trick: the block-on-face constraint is eliminated by the
  // choice of variables (wedge X, block s along the incline), so the normal
  // forces never appear. The residuals are just d'Alembert force balances;
  // momentum conservation and the stick/slide threshold are never coded in.
  class WedgeSolver {
    constructor({ horizon = 12, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 80, learningRate: 0.1 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const M = params.massWedge;
      const m = params.massBlock;
      const g = params.gravity ?? 9.8;
      const sinT = params.sin;
      const cosT = params.cos;
      const muFace = params.muFace ?? 0;
      const muGround = params.muGround ?? 0;
      const smoothing = 0.05;

      // Seed: integrate the residual balances explicitly so Adam only polishes.
      const initial = new Float64Array(horizon * 2);
      {
        let v = state.V;
        let u = state.u;
        for (let k = 0; k < horizon; k += 1) {
          const n = m * g * cosT;
          const fFace = muFace * n * Math.tanh(u / smoothing);
          const fGround = muGround * (M + m) * g * Math.tanh(v / smoothing);
          // s̈ + Ẍcosθ = g·sinθ − f/m;  (M+m)Ẍ + m·s̈cosθ = −F_ground
          // 解二元小线性系统作种子(这只是种子, 不是答案)
          const a = 1;
          const b = cosT;
          const rhsS = g * sinT - fFace / m;
          const rhsX = -fGround;
          // | 1    cosθ | | s̈ |   | rhsS |
          // | mcosθ M+m | | Ẍ | = | rhsX |
          const det = (M + m) - m * cosT * cosT;
          const ddS = (rhsS * (M + m) - b * rhsX) / det;
          const ddX = (rhsX - m * cosT * rhsS) / det;
          u += ddS * dt;
          v += ddX * dt;
          initial[k * 2] = v;
          initial[k * 2 + 1] = u;
        }
      }
      if (warmStart && warmStart.length === horizon * 2 && Number.isFinite(warmStart[0])) {
        initial.set(warmStart);
      }

      const evaluate = (variables, gradient) => {
        const parts = { block: 0, wedge: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const index = k * 2;
          const v = variables[index];
          const u = variables[index + 1];
          const prevV = k === 0 ? state.V : variables[index - 2];
          const prevU = k === 0 ? state.u : variables[index - 1];
          const aX = (v - prevV) / dt;
          const aS = (u - prevU) / dt;

          const n = m * g * cosT + m * aX * sinT;
          const tanhU = Math.tanh(u / smoothing);
          const tanhV = Math.tanh(v / smoothing);
          const fFace = muFace * n * tanhU;
          const fGround = muGround * (M + m) * g * tanhV;
          const dfFace = muFace * n * (1 - tanhU * tanhU) / smoothing;
          const dfGround = muGround * (M + m) * g * (1 - tanhV * tanhV) / smoothing;

          // 达朗贝尔残差(广义坐标方向):
          const resS = m * (aS + aX * cosT) - m * g * sinT + fFace;
          const resX = M * aX + m * (aX + aS * cosT) + fGround;
          parts.block += resS * resS;
          parts.wedge += resX * resX;

          // 梯度: N 里含 aX 的项对梯度的贡献较小(摩擦小修正), 主项先精确给
          const dU = 2 * (resS * (m / dt + dfFace) + resX * (m * cosT / dt));
          const dV = 2 * (resS * (m * cosT / dt) + resX * ((M + m) / dt + dfGround));
          gradient[index] += dV;
          gradient[index + 1] += dU;
          if (k > 0) {
            gradient[index - 2] -= 2 * (resS * m * cosT / dt + resX * (M + m) / dt);
            gradient[index - 1] -= 2 * (resS * m / dt + resX * m * cosT / dt);
          }
        }
        return { total: parts.block + parts.wedge, parts };
      };

      const project = (variables) => {
        for (let index = 0; index < variables.length; index += 1) {
          variables[index] = clamp(variables[index], -60, 60);
        }
      };

      project(initial);
      const result = this.optimizer.solve(initial, evaluate, project);
      return result;
    }
  }

  // Atwood machine: two masses, one rope, one pulley. Two coordinates, one
  // constraint (rope length) — so a single generalized velocity w. The tension
  // never appears: that is the whole point of generalized coordinates.
  class AtwoodSolver {
    constructor({ horizon = 12, timeStep = 0.05 } = {}) {
      this.horizon = horizon;
      this.timeStep = timeStep;
      this.optimizer = new AdamOptimizer({ iterations: 50, learningRate: 0.1 });
    }

    solve(state, params, warmStart) {
      const horizon = this.horizon;
      const dt = this.timeStep;
      const m1 = params.mass1;
      const m2 = params.mass2;
      const g = params.gravity ?? 9.8;

      const initial = new Float64Array(horizon);
      const accelGuess = (m1 - m2) * g / (m1 + m2);
      for (let k = 0; k < horizon; k += 1) {
        initial[k] = warmStart && warmStart.length === horizon && Number.isFinite(warmStart[k])
          ? warmStart[k]
          : state.w + accelGuess * (k + 1) * dt;
      }

      const evaluate = (variables, gradient) => {
        const parts = { balance: 0 };
        for (let k = 0; k < horizon; k += 1) {
          const previous = k === 0 ? state.w : variables[k - 1];
          // 唯一的自由度 w 上的达朗贝尔残差: 两质量惯性 − 两侧重力差
          const residual = (m1 + m2) * (variables[k] - previous) / dt - (m1 - m2) * g;
          parts.balance += residual * residual;
          gradient[k] += 2 * residual * (m1 + m2) / dt;
          if (k > 0) gradient[k - 1] -= 2 * residual * (m1 + m2) / dt;
        }
        return { total: parts.balance, parts };
      };

      const project = (variables) => {
        for (let k = 0; k < horizon; k += 1) variables[k] = clamp(variables[k], -40, 40);
      };

      project(initial);
      return this.optimizer.solve(initial, evaluate, project);
    }
  }

  function solveScene(elements, options = {}, warmStart) {
    const width = options.width ?? 960;
    const height = options.height ?? 600;
    const margin = options.margin ?? 6;
    const anchorWeight = options.anchorWeight ?? 0.08;
    const boundWeight = options.boundWeight ?? 9;
    const avoidWeight = options.avoidWeight ?? 6;
    const overlapWeight = options.overlapWeight ?? 10;

    const isFree = (el) => !el.pinned && el.anchor
      && Number.isFinite(el.anchor.x) && Number.isFinite(el.anchor.y);

    const freeIndices = [];
    const variableOf = new Map();
    elements.forEach((el, index) => {
      if (!isFree(el)) return;
      variableOf.set(index, freeIndices.length);
      freeIndices.push(index);
    });

    const count = freeIndices.length;
    const positions = elements.map((el) => ({ ...el }));

    if (count === 0) {
      return { energy: 0, parts: {}, variables: new Float64Array(0), positions };
    }

    const initial = new Float64Array(count * 2);
    freeIndices.forEach((elementIndex, k) => {
      const el = elements[elementIndex];
      const ox = k * 2;
      const guessX = Number.isFinite(el.x) ? el.x : el.anchor.x;
      const guessY = Number.isFinite(el.y) ? el.y : el.anchor.y;
      const warm = warmStart && warmStart.length === count * 2;
      initial[ox] = warm && Number.isFinite(warmStart[ox]) ? warmStart[ox] : guessX;
      initial[ox + 1] = warm && Number.isFinite(warmStart[ox + 1]) ? warmStart[ox + 1] : guessY;
    });

    const halfW = (el) => (el.w ?? 0) / 2 + (el.radius ?? 0);
    const halfH = (el) => (el.h ?? 0) / 2 + (el.radius ?? 0);

    const evaluate = (variables, gradient) => {
      const parts = { attach: 0, bounds: 0, avoid: 0, overlap: 0 };

      freeIndices.forEach((elementIndex, k) => {
        const el = elements[elementIndex];
        const ox = k * 2;
        const weight = el.weight ?? anchorWeight;
        const dx = variables[ox] - el.anchor.x;
        const dy = variables[ox + 1] - el.anchor.y;
        parts.attach += weight * (dx * dx + dy * dy);
        gradient[ox] += 2 * weight * dx;
        gradient[ox + 1] += 2 * weight * dy;

        const hw = halfW(el);
        const hh = halfH(el);
        const bw = el.boundWeight ?? boundWeight;
        const left = hw + margin - variables[ox];
        const right = variables[ox] - (width - hw - margin);
        const top = hh + margin - variables[ox + 1];
        const bottom = variables[ox + 1] - (height - hh - margin);
        if (left > 0) { parts.bounds += bw * left * left; gradient[ox] -= 2 * bw * left; }
        if (right > 0) { parts.bounds += bw * right * right; gradient[ox] += 2 * bw * right; }
        if (top > 0) { parts.bounds += bw * top * top; gradient[ox + 1] -= 2 * bw * top; }
        if (bottom > 0) { parts.bounds += bw * bottom * bottom; gradient[ox + 1] += 2 * bw * bottom; }

        const aw = el.avoidWeight ?? avoidWeight;
        for (const box of el.avoid || []) {
          const hit = boxOverlap(
            variables[ox], variables[ox + 1], hw, hh,
            box.x, box.y, box.hw, box.hh,
          );
          if (!hit) continue;
          parts.avoid += aw * hit.penetration * hit.penetration;
          const derivative = -2 * aw * hit.penetration * hit.sign;
          if (hit.axis === "x") gradient[ox] += derivative;
          else gradient[ox + 1] += derivative;
        }
      });

      for (let i = 0; i < count; i += 1) {
        const a = elements[freeIndices[i]];
        if (a.collide === false) continue;
        for (let j = i + 1; j < count; j += 1) {
          const b = elements[freeIndices[j]];
          if (b.collide === false) continue;
          const hit = boxOverlap(
            variables[i * 2], variables[i * 2 + 1], halfW(a), halfH(a),
            variables[j * 2], variables[j * 2 + 1], halfW(b), halfH(b),
          );
          if (!hit) continue;
          parts.overlap += overlapWeight * hit.penetration * hit.penetration;
          const derivative = -2 * overlapWeight * hit.penetration * hit.sign;
          if (hit.axis === "x") {
            gradient[i * 2] += derivative;
            gradient[j * 2] -= derivative;
          } else {
            gradient[i * 2 + 1] += derivative;
            gradient[j * 2 + 1] -= derivative;
          }
        }
      }

      const total = parts.attach + parts.bounds + parts.avoid + parts.overlap;
      return { total, parts };
    };

    const project = (variables) => {
      freeIndices.forEach((elementIndex, k) => {
        const el = elements[elementIndex];
        const hw = halfW(el);
        const hh = halfH(el);
        variables[k * 2] = clamp(variables[k * 2], hw + margin, width - hw - margin);
        variables[k * 2 + 1] = clamp(variables[k * 2 + 1], hh + margin, height - hh - margin);
      });
    };

    project(initial);
    const optimizer = new AdamOptimizer({
      iterations: options.iterations ?? 32,
      learningRate: options.learningRate ?? 2.4,
    });
    const result = optimizer.solve(initial, evaluate, project);

    freeIndices.forEach((elementIndex, k) => {
      positions[elementIndex].x = result.x[k * 2];
      positions[elementIndex].y = result.x[k * 2 + 1];
    });

    return { energy: result.total, parts: result.parts, variables: result.x, positions };
  }

  window.OptiEngine = {
    AdamOptimizer, MotionProblem, optimizeLayout, optimizePickup, optimizeLabels,
    AccelSolver, OrbitSolver, LorentzSolver, FrictionSolver, InductionSolver,
    ProjectileSolver, SpringSolver, CollisionSolver, HelixSolver, ChargeSolver, StickmanSolver,
    WedgeSolver, AtwoodSolver, solveScene,
  };
})();
