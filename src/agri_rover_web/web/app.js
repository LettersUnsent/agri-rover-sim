(() => {
  "use strict";

  const STATUS_TEXT = {
    0: "未巡检",
    1: "正常",
    2: "缺水预警",
    3: "病害异常",
  };

  const MISSION_LABELS = {
    IDLE: { text: "待命", cls: "idle" },
    INSPECTING: { text: "巡检中", cls: "inspecting" },
    AVOIDING: { text: "绕行障碍", cls: "avoiding" },
    BLOCKED: { text: "通道受阻", cls: "blocked" },
    COMPLETED: { text: "巡检完成", cls: "completed" },
    MANUAL: { text: "手动接管", cls: "manual" },
    PAUSED: { text: "已暂停", cls: "paused" },
  };

  // DOM references
  const canvas = document.getElementById("greenhouseCanvas");
  const ctx = canvas.getContext("2d");
  const chartCanvas = document.getElementById("velocityChart");
  const chartCtx = chartCanvas.getContext("2d");
  const canvasWrap = document.getElementById("canvasWrap");
  const plantTooltip = document.getElementById("plantTooltip");
  const toastEl = document.getElementById("toast");

  const connectionPill = document.getElementById("connectionPill");
  const connectionLabel = document.getElementById("connectionLabel");
  const missionBadge = document.getElementById("missionBadge");
  const aisleLabel = document.getElementById("aisleLabel");
  const poseLabel = document.getElementById("poseLabel");
  const progressPercent = document.getElementById("progressPercent");
  const progressFill = document.getElementById("progressFill");
  const kpiScanned = document.getElementById("kpiScanned");
  const kpiAnomalies = document.getElementById("kpiAnomalies");
  const kpiSpeed = document.getElementById("kpiSpeed");
  const kpiClearance = document.getElementById("kpiClearance");
  const anomalyPill = document.getElementById("anomalyPill");
  const anomalyList = document.getElementById("anomalyList");
  const teleopPad = document.getElementById("teleopPad");
  const joystickBase = document.getElementById("joystickBase");
  const joystickKnob = document.getElementById("joystickKnob");

  let appState = null;
  let isLiveRos = false;
  let hoveredPlantId = null;
  let listHighlightedPlantId = null;
  let hoveredObstacleId = null;
  let selectedAisleChip = 0;
  let ripples = [];
  let velHistory = [];
  let lastHistorySample = 0;
  let toastTimer = null;
  let lastAnomalySignature = "";
  let demoEngine = null;

  // Viewport transform computed on each draw
  const view = {
    scale: 50,
    offsetX: 40,
    offsetY: 30,
    worldW: 16.0,
    worldH: 10.8,
  };

  // Manual teleop input state
  const keysHeld = new Set();
  const joyState = { active: false, linear: 0, angular: 0 };

  function showToast(msg) {
    toastEl.textContent = msg;
    toastEl.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => {
      toastEl.hidden = true;
    }, 2200);
  }

  function worldToScreen(wx, wy) {
    return {
      x: view.offsetX + wx * view.scale,
      y: view.offsetY + (view.worldH - wy) * view.scale,
    };
  }

  function screenToWorld(sx, sy) {
    return {
      x: (sx - view.offsetX) / view.scale,
      y: view.worldH - (sy - view.offsetY) / view.scale,
    };
  }

  // ---------------------------------------------------------------------------
  // Built-in lightweight offline demo simulator (mirrors C++ world & avoidance)
  // Activates automatically only when opened statically without ROS 2 backend.
  // ---------------------------------------------------------------------------
  class LocalDemoSim {
    constructor() {
      this.world = {
        width: 16.0,
        height: 10.8,
        aisle_width: 2.1,
        bed_width: 0.8,
        beds: [
          { index: 1, x_min: 2.8, y_min: 2.1, x_max: 13.2, y_max: 2.9 },
          { index: 2, x_min: 2.8, y_min: 5.0, x_max: 13.2, y_max: 5.8 },
          { index: 3, x_min: 2.8, y_min: 7.9, x_max: 13.2, y_max: 8.7 },
        ],
        aisles: [1.05, 3.95, 6.85, 9.75],
      };
      this.seed = 42;
      this.nextObsId = 1;
      this.resetAll(true);
    }

    rand() {
      this.seed = (1664525 * this.seed + 1013904223) >>> 0;
      return this.seed / 4294967296;
    }

    buildPlants() {
      const plants = [];
      let id = 1;
      const spacing = (13.2 - 2.8) / 8;
      for (const bed of this.world.beds) {
        for (const py of [bed.y_min + 0.18, bed.y_max - 0.18]) {
          for (let j = 0; j < 8; j++) {
            const r = this.rand();
            let trueStatus = 1;
            let health = 0.88 + 0.11 * this.rand();
            let moisture = 58 + 16 * this.rand();
            let temp = 23.0 + (this.rand() - 0.4) * 1.4;
            if (r < 0.085) {
              trueStatus = 3;
              health = 0.35 + 0.16 * this.rand();
              moisture = 49 + 12 * this.rand();
              temp = 25.5 + (this.rand() - 0.3) * 1.2;
            } else if (r < 0.21) {
              trueStatus = 2;
              health = 0.63 + 0.13 * this.rand();
              moisture = 24 + 10 * this.rand();
              temp = 24.7 + (this.rand() - 0.3) * 1.2;
            }
            plants.push({
              id: id++,
              row: bed.index,
              x: Number((bed.x_min + (j + 0.5) * spacing).toFixed(3)),
              y: Number(py.toFixed(3)),
              true_status: trueStatus,
              status: 0,
              health: Number(health.toFixed(3)),
              moisture: Number(moisture.toFixed(1)),
              temp: Number(temp.toFixed(1)),
            });
          }
        }
      }
      return plants;
    }

    buildPath(targetAisle = 0, fromCurrent = false) {
      const pts = [];
      const aisles = this.world.aisles;
      const xL = 2.65;
      const xR = 13.35;
      const step = 0.18;
      const addLine = (x0, y0, x1, y1, aisle) => {
        const d = Math.hypot(x1 - x0, y1 - y0);
        const n = Math.max(1, Math.ceil(d / step));
        for (let i = pts.length ? 1 : 0; i <= n; i++) {
          const t = i / n;
          pts.push({ x: x0 + (x1 - x0) * t, y: y0 + (y1 - y0) * t, aisle });
        }
      };
      const addArc = (cx, y0, y1, bulgeRight, aisle) => {
        const cy = 0.5 * (y0 + y1);
        const rad = 0.5 * Math.abs(y1 - y0);
        const n = 24;
        const a0 = y0 < y1 ? -Math.PI / 2 : Math.PI / 2;
        const dir = (y0 < y1) === bulgeRight ? 1 : -1;
        for (let i = 1; i <= n; i++) {
          const a = a0 + dir * Math.PI * (i / n);
          pts.push({ x: cx + rad * Math.cos(a), y: cy + rad * Math.sin(a), aisle });
        }
      };

      if (targetAisle >= 1 && targetAisle <= aisles.length) {
        const y = aisles[targetAisle - 1];
        const left = Math.abs(this.rover.x - xL) <= Math.abs(this.rover.x - xR);
        const ex = left ? xL : xR;
        const fx = left ? xR : xL;
        if (Math.abs(this.rover.y - y) > 0.45) {
          addLine(this.rover.x, this.rover.y, ex, this.rover.y, targetAisle);
          addLine(ex, this.rover.y, ex, y, targetAisle);
        } else {
          addLine(this.rover.x, this.rover.y, ex, y, targetAisle);
        }
        addLine(ex, y, fx, y, targetAisle);
      } else {
        let right = true;
        if (fromCurrent && Math.hypot(this.rover.x - xL, this.rover.y - aisles[0]) > 0.5) {
          const hx = Math.abs(this.rover.x - xL) <= Math.abs(this.rover.x - xR) ? xL : xR;
          addLine(this.rover.x, this.rover.y, hx, this.rover.y, 1);
          addLine(hx, this.rover.y, hx, aisles[0], 1);
          right = hx === xL;
        }
        for (let i = 0; i < aisles.length; i++) {
          const xs = right ? xL : xR;
          const xe = right ? xR : xL;
          addLine(xs, aisles[i], xe, aisles[i], i + 1);
          if (i + 1 < aisles.length) {
            addArc(xe, aisles[i], aisles[i + 1], right, i + 2);
            right = !right;
          }
        }
      }
      this.path = pts;
      this.nearestIdx = 0;
      this.lastAvoidSign = 0;
    }

    resetAll(withInitialObs = false) {
      this.rover = { x: 1.45, y: 1.05, yaw: 0, linear_vel: 0, angular_vel: 0, radius: 0.26 };
      this.plants = this.buildPlants();
      this.obstacles = withInitialObs
        ? [{ id: this.nextObsId++, x: 7.6, y: 1.19, radius: 0.28 }]
        : [];
      this.traversed = [[1.45, 1.05]];
      this.controlMode = "AUTO";
      this.missionState = "INSPECTING";
      this.manualCmd = { linear: 0, angular: 0, stamp: 0 };
      this.minClearance = 6.5;
      this.activeAisle = 1;
      this.progress = 0;
      this.buildPath(0, false);
      this.scanRanges = this.computeScan();
    }

    castRay(ox, oy, dx, dy) {
      let best = 6.5;
      const hitSeg = (ax, ay, bx, by) => {
        const sx = bx - ax, sy = by - ay;
        const denom = dx * sy - dy * sx;
        if (Math.abs(denom) < 1e-9) return;
        const t = ((ax - ox) * sy - (ay - oy) * sx) / denom;
        const u = ((ax - ox) * dy - (ay - oy) * dx) / denom;
        if (t >= 0 && u >= 0 && u <= 1 && t < best) best = t;
      };
      hitSeg(0, 0, 16, 0);
      hitSeg(16, 0, 16, 10.8);
      hitSeg(16, 10.8, 0, 10.8);
      hitSeg(0, 10.8, 0, 0);

      for (const b of this.world.beds) {
        let tmin = 0, tmax = best;
        if (Math.abs(dx) < 1e-9) {
          if (ox < b.x_min || ox > b.x_max) continue;
        } else {
          let t1 = (b.x_min - ox) / dx, t2 = (b.x_max - ox) / dx;
          if (t1 > t2) [t1, t2] = [t2, t1];
          tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
        }
        if (Math.abs(dy) < 1e-9) {
          if (oy < b.y_min || oy > b.y_max) continue;
        } else {
          let t1 = (b.y_min - oy) / dy, t2 = (b.y_max - oy) / dy;
          if (t1 > t2) [t1, t2] = [t2, t1];
          tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
        }
        if (tmax >= tmin && tmin >= 0 && tmin < best) best = tmin;
      }

      for (const o of this.obstacles) {
        const fx = ox - o.x, fy = oy - o.y;
        const b = 2 * (fx * dx + fy * dy);
        const c = fx * fx + fy * fy - o.radius * o.radius;
        const disc = b * b - 4 * c;
        if (disc >= 0) {
          const t = (-b - Math.sqrt(disc)) * 0.5;
          if (t >= 0 && t < best) best = t;
        }
      }
      return best;
    }

    computeScan() {
      const n = 180;
      const ox = this.rover.x + 0.12 * Math.cos(this.rover.yaw);
      const oy = this.rover.y + 0.12 * Math.sin(this.rover.yaw);
      const inc = (2 * Math.PI) / (n - 1);
      const out = new Array(n);
      for (let i = 0; i < n; i++) {
        const a = this.rover.yaw - Math.PI + i * inc;
        out[i] = Number(this.castRay(ox, oy, Math.cos(a), Math.sin(a)).toFixed(3));
      }
      return out;
    }

    normalizeAngle(a) {
      while (a > Math.PI) a -= 2 * Math.PI;
      while (a < -Math.PI) a += 2 * Math.PI;
      return a;
    }

    step(dt) {
      this.scanRanges = this.computeScan();
      const inc = (2 * Math.PI) / (this.scanRanges.length - 1);

      let cmdV = 0;
      let cmdW = 0;

      if (this.controlMode === "PAUSED") {
        this.missionState = "PAUSED";
      } else if (this.controlMode === "MANUAL") {
        this.missionState = "MANUAL";
        if (performance.now() - this.manualCmd.stamp < 500) {
          cmdV = this.manualCmd.linear;
          cmdW = this.manualCmd.angular;
        }
      } else {
        // Pure Pursuit + corridor obstacle avoidance
        const endSearch = Math.min(this.path.length, this.nearestIdx + 36);
        let bestD = Math.hypot(this.path[this.nearestIdx].x - this.rover.x, this.path[this.nearestIdx].y - this.rover.y);
        for (let i = this.nearestIdx + 1; i < endSearch; i++) {
          const d = Math.hypot(this.path[i].x - this.rover.x, this.path[i].y - this.rover.y);
          if (d < bestD) { bestD = d; this.nearestIdx = i; }
        }
        this.activeAisle = this.path[this.nearestIdx].aisle;
        this.progress = this.path.length > 1 ? this.nearestIdx / (this.path.length - 1) : 1;

        const goal = this.path[this.path.length - 1];
        const dGoal = Math.hypot(goal.x - this.rover.x, goal.y - this.rover.y);
        if (this.nearestIdx + 6 >= this.path.length && dGoal <= 0.24) {
          this.missionState = "COMPLETED";
          this.progress = 1;
        } else {
          const ld = Math.min(1.15, Math.max(0.58, 0.58 + 0.65 * Math.abs(this.rover.linear_vel)));
          let tidx = this.nearestIdx;
          for (let i = this.nearestIdx; i < this.path.length; i++) {
            tidx = i;
            if (Math.hypot(this.path[i].x - this.rover.x, this.path[i].y - this.rover.y) >= ld) break;
          }
          const dx = this.path[tidx].x - this.rover.x;
          const dy = this.path[tidx].y - this.rover.y;
          const alpha = this.normalizeAngle(Math.atan2(dy, dx) - this.rover.yaw);
          const actualLd = Math.max(0.25, Math.hypot(dx, dy));
          const curv = (2 * Math.sin(alpha)) / actualLd;

          if (Math.abs(alpha) > 1.15) {
            cmdV = 0.08;
            cmdW = Math.max(-1.65, Math.min(1.65, 1.6 * alpha));
          } else {
            cmdV = Math.max(0.24, Math.min(0.78, 0.78 / (1 + 0.65 * Math.abs(curv))));
            if (dGoal < 1.1) cmdV = Math.min(cmdV, Math.max(0.24, 0.72 * dGoal));
            cmdW = Math.max(-1.65, Math.min(1.65, cmdV * curv));
          }

          // Corridor avoidance from LaserScan (mirrors C++ LocalObstacleAvoider)
          const pts = [];
          const infR = 0.32;
          let minCone = 6.5;
          let minFwd = 6.5;
          for (let i = 0; i < this.scanRanges.length; i++) {
            const d = this.scanRanges[i];
            const a = this.normalizeAngle(-Math.PI + i * inc);
            if (Math.abs(a) > 2.25) continue;
            const px = 0.12 + d * Math.cos(a), py = d * Math.sin(a);
            pts.push({ px, py });
            if (Math.abs(a) <= 0.62) minCone = Math.min(minCone, d);
            if (px > 0 && Math.abs(py) < infR) {
              const hit = px - Math.sqrt(Math.max(0, infR * infR - py * py));
              minFwd = Math.min(minFwd, Math.max(0, hit));
            }
          }
          this.minClearance = minCone;

          if (minFwd > 1.55 && minCone > 0.68) {
            this.lastAvoidSign *= 0.9;
            this.missionState = "INSPECTING";
          } else {
            const desired = Math.max(-1.2, Math.min(1.2, alpha));
            let bestScore = -1e9, bestA = 0, bestClear = 0, bestSide = 0;
            for (let th = -1.28; th <= 1.28; th += 0.05) {
              const ct = Math.cos(th), st = Math.sin(th);
              let cdist = 2.8, side = 1.5;
              for (const p of pts) {
                const along = p.px * ct + p.py * st;
                const across = -p.px * st + p.py * ct;
                if (along < 0.02) continue;
                if (Math.abs(across) < infR) {
                  const hit = along - Math.sqrt(Math.max(0, infR * infR - across * across));
                  cdist = Math.min(cdist, Math.max(0, hit));
                } else if (along < 1.50) {
                  side = Math.min(side, Math.abs(across) - infR);
                }
              }
              const fwdProg = cdist * Math.cos(this.normalizeAngle(th - desired));
              if (cdist < 0.24 || fwdProg < 0.34) continue;
              const bonus = Math.abs(this.lastAvoidSign) > 0.2 && th * this.lastAvoidSign > 0 ? 0.26 : 0;
              const sc = 1.65 * Math.min(cdist, 2.4) + 0.45 * Math.min(side, 0.70) - 0.95 * Math.abs(this.normalizeAngle(th - desired)) + bonus - 0.10 * Math.abs(th);
              if (sc > bestScore) { bestScore = sc; bestA = th; bestClear = cdist; bestSide = side; }
            }
            if (bestScore < -1e8 || bestClear < 0.28) {
              this.missionState = "BLOCKED";
              cmdV = 0;
              cmdW = 0;
            } else {
              this.missionState = "AVOIDING";
              if (Math.abs(bestA) > 0.10) this.lastAvoidSign = bestA > 0 ? 1 : -1;
              const cf = Math.max(0.35, Math.min(1, (bestClear - 0.24) / 0.85));
              const sf = Math.max(0.65, Math.min(1, 0.55 + bestSide));
              cmdV = Math.min(cmdV, 0.52) * cf * sf / (1 + 0.95 * Math.abs(bestA));
              if (Math.abs(bestA) > 1.05) cmdV = Math.min(cmdV, 0.14);
              cmdV = Math.max(0.12, Math.min(0.52, cmdV));
              cmdW = Math.max(-1.80, Math.min(1.80, 2.15 * bestA));
            }
          }
        }
      }

      // Smooth diff-drive integration
      this.rover.linear_vel += Math.max(-1.4 * dt, Math.min(1.4 * dt, cmdV - this.rover.linear_vel));
      this.rover.angular_vel += Math.max(-3.6 * dt, Math.min(3.6 * dt, cmdW - this.rover.angular_vel));
      this.rover.x += this.rover.linear_vel * Math.cos(this.rover.yaw) * dt;
      this.rover.y += this.rover.linear_vel * Math.sin(this.rover.yaw) * dt;
      this.rover.yaw = this.normalizeAngle(this.rover.yaw + this.rover.angular_vel * dt);

      // Collision clamp
      const r = this.rover.radius;
      this.rover.x = Math.max(r + 0.01, Math.min(16 - r - 0.01, this.rover.x));
      this.rover.y = Math.max(r + 0.01, Math.min(10.8 - r - 0.01, this.rover.y));
      for (const b of this.world.beds) {
        const cx = Math.max(b.x_min, Math.min(b.x_max, this.rover.x));
        const cy = Math.max(b.y_min, Math.min(b.y_max, this.rover.y));
        const dx = this.rover.x - cx, dy = this.rover.y - cy;
        const d = Math.hypot(dx, dy);
        if (d < r && d > 1e-6) {
          this.rover.x += (dx / d) * (r + 0.005 - d);
          this.rover.y += (dy / d) * (r + 0.005 - d);
        }
      }
      for (const o of this.obstacles) {
        const dx = this.rover.x - o.x, dy = this.rover.y - o.y;
        const d = Math.hypot(dx, dy);
        if (d < r + o.radius && d > 1e-6) {
          this.rover.x += (dx / d) * (r + o.radius + 0.005 - d);
          this.rover.y += (dy / d) * (r + o.radius + 0.005 - d);
        }
      }

      const last = this.traversed[this.traversed.length - 1];
      if (!last || Math.hypot(this.rover.x - last[0], this.rover.y - last[1]) >= 0.12) {
        this.traversed.push([Number(this.rover.x.toFixed(3)), Number(this.rover.y.toFixed(3))]);
        if (this.traversed.length > 1200) this.traversed.shift();
      }

      for (const p of this.plants) {
        if (p.status === 0 && Math.hypot(p.x - this.rover.x, p.y - this.rover.y) <= 1.65) {
          p.status = p.true_status;
        }
      }
    }

    getState() {
      let scanned = 0, dry = 0, diseased = 0;
      for (const p of this.plants) {
        if (p.status !== 0) scanned++;
        if (p.status === 2) dry++;
        if (p.status === 3) diseased++;
      }
      return {
        source: "demo",
        timestamp: Date.now() / 1000,
        world: this.world,
        rover: { ...this.rover },
        telemetry: {
          control_mode: this.controlMode,
          mission_state: this.missionState,
          progress_ratio: this.progress,
          total_plants: this.plants.length,
          scanned_plants: scanned,
          dry_plants: dry,
          diseased_plants: diseased,
          min_obstacle_distance: Number(this.minClearance.toFixed(2)),
          active_aisle: this.activeAisle,
        },
        scan: {
          angle_min: -Math.PI,
          angle_increment: (2 * Math.PI) / (this.scanRanges.length - 1),
          range_max: 6.5,
          mount_x_offset: 0.12,
          ranges: this.scanRanges,
        },
        plants: this.plants,
        obstacles: this.obstacles,
        planned_path: this.path.map((p) => [p.x, p.y]),
        traversed_path: this.traversed,
      };
    }
  }

  // ---------------------------------------------------------------------------
  // Backend transport (ROS 2 SSE + REST, with clean fallback to LocalDemoSim)
  // ---------------------------------------------------------------------------
  async function postApi(path, body) {
    if (!isLiveRos && demoEngine) {
      return handleDemoAction(path, body);
    }
    const resp = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    return resp.json();
  }

  function handleDemoAction(path, body) {
    if (path === "/api/mode") {
      const m = String(body.mode || "").toUpperCase();
      if (m === "RESET") {
        demoEngine.seed += 13;
        demoEngine.resetAll(false);
        velHistory = [];
      } else {
        demoEngine.controlMode = m;
        if (m === "AUTO" && demoEngine.missionState === "COMPLETED") {
          demoEngine.buildPath(0, true);
        }
      }
      return { ok: true, mode: demoEngine.controlMode };
    }
    if (path === "/api/obstacle") {
      if (body.action === "clear") {
        demoEngine.obstacles = [];
        return { ok: true, message: "已清空全部障碍物" };
      }
      if (body.action === "remove") {
        let idx = -1, best = 0.95;
        demoEngine.obstacles.forEach((o, i) => {
          const d = Math.hypot(o.x - body.x, o.y - body.y);
          if (d < best) { best = d; idx = i; }
        });
        if (idx >= 0) {
          demoEngine.obstacles.splice(idx, 1);
          return { ok: true, message: "已移除障碍物" };
        }
        return { ok: false, message: "未找到障碍物" };
      }
      const d = Math.hypot(body.x - demoEngine.rover.x, body.y - demoEngine.rover.y);
      if (d < demoEngine.rover.radius + 0.42) {
        return { ok: false, message: "离巡检车太近，无法放置" };
      }
      demoEngine.obstacles.push({
        id: demoEngine.nextObsId++,
        x: Math.max(0.35, Math.min(15.65, body.x)),
        y: Math.max(0.35, Math.min(10.45, body.y)),
        radius: body.radius || 0.28,
      });
      return { ok: true, message: "已放置障碍物" };
    }
    if (path === "/api/inspect") {
      const aisle = Number(body.target_aisle || 0);
      if (body.reset_observations) {
        for (const p of demoEngine.plants) p.status = 0;
      }
      demoEngine.buildPath(aisle, true);
      demoEngine.controlMode = "AUTO";
      demoEngine.missionState = "INSPECTING";
      return { ok: true };
    }
    if (path === "/api/cmd_vel") {
      demoEngine.manualCmd = {
        linear: body.linear || 0,
        angular: body.angular || 0,
        stamp: performance.now(),
      };
      return { ok: true };
    }
    return { ok: false };
  }

  function startDemoMode() {
    if (demoEngine) return;
    isLiveRos = false;
    demoEngine = new LocalDemoSim();
    connectionPill.classList.remove("live");
    connectionPill.classList.add("demo");
    connectionLabel.textContent = "本地演示模式";
    appState = demoEngine.getState();
    syncUI(appState);

    let prev = performance.now();
    setInterval(() => {
      if (isLiveRos) return;
      const now = performance.now();
      const dt = Math.min(0.06, (now - prev) / 1000);
      prev = now;
      demoEngine.step(dt);
      appState = demoEngine.getState();
      syncUI(appState);
    }, 33);
  }

  function connectRosStream() {
    if (window.location.protocol === "file:") {
      startDemoMode();
      return;
    }

    let gotFirstFrame = false;
    const fallbackTimer = setTimeout(() => {
      if (!gotFirstFrame) startDemoMode();
    }, 1500);

    const applyLiveFrame = (data) => {
      gotFirstFrame = true;
      clearTimeout(fallbackTimer);
      if (!isLiveRos) {
        isLiveRos = true;
        connectionPill.classList.remove("demo");
        connectionPill.classList.add("live");
        connectionLabel.textContent = "ROS 2 Jazzy · 实时连接";
      }
      appState = data;
      syncUI(appState);
    };

    // Instant first paint before the SSE stream delivers its first chunk
    fetch("/api/state", { cache: "no-store" })
      .then((r) => (r.ok ? r.json() : null))
      .then((data) => {
        if (data && data.world) applyLiveFrame(data);
      })
      .catch(() => {});

    if (new URLSearchParams(window.location.search).has("snapshot")) {
      return;
    }

    try {
      const es = new EventSource("/api/stream");
      es.onmessage = (ev) => {
        try {
          applyLiveFrame(JSON.parse(ev.data));
        } catch (_) {
          // ignore malformed chunk
        }
      };
      es.onerror = () => {
        if (!gotFirstFrame) {
          es.close();
          clearTimeout(fallbackTimer);
          startDemoMode();
        }
      };
    } catch (_) {
      clearTimeout(fallbackTimer);
      startDemoMode();
    }
  }

  // ---------------------------------------------------------------------------
  // UI synchronization (KPIs, badges, anomaly list, velocity history)
  // ---------------------------------------------------------------------------
  function syncUI(state) {
    if (!state) return;
    const tel = state.telemetry;
    const rv = state.rover;

    const badgeInfo = MISSION_LABELS[tel.mission_state] || { text: tel.mission_state, cls: "idle" };
    missionBadge.textContent = badgeInfo.text;
    missionBadge.className = "state-badge " + badgeInfo.cls;

    aisleLabel.textContent = `通道 ${tel.active_aisle || 1}`;
    const deg = Math.round((rv.yaw * 180) / Math.PI);
    poseLabel.textContent = `x ${rv.x.toFixed(2)} m · y ${rv.y.toFixed(2)} m · ${deg}°`;

    const pct = Math.round((tel.progress_ratio || 0) * 100);
    progressPercent.textContent = `${pct}%`;
    progressFill.style.width = `${pct}%`;

    const anomalies = (tel.dry_plants || 0) + (tel.diseased_plants || 0);
    kpiScanned.textContent = `${tel.scanned_plants} / ${tel.total_plants}`;
    kpiAnomalies.textContent = String(anomalies);
    kpiSpeed.textContent = `${rv.linear_vel.toFixed(2)} m/s`;
    kpiClearance.textContent = `${Number(tel.min_obstacle_distance).toFixed(2)} m`;

    // Segmented mode highlight
    document.querySelectorAll(".seg-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.mode === tel.control_mode);
    });
    teleopPad.hidden = tel.control_mode !== "MANUAL";

    // Prefer server-side buffered velocity history on initial connect so the chart is never empty
    if (Array.isArray(state.velocity_history) && state.velocity_history.length >= 2) {
      velHistory = state.velocity_history.map((pair) => ({ v: pair[0], w: pair[1] }));
      drawVelocityChart();
    } else {
      const now = performance.now();
      if (now - lastHistorySample >= 100) {
        lastHistorySample = now;
        velHistory.push({ v: rv.linear_vel, w: rv.angular_vel });
        if (velHistory.length > 140) velHistory.shift();
        drawVelocityChart();
      }
    }

    // Update anomaly list only when items change
    const abnormalPlants = (state.plants || []).filter((p) => p.status === 2 || p.status === 3);
    abnormalPlants.sort((a, b) => b.status - a.status || a.id - b.id);
    const sig = abnormalPlants.map((p) => `${p.id}:${p.status}`).join(",");
    if (sig !== lastAnomalySignature) {
      lastAnomalySignature = sig;
      anomalyPill.textContent = `${abnormalPlants.length} 株`;
      if (abnormalPlants.length === 0) {
        anomalyList.innerHTML =
          '<div class="empty-state">巡检进行中，发现缺水或病害植株后会记录在这里。</div>';
      } else {
        anomalyList.innerHTML = abnormalPlants
          .map((p) => {
            const cls = p.status === 3 ? "diseased" : "dry";
            const label = p.status === 3 ? "病害" : "缺水";
            return `
              <div class="anomaly-item" data-plant-id="${p.id}">
                <div class="anomaly-main">
                  <span class="anomaly-id">#P${String(p.id).padStart(2, "0")} · 第 ${p.row} 垄</span>
                  <span class="anomaly-metrics">含水 ${p.moisture.toFixed(1)}% · ${p.temp.toFixed(1)}°C · 健康 ${Math.round(p.health * 100)}%</span>
                </div>
                <span class="status-tag ${cls}">${label}</span>
              </div>
            `;
          })
          .join("");

        anomalyList.querySelectorAll(".anomaly-item").forEach((el) => {
          const pid = Number(el.dataset.plantId);
          el.addEventListener("mouseenter", () => {
            listHighlightedPlantId = pid;
            el.classList.add("highlighted");
          });
          el.addEventListener("mouseleave", () => {
            if (listHighlightedPlantId === pid) listHighlightedPlantId = null;
            el.classList.remove("highlighted");
          });
        });
      }
    }
  }

  // ---------------------------------------------------------------------------
  // High-DPI Greenhouse Canvas Renderer
  // ---------------------------------------------------------------------------
  function resizeCanvas(el, context) {
    const rect = el.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(rect.width * dpr));
    const h = Math.max(1, Math.round(rect.height * dpr));
    if (el.width !== w || el.height !== h) {
      el.width = w;
      el.height = h;
    }
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { width: rect.width, height: rect.height };
  }

  function drawRoundedRect(c, x, y, w, h, r) {
    const rr = Math.min(r, w / 2, h / 2);
    c.beginPath();
    c.moveTo(x + rr, y);
    c.arcTo(x + w, y, x + w, y + h, rr);
    c.arcTo(x + w, y + h, x, y + h, rr);
    c.arcTo(x, y + h, x, y, rr);
    c.arcTo(x, y, x + w, y, rr);
    c.closePath();
  }

  function drawScene(nowMs) {
    const { width, height } = resizeCanvas(canvas, ctx);
    ctx.clearRect(0, 0, width, height);

    if (!appState) {
      requestAnimationFrame(drawScene);
      return;
    }

    const world = appState.world;
    view.worldW = world.width;
    view.worldH = world.height;

    const padL = 44;
    const padR = 26;
    const padT = 22;
    const padB = 72;
    const availW = Math.max(120, width - padL - padR);
    const availH = Math.max(120, height - padT - padB);
    view.scale = Math.min(availW / world.width, availH / world.height);
    view.offsetX = padL + (availW - world.width * view.scale) * 0.5;
    view.offsetY = padT + (availH - world.height * view.scale) * 0.36;

    const tl = worldToScreen(0, world.height);
    const mapW = world.width * view.scale;
    const mapH = world.height * view.scale;

    // Greenhouse floor plate
    ctx.save();
    ctx.shadowColor = "rgba(25, 30, 26, 0.05)";
    ctx.shadowBlur = 18;
    ctx.shadowOffsetY = 4;
    ctx.fillStyle = "#fcfbf7";
    drawRoundedRect(ctx, tl.x, tl.y, mapW, mapH, 6);
    ctx.fill();
    ctx.restore();

    // Fine architectural grid (1m major, 0.5m subtle minor)
    ctx.save();
    ctx.beginPath();
    ctx.rect(tl.x, tl.y, mapW, mapH);
    ctx.clip();

    ctx.strokeStyle = "#f1efe7";
    ctx.lineWidth = 1;
    for (let x = 0.5; x < world.width; x += 1.0) {
      const p = worldToScreen(x, 0);
      ctx.beginPath();
      ctx.moveTo(p.x, tl.y);
      ctx.lineTo(p.x, tl.y + mapH);
      ctx.stroke();
    }
    for (let y = 0.5; y < world.height; y += 1.0) {
      const p = worldToScreen(0, y);
      ctx.beginPath();
      ctx.moveTo(tl.x, p.y);
      ctx.lineTo(tl.x + mapW, p.y);
      ctx.stroke();
    }

    ctx.strokeStyle = "#e7e4da";
    ctx.lineWidth = 1;
    for (let x = 1; x < world.width; x += 1) {
      const p = worldToScreen(x, 0);
      ctx.beginPath();
      ctx.moveTo(p.x, tl.y);
      ctx.lineTo(p.x, tl.y + mapH);
      ctx.stroke();
    }
    for (let y = 1; y < world.height; y += 1) {
      const p = worldToScreen(0, y);
      ctx.beginPath();
      ctx.moveTo(tl.x, p.y);
      ctx.lineTo(tl.x + mapW, p.y);
      ctx.stroke();
    }

    // Subtle aisle center labels
    ctx.font = '500 10.5px "JetBrains Mono", monospace';
    ctx.fillStyle = "#b0b6ae";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    (world.aisles || []).forEach((ay, idx) => {
      const p = worldToScreen(0.32, ay);
      ctx.fillText(`A${idx + 1}`, p.x, p.y);
    });

    // Raised crop beds
    for (const bed of world.beds || []) {
      const bTL = worldToScreen(bed.x_min, bed.y_max);
      const bw = (bed.x_max - bed.x_min) * view.scale;
      const bh = (bed.y_max - bed.y_min) * view.scale;

      ctx.fillStyle = "#e8efe4";
      ctx.strokeStyle = "#c4d2bd";
      ctx.lineWidth = 1.25;
      drawRoundedRect(ctx, bTL.x, bTL.y, bw, bh, 5);
      ctx.fill();
      ctx.stroke();

      // Subtle bed centerline
      ctx.strokeStyle = "rgba(116, 142, 114, 0.25)";
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(bTL.x + 8, bTL.y + bh * 0.5);
      ctx.lineTo(bTL.x + bw - 8, bTL.y + bh * 0.5);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.font = '500 10px "JetBrains Mono", monospace';
      ctx.fillStyle = "#8ca089";
      ctx.textAlign = "center";
      ctx.fillText(`BED 0${bed.index}`, bTL.x + bw * 0.5, bTL.y + bh * 0.5);
    }

    // Planned serpentine path (subtle dashed line)
    const planned = appState.planned_path || [];
    if (planned.length > 1) {
      ctx.save();
      ctx.strokeStyle = "rgba(104, 116, 108, 0.42)";
      ctx.lineWidth = 1.5;
      ctx.setLineDash([5, 5]);
      ctx.beginPath();
      planned.forEach((pt, idx) => {
        const s = worldToScreen(pt[0], pt[1]);
        if (idx === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      });
      ctx.stroke();
      ctx.restore();
    }

    // Traversed path (crisp sage line)
    const trail = appState.traversed_path || [];
    if (trail.length > 1) {
      ctx.save();
      ctx.strokeStyle = "rgba(60, 110, 78, 0.85)";
      ctx.lineWidth = 2.4;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      trail.forEach((pt, idx) => {
        const s = worldToScreen(pt[0], pt[1]);
        if (idx === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      });
      ctx.stroke();
      ctx.restore();
    }

    // 2D LiDAR scan polygon & endpoint dots
    drawLidar(appState.rover, appState.scan);

    // Crop plants
    drawPlants(appState.plants || [], nowMs);

    // Dynamic obstacles
    drawObstacles(appState.obstacles || []);

    // Placement ripples
    ripples = ripples.filter((rp) => nowMs - rp.t0 < 450);
    for (const rp of ripples) {
      const k = (nowMs - rp.t0) / 450;
      const s = worldToScreen(rp.x, rp.y);
      ctx.beginPath();
      ctx.arc(s.x, s.y, (0.28 + 0.55 * k) * view.scale, 0, Math.PI * 2);
      ctx.strokeStyle = `rgba(180, 98, 71, ${(1 - k) * 0.65})`;
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }

    // Rover body on top
    drawRover(appState.rover, appState.telemetry.mission_state, nowMs);

    ctx.restore();

    // Crisp outer greenhouse boundary frame + corner ticks + meter ticks
    ctx.strokeStyle = "#b8b4a4";
    ctx.lineWidth = 1.6;
    drawRoundedRect(ctx, tl.x, tl.y, mapW, mapH, 6);
    ctx.stroke();

    ctx.font = '500 10px "JetBrains Mono", monospace';
    ctx.fillStyle = "#8f968f";
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let x = 0; x <= world.width; x += 2) {
      const p = worldToScreen(x, 0);
      ctx.fillText(`${x}m`, p.x, tl.y + mapH + 6);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let y = 0; y <= Math.floor(world.height); y += 2) {
      const p = worldToScreen(0, y);
      ctx.fillText(`${y}m`, tl.x - 8, p.y);
    }

    requestAnimationFrame(drawScene);
  }

  function drawLidar(rover, scan) {
    if (!scan || !scan.ranges || scan.ranges.length === 0) return;
    const mount = scan.mount_x_offset || 0.12;
    const ox = rover.x + mount * Math.cos(rover.yaw);
    const oy = rover.y + mount * Math.sin(rover.yaw);
    const origin = worldToScreen(ox, oy);

    const hits = [];
    const n = scan.ranges.length;
    for (let i = 0; i < n; i++) {
      const d = scan.ranges[i];
      const a = rover.yaw + scan.angle_min + i * scan.angle_increment;
      const hx = ox + d * Math.cos(a);
      const hy = oy + d * Math.sin(a);
      hits.push({ s: worldToScreen(hx, hy), d });
    }

    // Soft translucent LiDAR visibility polygon
    ctx.save();
    ctx.beginPath();
    hits.forEach((h, idx) => {
      if (idx === 0) ctx.moveTo(h.s.x, h.s.y);
      else ctx.lineTo(h.s.x, h.s.y);
    });
    ctx.closePath();
    ctx.fillStyle = "rgba(60, 110, 78, 0.068)";
    ctx.fill();
    ctx.strokeStyle = "rgba(60, 110, 78, 0.16)";
    ctx.lineWidth = 0.9;
    ctx.stroke();

    // Subtle radial rays every 6th beam
    ctx.strokeStyle = "rgba(60, 110, 78, 0.12)";
    ctx.lineWidth = 0.8;
    for (let i = 0; i < hits.length; i += 6) {
      ctx.beginPath();
      ctx.moveTo(origin.x, origin.y);
      ctx.lineTo(hits[i].s.x, hits[i].s.y);
      ctx.stroke();
    }

    // Crisp hit endpoints (terracotta for close obstacles, muted sage for far walls)
    for (let i = 0; i < hits.length; i += 2) {
      const h = hits[i];
      if (h.d >= scan.range_max - 0.05) continue;
      ctx.fillStyle = h.d < 1.25 ? "rgba(183, 74, 62, 0.88)" : "rgba(60, 110, 78, 0.50)";
      ctx.beginPath();
      ctx.arc(h.s.x, h.s.y, h.d < 1.25 ? 2.1 : 1.5, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  function drawPlants(plants, nowMs) {
    const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.0055);
    const baseR = Math.max(4.4, 0.145 * view.scale);

    for (const p of plants) {
      const s = worldToScreen(p.x, p.y);
      const isFocus = p.id === hoveredPlantId || p.id === listHighlightedPlantId;

      if (p.status === 3) {
        // Diseased soft alert halo
        ctx.beginPath();
        ctx.arc(s.x, s.y, baseR + 3 + pulse * 3.5, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(183, 74, 62, ${0.12 + 0.1 * pulse})`;
        ctx.fill();
      } else if (p.status === 2) {
        ctx.beginPath();
        ctx.arc(s.x, s.y, baseR + 2.5, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(194, 128, 36, 0.16)";
        ctx.fill();
      }

      ctx.beginPath();
      ctx.arc(s.x, s.y, isFocus ? baseR + 1.5 : baseR, 0, Math.PI * 2);
      if (p.status === 0) {
        ctx.fillStyle = "#d9dfd6";
        ctx.strokeStyle = "#aeb8aa";
        ctx.lineWidth = 1.1;
        ctx.fill();
        ctx.stroke();
      } else if (p.status === 1) {
        ctx.fillStyle = "#3c6e4e";
        ctx.fill();
      } else if (p.status === 2) {
        ctx.fillStyle = "#c28024";
        ctx.fill();
      } else {
        ctx.fillStyle = "#b74a3e";
        ctx.fill();
      }

      if (isFocus) {
        ctx.beginPath();
        ctx.arc(s.x, s.y, baseR + 5.5, 0, Math.PI * 2);
        ctx.strokeStyle = "#1f2421";
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    }
  }

  function drawObstacles(obstacles) {
    for (const o of obstacles) {
      const s = worldToScreen(o.x, o.y);
      const r = o.radius * view.scale;
      const isHover = o.id === hoveredObstacleId;

      ctx.save();
      ctx.shadowColor = "rgba(31, 36, 33, 0.14)";
      ctx.shadowBlur = 10;
      ctx.shadowOffsetY = 2;

      ctx.beginPath();
      ctx.arc(s.x, s.y, r, 0, Math.PI * 2);
      ctx.fillStyle = isHover ? "#a44b37" : "#ba664a";
      ctx.fill();
      ctx.restore();

      // Architectural diagonal hatch inside obstacle
      ctx.save();
      ctx.beginPath();
      ctx.arc(s.x, s.y, r - 1.5, 0, Math.PI * 2);
      ctx.clip();
      ctx.strokeStyle = "rgba(255, 250, 244, 0.28)";
      ctx.lineWidth = 1.2;
      for (let d = -r * 2; d <= r * 2; d += 6) {
        ctx.beginPath();
        ctx.moveTo(s.x + d - r, s.y - r);
        ctx.lineTo(s.x + d + r, s.y + r);
        ctx.stroke();
      }
      ctx.restore();

      ctx.beginPath();
      ctx.arc(s.x, s.y, r, 0, Math.PI * 2);
      ctx.strokeStyle = isHover ? "#1f2421" : "#874330";
      ctx.lineWidth = isHover ? 2.0 : 1.4;
      ctx.stroke();

      ctx.font = '600 9.5px "JetBrains Mono", monospace';
      ctx.fillStyle = "#fffaf4";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(isHover ? "×" : `B${o.id}`, s.x, s.y + 0.5);
    }
  }

  function drawRover(rover, missionState, nowMs) {
    const s = worldToScreen(rover.x, rover.y);
    const L = 0.50 * view.scale;
    const W = 0.38 * view.scale;

    ctx.save();
    ctx.translate(s.x, s.y);
    ctx.rotate(-rover.yaw);

    // Subtle lateral canopy sensor sweep arcs while actively inspecting
    if (missionState === "INSPECTING" || missionState === "AVOIDING") {
      const scanAlpha = 0.08 + 0.05 * Math.sin(nowMs * 0.008);
      ctx.fillStyle = `rgba(60, 110, 78, ${scanAlpha})`;
      const sensorR = 1.55 * view.scale;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.arc(0, 0, sensorR, -Math.PI * 0.62, -Math.PI * 0.38);
      ctx.closePath();
      ctx.fill();

      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.arc(0, 0, sensorR, Math.PI * 0.38, Math.PI * 0.62);
      ctx.closePath();
      ctx.fill();
    }

    // Soft drop shadow
    ctx.save();
    ctx.shadowColor = "rgba(20, 26, 22, 0.22)";
    ctx.shadowBlur = 12;
    ctx.shadowOffsetY = 3;

    // Wheels
    ctx.fillStyle = "#242827";
    const wheelW = L * 0.34;
    const wheelH = W * 0.17;
    drawRoundedRect(ctx, -wheelW * 0.55, -W * 0.58, wheelW, wheelH, 2.5);
    ctx.fill();
    drawRoundedRect(ctx, -wheelW * 0.55, W * 0.58 - wheelH, wheelW, wheelH, 2.5);
    ctx.fill();

    // Ceramic white chassis
    ctx.fillStyle = "#faf9f5";
    ctx.strokeStyle = "#2d3330";
    ctx.lineWidth = 1.6;
    drawRoundedRect(ctx, -L * 0.5, -W * 0.46, L, W * 0.92, 5);
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Front status accent bar
    let accent = "#3c6e4e";
    if (missionState === "AVOIDING") accent = "#c28024";
    else if (missionState === "BLOCKED") accent = "#b74a3e";
    else if (missionState === "MANUAL") accent = "#4c5955";

    ctx.fillStyle = accent;
    drawRoundedRect(ctx, L * 0.32, -W * 0.33, L * 0.12, W * 0.66, 2);
    ctx.fill();

    // LiDAR turret at front offset
    const turretX = 0.12 * view.scale;
    const turretR = Math.max(4.5, 0.095 * view.scale);
    ctx.beginPath();
    ctx.arc(turretX, 0, turretR, 0, Math.PI * 2);
    ctx.fillStyle = "#2b302e";
    ctx.fill();

    ctx.beginPath();
    ctx.arc(turretX, 0, turretR * 0.55, 0, Math.PI * 2);
    ctx.fillStyle = "#c99642";
    ctx.fill();

    // Crisp heading chevron
    ctx.strokeStyle = "#2d3330";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(-L * 0.22, -W * 0.15);
    ctx.lineTo(-L * 0.06, 0);
    ctx.lineTo(-L * 0.22, W * 0.15);
    ctx.stroke();

    ctx.restore();
  }

  // ---------------------------------------------------------------------------
  // Velocity Chart Renderer
  // ---------------------------------------------------------------------------
  function drawVelocityChart() {
    const { width, height } = resizeCanvas(chartCanvas, chartCtx);
    chartCtx.clearRect(0, 0, width, height);

    const padL = 28;
    const padR = 8;
    const padT = 8;
    const padB = 14;
    const cw = width - padL - padR;
    const ch = height - padT - padB;
    const midY = padT + ch * 0.58;

    // Horizontal guide lines
    chartCtx.strokeStyle = "#ebe8de";
    chartCtx.lineWidth = 1;
    for (const frac of [0, 0.58, 1]) {
      const y = padT + ch * frac;
      chartCtx.beginPath();
      chartCtx.moveTo(padL, y);
      chartCtx.lineTo(width - padR, y);
      chartCtx.stroke();
    }

    chartCtx.font = '500 9.5px "JetBrains Mono", monospace';
    chartCtx.fillStyle = "#9aa19b";
    chartCtx.textAlign = "right";
    chartCtx.textBaseline = "middle";
    chartCtx.fillText("1.0", padL - 5, padT + 2);
    chartCtx.fillText("0.0", padL - 5, midY);
    chartCtx.fillText("-1.0", padL - 5, padT + ch);

    if (velHistory.length < 2) return;

    const toX = (i) => padL + (i / (velHistory.length - 1)) * cw;
    const toYV = (v) => midY - Math.max(-0.8, Math.min(1.05, v)) * (ch * 0.52);
    const toYW = (w) => midY - Math.max(-1.8, Math.min(1.8, w)) * (ch * 0.24);

    // Soft area under v
    chartCtx.beginPath();
    chartCtx.moveTo(toX(0), midY);
    velHistory.forEach((p, i) => chartCtx.lineTo(toX(i), toYV(p.v)));
    chartCtx.lineTo(toX(velHistory.length - 1), midY);
    chartCtx.closePath();
    chartCtx.fillStyle = "rgba(60, 110, 78, 0.11)";
    chartCtx.fill();

    // Angular velocity (amber dashed)
    chartCtx.save();
    chartCtx.strokeStyle = "rgba(194, 128, 36, 0.85)";
    chartCtx.lineWidth = 1.4;
    chartCtx.setLineDash([3, 3]);
    chartCtx.beginPath();
    velHistory.forEach((p, i) => {
      const x = toX(i), y = toYW(p.w);
      if (i === 0) chartCtx.moveTo(x, y);
      else chartCtx.lineTo(x, y);
    });
    chartCtx.stroke();
    chartCtx.restore();

    // Linear velocity (sage solid)
    chartCtx.strokeStyle = "#3c6e4e";
    chartCtx.lineWidth = 1.9;
    chartCtx.beginPath();
    velHistory.forEach((p, i) => {
      const x = toX(i), y = toYV(p.v);
      if (i === 0) chartCtx.moveTo(x, y);
      else chartCtx.lineTo(x, y);
    });
    chartCtx.stroke();
  }

  // ---------------------------------------------------------------------------
  // Interactive Events (Obstacles, Plant Hover, Modes, Aisles, Manual Teleop)
  // ---------------------------------------------------------------------------
  canvas.addEventListener("mousemove", (ev) => {
    if (!appState) return;
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left;
    const sy = ev.clientY - rect.top;
    const wpt = screenToWorld(sx, sy);

    // Check obstacle hover first
    let foundObs = null;
    for (const o of appState.obstacles || []) {
      if (Math.hypot(o.x - wpt.x, o.y - wpt.y) <= o.radius + 0.14) {
        foundObs = o.id;
        break;
      }
    }
    hoveredObstacleId = foundObs;
    canvasWrap.style.cursor = foundObs ? "pointer" : "crosshair";

    // Check plant hover
    let foundPlant = null;
    let bestD = 0.36;
    for (const p of appState.plants || []) {
      const d = Math.hypot(p.x - wpt.x, p.y - wpt.y);
      if (d < bestD) {
        bestD = d;
        foundPlant = p;
      }
    }
    hoveredPlantId = foundPlant ? foundPlant.id : null;

    if (foundPlant) {
      const statusLabel = STATUS_TEXT[foundPlant.status] || "未知";
      plantTooltip.innerHTML = `
        <div class="tt-title">
          <span>#P${String(foundPlant.id).padStart(2, "0")} · 第 ${foundPlant.row} 垄</span>
          <span>${statusLabel}</span>
        </div>
        ${
          foundPlant.status === 0
            ? '<div class="tt-row"><span>状态</span><span>待巡检采样</span></div>'
            : `
              <div class="tt-row"><span>健康评分</span><span>${Math.round(foundPlant.health * 100)}%</span></div>
              <div class="tt-row"><span>基质含水</span><span>${foundPlant.moisture.toFixed(1)}%</span></div>
              <div class="tt-row"><span>冠层温度</span><span>${foundPlant.temp.toFixed(1)} °C</span></div>
            `
        }
      `;
      const tx = Math.min(rect.width - 190, Math.max(10, sx + 14));
      const ty = Math.min(rect.height - 108, Math.max(10, sy - 12));
      plantTooltip.style.left = `${tx}px`;
      plantTooltip.style.top = `${ty}px`;
      plantTooltip.hidden = false;
    } else {
      plantTooltip.hidden = true;
    }
  });

  canvas.addEventListener("mouseleave", () => {
    hoveredPlantId = null;
    hoveredObstacleId = null;
    plantTooltip.hidden = true;
  });

  canvas.addEventListener("click", async (ev) => {
    if (!appState) return;
    const rect = canvas.getBoundingClientRect();
    const wpt = screenToWorld(ev.clientX - rect.left, ev.clientY - rect.top);
    if (wpt.x < 0.2 || wpt.x > appState.world.width - 0.2 || wpt.y < 0.2 || wpt.y > appState.world.height - 0.2) {
      return;
    }

    // Clicking an existing obstacle removes it; otherwise place a new crate
    const hitObs = (appState.obstacles || []).find(
      (o) => Math.hypot(o.x - wpt.x, o.y - wpt.y) <= o.radius + 0.18
    );

    if (hitObs) {
      const res = await postApi("/api/obstacle", { action: "remove", x: hitObs.x, y: hitObs.y });
      showToast(res.ok ? `已移除障碍 #B${hitObs.id}` : res.message || "移除失败");
    } else {
      // Avoid placing directly inside a crop bed
      const insideBed = (appState.world.beds || []).some(
        (b) => wpt.x >= b.x_min - 0.1 && wpt.x <= b.x_max + 0.1 && wpt.y >= b.y_min - 0.1 && wpt.y <= b.y_max + 0.1
      );
      if (insideBed) {
        showToast("请在通道区域放置障碍物");
        return;
      }
      const res = await postApi("/api/obstacle", {
        action: "add",
        x: Number(wpt.x.toFixed(2)),
        y: Number(wpt.y.toFixed(2)),
        radius: 0.28,
      });
      if (res.ok) {
        ripples.push({ x: wpt.x, y: wpt.y, t0: performance.now() });
        showToast(`已在 (${wpt.x.toFixed(1)}, ${wpt.y.toFixed(1)}) 放置临时障碍`);
      } else {
        showToast(res.message || "放置失败");
      }
    }
  });

  // Top mode segmented buttons
  document.querySelectorAll(".seg-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const mode = btn.dataset.mode;
      const res = await postApi("/api/mode", { mode });
      if (!res.ok) showToast(res.message || "模式切换失败");
    });
  });

  document.getElementById("btnReset").addEventListener("click", async () => {
    velHistory = [];
    selectedAisleChip = 0;
    updateAisleChips();
    await postApi("/api/mode", { mode: "RESET" });
    showToast("仿真与植株数据已重置");
  });

  document.getElementById("btnClearObstacles").addEventListener("click", async () => {
    await postApi("/api/obstacle", { action: "clear", x: 0, y: 0 });
    showToast("已清空通道障碍物");
  });

  // Aisle inspection action buttons
  function updateAisleChips() {
    document.querySelectorAll(".chip-btn[data-aisle]").forEach((btn) => {
      btn.classList.toggle("active", Number(btn.dataset.aisle) === selectedAisleChip);
    });
  }

  document.querySelectorAll(".chip-btn[data-aisle]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      selectedAisleChip = Number(btn.dataset.aisle);
      updateAisleChips();
      await postApi("/api/inspect", {
        target_aisle: selectedAisleChip,
        reset_observations: false,
      });
      showToast(selectedAisleChip === 0 ? "已派发全棚巡检任务" : `已派发通道 ${selectedAisleChip} 巡检任务`);
    });
  });

  // Export JSON report
  document.getElementById("btnExport").addEventListener("click", () => {
    if (!appState) return;
    const report = {
      exported_at: new Date().toISOString(),
      source: appState.source,
      summary: appState.telemetry,
      anomalies: (appState.plants || []).filter((p) => p.status === 2 || p.status === 3),
      all_plants: appState.plants || [],
    };
    const blob = new Blob([JSON.stringify(report, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `greenhouse-inspection-${Date.now()}.json`;
    a.click();
    URL.revokeObjectURL(url);
    showToast("已导出巡检报告 JSON");
  });

  // Keyboard & virtual joystick teleop
  const KEY_MAP = {
    w: "w", arrowup: "w",
    s: "s", arrowdown: "s",
    a: "a", arrowleft: "a",
    d: "d", arrowright: "d",
  };

  function updateKeyBadges() {
    document.querySelectorAll(".key-hints kbd").forEach((el) => {
      el.classList.toggle("pressed", keysHeld.has(el.dataset.key));
    });
  }

  window.addEventListener("keydown", (ev) => {
    const k = KEY_MAP[ev.key.toLowerCase()];
    if (!k) return;
    if (appState && appState.telemetry.control_mode === "MANUAL") {
      ev.preventDefault();
      keysHeld.add(k);
      updateKeyBadges();
    }
  });

  window.addEventListener("keyup", (ev) => {
    const k = KEY_MAP[ev.key.toLowerCase()];
    if (!k) return;
    keysHeld.delete(k);
    updateKeyBadges();
  });

  function updateJoystickFromPointer(ev) {
    const rect = joystickBase.getBoundingClientRect();
    const cx = rect.left + rect.width * 0.5;
    const cy = rect.top + rect.height * 0.5;
    const maxR = rect.width * 0.34;
    let dx = ev.clientX - cx;
    let dy = ev.clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxR) {
      dx = (dx / dist) * maxR;
      dy = (dy / dist) * maxR;
    }
    joystickKnob.style.transform = `translate(${dx}px, ${dy}px)`;
    joyState.linear = (-dy / maxR) * 0.85;
    joyState.angular = (-dx / maxR) * 1.55;
  }

  joystickBase.addEventListener("pointerdown", (ev) => {
    joyState.active = true;
    joystickBase.setPointerCapture(ev.pointerId);
    updateJoystickFromPointer(ev);
  });

  joystickBase.addEventListener("pointermove", (ev) => {
    if (joyState.active) updateJoystickFromPointer(ev);
  });

  function releaseJoystick() {
    joyState.active = false;
    joyState.linear = 0;
    joyState.angular = 0;
    joystickKnob.style.transform = "translate(0px, 0px)";
  }

  joystickBase.addEventListener("pointerup", releaseJoystick);
  joystickBase.addEventListener("pointercancel", releaseJoystick);

  setInterval(() => {
    if (!appState || appState.telemetry.control_mode !== "MANUAL") return;
    let lin = 0;
    let ang = 0;
    if (joyState.active) {
      lin = joyState.linear;
      ang = joyState.angular;
    } else {
      if (keysHeld.has("w")) lin += 0.72;
      if (keysHeld.has("s")) lin -= 0.42;
      if (keysHeld.has("a")) ang += 1.35;
      if (keysHeld.has("d")) ang -= 1.35;
    }
    if (lin !== 0 || ang !== 0 || joyState.active) {
      postApi("/api/cmd_vel", { linear: lin, angular: ang }).catch(() => {});
    }
  }, 80);

  // Boot
  connectRosStream();
  requestAnimationFrame(drawScene);
})();
