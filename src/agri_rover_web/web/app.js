(() => {
  "use strict";

  const STATUS_TEXT = { 0: "未巡检", 1: "正常", 2: "缺水预警", 3: "病害异常" };

  const MISSION_LABELS = {
    IDLE: { text: "待命", cls: "idle" },
    INSPECTING: { text: "巡检中", cls: "inspecting" },
    TRIAGING: { text: "A* 急救", cls: "triaging" },
    TREATING: { text: "喷雾救治", cls: "treating" },
    RETURNING: { text: "返航补给", cls: "returning" },
    RECHARGING: { text: "充电加水中", cls: "recharging" },
    AVOIDING: { text: "绕行障碍", cls: "avoiding" },
    BLOCKED: { text: "通道受阻", cls: "blocked" },
    COMPLETED: { text: "挑战结算", cls: "completed" },
    MANUAL: { text: "手动接管", cls: "manual" },
    PAUSED: { text: "已暂停", cls: "paused" },
  };

  const TOOL_HINTS = {
    crate: "左键在通道放置果筐，点击已有障碍移除",
    worker: "左键在通道投放巡逻工人（实时移动障碍）",
    infect: "左键点击任意植株制造突发传染病源",
    puddle: "左键在通道放置湿滑积水区（驶过降速）",
  };

  const canvas = document.getElementById("greenhouseCanvas");
  const ctx = canvas.getContext("2d");
  const chartCanvas = document.getElementById("velocityChart");
  const chartCtx = chartCanvas.getContext("2d");
  const canvasWrap = document.getElementById("canvasWrap");
  const plantTooltip = document.getElementById("plantTooltip");
  const toastEl = document.getElementById("toast");

  const connectionPill = document.getElementById("connectionPill");
  const connectionLabel = document.getElementById("connectionLabel");
  const btnChallenge = document.getElementById("btnChallenge");
  const challengeLabel = document.getElementById("challengeLabel");
  const missionBadge = document.getElementById("missionBadge");
  const aisleLabel = document.getElementById("aisleLabel");
  const poseLabel = document.getElementById("poseLabel");
  const heatwavePill = document.getElementById("heatwavePill");
  const stageHint = document.getElementById("stageHint");

  const healthPercent = document.getElementById("healthPercent");
  const batteryFill = document.getElementById("batteryFill");
  const batteryVal = document.getElementById("batteryVal");
  const tankFill = document.getElementById("tankFill");
  const tankVal = document.getElementById("tankVal");
  const kpiTreated = document.getElementById("kpiTreated");
  const kpiSpeed = document.getElementById("kpiSpeed");
  const kpiClearance = document.getElementById("kpiClearance");
  const anomalyPill = document.getElementById("anomalyPill");
  const anomalyList = document.getElementById("anomalyList");

  const teleopPad = document.getElementById("teleopPad");
  const joystickBase = document.getElementById("joystickBase");
  const joystickKnob = document.getElementById("joystickKnob");

  const challengeModal = document.getElementById("challengeModal");
  const modalGrade = document.getElementById("modalGrade");
  const modalHealth = document.getElementById("modalHealth");
  const modalSummary = document.getElementById("modalSummary");
  const modalTreated = document.getElementById("modalTreated");
  const modalSpread = document.getElementById("modalSpread");
  const modalRemaining = document.getElementById("modalRemaining");

  let appState = null;
  let isLiveRos = false;
  let activeTool = "crate";
  let hoveredPlantId = null;
  let listHighlightedPlantId = null;
  let hoveredObstacleId = null;
  let ripples = [];
  let velHistory = [];
  let lastHistorySample = 0;
  let toastTimer = null;
  let lastAnomalySignature = "";
  let demoEngine = null;
  let dismissedChallengeModal = false;

  const view = { scale: 50, offsetX: 40, offsetY: 30, worldW: 16.0, worldH: 10.8 };
  const keysHeld = new Set();
  const joyState = { active: false, linear: 0, angular: 0 };

  function showToast(msg) {
    toastEl.textContent = msg;
    toastEl.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { toastEl.hidden = true; }, 2200);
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
  // Built-in offline demo simulator (mirrors C++17 A*, living ecology, challenge)
  // ---------------------------------------------------------------------------
  class LocalDemoSim {
    constructor() {
      this.world = {
        width: 16.0,
        height: 10.8,
        aisle_width: 2.1,
        bed_width: 0.8,
        dock: { x: 0.92, y: 1.05 },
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

    buildPlants(allHealthy = false) {
      const plants = [];
      let id = 1;
      const spacing = (13.2 - 2.8) / 8;
      for (const bed of this.world.beds) {
        for (let s = 0; s < 2; s++) {
          const py = s === 0 ? bed.y_min + 0.18 : bed.y_max - 0.18;
          for (let j = 0; j < 8; j++) {
            const r = this.rand();
            let trueStatus = 1, health = 0.9 + 0.09 * this.rand(), moisture = 58 + 18 * this.rand(), temp = 23.1;
            if (!allHealthy) {
              if (r < 0.065) {
                trueStatus = 3; health = 0.42 + 0.14 * this.rand(); moisture = 50 + 12 * this.rand(); temp = 25.5;
              } else if (r < 0.18) {
                trueStatus = 2; health = 0.68 + 0.12 * this.rand(); moisture = 26 + 9 * this.rand(); temp = 24.6;
              }
            }
            plants.push({
              id: id++, row: bed.index, side: s, slot: j,
              x: Number((bed.x_min + (j + 0.5) * spacing).toFixed(3)),
              y: Number(py.toFixed(3)),
              true_status: trueStatus,
              status: allHealthy ? 1 : 0,
              health: Number(health.toFixed(3)),
              moisture: Number(moisture.toFixed(1)),
              temp: Number(temp.toFixed(1)),
              dryFactor: 0.78 + 0.48 * this.rand(),
              spreadTimer: 0,
              treating: false,
            });
          }
        }
      }
      return plants;
    }

    resetAll(withInitial = true) {
      this.rover = { x: 1.35, y: 1.05, yaw: 0, linear_vel: 0, angular_vel: 0, radius: 0.26 };
      this.plants = this.buildPlants(false);
      this.obstacles = withInitial
        ? [
            { id: this.nextObsId++, type: 0, x: 7.6, y: 1.19, radius: 0.28, vx: 0, vy: 0 },
            { id: this.nextObsId++, type: 1, x: 11.4, y: 3.95, radius: 0.25, vx: -0.42, vy: 0 },
          ]
        : [];
      this.traversed = [[1.35, 1.05]];
      this.controlMode = "AUTO";
      this.strategy = "SMART";
      this.missionState = "INSPECTING";
      this.battery = 100;
      this.tank = 100;
      this.treated = 0;
      this.spreadEvents = 0;
      this.heatwaveRem = 0;
      this.challengeActive = false;
      this.challengeFinished = false;
      this.challengeElapsed = 0;
      this.challengeRem = 90;
      this.challengeStage = 0;
      this.challengeGrade = "";
      this.targetPlantId = -1;
      this.treatingPlantId = -1;
      this.treatingTimer = 0;
      this.returningDock = false;
      this.recharging = false;
      this.replanCd = 0;
      this.manualCmd = { linear: 0, angular: 0, stamp: 0 };
      this.minClearance = 6.5;
      this.activeAisle = 1;
      this.progress = 0;
      this.buildSerpentine(false);
      this.scanRanges = this.computeScan();
    }

    startChallenge() {
      this.obstacles = [];
      this.plants = this.buildPlants(true);
      this.plants[4].true_status = 2; this.plants[4].status = 2; this.plants[4].moisture = 29; this.plants[4].health = 0.72;
      this.plants[20].true_status = 2; this.plants[20].status = 2; this.plants[20].moisture = 30; this.plants[20].health = 0.74;
      this.infectByIdx(12);
      this.rover = { x: 1.35, y: 1.05, yaw: 0, linear_vel: 0, angular_vel: 0, radius: 0.26 };
      this.traversed = [[1.35, 1.05]];
      this.battery = 100; this.tank = 100; this.treated = 0; this.spreadEvents = 0;
      this.heatwaveRem = 0; this.targetPlantId = -1; this.treatingPlantId = -1;
      this.returningDock = false; this.recharging = false;
      this.challengeActive = true; this.challengeFinished = false;
      this.challengeElapsed = 0; this.challengeRem = 90; this.challengeStage = 0; this.challengeGrade = "";
      this.controlMode = "AUTO";
      this.buildSerpentine(false);
    }

    collidesStatic(x, y, r) {
      if (x - r < 0 || x + r > 16 || y - r < 0 || y + r > 10.8) return true;
      for (const b of this.world.beds) {
        const cx = Math.max(b.x_min, Math.min(b.x_max, x));
        const cy = Math.max(b.y_min, Math.min(b.y_max, y));
        if ((x - cx) ** 2 + (y - cy) ** 2 < r * r) return true;
      }
      for (const o of this.obstacles) {
        if (o.type !== 0) continue;
        if (Math.hypot(x - o.x, y - o.y) < r + o.radius) return true;
      }
      return false;
    }

    planAStar(gx, gy) {
      const res = 0.25, cols = 64, rows = 44, infR = 0.34;
      const blocked = new Uint8Array(cols * rows);
      const cost = new Float32Array(cols * rows).fill(1.0);
      for (let r = 0; r < rows; r++) {
        for (let c = 0; c < cols; c++) {
          const wx = (c + 0.5) * res, wy = (r + 0.5) * res;
          const idx = r * cols + c;
          if (this.collidesStatic(wx, wy, infR)) { blocked[idx] = 1; continue; }
          for (const o of this.obstacles) {
            const d = Math.hypot(wx - o.x, wy - o.y);
            if (o.type === 2 && d < o.radius + 0.25) cost[idx] = Math.max(cost[idx], 1.85);
            if (o.type === 1 && d < o.radius + 0.65) cost[idx] = Math.max(cost[idx], 2.4);
          }
        }
      }
      const snap = (wx, wy) => {
        let sx = Math.max(0, Math.min(cols - 1, Math.floor(wx / res)));
        let sy = Math.max(0, Math.min(rows - 1, Math.floor(wy / res)));
        if (!blocked[sy * cols + sx]) return [sx, sy];
        for (let rad = 1; rad <= 6; rad++) {
          for (let dy = -rad; dy <= rad; dy++) {
            for (let dx = -rad; dx <= rad; dx++) {
              const nx = sx + dx, ny = sy + dy;
              if (nx >= 0 && nx < cols && ny >= 0 && ny < rows && !blocked[ny * cols + nx]) return [nx, ny];
            }
          }
        }
        return [sx, sy];
      };
      const [sc, sr] = snap(this.rover.x, this.rover.y);
      const [gc, gr] = snap(gx, gy);
      const sIdx = sr * cols + sc, gIdx = gr * cols + gc;
      if (blocked[sIdx] || blocked[gIdx]) return false;

      const gScore = new Float32Array(cols * rows).fill(1e9);
      const parent = new Int32Array(cols * rows).fill(-1);
      const closed = new Uint8Array(cols * rows);
      gScore[sIdx] = 0;
      const open = [[Math.hypot(gc - sc, gr - sr) * res, sIdx]];
      const dirs = [[1,0,1],[-1,0,1],[0,1,1],[0,-1,1],[1,1,1.414],[1,-1,1.414],[-1,1,1.414],[-1,-1,1.414]];
      let found = false;
      while (open.length) {
        let bi = 0;
        for (let i = 1; i < open.length; i++) if (open[i][0] < open[bi][0]) bi = i;
        const cur = open[bi][1];
        open[bi] = open[open.length - 1];
        open.pop();
        if (closed[cur]) continue;
        closed[cur] = 1;
        if (cur === gIdx) { found = true; break; }
        const cx = cur % cols, cy = Math.floor(cur / cols);
        for (let d = 0; d < 8; d++) {
          const nx = cx + dirs[d][0], ny = cy + dirs[d][1];
          if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) continue;
          const nIdx = ny * cols + nx;
          if (closed[nIdx] || blocked[nIdx]) continue;
          if (d >= 4 && (blocked[cy * cols + nx] || blocked[ny * cols + cx])) continue;
          const ng = gScore[cur] + res * dirs[d][2] * cost[nIdx];
          if (ng < gScore[nIdx]) {
            gScore[nIdx] = ng;
            parent[nIdx] = cur;
            open.push([ng + Math.hypot(gc - nx, gr - ny) * res, nIdx]);
          }
        }
      }
      if (!found) return false;
      const raw = [];
      for (let cur = gIdx; cur !== -1; cur = parent[cur]) {
        raw.push([(cur % cols + 0.5) * res, (Math.floor(cur / cols) + 0.5) * res]);
      }
      raw.reverse();
      raw[0] = [this.rover.x, this.rover.y];
      raw[raw.length - 1] = [gx, gy];

      // String pull
      const clearSeg = (a, b) => {
        const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
        const n = Math.max(2, Math.ceil(d / 0.12));
        for (let i = 0; i <= n; i++) {
          const t = i / n;
          if (this.collidesStatic(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, infR)) return false;
        }
        return true;
      };
      const keys = [raw[0]];
      let anc = 0;
      while (anc + 1 < raw.length) {
        let fur = anc + 1;
        for (let p = raw.length - 1; p > anc + 1; p--) {
          if (clearSeg(raw[anc], raw[p])) { fur = p; break; }
        }
        keys.push(raw[fur]);
        anc = fur;
      }
      const pts = [];
      for (let i = 0; i + 1 < keys.length; i++) {
        const [x0, y0] = keys[i], [x1, y1] = keys[i + 1];
        const d = Math.hypot(x1 - x0, y1 - y0);
        const n = Math.max(1, Math.ceil(d / 0.16));
        for (let k = pts.length ? 1 : 0; k <= n; k++) {
          const t = k / n;
          const px = x0 + (x1 - x0) * t, py = y0 + (y1 - y0) * t;
          pts.push({ x: px, y: py, aisle: this.nearestAisle(py) });
        }
      }
      this.path = pts;
      this.nearestIdx = 0;
      this.lastAvoidSign = 0;
      return true;
    }

    nearestAisle(y) {
      let best = 1, bd = 1e9;
      this.world.aisles.forEach((ay, i) => { if (Math.abs(ay - y) < bd) { bd = Math.abs(ay - y); best = i + 1; } });
      return best;
    }

    servicePoseForPlant(p) {
      const ay = this.world.aisles[this.nearestAisle(p.y) - 1];
      if (!this.collidesStatic(p.x, ay, 0.32)) return { x: p.x, y: ay };
      for (const dx of [-0.65, 0.65, -0.38, 0.38, -1.0, 1.0]) {
        const cx = Math.max(1.2, Math.min(14.8, p.x + dx));
        if (!this.collidesStatic(cx, ay, 0.32)) return { x: cx, y: ay };
      }
      return { x: p.x, y: ay };
    }

    buildSerpentine(fromCurrent = false) {
      const pts = [];
      const aisles = this.world.aisles;
      const xL = 2.65, xR = 13.35, step = 0.18;
      const addLine = (x0, y0, x1, y1, aisle) => {
        const d = Math.hypot(x1 - x0, y1 - y0);
        const n = Math.max(1, Math.ceil(d / step));
        for (let i = pts.length ? 1 : 0; i <= n; i++) {
          const t = i / n;
          pts.push({ x: x0 + (x1 - x0) * t, y: y0 + (y1 - y0) * t, aisle });
        }
      };
      const addArc = (cx, y0, y1, bulgeRight, aisle) => {
        const cy = 0.5 * (y0 + y1), rad = 0.5 * Math.abs(y1 - y0), n = 22;
        const a0 = y0 < y1 ? -Math.PI / 2 : Math.PI / 2;
        const dir = (y0 < y1) === bulgeRight ? 1 : -1;
        for (let i = 1; i <= n; i++) {
          const a = a0 + dir * Math.PI * (i / n);
          pts.push({ x: cx + rad * Math.cos(a), y: cy + rad * Math.sin(a), aisle });
        }
      };
      let right = true;
      if (fromCurrent && Math.hypot(this.rover.x - xL, this.rover.y - aisles[0]) > 0.6) {
        const hx = Math.abs(this.rover.x - xL) <= Math.abs(this.rover.x - xR) ? xL : xR;
        addLine(this.rover.x, this.rover.y, hx, this.rover.y, 1);
        addLine(hx, this.rover.y, hx, aisles[0], 1);
        right = hx === xL;
      }
      for (let i = 0; i < aisles.length; i++) {
        const xs = right ? xL : xR, xe = right ? xR : xL;
        addLine(xs, aisles[i], xe, aisles[i], i + 1);
        if (i + 1 < aisles.length) {
          addArc(xe, aisles[i], aisles[i + 1], right, i + 2);
          right = !right;
        }
      }
      this.path = pts;
      this.nearestIdx = 0;
      this.lastAvoidSign = 0;
    }

    infectByIdx(idx) {
      const p = this.plants[idx];
      if (!p || p.true_status === 3) return false;
      p.true_status = 3; p.status = 3;
      p.health = Math.min(p.health, 0.52);
      p.temp = Math.max(p.temp, 25.6);
      p.spreadTimer = 0;
      return true;
    }

    treatPlantById(pid) {
      const p = this.plants.find((x) => x.id === pid);
      if (!p) return false;
      const wasAb = p.true_status !== 1;
      p.true_status = 1; p.status = 1; p.treating = false;
      p.health = 0.96; p.moisture = 76; p.temp = 23.1; p.spreadTimer = 0;
      if (wasAb) this.treated++;
      return true;
    }

    castRay(ox, oy, dx, dy) {
      let best = 6.5;
      const hitSeg = (ax, ay, bx, by) => {
        const sx = bx - ax, sy = by - ay, denom = dx * sy - dy * sx;
        if (Math.abs(denom) < 1e-9) return;
        const t = ((ax - ox) * sy - (ay - oy) * sx) / denom;
        const u = ((ax - ox) * dy - (ay - oy) * dx) / denom;
        if (t >= 0 && u >= 0 && u <= 1 && t < best) best = t;
      };
      hitSeg(0, 0, 16, 0); hitSeg(16, 0, 16, 10.8); hitSeg(16, 10.8, 0, 10.8); hitSeg(0, 10.8, 0, 0);
      for (const b of this.world.beds) {
        let tmin = 0, tmax = best;
        if (Math.abs(dx) < 1e-9) { if (ox < b.x_min || ox > b.x_max) continue; }
        else { let t1 = (b.x_min - ox) / dx, t2 = (b.x_max - ox) / dx; if (t1 > t2) [t1, t2] = [t2, t1]; tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2); }
        if (Math.abs(dy) < 1e-9) { if (oy < b.y_min || oy > b.y_max) continue; }
        else { let t1 = (b.y_min - oy) / dy, t2 = (b.y_max - oy) / dy; if (t1 > t2) [t1, t2] = [t2, t1]; tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2); }
        if (tmax >= tmin && tmin >= 0 && tmin < best) best = tmin;
      }
      for (const o of this.obstacles) {
        if (o.type === 2) continue;
        const fx = ox - o.x, fy = oy - o.y;
        const b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - o.radius * o.radius;
        const disc = b * b - 4 * c;
        if (disc >= 0) { const t = (-b - Math.sqrt(disc)) * 0.5; if (t >= 0 && t < best) best = t; }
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
      // Dynamic workers
      for (let i = 0; i < this.obstacles.length; i++) {
        const o = this.obstacles[i];
        if (o.type !== 1) continue;
        const nx = o.x + o.vx * dt;
        let rev = nx < 1.9 || nx > 14.1;
        const rdx = this.rover.x - nx, rdy = this.rover.y - o.y;
        if (Math.hypot(rdx, rdy) < o.radius + 0.56 && rdx * o.vx > 0) rev = true;
        for (let j = 0; j < this.obstacles.length; j++) {
          if (i === j || this.obstacles[j].type === 2) continue;
          if (Math.hypot(nx - this.obstacles[j].x, o.y - this.obstacles[j].y) < o.radius + this.obstacles[j].radius + 0.16) rev = true;
        }
        if (rev) o.vx = -o.vx; else o.x = nx;
      }

      // Ecology & challenge progression
      if (!this.challengeFinished) {
        const heat = this.heatwaveRem > 0;
        if (heat) this.heatwaveRem = Math.max(0, this.heatwaveRem - dt);
        const evap = heat ? 2.05 : (this.challengeActive ? 0.34 : 0.24);
        const spreadT = heat ? 10.0 : (this.challengeActive ? 11.5 : 14.5);
        const newlyInf = [];
        for (let i = 0; i < this.plants.length; i++) {
          const p = this.plants[i];
          if (p.treating) continue;
          p.moisture = Math.max(12, p.moisture - evap * p.dryFactor * dt);
          const tt = heat ? 28.4 : (p.true_status === 3 ? 25.8 : 23.2);
          p.temp += (tt - p.temp) * Math.min(1, dt * 0.4);
          if (p.true_status === 1 && p.moisture < 35) {
            p.true_status = 2; p.status = 2;
          } else if (p.true_status === 2) {
            p.health = Math.max(0.32, p.health - 0.0055 * dt);
          } else if (p.true_status === 3) {
            p.health = Math.max(0.18, p.health - 0.0085 * dt);
            if (p.status === 3) p.spreadTimer += dt;
            if (p.spreadTimer >= spreadT) {
              p.spreadTimer = 0;
              const cands = [];
              if (p.slot > 0 && this.plants[i - 1].true_status !== 3) cands.push(i - 1);
              if (p.slot < 7 && this.plants[i + 1].true_status !== 3) cands.push(i + 1);
              if (cands.length) newlyInf.push(cands[Math.floor(this.rand() * cands.length)]);
            }
          }
        }
        for (const idx of newlyInf) if (this.infectByIdx(idx)) this.spreadEvents++;

        if (this.challengeActive) {
          this.challengeElapsed += dt;
          this.challengeRem = Math.max(0, 90 - this.challengeElapsed);
          if (this.challengeStage === 0 && this.challengeElapsed >= 10) {
            this.challengeStage = 1;
            this.obstacles.push({ id: this.nextObsId++, type: 1, x: 12.2, y: 3.95, radius: 0.25, vx: -0.42, vy: 0 });
          } else if (this.challengeStage === 1 && this.challengeElapsed >= 22) {
            this.challengeStage = 2; this.triggerOutbreak(2);
          } else if (this.challengeStage === 2 && this.challengeElapsed >= 40) {
            this.challengeStage = 3; this.heatwaveRem = 15;
          } else if (this.challengeStage === 3 && this.challengeElapsed >= 58) {
            this.challengeStage = 4;
            this.obstacles.push({ id: this.nextObsId++, type: 1, x: 3.5, y: 6.85, radius: 0.25, vx: 0.42, vy: 0 });
            const cx = Math.abs(this.rover.x - 8) > 1.5 ? 8 : 5.2;
            this.obstacles.push({ id: this.nextObsId++, type: 0, x: cx, y: 1.17, radius: 0.28, vx: 0, vy: 0 });
          } else if (this.challengeStage === 4 && this.challengeElapsed >= 72) {
            this.challengeStage = 5; this.triggerOutbreak(1);
          }
          if (this.challengeRem <= 0) {
            this.challengeActive = false; this.challengeFinished = true;
            const h = this.healthPct();
            this.challengeGrade = h >= 88 && this.spreadEvents <= 2 ? "S" : h >= 78 ? "A" : h >= 65 ? "B" : "C";
          }
        }
      }

      // Battery & dock recharge
      const atDock = Math.hypot(this.rover.x - this.world.dock.x, this.rover.y - this.world.dock.y) <= 0.62;
      if (atDock && (this.recharging || (this.controlMode === "MANUAL" && Math.abs(this.rover.linear_vel) < 0.08))) {
        this.battery = Math.min(100, this.battery + 28 * dt);
        this.tank = Math.min(100, this.tank + 36 * dt);
      } else if (this.controlMode !== "PAUSED" && !this.challengeFinished) {
        const sp = Math.abs(this.rover.linear_vel) + 0.25 * Math.abs(this.rover.angular_vel);
        this.battery = Math.max(0, this.battery - (0.20 + 1.05 * sp) * dt);
      }

      this.scanRanges = this.computeScan();
      const inc = (2 * Math.PI) / (this.scanRanges.length - 1);
      let cmdV = 0, cmdW = 0;

      if (this.challengeFinished) {
        this.missionState = "COMPLETED";
      } else if (this.controlMode === "PAUSED") {
        this.missionState = "PAUSED";
      } else if (this.controlMode === "MANUAL") {
        this.missionState = atDock && (this.battery < 99.5 || this.tank < 99.5) ? "RECHARGING" : "MANUAL";
        if (performance.now() - this.manualCmd.stamp < 500 && this.battery > 0.5) {
          cmdV = this.manualCmd.linear; cmdW = this.manualCmd.angular;
        }
      } else if (this.recharging) {
        this.missionState = "RECHARGING";
        if (this.battery >= 99 && this.tank >= 99) {
          this.recharging = false; this.returningDock = false; this.targetPlantId = -1;
          this.buildSerpentine(true);
        }
      } else if (this.treatingPlantId > 0) {
        this.missionState = "TREATING";
        this.treatingTimer += dt;
        if (this.treatingTimer >= 1.15) {
          this.tank = Math.max(0, this.tank - 12);
          this.treatPlantById(this.treatingPlantId);
          this.treatingPlantId = -1; this.treatingTimer = 0; this.targetPlantId = -1;
        }
      } else {
        if (!this.returningDock && (this.battery < 20 || this.tank < 12)) {
          this.returningDock = true; this.targetPlantId = -1;
          this.planAStar(this.world.dock.x, this.world.dock.y);
        }
        if (this.returningDock && atDock) {
          this.returningDock = false; this.recharging = true; this.missionState = "RECHARGING";
        } else {
          if (!this.returningDock && this.tank >= 12) {
            const nearby = this.findNearbyAbnormal(1.72);
            const hasDis = this.plants.some((p) => p.status === 3);
            if (nearby && (this.strategy !== "DISEASE_FIRST" || nearby.status === 3 || !hasDis)) {
              this.treatingPlantId = nearby.id;
              this.targetPlantId = nearby.id;
              nearby.treating = true;
              this.treatingTimer = 0;
              this.missionState = "TREATING";
            }
          }
          if (this.treatingPlantId <= 0) {
            this.replanCd -= dt;
            if (!this.returningDock && this.strategy !== "SERPENTINE" && this.replanCd <= 0) {
              this.replanCd = 0.8;
              const best = this.pickTriagePlant();
              if (best && best.id !== this.targetPlantId) {
                const sp = this.servicePoseForPlant(best);
                if (this.planAStar(sp.x, sp.y)) this.targetPlantId = best.id;
              } else if (!best && this.targetPlantId > 0) {
                this.targetPlantId = -1; this.buildSerpentine(true);
              }
            }

            // Pure Pursuit + Laser corridor avoidance
            const endSearch = Math.min(this.path.length, this.nearestIdx + 36);
            let bestD = Math.hypot(this.path[this.nearestIdx].x - this.rover.x, this.path[this.nearestIdx].y - this.rover.y);
            for (let i = this.nearestIdx + 1; i < endSearch; i++) {
              const d = Math.hypot(this.path[i].x - this.rover.x, this.path[i].y - this.rover.y);
              if (d < bestD) { bestD = d; this.nearestIdx = i; }
            }
            this.activeAisle = this.path[this.nearestIdx].aisle;
            const goal = this.path[this.path.length - 1];
            const dGoal = Math.hypot(goal.x - this.rover.x, goal.y - this.rover.y);
            if (this.nearestIdx + 6 >= this.path.length && dGoal <= 0.25) {
              if (this.returningDock) { this.returningDock = false; this.recharging = true; }
              else { this.targetPlantId = -1; this.buildSerpentine(true); }
            } else {
              const ld = Math.min(1.15, Math.max(0.58, 0.58 + 0.65 * Math.abs(this.rover.linear_vel)));
              let tidx = this.nearestIdx;
              for (let i = this.nearestIdx; i < this.path.length; i++) {
                tidx = i;
                if (Math.hypot(this.path[i].x - this.rover.x, this.path[i].y - this.rover.y) >= ld) break;
              }
              const dx = this.path[tidx].x - this.rover.x, dy = this.path[tidx].y - this.rover.y;
              const alpha = this.normalizeAngle(Math.atan2(dy, dx) - this.rover.yaw);
              const curv = (2 * Math.sin(alpha)) / Math.max(0.25, Math.hypot(dx, dy));
              if (Math.abs(alpha) > 1.15) { cmdV = 0.08; cmdW = Math.max(-1.65, Math.min(1.65, 1.6 * alpha)); }
              else {
                cmdV = Math.max(0.24, Math.min(0.78, 0.78 / (1 + 0.65 * Math.abs(curv))));
                if (dGoal < 1.1) cmdV = Math.min(cmdV, Math.max(0.24, 0.72 * dGoal));
                cmdW = Math.max(-1.65, Math.min(1.65, cmdV * curv));
              }

              // Corridor avoidance
              const pts = [], infR = 0.32;
              let minCone = 6.5, minFwd = 6.5;
              for (let i = 0; i < this.scanRanges.length; i++) {
                const d = this.scanRanges[i], a = this.normalizeAngle(-Math.PI + i * inc);
                if (Math.abs(a) > 2.25) continue;
                const px = 0.12 + d * Math.cos(a), py = d * Math.sin(a);
                pts.push({ px, py });
                if (Math.abs(a) <= 0.62) minCone = Math.min(minCone, d);
                if (px > 0 && Math.abs(py) < infR) minFwd = Math.min(minFwd, Math.max(0, px - Math.sqrt(Math.max(0, infR * infR - py * py))));
              }
              this.minClearance = minCone;
              const nomState = this.returningDock ? "RETURNING" : (this.targetPlantId > 0 ? "TRIAGING" : "INSPECTING");
              if (minFwd > 1.55 && minCone > 0.68) {
                this.lastAvoidSign *= 0.9;
                this.missionState = nomState;
              } else {
                const desired = Math.max(-1.2, Math.min(1.2, alpha));
                let bestScore = -1e9, bestA = 0, bestClear = 0, bestSide = 0;
                for (let th = -1.28; th <= 1.28; th += 0.05) {
                  const ct = Math.cos(th), st = Math.sin(th);
                  let cdist = 2.8, side = 1.5;
                  for (const p of pts) {
                    const along = p.px * ct + p.py * st, across = -p.px * st + p.py * ct;
                    if (along < 0.02) continue;
                    if (Math.abs(across) < infR) cdist = Math.min(cdist, Math.max(0, along - Math.sqrt(Math.max(0, infR * infR - across * across))));
                    else if (along < 1.5) side = Math.min(side, Math.abs(across) - infR);
                  }
                  const fwdProg = cdist * Math.cos(this.normalizeAngle(th - desired));
                  if (cdist < 0.24 || fwdProg < 0.34) continue;
                  const bonus = Math.abs(this.lastAvoidSign) > 0.2 && th * this.lastAvoidSign > 0 ? 0.26 : 0;
                  const sc = 1.65 * Math.min(cdist, 2.4) + 0.45 * Math.min(side, 0.7) - 0.95 * Math.abs(this.normalizeAngle(th - desired)) + bonus - 0.10 * Math.abs(th);
                  if (sc > bestScore) { bestScore = sc; bestA = th; bestClear = cdist; bestSide = side; }
                }
                if (bestScore < -1e8 || bestClear < 0.28) { this.missionState = "BLOCKED"; cmdV = 0; cmdW = 0; }
                else {
                  this.missionState = "AVOIDING";
                  if (Math.abs(bestA) > 0.1) this.lastAvoidSign = bestA > 0 ? 1 : -1;
                  const cf = Math.max(0.35, Math.min(1, (bestClear - 0.24) / 0.85));
                  const sf = Math.max(0.65, Math.min(1, 0.55 + bestSide));
                  cmdV = Math.max(0.12, Math.min(0.52, Math.min(cmdV, 0.52) * cf * sf / (1 + 0.95 * Math.abs(bestA))));
                  cmdW = Math.max(-1.8, Math.min(1.8, 2.15 * bestA));
                }
              }
            }
          }
        }
      }

      // Puddle traction cap
      const onPuddle = this.obstacles.some((o) => o.type === 2 && Math.hypot(this.rover.x - o.x, this.rover.y - o.y) <= o.radius + 0.1);
      if (onPuddle) cmdV *= 0.5;
      this.onPuddle = onPuddle;

      this.rover.linear_vel += Math.max(-1.4 * dt, Math.min(1.4 * dt, cmdV - this.rover.linear_vel));
      this.rover.angular_vel += Math.max(-3.6 * dt, Math.min(3.6 * dt, cmdW - this.rover.angular_vel));
      this.rover.x += this.rover.linear_vel * Math.cos(this.rover.yaw) * dt;
      this.rover.y += this.rover.linear_vel * Math.sin(this.rover.yaw) * dt;
      this.rover.yaw = this.normalizeAngle(this.rover.yaw + this.rover.angular_vel * dt);

      // Clamp collisions
      const r = this.rover.radius;
      this.rover.x = Math.max(r + 0.01, Math.min(16 - r - 0.01, this.rover.x));
      this.rover.y = Math.max(r + 0.01, Math.min(10.8 - r - 0.01, this.rover.y));
      for (const b of this.world.beds) {
        const cx = Math.max(b.x_min, Math.min(b.x_max, this.rover.x));
        const cy = Math.max(b.y_min, Math.min(b.y_max, this.rover.y));
        const dx = this.rover.x - cx, dy = this.rover.y - cy, d = Math.hypot(dx, dy);
        if (d < r && d > 1e-6) { this.rover.x += (dx / d) * (r + 0.005 - d); this.rover.y += (dy / d) * (r + 0.005 - d); }
      }
      for (const o of this.obstacles) {
        if (o.type === 2) continue;
        const dx = this.rover.x - o.x, dy = this.rover.y - o.y, d = Math.hypot(dx, dy);
        if (d < r + o.radius && d > 1e-6) { this.rover.x += (dx / d) * (r + o.radius + 0.005 - d); this.rover.y += (dy / d) * (r + o.radius + 0.005 - d); }
      }

      const last = this.traversed[this.traversed.length - 1];
      if (!last || Math.hypot(this.rover.x - last[0], this.rover.y - last[1]) >= 0.12) {
        this.traversed.push([Number(this.rover.x.toFixed(3)), Number(this.rover.y.toFixed(3))]);
        if (this.traversed.length > 900) this.traversed.shift();
      }
      for (const p of this.plants) {
        if (p.status === 0 && Math.hypot(p.x - this.rover.x, p.y - this.rover.y) <= 1.75) p.status = p.true_status;
      }
    }

    findNearbyAbnormal(range) {
      let best = null, bd = range;
      for (const p of this.plants) {
        if (p.status !== 2 && p.status !== 3) continue;
        const d = Math.hypot(p.x - this.rover.x, p.y - this.rover.y);
        if (d <= bd) { bd = d; best = p; }
      }
      return best;
    }

    pickTriagePlant() {
      const hasDis = this.plants.some((p) => p.status === 3);
      let best = null, bs = -1e9;
      for (const p of this.plants) {
        if (p.status !== 2 && p.status !== 3) continue;
        if (this.strategy === "DISEASE_FIRST" && hasDis && p.status !== 3) continue;
        const dist = Math.hypot(p.x - this.rover.x, p.y - this.rover.y);
        const sc = (p.status === 3 ? 38 : 14) + (1 - p.health) * 18 - dist * 1.4;
        if (sc > bs) { bs = sc; best = p; }
      }
      return best;
    }

    triggerOutbreak(n) {
      const pool = this.plants.map((p, i) => [p, i]).filter(([p]) => p.true_status !== 3);
      let count = 0, lastRow = 0;
      for (let k = 0; k < 20 && count < n && pool.length; k++) {
        const pick = Math.floor(this.rand() * pool.length);
        const [p, idx] = pool.splice(pick, 1)[0];
        if (count > 0 && p.row === lastRow && pool.length > 4) continue;
        if (this.infectByIdx(idx)) { lastRow = p.row; count++; }
      }
      return count;
    }

    healthPct() {
      const s = this.plants.reduce((acc, p) => acc + p.health, 0);
      return Number(((s / this.plants.length) * 100).toFixed(1));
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
          strategy: this.strategy,
          mission_state: this.missionState,
          progress_ratio: this.progress,
          battery_pct: Number(this.battery.toFixed(1)),
          tank_pct: Number(this.tank.toFixed(1)),
          greenhouse_health_pct: this.healthPct(),
          total_plants: this.plants.length,
          scanned_plants: scanned,
          dry_plants: dry,
          diseased_plants: diseased,
          treated_plants: this.treated,
          spread_events: this.spreadEvents,
          min_obstacle_distance: Number(this.minClearance.toFixed(2)),
          active_aisle: this.activeAisle,
          target_plant_id: this.targetPlantId,
          on_puddle: Boolean(this.onPuddle),
          heatwave_active: this.heatwaveRem > 0,
          heatwave_remaining_sec: Number(this.heatwaveRem.toFixed(1)),
          challenge_active: this.challengeActive,
          challenge_finished: this.challengeFinished,
          challenge_remaining_sec: Number(this.challengeRem.toFixed(1)),
          challenge_grade: this.challengeGrade,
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
  // Transport (ROS 2 live bridge + offline LocalDemoSim fallback)
  // ---------------------------------------------------------------------------
  async function postApi(path, body) {
    if (!isLiveRos && demoEngine) return handleDemoAction(path, body);
    const resp = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    return resp.json();
  }

  function handleDemoAction(path, body) {
    if (path === "/api/mode") {
      if (body.strategy) {
        demoEngine.strategy = String(body.strategy).toUpperCase();
        demoEngine.targetPlantId = -1;
        if (demoEngine.strategy === "SERPENTINE") demoEngine.buildSerpentine(true);
      }
      if (body.mode) {
        const m = String(body.mode).toUpperCase();
        if (m === "RESET") { demoEngine.seed += 13; demoEngine.resetAll(true); velHistory = []; dismissedChallengeModal = false; }
        else { demoEngine.controlMode = m; }
      }
      return { ok: true };
    }
    if (path === "/api/obstacle") {
      if (body.action === "clear") { demoEngine.obstacles = []; return { ok: true, message: "已清空所有通道元素" }; }
      if (body.action === "remove") {
        let idx = -1, best = 1.05;
        demoEngine.obstacles.forEach((o, i) => {
          const d = Math.hypot(o.x - body.x, o.y - body.y);
          if (d < best) { best = d; idx = i; }
        });
        if (idx >= 0) { demoEngine.obstacles.splice(idx, 1); return { ok: true, message: "已移除" }; }
        return { ok: false, message: "未找到目标" };
      }
      const t = body.obstacle_type === "worker" ? 1 : body.obstacle_type === "puddle" ? 2 : 0;
      const rad = t === 2 ? 0.62 : t === 1 ? 0.25 : 0.28;
      if (t !== 2 && Math.hypot(body.x - demoEngine.rover.x, body.y - demoEngine.rover.y) < 0.65) {
        return { ok: false, message: "离巡检车太近" };
      }
      let wy = Math.max(0.35, Math.min(10.45, body.y));
      let vx = 0;
      if (t === 1) {
        wy = demoEngine.world.aisles[demoEngine.nearestAisle(wy) - 1];
        vx = body.x > 8 ? -0.42 : 0.42;
      }
      demoEngine.obstacles.push({
        id: demoEngine.nextObsId++, type: t,
        x: Math.max(1.8, Math.min(14.2, body.x)), y: wy, radius: rad, vx, vy: 0,
      });
      return { ok: true, message: t === 1 ? "已投放巡逻工人" : t === 2 ? "已放置湿滑积水" : "已放置果筐" };
    }
    if (path === "/api/event") {
      const ev = String(body.event_type || "").toUpperCase();
      if (ev === "INFECT_PLANT") {
        let best = -1, bd = 1.8;
        demoEngine.plants.forEach((p, i) => {
          const d = Math.hypot(p.x - body.x, p.y - body.y);
          if (d < bd) { bd = d; best = i; }
        });
        if (best >= 0) { demoEngine.infectByIdx(best); return { ok: true, message: `已对 #P${demoEngine.plants[best].id} 种下病害` }; }
        return { ok: false, message: "请点击植株附近" };
      }
      if (ev === "HEATWAVE") { demoEngine.heatwaveRem = 15; return { ok: true, message: "正午热浪来袭（15s）" }; }
      if (ev === "OUTBREAK") { const n = demoEngine.triggerOutbreak(2); return { ok: n > 0, message: `已引发 ${n} 处突发虫害` }; }
      if (ev === "RECALL_DOCK") {
        demoEngine.controlMode = "AUTO"; demoEngine.returningDock = true; demoEngine.targetPlantId = -1;
        demoEngine.planAStar(demoEngine.world.dock.x, demoEngine.world.dock.y);
        return { ok: true, message: "正在用 A* 返回补给桩" };
      }
      if (ev === "MANUAL_TREAT") {
        if (demoEngine.tank < 10) return { ok: false, message: "水药箱已空，请先开回入口补给桩" };
        const p = demoEngine.findNearbyAbnormal(2.05);
        if (!p) return { ok: false, message: "附近 2 米内没有待救治植株" };
        demoEngine.tank = Math.max(0, demoEngine.tank - 12);
        demoEngine.treatPlantById(p.id);
        ripples.push({ x: p.x, y: p.y, t0: performance.now(), color: "63, 122, 133" });
        return { ok: true, message: `已手动救活 #P${p.id}` };
      }
      if (ev === "START_CHALLENGE") {
        velHistory = []; dismissedChallengeModal = false; demoEngine.startChallenge();
        return { ok: true, message: "90 秒温室保卫挑战开始" };
      }
      if (ev === "STOP_CHALLENGE") {
        demoEngine.challengeActive = false; demoEngine.challengeFinished = false;
        return { ok: true, message: "已回到自由沙盒" };
      }
    }
    if (path === "/api/cmd_vel") {
      demoEngine.manualCmd = { linear: body.linear || 0, angular: body.angular || 0, stamp: performance.now() };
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
    if (window.location.protocol === "file:") { startDemoMode(); return; }
    let gotFirstFrame = false;
    const fallbackTimer = setTimeout(() => { if (!gotFirstFrame) startDemoMode(); }, 1500);
    const applyLiveFrame = (data) => {
      gotFirstFrame = true;
      clearTimeout(fallbackTimer);
      if (!isLiveRos) {
        isLiveRos = true;
        connectionPill.classList.remove("demo");
        connectionPill.classList.add("live");
        connectionLabel.textContent = "ROS 2 Jazzy · 实时";
      }
      appState = data;
      syncUI(appState);
    };

    fetch("/api/state", { cache: "no-store" })
      .then((r) => (r.ok ? r.json() : null))
      .then((data) => { if (data && data.world) applyLiveFrame(data); })
      .catch(() => {});

    if (new URLSearchParams(window.location.search).has("snapshot")) return;

    try {
      const es = new EventSource("/api/stream");
      es.onmessage = (ev) => { try { applyLiveFrame(JSON.parse(ev.data)); } catch (_) {} };
      es.onerror = () => { if (!gotFirstFrame) { es.close(); clearTimeout(fallbackTimer); startDemoMode(); } };
    } catch (_) {
      clearTimeout(fallbackTimer);
      startDemoMode();
    }
  }

  // ---------------------------------------------------------------------------
  // UI sync
  // ---------------------------------------------------------------------------
  function setMeter(fillEl, valEl, pct) {
    const clamped = Math.max(0, Math.min(100, Math.round(pct)));
    fillEl.style.width = `${clamped}%`;
    valEl.textContent = `${clamped}%`;
    fillEl.classList.toggle("low", clamped <= 28 && clamped > 14);
    fillEl.classList.toggle("critical", clamped <= 14);
  }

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

    if (tel.heatwave_active) {
      heatwavePill.textContent = `热浪 · ${Math.ceil(tel.heatwave_remaining_sec)}s`;
      heatwavePill.hidden = false;
    } else {
      heatwavePill.hidden = true;
    }

    if (tel.challenge_active) {
      const sec = Math.ceil(tel.challenge_remaining_sec);
      const mm = String(Math.floor(sec / 60)).padStart(2, "0");
      const ss = String(sec % 60).padStart(2, "0");
      btnChallenge.classList.add("active");
      challengeLabel.textContent = `保卫中 ${mm}:${ss} · 退出`;
    } else {
      btnChallenge.classList.remove("active");
      challengeLabel.textContent = "90s 保卫挑战";
    }

    if (tel.challenge_finished && !dismissedChallengeModal) {
      const grade = tel.challenge_grade || "A";
      modalGrade.textContent = grade;
      modalHealth.textContent = `${Math.round(tel.greenhouse_health_pct)}% 综合保活率`;
      modalSummary.textContent =
        grade === "S" ? "调度和抢救节奏非常稳，几乎零蔓延" :
        grade === "A" ? "成功扛住了热浪与突发虫害" :
        grade === "B" ? "保住了大部分植株，可尝试切优先治病或手动救场" :
        "病害扩散较快，建议前期先压住传染源";
      modalTreated.textContent = String(tel.treated_plants || 0);
      modalSpread.textContent = String(tel.spread_events || 0);
      modalRemaining.textContent = String((tel.dry_plants || 0) + (tel.diseased_plants || 0));
      challengeModal.hidden = false;
    } else {
      challengeModal.hidden = true;
    }

    const hp = Math.round(tel.greenhouse_health_pct || 0);
    healthPercent.textContent = `${hp}%`;
    healthPercent.style.color = hp >= 82 ? "var(--sage)" : hp >= 68 ? "var(--amber)" : "var(--terracotta)";

    setMeter(batteryFill, batteryVal, tel.battery_pct ?? 100);
    setMeter(tankFill, tankVal, tel.tank_pct ?? 100);

    kpiTreated.textContent = `${tel.treated_plants || 0} 株`;
    kpiSpeed.textContent = `${rv.linear_vel.toFixed(2)} m/s`;
    kpiClearance.textContent = `${Number(tel.min_obstacle_distance).toFixed(2)} m`;

    document.querySelectorAll(".seg-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.mode === tel.control_mode);
    });
    document.querySelectorAll(".strat-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.strategy === (tel.strategy || "SMART"));
    });
    teleopPad.hidden = tel.control_mode !== "MANUAL";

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

    const abnormalPlants = (state.plants || []).filter((p) => p.status === 2 || p.status === 3);
    abnormalPlants.sort((a, b) => b.status - a.status || a.health - b.health);
    const sig = abnormalPlants.map((p) => `${p.id}:${p.status}:${Math.round(p.health * 20)}`).join(",");
    if (sig !== lastAnomalySignature) {
      lastAnomalySignature = sig;
      anomalyPill.textContent = `${abnormalPlants.length} 株`;
      if (abnormalPlants.length === 0) {
        anomalyList.innerHTML =
          '<div class="empty-state">全棚状态稳定。点地图种下病害或触发热浪，看小车如何用 A* 赶去抢救。</div>';
      } else {
        anomalyList.innerHTML = abnormalPlants
          .map((p) => {
            const cls = p.status === 3 ? "diseased" : "dry";
            const label = p.status === 3 ? "病害" : "缺水";
            return `
              <div class="anomaly-item" data-plant-id="${p.id}">
                <div class="anomaly-main">
                  <span class="anomaly-id">#P${String(p.id).padStart(2, "0")} · 第 ${p.row} 垄</span>
                  <span class="anomaly-metrics">含水 ${p.moisture.toFixed(0)}% · ${p.temp.toFixed(1)}°C · 健康 ${Math.round(p.health * 100)}%</span>
                </div>
                <span class="status-tag ${cls}">${label}</span>
              </div>
            `;
          })
          .join("");
        anomalyList.querySelectorAll(".anomaly-item").forEach((el) => {
          const pid = Number(el.dataset.plantId);
          el.addEventListener("mouseenter", () => { listHighlightedPlantId = pid; el.classList.add("highlighted"); });
          el.addEventListener("mouseleave", () => { if (listHighlightedPlantId === pid) listHighlightedPlantId = null; el.classList.remove("highlighted"); });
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
    if (el.width !== w || el.height !== h) { el.width = w; el.height = h; }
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
    if (!appState) { requestAnimationFrame(drawScene); return; }

    const world = appState.world;
    const tel = appState.telemetry;
    view.worldW = world.width;
    view.worldH = world.height;

    const padL = 44, padR = 24, padT = 20, padB = 72;
    const availW = Math.max(120, width - padL - padR);
    const availH = Math.max(120, height - padT - padB);
    view.scale = Math.min(availW / world.width, availH / world.height);
    view.offsetX = padL + (availW - world.width * view.scale) * 0.5;
    view.offsetY = padT + (availH - world.height * view.scale) * 0.36;

    const tl = worldToScreen(0, world.height);
    const mapW = world.width * view.scale;
    const mapH = world.height * view.scale;

    // Greenhouse floor
    ctx.save();
    ctx.shadowColor = "rgba(25, 30, 26, 0.05)";
    ctx.shadowBlur = 18;
    ctx.shadowOffsetY = 4;
    ctx.fillStyle = tel.heatwave_active ? "#fdf9f0" : "#fcfbf7";
    drawRoundedRect(ctx, tl.x, tl.y, mapW, mapH, 6);
    ctx.fill();
    ctx.restore();

    ctx.save();
    ctx.beginPath();
    ctx.rect(tl.x, tl.y, mapW, mapH);
    ctx.clip();

    // Subtle heatwave warm border vignette
    if (tel.heatwave_active) {
      const grad = ctx.createRadialGradient(
        tl.x + mapW * 0.5, tl.y + mapH * 0.5, mapH * 0.3,
        tl.x + mapW * 0.5, tl.y + mapH * 0.5, mapW * 0.65
      );
      grad.addColorStop(0, "rgba(194, 128, 36, 0)");
      grad.addColorStop(1, "rgba(194, 128, 36, 0.11)");
      ctx.fillStyle = grad;
      ctx.fillRect(tl.x, tl.y, mapW, mapH);
    }

    // Architectural grid
    ctx.strokeStyle = "#f1efe7";
    ctx.lineWidth = 1;
    for (let x = 0.5; x < world.width; x += 1.0) {
      const p = worldToScreen(x, 0);
      ctx.beginPath(); ctx.moveTo(p.x, tl.y); ctx.lineTo(p.x, tl.y + mapH); ctx.stroke();
    }
    for (let y = 0.5; y < world.height; y += 1.0) {
      const p = worldToScreen(0, y);
      ctx.beginPath(); ctx.moveTo(tl.x, p.y); ctx.lineTo(tl.x + mapW, p.y); ctx.stroke();
    }
    ctx.strokeStyle = "#e7e4da";
    for (let x = 1; x < world.width; x += 1) {
      const p = worldToScreen(x, 0);
      ctx.beginPath(); ctx.moveTo(p.x, tl.y); ctx.lineTo(p.x, tl.y + mapH); ctx.stroke();
    }
    for (let y = 1; y < world.height; y += 1) {
      const p = worldToScreen(0, y);
      ctx.beginPath(); ctx.moveTo(tl.x, p.y); ctx.lineTo(tl.x + mapW, p.y); ctx.stroke();
    }

    // Charging & refill dock at aisle 1 entry
    drawDock(world.dock || { x: 0.92, y: 1.05 }, tel.mission_state === "RECHARGING", nowMs);

    // Puddles on floor (drawn beneath paths and rover)
    drawPuddles(appState.obstacles || []);

    // Aisle watermark labels
    ctx.font = '500 10px "JetBrains Mono", monospace';
    ctx.fillStyle = "#b0b6ae";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    (world.aisles || []).forEach((ay, idx) => {
      if (idx === 0) return; // A1 has dock pad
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

    // Planned path (A* shortcut highlighted softly in terracotta/amber when triaging/returning)
    const planned = appState.planned_path || [];
    if (planned.length > 1) {
      ctx.save();
      if (tel.mission_state === "TRIAGING") {
        ctx.strokeStyle = "rgba(183, 74, 62, 0.55)";
        ctx.lineWidth = 1.8;
      } else if (tel.mission_state === "RETURNING") {
        ctx.strokeStyle = "rgba(194, 128, 36, 0.58)";
        ctx.lineWidth = 1.8;
      } else {
        ctx.strokeStyle = "rgba(104, 116, 108, 0.42)";
        ctx.lineWidth = 1.4;
      }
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

    // Traversed path
    const trail = appState.traversed_path || [];
    if (trail.length > 1) {
      ctx.save();
      ctx.strokeStyle = "rgba(60, 110, 78, 0.78)";
      ctx.lineWidth = 2.2;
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

    drawLidar(appState.rover, appState.scan);
    drawPlants(appState.plants || [], tel.target_plant_id, nowMs);
    drawSolidObstacles(appState.obstacles || []);

    // Interactive ripples
    ripples = ripples.filter((rp) => nowMs - rp.t0 < 520);
    for (const rp of ripples) {
      const k = (nowMs - rp.t0) / 520;
      const s = worldToScreen(rp.x, rp.y);
      ctx.beginPath();
      ctx.arc(s.x, s.y, (0.24 + 0.65 * k) * view.scale, 0, Math.PI * 2);
      ctx.strokeStyle = `rgba(${rp.color || "180, 98, 71"}, ${(1 - k) * 0.7})`;
      ctx.lineWidth = 1.8;
      ctx.stroke();
    }

    // Active spray mist from rover to target plant
    if (tel.mission_state === "TREATING" && tel.target_plant_id > 0) {
      const tp = (appState.plants || []).find((p) => p.id === tel.target_plant_id);
      if (tp) drawSprayEffect(appState.rover, tp, nowMs);
    }

    drawRover(appState.rover, tel.mission_state, tel.on_puddle, nowMs);

    ctx.restore();

    // Outer frame & meter ticks
    ctx.strokeStyle = tel.heatwave_active ? "#d19b47" : "#b8b4a4";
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

  function drawDock(dock, recharging, nowMs) {
    const s = worldToScreen(dock.x, dock.y);
    const sz = 0.96 * view.scale;

    ctx.save();
    ctx.fillStyle = recharging ? "rgba(60, 110, 78, 0.14)" : "rgba(60, 110, 78, 0.06)";
    ctx.strokeStyle = recharging ? "#3c6e4e" : "rgba(60, 110, 78, 0.42)";
    ctx.lineWidth = recharging ? 1.8 : 1.2;
    ctx.setLineDash([4, 3]);
    drawRoundedRect(ctx, s.x - sz * 0.5, s.y - sz * 0.5, sz, sz, 6);
    ctx.fill();
    ctx.stroke();
    ctx.setLineDash([]);

    if (recharging) {
      const k = (nowMs % 1200) / 1200;
      ctx.beginPath();
      ctx.arc(s.x, s.y, sz * (0.42 + 0.36 * k), 0, Math.PI * 2);
      ctx.strokeStyle = `rgba(60, 110, 78, ${(1 - k) * 0.55})`;
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }

    ctx.font = '600 8.5px "JetBrains Mono", monospace';
    ctx.fillStyle = "#3c6e4e";
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.fillText("DOCK", s.x, s.y + sz * 0.5 + 3);
    ctx.restore();
  }

  function drawPuddles(obstacles) {
    for (const o of obstacles) {
      if (o.type !== 2) continue;
      const s = worldToScreen(o.x, o.y);
      const r = o.radius * view.scale;
      const isHover = o.id === hoveredObstacleId;

      ctx.save();
      ctx.beginPath();
      ctx.ellipse(s.x, s.y, r * 1.12, r * 0.86, 0.2, 0, Math.PI * 2);
      ctx.fillStyle = isHover ? "rgba(63, 122, 133, 0.28)" : "rgba(63, 122, 133, 0.17)";
      ctx.fill();
      ctx.strokeStyle = isHover ? "#295a63" : "rgba(63, 122, 133, 0.45)";
      ctx.lineWidth = 1.2;
      ctx.setLineDash([3, 3]);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.beginPath();
      ctx.ellipse(s.x - r * 0.12, s.y - r * 0.08, r * 0.52, r * 0.34, -0.15, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(255, 255, 255, 0.48)";
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.restore();
    }
  }

  function drawSprayEffect(rover, plant, nowMs) {
    const rs = worldToScreen(rover.x, rover.y);
    const ps = worldToScreen(plant.x, plant.y);
    const phase = (nowMs % 900) / 900;

    ctx.save();
    // Soft mist cone from rover toward plant
    const ang = Math.atan2(ps.y - rs.y, ps.x - rs.x);
    const dist = Math.hypot(ps.x - rs.x, ps.y - rs.y);
    const grad = ctx.createRadialGradient(rs.x, rs.y, 4, rs.x, rs.y, dist + 14);
    grad.addColorStop(0, "rgba(63, 122, 133, 0.30)");
    grad.addColorStop(0.7, "rgba(63, 122, 133, 0.15)");
    grad.addColorStop(1, "rgba(63, 122, 133, 0)");

    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.moveTo(rs.x, rs.y);
    ctx.arc(rs.x, rs.y, dist + 10, ang - 0.32, ang + 0.32);
    ctx.closePath();
    ctx.fill();

    // Expanding healing ripple around the target plant
    ctx.beginPath();
    ctx.arc(ps.x, ps.y, (0.14 + 0.38 * phase) * view.scale, 0, Math.PI * 2);
    ctx.strokeStyle = `rgba(63, 122, 133, ${(1 - phase) * 0.75})`;
    ctx.lineWidth = 1.8;
    ctx.stroke();
    ctx.restore();
  }

  function drawLidar(rover, scan) {
    if (!scan || !scan.ranges || scan.ranges.length === 0) return;
    const mount = scan.mount_x_offset || 0.12;
    const ox = rover.x + mount * Math.cos(rover.yaw);
    const oy = rover.y + mount * Math.sin(rover.yaw);
    const origin = worldToScreen(ox, oy);

    const hits = [];
    for (let i = 0; i < scan.ranges.length; i++) {
      const d = scan.ranges[i];
      const a = rover.yaw + scan.angle_min + i * scan.angle_increment;
      hits.push({ s: worldToScreen(ox + d * Math.cos(a), oy + d * Math.sin(a)), d });
    }

    ctx.save();
    ctx.beginPath();
    hits.forEach((h, idx) => (idx === 0 ? ctx.moveTo(h.s.x, h.s.y) : ctx.lineTo(h.s.x, h.s.y)));
    ctx.closePath();
    ctx.fillStyle = "rgba(60, 110, 78, 0.062)";
    ctx.fill();
    ctx.strokeStyle = "rgba(60, 110, 78, 0.15)";
    ctx.lineWidth = 0.85;
    ctx.stroke();

    ctx.strokeStyle = "rgba(60, 110, 78, 0.10)";
    ctx.lineWidth = 0.75;
    for (let i = 0; i < hits.length; i += 6) {
      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(hits[i].s.x, hits[i].s.y); ctx.stroke();
    }

    for (let i = 0; i < hits.length; i += 2) {
      const h = hits[i];
      if (h.d >= scan.range_max - 0.05) continue;
      ctx.fillStyle = h.d < 1.25 ? "rgba(183, 74, 62, 0.88)" : "rgba(60, 110, 78, 0.48)";
      ctx.beginPath();
      ctx.arc(h.s.x, h.s.y, h.d < 1.25 ? 2.1 : 1.5, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  function drawPlants(plants, targetPlantId, nowMs) {
    const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.0055);
    const baseR = Math.max(4.4, 0.145 * view.scale);

    for (const p of plants) {
      const s = worldToScreen(p.x, p.y);
      const isFocus = p.id === hoveredPlantId || p.id === listHighlightedPlantId;
      const isTarget = p.id === targetPlantId;

      if (p.status === 3) {
        ctx.beginPath();
        ctx.arc(s.x, s.y, baseR + 3 + pulse * 3.8, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(183, 74, 62, ${0.13 + 0.11 * pulse})`;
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
        ctx.fillStyle = "#d9dfd6"; ctx.strokeStyle = "#aeb8aa"; ctx.lineWidth = 1.1; ctx.fill(); ctx.stroke();
      } else if (p.status === 1) {
        ctx.fillStyle = "#3c6e4e"; ctx.fill();
      } else if (p.status === 2) {
        ctx.fillStyle = "#c28024"; ctx.fill();
      } else {
        ctx.fillStyle = "#b74a3e"; ctx.fill();
      }

      // Corner reticle around active A* triage target
      if (isTarget) {
        const rr = baseR + 6;
        const arm = 4.5;
        ctx.strokeStyle = p.treating ? "#3f7a85" : "#b74a3e";
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(s.x - rr, s.y - rr + arm); ctx.lineTo(s.x - rr, s.y - rr); ctx.lineTo(s.x - rr + arm, s.y - rr);
        ctx.moveTo(s.x + rr - arm, s.y - rr); ctx.lineTo(s.x + rr, s.y - rr); ctx.lineTo(s.x + rr, s.y - rr + arm);
        ctx.moveTo(s.x - rr, s.y + rr - arm); ctx.lineTo(s.x - rr, s.y + rr); ctx.lineTo(s.x - rr + arm, s.y + rr);
        ctx.moveTo(s.x + rr - arm, s.y + rr); ctx.lineTo(s.x + rr, s.y + rr); ctx.lineTo(s.x + rr, s.y + rr - arm);
        ctx.stroke();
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

  function drawSolidObstacles(obstacles) {
    for (const o of obstacles) {
      if (o.type === 2) continue;
      const s = worldToScreen(o.x, o.y);
      const r = o.radius * view.scale;
      const isHover = o.id === hoveredObstacleId;

      if (o.type === 1) {
        // Patrolling worker top-down engineering symbol
        const dir = (o.vx || 0.1) >= 0 ? 1 : -1;
        ctx.save();
        ctx.translate(s.x, s.y);
        ctx.shadowColor = "rgba(25, 32, 36, 0.18)";
        ctx.shadowBlur = 10;
        ctx.shadowOffsetY = 2;

        // Shoulders
        ctx.fillStyle = isHover ? "#2f3d45" : "#495a63";
        ctx.beginPath();
        ctx.ellipse(0, 0, r * 0.72, r * 1.15, 0, 0, Math.PI * 2);
        ctx.fill();

        // Safety helmet
        ctx.fillStyle = "#efe7d6";
        ctx.strokeStyle = "#2f3d45";
        ctx.lineWidth = 1.3;
        ctx.beginPath();
        ctx.arc(0, 0, r * 0.56, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        // Direction arrow ahead
        ctx.strokeStyle = "#495a63";
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(dir * (r + 3), -3.5);
        ctx.lineTo(dir * (r + 7.5), 0);
        ctx.lineTo(dir * (r + 3), 3.5);
        ctx.stroke();

        ctx.restore();
        continue;
      }

      // Static crate
      ctx.save();
      ctx.shadowColor = "rgba(31, 36, 33, 0.14)";
      ctx.shadowBlur = 10;
      ctx.shadowOffsetY = 2;
      ctx.beginPath();
      ctx.arc(s.x, s.y, r, 0, Math.PI * 2);
      ctx.fillStyle = isHover ? "#a44b37" : "#ba664a";
      ctx.fill();
      ctx.restore();

      ctx.save();
      ctx.beginPath();
      ctx.arc(s.x, s.y, r - 1.5, 0, Math.PI * 2);
      ctx.clip();
      ctx.strokeStyle = "rgba(255, 250, 244, 0.28)";
      ctx.lineWidth = 1.2;
      for (let d = -r * 2; d <= r * 2; d += 6) {
        ctx.beginPath(); ctx.moveTo(s.x + d - r, s.y - r); ctx.lineTo(s.x + d + r, s.y + r); ctx.stroke();
      }
      ctx.restore();

      ctx.beginPath();
      ctx.arc(s.x, s.y, r, 0, Math.PI * 2);
      ctx.strokeStyle = isHover ? "#1f2421" : "#874330";
      ctx.lineWidth = isHover ? 2.0 : 1.4;
      ctx.stroke();

      ctx.font = '600 9px "JetBrains Mono", monospace';
      ctx.fillStyle = "#fffaf4";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(isHover ? "×" : `B${o.id}`, s.x, s.y + 0.5);
    }
  }

  function drawRover(rover, missionState, onPuddle, nowMs) {
    const s = worldToScreen(rover.x, rover.y);
    const L = 0.50 * view.scale;
    const W = 0.38 * view.scale;

    ctx.save();
    ctx.translate(s.x, s.y);
    ctx.rotate(-rover.yaw);

    if (onPuddle) {
      ctx.beginPath();
      ctx.arc(0, 0, L * 0.72, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(63, 122, 133, 0.45)";
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }

    if (missionState === "INSPECTING" || missionState === "TRIAGING" || missionState === "AVOIDING") {
      const scanAlpha = 0.075 + 0.045 * Math.sin(nowMs * 0.008);
      ctx.fillStyle = `rgba(60, 110, 78, ${scanAlpha})`;
      const sensorR = 1.55 * view.scale;
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.arc(0, 0, sensorR, -Math.PI * 0.62, -Math.PI * 0.38); ctx.closePath(); ctx.fill();
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.arc(0, 0, sensorR, Math.PI * 0.38, Math.PI * 0.62); ctx.closePath(); ctx.fill();
    }

    ctx.save();
    ctx.shadowColor = "rgba(20, 26, 22, 0.22)";
    ctx.shadowBlur = 12;
    ctx.shadowOffsetY = 3;

    ctx.fillStyle = "#242827";
    const wheelW = L * 0.34, wheelH = W * 0.17;
    drawRoundedRect(ctx, -wheelW * 0.55, -W * 0.58, wheelW, wheelH, 2.5); ctx.fill();
    drawRoundedRect(ctx, -wheelW * 0.55, W * 0.58 - wheelH, wheelW, wheelH, 2.5); ctx.fill();

    ctx.fillStyle = "#faf9f5";
    ctx.strokeStyle = "#2d3330";
    ctx.lineWidth = 1.6;
    drawRoundedRect(ctx, -L * 0.5, -W * 0.46, L, W * 0.92, 5);
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    let accent = "#3c6e4e";
    if (missionState === "TRIAGING" || missionState === "BLOCKED") accent = "#b74a3e";
    else if (missionState === "TREATING") accent = "#3f7a85";
    else if (missionState === "AVOIDING" || missionState === "RETURNING") accent = "#c28024";
    else if (missionState === "MANUAL") accent = "#495a63";

    ctx.fillStyle = accent;
    drawRoundedRect(ctx, L * 0.32, -W * 0.33, L * 0.12, W * 0.66, 2);
    ctx.fill();

    const turretX = 0.12 * view.scale;
    const turretR = Math.max(4.5, 0.095 * view.scale);
    ctx.beginPath(); ctx.arc(turretX, 0, turretR, 0, Math.PI * 2); ctx.fillStyle = "#2b302e"; ctx.fill();
    ctx.beginPath(); ctx.arc(turretX, 0, turretR * 0.55, 0, Math.PI * 2); ctx.fillStyle = "#c99642"; ctx.fill();

    ctx.strokeStyle = "#2d3330";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(-L * 0.22, -W * 0.15);
    ctx.lineTo(-L * 0.06, 0);
    ctx.lineTo(-L * 0.22, W * 0.15);
    ctx.stroke();

    ctx.restore();
  }

  function drawVelocityChart() {
    const { width, height } = resizeCanvas(chartCanvas, chartCtx);
    chartCtx.clearRect(0, 0, width, height);

    const padL = 28, padR = 8, padT = 8, padB = 12;
    const cw = width - padL - padR, ch = height - padT - padB;
    const midY = padT + ch * 0.58;

    chartCtx.strokeStyle = "#ebe8de";
    chartCtx.lineWidth = 1;
    for (const frac of [0, 0.58, 1]) {
      const y = padT + ch * frac;
      chartCtx.beginPath(); chartCtx.moveTo(padL, y); chartCtx.lineTo(width - padR, y); chartCtx.stroke();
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

    chartCtx.beginPath();
    chartCtx.moveTo(toX(0), midY);
    velHistory.forEach((p, i) => chartCtx.lineTo(toX(i), toYV(p.v)));
    chartCtx.lineTo(toX(velHistory.length - 1), midY);
    chartCtx.closePath();
    chartCtx.fillStyle = "rgba(60, 110, 78, 0.11)";
    chartCtx.fill();

    chartCtx.save();
    chartCtx.strokeStyle = "rgba(194, 128, 36, 0.85)";
    chartCtx.lineWidth = 1.4;
    chartCtx.setLineDash([3, 3]);
    chartCtx.beginPath();
    velHistory.forEach((p, i) => (i === 0 ? chartCtx.moveTo(toX(i), toYW(p.w)) : chartCtx.lineTo(toX(i), toYW(p.w))));
    chartCtx.stroke();
    chartCtx.restore();

    chartCtx.strokeStyle = "#3c6e4e";
    chartCtx.lineWidth = 1.9;
    chartCtx.beginPath();
    velHistory.forEach((p, i) => (i === 0 ? chartCtx.moveTo(toX(i), toYV(p.v)) : chartCtx.lineTo(toX(i), toYV(p.v))));
    chartCtx.stroke();
  }

  // ---------------------------------------------------------------------------
  // Interactive Events
  // ---------------------------------------------------------------------------
  document.querySelectorAll(".chip-btn[data-tool]").forEach((btn) => {
    btn.addEventListener("click", () => {
      activeTool = btn.dataset.tool;
      document.querySelectorAll(".chip-btn[data-tool]").forEach((b) => b.classList.toggle("active", b === btn));
      stageHint.textContent = TOOL_HINTS[activeTool] || "";
    });
  });

  canvas.addEventListener("mousemove", (ev) => {
    if (!appState) return;
    const rect = canvas.getBoundingClientRect();
    const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
    const wpt = screenToWorld(sx, sy);

    let foundObs = null;
    for (const o of appState.obstacles || []) {
      const hitR = o.type === 2 ? o.radius + 0.05 : o.radius + 0.16;
      if (Math.hypot(o.x - wpt.x, o.y - wpt.y) <= hitR) { foundObs = o.id; break; }
    }
    hoveredObstacleId = foundObs;
    canvasWrap.style.cursor = foundObs && activeTool !== "infect" ? "pointer" : "crosshair";

    let foundPlant = null, bestD = 0.36;
    for (const p of appState.plants || []) {
      const d = Math.hypot(p.x - wpt.x, p.y - wpt.y);
      if (d < bestD) { bestD = d; foundPlant = p; }
    }
    hoveredPlantId = foundPlant ? foundPlant.id : null;

    if (foundPlant) {
      plantTooltip.innerHTML = `
        <div class="tt-title">
          <span>#P${String(foundPlant.id).padStart(2, "0")} · 第 ${foundPlant.row} 垄</span>
          <span>${STATUS_TEXT[foundPlant.status] || "未知"}</span>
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
      plantTooltip.style.left = `${Math.min(rect.width - 190, Math.max(10, sx + 14))}px`;
      plantTooltip.style.top = `${Math.min(rect.height - 108, Math.max(10, sy - 12))}px`;
      plantTooltip.hidden = false;
    } else {
      plantTooltip.hidden = true;
    }
  });

  canvas.addEventListener("mouseleave", () => {
    hoveredPlantId = null; hoveredObstacleId = null; plantTooltip.hidden = true;
  });

  canvas.addEventListener("click", async (ev) => {
    if (!appState) return;
    const rect = canvas.getBoundingClientRect();
    const wpt = screenToWorld(ev.clientX - rect.left, ev.clientY - rect.top);
    if (wpt.x < 0.2 || wpt.x > appState.world.width - 0.2 || wpt.y < 0.2 || wpt.y > appState.world.height - 0.2) return;

    if (activeTool === "infect") {
      const res = await postApi("/api/event", { event_type: "INFECT_PLANT", x: wpt.x, y: wpt.y });
      if (res.ok) ripples.push({ x: wpt.x, y: wpt.y, t0: performance.now(), color: "183, 74, 62" });
      showToast(res.message || (res.ok ? "已种下病害源" : "请点击植株附近"));
      return;
    }

    // Clicking existing obstacle removes it
    const hitObs = (appState.obstacles || []).find((o) => {
      const hr = o.type === 2 ? o.radius + 0.05 : o.radius + 0.18;
      return Math.hypot(o.x - wpt.x, o.y - wpt.y) <= hr;
    });
    if (hitObs) {
      const res = await postApi("/api/obstacle", { action: "remove", x: hitObs.x, y: hitObs.y });
      showToast(res.ok ? "已移除通道障碍" : res.message || "移除失败");
      return;
    }

    const insideBed = (appState.world.beds || []).some(
      (b) => wpt.x >= b.x_min - 0.1 && wpt.x <= b.x_max + 0.1 && wpt.y >= b.y_min - 0.1 && wpt.y <= b.y_max + 0.1
    );
    if (insideBed) { showToast("请在通道区域放置"); return; }

    const res = await postApi("/api/obstacle", {
      action: "add",
      obstacle_type: activeTool,
      x: Number(wpt.x.toFixed(2)),
      y: Number(wpt.y.toFixed(2)),
    });
    if (res.ok) {
      const col = activeTool === "worker" ? "73, 90, 99" : activeTool === "puddle" ? "63, 122, 133" : "180, 98, 71";
      ripples.push({ x: wpt.x, y: wpt.y, t0: performance.now(), color: col });
      showToast(
        activeTool === "worker" ? "已投放巡逻工人" :
        activeTool === "puddle" ? "已放置湿滑积水区" : "已放置果筐障碍"
      );
    } else {
      showToast(res.message || "放置失败");
    }
  });

  // Top & sidebar controls
  document.querySelectorAll(".seg-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      await postApi("/api/mode", { mode: btn.dataset.mode });
    });
  });

  document.querySelectorAll(".strat-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const strat = btn.dataset.strategy;
      await postApi("/api/mode", { strategy: strat });
      showToast(
        strat === "SMART" ? "已切为：智能急救（A* 优先高危株）" :
        strat === "DISEASE_FIRST" ? "已切为：优先阻断病害蔓延" :
        "已切为：经典蛇形逐垄巡检"
      );
    });
  });

  document.getElementById("btnReset").addEventListener("click", async () => {
    velHistory = []; dismissedChallengeModal = false;
    await postApi("/api/mode", { mode: "RESET" });
    showToast("温室生态与小车状态已重置");
  });

  document.getElementById("btnClearObstacles").addEventListener("click", async () => {
    await postApi("/api/obstacle", { action: "clear", x: 0, y: 0 });
    showToast("已清空通道障碍与积水");
  });

  document.getElementById("btnHeatwave").addEventListener("click", async () => {
    await postApi("/api/event", { event_type: "HEATWAVE" });
    showToast("触发 15 秒正午热浪，全棚水分加速蒸发");
  });

  document.getElementById("btnOutbreak").addEventListener("click", async () => {
    await postApi("/api/event", { event_type: "OUTBREAK" });
    showToast("双垄突发虫害！小车将自动调度抢救");
  });

  document.getElementById("btnRecallDock").addEventListener("click", async () => {
    await postApi("/api/event", { event_type: "RECALL_DOCK" });
    showToast("已召回小车用 A* 返回入口补给桩");
  });

  btnChallenge.addEventListener("click", async () => {
    if (appState && appState.telemetry.challenge_active) {
      await postApi("/api/event", { event_type: "STOP_CHALLENGE" });
      showToast("已退出挑战，回到自由沙盒");
    } else {
      dismissedChallengeModal = false;
      velHistory = [];
      await postApi("/api/event", { event_type: "START_CHALLENGE" });
      showToast("90 秒温室保卫挑战开始！可随时切策略或切手动救场");
    }
  });

  document.getElementById("btnRetryChallenge").addEventListener("click", async () => {
    dismissedChallengeModal = false; velHistory = [];
    await postApi("/api/event", { event_type: "START_CHALLENGE" });
  });

  document.getElementById("btnExitChallenge").addEventListener("click", async () => {
    dismissedChallengeModal = true;
    challengeModal.hidden = true;
    await postApi("/api/event", { event_type: "STOP_CHALLENGE" });
  });

  async function triggerManualSpray() {
    const res = await postApi("/api/event", { event_type: "MANUAL_TREAT" });
    if (res.ok && appState) {
      ripples.push({ x: appState.rover.x, y: appState.rover.y, t0: performance.now(), color: "63, 122, 133" });
    }
    showToast(res.message || (res.ok ? "喷雾救治成功" : "附近没有异常植株"));
  }

  document.getElementById("btnManualSpray").addEventListener("click", triggerManualSpray);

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
    a.href = url; a.download = `greenhouse-report-${Date.now()}.json`; a.click();
    URL.revokeObjectURL(url);
    showToast("已导出温室巡检报告 JSON");
  });

  // Keyboard & virtual joystick teleop
  const KEY_MAP = { w: "w", arrowup: "w", s: "s", arrowdown: "s", a: "a", arrowleft: "a", d: "d", arrowright: "d" };
  function updateKeyBadges() {
    document.querySelectorAll(".key-hints kbd").forEach((el) => el.classList.toggle("pressed", keysHeld.has(el.dataset.key)));
  }

  window.addEventListener("keydown", (ev) => {
    if (!appState || appState.telemetry.control_mode !== "MANUAL") return;
    if (ev.code === "Space") {
      ev.preventDefault();
      triggerManualSpray();
      return;
    }
    const k = KEY_MAP[ev.key.toLowerCase()];
    if (!k) return;
    ev.preventDefault();
    keysHeld.add(k);
    updateKeyBadges();
  });

  window.addEventListener("keyup", (ev) => {
    const k = KEY_MAP[ev.key.toLowerCase()];
    if (!k) return;
    keysHeld.delete(k);
    updateKeyBadges();
  });

  function updateJoystickFromPointer(ev) {
    const rect = joystickBase.getBoundingClientRect();
    const cx = rect.left + rect.width * 0.5, cy = rect.top + rect.height * 0.5;
    const maxR = rect.width * 0.34;
    let dx = ev.clientX - cx, dy = ev.clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxR) { dx = (dx / dist) * maxR; dy = (dy / dist) * maxR; }
    joystickKnob.style.transform = `translate(${dx}px, ${dy}px)`;
    joyState.linear = (-dy / maxR) * 0.85;
    joyState.angular = (-dx / maxR) * 1.55;
  }

  joystickBase.addEventListener("pointerdown", (ev) => {
    joyState.active = true; joystickBase.setPointerCapture(ev.pointerId); updateJoystickFromPointer(ev);
  });
  joystickBase.addEventListener("pointermove", (ev) => { if (joyState.active) updateJoystickFromPointer(ev); });
  function releaseJoystick() {
    joyState.active = false; joyState.linear = 0; joyState.angular = 0; joystickKnob.style.transform = "translate(0px, 0px)";
  }
  joystickBase.addEventListener("pointerup", releaseJoystick);
  joystickBase.addEventListener("pointercancel", releaseJoystick);

  setInterval(() => {
    if (!appState || appState.telemetry.control_mode !== "MANUAL") return;
    let lin = 0, ang = 0;
    if (joyState.active) { lin = joyState.linear; ang = joyState.angular; }
    else {
      if (keysHeld.has("w")) lin += 0.72;
      if (keysHeld.has("s")) lin -= 0.42;
      if (keysHeld.has("a")) ang += 1.35;
      if (keysHeld.has("d")) ang -= 1.35;
    }
    if (lin !== 0 || ang !== 0 || joyState.active) {
      postApi("/api/cmd_vel", { linear: lin, angular: ang }).catch(() => {});
    }
  }, 80);

  connectRosStream();
  requestAnimationFrame(drawScene);
})();
