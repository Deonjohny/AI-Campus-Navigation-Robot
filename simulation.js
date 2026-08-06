/* ============================================================
   AI Campus Navigation Robot — A* Simulation Engine
   GROUP 15 | AI Project
   ============================================================ */

'use strict';

// ============ GRID CONFIG ============
const CELL   = 30;
const COLS   = 30;
const ROWS   = 22;

// ============ CAMPUS LOCATIONS ============
const LOCATIONS = [
  { id: 0,  name: "🏛️ Main Gate",       short: "Main Gate",      row: 20, col: 1,  color: "#e63946" },
  { id: 1,  name: "📚 Library",          short: "Library",        row: 2,  col: 25, color: "#4ade80" },
  { id: 2,  name: "🏥 Medical Center",   short: "Medical",        row: 2,  col: 4,  color: "#f472b6" },
  { id: 3,  name: "🍽️ Cafeteria",        short: "Cafeteria",      row: 11, col: 14, color: "#fb923c" },
  { id: 4,  name: "🏟️ Sports Ground",    short: "Sports",         row: 20, col: 25, color: "#facc15" },
  { id: 5,  name: "🏫 Admin Block",      short: "Admin",          row: 2,  col: 14, color: "#38bdf8" },
  { id: 6,  name: "💻 CS Department",    short: "CS Dept",        row: 8,  col: 4,  color: "#a78bfa" },
  { id: 7,  name: "🔬 Science Lab",      short: "Science Lab",    row: 14, col: 25, color: "#34d399" },
  { id: 8,  name: "🅿️ Parking Lot",     short: "Parking",        row: 20, col: 14, color: "#94a3b8" },
  { id: 9,  name: "🏠 Hostel Block A",   short: "Hostel A",       row: 8,  col: 25, color: "#f87171" },
  { id: 10, name: "🏠 Hostel Block B",   short: "Hostel B",       row: 8,  col: 20, color: "#fca5a5" },
  { id: 11, name: "⚗️ Chemistry Lab",    short: "Chem Lab",       row: 14, col: 4,  color: "#60a5fa" },
  { id: 12, name: "🎭 Auditorium",       short: "Auditorium",     row: 14, col: 14, color: "#c084fc" },
  { id: 13, name: "🏦 Bank / ATM",       short: "Bank/ATM",       row: 20, col: 8,  color: "#fde68a" },
];

// ============ OBSTACLE ZONES [startRow, startCol, endRow, endCol] ============
const OBSTACLE_ZONES = [
  [0, 7,   5, 10],  // Building A
  [0, 17,  5, 21],  // Building B
  [7, 7,   11, 10], // Building C
  [7, 17,  11, 21], // Building D
  [13, 7,  17, 10], // Building E
  [13, 17, 17, 21], // Building F
  [3,  0,  6,  2],  // Gatehouse block
  [18, 16, 21, 20], // Storage block
];

// ============ STATE ============
let grid       = [];
let robotPos   = { row: 20, col: 1 };
let currentPath = [];
let pathIndex  = 0;
let animTimer  = null;
let selectedSrc = 0;
let selectedDst = null;
let isMoving   = false;
let stepCount  = 0;
let distTraveled = 0;
let canvas, ctx, animFrame;
let mapW, mapH;

// ============ GRID INIT ============
function buildGrid() {
  grid = [];
  for (let r = 0; r < ROWS; r++) {
    grid[r] = [];
    for (let c = 0; c < COLS; c++) {
      grid[r][c] = { walkable: true, r, c };
    }
  }
  OBSTACLE_ZONES.forEach(([r1, c1, r2, c2]) => {
    for (let r = r1; r <= r2; r++)
      for (let c = c1; c <= c2; c++)
        if (r < ROWS && c < COLS)
          grid[r][c].walkable = false;
  });
  // Ensure location cells are walkable
  LOCATIONS.forEach(loc => {
    if (loc.row < ROWS && loc.col < COLS)
      grid[loc.row][loc.col].walkable = true;
  });
}

// ============ A* PATHFINDING ============
function heuristic(a, b) {
  return Math.abs(a.r - b.r) + Math.abs(a.c - b.c);
}

function astar(startR, startC, endR, endC) {
  const open   = [];
  const closed  = new Set();
  const gScore  = {};
  const fScore  = {};
  const parent  = {};
  const key = (r, c) => r * COLS + c;

  const startKey = key(startR, startC);
  gScore[startKey] = 0;
  fScore[startKey] = heuristic({ r: startR, c: startC }, { r: endR, c: endC });
  open.push({ r: startR, c: startC, f: fScore[startKey] });

  const dirs = [[-1,0],[1,0],[0,-1],[0,1],[-1,-1],[-1,1],[1,-1],[1,1]];

  while (open.length > 0) {
    open.sort((a, b) => a.f - b.f);
    const curr = open.shift();
    const ck = key(curr.r, curr.c);

    if (curr.r === endR && curr.c === endC) {
      const path = [];
      let node = ck;
      while (node !== undefined) {
        const r = Math.floor(node / COLS);
        const c = node % COLS;
        path.unshift({ r, c });
        node = parent[node];
      }
      return path;
    }

    closed.add(ck);

    for (const [dr, dc] of dirs) {
      const nr = curr.r + dr;
      const nc = curr.c + dc;
      if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
      if (!grid[nr][nc].walkable) continue;
      const nk = key(nr, nc);
      if (closed.has(nk)) continue;

      const diag = (dr !== 0 && dc !== 0);
      const cost = diag ? 1.414 : 1;
      const tg = (gScore[ck] || 0) + cost;

      if (gScore[nk] === undefined || tg < gScore[nk]) {
        gScore[nk] = tg;
        fScore[nk] = tg + heuristic({ r: nr, c: nc }, { r: endR, c: endC });
        parent[nk] = ck;
        open.push({ r: nr, c: nc, f: fScore[nk] });
      }
    }
  }
  return null;
}

// ============ DIRECTION UTIL ============
function dirLabel(from, to) {
  const dr = to.r - from.r;
  const dc = to.c - from.c;
  if (dr === 0 && dc > 0) return "Turn East →";
  if (dr === 0 && dc < 0) return "Turn West ←";
  if (dc === 0 && dr > 0) return "Head South ↓";
  if (dc === 0 && dr < 0) return "Head North ↑";
  if (dr < 0 && dc > 0)   return "NE ↗";
  if (dr < 0 && dc < 0)   return "NW ↖";
  if (dr > 0 && dc > 0)   return "SE ↘";
  return "SW ↙";
}

// ============ RENDER ============
function resizeCanvas() {
  if (!canvas) return;
  const wrap = canvas.parentElement;
  const maxW  = wrap.clientWidth;
  const scale = maxW / (COLS * CELL);
  mapW = Math.floor(COLS * CELL * Math.min(scale, 1));
  mapH = Math.floor(ROWS * CELL * Math.min(scale, 1));
  canvas.width  = mapW;
  canvas.height = mapH;
  canvas.style.width  = mapW + 'px';
  canvas.style.height = mapH + 'px';
}

function render() {
  if (!ctx) return;
  const cw = mapW / COLS;
  const ch = mapH / ROWS;

  // Background
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, mapW, mapH);

  // Grid lines
  ctx.strokeStyle = 'rgba(230,57,70,0.08)';
  ctx.lineWidth = 0.5;
  for (let r = 0; r <= ROWS; r++) {
    ctx.beginPath();
    ctx.moveTo(0, r * ch);
    ctx.lineTo(mapW, r * ch);
    ctx.stroke();
  }
  for (let c = 0; c <= COLS; c++) {
    ctx.beginPath();
    ctx.moveTo(c * cw, 0);
    ctx.lineTo(c * cw, mapH);
    ctx.stroke();
  }

  // Obstacles
  OBSTACLE_ZONES.forEach(([r1, c1, r2, c2]) => {
    const x = c1 * cw;
    const y = r1 * ch;
    const w = (c2 - c1 + 1) * cw;
    const h = (r2 - r1 + 1) * ch;
    ctx.fillStyle = 'rgba(239,68,68,0.12)';
    ctx.fillRect(x, y, w, h);
    ctx.strokeStyle = 'rgba(239,68,68,0.35)';
    ctx.lineWidth = 1;
    ctx.strokeRect(x, y, w, h);
    // Building label
    ctx.fillStyle = 'rgba(239,68,68,0.5)';
    ctx.font = `bold ${Math.max(7, cw * .45)}px JetBrains Mono, monospace`;
    ctx.textAlign = 'center';
    ctx.fillText('BLDG', x + w/2, y + h/2 - 4);
  });

  // Path background
  if (currentPath.length > 1) {
    ctx.strokeStyle = 'rgba(255,255,255,0.18)';
    ctx.lineWidth = cw * 0.55;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.beginPath();
    ctx.moveTo((currentPath[0].c + .5) * cw, (currentPath[0].r + .5) * ch);
    for (let i = 1; i < currentPath.length; i++)
      ctx.lineTo((currentPath[i].c + .5) * cw, (currentPath[i].r + .5) * ch);
    ctx.stroke();

    // Path foreground
    ctx.strokeStyle = 'rgba(255,255,255,0.8)';
    ctx.lineWidth = cw * 0.2;
    ctx.setLineDash([cw * .3, cw * .2]);
    ctx.stroke();
    ctx.setLineDash([]);

    // Traversed path
    if (pathIndex > 0) {
      ctx.strokeStyle = 'rgba(230,57,70,0.9)';
      ctx.lineWidth = cw * 0.25;
      ctx.beginPath();
      ctx.moveTo((currentPath[0].c + .5) * cw, (currentPath[0].r + .5) * ch);
      for (let i = 1; i <= Math.min(pathIndex, currentPath.length - 1); i++)
        ctx.lineTo((currentPath[i].c + .5) * cw, (currentPath[i].r + .5) * ch);
      ctx.stroke();
    }
  }

  // Locations
  LOCATIONS.forEach((loc, idx) => {
    const x = (loc.col + .5) * cw;
    const y = (loc.row + .5) * ch;
    const r = cw * .42;

    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fillStyle = loc.color + '33';
    ctx.fill();
    ctx.strokeStyle = loc.color;
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.font = `${Math.max(8, cw * 0.55)}px Arial`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(loc.short.slice(0,2), x, y);

    // Label below
    ctx.fillStyle = '#e8ecff';
    ctx.font = `bold ${Math.max(5, cw * 0.32)}px Inter, sans-serif`;
    ctx.fillText(loc.short, x, y + r + cw * .28);
    ctx.textBaseline = 'alphabetic';
  });

  // Robot
  const rx = (robotPos.col + .5) * cw;
  const ry = (robotPos.row + .5) * ch;
  const rr = cw * 0.5;

  // Glow
  const grd = ctx.createRadialGradient(rx, ry, 0, rx, ry, rr * 2.5);
  grd.addColorStop(0, 'rgba(230,57,70,.7)');
  grd.addColorStop(1, 'transparent');
  ctx.beginPath();
  ctx.arc(rx, ry, rr * 2.5, 0, Math.PI * 2);
  ctx.fillStyle = grd;
  ctx.fill();

  // Body
  ctx.beginPath();
  ctx.arc(rx, ry, rr, 0, Math.PI * 2);
  ctx.fillStyle = '#e63946';
  ctx.fill();
  ctx.strokeStyle = '#a5b4fc';
  ctx.lineWidth = 2;
  ctx.stroke();

  // Robot icon
  ctx.fillStyle = '#fff';
  ctx.font = `${Math.max(8, cw * 0.55)}px Arial`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('🤖', rx, ry);
  ctx.textBaseline = 'alphabetic';
}

// ============ ANIMATION ============
function animateStep() {
  if (pathIndex >= currentPath.length - 1) {
    finishNavigation();
    return;
  }
  pathIndex++;
  robotPos = { row: currentPath[pathIndex].r, col: currentPath[pathIndex].c };
  stepCount++;
  distTraveled += 5;  // ~5 meters per cell
  updateInfoPanel();

  if (pathIndex < currentPath.length - 1) {
    const dir = dirLabel(currentPath[pathIndex - 1], currentPath[pathIndex]);
    appendLog(dir, 'info');
  }

  render();

  if (pathIndex < currentPath.length - 1) {
    animTimer = setTimeout(animateStep, 120);
  } else {
    finishNavigation();
  }
}

function finishNavigation() {
  isMoving = false;
  clearTimeout(animTimer);
  const dst = LOCATIONS[selectedDst];
  appendLog(`✅ Arrived at ${dst.name}`, 'ok');
  showToast(`🎯 Reached ${dst.name}`, 'ok');
  document.getElementById('btn-go').disabled = false;
  document.getElementById('btn-stop').disabled = true;
  updateInfoPanel();
}

// ============ CONTROL FUNCTIONS ============
function startNavigation() {
  const srcSel = document.getElementById('sel-src');
  const dstSel = document.getElementById('sel-dst');
  selectedSrc = parseInt(srcSel.value);
  selectedDst = parseInt(dstSel.value);

  if (selectedSrc === selectedDst) {
    showToast('⚠️ Source and destination are the same!', 'warn');
    return;
  }

  const src = LOCATIONS[selectedSrc];
  const dst = LOCATIONS[selectedDst];

  robotPos = { row: src.row, col: src.col };
  clearTimeout(animTimer);
  pathIndex = 0;
  stepCount = 0;
  distTraveled = 0;

  appendLog(`🔍 Computing A* path: ${src.short} → ${dst.short}`, 'info');
  const path = astar(src.row, src.col, dst.row, dst.col);

  if (!path || path.length === 0) {
    appendLog('❌ No path found!', 'err');
    showToast('❌ No path available!', 'warn');
    return;
  }

  currentPath = path;
  isMoving = true;
  document.getElementById('btn-go').disabled = true;
  document.getElementById('btn-stop').disabled = false;

  appendLog(`📍 Path found: ${path.length} steps`, 'ok');
  document.getElementById('inf-steps').textContent = path.length;
  document.getElementById('inf-dist').textContent = (path.length * 5) + 'm';
  document.getElementById('inf-algo').textContent = 'A* Search';
  document.getElementById('inf-status').textContent = 'Navigating';

  animTimer = setTimeout(animateStep, 200);
  render();
}

function stopNavigation() {
  clearTimeout(animTimer);
  isMoving = false;
  document.getElementById('btn-go').disabled = false;
  document.getElementById('btn-stop').disabled = true;
  appendLog('⏸ Navigation paused', 'warn');
  showToast('Navigation paused', 'warn');
}

function resetSim() {
  clearTimeout(animTimer);
  isMoving = false;
  pathIndex = 0;
  stepCount = 0;
  distTraveled = 0;
  currentPath = [];
  robotPos = { row: LOCATIONS[0].row, col: LOCATIONS[0].col };
  document.getElementById('btn-go').disabled = false;
  document.getElementById('btn-stop').disabled = true;
  document.getElementById('inf-steps').textContent = '—';
  document.getElementById('inf-dist').textContent = '—';
  document.getElementById('inf-algo').textContent = 'A* Search';
  document.getElementById('inf-status').textContent = 'Idle';
  appendLog('🔄 Simulation reset', 'info');
  render();
}

function updateInfoPanel() {
  document.getElementById('inf-steps').textContent = pathIndex + ' / ' + (currentPath.length - 1);
  document.getElementById('inf-dist').textContent = (pathIndex * 5) + 'm';
  document.getElementById('inf-status').textContent = isMoving ? '🟢 Navigating' : (pathIndex > 0 ? '✅ Done' : 'Idle');
}

// ============ LOG ============
function appendLog(msg, type = 'info') {
  const log = document.getElementById('sim-log');
  if (!log) return;
  const now = new Date();
  const ts = now.getHours().toString().padStart(2,'0') + ':' + now.getMinutes().toString().padStart(2,'0') + ':' + now.getSeconds().toString().padStart(2,'0');
  const entry = document.createElement('div');
  entry.className = 'log-entry ' + type;
  entry.innerHTML = `<span class="ts">[${ts}]</span><span class="msg">${msg}</span>`;
  log.appendChild(entry);
  log.scrollTop = log.scrollHeight;
}

// ============ TOAST ============
function showToast(msg, type = 'info') {
  const icons = { ok: '✅', info: 'ℹ️', warn: '⚠️' };
  const container = document.getElementById('toast-container');
  if (!container) return;
  const t = document.createElement('div');
  t.className = 'toast ' + type;
  t.innerHTML = `<span>${icons[type] || 'ℹ️'}</span><span>${msg}</span>`;
  container.appendChild(t);
  setTimeout(() => {
    t.style.animation = 'toastOut .35s ease forwards';
    setTimeout(() => t.remove(), 350);
  }, 3000);
}

// ============ POPULATE SELECTS ============
function populateSelects() {
  const srcSel = document.getElementById('sel-src');
  const dstSel = document.getElementById('sel-dst');
  if (!srcSel || !dstSel) return;
  srcSel.innerHTML = '';
  dstSel.innerHTML = '<option value="">— Choose destination —</option>';
  LOCATIONS.forEach((loc, i) => {
    srcSel.innerHTML += `<option value="${i}">${loc.name}</option>`;
    dstSel.innerHTML += `<option value="${i}">${loc.name}</option>`;
  });
  srcSel.value = '0';
}

// ============ INIT ============
function initSimulation() {
  canvas = document.getElementById('sim-canvas');
  if (!canvas) return;
  ctx = canvas.getContext('2d');
  buildGrid();
  populateSelects();
  resizeCanvas();
  render();
  appendLog('🏫 Campus map loaded — 14 locations, A* engine ready', 'ok');
  appendLog('📡 Sensors calibrated — LiDAR + Camera + Ultrasonic', 'info');

  document.getElementById('btn-stop').disabled = true;

  window.addEventListener('resize', () => {
    resizeCanvas();
    render();
  });
}

// ============ NAV SECTION SCROLL ============
function scrollToSection(id) {
  const el = document.getElementById(id);
  if (el) el.scrollIntoView({ behavior: 'smooth', block: 'start' });
}

// Expose globally
window.initSimulation  = initSimulation;
window.startNavigation = startNavigation;
window.stopNavigation  = stopNavigation;
window.resetSim        = resetSim;
window.scrollToSection = scrollToSection;
window.showToast       = showToast;
