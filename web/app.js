const canvas = document.getElementById("gridCanvas");
const ctx = canvas.getContext("2d");

const mapSelect = document.getElementById("mapSelect");
const mapDesc = document.getElementById("mapDesc");
const algoSelect = document.getElementById("algoSelect");
const radiusSlider = document.getElementById("radiusSlider");
const radiusVal = document.getElementById("radiusVal");
const speedSlider = document.getElementById("speedSlider");
const speedVal = document.getElementById("speedVal");
const editModeCheckbox = document.getElementById("editMode");

const btnRun = document.getElementById("btnRun");
const btnPause = document.getElementById("btnPause");
const btnStep = document.getElementById("btnStep");
const btnReset = document.getElementById("btnReset");
const btnBenchmarkE = document.getElementById("btnBenchmarkE");
const btnBenchmarkG = document.getElementById("btnBenchmarkG");
const btnCloseBench = document.getElementById("btnCloseBench");

const benchmarkPanel = document.getElementById("benchmarkPanel");
const benchmarkTitle = document.getElementById("benchmarkTitle");
const benchmarkBody = document.getElementById("benchmarkBody");

const modeBadge = document.getElementById("modeBadge");
const mStep = document.getElementById("mStep");
const mCov = document.getElementById("mCov");
const mLen = document.getElementById("mLen");
const mTurns = document.getElementById("mTurns");
const mBt = document.getElementById("mBt");
const mHoles = document.getElementById("mHoles");
const mTime = document.getElementById("mTime");
const mReach = document.getElementById("mReach");

let maps = [];
let currentMap = null;
let workingGrid = null;
let simResult = null;
let knownState = null;
let stepIdx = 0;
let playing = false;
let animHandle = null;
let thetaSegments = [];
let holeOverlay = new Set();
let isDrawing = false;
let drawValue = 1;

async function init() {
  const res = await fetch("/api/maps");
  const data = await res.json();
  maps = data.maps;
  mapSelect.innerHTML = "";
  for (const m of maps) {
    const opt = document.createElement("option");
    opt.value = m.name;
    opt.textContent = `${m.name} (${m.rows}x${m.cols})`;
    mapSelect.appendChild(opt);
  }
  mapSelect.value = "E3";
  selectMap("E3");
}

function selectMap(name) {
  currentMap = maps.find((m) => m.name === name) || maps[0];
  workingGrid = currentMap.grid.map((row) => [...row]);
  mapDesc.textContent = currentMap.description;
  resetSimulationView();
}

function resetSimulationView() {
  playing = false;
  if (animHandle) cancelAnimationFrame(animHandle);
  simResult = null;
  stepIdx = 0;
  thetaSegments = [];
  holeOverlay = new Set();
  knownState = Array.from({ length: currentMap.rows }, () =>
    Array(currentMap.cols).fill(-1)
  );
  modeBadge.className = "badge idle";
  modeBadge.textContent = "Ready";
  mStep.textContent = "0 / 0";
  mCov.textContent = "0%";
  mLen.textContent = "0.0";
  mTurns.textContent = "0";
  mBt.textContent = "0";
  mHoles.textContent = "0";
  mTime.textContent = "0.0";
  mReach.textContent = "0";
  renderPreviewGrid();
}

function renderPreviewGrid() {
  const rows = currentMap.rows;
  const cols = currentMap.cols;
  const cellSize = canvas.width / cols;
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      ctx.fillStyle = workingGrid[r][c] === 1 ? "#0d1117" : "#475569";
      ctx.fillRect(c * cellSize, r * cellSize, cellSize, cellSize);
      ctx.strokeStyle = "rgba(255,255,255,0.05)";
      ctx.strokeRect(c * cellSize, r * cellSize, cellSize, cellSize);
    }
  }
  const [sr, sc] = currentMap.start;
  drawRobot([sr, sc], [0, 1], cellSize);
}

function drawRobot(pos, heading, cellSize) {
  const cx = (pos[1] + 0.5) * cellSize;
  const cy = (pos[0] + 0.5) * cellSize;
  ctx.fillStyle = "#ef4444";
  ctx.beginPath();
  ctx.arc(cx, cy, cellSize * 0.36, 0, Math.PI * 2);
  ctx.fill();

  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(cx + heading[1] * cellSize * 0.42, cy + heading[0] * cellSize * 0.42);
  ctx.stroke();
  ctx.lineWidth = 1;
}

async function runSimulation() {
  playing = false;
  if (animHandle) cancelAnimationFrame(animHandle);

  const payload = {
    map_name: currentMap.name,
    algorithm: algoSelect.value,
    sensor_radius: Number(radiusSlider.value),
    custom_grid: workingGrid,
    start: currentMap.start,
  };

  const res = await fetch("/api/simulate", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  simResult = await res.json();
  if (simResult.error) {
    alert(simResult.error);
    return;
  }

  knownState = Array.from({ length: simResult.rows }, () =>
    Array(simResult.cols).fill(-1)
  );
  stepIdx = 0;
  thetaSegments = [];
  holeOverlay = new Set();

  mLen.textContent = simResult.path_length.toFixed(2);
  mTurns.textContent = String(simResult.turns);
  mBt.textContent = String(simResult.backtrackings);
  mHoles.textContent = String(simResult.holes_detected);
  mTime.textContent = simResult.elapsed_ms.toFixed(2);
  mReach.textContent = String(simResult.total_reachable);

  applyStep(0);
  renderSimulation();
  playing = true;
  loop();
}

function applyStep(idx) {
  const st = simResult.steps[idx];
  if (!st) return;
  for (const [r, c, val] of st.revealed || []) {
    knownState[r][c] = val;
  }
  knownState[st.pos[0]][st.pos[1]] = 2;
  if (st.theta_path) {
    thetaSegments.push(st.theta_path);
  }
  if (st.hole_cells) {
    for (const [hr, hc] of st.hole_cells) {
      holeOverlay.add(`${hr},${hc}`);
    }
  }
}

function renderSimulation() {
  if (!simResult) return;
  const rows = simResult.rows;
  const cols = simResult.cols;
  const cellSize = canvas.width / cols;
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  let coveredNow = 0;
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const k = knownState[r][c];
      if (k === -1) {
        ctx.fillStyle = simResult.grid[r][c] === 1 ? "#1b2029" : "#2b313c";
      } else if (k === 1) {
        ctx.fillStyle = "#0d1117";
      } else if (k === 0) {
        ctx.fillStyle = "#475569";
      } else {
        ctx.fillStyle = holeOverlay.has(`${r},${c}`) ? "#f3e8ff" : "#f8fafc";
        coveredNow++;
      }
      ctx.fillRect(c * cellSize, r * cellSize, cellSize, cellSize);
      ctx.strokeStyle = "rgba(15,23,42,0.12)";
      ctx.strokeRect(c * cellSize, r * cellSize, cellSize, cellSize);
    }
  }

  // Draw local coverage & hole paths
  for (let i = 1; i <= stepIdx; i++) {
    const prev = simResult.steps[i - 1];
    const cur = simResult.steps[i];
    if (cur.mode === "backtrack") continue;
    ctx.strokeStyle = cur.mode === "hole_coverage" ? "#a855f7" : "#ec4899";
    ctx.lineWidth = Math.max(1.5, cellSize * 0.16);
    ctx.beginPath();
    ctx.moveTo((prev.pos[1] + 0.5) * cellSize, (prev.pos[0] + 0.5) * cellSize);
    ctx.lineTo((cur.pos[1] + 0.5) * cellSize, (cur.pos[0] + 0.5) * cellSize);
    ctx.stroke();
  }

  // Draw Theta* / A* global backtracking paths in blue
  ctx.strokeStyle = "#2563eb";
  ctx.lineWidth = Math.max(2, cellSize * 0.2);
  for (const seg of thetaSegments) {
    if (seg.length < 2) continue;
    ctx.beginPath();
    ctx.moveTo((seg[0][1] + 0.5) * cellSize, (seg[0][0] + 0.5) * cellSize);
    for (let j = 1; j < seg.length; j++) {
      ctx.lineTo((seg[j][1] + 0.5) * cellSize, (seg[j][0] + 0.5) * cellSize);
    }
    ctx.stroke();
  }
  ctx.lineWidth = 1;

  const curStep = simResult.steps[stepIdx];
  // Sensor radius overlay
  const rho = simResult.sensor_radius * cellSize;
  ctx.strokeStyle = "rgba(59, 130, 246, 0.55)";
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.arc((curStep.pos[1] + 0.5) * cellSize, (curStep.pos[0] + 0.5) * cellSize, rho, 0, Math.PI * 2);
  ctx.stroke();
  ctx.setLineDash([]);

  drawRobot(curStep.pos, curStep.heading, cellSize);

  const totalSteps = simResult.steps.length - 1;
  mStep.textContent = `${stepIdx} / ${totalSteps}`;
  const covPct = simResult.total_reachable > 0
    ? ((coveredNow / simResult.total_reachable) * 100).toFixed(1)
    : "100.0";
  mCov.textContent = `${covPct}%`;

  modeBadge.className = `badge ${curStep.mode}`;
  if (curStep.mode === "hole_coverage") {
    modeBadge.textContent = "Covering Verified Hole (BFS)";
  } else if (curStep.mode === "backtrack") {
    modeBadge.textContent = "Global Backtracking (Theta*)";
  } else {
    modeBadge.textContent = "Adaptive Coverage Motion";
  }
}

function loop() {
  if (!playing || !simResult) return;
  const speed = Number(speedSlider.value);
  const maxIdx = simResult.steps.length - 1;
  for (let k = 0; k < speed && stepIdx < maxIdx; k++) {
    stepIdx++;
    applyStep(stepIdx);
  }
  renderSimulation();
  if (stepIdx >= maxIdx) {
    playing = false;
    return;
  }
  animHandle = requestAnimationFrame(loop);
}

async function runBenchmarkSuite(mapNames, title) {
  benchmarkPanel.classList.remove("hidden");
  benchmarkTitle.textContent = `${title} (Running...)`;
  benchmarkBody.innerHTML = "";
  const res = await fetch("/api/benchmark", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      map_names: mapNames,
      sensor_radius: Number(radiusSlider.value),
    }),
  });
  const data = await res.json();
  benchmarkTitle.textContent = title;
  for (const row of data.results) {
    const tr = document.createElement("tr");
    tr.innerHTML = `
      <td><strong>${row.map_name}</strong></td>
      <td>${row.algorithm}</td>
      <td>${row.coverage_percent}%</td>
      <td>${row.path_length}</td>
      <td>${row.turns}</td>
      <td>${row.backtrackings}</td>
      <td>${row.holes_detected}</td>
      <td>${row.elapsed_ms}</td>
    `;
    benchmarkBody.appendChild(tr);
  }
}

mapSelect.addEventListener("change", (e) => selectMap(e.target.value));
radiusSlider.addEventListener("input", (e) => { radiusVal.textContent = e.target.value; });
speedSlider.addEventListener("input", (e) => { speedVal.textContent = e.target.value; });
btnRun.addEventListener("click", runSimulation);
btnPause.addEventListener("click", () => {
  if (!simResult) return;
  playing = !playing;
  btnPause.textContent = playing ? "Pause" : "Resume";
  if (playing) loop();
});
btnStep.addEventListener("click", () => {
  if (!simResult) return;
  playing = false;
  if (stepIdx < simResult.steps.length - 1) {
    stepIdx++;
    applyStep(stepIdx);
    renderSimulation();
  }
});
btnReset.addEventListener("click", resetSimulationView);
btnCloseBench.addEventListener("click", () => benchmarkPanel.classList.add("hidden"));
btnBenchmarkE.addEventListener("click", () =>
  runBenchmarkSuite(["E1", "E2", "E3", "E4"], "Benchmark Comparison: E1–E4")
);
btnBenchmarkG.addEventListener("click", () => {
  const gNames = maps.filter((m) => m.group.startsWith("G")).map((m) => m.name);
  runBenchmarkSuite(gNames, "Benchmark Comparison: G1–G4 (20 Maps)");
});

function toggleGridCell(evt) {
  if (!editModeCheckbox.checked || !currentMap) return;
  const rect = canvas.getBoundingClientRect();
  const x = ((evt.clientX - rect.left) / rect.width) * canvas.width;
  const y = ((evt.clientY - rect.top) / rect.height) * canvas.height;
  const cellSize = canvas.width / currentMap.cols;
  const r = Math.floor(y / cellSize);
  const c = Math.floor(x / cellSize);
  if (r <= 0 || r >= currentMap.rows - 1 || c <= 0 || c >= currentMap.cols - 1) return;
  if (r === currentMap.start[0] && c === currentMap.start[1]) return;
  workingGrid[r][c] = drawValue;
  renderPreviewGrid();
}

canvas.addEventListener("mousedown", (e) => {
  if (!editModeCheckbox.checked) return;
  isDrawing = true;
  const rect = canvas.getBoundingClientRect();
  const x = ((e.clientX - rect.left) / rect.width) * canvas.width;
  const y = ((e.clientY - rect.top) / rect.height) * canvas.height;
  const cellSize = canvas.width / currentMap.cols;
  const r = Math.floor(y / cellSize);
  const c = Math.floor(x / cellSize);
  if (r > 0 && r < currentMap.rows - 1 && c > 0 && c < currentMap.cols - 1) {
    drawValue = workingGrid[r][c] === 1 ? 0 : 1;
    toggleGridCell(e);
  }
});
canvas.addEventListener("mousemove", (e) => { if (isDrawing) toggleGridCell(e); });
window.addEventListener("mouseup", () => { isDrawing = false; });

init();
