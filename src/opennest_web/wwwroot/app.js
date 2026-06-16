const fileInput = document.querySelector("#fileInput");
const dropzone = document.querySelector("#dropzone");
const fileName = document.querySelector("#fileName");
const runButton = document.querySelector("#runButton");
const downloadSvg = document.querySelector("#downloadSvg");
const downloadJson = document.querySelector("#downloadJson");
const statusEl = document.querySelector("#status");
const inputFrame = document.querySelector("#inputFrame");
const resultFrame = document.querySelector("#resultFrame");
const inputMeta = document.querySelector("#inputMeta");
const resultMeta = document.querySelector("#resultMeta");
const metrics = document.querySelector("#metrics");
const message = document.querySelector("#message");

let currentFile = null;
let latestResult = null;

fileInput.addEventListener("change", () => {
  setFile(fileInput.files[0] ?? null);
});

for (const eventName of ["dragenter", "dragover"]) {
  dropzone.addEventListener(eventName, (event) => {
    event.preventDefault();
    dropzone.classList.add("dragover");
  });
}

for (const eventName of ["dragleave", "drop"]) {
  dropzone.addEventListener(eventName, (event) => {
    event.preventDefault();
    dropzone.classList.remove("dragover");
  });
}

dropzone.addEventListener("drop", (event) => {
  const file = event.dataTransfer.files[0] ?? null;
  if (file) {
    fileInput.files = event.dataTransfer.files;
    setFile(file);
  }
});

runButton.addEventListener("click", runNest);
downloadSvg.addEventListener("click", () => downloadText("opennest-result.svg", latestResult?.svg ?? "", "image/svg+xml"));
downloadJson.addEventListener("click", () => downloadText("opennest-result.json", JSON.stringify(latestResult, null, 2), "application/json"));
document.querySelector("#skipFirst").addEventListener("change", refreshInputPreview);
for (const input of document.querySelectorAll("input[name='engine']")) {
  input.addEventListener("change", updateEngineOptions);
}
document.querySelector("#budget").addEventListener("input", syncNfpGenerations);

loadHealth();
updateEngineOptions();

function setFile(file) {
  currentFile = file;
  latestResult = null;
  downloadSvg.disabled = true;
  downloadJson.disabled = true;
  resultFrame.srcdoc = "";
  resultMeta.textContent = "-";
  setMessage("");
  resetMetrics();

  if (!file) {
    fileName.textContent = "No file selected";
    inputMeta.textContent = "-";
    inputFrame.srcdoc = "";
    return;
  }

  fileName.textContent = file.name;
  inputMeta.textContent = formatBytes(file.size);
  const reader = new FileReader();
  reader.onload = () => {
    renderInputPreview(String(reader.result ?? ""));
  };
  reader.readAsText(file);
}

async function runNest() {
  if (!currentFile) {
    setStatus("Choose an SVG", "error");
    return;
  }

  const form = new FormData();
  form.append("file", currentFile);
  form.append("engine", document.querySelector("input[name='engine']:checked").value);
  form.append("sheetWidth", valueOf("#sheetWidth"));
  form.append("sheetHeight", valueOf("#sheetHeight"));
  form.append("budget", valueOf("#budget"));
  form.append("maxSheets", valueOf("#maxSheets"));
  form.append("rotations", valueOf("#rotations"));
  form.append("spacing", valueOf("#spacing"));
  form.append("skipFirst", document.querySelector("#skipFirst").checked);
  form.append("seed", valueOf("#seed"));
  form.append("timeBudgetSecs", valueOf("#timeBudgetSecs"));
  form.append("collisionStarts", valueOf("#collisionStarts"));
  form.append("collisionPoleMax", valueOf("#collisionPoleMax"));
  form.append("collisionCompact", valueOf("#collisionCompact"));
  form.append("collisionFitMode", valueOf("#collisionFitMode"));
  form.append("nfpPlacementType", valueOf("#nfpPlacementType"));
  form.append("nfpMutationRate", valueOf("#nfpMutationRate"));
  form.append("nfpPopulationSize", valueOf("#nfpPopulationSize"));
  form.append("nfpGenerations", valueOf("#nfpGenerations"));
  form.append("nfpMode", valueOf("#nfpMode"));
  form.append("nfpUseParallel", document.querySelector("#nfpUseParallel").checked);
  form.append("nfpTryAllRotations", document.querySelector("#nfpTryAllRotations").checked);
  form.append("nfpExactNfp", document.querySelector("#nfpExactNfp").checked);
  form.append("nfpEdgeSamples", valueOf("#nfpEdgeSamples"));
  form.append("nfpCompactionPasses", valueOf("#nfpCompactionPasses"));
  form.append("nfpCurveTolerance", valueOf("#nfpCurveTolerance"));

  runButton.disabled = true;
  clearResult();
  setMessage("");
  setStatus("Solving", "busy");

  try {
    const response = await fetch("/api/nest", { method: "POST", body: form });
    const contentType = response.headers.get("content-type") ?? "";
    const payload = contentType.includes("application/json") ? await response.json() : await response.text();

    if (!response.ok) {
      throw new Error(problemMessage(payload));
    }

    latestResult = payload;
    resultFrame.srcdoc = payload.svg;
    resultMeta.textContent = `${payload.engine} / ${payload.sheetCount} sheet${payload.sheetCount === 1 ? "" : "s"}`;
    renderMetrics(payload);
    downloadSvg.disabled = false;
    downloadJson.disabled = false;
    setStatus("Ready", "");
  } catch (error) {
    latestResult = null;
    downloadSvg.disabled = true;
    downloadJson.disabled = true;
    resultMeta.textContent = "Failed";
    resetMetrics();
    setMessage(error.message);
    setStatus("Failed", "error");
  } finally {
    runButton.disabled = false;
  }
}

async function loadHealth() {
  try {
    const response = await fetch("/api/health");
    if (!response.ok) return;

    const health = await response.json();
    for (const engine of health.engines ?? []) {
      const input = document.querySelector(`input[name='engine'][value='${engine.name}']`);
      if (!input) continue;

      input.disabled = !engine.available;
      input.closest("label").title = engine.available
        ? ""
        : `${engine.name} native solver is not available in the web output folder.`;
    }

    const checked = document.querySelector("input[name='engine']:checked");
    if (checked?.disabled) {
      const firstAvailable = document.querySelector("input[name='engine']:not(:disabled)");
      if (firstAvailable) firstAvailable.checked = true;
    }
    updateEngineOptions();

    const nfp = health.engines?.find((engine) => engine.name === "nfp");
    if (nfp && !nfp.available) {
      setMessage("NFP is disabled because nfp_nest.dll is not in the web output folder. Build the native OpenNest2 engine to enable it.");
    }
  } catch {
    setMessage("");
  }
}

function clearResult() {
  latestResult = null;
  resultFrame.srcdoc = "";
  resultMeta.textContent = "-";
  downloadSvg.disabled = true;
  downloadJson.disabled = true;
  resetMetrics();
}

function valueOf(selector) {
  return document.querySelector(selector).value;
}

function updateEngineOptions() {
  const engine = document.querySelector("input[name='engine']:checked")?.value ?? "collision";
  for (const section of document.querySelectorAll("[data-engine-options]")) {
    section.hidden = section.dataset.engineOptions !== engine;
  }
}

function syncNfpGenerations() {
  const generations = document.querySelector("#nfpGenerations");
  if (document.activeElement === generations) return;

  const budget = Number(valueOf("#budget"));
  if (Number.isFinite(budget)) {
    generations.value = Math.max(1, Math.floor(budget / 200));
  }
}

function refreshInputPreview() {
  if (!currentFile) return;

  const reader = new FileReader();
  reader.onload = () => {
    renderInputPreview(String(reader.result ?? ""));
  };
  reader.readAsText(currentFile);
}

function renderInputPreview(svgText) {
  const rings = parsePolylineRings(svgText);
  const skipFirst = document.querySelector("#skipFirst").checked;
  const parts = skipFirst && rings.length > 1 ? rings.slice(1) : rings;

  if (parts.length === 0) {
    inputFrame.srcdoc = svgText;
    inputMeta.textContent = currentFile ? formatBytes(currentFile.size) : "-";
    return;
  }

  inputMeta.textContent = `${parts.length} part${parts.length === 1 ? "" : "s"}`;
  inputFrame.srcdoc = buildInputPreviewSvg(parts);
}

function parsePolylineRings(svgText) {
  const rings = [];
  const pattern = /<polyline\b[^>]*\bpoints\s*=\s*["']([^"']+)["'][^>]*>/gi;
  let match;

  while ((match = pattern.exec(svgText)) !== null) {
    const coords = [];
    for (const token of match[1].trim().split(/\s+/)) {
      const pair = token.split(",");
      if (pair.length !== 2) continue;

      const x = Number(pair[0]);
      const y = Number(pair[1]);
      if (Number.isFinite(x) && Number.isFinite(y)) {
        coords.push([x, y]);
      }
    }

    if (coords.length >= 3) {
      const first = coords[0];
      const last = coords[coords.length - 1];
      if (Math.hypot(first[0] - last[0], first[1] - last[1]) < 1e-9) {
        coords.pop();
      }
      rings.push(coords);
    }
  }

  return rings;
}

function buildInputPreviewSvg(parts) {
  const cell = 170;
  const gap = 26;
  const pad = 26;
  const columns = Math.max(1, Math.min(4, Math.ceil(Math.sqrt(parts.length))));
  const rows = Math.ceil(parts.length / columns);
  const width = columns * cell + (columns - 1) * gap + pad * 2;
  const height = rows * cell + (rows - 1) * gap + pad * 2;
  const palette = ["#78dcca", "#f0b45e", "#8eb9f0", "#ef8f8f", "#c4a6ff", "#9bd46d"];

  const polygons = parts.map((ring, index) => {
    const box = ringBounds(ring);
    const available = cell - 30;
    const scale = Math.min(available / Math.max(box.width, 1), available / Math.max(box.height, 1));
    const col = index % columns;
    const row = Math.floor(index / columns);
    const ox = pad + col * (cell + gap) + cell / 2 - (box.width * scale) / 2;
    const oy = pad + row * (cell + gap) + cell / 2 - (box.height * scale) / 2;
    const points = ring
      .map(([x, y]) => `${round(ox + (x - box.minX) * scale)},${round(oy + (y - box.minY) * scale)}`)
      .join(" ");
    const color = palette[index % palette.length];

    return `<polygon points="${points}" fill="${color}" fill-opacity="0.34" stroke="#f3f7ef" stroke-width="1.8"/>`;
  }).join("\n");

  return `<!doctype html>
<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}" viewBox="0 0 ${width} ${height}">
  <rect width="100%" height="100%" fill="#101521"/>
  ${polygons}
</svg>`;
}

function ringBounds(ring) {
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;

  for (const [x, y] of ring) {
    minX = Math.min(minX, x);
    minY = Math.min(minY, y);
    maxX = Math.max(maxX, x);
    maxY = Math.max(maxY, y);
  }

  return {
    minX,
    minY,
    width: maxX - minX,
    height: maxY - minY
  };
}

function round(value) {
  return Math.round(value * 1000) / 1000;
}

function setStatus(text, mode) {
  statusEl.textContent = text;
  statusEl.className = `status ${mode}`.trim();
}

function setMessage(text) {
  message.textContent = text;
  message.hidden = !text;
}

function problemMessage(payload) {
  if (typeof payload === "string") return payload || "Nesting failed";
  const title = payload?.title ?? "Nesting failed";
  const detail = payload?.detail ?? payload?.error ?? "";
  return detail && detail !== title ? `${title}: ${detail}` : title;
}

function renderMetrics(result) {
  const values = [
    result.partCount,
    result.placedCount,
    result.sheetCount,
    `${Math.round(result.utilization * 1000) / 10}%`,
    `${Math.round(result.elapsedMs)} ms`
  ];

  metrics.querySelectorAll("strong").forEach((node, index) => {
    node.textContent = values[index];
  });
}

function resetMetrics() {
  metrics.querySelectorAll("strong").forEach((node) => {
    node.textContent = "-";
  });
}

function downloadText(filename, text, type) {
  if (!text) return;
  const blob = new Blob([text], { type });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = filename;
  document.body.append(anchor);
  anchor.click();
  anchor.remove();
  URL.revokeObjectURL(url);
}

function formatBytes(value) {
  if (value < 1024) return `${value} B`;
  if (value < 1024 * 1024) return `${Math.round(value / 102.4) / 10} KB`;
  return `${Math.round(value / 1024 / 102.4) / 10} MB`;
}
