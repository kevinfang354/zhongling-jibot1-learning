/* Jibot1 Digital Twin · 前端 */

const AXES = [
  { id: "000", name: "底座", color: "#34e0c4" },
  { id: "001", name: "肩关节", color: "#6ea8ff" },
  { id: "002", name: "肘关节", color: "#a78bfa" },
  { id: "003", name: "腕俯仰", color: "#ffb454" },
  { id: "004", name: "腕旋转", color: "#f472b6" },
  { id: "005", name: "夹爪", color: "#7ddf8f" },
];

const state = {
  connected: false,
  teaching: false,
  playing: false,
  hasRecording: false,
  recordCount: 0,
  recordSeconds: 0,
  savedPoints: 0,
  savedSeconds: 0,
  port: "",
  error: "",
  settings: null,
  lastState: null,
};

const cards = [];
const dragging = new Array(6).fill(false);
const moveTimers = new Array(6).fill(0);
let connecting = false;
let lastError = "";

const $ = (sel) => document.querySelector(sel);

/* ------------------------------------------------------------------ cards */
function buildCards() {
  const host = $("#axes");
  AXES.forEach((axis, index) => {
    const card = document.createElement("div");
    card.className = "axis-card offline";
    card.dataset.axis = String(index);
    card.style.setProperty("--c", axis.color);
    card.innerHTML = `
      <div class="axis-head">
        <span class="axis-id">${axis.id}</span>
        <span class="axis-name">${axis.name}</span>
        <span class="axis-pulse"><span class="pv">1500</span><small>P</small></span>
        <span class="axis-degree">0.0°</span>
      </div>
      <div class="axis-track">
        <input type="range" min="500" max="2500" step="1" value="1500" disabled>
      </div>
      <div class="axis-foot">
        <button class="step-btn" data-step="-5" disabled>−5°</button>
        <button class="step-btn" data-step="-1" disabled>−1°</button>
        <div class="target-wrap">
          <input class="target" type="number" min="500" max="2500" step="1" placeholder="目标" disabled>
          <span>P</span>
        </div>
        <button class="step-btn" data-step="1" disabled>+1°</button>
        <button class="step-btn" data-step="5" disabled>+5°</button>
      </div>`;

    const slider = card.querySelector("input[type=range]");
    const target = card.querySelector(".target");

    slider.addEventListener("pointerdown", () => {
      dragging[index] = true;
      card.classList.add("active");
    });
    slider.addEventListener("pointerup", () => {
      dragging[index] = false;
      card.classList.remove("active");
    });
    slider.addEventListener("pointercancel", () => {
      dragging[index] = false;
      card.classList.remove("active");
    });

    slider.addEventListener("input", () => {
      const pulse = Number(slider.value);
      paintPulse(index, pulse);
      if (!state.connected) return;
      clearTimeout(moveTimers[index]);
      moveTimers[index] = setTimeout(() => move(index, pulse, 260), 130);
    });

    slider.addEventListener("change", () => {
      if (!state.connected) return;
      clearTimeout(moveTimers[index]);
      move(index, Number(slider.value), 520);
    });

    card.querySelectorAll(".step-btn").forEach((button) => {
      button.addEventListener("click", () => step(index, Number(button.dataset.step)));
    });

    const sendTarget = () => {
      const pulse = Number(target.value);
      if (!state.connected || !Number.isFinite(pulse)) return;
      const clamped = Math.max(500, Math.min(2500, Math.round(pulse)));
      move(index, clamped, 700);
      slider.value = String(clamped);
      paintPulse(index, clamped);
      target.blur();
    };
    target.addEventListener("keydown", (event) => {
      if (event.key === "Enter") sendTarget();
    });
    target.addEventListener("blur", () => {
      if (target.value && Number(target.value) !== Number(slider.value)) sendTarget();
    });

    host.appendChild(card);
    cards.push({ card, slider, target, pv: card.querySelector(".pv"), deg: card.querySelector(".axis-degree") });
  });
}

function paintPulse(index, pulse) {
  const entry = cards[index];
  if (!entry) return;
  const clamped = Math.max(500, Math.min(2500, pulse));
  entry.pv.textContent = String(Math.round(clamped));
  const fill = ((clamped - 500) / 2000) * 100;
  entry.slider.style.setProperty("--p", `${fill}%`);
}

/* ------------------------------------------------------------------- api */
async function api(path, body) {
  const options = body === undefined ? {} : {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  };
  const response = await fetch(path, options);
  const data = await response.json().catch(() => ({}));
  if (!response.ok || data.ok === false) {
    throw new Error(data.error || `请求失败 (${response.status})`);
  }
  return data;
}

function move(axis, pulse, duration) {
  if (!state.connected) return;
  api("/api/move", { axis, pulse: Math.round(pulse), duration })
    .catch((error) => toast(error.message, "error"));
}

async function step(axis, degrees) {
  if (!state.connected) return;
  try {
    const result = await api("/api/step", { axis, degrees });
    if (result.pulse !== undefined) {
      cards[axis].slider.value = String(result.pulse);
      paintPulse(axis, result.pulse);
    }
  } catch (error) {
    toast(error.message, "error");
  }
}

/* ---------------------------------------------------------------- polling */
async function poll() {
  try {
    const data = await api("/api/state");
    applyState(data);
  } catch (error) {
    setStatus(false, "服务未响应");
  }
}

function applyState(data) {
  state.connected = data.connected;
  state.teaching = Boolean(data.teaching);
  state.playing = Boolean(data.playing);
  state.hasRecording = Boolean(data.has_recording);
  state.recordCount = data.record_count || 0;
  state.recordSeconds = data.record_seconds || 0;
  state.savedPoints = data.saved_points || 0;
  state.savedSeconds = data.saved_seconds || 0;
  state.port = data.port || "";
  state.settings = data.settings;

  document.body.classList.toggle("online", data.connected);
  document.body.classList.toggle("teaching", state.teaching);
  document.body.classList.toggle("playing", state.playing);
  const locked = !data.connected || state.teaching || state.playing;
  cards.forEach((entry, index) => {
    const axis = data.axes[index];
    entry.card.classList.toggle("offline", !data.connected);
    entry.slider.disabled = locked;
    entry.target.disabled = locked;
    entry.card.querySelectorAll(".step-btn").forEach((button) => {
      button.disabled = locked;
    });

    if (!dragging[index]) {
      entry.slider.value = String(axis.pulse);
      paintPulse(index, axis.pulse);
    }

    if (index === 5) {
      const opening = Math.round((axis.opening ?? 0) * 100);
      entry.deg.textContent = `开度 ${opening}%`;
    } else {
      entry.deg.textContent = axis.ok || !data.connected
        ? `${axis.angle >= 0 ? "+" : ""}${axis.angle.toFixed(1)}°`
        : "—";
    }
    entry.deg.classList.toggle("stale", data.connected && !axis.ok);
  });

  setStatus(data.connected, data.connected ? `${data.port} · 已连接` : "未连接");
  $("#fpsChip").innerHTML = `<b>${data.fps.toFixed(0)}</b> FPS`;
  $("#latChip").textContent = `回读 ${data.latency_ms.toFixed(0)} ms · ${(data.poll_hz || 0).toFixed(0)} Hz`;
  $("#liveChip").innerHTML = state.playing
    ? "<i></i>示教复现"
    : state.teaching
      ? "<i></i>拖动跟随"
      : data.connected ? "<i></i>仿真跟随" : "<i></i>离线预览";
  $("#liveChip").style.opacity = (data.connected || state.teaching || state.playing) ? "1" : "0.55";

  const teachButton = $("#teachBtn");
  teachButton.disabled = !data.connected || state.playing;
  teachButton.classList.toggle("locked", state.teaching);
  $("#teachBtnText").textContent = state.teaching ? "锁定姿态" : "拖动示教";

  const replayButton = $("#replayBtn");
  replayButton.classList.toggle("on", state.playing);
  replayButton.disabled = state.playing
    ? false
    : (!data.connected || !state.hasRecording || state.teaching);
  $("#replayBtnText").textContent = state.playing ? "停止复现" : "复现示教";
  $("#replaySpeed").disabled = state.playing;
  $("#saveHomeBtn").disabled = !data.connected;

  let hint;
  if (state.teaching) {
    hint = `录制中 · ${state.recordCount} 点 / ${state.recordSeconds.toFixed(1)} 秒 · 完成后点「锁定姿态」`;
  } else if (state.playing) {
    hint = "正在复现上次示教 · 点「停止复现」或 Esc 停止";
  } else if (state.hasRecording) {
    hint = `上次示教 ${state.savedSeconds.toFixed(1)} 秒 / ${state.savedPoints} 点 · 可复现`;
  } else {
    hint = "卸力后手拉真机，仿真实时跟随；锁定后可复现";
  }
  $("#teachHint").textContent = hint;

  const closedLoopOn = Boolean(data.settings && data.settings.closed_loop);
  const closedLoopBtn = $("#closedLoopBtn");
  closedLoopBtn.classList.toggle("on", closedLoopOn);
  closedLoopBtn.title = closedLoopOn
    ? "闭环校正已开启：到位后回读角度，用残差补偿目标"
    : "闭环校正已关闭：只下发目标，不做误差补偿";

  const button = $("#connectBtn");
  if (!connecting) {
    button.textContent = data.connected ? "断开" : "连接";
    button.classList.toggle("on", data.connected);
  }

  renderLog(data.log || []);

  if (data.error && data.error !== lastError) {
    toast(data.error, "error", 5200);
    lastError = data.error;
  } else if (!data.error) {
    lastError = "";
  }
  state.lastState = data;
}

function setStatus(online, text) {
  document.body.classList.toggle("online", online);
  $("#statusText").textContent = text;
  if (!online) {
    $("#fpsChip").innerHTML = "<b>—</b> FPS";
    $("#latChip").textContent = "回读 — ms";
  }
}

let logSignature = "";
function renderLog(lines) {
  const box = $("#log");
  const signature = lines.map((line) => line.t + line.text + line.level).join("\n");
  if (signature === logSignature) return;
  logSignature = signature;
  const nearBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
  box.innerHTML = lines.map((line) =>
    `<div class="log-line ${line.level}"><time>${line.t}</time><span class="msg">${escapeHtml(line.text)}</span></div>`
  ).join("");
  if (nearBottom) box.scrollTop = box.scrollHeight;
}

function escapeHtml(text) {
  return String(text).replace(/[&<>"']/g, (ch) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
  }[ch]));
}

/* ------------------------------------------------------------------ ports */
async function loadPorts() {
  try {
    const data = await api("/api/ports");
    const select = $("#portSelect");
    const current = select.value || data.preferred || state.port;
    select.innerHTML = "";
    if (!data.ports.length) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = "未发现串口";
      select.appendChild(option);
      return;
    }
    data.ports.forEach((port) => {
      const option = document.createElement("option");
      option.value = port.device;
      option.textContent = port.description
        ? `${port.device} · ${port.description.replace(/\s*\(COM\d+\)$/, "")}`
        : port.device;
      option.title = port.description || port.device;
      select.appendChild(option);
    });
    if (current && data.ports.some((port) => port.device === current)) {
      select.value = current;
    } else if (data.ports.some((port) => port.device === "COM13")) {
      select.value = "COM13";
    }
  } catch (error) {
    toast(error.message, "error");
  }
}

/* -------------------------------------------------------------- connection */
async function toggleConnection() {
  const button = $("#connectBtn");
  if (state.connected) {
    button.textContent = "断开中…";
    button.disabled = true;
    try {
      await api("/api/disconnect", {});
    } catch (error) {
      toast(error.message, "error");
    }
    button.disabled = false;
    setTimeout(poll, 250);
    return;
  }

  const port = $("#portSelect").value;
  if (!port) {
    toast("没有可选串口，请检查 USB 连接", "warn");
    return;
  }
  connecting = true;
  button.disabled = true;
  button.textContent = "连接中…";
  try {
    await api("/api/connect", { port });
    toast(`正在连接 ${port}…`);
  } catch (error) {
    toast(error.message, "error");
  }
  setTimeout(() => {
    connecting = false;
    button.disabled = false;
  }, 2200);
  setTimeout(poll, 1200);
}

/* ------------------------------------------------------------------ toast */
function toast(message, level = "info", timeout = 3600) {
  const box = document.createElement("div");
  box.className = `toast ${level}`;
  box.textContent = message;
  $("#toasts").appendChild(box);
  setTimeout(() => {
    box.classList.add("out");
    setTimeout(() => box.remove(), 260);
  }, timeout);
}

/* ---------------------------------------------------------------- actions */
async function stopAll() {
  try {
    await api("/api/stop", {});
    toast(state.teaching
      ? "示教结束：已按当前位置上锁并急停"
      : "已发送急停 $DST!", "warn");
  } catch (error) {
    toast(error.message, "error");
  }
}

async function homePose() {
  if (!state.connected) return;
  if (!confirm("将六个轴移动到已保存的默认姿态（蜷缩姿态），确认周围无遮挡？")) return;
  try {
    await api("/api/home", {});
    toast("正在回到默认姿态");
  } catch (error) {
    toast(error.message, "error");
  }
}

async function saveHomePose() {
  if (!state.connected) return;
  if (!confirm("把当前六轴位置保存为默认姿态？以后「回默认姿态」会回到这个姿势。")) return;
  try {
    await api("/api/home/save", {});
    toast("已保存当前姿态为默认");
    setTimeout(poll, 500);
  } catch (error) {
    toast(error.message, "error");
  }
}

async function onReplayClick() {
  if (state.playing) {
    try {
      await api("/api/teach/replay/stop", {});
      toast("正在停止复现", "warn");
      setTimeout(poll, 250);
    } catch (error) {
      toast(error.message, "error");
    }
    return;
  }
  if (!state.connected) {
    toast("请先连接真机", "warn");
    return;
  }
  if (state.teaching) {
    toast("示教中请先点「锁定姿态」", "warn");
    return;
  }
  if (!state.hasRecording) {
    toast("还没有示教记录：先拖动示教一次", "warn");
    return;
  }
  const speed = Number($("#replaySpeed").value) || 1;
  if (!confirm(`将先回到示教起点，再按 ${speed}× 复现（${state.savedSeconds.toFixed(1)} 秒 / ${state.savedPoints} 点），确认机械臂周围净空？`)) return;
  try {
    await api("/api/teach/replay", { speed });
    toast("开始复现示教", "info", 3800);
    setTimeout(poll, 500);
  } catch (error) {
    toast(error.message, "error");
  }
}

/* ---------------------------------------------------------- closed loop */
async function toggleClosedLoop() {
  const enabled = !(state.settings && state.settings.closed_loop);
  try {
    await api("/api/settings", { settings: { closed_loop: enabled } });
    toast(enabled
      ? "闭环校正已开启：夹爪/底座到位后会按回读误差补偿"
      : "闭环校正已关闭", enabled ? "info" : "warn", 3800);
    setTimeout(poll, 150);
  } catch (error) {
    toast(error.message, "error");
  }
}

/* ------------------------------------------------------------ drag teach */
async function setTeaching(enabled) {
  if (!state.connected) {
    toast("请先连接真机", "warn");
    return;
  }
  try {
    await api("/api/teach", { enabled });
    toast(enabled
      ? "六轴已卸力，现在可以手拉机械臂"
      : "正在按当前位置锁定姿态", enabled ? "warn" : "info", 4200);
  } catch (error) {
    toast(error.message, "error");
  }
  setTimeout(poll, 350);
}

function onTeachClick() {
  if (state.teaching) {
    setTeaching(false);
    return;
  }
  if (!state.connected) {
    toast("请先连接真机", "warn");
    return;
  }
  $("#teachDialog").showModal();
}

/* ---------------------------------------------------------------- mapping */
function openMapping() {
  const settings = state.settings;
  if (!settings) return;
  const rows = $("#mapRows");
  rows.innerHTML = AXES.map((axis) => {
    const values = settings.axes[axis.id];
    return `
      <div class="map-row">
        <span class="axis-tag">${axis.id} ${axis.name}</span>
        <select data-axis="${axis.id}" data-key="sign">
          <option value="1" ${values.sign > 0 ? "selected" : ""}>正 +</option>
          <option value="-1" ${values.sign < 0 ? "selected" : ""}>反 −</option>
        </select>
        <input type="number" min="500" max="2500" step="1" data-axis="${axis.id}" data-key="zero" value="${values.zero}">
        <input type="number" min="0.5" max="50" step="0.01" data-axis="${axis.id}" data-key="ppd" value="${values.ppd}">
      </div>`;
  }).join("");
  $("#jawOpen").value = settings.jaw.open;
  $("#jawClosed").value = settings.jaw.closed;
  $("#jawMax").value = settings.jaw.max_deg;
  $("#mapDialog").showModal();
}

async function saveMapping(event) {
  event.preventDefault();
  const axes = {};
  document.querySelectorAll("#mapRows [data-axis]").forEach((input) => {
    const axis = input.dataset.axis;
    const key = input.dataset.key;
    axes[axis] ??= {};
    axes[axis][key] = Number(input.value);
  });
  const settings = {
    axes,
    jaw: {
      open: Number($("#jawOpen").value),
      closed: Number($("#jawClosed").value),
      max_deg: Number($("#jawMax").value),
    },
  };
  try {
    await api("/api/settings", { settings });
    toast("映射已保存");
    $("#mapDialog").close();
    setTimeout(poll, 200);
  } catch (error) {
    toast(error.message, "error");
  }
}

/* ------------------------------------------------------------------ views */
async function setView(name, button) {
  document.querySelectorAll(".view-switch button").forEach((item) => {
    item.classList.toggle("active", item === button);
  });
  try {
    await api("/api/view", { view: name });
  } catch (error) {
    toast(error.message, "error");
  }
}

/* ------------------------------------------------------------------- init */
function init() {
  buildCards();

  $("#connectBtn").addEventListener("click", toggleConnection);
  $("#refreshBtn").addEventListener("click", loadPorts);
  $("#stopBtn").addEventListener("click", stopAll);
  $("#homeBtn").addEventListener("click", homePose);
  $("#mapBtn").addEventListener("click", openMapping);
  $("#mapSave").addEventListener("click", saveMapping);
  $("#teachBtn").addEventListener("click", onTeachClick);
  $("#closedLoopBtn").addEventListener("click", toggleClosedLoop);
  $("#saveHomeBtn").addEventListener("click", saveHomePose);
  $("#replayBtn").addEventListener("click", onReplayClick);
  $("#teachDialog").addEventListener("close", () => {
    const dialog = $("#teachDialog");
    if (dialog.returnValue === "go") setTeaching(true);
    dialog.returnValue = "";
  });

  document.querySelectorAll(".view-switch button").forEach((button) => {
    button.addEventListener("click", () => setView(button.dataset.view, button));
  });

  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && !$("#mapDialog").open && !$("#teachDialog").open) {
      event.preventDefault();
      stopAll();
    }
  });

  window.addEventListener("pointerup", () => {
    dragging.fill(false);
    cards.forEach((entry) => entry.card.classList.remove("active"));
  });

  setInterval(poll, 80);
  setInterval(() => {
    $("#clock").textContent = new Date().toLocaleTimeString("zh-CN", { hour12: false });
  }, 1000);

  loadPorts().then(poll);
}

document.addEventListener("DOMContentLoaded", init);
