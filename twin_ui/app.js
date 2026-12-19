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

// The IP2 launcher uses a dedicated port. No serial commands on selection.
// Only use the saved default for an idle, eligible recording. The server
// checks firmware and validates the path again before any return motion.
let replayChosen = false;
let replayInitialized = false;
function renderReplayMode() {
  const mode = $("#replaySpeed");
  const stream = mode.value === "stream";
  const native = mode.value === "native";
  const smooth = mode.value === "smooth";
  const board = smooth || mode.value === "ip1";
  $("#replayBtnText").textContent = state.playing ? "停止复现" : stream ? "平滑复现" : native ? "长段复现" : smooth ? "柔顺复现" : board ? "板上复现" : "电脑复现";
  mode.disabled = state.playing;
  const tier = $("#streamTier");
  if (tier) { tier.hidden = !stream; tier.disabled = state.playing; }
  mode.title = stream ? "平滑连续：弧长圆滑路径 + S 曲线起停 + 分块严格首尾相接下发，参数档可调，舵机变差时降档。" : native ? "电脑定时下发较长的位置指令，运行中分轴读取，仅供空载对照。" : smooth ? "IP2 柔顺插补，缩短首尾等待，保留中间停留。需先确认路径。" : board ? "STM32 板上插补，速度上限 0.5×，最多 192 点" : "电脑分段下发，速度上限 " + mode.value + "×";
}
function updateReplayMode(data) {
  const mode = $("#replaySpeed");
  const preferSmooth = data.smooth_profile === true && data.ip_version === 2;
  const longOption = mode.querySelector('option[value="native"]');
  if (longOption) {
    longOption.hidden = !data.native_profile;
    longOption.disabled = !data.native_profile || !preferSmooth;
  }
  const opt = mode.querySelector('option[value="smooth"]');
  if (opt) {
    opt.hidden = !data.smooth_profile;
    opt.disabled = !preferSmooth;
  }
  const streamOption = mode.querySelector('option[value="stream"]');
  if (streamOption) {
    streamOption.hidden = !data.stream_profile;
    streamOption.disabled = !data.stream_profile;
  }
  if (!data.connected && !state.playing) {
    replayInitialized = false;
    if (["native","smooth"].includes(mode.value)) {mode.value = "ip1"; replayChosen = false;}
  }
  if (!replayInitialized && !replayChosen && data.connected && !state.playing && !state.teaching &&
      (!data.smooth_profile || data.ip_version)) {
    replayInitialized = true;
    const version = [...(data.log || [])].reverse().find(row =>
      /已识别 IP|未检测到 IP|握手 AAA|已断开串口/.test(row.text));
    if (data.stream_profile && streamOption) mode.value = "stream";
    else if (preferSmooth && state.savedPoints <= 192 && opt) mode.value = "smooth";
    else if ((data.ip_version || (location.port === "8766" && version?.text.includes("已识别 IP2 板上插补固件"))) &&
        state.savedPoints <= 192) mode.value = "ip1";
  }
  renderReplayMode();
  const summary = $("#replaySummary");
  if (!summary) return;
  const last = data.endpoint ? {text:data.endpoint} : [...(data.log || [])].reverse().find(row =>
    /^(示教复现完成|终点偏差超限|已停止复现|已断开串口|STM32 插补 ·|连贯复现 ·|平滑连续)/.test(row.text));
  if (data.endpoint?.startsWith("复现中止") && state.connected && !state.playing && !state.teaching) {
    summary.hidden = false;
    summary.style.color = "#ffbc75";
    summary.textContent = data.endpoint;
    return;
  }
  const errors = [...(last?.text || "").matchAll(/(00[0-5])=([+-]\d+)/g)];
  summary.hidden = !state.connected || state.teaching || state.playing || errors.length !== 6;
  if (summary.hidden) return;
  const report = "上次复现终点 · 实测减目标 (P)　" +
    errors.map(([,id,e]) => AXES[Number(id)].name + " " + e).join("　");
  if (summary.textContent !== report) summary.textContent = report;
  summary.style.color = (last.text.startsWith("终点偏差超限") || Math.abs(Number(errors[5][2])) >= 20) ? "#ffbc75" : "#b2c9de";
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
  const visionBusy = Boolean(state.visionBusy);
  const locked = !data.connected || state.teaching || state.playing || visionBusy;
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
  $("#liveChip").innerHTML = state.simulating ? "<i></i>仅仿真 · 不下发" : state.playing
    ? "<i></i>示教复现"
    : state.teaching
      ? "<i></i>拖动跟随"
      : data.connected ? "<i></i>仿真跟随" : "<i></i>离线预览";
  if (state.playing && Number.isFinite(data.run_left)) {
    $("#liveChip").textContent = data.run_left > 0
      ? (data.native_active ? "电脑长段 · 约剩 " : "板上执行 · 约剩 ") + data.run_left.toFixed(1) + " 秒" : "等待完成与终点回读";
  }
  $("#liveChip").style.opacity = (data.connected || state.teaching || state.playing) ? "1" : "0.55";

  const teachButton = $("#teachBtn");
  teachButton.disabled = !data.connected || state.playing || visionBusy;
  teachButton.classList.toggle("locked", state.teaching);
  $("#teachBtnText").textContent = state.teaching ? "锁定姿态" : "拖动示教";

  const replayButton = $("#replayBtn");
  replayButton.classList.toggle("on", state.playing);
  replayButton.disabled = state.playing
    ? false
    : (!data.connected || !state.hasRecording || state.teaching || visionBusy || !!data.low_warning);
  updateReplayMode(data);
  $("#saveHomeBtn").disabled = !data.connected || visionBusy;
  $("#homeBtn").disabled = visionBusy || state.playing;

  let hint;
  if (state.teaching) {
    hint = `录制中 · ${state.recordCount} 点 / ${state.recordSeconds.toFixed(1)} 秒 · 完成后点「锁定姿态」`;
  } else if (state.playing) {
    hint = "连贯复现中 · 按 Esc 停止 · 完成后查看日志中的六轴偏差";
  } else if (state.hasRecording) {
    hint = `上次示教 ${state.savedSeconds.toFixed(1)} 秒 / ${state.savedPoints} 点 · 可复现`;
  } else {
    hint = "卸力后手拉真机，仿真实时跟随；锁定后可复现";
  }
  $("#teachHint").textContent = data.board_target ? "STM32 插补中 · 画面为计划目标，结束后回读 · Esc 停止" : hint;

  if(!state.playing && !state.teaching && data.low_warning) $("#teachHint").textContent=data.low_warning;
  const hold=$("#holdInfo");
  hold.hidden=!data.hold_info;
  hold.textContent=data.hold_info?.text||"";
  hold.style.color=data.hold_info?.reason?"#ffbd78":"#64dfcc";
  const pitch=$("#holdVerify");
  pitch.hidden=hold.hidden;
  pitch.textContent=hold.textContent;
  pitch.style.color=hold.style.color;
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
  const modeValue = $("#replaySpeed").value;
  const stream = modeValue === "stream";
  const native = modeValue === "native";
  const smooth = modeValue === "smooth";
  const board = smooth || modeValue === "ip1";
  const tier = ($("#streamTier") && $("#streamTier").value) || "standard";
  if ((board || native) && state.savedPoints > 192) {
    toast("板上插补最多 192 点。请分段示教或手动选择电脑模式。", "warn");
    return;
  }
  const speed = (board || native) ? .5 : Number(modeValue) || 1;
  if (stream && !confirm(`平滑连续复现（${({standard:"标准档", degraded:"降档", fragile:"脆弱档"})[tier] || tier}）将先直达示教起点，短暂停留后按圆滑路径连续复现：去除手抖折角（最多偏离示教轨迹约 3 P），S 曲线起停，指令同轴严格首尾相接不打断舵机。请确认空载、回起点和全程净空、手已移开且可随时断电。执行中可按 Esc 停止。`)) return;
  if (smooth && !confirm("将先直达示教起点，再运行 IP2 柔顺插补。首尾空等缩短至最多约 0.5 秒，运动可能比原先更早开始。保留中途停留，局部调整关节轨迹。请确认空载、回起点和全程净空、手已移开且可随时断电。执行中显示计划位置，可按 Esc 停止。")) return;
  if (native && !confirm("仅做空载对照。电脑先将机械臂移到示教起点，再按较长的舵机指令复现，首尾等待缩短，夹爪仍会开合。此模式不使用板上心跳，电脑断联时已发动作仍可能继续。请确认夹爪空载、全程与桌面和障碍物有间隙、手已移开，能够随时切断动力。确认后开始。")) return;
  if (!stream && !native && !smooth && !confirm(`${board ? "STM32 板上插补（需 IP1 或 IP2 固件，执行时显示计划位置）。" : "电脑分段复现（未启用板上插补）。"}将先直达示教起点，再连贯复现 ${state.savedPoints} 点。速度上限 ${speed}×，预计至少 ${(state.savedSeconds/speed).toFixed(1)} 秒，另计回位和限速。请确认空载、回起点和复现全程净空、手已移开且可随时断电。`)) return;
  try {
    if (stream) await api("/api/teach/stream", {confirmed: true, tier});
    else if (native) await api("/api/teach/native", {confirmed:true, unloaded:true});
    else if (smooth) await api("/api/teach/smooth", {confirmed: true});
    else if (board) await api("/api/teach/board", {confirmed: true});
    else await api("/api/teach/replay", { speed, confirmed: true });
    toast(stream ? "已请求平滑连续复现，请查看运行日志" : native ? "已请求电脑长段对照，观察运行日志" : smooth ? "已请求 IP2 柔顺插补，请查看运行日志" : board ? "已请求 STM32 板上插补，请查看运行日志" : "已请求电脑分段复现，请查看运行日志", "info", 3800);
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
      ? "已提交卸力请求。扶稳大臂，等示教状态出现后再摆臂。"
      : "正在按当前位置锁定姿态。", enabled ? "warn" : "info", 4200);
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
  $("#replaySpeed").addEventListener("change", () => {
    replayChosen = true;
    renderReplayMode();
  });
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
