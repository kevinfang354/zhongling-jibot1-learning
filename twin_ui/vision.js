/* Camera workspace: four-point positioning plus one taught route template. */
{
  const el = (id) => document.getElementById(id);
  const canvas = el("visionCanvas");
  const ctx = canvas.getContext("2d");
  const liveCheck=LivePair.create();
  let observed=null;
  function clearFeed(){
    observed=null;liveCheck.reset();photo?.close();photo=null;frameId=null;
    canvas.hidden=true;el("cameraPlaceholder").hidden=false;
    el("visionTarget").textContent="等待实时画面";
  }
  setInterval(()=>{
    if(visible&&photo&&(!LivePair.fresh(observed)||document.hidden)){LivePair.manual.lose();clearFeed();}
  },80);
  const colors = { 红色: "#ff777b", 黄色: "#fae067", 绿色: "#80f4b7", 蓝色: "#82c4ff" };
  let visible = false;
  let data = null;
  let photo = null;
  let frameId = null;
  let corners = null;
  let pending = false;
  let detectingBoard = false;
  let showGrid = false;
  let cameraExpanded = false;
  let deepseekPending = false;
  let preview = null;
  let lastBoardDimensions = null;
  let lastPointSummary = "";
  let lastCellList = "";
  let vlmPending = false;
  let vlmProposal = null;

  function cellGrid(cell) {
    if (!/^[A-P](?:[1-9]|1[0-6])$/.test(cell)) return null;
    return [cell.charCodeAt(0) - 65 + 0.5, Number(cell.slice(1)) - 0.5];
  }

  function targetMatches(route) {
    const target = data?.target;
    if (!route || !target) return false;
    return target.cell === route.cell
      && Math.abs(target.grid[0] - route.grid[0]) <= 0.12
      && Math.abs(target.grid[1] - route.grid[1]) <= 0.12;
  }

  function suggestCalibrationCells(board) {
    // This desk's camera shows the arm on the top edge of the board.
    const { columns, rows } = board;
    const left = Math.max(1, Math.round(columns / 3));
    let right = Math.min(columns, Math.max(left + 2, columns + 1 - left));
    const near = Math.max(1, Math.round(rows / 4));
    const far = Math.min(rows, Math.max(near + 2, Math.round(rows / 2)));
    if (Math.hypot(right - left, far - near) < 3 && right < columns) right++;
    const name = (column, row) => String.fromCharCode(64 + column) + row;
    return [name(left, near), name(right, near), name(left, far), name(right, far)];
  }

  function updateRecommendation(calibration) {
    const field = el("teachCell");
    if (!data.board) {
      el("sparseRecommendation").textContent = "";
      return;
    }
    const proposed = suggestCalibrationCells(data.board);
    if (calibration.cells.some((cell) => !proposed.includes(cell))) {
      el("sparseRecommendation").textContent = "当前已有其他采点，保留已记录的格子。";
      return;
    }
    const unsaved = proposed.find((cell) => !(data.placement_ok ? calibration.cells : data.anchors_here).includes(cell));
    const next = unsaved ?? calibration.retake?.[0];
    if (data.anchor_result?.result==="saved" && field.value===data.anchor_result.cell && unsaved && !data.anchors_here.includes(unsaved) && field.dataset.advanced!==data.anchor_result.message+data.anchors_here.length) { field.dataset.advanced=data.anchor_result.message+data.anchors_here.length; field.value=unsaved; }
    const message = unsaved ? `建议 ${proposed.join(" → ")}。下一点 ${unsaved}`
      : next ? `请重采 ${calibration.retake.join("、")}。`
        : calibration.passed ? "四点拟合通过。"
          : "四点都有记录，请按下方残差提示调整。";
    if (el("sparseRecommendation").textContent !== message) el("sparseRecommendation").textContent = message;
    if (next && !field.value.trim()) {
      field.value = next;
    }
  }

  function renderPoints(calibration) {
    const planned = data.board ? suggestCalibrationCells(data.board) : [];
    const cells = [...new Set([...calibration.cells, ...planned])].slice(0, 4);
    const retake = calibration.retake ?? [];
    const issues = calibration.issues ?? [];
    const samples = calibration.samples ?? {};
    const residuals = calibration.residuals ?? {};
    const signature = JSON.stringify([data.anchors_here,data.placement_ok,cells, retake, issues, residuals, calibration.confirmed_at,
      data.busy, pending, data.board?.vertices]);
    if (signature === lastPointSummary) return;
    lastPointSummary = signature;
    const points = el("sparsePoints");
    points.replaceChildren();
    for (const cell of cells) {
      const saved = calibration.cells.includes(cell);
      const fix = retake.includes(cell);
      const point = document.createElement("button");
      point.type = "button";
      point.className = `btn ghost calibration-point ${fix ? "retake" : saved ? "saved" : ""}`;
      point.disabled = data.busy || pending || !data.board;
      const title = document.createElement("strong");
      title.textContent = cell;
      const caption = document.createElement("span");
      caption.textContent = saved && !data.placement_ok && !data.anchors_here.includes(cell) ? "历史点" : fix ? "待重采" : saved ? (calibration.confirmed_at ? "已保存" : "已记录") : "待采";
      point.append(title, caption);
      const detail = samples[cell];
      const residual = residuals[cell];
      if (residual) {
        const mark = document.createElement("small");
        mark.textContent = `偏 ${residual.mm} mm`;
        point.append(mark);
      }
      if (detail) {
        const timestamp = detail.saved_at ? new Date(detail.saved_at).toLocaleTimeString("zh-CN") : "";
        point.title = [timestamp, detail.xyz.map((n) => n.toFixed(1)).join(", ") + " mm（模型）",
          `俯角 ${detail.pitch.toFixed(1)}°`,
          detail.pulses ? "P " + detail.pulses.join("/") : ""].filter(Boolean).join(" · ");
      }
      point.onclick = () => {
        el("teachCell").value = cell;
        render();
      };
      points.append(point);
    }
    const list = el("sparseIssues");
    list.replaceChildren();
    for (const message of issues) {
      const li = document.createElement("li");
      li.textContent = message;
      list.append(li);
    }
    list.hidden = !issues.length;
  }

  function tab(show) {
    visible = show;
    const stage = el("modelStage");
    const holder = show ? el("visionModel") : el("twinWorkspace");
    if (stage.parentElement !== holder) holder.prepend(stage);
    el("visionWorkspace").hidden = !show;
    el("twinWorkspace").hidden = show;
    for (const [id, active] of [["visionTab", show], ["twinTab", !show]]) {
      el(id).classList.toggle("active", active);
      el(id).setAttribute("aria-pressed", String(active));
    }
    if (!show) {
      corners = null;
      canvas.classList.remove("selecting");
      expandCamera(false);
    }
  }

  function expandCamera(expand) {
    cameraExpanded = expand;
    el("visionStage").classList.toggle("is-expanded", expand);
    el("visionWorkspace").classList.toggle("camera-expanded", expand);
    el("cameraExpand").textContent = expand ? "收回小窗" : "放大";
    el("cameraExpand").setAttribute("aria-pressed", String(expand));
  }

  function dims() {
    const columns = el("boardColumns").valueAsNumber;
    const rows = el("boardRows").valueAsNumber;
    if (![columns, rows].every((n) => Number.isInteger(n) && n >= 4 && n <= 16)) {
      throw new Error("横格和纵格都应在 4–16 之间。");
    }
    return { columns, rows };
  }

  async function change(action, body, text = "") {
    if (pending) return false;
    pending = true;
    render();
    try {
      await api(action === "lock" ? "/api/teach" : "/api/vision/" + action, body);
      if (text) toast(text);
      return true;
    } catch (error) {
      toast(error.message, "error", 5200);
      return false;
    } finally {
      pending = false;
      render();
    }
  }

  async function board(points = null) {
    detectingBoard = points === null;
    try {
      const ok = await change("board", { ...dims(), pixels: points });
      if (ok) {
        el("teachCell").value = "";
        if (points) expandCamera(false);
      }
    } catch (error) {
      toast(error.message, "error");
    } finally {
      detectingBoard = false;
      render();
    }
  }

  function polygon(points, stroke, width, fill = null) {
    if (!points.length) return;
    ctx.beginPath();
    ctx.moveTo(...points[0]);
    for (const point of points.slice(1)) ctx.lineTo(...point);
    if (points.length > 2) ctx.closePath();
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    ctx.strokeStyle = stroke;
    ctx.lineWidth = width;
    ctx.stroke();
  }

  function cellQuad(grid, x, y) {
    return [grid[y][x], grid[y][x + 1], grid[y + 1][x + 1], grid[y + 1][x]];
  }

  function inQuad(q, x, y) {
    return q.every(([ax, ay], i) => {
      const [bx, by] = q[(i + 1) % 4];
      return (bx - ax) * (y - ay) - (by - ay) * (x - ax) >= 0;
    });
  }

  function draw() {
    const ready = Boolean(photo && data?.size);
    canvas.hidden = !ready;
    el("cameraPlaceholder").hidden = ready;
    if (!ready) return;
    const [w, h] = data.size;
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx.drawImage(photo, 0, 0, w, h);
    ctx.font = "bold 12px sans-serif";
    if (!corners && data.board && data.verified && !data.busy) {
      polygon(data.board.vertices, "#55e8d5bd", 1.5);
      if (data.target && LivePair.fresh(observed) && observed.cell===data.target.cell) {
        const [tx,ty]=cellGrid(data.target.cell);
        polygon(cellQuad(data.board.grid,tx-.5,ty-.5),"#ffffff",1.3);
        const [u,v]=data.target.center;
        ctx.fillStyle="#fff";
        ctx.fillText(data.target.cell,u+21,v+4);
      }
      const { columns, rows, grid } = data.board;
      if (showGrid) {
        for (let x = 0; x <= columns; x++) polygon([grid[0][x], grid[rows][x]], "#93f7d590", 1);
        for (let y = 0; y <= rows; y++) polygon([grid[y][0], grid[y][columns]], "#93f7d590", 1);
      }
      const calibrated = data.sparse?.cells ?? [];
      if (calibrated.length) {
        ctx.save();
        ctx.setLineDash([4, 3]);
        for (const cell of calibrated) {
          const point = cellGrid(cell);
          if (!point || point[0] < 0.5 || point[1] < 0.5
              || point[0] > columns - 0.5 || point[1] > rows - 0.5) continue;
          polygon(cellQuad(grid, point[0] - 0.5, point[1] - 0.5), "#ffc94aaa", 1.2, "#ffc94a12");
        }
        ctx.restore();
      }
      const selected = el("teachCell").value.trim().toUpperCase();
      const selectedPoint = cellGrid(selected);
      if (selectedPoint) {
        const x = selectedPoint[0] - 0.5;
        const y = selectedPoint[1] - 0.5;
        if (x < columns && y < rows) {
          const quad = cellQuad(grid, x, y);
          polygon(quad, "#8af5cd", 1.5);
          ctx.fillStyle = "#e4fff4";
          ctx.fillText(selected, quad[0][0] + 3, quad[0][1] + 12);
        }
      }
    }
    if (corners) {
      polygon(corners, "#73f7bf", 2);
      for (let i = 0; i < corners.length; i++) {
        const [x, y] = corners[i];
        ctx.fillStyle = "#73f7bf";
        ctx.fillRect(x - 3, y - 3, 6, 6);
        ctx.fillText(String(i + 1), x + 6, y);
      }
      return;
    }
    LivePair.draw(ctx,observed);
    el("visionTarget").textContent=(data.busy?"任务中 · ":"")+LivePair.text(observed);
  }

  function renderPlan() {
    const box = el("routePlanSummary");
    if (!preview) {
      box.textContent = "先放好方块，点「定位预览」。系统会显示平移后的抓取点、使用的模板和预计时间。";
      return;
    }
    const p = preview;
    const signed = (n) => (Number(n) >= 0 ? "+" : "") + Number(n).toFixed(1);
    box.innerHTML =
      `<b>${p.cell}</b> · 模板 <b>${p.template_cell}</b> · 路线终点 X ${p.pick[0]} / Y ${p.pick[1]} / Z ${p.pick[2]} mm<br>`
      + `四点平移 Δ ${p.delta.map(signed).join(" / ")} mm · 俯角 Δ ${signed(p.pitch_delta)}° · 预抓取点距目标 ${p.standoff_mm} mm<br>`
      + `试悬停约 ${p.hover_seconds} 秒；抓取并回起点约 ${p.pick_seconds} 秒 · 路线求解误差 ${p.max_error_mm} mm / ${p.max_pitch_error}°`;
  }

  function render() {
    if (!data) return;
    const busy = Boolean(data.busy || pending || data.simulating);
    const picked = data.target;
    const left = suggestCalibrationCells(data.board || {columns:9, rows:12}).filter(c=>!data.anchors_here.includes(c));
    el("targetDetail").textContent = !data.frame ? "等待相机" : !data.verified ? "等待棋盘核对"
      : picked ? data.color+" · "+picked.cell+"  /  格坐标 "+picked.grid.map(x=>x.toFixed(2)).join("，")+(data.stable?" · 稳定":" · 观察中")
      : "棋盘已核对 · 等待"+data.color+"方块";
    el("placementStatus").dataset.ok=String(data.placement_ok);
    const drift=data.drift_px>3 ? "旧角点最大位移 "+data.drift_px+" px。" : "";
    el("placementStatus").textContent = data.placement_ok ? "四点已核实 · 先仿真，再试悬停"
      : !data.board ? "请保持棋盘四边可见。" : drift+"底座相对位置待核实，当前仅可预览。"
        +(data.can_reuse?"确认未移动后可复用。":"本次已采 "+data.anchors_here.length+"/4"+(left.length?" · 建议 "+left[0]:"，请保存四点。"));
    el("reusePlacement").hidden = !data.can_reuse || data.placement_ok;
    el("reusePlacement").disabled = busy || state.teaching || state.playing;
    el("markPick").disabled=!data.record_route || !state.teaching || pending;
    el("markPick").textContent=data.record_route && data.mark_ms ? "已标记 "+(data.mark_ms/1000).toFixed(2)+" s · 重标" : "标记夹取点";
    el("goTeach").disabled = !data.board || busy;
    document.querySelector(".stage-note").textContent=data.simulating ? "仿真试播 · 不发送任何动作" :
      data.board && !data.placement_ok ? "历史标定 · 方块位置仅作示意" : "真机姿态 → MuJoCo 实时映射";
    const { target, stable, cells } = data;
    const calibration = data.sparse ?? {
      cells: [], passed: false, error: null, pitch_error: null, reason: "", retake: [], residuals: {},
    };
    updateRecommendation(calibration);
    renderPoints(calibration);
    const cell = el("teachCell").value.trim().toUpperCase();
    const ready = Boolean(data.frame);
    const count = data.boxes[data.color]?.length ?? 0;
    el("cameraStatus").textContent = data.camera !== null && !ready ? "相机暂时没有新画面" : data.message;
    el("visionTarget").textContent = !ready ? "等待画面" : data.busy ? "任务进行中" : target
      ? `${data.color} · ${target.cell} · ${stable ? "已稳定" : "等待稳定"}`
      : count > 1 ? `找到 ${count} 个${data.color}方块` : "等待目标";
    el("boardStatus").textContent = detectingBoard ? "正在从实时画面识别棋盘…" : corners
      ? `已点 ${corners.length}/4。顺序为左上、右上、右下、左下。`
      : (data.board_status || (data.board ? `已登记 ${data.board.columns} × ${data.board.rows} 棋盘`
        : "按实际方格数填写。自动识别失败时，可手动选四角。"));
    el("visionGuide").textContent = corners
      ? `已点 ${corners.length}/4。请按左上、右上、右下、左下，点黑白棋格的外角。`
      : "左上为 A1。黄色虚线是四点标定的可用区域；抓取时路线会按目标位置平移。";
    el("savedCells").textContent = cells.length
      ? `已教路线：${cells.join("、")}。模板会自动挑最贴合的一条，可在下方指定。`
      : "已教路线：无。先在 ② 里教一条。";
    el("visionTask").textContent = data.task || "";

    if (data.board) {
      const key = `${data.board.columns}x${data.board.rows}`;
      if (key !== lastBoardDimensions) {
        el("boardColumns").value = data.board.columns;
        el("boardRows").value = data.board.rows;
        lastBoardDimensions = key;
      }
    } else {
      lastBoardDimensions = null;
    }

    const cellKey = cells.join(",");
    if (cellKey !== lastCellList) {
      lastCellList = cellKey;
      const select = el("routeTemplate");
      const chosen = select.value;
      select.innerHTML = ['<option value="">自动择优</option>',
        ...cells.map((value) => `<option value="${value}">${value}</option>`)].join("");
      select.value = cells.includes(chosen) ? chosen : "";
    }

    if (preview && !pending && data.route?.id !== preview.id) {
      preview = null;
    }
    renderPlan();

    el("cameraOpen").disabled = busy || ready;
    el("cameraClose").disabled = busy;
    el("visionColor").disabled = busy;
    el("visionGrid").disabled = busy || !ready || !data.board || Boolean(corners);
    el("visionGrid").textContent = showGrid ? "隐藏格线" : "显示格线";
    el("visionGrid").setAttribute("aria-pressed", String(showGrid));
    el("manualBoard").disabled = el("detectBoard").disabled = busy || !ready;
    el("recordCell").disabled = busy || !ready || !data.board || !cell || !state.connected
      || state.teaching || state.playing;
    el("saveCell").disabled = !(data.record_route && state.teaching) || pending;
    el("sparsePreview").disabled = busy || !ready || !stable || !target || state.teaching || state.playing
      || !calibration.passed || !calibration.confirmed_at || !cells.length;
    const hover = data.hover_ready;
    const planReady = preview && targetMatches(preview) && data.route?.id===preview.id;
    el("sparsePreview").disabled ||= !data.verified;
    el("quickPreview").disabled=el("sparsePreview").disabled;
    el("simOnly").disabled=busy || !planReady || !data.verified || !stable || Boolean(hover) || state.teaching || state.playing;
    el("simOnly").textContent=data.simulating ? "试播中…" : "仅仿真试播";
    el("qualityHint").textContent=preview ?
      "采用 "+preview.template_cell+" · 水平修正 "+preview.xy_adjust.join(" / ")+" mm · 模型终点偏差 "+preview.raw_error_mm+" → "+preview.terminal_mm+" mm，俯角差 "+preview.terminal_deg+"°，预抓取高差 "+preview.vertical_mm+" mm。"
      +(preview.excluded?.filter(x=>x.includes("回撤")).join(" ") || "") : "试播只演示接近路径，方块保持原位。";
    el("sparseHover").title=data.placement_ok ? "确认净空后试悬停" : "需先重新核实棋盘相对底座的位置";
    el("sparseHover").disabled = !(data.placement_ok && planReady && stable && !busy && ready && state.connected
      && !state.teaching && !state.playing);
    el("sparsePick").disabled = !(data.placement_ok && hover && !busy && state.connected && !state.teaching && !state.playing);
    el("routeRelease").disabled = busy || !state.connected || state.teaching || state.playing;
    el("routeRelease").textContent = "张开夹爪";

    const parts = [`已采 ${calibration.cells.length}/4`
      + (calibration.cells.length ? " · " + calibration.cells.join("、") : "")];
    if (calibration.error !== null && calibration.error !== undefined) {
      parts.push(`位置残差 ${calibration.error} mm`);
    }
    if (calibration.pitch_error !== null && calibration.pitch_error !== undefined) {
      parts.push(`俯角残差 ${calibration.pitch_error}°`);
    }
    if (calibration.reason) parts.push(calibration.reason);
    el("sparseStatus").textContent = parts.join("。");
    const result = el("sparseRecordResult");
    result.textContent = data.anchor_result?.message ?? "";
    result.dataset.status = data.anchor_result?.result ?? "";
    el("sparseGuidePose").disabled = busy || !state.connected || state.playing
      || Boolean(data.record_route);
    el("sparseGuidePose").textContent = state.teaching ? "锁定姿态" : "卸力摆臂";
    el("sparseRecord").disabled = !data.verified || busy || !ready || !data.board || !cell || !state.connected
      || state.playing;
    el("sparseRecord").textContent = cell
      ? `${calibration.cells.includes(cell) ? "重采" : "记录"} ${cell}` : "记录标定点";
    el("visionHome").disabled = busy || !state.connected || state.teaching || state.playing;
    el("sparseClear").disabled = busy || state.teaching || state.playing || !calibration.cells.length;
    el("sparseSave").disabled = busy || state.teaching || state.playing
      || !data.verified || data.anchors_here.length!==4 || !calibration.passed || Boolean(calibration.confirmed_at) || pending;
    el("sparseSaveStatus").textContent = !data.placement_ok && !data.can_reuse && data.anchors_here.length<4 ? "当前摆位已采 "+data.anchors_here.length+"/4。历史点仅供参考，四点重采后再保存。" : calibration.confirmed_at
      ? `标定已保存 · ${new Date(calibration.confirmed_at).toLocaleString("zh-CN")}`
      : calibration.passed
        ? (state.teaching ? "四点拟合通过。结束摆臂并锁定后可保存。" : "四点拟合通过，请点「保存四点标定」。")
        : calibration.cells.length < 4
          ? `还需采 ${4 - calibration.cells.length} 个点。采点会自动保留为草稿。`
          : calibration.reason || "四点拟合未通过，请重采残差大的点。";
    el("deepseekReview").disabled = deepseekPending || !data.deepseek;
    el("deepseekReview").title = data.deepseek ? "只发送标定摘要给 DeepSeek" : "上位机未配置 DEEPSEEK_API_KEY";

    let next;
    if (!data.board) next = "先登记棋盘。";
    else if (!data.placement_ok) next="历史标定仅供仿真，重新核实四点后可试悬停。";
    else if (!calibration.confirmed_at) {
      next = calibration.cells.length < 4
        ? `完成四点标定（已采 ${calibration.cells.length}/4）。`
        : "四点齐了，先点「保存四点标定」。";
    } else if (!cells.length) next = "还没有示范路线：在 ② 里选一格教一条路线。";
    else if (!ready) next = "先打开相机。";
    else if (state.teaching) next = "摆臂中：完成后点「锁定姿态」；教路线时点「锁定并保存路线」。";
    else if (data.busy) next = "当前动作进行中，请等它结束或按 Esc 急停。";
    else if (!target) next = count > 1
      ? `找到 ${count} 个${data.color}方块，只留一个。`
      : `把${data.color}方块放进标定区，等识别稳定。`;
    else if (!stable) next = "等识别稳定。";
    else if (!planReady) next = "点「定位预览」，确认模板和抓取点。";
    else if (!hover) next = "点「试悬停」：机械臂会先自动回示范路线起点，再走到预抓取点。";
    else next = "目测夹爪对准后，点「抓取并回起点」。";
    el("sparseNextStep").textContent = next;

    const vlm = data.vlm ?? { available: false, detail: "未配置 VLM" };
    el("vlmAsk").disabled = vlmPending || !vlm.available || !ready || busy
      || state.teaching || state.playing;
    el("vlmAsk").textContent = vlmPending ? "理解中…" : "理解指令";
    if (vlmProposal) {
      const p = vlmProposal;
      const extra = p.skill === "pick" ? `${p.args.color} · ${p.cell || ""}`
        : p.skill === "ask" ? p.args.question
          : p.skill === "refuse" ? p.args.reason : "";
      el("vlmReply").textContent = [p.say, extra ? `（${extra}）` : "",
        `置信度 ${p.confidence}`, vlm.model ? `模型 ${vlm.model}` : ""]
        .filter(Boolean).join(" ");
      const adoptable = ["pick", "release", "home"].includes(p.skill);
      el("vlmAdopt").disabled = !adoptable || busy || !vlm.available;
      el("vlmAdopt").textContent = p.skill === "pick" ? "采用这个目标"
        : p.skill === "release" ? "张开夹爪"
          : p.skill === "home" ? "回默认位" : "无可采用目标";
    } else {
      el("vlmReply").textContent = vlm.available
        ? `模型：${vlm.detail}${vlm.model ? " · " + vlm.model : ""}`
        : `VLM 不可用：${vlm.detail || "未配置"}`;
      el("vlmAdopt").disabled = true;
      el("vlmAdopt").textContent = "采用这个目标";
    }
    draw();
  }

  async function requestPreview() {
    const target = data?.target;
    if (!target || pending) return;
    pending = true;
    render();
    try {
      const template = el("routeTemplate").value || null;
      const response = await api("/api/vision/route-preview", { cell: target.cell, template });
      preview = response.preview;
      data.route = preview;
    } catch (error) {
      preview = null;
      toast(error.message, "error", 5600);
    } finally {
      pending = false;
      render();
    }
  }

  async function update() {
    try {
      if (visible || data?.busy || data?.simulating || state.simulating || pending) {
        const started=performance.now();
        data = await api("/api/vision");
        state.simulating = data.simulating;
        state.visionBusy = data.busy || data.simulating;
        document.body.classList.toggle("simulating", Boolean(data.simulating));
        if (data.color) el("visionColor").value = data.color;
        if (visible && data.frame && frameId !== data.frame) {
          const response = await fetch("/vision/frame", { cache: "no-store",signal:AbortSignal.timeout(900) });
          if (response.ok) {
            const next = await createImageBitmap(await response.blob());
            if(!visible){next.close();return;}
            observed=liveCheck.read(data,next,started);
            if(!LivePair.fresh(observed)){next.close();clearFeed();return;}
            photo?.close();
            photo = next;
            frameId = data.frame;
          }else {LivePair.manual.lose();clearFeed();}
        } else if (!data.frame) {
          clearFeed();
        }
        if (visible) render();
      }
    } catch (error) {
      if (visible) {LivePair.manual.lose();clearFeed();el("cameraStatus").textContent = "暂时无法刷新视觉状态";}
    } finally {
      window.setTimeout(update, visible&&data?.frame?85:180);
    }
  }

  el("twinTab").onclick = () => { history.replaceState(null, "", "#twin"); tab(false); };
  el("visionTab").onclick = () => { history.replaceState(null, "", "#vision"); tab(true); };
  el("cameraExpand").onclick = () => {
    if (cameraExpanded && corners) {
      corners = null;
      canvas.classList.remove("selecting");
    }
    expandCamera(!cameraExpanded);
    render();
  };
  el("visionGrid").onclick = () => { showGrid = !showGrid; render(); };
  el("cameraOpen").onclick = () => {
    const value = el("visionCamera").value;
    change("camera", { enabled: true, index: value === "" ? null : Number(value) });
  };
  el("cameraClose").onclick = () => {
    corners = null;
    canvas.classList.remove("selecting");
    change("camera", { enabled: false });
  };
  el("visionColor").onchange = (event) => {
    preview = null;
    change("color", { color: event.target.value });
  };
  el("detectBoard").onclick = () => {
    corners = null;
    canvas.classList.remove("selecting");
    board();
  };
  el("manualBoard").onclick = () => {
    corners = [];
    expandCamera(true);
    canvas.classList.add("selecting");
    render();
  };
  canvas.onclick = (event) => {
    const bounds = canvas.getBoundingClientRect();
    const x = (event.clientX - bounds.left) * canvas.width / bounds.width;
    const y = (event.clientY - bounds.top) * canvas.height / bounds.height;
    if (corners) {
      corners.push([x, y]);
      if (corners.length === 4) {
        const points = corners;
        corners = null;
        canvas.classList.remove("selecting");
        board(points);
      }
      render();
      return;
    }
    if (!data?.board) return;
    const { columns, rows, grid } = data.board;
    for (let row = 0; row < rows; row++) {
      for (let col = 0; col < columns; col++) {
        if (!inQuad(cellQuad(grid, col, row), x, y)) continue;
        el("teachCell").value = String.fromCharCode(65 + col) + (row + 1);
        render();
        return;
      }
    }
  };
  el("teachCell").oninput = render;
  el("routeTemplate").onchange = () => {
    preview = null;
    render();
  };
  el("recordCell").onclick = () => {
    const cell = el("teachCell").value.trim().toUpperCase();
    if (!cell) {
      toast("先在画面里点一格，或手动输入格号。", "warn");
      return;
    }
    if (!confirm(`开始教 ${cell} 的示范路线。机械臂会卸力；请先扶稳大臂，从安全起点开始，缓慢拖到张开夹爪能夹住方块的姿态。锁定后这条路线会保存为模板。`)) return;
    change("teach", { cell, confirmed: true });
  };
  el("saveCell").onclick = () => change("lock", { enabled: false });
  el("sparseGuidePose").onclick = () => onTeachClick();
  el("visionHome").onclick = () => {
    if (!confirm("机械臂将回到保存的默认位（只动底座到腕旋转，夹爪保持不动）。请确认回位路径有净空。")) return;
    preview = null;
    change("reset-home", { confirmed: true });
  };
  el("sparseRecord").onclick = () => {
    const cell = el("teachCell").value.trim().toUpperCase();
    if (!cell) return;
    if (!data.placement_ok && data.sparse.confirmed_at && !confirm("首次重采会备份原标定，并暂停旧标定预览。确认从 "+cell+" 开始？")) return;
    change("sparse-anchor", { cell, confirmed: true });
  };
  el("sparseSave").onclick = () => change("sparse-save", {}, "四点标定已保存。");
  el("sparseClear").onclick = async () => {
    if (!confirm("清空四点标定并重新采点？示范路线不受影响。")) return;
    preview = null;
    await change("sparse-clear", { confirmed: true });
  };
  el("quickPreview").onclick=()=>requestPreview();
  el("goTeach").onclick=()=>{
    const cells=suggestCalibrationCells(data.board);
    el("teachCell").value=cells.find(c=>!data.anchors_here.includes(c)) || cells[0];
    el("teachCell").scrollIntoView({block:"center",behavior:"smooth"});
    render();
  };
  el("markPick").onclick=()=>change("mark-pick",{});
  el("simOnly").onclick=()=>preview && change("simulate",{plan_id:preview.id},"仅仿真 · 约 8 秒后恢复跟随");
  el("reusePlacement").onclick=()=>{
    if(confirm("仅在棋盘、底座和工作台与上次保存时完全相同时继续。确认未移动？")) change("reuse-placement",{confirmed:true});
  };
  el("sparsePreview").onclick = () => requestPreview();
  el("sparseHover").onclick = () => {
    if (!preview || !targetMatches(preview)) {
      toast("请先对当前目标点「定位预览」。", "warn");
      return;
    }
    const p = preview;
    if (!confirm(`试悬停 ${p.cell}（模板 ${p.template_cell}）。机械臂会先自动回到示范路线起点，再沿路线走到预抓取点，约 ${p.hover_seconds} 秒。请确认夹爪空载、整个路径有净空；急停随时可用。`)) return;
    change("route-hover", { cell: p.cell, plan_id: p.id, confirmed: true });
  };
  el("sparsePick").onclick = () => {
    const hover = data?.hover_ready;
    if (!hover) return;
    const extra = preview ? `抓取并沿原路返回起点约 ${preview.pick_seconds} 秒。` : "";
    if (!confirm(`从 ${hover.cell} 的预抓取点继续：下降、夹紧、沿原路返回起点。${extra}请确认已目测对准、方块仍在原位。`)) return;
    change("route-pick", { cell: hover.cell, plan_id: hover.plan_id, confirmed: true });
  };
  el("routeRelease").onclick = () => {
    if (!confirm("张开夹爪？请确认物块下方有落点。")) return;
    change("route-release", { confirmed: true });
  };
  el("vlmAsk").onclick = async () => {
    const instruction = el("vlmInstruction").value.trim();
    if (!instruction) {
      toast("先输入一句中文指令。", "warn");
      return;
    }
    if (vlmPending) return;
    vlmPending = true;
    vlmProposal = null;
    render();
    try {
      const response = await api("/api/vision/vlm", { instruction });
      vlmProposal = response.proposal;
    } catch (error) {
      el("vlmReply").textContent = error.message;
      toast(error.message, "error", 5600);
    } finally {
      vlmPending = false;
      render();
    }
  };
  el("vlmInstruction").onkeydown = (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      el("vlmAsk").click();
    }
  };
  el("vlmAdopt").onclick = () => {
    const p = vlmProposal;
    if (!p) return;
    if (p.skill === "pick") {
      const color = p.args.color;
      const cell = p.cell;
      el("visionColor").value = color;
      if (cell) el("teachCell").value = cell;
      (async () => {
        await change("color", { color });
        for (let i = 0; i < 30; i++) {
          if (data?.color === color && data?.target?.cell === cell && data.stable) break;
          await new Promise((resolve) => setTimeout(resolve, 200));
        }
        if (data?.color === color && data?.target?.cell === cell) {
          await requestPreview();
        } else {
          toast("目标还没稳定，等画面稳定后点「定位预览」。", "warn");
        }
      })();
    } else if (p.skill === "release") {
      if (confirm("张开夹爪？请确认物块下方有落点。")) change("route-release", { confirmed: true });
    } else if (p.skill === "home") {
      if (!confirm("机械臂将回到保存的默认位（只动 000–004，夹爪保持）。请确认回位路径有净空。")) return;
      preview = null;
      change("reset-home", { confirmed: true });
    }
  };
  el("deepseekReview").onclick = async () => {
    deepseekPending = true;
    el("deepseekAdvice").textContent = "正在向 DeepSeek 请求标定诊断…";
    render();
    try {
      const { advice } = await api("/api/vision/deepseek", {});
      el("deepseekAdvice").textContent = advice;
    } catch (error) {
      el("deepseekAdvice").textContent = error.message;
    } finally {
      deepseekPending = false;
      render();
    }
  };
  tab(location.hash === "#vision");
  update();
}
