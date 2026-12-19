(() => {
  "use strict";
  const el = (id) => document.getElementById(id);
  const node = (tag, cls, text) => {
    const item = document.createElement(tag);
    if (cls) item.className = cls;
    if (text !== undefined && text !== null) item.textContent = String(text);
    return item;
  };
  const setPressed = (id, on) => {
    el(id).classList.toggle("active", on);
    el(id).setAttribute("aria-pressed", String(on));
  };

  let figureUrls = [];
  let requestSeq = 0;
  const openTables = new Set();
  let tablesInitialised = false;

  function releaseFigures() {
    for (const url of figureUrls) URL.revokeObjectURL(url);
    figureUrls = [];
  }

  function close() {
    el("reportWorkspace").hidden = true;
    setPressed("reportTab", false);
  }

  function enter() {
    el("twinTab").click();
    el("twinWorkspace").hidden = true;
    el("visionWorkspace").hidden = true;
    el("checkWorkspace").hidden = true;
    setPressed("twinTab", false);
    setPressed("visionTab", false);
    setPressed("checkTab", false);
    el("reportWorkspace").hidden = false;
    setPressed("reportTab", true);
    history.replaceState(null, "", "#report");
    load();
  }

  function status(text, isError) {
    const box = el("reportStatus");
    box.textContent = text;
    box.classList.toggle("is-error", Boolean(isError));
  }

  function renderFigures(figures) {
    const host = el("reportFigures");
    host.replaceChildren();
    releaseFigures();
    el("reportFiguresBlock").hidden = figures.length === 0;
    for (const fig of figures) {
      const card = node("figure", "report-figure");
      if (fig.svg) {
        const url = URL.createObjectURL(new Blob([fig.svg], { type: "image/svg+xml" }));
        figureUrls.push(url);
        const img = node("img");
        img.src = url;
        img.alt = fig.name;
        img.draggable = false;
        card.append(img);
      } else {
        card.append(node("p", "report-empty", "无法读取图像。"));
      }
      const caption = node("figcaption", "", fig.file);
      if (fig.truncated) caption.append(node("span", "report-warn", "（文件过大，仅显示前段）"));
      card.append(caption);
      host.append(card);
    }
  }

  function renderTableCard(entry, open) {
    const card = node("details", "report-table-card");
    card.dataset.name = entry.name;
    card.open = Boolean(open);
    if (card.open) openTables.add(entry.name);
    card.addEventListener("toggle", () => {
      if (card.open) openTables.add(entry.name);
      else openTables.delete(entry.name);
    });
    const summary = node("summary");
    summary.append(node("b", "", entry.name));
    if (entry.error) {
      summary.append(node("span", "report-warn", entry.error));
    } else {
      summary.append(node("span", "report-dim", ` ${entry.rows} 行 × ${entry.columns.length} 列`));
      if (entry.truncated) summary.append(node("span", "report-warn", ` 仅预览前 ${entry.preview.length} 行`));
    }
    card.append(summary);

    const info = node("p", "report-dim report-file", `experiments/tables/${entry.file}`);
    if (entry.modified) info.append(node("span", "", ` · 修改于 ${entry.modified}`));
    card.append(info);
    if (entry.md) {
      const mdWrap = node("details", "report-md-wrap");
      mdWrap.append(node("summary", "", "说明（.md）"));
      mdWrap.append(node("pre", "report-md", entry.md));
      card.append(mdWrap);
    }

    if (!entry.error && entry.columns.length) {
      const scroll = node("div", "report-table-scroll");
      const table = node("table", "report-data");
      const thead = node("thead");
      const headRow = node("tr");
      for (const col of entry.columns) headRow.append(node("th", "", col));
      thead.append(headRow);
      table.append(thead);
      const tbody = node("tbody");
      for (const row of entry.preview) {
        const tr = node("tr");
        for (let i = 0; i < entry.columns.length; i++) tr.append(node("td", "", row[i] ?? ""));
        tbody.append(tr);
      }
      table.append(tbody);
      scroll.append(table);
      card.append(scroll);
      if (entry.truncated) {
        card.append(node("p", "report-warn", `共 ${entry.rows} 行，此处仅预览前 ${entry.preview.length} 行。`));
      }
    }
    return card;
  }

  function renderTables(tables) {
    const host = el("reportTables");
    host.replaceChildren();
    el("reportTablesEmpty").hidden = tables.length !== 0;
    const first = tables.find((entry) => !entry.error && entry.rows > 0) || tables[0];
    for (const entry of tables) {
      const open = tablesInitialised ? openTables.has(entry.name) : Boolean(first && entry.name === first.name);
      host.append(renderTableCard(entry, open));
    }
    tablesInitialised = true;
  }

  function renderRuns(runs) {
    const body = el("reportRunsBody");
    body.replaceChildren();
    const empty = runs.length === 0;
    el("reportRunsEmpty").hidden = !empty;
    el("reportRunsWrap").hidden = empty;
    for (const run of runs) {
      const tr = node("tr");
      tr.append(node("td", "", run.experiment));
      tr.append(node("td", "report-mono", run.run_id));
      tr.append(node("td", "", run.status));
      const contract = node("td", run.valid ? "report-ok" : "report-bad", run.valid ? "通过" : `未通过（${run.errors.length} 项）`);
      tr.append(contract);
      const visionParts = [run.vision ? "vision.json" : "无 vision.json"];
      if (run.pose) visionParts.push(`pose ${run.pose}`);
      if (run.synthetic) visionParts.push("合成数据");
      tr.append(node("td", "", visionParts.join(" · ")));
      tr.append(node("td", "", run.reason || "—"));
      body.append(tr);
      if (run.errors.length) {
        const detail = node("tr", "report-run-errors");
        const cell = node("td");
        cell.colSpan = 6;
        const list = node("ul");
        for (const err of run.errors) list.append(node("li", "", err));
        cell.append(list);
        detail.append(cell);
        body.append(detail);
      }
    }
  }

  function renderLists(paperTables, documents) {
    const host = el("reportPaper");
    host.replaceChildren();
    for (const [title, items, emptyText] of [
      ["论文表（docs/paper/tables）", paperTables, "暂无论文表。"],
      ["文档（docs/paper · reviews · protocols）", documents, "暂无文档。"],
    ]) {
      const group = node("div", "report-list");
      group.append(node("h4", "", title));
      if (!items.length) {
        group.append(node("p", "report-empty", emptyText));
      } else {
        const list = node("ul");
        for (const item of items) list.append(node("li", "report-mono", item));
        group.append(list);
      }
      host.append(group);
    }
  }

  function render(data) {
    const summary = data.summary || {};
    const commit = data.commit ? `提交 ${data.commit}${data.dirty ? "（含未提交改动）" : ""}` : "非 git 仓库";
    const stamp = data.generated_at ? new Date(data.generated_at).toLocaleString() : "";
    el("reportMeta").textContent = `${data.notice || "只读汇总"} · ${commit}`;
    el("reportStats").textContent =
      `数据表 ${summary.tables ?? 0} · 图 ${summary.figures ?? 0} · 运行目录 ${summary.runs ?? 0}` +
      `（合同校验通过 ${summary.valid_runs ?? 0}）· 论文表 ${summary.paper_tables ?? 0}` +
      ` · 文档 ${(data.documents || []).length}`;
    status(`已更新 ${stamp} · 只读` + (data.dirty ? " · 工作区有未提交改动" : ""), false);
    renderFigures(data.figures || []);
    renderTables(data.tables || []);
    renderRuns(data.runs || []);
    renderLists(data.paper_tables || [], data.documents || []);
  }

  async function load() {
    const seq = ++requestSeq;
    const button = el("reportRefresh");
    button.disabled = true;
    status("正在读取…", false);
    try {
      const options = { cache: "no-store" };
      if (typeof AbortSignal !== "undefined" && AbortSignal.timeout) options.signal = AbortSignal.timeout(10000);
      const response = await fetch("/api/report", options);
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const data = await response.json();
      if (seq !== requestSeq) return;
      render(data);
    } catch (err) {
      if (seq !== requestSeq) return;
      status(`读取失败：${err.message || err}`, true);
    } finally {
      if (seq === requestSeq) button.disabled = false;
    }
  }

  for (const id of ["twinTab", "visionTab", "checkTab"]) {
    el(id).addEventListener("click", close);
  }
  el("reportTab").addEventListener("click", enter);
  el("reportRefresh").onclick = load;

  if (location.hash === "#report") enter();
})();
