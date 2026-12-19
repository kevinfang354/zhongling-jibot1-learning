# 给 Codex 的任务书 · Jibot1 整合、去重、实验化与论文数据基建

> 生成日期：2026-12-19。基于对 `F:\Claude code\Jibot1_Sim2Real`（主线，Claude Code 实现）与 `G:\Codex\` 下 Codex 12/11–12/14 全部产出的逐文件核对。
> 用法：整段复制分割线之间的内容发给 Codex（让它以 `F:\Claude code\Jibot1_Sim2Real` 为工作目录）。

---

你是这个项目的接手工程师兼实验方法学负责人。请先花时间读完代码、文档、历史数据，再动第一行代码。

## 0. 角色、边界与硬环境

- **唯一代码主线**：`F:\Claude code\Jibot1_Sim2Real`（Claude Code 在这里实现，git 仓库在此）。你的所有改动都落到这里。
- **`G:\Codex\` 是只读历史档案**：可以从里面把需要的文件**搬运**进主线（并在文档里注明来源路径），但不要把主线代码再拷回 G:，不要再新建任何快照目录。
- 原项目 `G:\Codex\2026-11-18\https-mp-weixin-qq-com-s\outputs\Jibot1_Chessboard_Lab` 只读（通过环境变量 `JIBOT1_LAB` 引用），不要修改。
- 你**不能**连接真机、串口、相机；不要编造任何实测数据；需要真机才能得到的结论一律写成「真机 SOP」交给用户去跑。
- 环境：Windows 11，Python 3.14（`E:\python314\python.exe`）。测试命令：`cd "F:\Claude code\Jibot1_Sim2Real"` 后 `& 'E:\python314\python.exe' -m unittest discover -s tests`（当前 142 项全绿，约 70 秒）。
- 沟通与文档用中文；遵循现有代码风格（注释只在「为什么」不显然时写，不加用不到的抽象和防御性代码）。

## 1. 现状快照（2026-12-19 已核对，请先自行复核）

**主线仓库**
- 最后一次提交是 12/08（v0.3.0）。工作树：10 个已修改 + 44 个未跟踪。12/11–12/14 的全部工作都还没提交。
- `F:\Claude code\Jibot1_Sim2Real` 当前文件与 `G:\Codex\Jibot1_IP2\check\visual_endpoint\grip_hold\` 逐字节一致——主线已经吸收了 Codex 12/14 18:23 前的成果。
- `twin_server.py` 2724 行：`Bridge` 241–1928（串口轮询、闭环、示教、回放、IP1 上传、IP2 轮询、舵机试验、端点复核、保持监测全在一个类里）、`Renderer` 1929–2258、`Handler` 2260–2665（22 个 `/api/*` 路由）。
- `sample_trace` / `timing_format`（Codex `patch_clock.py` 里的原始逐轴采样时刻诊断字段）**没有**并入主线。
- `logs/` 32 MB（已被 `.gitignore` 的 `logs/*` 忽略）；`servo_trials/` 448 KB 未被忽略；`twin_ui/` 有若干 `.js` 与 `.css`（app.js 692 行、vision.js 739 行、index.html 24 KB 等）。

**Codex 侧未进主线的资产（重点收编）**
- a) 固件：`G:\Codex\Jibot1_IP2\Board\App\`（IP2：`@IPV2!`、标准 `#nnnPdddd!` 解析、兼容 000 的 `@000P-Pdddd!`、000 诊断保持单 `@BUS` 帧）+ `Jibot1_IP2\Jibot1_IP2_F103C8.hex`；`G:\Codex\Jibot1_STM32_Flow\Board\App\`（IP1 基线）+ `Jibot1_IP1_F103C8.hex`；各自 `Board\MDK-ARM\` 是完整 Keil 工程（F103C8）。**主线仓库里目前一行固件源码都没有**，但 `twin_server.py` 正在跟它们对话。
- b) `G:\Codex\Jibot1_IP2\check\servo002\D\fit.py`——`servo_lab.py` 注释里引用的离线拟合脚本，主线缺失。
- c) `G:\Codex\Jibot1_IP2\check\run.py`、`fake.c`、`flow_test.dll`、`command_trace.csv`——用**真实 C 固件逻辑** + 虚拟时钟/虚拟总线驱动的离线仿真测试（CRC、序号、忙、超时、急停、延迟节拍、UART 失败），全项目最有价值的测试资产之一，主线缺失。
- d) 12/14 18:04–18:23 Codex 最后一轮改动未并入主线：`stage_hold.py`、`templates.py`、`build_shape.py`、`check_shape.py`、`shape_base.js`、`test_shape.cjs`、`test_live_pair.cjs`、`verify_browser.cjs`、`使用与验证.md`（指尖外形估计 + 保持监测）。需要明确并入或明确弃用，不能悬着。
- e) 复盘与说明：`check\visual_endpoint\终点复核操作说明.md`、`99点_六轮模型估算.csv`；`check\servo002\` 下 `002同轨对照.html`、`002换段响应.html`、`compare.py`、`gap_preview.py`、`transition_check.py`、`C4_C8.csv`；`check\review1225\`、`check\native_review\六轴复盘.html`。全部只在 G:。
- f) `check\tuning\`、`check\dec14\`、`check\review1225\` 等过程的调参脚本与 `*.orig` 版本；G: 下 12/11–12/14 有 8 个 Jibot 整树拷贝（合计约 46 MB，外加原项目 1.6 GB）。

**已存档的实测事实（后续实验和论文都以此为准）**
- 同一 99 点录制（`servo_fixture99.json`）六组 A/B/C/D 试验的终点误差：`[+2, −12~−15, +18~+25, −14~−17, 0, −30~−32] P`（000/001/002/003/004/005）；固件名义模型末端 Δ 约 `(−7.2, −15.9, −16.8)` → `(−7.0, −13.1, −14.7)` mm。
- IP2（PC 直发长段）每次复现有疑似停顿：`stall_ms` 1000–1430 ms、`max_gap` 200–400 ms、`p90≈58–60 ms`。
- 003 腕俯仰回差/死区：834→875→闭环补 793→784，越补越偏，现闭环跳过 003。
- 固件四段参数 FK 零位夹尖高 480 mm vs CAD 430.5 mm，相差约 50 mm；夹尖实物高度、夹爪间隙、底座相对位置从未实测。
- `teach_motion.RATE/ACCEL` 是「保守初始值，不是实测规格」；`hold_guard.FLOOR_MM=18` 是由六轮 14.49–16.83 mm 模型下偏倒推的预留值。
- 文档漂移：README 写「77 项测试 / v0.3.0」，实际 142 项；`docs/协议与实测.md` 无 IP1/IP2 命令；`CHANGELOG.md` 停在 12/08；`teach_recording.json` 已多次更换（99 点 → 109 点 → Codex 侧的 115/142 点）。

## 2. 总目标

把仓库整理成「**一条产品主线 + 一个执行管线 + 一个实验平台 + 一套论文可复算的数据管线**」：
- 不再往 `twin_server.py` 里堆分支；
- 下一步真机实验做完，数据能直接变成论文表格和图，不需要事后手工整理；
- 所有论文里的数字都能由仓库里的脚本从原始日志复算出来。

分五个阶段，每个阶段有闸门，闸门不过不进入下一阶段。

## 3. 阶段任务

### 阶段 A · 固化与收编（不改行为）
- A1 写 `.gitignore`（排除 `logs/*`、`*.mjpg`、`servo_trials/*/` 原始 trace 或移入 experiments、`__pycache__` 等），把 12/11–12/14 的工作按主题拆成清晰的 commit 序列（chore/docs/vision/board-ip1-ip2/servo-lab/endpoint/…）；CHANGELOG 补到 0.4.0；更新 README 的过时数字；`docs/协议与实测.md` 补 IP1/IP2：`$IPV!`、`$IPB/$IPD/$IPG` 帧格式、`crc_hqx(body, 0xffff)`、回包（`@IPB!`/`@IPDnnn!`/`@IPGO!`/`@IPQ!`→`@IPR:<24 digits>!`/`@IPDONE!`/`@IPERR!`）、40 ms tick、350 ms lease、实测时序。
- A2 新建 `firmware/`：`firmware/app/`（IP2 为当前源码；IP1 与 IP2 的差异用文档表格说清，不保留两份整树）、`firmware/hex/`、`firmware/README.md`（版本差异、Keil 编译步骤、刷写与回滚、`$IPV!` 约定）、`firmware/harness/`（收编 `fake.c`、`run.py`、`flow_test.dll`、`command_trace.csv`，给出独立运行命令；能挂进 unittest 就挂，不能就写进文档）。
- A3 收编 `fit.py` 到 `tools/`（若阶段 C 的通用校准取代了它，就标注 `archive/` 保留出处）；收编 e 类复盘文档到 `docs/reviews/`（只留最终版，不要过程副本）；收编 `使用与验证.md` 到 `docs/使用说明.md` 的相应章节。
- A4 对 d 类未并入文件二选一：并入主线并过测试，或写进 `docs/ADR/` 标记「未采用（原因）」。不允许既不并入也不说明。
- A5 写 `docs/ADR/0001-仓库边界.md`：说明主线与 `G:\Codex` 的关系、G: 下 8 个快照目录的去留（建议只保留最终版证据并向用户确认后再清理，不要擅自删）。

**闸门 A**：`git status` 干净（无未跟踪/未提交）；142 项测试全绿；`firmware/harness` 能跑出 `command_trace.csv` 同口径结果。

### 阶段 B · 结构去屎山（行为不变，测试为证）
- B1 拆分 `twin_server.py`，目标包结构（可微调，但必须在 `docs/架构.md` 写明依赖方向）：
  ```
  jibot/
    config.py     # twin_settings schema、默认值、迁移；所有阈值/限速常量的唯一出处
    protocol.py   # 帧编解码、CRC、BASE_RE、轴常量
    bridge.py     # Bridge：串口轮询、组帧、000 慢读、闭环、示教锁定、急停、重连、PULK 单发（逐行搬移，不改时序逻辑）
    playback/     # 单一回放状态机 + 执行器后端
    vision/       # sparse_board、route_template、board_recovery、endpoint_check、jaw_kinematics 等
    render.py     # MuJoCo 渲染线程
    server.py     # HTTP 路由（薄）
  ```
  根目录保留薄 wrapper 或统一改 import 均可，但只能有一套，不能两套并存；`twin_ui/` 与 HTTP 路由不变，前端不改也能跑。
- B2 统一执行接口，收敛模式。目前并存：普通倍率、连贯复现 `teach_motion.continuous_plan`、电脑长段 `native_replay`、STM32 插补 IP1 `board_flow.prepare`、柔顺 IP2 `board_flow.prepare_smooth`、舵机试验 A/B/C/D `servo_lab`；`_start_playback` 一个函数带 `speed/firmware/smooth/native/trial` 五个参数，`/api/teach/*` 六个入口。请定义 `plan(recording, profile) -> events` 与 `Executor` 协议（后端 `group` / `native` / `board_ip1` / `board_ip2`），`servo_lab` 的试验档和 12/14 轨迹专用逻辑移出产品路径到 `experiments/`（或 `archive/`）；UI 默认只暴露一条推荐路径 + 一个折叠的「实验模式」。取舍以现有 trace 指标为据，写进 `docs/ADR/`。
- B3 清理死代码与重复：确认 `live_execute.py`、`sim2real.py`、`trajectory.py`、`axis_map.py`、`arm_link.py`、`console.py` 等是否仍被主线引用；不再引用的移入 `legacy/` 并在 README 说明。所有阈值/限速/预留值集中到 `config.py`，同时产出 `docs/参数手册.md`：每个常量写「值、位置、来源（实测/估算/预留）、谁用它、改它会影响什么」。
- B4 数据文件归位：`data/`（标定、路线、录制样本，附 README 说明每个文件的产生时间与来源）、`configs/`（本机设置样例）分开；`servo_trials/` 原始 trace 移进 `experiments/` 或忽略。
- B5 写 `tests/test_equivalence.py`：用现有 99 点 fixture 和当前 109 点录制，各跑一遍重构前后的规划/回放事件序列，断言逐字节一致（或给出所有差异及原因）。

**闸门 B**：142 + 新增测试全绿；等价性测试通过；`twin_server.py` 不再新增逻辑，只做装配；新增模块均有单测。

### 阶段 C · 把执行做好（离线能做的）
- C1 `axis_calib.py`：通用「逐轴稳态前馈」模型——每轴建模为 `指令 P → 停稳后实测 P` 的分段线性映射 + 方向相关回差（上行/下行两条曲线）。先用现有 6 组 trace 与 `servo_fixture99.json` 离线拟合/回放验证；不依赖轨迹哈希、不写死时间窗。在 `teach_motion.plan()` 的端点/路点做前馈反解 `f⁻¹(p)`，保持 `RATE/ACCEL` 约束不变。003 不再整轴跳过（用回差模型），005 保留闭环。补单测：换一条完全不同的录制校准仍生效；误差方向/量级与 trace 统计一致；超限时仍拒绝。输出「真机探针 SOP」（每轴采几个点、正反各几次、停稳判据、预计分钟数）。
- C2 限速实测化：从 servo_trials 的 `target` 与 `read` 序列离线估计各轴最大可跟随斜坡速率与响应滞后，替换 `RATE/ACCEL` 的拍脑袋值（保留安全裕度），产出估计表格和不确定性说明；无法从数据确定的轴明确写「未定，保留保守值」。
- C3 安全守卫全覆盖：检查所有规划/回放/上传/视觉路径是否都先过 `hold_guard.warning()`；`FLOOR_MM` 的来源改由实测高度标定（在 SOP 里给出测法），当前值在参数手册中标为「预留，待实测」。写 `tests/test_safety_coverage.py` 遍历所有入口。
- C4 `endpoint_check.py` 整理成可离线测试的独立状态机（过期/场景变化拒绝、限幅），保持「只预览、必须人工确认、绝不自动下发」。

**闸门 C**：新增测试全绿；`docs/参数手册.md` 完成；C1 在 99 点轨迹上的离线回放误差表（改造前后对比）。

### 阶段 D · 实验平台（重点：以事实说话）
- D1 在 `experiments/README.md` 定义**数据合同**：
  - 每次真机运行 = 一个目录 `experiments/<exp_id>/<run_id>/`，含 `meta.json`（git commit、`$IPV!` 固件版本、settings 快照、录制哈希、操作者、时间、工况标签、备注）、`commands.jsonl`（实际下发帧 + PC 时间戳）、`trace.jsonl`（每轮回读 + 时间戳）、`vision.json`（如有）、`summary.json`（指标）。用 dataclass/JSON Schema 校验。
  - `analysis/` 只读 raw → 写 `tables/*.csv`、`figures/*.svg|png`；报告里每个数字必须可追溯到 `run_id`；**禁止手填数字**。
  - 统一指标：六轴终点误差（P 与模型 mm）、模型末端 ΔX/ΔY/ΔZ、视觉 Δpx/mm、`stall_ms`、`max_gap`、`p90`、总耗时、中止原因。
- D2 实现记录器：`experiments/run.py` 或 UI 里的「保存本次运行」，把上述目录落盘；离线时能从已有 trace 回填 `E0`。
- D3 写 **7 份真机 SOP**（每份 ≤1 页：目的、前置检查、步骤、安全红线、预计耗时、失败处理、产出文件）：
  - E0 现状基线整理（离线，用已有 6 组 trace 回填数据合同）
  - E1 逐轴静态探针（001–005，工作区间 9–11 点 × 正反各 2 次，停稳读 3 次取中位；预计 6–10 分钟）
  - E2 重复性主实验（同一录制 × 3 种执行策略 × n=10，记录终点误差、停顿、耗时）
  - E3 补偿消融（未补偿 / 仅前馈 / 前馈+视觉复核一次，各 n=10）
  - E4 几何实测（固定侧视机位 + 钢尺/打印标尺，6–9 个姿态量夹尖高度，对比固件 FK 与 CAD FK）
  - E5 视觉一致性（n=10 静态姿态，编码器模型 Δ 与视觉 Δ 的一致性）
  - E6 抓取 20 格（先 C6 模板覆盖，每格 n=5，记成功率、落点误差、失败模式）
  - E7 采样时钟对照（已有诊断数据复算 + 新录制对照）
- D4 预先写好统计分析脚本（mean±SD、中位数/IQR、95% bootstrap CI、配对检验、效应量），并用已有 6 组数据跑通验证。
- 每份 SOP 写明 n、判据、「什么结果算失败」。

**闸门 D**：数据合同 + 记录器 + 7 份 SOP + 分析脚本齐全；用 E0 数据一键生成第一张表/图。

### 阶段 E · 论文基建（不编数据）
- E1 `docs/paper/`：题目与摘要占位、贡献列表、related work（15–25 篇，每篇一句「它解决什么 / 本文关系」：ACT/ALOHA、SmolVLA、π0/openpi、OpenVLA、ReKep、MimicGen、LeRobot、舵机静态/回差标定、板上插补/轨迹压缩、视觉伺服与手眼标定等）、方法章节（把阶段 B–C 的模块画成系统图）、实验章节表格骨架（单元格写 `TBD (exp E2)`）、局限性、复现附录。
- E2 `tools/export_paper_assets.py`：从 `experiments/` 生成论文表格（Markdown/LaTeX）与图。
- E3 「论文主张 ↔ 哪个实验的哪张表」映射表；没有数据支持的主张删掉。
- 推荐定位（可在文中讨论后调整）：「**低成本总线舵机机械臂示教复现的误差溯源与补偿**」——误差分解（逐轴稳态偏置/回差、时序误差、几何模型误差）+ 逐轴前馈 + 片上插补 + 单目视觉终点复核 + 一条示范模板跨格复用；核心卖点是**低成本**（无 GPU、无力矩传感器、单目 USB 相机、分钟级标定）下的可复现精度与教学成本下降。

## 4. 硬规矩（禁止事项）
- 不编数据；不把模型/仿真估算写成实测；论文中任何毫米数必须注明来自舵机模型、视觉还是实物量具。
- 不在产品代码里写死某条轨迹的哈希、时间窗、魔数；实验性玩法一律进 `experiments/`。
- 不新建副本目录，G:\Codex 只读；不擅自删除 G: 下文件（只给建议，用户确认后再动）。
- 不重写串口时序核心；每次重构一个主题一个 commit，先测后改。
- 不自动下发任何运动到真机；安全门（人工确认、急停、`hold_guard`、PULK 单发、000 单独帧、IP lease 看门狗）不得弱化。
- 不改原项目 `Jibot1_Chessboard_Lab`；不提交 `logs/`、`*.mjpg`、原始大 trace。
- 不加用不到的未来抽象；文件命名、注释、UI 文案保持中文。

## 5. 交付与汇报
- 每个阶段结束：全量测试结果、`docs/架构.md`、`docs/参数手册.md`、`experiments/README.md` + SOP、`docs/paper/` 初稿、CHANGELOG、ADR。
- 最终汇报 ≤400 字：做了哪些 commit/模块；每条改动的验证证据（哪个测试/哪份数据）；下一步请用户上真机跑的 3 个实验（按优先级，附 SOP 文件名）。
