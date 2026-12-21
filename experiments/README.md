# 实验记录合同 v1

每次运行独立目录 runs/<experiment>/<run_id>/，一次只授权一组。E0 为历史导入，随库保存。新 runs 默认忽略，须另行备份。原始数据一次写入，分析只读。失败和中途停止也留档。不得覆盖、拼接为成功或自动重试。

| 文件 | 最低要求 |
|---|---|
| meta.json | schema、run_id、experiment、commit、dirty、ipv（实际 $IPV! 原应答）、settings 深快照、recording_sha256、started_at（UTC ISO 8601）、tags。标签含空载/质量、姿态、温度或冷暖机、方向、速度、分组、固件摘要、探针与标定版本 |
| recording.json | 新运行保留实际输入脉冲序列。哈希为点列 JSON 紧凑分隔符的 UTF-8 SHA256。无示教时用预定探针序列。E0 共用根目录 servo_fixture99.json 的 points |
| commands.jsonl | 每条实际写完的目标或原始协议帧。seq 从 0 跨两文件递增，t_ms 为同一单调时钟，kind 为 target 或 packet，axis 为 0–5，p、duration_ms 为 P 和 ms，packet 附 frame。板上计划不冒充舵机实际收帧 |
| trace.jsonl | kind=read，时刻为回包解析完毕，失败也记 p=null，附超时原因。保留原始粒度。IPQ 计划值与实测分开 |
| vision.json | 无视觉写 null。否则记录帧时刻、相机、标定、像素点、置信或遮挡、人工确认、图像相对路径和来源。物理量须分列视觉、固件 FK、CAD FK、侧视标尺，单位写入键名 |
| summary.json | status、event_count、终点三读、失败原因、急停与人工判读。缺文件视为进程异常。E0 的 original、checks 保留原摘要与三读 |

## 使用

记录器不连接硬件，尚未自动绑定网页。采集程序以 Recorder.start_run 打开一个上下文，在实际发送和回读回调调用 event，最后 finish。缺省时钟从建档开始，传入 t_ms 时须全程同源、单调。异常退出保存 aborted。下面只示范接口，不产生运动。

```python
from experiments.recorder import Recorder
with Recorder.start_run("E2", ipv_reply, settings, points, tags) as run:
    for observed in events:
        run.event(**observed)
    run.finish(summary, vision)
```

在仓库根目录执行 python experiments/recorder.py servo_trials/3d59498b077a experiments/runs/recheck 可向新目录复核导入，不得复用已有目录。E0 的 commit、dirty、ipv、settings、started_at、vision 无逐次原件，使用 null。日期按交接记录，时间保留摘要字符串。原始 id 是存档标识，不能代替开跑时刻。A 的 checks 缺失，未补造。source_sha256 对应原始 JSON 字节，seq 可恢复原事件次序。

执行 python experiments/analysis/response.py 读取 E0、99 点夹具和 firmware002/换段响应.csv，生成 tables/ 下的响应、终点与留出台账以及 [自动报告](../docs/reviews/002_换段响应.md)。analysis/ 不改 raw。图表衍生物放 figures/，表与图须有 run_id 或可逆索引。报告数字来自脚本，禁止手填。原版疑停统计与 D 的不同间隔口径保持分列。E0 不能补齐 E1 或证明 E5。

## 交接提交

若 F: 的 main 仍停在 f7c038b，根目录的 Jibot1-handoff.bundle 含本地增量提交。先核对 git bundle verify Jibot1-handoff.bundle。可用 python tools/accept_history.py 接入，仅当基线、暂存区和全工作树均一致才快进本地分支，不写工作树，不推送。接入前的 commit 字段无法代表新代码，dirty 为真时不得作为正式实验基线。

## 操作顺序

优先 [E4 静态测高](E4_重力下沉.md)、[E1 双向探针](E1_逐轴探针.md)、[E2 换段](E2_启动延迟.md)。之后做 [E3 消融](E3_补偿消融.md)。[E5 固件](E5_固件AB.md) 暂缓，[E6 抓取](E6_首次抓取.md) 需重新标定。下列样本量、阈值和耗时均为拟定试验设计。全程禁止回放原 142 点记录、手推带电关节、绕过保护或自动复位加量。先保留原件，再换新录制。

## E1–E6 预注册分析补充合同

从仓库根目录执行 python -m experiments.analysis.e4，其他实验替换最后的模块名。读取 runs/E4/<run_id>/ 等分层目录，也识别旧 runs/E4-*/。显式传 Recorder.start_run 的 root 仍指向放置单次目录的父目录。只分析同一提交同一预注册批次，混批、重复、失败、超额或不足不得靠筛选成通过。多批须分别保留完整归档，在独立工作副本按批复核。原始文件不覆盖，派生同名表和摘要每次重建。输出“达到预注册判据”仅描述本批，绝不授权动作。无数据不填零。

### 公共字段与统计

- [common.py](analysis/common.py) 仅读取上表中的 meta、commands、trace、vision、summary。保持原合同，新增 tags 对象中的 batch、condition（预先编号的匹配工况，含起点、装配、负载、温度、速度及不变设置）。使用干净提交、UTC 开始时间和真实录制摘要。正式运行禁 synthetic。summary 需 status="ok"、estop=false、safety_ok=true 才进入统计，保护、报警、触限、漂移、失联或其他 SOP 失败不得标 ok，reason 记录阶段与原因。失败或材料无效占全部授权目录的比例单列，能恢复分组时分组报告，任一失败均不采纳本批。禁止补样替换失败。
- 除 E2 保留超时外，null 即无效。E3/E5/E6 以 summary.nominal_p 六轴名义目标和 settled=true 对照 trace 中发令结束后标 endpoint=true 的各轴三读，中位减名义，极差上限统一预注册为 3 P，终差用 jibot.protocol.AXIS_TOLERANCE。这是离线分析规则，未改运行保护。保留原始三读、人工判读和视觉元数据。
- 描述量采用算术均值、样本 SD（单例不估）、中位与四分位区间。E3/E5 配对单位为预编号 pair，改善方向为试验减对照小于零。效应量为物理单位的配对中位差，按整对重抽 10000 次，固定种子 20261219，取百分位 95% CI。双侧精确符号检验去零差，全平记 p=1。区间和 p 只表不确定性，不作多重筛选。主指标组中位与配对中位差都须改善，任一轴绝对终差或疑停的配对差中位数上升均否决。E5 任一对终差恶化也否决。
- 每份结果在 tables/ 下同名 CSV 和 Markdown。逐行 run_id，配对差另记 reference_id。失败行不得当零，组级判据见摘要。tests/test_preregistered.py 只在临时目录生成 synthetic，并验证原始字节不变。

### 分实验字段与判据

1. [e1.py](analysis/e1.py) → E1_probe。一停点一 run，单条 target，tags.start_p 为实测进入值，direction 为 ±1，sweep 为 1 或 2。summary 的 hold_ok、limits_ok、no_extrapolation 均须真。各轴每方向两遍 9–11 点，按 started_at 验扫向，整 P 网格步差至多 1 P。目标轴三读在 T 后 400–2000 ms，间隔至少 100 ms，极差 ≤3 P。拒绝任一遍非单调、同向复测差 >5 P。报告分向偏置与同目标正减反。按已采轴审核，不自动生成 approved 标定。
2. [e2.py](analysis/e2.py) → E2_latency。单条 002 下行 target，tags.start_p、目标和工况固定，T 为 200/400/800/1350 ms，交错各 5 次。按最短 T 检查 RATE 与从静止到静止的有限差分 ACCEL。写完为零，首个有效回读为基准，下降 ≥5 P 且时刻 <T 算段内命中，恰到 T 归迟到，未命中右删失。条件中位数只含命中。连续三读全在目标 ±5 P、极差 ≤3 P，以第三读计到位，null 打断连续性。观察覆盖 T 且不超 T+2 s。完整性通过不等于证明时长效应。
3. [e3.py](analysis/e3.py) → E3_ablation。tags.group 为 baseline/feedforward/preview，各 10 次，tags.pair、stall_rule（冻结的同口径疑停定义和版本）必填。summary.command_p、stall_ms、calibration_ok、no_visual_move 必填。疑停使用独立审定的记录摘要，禁止照搬 E0 时间窗。主指标 002 绝对终差 P。预览组与前馈组指令一致，vision.confirmed、preview_available、vision_xy_mm、relative_fk_xy_mm 记录复核。沿用 endpoint_check 方向与距离条件，XY 不可测记 null，在全组分母计不可用、不一致，不宣称视觉闭环效果。
4. [e4.py](analysis/e4.py) → E4_height 与 figures/E4_height.svg。6–9 个不同 tags.pose，记 tags.power。vision 需 same_plane、fixed_view、zero_stable、clearance_verified、mm_per_px、uncertainty_mm。frames 依序包含 s=0/1/5/10/30、image、ruler_mm、firmware_mm、cad_mm，trace.sample_s 对应肩肘腕各三读。模型门保留 18 mm，肩肘腕极差 ≤5 P。实物变化绝对值超过两次读数不确定度之和才标可分辨，P 漂移逐轴列出。净空由实物独立确认，图只画标尺变化。
5. [e5.py](analysis/e5.py) → E5_firmware。仍暂停。tags.group 为 G/E，各 10 次，固定 pair、condition，分别留 firmware_sha256、实际 IPV、commands 的启动 packet 帧及 summary.start_ack，实验组另留 summary.ipev。lease_ok、no_late_abort、estop_verified、no_extra_compensation 须真。当前只接受 vision.source=side_video 且 synchronized、fixed_view 为真。开跑前在 tags.stall_rule 冻结 span_px、min_pause_ms、max_gap_ms、windows_ms（仅包含预期运动，排除计划保持）与 frozen=true。vision.windows 每项含 start_ms、end_ms 和 samples=[[相对毫秒,002 跟踪点沿运动方向的像素坐标],…]。边界必须覆盖，不插帧，过大间隔整次无效。窗内像素极差不超限且时长达阈值的区间取并集累计 ms。主指标疑停累计 ms。待实物标尺、帧率和噪声确定阈值与同步方案，未定不得启动。被动总线尚无独立实测解码合同。
6. [e6.py](analysis/e6.py) → E6_grasp。仅首次 n=1。tags.cell、template_id，vision.offset_xy_mm、final_location 和 four_points_stable、unique_yellow、hover_aligned、confirmed，summary 的 jaw_verified、return_authorized、no_contact、no_slip、returned_with_block 必填。任一检查非真即失败。记录平面范数、六轴误差及最终位置，不推断多格成功率。

以上字段须由采集端与人工判读共同写入，记录器不自动判定安全、分组、标尺、视频同步或停顿。人工确认、独立断动力和每份 SOP 前置条件仍有效。本节样本量及阈值是方案值。另见[历史 E1 实测与 E3 平台子集](../docs/reviews/论文实验素材_E1_E3.md)，不替代完整预注册实验。

## 数据合同 v2 与校验器

[contract.py](contract.py) 是单次入库合同，字段表的值为可执行谓词。保留 schema=1 的落盘格式，v2 补充完整性和准入检查，不迁移旧文件。分析前对清单中的**每个目录**运行 `python -m experiments.validate_run <run_dir>`，可用 `--experiment E4` 指定预期实验，仍核对 meta。非零退出保留目录并标本批无效，不能剔除后再分析。原分析入口保持兼容，单次运动和观测判据复用各模块 measure，批次统计另行执行。

- 公共字段见首表。逐文件和合并顺序均检查，序号从零，毫秒非负不回退。recording.json 为非空点列，按 Recorder.digest 验摘要。E0 共用夹具，缺原始版本、安全和视觉信息，仅核对历史身份、事件和夹具，不参与 v2 通过率。
- 正式准入只接受 ok、estop=false、safety_ok=true。failed 或 aborted 必留 reason，安全未知保留 null，均不能通过。packet 的 axis、p、duration_ms 为空，frame 必填。仅 E2 允许带 reason 的空读参与判读。synthetic 仅供隔离测试。
- 除 batch、condition，E1 补 start_p、direction、sweep 和三项保持检查，E2 补 start_p。E3/E5/E6 明记 nominal_p、settled 和逐条 endpoint 标志。E3 增配对、组别、疑停版本、指令、疑停时长及标定和禁动判读。仅 preview 写视觉复核，可测时两组 XY 同时给出，不可测时 vision_xy_mm 为 null 且 preview_available=false。E1、E2 及 E3 其余组 vision 为 null。
- E4 增 pose、power、sample_s 和标尺帧，E5 增配对、组别、镜像摘要、启动帧及应答、保护检查、冻结规则和同步窗口，E6 增格号、模板、视觉定位及带回检查。具体键名见上表和分实验判据。E5 阈值未定，仍暂缓。

## 单次采集与绑定

在独立授权、核实 IPV、核对设置与输入点列后，由采集程序调用。以下为接口示意，使用现场实参，不负责开串口或运行路线。

```python
from experiments.binding import record_run

with record_run(experiment, ipv_reply, settings, points, tags) as tap:
    # 此处由调用方完成一次授权的观测，结束事件生产后才收尾。
    errors = tap.finish(ok=session_ok, estop=estop_observed, safety_ok=safety_review,
                        reason=stage_and_reason, vision=measurements, **sop_summary)
```

- 运行目录为 experiments/runs/E*/<run_id>/，逐次备份。绑定任选其一，执行或点动在启动前用 `tap.bind(session)`，Bridge 构造时传 `tap=tap`。完成回调已给结果时可省 ok。停采并确认生产者不再写入后才能 finish。安全项由现场提供，未知填 None，不能以命令完成代替。异常和未收尾为 aborted，errors 非空禁止采纳。
- 时钟默认自建档起计毫秒，或传 clock 为单调毫秒函数。单轴位置帧存 target，组帧、KMS、IP 控制和停止等保留原 packet，包括原时长。PRAD、BUS 按解析结果存 read，失败保留 null 和原因。IPQ 无实测含义。E4 静态独立采样可逐条用 `tap.read(axis, p, sample_s=sec)`。专门的终点三读逐条标 endpoint=True，summary.endpoint_reads 按轴保存原序列。禁止重复接入同一读数。
- `tap.compare(ref, sample, board, sparse, confirmed)` 返回原定格复核结果并暂存视觉字段，收尾时可用补齐元数据的 vision。通用点动、执行与普通回放并不保证 SOP 所需的三读或单条命令，不能补造数据。网页未默认启用，人工阶段、标尺、分组和视频仍由调用方提供。上机前须在独立测试目录检查写盘和备份能力。

[E5 视频阈值与同步方案](../docs/reviews/E5_视频阈值与同步方案.md)只用于离线推导未冻结候选。

## C1 跨格成本

按[协议](../docs/protocols/跨格成本对照.md)复制 [JSON 空台账](templates/C1_cost.json)，执行 `python -m experiments.analysis.cost <台账.json>` 重建 tables/C1_cost.csv 和同名 Markdown。按台账 id 回查，空表不代表零成本。

## 计划与预检

在干净的采集提交上运行 `python -m experiments.plans E3`，或 `python -m experiments.plans E1 --params '<JSON对象>'`（E2 同理）。把标准输出作为 UTF-8 JSON 保存到仓库外，保留独立登记的 manifest 摘要。使用相同 Python 版本，seed 来自 analysis.common。去掉 manifest.sha256 后对键排序、紧凑 UTF-8 JSON 取 SHA256。预检用当前提交和参数重建全文，仍需人工对照已冻结摘要，防止换用另一份自洽计划。

- E1 的 safe 按字符串轴号 0 至 5 提供各轴已核定的 [低侧进入点, 网格下端, 网格上端, 高侧进入点]，count 为 9–11。按 SOP 轴序，每遍正扫再反扫。outside_entry 指换向前另行核实起点。required_start_p 为计划要求，tags.start_p 必须另取实测。只有脉冲范围不足以证明安全。另按 RATE、ACCEL 与净空审核时长。
- E2 传正整数 step_p 与已核定 start_p，按最短 T 限制下行步长，分块打乱时长，每次回起点另行确认。E3 每个 pair 内打乱三个组。两种计划都避免跨块相邻重复，均不调用设备。
- 先备妥 experiments/runs 和独立备份目录。用 `python tools/preflight.py --dry-run --experiment E4 --backup <目录> --min-bytes <预算字节>` 做离线检查。E1–E3 另加 `--plan <文件>`。两处均查剩余空间和权限，不写测试文件，不能证明实际介质可持久化。E4 首次只做静态测高，E5 不在预检放行范围。
- 仅现场人员可在独占端口、控制器空闲、无板端任务时将 --dry-run 换成 --port 及实际端口名。逐项确认急停、独立断动力、全程净空和手撤离。只查 IPV 和各轴一次，IP1 的 000 用 BUS 诊断，IP2 用 PRAD。任何失败仅报告，不切模式、不清零、不写参数、不自动重试。检查后关闭端口。重新连接、状态变化或保护报警须重新人工审核。

## E4 静态采集

上机前可先跑 `python tools/rehearse_e4.py` 做[六姿态离线演练](../tools/rehearse_e4.py)。假链路和合成图仅用于检查流程，不得混入正式记录。重跑用 `--out` 指定独立空目录。

仅现场预检通过后执行 `python tools/collect_e4.py --port COM13 --pose <姿态号> --power <供电工况> --batch <批号> --condition <工况号>`。逐项输入“确认”。事先启动独立侧视记录，对齐屏幕 UTC 和单调时钟标记。每个时点交错读 001–003 各三次，同轴回包后至少等 100 ms，000/004/005 各一次。recording.json 保存查询时点和轴序。串口关闭后如实回答是否急停、全程安全是否通过，未知留空即不采纳。

成功采集的 summary.vision 为 null，暂缺 vision.json，完整合同此时不通过。后续只可独占新建视觉文件。失败或中断保留原目录，禁止补采。离线用 `python -m unittest discover -s tests -p test_collect_e4.py` 注入假链路，合成目录与正式数据隔离。

### E4 组装三步

1. 在每个成功目录中保存五张原图，按秒数顺序运行 [点选工具](../tools/e4_mark.py) `python tools/e4_mark.py <运行目录> 0.png 1.png 5.png 10.png 30.png`。逐点给出正的像素误差界，或手填 UTF-8 E4_marks.json。按 [E4 标注字段](E4_重力下沉.md) 逐项确认并提供 span_mm、s、image、zero、upper、tip。组装器复用 measure_e4 计算比例和误差界，标注无需填模型高度。不得预写 vision.json。
2. 逐目录执行 `python tools/e4_finalize.py <运行目录> <运行目录>/E4_marks.json`。从 trace 取各时点肩肘腕中位数及其余三轴单读，调用 e4_fk。可指定 --calibration 或用 --fk 给出同批五帧 e4_fk 导出作一致性复核。先检查候选合同，再独占写入并回读。已有文件（含 null）、失败、确认缺失或校验报错均停查，保留全部原件。
3. 最后一次可加 --analyze 检查完整 6–9 姿态并在 runs 所在基目录出表，或加 --out <独立目录> 指定表图位置。若未加，逐次校验后运行 `python -m experiments.analysis.e4`，检查 tables/E4_height.csv、同名 Markdown 与 figures/E4_height.svg。不能删掉失败目录凑批。

停止写入后执行 `python tools/backup_runs.py --backup "<独立备份目录>" --name <新归档名> --dry-run` 预览 runs/E*，去掉 --dry-run 复制到新子目录并按 manifest.json 逐文件复核 SHA256。归档名仅用英文字母、数字、下划线和连字符。复核失败保留副本并停查，不能只凭清单存在判定成功。

## 可观测性分析 C3

运行 `python -m experiments.analysis.observability` 从 E0 重建 [C3 表](tables/C3_observability.md)和[推算说明](../docs/reviews/采样可观测性.md)。默认统计严格超过 100 ms 的间隔。可用 `--threshold 80 --fps 30 60 --out logs/c3` 在独立目录扫描。采到回读只表示时间覆盖，不能据此认定疑停或放行 E5。

## 功效分析 C2

运行 `python -m experiments.analysis.power`，用 endpoints、holdout、response 三张历史表重建 [C2](tables/C2_power.md) 和[假设说明](../docs/reviews/样本量与检出能力.md)。用 `--out logs/c2` 可单独复算。仅为设计模拟，不进入论文运行结果表。E5 仍暂缓。

## 上机前离线演练

运行 `python tools/rehearse.py --out <空目录>`，默认 logs/rehearsal/。重跑另选空目录，核对 report.json。仅 002 合成网格，参数和读数均为接口测试常量。计划包带 synthetic 标记，不能直接交预检。E5 只读取原预注册测试的固定合成夹具，不读写现场规则或冻结候选。临时论文表仅复用排版，正式导出仍拒绝合成运行。

## 离线复核

运行 `python tools/check_safety_contract.py`，逐项与 Git 中 `ad418f4` 的保护函数和常量比较语法树，另核对保存设置、高度下限取消说明及 E5 暂停条款。缺基线、缺实现、代码变化或配置不符均返回非零。即使是无害重构也须复审。检查范围限于列出的路径，不能证明硬件急停或租约生效。005 的 1500 P 是零位，视觉抓取的闭合上限为 1444 P，平滑端点不补 003 和 005。

- 重建论文表后运行 [check_docs.py](../tools/check_docs.py)。检查仅在临时目录重算，不覆盖实验目录。E1–E6 无归档且无表时列为未比对。
- 用 [bench_motion.py](../tools/bench_motion.py) 比较同一录制的规划，用 [tune_motion.py](../tools/tune_motion.py) 复查运动窗口，用 [analyze_endpoint.py](../tools/analyze_endpoint.py) 复核补发前后读数。参见[参数手册](../docs/参数手册.md#终点补发逐轴覆盖)。
- [候选随机回归](../firmware/harness/test_fuzz.py)只在 MinGW 虚拟总线运行，见[注入范围与结果](../docs/reviews/002_实验固件_候选修复.md#随机属性测试)。
- 运行 [离线审计](../tools/audit_offline.py) 检查导入副作用和帧字面量，逐项复核[审核记录](../docs/reviews/离线审计.md)中的失败。

## 平台轨迹离线核查

```powershell
python tools/analyze_stream_trace.py --index logs/e3_full_index.json --nominal 1329,1959,2007,656,1425,1413 --out logs/r13/full
python tools/analyze_stream_trace.py --trace "logs/e3_gate_full_*_p*.json" --nominal 1329,1959,2007,656,1425,1413 --out logs/r13/gate
```

只读本地 JSON。可重复指定 `--trace` 文件、通配符或只放轨迹的目录。原始对象含 `columns/samples`，包装对象可含 `trace/group/pair`。`--manifest` 与 `--index` 等价，接受如 `[{"file":"a.json","group":"baseline","pair":1}]` 的清单，路径相对清单文件。仅给清单时按清单取样。一次只分析同工况、同名义终点的一个批次，另查未列入清单的失败记录。省略输出目录则只打印，指定时在 logs/ 或临时目录新建 report.md、runs.csv 和 summary.json，拒绝覆盖。

每轮六轴各三读，以首轮之后的目标划分补发轮次，逐轴记录目标与时刻。原始样本恰达平台 6000 条缓存上限时标记可能截断，包装记录另核对计划逐轴指令数。首三读极差超过平台追加门槛（000 为 25 P，其他轴 8 P）且该轴确有六读时，按平台口径保留六读中位取整和全距，单列追加复核，不进入恰三读配对。仅按完整配对统计最终中位减名义，缺读、中止和缺配对单列。沿用配对重抽和符号检验，超差、三读不稳、时间戳重叠保留供诊断。无 Recorder 单次合同、疑停与视觉复核，不能代替正式 E3。

### 主机发送时刻与块间隔

[时序复核](../tools/analyze_stream_timing.py) 用原路线、偏置表和对应门限重建计划，核对参数、段界、计数、组帧、逐条轴号、目标与时长。原始五列没有逐事件计划时间，无法仅凭轨迹直接算绝对偏差。旧全量反解批次没有门限字段，用 0 复算。使用 `--index`、`--route`、`--table` 和 `--gate` 指定输入。

`twin_server.py` 的 `_native_tick` 以 epoch 加计划偏移得到 due，到期后写串口，返回后取单调时钟 sent 并把相对 epoch 的时间四舍五入到毫秒。同组轴共用时间戳，`pb["sent"]` 是事件计数。read 和 endpoint 是读后时间。补发在逐轴写入前统一取戳，分析止于首个 endpoint 或 fix。不能用这些戳推断总线到达或机械响应。

每轴比较当前与上一运动目标的记录时间差和计划时间差。记录间隔减前一指令时长为余量，负值提示可能重叠。上一帧较晚、下一帧准时也会压缩间隔。只读分析不调整调度或余量，是否实际打断仍需独立总线证据。

## 录制与偏置表覆盖

```powershell
python tools/audit_bias_route.py logs/e3_route_full_coverage.json --table logs/r11/combined_bias_table_all.json --plan --out logs/r13/route
python tools/audit_bias_route.py --table logs/r11/combined_bias_table_all.json --json
```

省略录制时只读仓库示教文件。可重复传入不含重复轴的 `--table`，默认只审计，`--plan` 加做离线规划，可用 `--tier`、`--bias-gate-p` 比较。逐 P 调用反解，列出正反向可解的连续区间，保留内部缺口。余量按原始点、清理路点与 S 曲线并集对表范围计算。建议在并集范围内保留最长连续双向可解整数区间，等长取低端，空交集无收边方案。实际规划仅对未门控的运动块按方向反解，以计划报告为准。越界轴可能回退名义指令，安全检查拒绝计划时返回非零。工具不写回录制，收边后仍须另核净空和限位。

## 规划时间与内存

```powershell
python tools/bench_plan.py --repeat 7 --memory --out logs/r13/bench
python tools/bench_plan.py --synthetic 301 --repeat 3 --json
python tools/bench_plan.py --recording logs/e3_route_full_coverage.json --table logs/r11/combined_bias_table_all.json --repeat 5
```

仅测内置三档的 `plan` 调用。每档先预热，逐次核对完整计划 SHA256。独立加跑一次测 tracemalloc 峰值，不代表进程总内存。给表时另测前馈，拒绝原因保留并返回非零，不降低安全门。输出目录须为 logs/ 或临时目录下的新目录。

本机 Windows 11、AMD64、Python 3.14.2、NumPy 2.5.3，91 点原件，关闭前馈。cProfile 初测三档共 0.502 s，其中分块搜索 0.420 s。将运动轴切列移到候选循环外，保留相同运算顺序、阈值和检查。交替各测 8 次，standard、degraded、fragile 的中位耗时分别约 85→58、143→100、202→140 ms。另一次优化后各测 7 次约 48、59、83 ms，跟踪峰值约 0.96、1.10、1.43 MB。系统负载会影响结果，只作量级参考。两条实录 × 三档 × 关闭、全反解、12 P 门控共 18 种配置，以及 40 条固定种子合成路线，优化前后紧凑 JSON 或拒绝原因一致。145 点路线带表时降档与脆弱档仍被拒绝。

## R16 合成反例与低速档拒绝

```powershell
python tools/reproduce_base_chord.py --out logs/r16/chord
python tools/fuzz_planner.py --seed 20261221 --count 10000 --out logs/r16/fuzz
python tools/diagnose_bias_rejection.py logs/e3_route_full_coverage.json --table logs/r11/combined_bias_table_all.json --out logs/r16/reject
```

前两项使用合成输入。第三项需另备原件，按合并表和两张单轴表逐档核对。Fuzz 告警或异常、诊断中有拒绝行时返回 1，结果仍写入指定的新目录。两种报告均不能用于正式实验入库。详见[风险清单](../docs/reviews/离线风险清单.md)与[离线交接手册](../docs/离线复现与交接手册.md)。

## 离线输入边界

平滑配置拒绝重复键、非数值与非有限阈值、非法档位和非整数毫秒值。表的 range 与 targets 均须为整数 P。E1 的 000 固定时长不足 300 ms 时在预览阶段即拒绝。CSV 必须有完整字段、UTC 起始时间和可区分的同轴时刻。配对统计拒绝空差值、布尔值和非有限值，单对不估样本 SD。上述拒绝不改变预注册判据。
