# 实验记录合同 v1

每次运行独立目录 runs/<run_id>/，一次只授权一组。E0 为历史导入，随库保存。新 runs 默认忽略，须另行备份。原始数据一次写入，分析只读。失败和中途停止也留档。不得覆盖、拼接为成功或自动重试。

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
