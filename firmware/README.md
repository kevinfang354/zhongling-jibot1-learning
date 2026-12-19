# F103C8 板卡交接

来源为 G:/Codex/Jibot1_IP2/Board（去掉编译输出）及 Jibot1_STM32_Flow 的 IP1 镜像。app/MDK-ARM/Jibot1_HAL.uvprojx 为 Keil 入口。hex 内是原编译件，非芯片读出。交接记录显示 12/14 主控已用 IP2，本轮未连接。两个镜像 SHA256 见 hex/SHA256.txt。

| 文件 | IP1 | IP2 |
|---|---|---|
| App/jibot_flow.c | $IPV! 应答 @IPV1! | @IPV2!，上传格式不变 |
| App/z_usart.c | 常规 # 帧 | 兼容 @000P-Pdddd!，仅限底座 |
| App/jibot.c | 旧版主控 | 更新版本相关实现 |
| App/jibot_motion.c | 原诊断 | 保持 000 单 @BUS 帧 |
| Core、Drivers、工程配置 | 相同 | 相同 |

## 用户手动烧录和回滚

先断开舵机动力并可靠承托，确保上电安全。实验版回滚优先选 IP2。


1. 先结束示教、回放和视觉任务，机械臂空载并托稳，清空活动区域。旧网页点「断开」，退出占用串口的 Zide、串口助手。确认有可用的旧程序。目录内 Jibot1_IP1_F103C8.hex 是以前工程的编译件，未从当前芯片读出。
2. 打开套件 FlyMcu，点「搜索串口」，选择机械臂当前的 CH340 串口，上次为 COM13。电脑有多个 CH340，勿按设备名猜测。速率 115200，选 STMISP，勾选「校验」。选择 Jibot1_IP2_F103C8.hex。
3. 按套件下载图，底部选最后一项「RTS的高电平复位，DTR高电平进BootLoader」。不修改选项字节、不启用读保护。按住板上 USB 旁的 BOOT 下载键，点「开始编程」，进度开始后再松键。等编程、校验都成功再退出 FlyMcu，松开 BOOT 后复位到正常运行。
4. 如果没有连接成功，先核对端口、占用和下载键时序，暂勿改选项字节。若需回退，按上述方式用已保存的 IP1 编译件重新烧录。新版上位机兼容 IP1。


断开下载工具后单独以 115200 8N1 查询 $IPV!，核对上表，再逐条只读 PRAD。版本不符、总线异常或无法核验时保持停机。禁止自动复位机械臂。协议见 [说明](../docs/协议与实测.md)。

在仓库根目录运行 python firmware/harness/run.py，需 64 位 Windows Python 与项目依赖。只用固定 99 点夹具和 FakeSerial，不加载工作区示教做回放。flow_test.dll、command_trace.csv 是 check 的原始归档，CSV 不随当前规划器更新。可用 GCC 重新构建到临时目录，避免覆盖归档。
