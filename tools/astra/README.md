# Astra 归档

五个工具和 tests/ui 的三个测试来自 G:/Codex/Jibot1_IP2/check/visual_endpoint/grip_hold，操作说明见 docs/reviews/指尖外形与保持监测.md。改了测试相对路径与 Playwright 导入。stage_hold.py 依赖 original/ 旧树，会写文件，勿在主线执行。build_shape.py 与 shape_base.js 用于历史模板生成，成品已经入库，不要覆盖。

在根目录运行 node tests/ui/test_live_pair.cjs（合成帧）。python tools/astra/check_shape.py 需要 NumPy、OpenCV 和 Node，会以 stdin 驱动 test_shape.cjs。templates.py 指向三张临时剪贴板 PNG，本机 12/19 复查三张都能解码，但未收编私人截图，清理 Temp 后无法重建或复验。13 个衍生用例与模板同源，不能当新场景准确率。

verify_browser.cjs 需 Node 可解析 playwright、Edge、隔离的 127.0.0.1:8766 工作台和画面服务。命令 node tests/ui/verify_browser.cjs stage，读取仓库 twin_ui。禁止连接真机做脚本回归，本轮未运行浏览器。
