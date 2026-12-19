# 相关工作索引

离线整理，以下各条均待人工核验原文与出版元数据。投稿前按标识符或期刊题名核对，未核实的引用不进入定稿。这里只说明方法关系，不引入外部性能数字。

## 示范、策略与任务复用

1. Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware，arXiv:2304.13705。ACT 用动作分块学习双臂操作，可与本系统直接重定时脉冲示教的采集代价对照。
2. Mobile ALOHA，arXiv:2401.02117。全身遥操作与协同训练扩展移动操作，提示把示教装置与工位限制计入成本。
3. Diffusion Policy，arXiv:2303.04137。通过条件去噪生成动作序列，本文研究固定路线重复执行中的硬件偏差。
4. OpenVLA，arXiv:2406.09246。开放视觉语言动作模型讨论跨任务迁移，这里的复用范围受四点标定覆盖约束。
5. π0，arXiv:2410.24164。以流匹配生成连续动作，本文将动作生成与实际舵机响应分别评估。
6. SmolVLA，arXiv:2506.01844。轻量化视觉语言动作策略关注部署资源，本文需另计标定和重教时间。
7. ReKep，arXiv:2409.01652。关系关键点约束表达操作任务，本文用指尖和棋盘关系限定静态复核。
8. MimicGen，arXiv:2310.17596。从少量示范生成操作数据，启发将模板覆盖与真实带回成功分开计数。

## 几何、传动与观测

9. A Flexible New Technique for Camera Calibration，IEEE TPAMI。平面靶标求相机参数，用于区分镜头标定与工位四点映射。
10. A New Technique for Fully Autonomous and Efficient 3D Robotics Hand/Eye Calibration，IEEE Transactions on Robotics and Automation。手眼位姿求解说明仅靠顶视平面映射难以辨识高度。
11. Visual Servo Control, Part I: Basic Approaches，IEEE Robotics & Automation Magazine。图像与位姿反馈控制提供术语边界，本文定格预览不构成连续反馈控制。
12. A Tutorial on Visual Servo Control，IEEE Transactions on Robotics and Automation。视觉反馈综述强调观测与控制的耦合，E3 单独统计预览可用性。
13. A Survey of Models, Analysis Tools and Compensation Methods for the Control of Machines with Friction，Automatica。摩擦模型提醒我们避免把方向性稳态偏差全部归因于齿隙。
14. Controlling Mechanical Systems with Backlash—A Survey，Automatica（待人工核验）。传动间隙综述讨论换向非线性，本文仅测同一目标的双向差，不据此估计齿隙尺寸。

## 插补与时间参数化

15. Monotone Piecewise Cubic Interpolation，SIAM Journal on Numerical Analysis。单调分段三次插值为审查段内过冲提供理论背景。
16. A Method for Constructing Local Monotone Piecewise Cubic Interpolants，SIAM Journal on Scientific and Statistical Computing。局部保形导数与板端同向切线及换向归零有关。
17. A New Approach to Time-Optimal Path Parameterization Based on Reachability Analysis，arXiv:1707.07239。基于可达性的路径重定时提示将运动学限值与通信调度分开检验。
18. Jerk-limited Real-time Trajectory Generation with Arbitrary Target States，arXiv:2105.04830。加加速度约束给出进一步平滑方向，当前有限差分检查不保证连续加加速度。
