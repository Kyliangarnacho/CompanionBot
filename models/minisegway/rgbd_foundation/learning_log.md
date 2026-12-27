# Native Baseline Consolidation & RGB-D Foundation — learning log

本文件仅记录本工程可复用结论、失败机制和取舍；原始数据留在 `results/session_20261026/`，验收状态由唯一 final_report 维护。

1. 原生 ReferenceBlock 微基准的改善不能外推 whole-physics 提速。唯一固定输入复现中控制与物理 exact，但两个 SAFETY double 时间字段仍超过原严格容差。tick 等价只能解释表示来源，不能改写 FAIL；整机约1%的变动不足以支持长期重构。
2. RGB 与 depth 的近似发布时间不是同帧证据。同 snapshot、相机、epoch、sequence 和独立源时间证明配对；Header 的整数纳秒应与 source double 的显式 ns 转换比较，不能对转换后的浮点秒误用 exact。这个新夹具修复不改变旧 parity 容差。
3. MuJoCo 官方 Renderer 的 depth 已是 optical Z metres，不能再次做 OpenGL buffer 转换。RGB 轮廓抗锯齿和 depth raster 边界可不一致；验证解析上已知的内部射线，真实 ROI 仍须拒绝混合背景并表达不确定性。
4. 仿真 /clock 变慢时，ROS source age 可低于真实端到端 wall age。只在已证明同 Linux boot/CLOCK_MONOTONIC 时计算 snapshot→消费年龄；producer 和最终 recorder 都检查200ms，陌生时钟报告 unavailable。有效历史观测不能被后到的消费者当作当前事实。
5. 初始640×480/15Hz实际渲染 P50约91ms/P95约152ms，不能持续供应66.7ms预算。明确保存失败后调整虚拟采集8Hz；不改分辨率、原200ms门禁、控制周期或机器人 plant。实体 D435/Pi5 需重新测量。
6. 大图传输必须查实际中间件和官方源码。Fast DDS2.14.6默认512KiB SHM segment小于单幅图像；不能直接把损失归为UDP。标准participant XML可有限验证容量，作用域只限本工程进程，不改全局sysctl、可靠性和history。是否采用由实际对照决定。
7. 可见躯干表面不是人物中心。GT 评价须区分 actor origin偏差、posed-skin表面距离和对应射线Z差；稀疏严格同source样本不足时保留缺失，不能按邻近时间偷偷配对。完美虚拟深度不等于真实设备精度。
8. source/epoch隔离、原检测person类别和独立时间TF比引入复杂预测器更先决。短期速度在odom坐标估计，证据不足/失效/重获就unknown；相同外观的两个资产实例不是已验证的永久身份。
9. 原depth算法可原地封存：正式owner禁用metric worker，旧simulation adapter永久motion-invalid，历史数学/证据和imports保持。新的RGB-D不恢复FOLLOW、不自动fallback、不接Costmap，才能独立检验感知事实。
10. 首帧DDS discovery存在graph端点已显示但best-effort reader尚未匹配的短窗口。软件夹具等待真实端点并留有限startup settling；不改采集戳、不补旧帧、不放宽freshness。首次失败和原因均应保存。
