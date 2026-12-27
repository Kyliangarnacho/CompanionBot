# 后续开发策略与任务清单

[架构总览](ARCHITECTURE.md) · [当前状态与历史证据](../CURRENT_STATE.md) · [正式交互与调试](RUNTIME_ARCHITECTURE.md)

**建议先做到 Lite A 能说明自己为什么禁止输出，并能在受保护条件下可靠停下。** 这是从仿真迈向实体的最短可检验目标。下一批软件工作不依赖采购，书店仿真继续作为交互和导航的回归基线。Full 的制造问题及人物感知的时效问题分别处理，避免把两者都变成底盘调试的前置工作。

下列优先级是基于当前工作区的开发建议。复选框代表尚未完成的后续交付，不改变固件、采购、试车或运动资格。设备、研究工程及其证据的路径按本地工作区列出，部分未纳入版本库。

## 第一批先做什么

| 优先顺序 | 交付 | 解决的问题 | 可以并行的工作 |
| --- | --- | --- | --- |
| 1 | H1 故障捕获、H2 只读初检 | 驱动短故障可能漏读，首次接线时无法区分通信失败和缺少资格 | C1 对照原始角速度和估计，A1 修正后端标识 |
| 2 | H3 当前会话身份、H4 有限操作验收 | 文件配置正确仍不能证明串口对端匹配，既有 PTY 从导航服务开始 | V1 补齐观测评测的就绪时间，R1 保留基础回归 |
| 3 | D1–D3 实体分段验收 | 在实物上分离传感、保护、平衡与停止问题 | 无设备时继续软件回归和只读数据分析，实体项保持待测 |
| 4 | F1–F2、V2–V4、T1 按独立条件推进 | Full 导航、社会导航和真人跟随各有不同的资格缺口 | 任何一项通过都不自动开启另一项 |

## 无设备即可推进

- [ ] **H1　验证 Lite 驱动短故障能否被捕获。** 负责模块为 `firmware/boards/nucleo_g474re`、`firmware/app` 和 `firmware/test`。当前 [board_io.c](../firmware/boards/nucleo_g474re/board_io.c) 在常规传感读取时轮询 PC6，[GPIO 初始化](../firmware/boards/nucleo_g474re/Core/Src/main.c) 只为 IMU 的 PC4 启用 EXTI。TI [DRV8833 数据表 Rev. E，§6.5、§7.3.5.1](https://www.ti.com/lit/ds/symlink/drv8833.pdf) 给出的过流重试时间典型值为 1.35 ms。由此推断，2 ms 轮询缺少捕获所有短故障的保证，实板是否漏报尚未知。
  - 先在 HAL 夹具中改变故障沿相对控制 tick 的相位，覆盖短于一拍、跨拍、持续拉低和恢复。分别记录输入沿、锁存、禁能、后续 PWM 与恢复条件。比较正常控制和维护模式。
  - 若复现漏报，评估在板级捕获并锁存故障沿，保持原 MCU 安全仲裁。验收要求已捕获故障不能因引脚回高自动恢复旧输出，正常路径和 Full 引脚行为不退化。软件夹具不能证明物理脉宽或关断时间，留给 D2 测量。

- [ ] **H2　拆开初检的三个结论。** 对照 `tools/hardware/commission.py::inspect`、`tests/test_commissioning_checks.py` 与 Lite 发布包的 `Build_and_First_Boot.md`。默认固件允许原始响应，同时保留未标定位和资格缺失故障。当前严格检查会报失败，不能据此断言串口不通。
  - 输出分别说明原始通信是否连续、标定是否有效、是否获准执行。用无数据、混会话、只有原始数据、意外 armed、真实故障和合格静止记录覆盖各分支。保留严格检查失败及非零退出，不把收到数据当成放行。
  - 校正初检采集窗口。原 45 s 会话中四段采集已占 44 s，未计启动、命令切换和反转。按独立会话保存原始帧、方向、序列号及停止原因，避免后半段无数据被误判为硬件故障。

- [ ] **H3　把固件匹配绑定到当前串口会话。** 复用 `firmware/app/identity.c` 和 `tools/embedded/firmware_identity.py` 的 8/132 只读身份协议。当前 profile 核对本地证据、设备身份，独立工具另开串口做比对。建议由唯一 [mcu_bridge](../ros2_ws/src/companionbot_control/src/mcu_bridge.cpp) 在同一会话确认运行固件，核对目标变体、可用的 operator 字段和标定 SHA。
  - 先固定旧固件兼容范围，以 PTY 覆盖 A/B/Full 混接、SHA 不符、无应答、换 session、重启与正确匹配。身份未知时不发运动参考，不影响只读定位故障，也不允许第二个串口所有者。匹配成功仍需原标定、反馈和物理 arm。

- [ ] **H4　覆盖 Lite A 文件请求全生命周期。** 依赖 H2、H3。扩展 `tools/verification/verify_hardware_motion.py` 的软件夹具，覆盖 `hardware_profile.py::run_profile` 的有限操作分支，使用测试边界注入设备和时间，正式预检继续拒绝 PTY。
  - 以合法零参考、有限前进和转向为正例。改删文件、超时、取消、失联、旧反馈、时钟映射失效、重启和退出分别留证。核对授权 epoch、实际发送的块与 yaw、MCU 制动原因及旧任务不恢复。断链时区分“请求停止”“收到停止”和“本地超时制动”。无实物确认时 `physical_disarm_confirmed` 必须为 false。

- [ ] **C1　只读追查 Lite 名义工况的角速度超限。** 用下表的既有 trace，先按采样时刻、控制时刻和事后姿态对齐原始陀螺、估计角速度、编码器计数、限幅与 PWM。各自报告相位、幅值和时延，区分真实模型振荡、估计误差与控制限幅。若时基或独立参照不足，明确缺少的测量并停止归因。先不重新综合 K，不改变 Q/R、周期或原收敛判据。

- [ ] **A1　让交互日志说清执行后端。** [session.py](../ros2_ws/src/companionbot_behavior/companionbot_behavior/runtime/session.py) 已选定执行后端，[interaction_bridge.py](../ros2_ws/src/companionbot_behavior/companionbot_behavior/ros/interaction_bridge.py) 的事件和诊断仍写死 `fake`。复用会话选择，核查 Supervisor 本地拒绝、[Nav2 反馈](../ros2_ws/src/companionbot_behavior/companionbot_behavior/runtime/nav2_backend.py) 与默认字段。
  - 用 Fake、Nav2 仿真、硬件后端软件夹具核对 manifest、typed 状态、任务反馈、事件和诊断。覆盖离线模型配 Nav2、拒绝、取消、无设备和休眠。三类测试都不得把 `hardware_execution_ready` 当作已通过。保留语音打断、休眠零问答取帧、目录歧义和旧任务反馈隔离回归。

### C1 的数据依据

对 `models/minisegway/V1_Lite_Build_Release/cost_revision/results/nominal_final/` 的既有 `trace.npz` 只读复核，按 `tools/hardware/closure_dynamics.py::run_case` 使用最后 0.5 s，即 `time_s >= time_s[-1] - 0.5`。原始 3,999 行中末段 250 行，名义角取自 `summary.json`，判据见 `check_input.json`。这是一次无载、相对名义角扰动 2° 的 8 s 仿真。

| 原收敛项 | 末段绝对峰值 | 上限 | 超限采样 |
| --- | ---: | ---: | ---: |
| 事后 pitch 相对名义角误差 | 0.4566° | 0.5° | 0 / 250 |
| 估计俯仰角速度 `theta_dot_est_rad_s` 转为度每秒 | **11.7231°/s** | 2°/s | **194 / 250** |
| 事后车速 | 0.02906 m/s | 0.03 m/s | 0 / 250 |

这一段另有 108 个 `command_saturated` 样本。只有角速度一项超过上述收敛门限，现有数据不足以判定限幅导致振荡。原结论仍为 `settled_original_bands=false`。禁止用事后姿态代替控制器输入。`check_lite_cost_nominal.py` 会保护已存在的 `control.json`，分析时直接读既有文件即可。

## 有实物后按顺序验证

Lite 的器件、供电、操作限制和首次试车流程以 `models/minisegway/V1_Lite_Build_Release/` 内的 `qualification.json`、`Purchase_Guide.md`、`Build_and_First_Boot.md` 及 `cost_revision/Power_and_Safety.md` 为准。采购条件仍须核对实际 SKU、供货确认和整篮金额。以下是验收顺序，不构成付款、烧录、上电或试车授权。

- [ ] **D1　禁能状态下建立真实基线。** 按 H2 分列结果。验明板卡、装配、供电、固件和读回身份，A 在原生 Pi 5 上复核构建与预检。保存六面 IMU、偏置、手转双轮正反方向与尺度、DRDY、实际读出、估计时刻及时间不确定性。缺有效测量时保持 unavailable，不能把 Lite 的控制反馈当 Full 空间资格。
- [ ] **D2　先验证保护，再进行受限台架检查。** D1 之后，由现场负责人按既有手册在受保护条件下执行。记录物理失能、nFAULT 捕获、复位、断链、极性、供电与回灌峰值、温升和 MCU 最坏观测耗时。对照 H1 记录故障边沿到驱动禁能的实测时间。禁止从占空比推定实际转矩。任何未解释的故障、异常供电或超期都保留记录并停止升级。
- [ ] **D3　受保护静止平衡，再验证有限运动。** 由负责人核验 D1、D2 和原试车条件，首次试车许可与最终验收分列。先记录零参考下姿态、角速度、饱和、停止与失联。静止平衡和原安全条件满足后才验证有限前进、转向、撤权及再次显式授权。A 按 H4 对照，B 若实际选用则独立验证按键松开、同时按下、到期及硬停止。A/B 结果不可互认。
- [ ] **F1　单独关闭 Full 的设计缺口。** 逐项回应 `models/minisegway/v1_hardware/qualification.json` 的供电保护窗口、再生能量、USB 与风扇预算、驱动热保护、机械承载和安装线束问题。每项留设计依据与实测需求，未闭合时维持 HOLD。
- [ ] **F2　Full 先验传感与定位，再验任务。** 依赖 F1 及 Full 自身的标定和底盘保护证据。在目标机核查驱动锁定版本、D435 同帧与外参、LiDAR 首束时刻、MCU 映射、唯一 TF 来源和缺失时的拒绝。先做静止观测与定位，再按独立实机方案验证目标、撤权和停稳。不能沿用仿真安装几何或把 PTY 结果记作实体结果。

## 观测与导航研究

当前 `models/minisegway/observable_encounter_v1/qualification.json` 的 WP2–WP5 显示，候选 C 在独立数据和新保留集均有表面纯度失败。8/15 Hz 两次试验的有效位置最大间隔为 16.000/16.068 s。规划器还在 201 ms 读过缓存代价。**提高相机或代价地图频率无法单独回答这三个问题。**

- [ ] **V1　使覆盖率可以复算。** `verify_social_shadow.py` 已记录 `readiness_events` 和 `all_active_first_observed`，`qualify_encounter_rgbd_online.py` 仍固定输出空值。记录器在首次观察到某节点 active 后停止轮询该节点。因此该字段只能证明各节点都曾 active，无法证明同时就绪或实际切换时刻。
  - 先核对时钟、节点集合、运行区间与退出宽限期。若评测要求同时就绪，补采每个节点的状态变化和退出证据，再确定有效区间。旧记录缺证据仍为 unavailable。测试缺锚点、乱序、节点中途失活、真实无人、漏检和多人物。无人帧不填入有效覆盖分子。
- [ ] **V2　按每名可见人物验收几何与时效。** 依赖 V1。沿用固定场景、保留集、独立可见性和实际 Costmap 更新时刻。按 `models/minisegway/social_navigation/config/acceptance.json` 复核逐人覆盖 ≥95%、来源与可比较主机年龄各 ≤200 ms，报告漏检、拒绝、缺帧、最大空窗及分位数。2 Hz 离线标签不能证明连续性。无新增独立证据时停止现有 ROI 搜索，保留生产 A 和全部负结果。
- [ ] **V3　独立验证规划读取和失效撤权。** 可与 V1 并行做无运动验证。以 `verify_social_deadline_action.py` 的 190 ms 写入、201 ms 读取为反例。只有出现能在实际读网格时核验来源期限的接口，才复验边界前、正好 200 ms、超时、清层及重新就绪。无法证明则保持 SHADOW。社会任务观测失效还须经原 Supervisor 和 MotionAuthority 撤权或等待，不能由 Layer 另发 STOP 或自动恢复。
- [ ] **V4　有条件地比较动态场景。** 仅当 V2、V3、固定配置启动回归、制动范围、资源和证据绑定均合格，再评审独立仿真实验。先证明 BASELINE 与 SHADOW 的主网格及控制历史一致，候选仅在 global 合并偏好，local 保留物理 Inflation。固定世界、传感负载、路线及种子，报告所有失败、等待、取消、接触、净距、侵入时间、完成率和路径开销。现有 launch 仍按双层配置，不能仅翻转资格布尔值。
- [ ] **T1　真人跟随单独验收。** 先离线验证同一采集来源下的 Master 关联、换人反例、丢失重获、距离误差、历史姿态与时延，再验证扫描净距、制动、模式互斥和撤权。沿用[原生 Follow 合同](../models/minisegway/native_runtime/follow_native_contract.md)与[障碍检查记录](../models/minisegway/native_runtime/follow_clearance_audit.md)。缺少任一合格输入时，保留 FOLLOW 拒绝和 GUIDE_TO 不受无关视觉失效影响的测试。社会导航合格也不能替代这组检查。

## 上游调研如何影响决策

| 上游依据 | 复用与适配 | 放弃的路线 |
| --- | --- | --- |
| [TI DRV8833 数据表](https://www.ti.com/lit/ds/symlink/drv8833.pdf)，§7.3.5 | H1、D2 区分芯片过流重试和整机故障锁存，记录故障沿及禁能响应 | 用限流电阻、额定值或一次轮询结果证明整机保护和连续转矩 |
| [ROS 2 Jazzy 实时编程](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Tutorials/Demos/Real-Time-Programming.rst)、[消息流因果分析论文](https://arxiv.org/abs/2204.10208)与 [Jazzy 追踪点](https://raw.githubusercontent.com/ros2/ros2_tracing/jazzy/tracetools/include/tracetools/tp_call.h) | 先用本项目有界 trace 关联源、写入、读取和消费，证据不足时再增加 callback 与调度观测。Pi 调度与 MCU 本地时限分开评价 | 以平均帧率推断最坏时延，或用时间上最接近的消息猜测因果 |
| [Jazzy QoS](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst) 与 [Nav2 1.3.12 AMCL](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/amcl_node.cpp) | 保留 AMCL 晚订阅所需的 transient-local 配对，独立检查当前定位与 TF | 收到保留 pose 就宣布当前定位有效，或对所有传感器统一改 QoS |
| [realsense-ros 4.56.4 的 publishMetadata](https://raw.githubusercontent.com/realsenseai/realsense-ros/4.56.4/realsense2_camera/src/base_realsense_node.cpp) | F2 复用帧号、时间戳和设备时钟域，按序列号与启动会话校验映射和同步证据 | 仅凭 Header 相等或驱动开启同步推定曝光时刻合格 |
| [PlannerServer](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_planner/src/planner_server.cpp)、[Smac2D](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_smac_planner/src/smac_planner_2d.cpp) 与 [RPP costConstraint](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_regulated_pure_pursuit_controller/include/nav2_regulated_pure_pursuit_controller/regulation_functions.hpp) | 1.3.12 中等待 current 与锁住网格分别解决更新状态和并发访问，RPP 用膨胀模型从 cost 反解距离。V3、V4 分别验证读取时效和物理代价语义 | 通过延长 TTL、提高频率或把人物软代价混入 local 来绕过读取时限 |

## 如何判定一次迭代结束

- [ ] **R1　按改动范围复验。** 交互改动覆盖 Fake、回放、取消和退出。导航改动复验建图保存加载、AMCL 晚订阅、重复目标与 pending-resume 取消，沿用[书店门限](../models/minisegway/retail_navigation/acceptance.json)。控制或协议改动复验原生对照、MCU 撤权、桥接故障、对应板级 host 测试与 ARM 构建。纯文档变更只检查内容、路径和链接。
- 单次实验固定一个假设、输入哈希、场景和判据，在所属工程的独立会话保存正反例。分别列明软件夹具、物理仿真、目标机和实物证据。已有严格 SAFETY 时间对照超差与社会层 CPU 增量超预算仍记为失败，不能用其他测试通过冲销。
- 写回实际结果、未覆盖项和证据链接到 [CURRENT_STATE](../CURRENT_STATE.md)。只有相关判据已满足才勾选任务。新增放行必须回到对应资格文件及原有权限链，本清单没有放行效力。
