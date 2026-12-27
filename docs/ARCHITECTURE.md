# CompanionBot 架构总览

从[正式入口](../scripts/demo_stage8_interaction.py)出发，先确认本次运行使用哪种后端，再沿任务、传感和执行三条路径定位代码。**书店带路已在 MuJoCo 中完成从任务请求到停稳的闭环验证。** 硬件默认禁能，真人跟随和社会导航运动均未放行。最新结果与报告索引见 [CURRENT_STATE](../CURRENT_STATE.md)，下一步见[开发策略与任务清单](DEVELOPMENT_PLAN.md)。

## 先辨认运行模式

| 要做的事 | 从哪里进入 | 谁提供运动意图 | 实际边界 |
| --- | --- | --- | --- |
| 对话、找商品、澄清和取消 | 正式脚本或 `interaction.launch.py`，默认 `navigation_mode=fake` | Fake 后端给出任务反馈 | 无底盘执行。仿真配置的 `--fake` 单独选择离线语言模型 |
| 在书店带路 | `retail_simulation.launch.py` 的 `localization` 组合，加正式交互的 `nav2` 后端 | 后端申请租约，Nav2 另发速度 | 有版本化地图、AMCL、真实 Action 和 MuJoCo 运动。未连接实体电机 |
| 建图、保存与复查 | `slam_simulation.launch.py` 或书店 `mapping`，离线复查用 `map_review.launch.py` | 仅显式有限路线，或原地平衡 | 走建图实验链，SLAM Toolbox 与 AMCL 互斥 |
| 看空间状态或控制遥测 | `spatial_simulation.launch.py` 默认场景或 `simulation.launch.py` | 有限场景内部输入 | 两个独立诊断各自发布仿真时钟，同一 ROS 域内不能同时启动 |
| 观察动态人物 | 书店 `rgbd_config` 加检测与几何节点，定位组合可选 `SHADOW` | 人物观测没有运动权限 | 默认 BASELINE 不装社会层。SHADOW 单独记录，SOCIAL 被资格检查拒绝 |
| 试验跟随算法 | 合成目标场景或显式研究配置 | 合成目标仅供实验 | 有 KF、Governor、Yaw 与制动检查。正式视觉 FOLLOW 缺合格输入 |
| Lite A 底盘 | 正式脚本的 `hardware` 分支，显式 `v1_lite` | Pi 有限文件请求，未请求运动时仅有条件地维持零速参考 | 只要求 MCU 设备，无 Agent 带路、相机、雷达或任务导航。尚未实测 |
| Lite B 底盘 | 独立编译的本地按键固件 | MCU 本地按钮，按住且最长 2 s | 不能由 A 失联切入，拒绝串口运动接管。尚未实测 |
| Full 候选平台 | 正式脚本的 `hardware` 分支，未指定变体时为 Full | 仅显式合格的任务导航组合复用原 Agent 和 Nav2 | 要求 Pi、MCU、D435、A1。制造与运动仍 HOLD，不继承 Lite 资格 |

所有 launch 的文件位置见 [bringup/launch](../ros2_ws/src/companionbot_bringup/launch/)。ROS 正式入口和根脚本调用同一个 `app.main`，只有根脚本注入硬件启动函数。表中的场景和检查工具都不能代替正式入口。

## 书店带路怎样形成闭环

以“带我去服务台”为例，场馆目录负责解释目的地，地图绑定负责确认该版本的目标位置。后端要同时处理任务结果和运动租约。即使规划成功，缺少有效租约或新鲜传感数据仍无法驱动底盘。

```mermaid
flowchart TB
    U["语音或文字"] --> A["会话 · Agent · 场馆目录"]
    A --> S["BehaviorSupervisor"]
    S --> B["Nav2 后端"]
    B -->|NavigateToPose| N["Nav2 · Smac2D · RPP"]
    N -->|反馈和终态| B
    B -->|NavigationControl 租约与撤销| I["C++ NavigationIngressRuntime"]
    N -->|TwistStamped| I
    I --> M["MotionAuthority"]
    M --> P["TwoPathProducer"]
    P -->|参考块 · yaw · 心跳与安全命令| C["软件 MCU 接收与安全仲裁"]
    C --> R["冻结控制器与轮端分配"]
    R --> W["MuJoCo 物理与虚拟传感器"]
    W -->|IMU 与编码器| E["控制时刻估计"]
    E --> R
    E -->|BalanceState| O["spatial_state · 里程计与姿态"]
    W -->|LaserScan| L["AMCL 与导航观测"]
    O --> L
    L --> N
    L -->|定位与传感健康| I
    W -.-> G["独立事后评测文件"]
```

- **任务**由 [Supervisor](../ros2_ws/src/companionbot_behavior/companionbot_behavior/core/behavior.py) 审核。[Nav2 后端](../ros2_ws/src/companionbot_behavior/companionbot_behavior/runtime/nav2_backend.py) 校验目标、续租和取消。入队、接纳、Action 终态、停止确认分别留证。
- **权限**由 [运动入口](../ros2_ws/src/companionbot_follow/src/navigation_ingress.cpp) 检查发布者、定位和时效，再交给 [MotionAuthority](../ros2_ws/src/companionbot_follow/src/motion_authority.cpp) 核对任务、模式和租约。取消先撤销运动意图，再取消 Action。传感恢复不能重放旧任务。
- **执行**由 [NavigationRuntime](../ros2_ws/src/companionbot_simulation/native/src/navigation_runtime.cpp) 调度参考块和共享 C99 接收、安全逻辑。[冻结仿真运行器](../ros2_ws/src/companionbot_simulation/companionbot_simulation/runtime/) 继续调度估计、控制和物理。建图路线则用 [mapping_motion.py](../ros2_ws/src/companionbot_simulation/companionbot_simulation/runtime/mapping_motion.py) 的 Python producer、内存传输和仲裁对照链。
- **反馈**来自原传感器和估计。物理接触、人物真值、载荷真值和事后误差只用于评测。任务反馈不会写回控制器，ROS 不调度高频控制。

## 两条视觉路径

```mermaid
flowchart LR
    subgraph App["交互进程 · 可选相机"]
        A["RGB 或回放"] --> F["本地最新帧"]
        F --> V["按需视觉问答"]
        A --> D["YOLO · ByteTrack"]
        D --> M["人工选择 Master · OSNet 重绑定"]
        M --> H["身份状态与交互反馈"]
    end
    subgraph Obs["书店 RGB-D 观测 · 独立组合"]
        X["彩色帧与采集元数据"] --> Y["YOLO · ByteTrack"]
        Y -->|PersonDetectionArray| Z["C++ 同帧几何"]
        K["对齐深度 · CameraInfo · 采集时刻 TF"] --> Z
        Z -->|PersonObservationArray| T["记录与可视化"]
        Z --> J["社会代价 SHADOW"]
    end
```

两条路径复用检测方法，各自维护帧来源和跟踪历史。交互的 Master 是选定对象，RGB-D 的 track ID 是临时标识，位置锚点是可见躯干表面。不能按相同数字 ID 跨流配人，也不能把表面点当人体中心或制动净距。

- 正式 [RGB 入口](../ros2_ws/src/companionbot_perception/companionbot_perception/runtime/owner.py) 关闭旧米制深度。单目深度、双 RGB/SGBM、尺度拟合和 `visual_companion_config` 保留为历史研究，不能补齐 FOLLOW。
- 仿真 `rgbd_config` 提供源。检测、几何与记录由验证组合另启。几何节点可保留不超过 0.3 s 的同 ID 短暂漏检历史，显式无效位置会清除该 ID 历史。社会层的方向连续性独立判断，默认关闭。
- Full 已有 `hardware_rgbd.py` 校验 D435 元数据和标定。硬件 launch 不会自动启动人物检测与社会层，社会层的 `ObservationGate` 当前只接受 `mujoco_sim` 时钟域。实体传感与消费链均待验。

## 底盘与本地安全

```mermaid
flowchart TB
    A["Lite A · 有限操作请求"] --> M["Pi · MotionAuthority"]
    F["Full · 具备资格时的导航入口"] --> M
    M --> P["HardwareMotionRuntime · TwoPathProducer"]
    P -->|mcu/tx| B["mcu_bridge · 独占串口"]
    B -->|UART wire v2| R["G474 · 接收与本地 Safety"]
    L["Lite B · 独立按键固件"] -->|仅 B 生成本地参考| R
    R --> C["估计 · LQR · yaw PD · 轮端分配"]
    C --> G["本地 arm 与故障检查"]
    G --> H["board_io · 对应变体的驱动"]
    R -->|STATUS 128 与 SENSOR 129| B
    B -->|状态与映射后的估计时刻| P
    B -->|空间发布启用且数据合格| O["BalanceState 与原空间链"]
```

图示三种互斥部署共用的代码边界。A 和 Full 用串口收取 Pi 指令，B 在本地生成参考。**软件 STOP 可能仍需平衡转矩。** 物理断能由本地电路和 MCU 负责，进程退出、串口写成功或 `SAFE_HOLD` 都无法证明物理断能。

| 事项 | 以哪里为准 | 容易混淆的地方 |
| --- | --- | --- |
| Lite A/B 参数 | `models/minisegway/V1_Lite_Build_Release/cost_revision/` 下的 `hardware_parameters.json`、`control.json` 与 `firmware/lite_A.h` 或 `lite_B.h` | MPU6050、DRV8833、2S。A 的 profile 位于发布包 `software/pi_profile.json`。采购方案、编译匹配和实物合格分别判定 |
| Full 参数 | `models/minisegway/v1_hardware/` 中的资格和配置、`hardware/pi5/profile.json` | LSM6DSOX、DRV8874、PH/EN 和 IPROPI 属于 Full。不能套用到 Lite |
| 参考与传输 | [跨语言合同](CROSS_LANGUAGE_EMBEDDED.md) 与 [wire 定义](../ros2_ws/src/companionbot_control/native/include/companionbot/wire.h) | 640 B ReferenceBlock v1 含 25 个 2 ms 样本。UART 外层 v2 与 ROS SourceStamp v2 独立演进 |
| 本地执行 | [固件调度](../firmware/app/app.c) 和 [板级 I/O](../firmware/boards/nucleo_g474re/board_io.c) | 请求、软件限幅、分配、PWM、实际反馈分列。写入获准且无测量时实际转矩仍未知。默认固件禁能 |
| 冻结对照 | [模型与来源](../models/minisegway/README.md)、[控制基线](../models/minisegway/stage4/results/final_baseline/STAGE4_FINAL_BASELINE.md) | MuJoCo 1 ms、控制 2 ms。移动载荷 V1 用传感估计与固定 nominal ID-LQR，Q 执行增益关闭，观测和辨识只诊断。Lite 有独立参数 |

## 改一个功能时找哪里

九个 ROS 包按职责分工。一个包可以产出多个节点或只提供库，一个进程也可以组合多个包。下表的包名省略 `companionbot_` 前缀。

| 功能与代码归属 | 输入 → 输出 | 相邻模块应负责的事 |
| --- | --- | --- |
| [behavior](../ros2_ws/src/companionbot_behavior/) | 唤醒、语音、文字、画面、目录 → 意图、任务、取消、反馈与播报 | 地图目标由绑定文件确认，运动许可交给 follow |
| [perception](../ros2_ws/src/companionbot_perception/) | RGB → Master，或 RGB-D 与历史 TF → 多人空间观测 | 不发速度，不拥有底盘 TF |
| [follow](../ros2_ws/src/companionbot_follow/) | 导航意图、租约与健康 → 运动授权、轨迹块及 yaw。另含跟随估计与规划库 | MCU 最终裁决失联、制动和恢复 |
| [control](../ros2_ws/src/companionbot_control/) | C99 接收与控制、C++ 硬件运行时、串口和空间估计 → 轮端请求、状态与里程计 | 参考生命周期复用 follow。HAL 才能操作引脚 |
| [simulation](../ros2_ws/src/companionbot_simulation/) | 模型、场景、运行器 → 物理状态、虚拟传感与独立评测证据 | 不给估计器注入真值 |
| [description](../ros2_ws/src/companionbot_description/) | 派生几何和 Xacro → 机器人描述、挂载和显示配置 | RSP 发布关节与安装 TF，动态车体姿态由 spatial_state 发布 |
| `social_navigation` | 人物表面 → Nav2 Layer 的限时偏好与诊断 | 不改变物理占据，不申请租约 |
| [interfaces](../ros2_ws/src/companionbot_interfaces/) | 消息、服务、时间元数据、地图绑定与编解码 → 共享合同 | 不维护任务或运动状态机 |
| [bringup](../ros2_ws/src/companionbot_bringup/) | launch、参数、硬件预检、设备时间适配 → 进程组合、合格输入与退出处理 | 不替代应用、定位器或控制器 |

[脚本](../scripts/)负责环境、构建和唯一交互入口。[工具](../tools/)负责资产恢复、配置派生、标定与验证。[测试](../tests/)覆盖跨包行为，包内测试和 [firmware/test](../firmware/test/) 覆盖各自边界。[模型目录](../models/minisegway/)按工程保留配置、原始结果及报告，历史 Stage 编号不表示运行顺序。

## 接口与排查索引

| 遇到的问题 | 先看什么 | 继续追踪 |
| --- | --- | --- |
| 对话正常却没有动作 | `*_runtime.json` 中的执行后端与 `input_id → turn_id → task_id` | [运行接口和进程](RUNTIME_ARCHITECTURE.md) → [任务与取消](RETAIL_NAVIGATION.md) → `navigation_controls.jsonl` 和 `navigation_commands.jsonl` |
| 路径正常却不走或不能恢复 | 租约、速度来源、估计新鲜度、停止原因和 reference epoch | [跟随门禁](../models/minisegway/native_runtime/follow_native_contract.md) → [参考生命周期](../models/minisegway/native_runtime/full_reference_contract.md) → [MCU 安全](CROSS_LANGUAGE_EMBEDDED.md) |
| 里程计漂移、地图缺边或定位不可用 | 传感器采样、估计时刻、坐标轴、轮角、TF 发布者与地图版本 | [空间状态](SPATIAL_STATE.md) → [建图与保存](SLAM_MAPPING.md) → [AMCL 与导航](RETAIL_NAVIGATION.md) |
| 检到人却无位置或社会代价 | 同帧元数据、位置有效位、来源时钟、双年龄和实际读取时刻 | 工作区 `docs/RGBD_PERCEPTION.md`、`docs/SOCIAL_NAVIGATION.md`，以及[观测任务](DEVELOPMENT_PLAN.md#观测与导航研究) |
| 硬件无输出 | 板型、固件身份、标定、设备会话、心跳、参考、物理 arm 及故障 | 工作区 `docs/HARDWARE_V1.md` 的 Full 设备图，Lite 另查该发布包的 `Build_and_First_Boot.md`。两者都先查各自 `qualification.json` |

接口变化更新所属合同，状态与证据更新 [CURRENT_STATE](../CURRENT_STATE.md)，后续工作只在[任务清单](DEVELOPMENT_PLAN.md)跟踪。部分设备、RGB-D、社会层源码与证据目前只在本地工作区，单独签出文档版本无法复现实验。
