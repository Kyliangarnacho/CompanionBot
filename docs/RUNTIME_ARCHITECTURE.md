# CompanionBot 运行架构与数据流

[架构总览](ARCHITECTURE.md) · [导航与任务租约](RETAIL_NAVIGATION.md) · [空间状态](SPATIAL_STATE.md) · [控制与串口](CROSS_LANGUAGE_EMBEDDED.md) · [开发清单](DEVELOPMENT_PLAN.md)

本页说明正式交互的进程、接口和生命周期。九个 ROS 包是代码与安装单位，节点负责通信，进程决定哪些故障可能相互影响。功能边界及跨进程运动链见[架构总览](ARCHITECTURE.md)。

## 入口和后端选择

唯一正式用户入口是 [scripts/demo_stage8_interaction.py](../scripts/demo_stage8_interaction.py)。[interaction.launch.py](../ros2_ws/src/companionbot_bringup/launch/interaction.launch.py) 通过 `ros/entry.py` 调用相同的 [app.main](../ros2_ws/src/companionbot_behavior/companionbot_behavior/app.py)，追加 `--ros`。根脚本额外注入 `hardware_profile.run_profile`。这样 bringup 可依赖 behavior，behavior 无须反向导入部署包。

| 选择 | 负责什么 | 常见误读 |
| --- | --- | --- |
| `--fake` | 选择离线语言模型。正式 ROS launch 默认开启 | 仍可与显式 Nav2 仿真组合，不能据此判断运动权限 |
| `--navigation-mode fake\|nav2` | 会话选择 Fake 或 Nav2 后端，默认 Fake | 仿真 Nav2 还需场馆目录、地图绑定和独立启动的定位图。只启动 interaction 不会启动 Nav2 |
| `--ros` | 增加交互服务、状态、事件和可选感知发布 | Nav2 后端有自己的 ROS context，控制 tick 不由交互 executor 触发 |
| `--camera-device`、`--video`、`--no-camera` 三选一 | 配置 app 本地 RGB 来源 | `--no-camera` 关闭 app 采集。Full 硬件图的 D435 另由官方驱动持有 |
| `--platform-profile hardware` | 根脚本进入预检和设备组合。要求 headless、无本地相机，拒绝 `--fake` | 无设备时退出，不切到仿真。Lite A 和 Full 的能力由 profile 分别确定 |

## 正式交互进程

```mermaid
flowchart TB
    subgraph App["behavior.app · 同一进程"]
        CLI["终端 · UI · 本地语音"] --> Q["SessionInbox · 最多 64 项"]
        I["InteractionBridge · 可选 ROS executor"] -->|input · cancel · stop| Q
        Q --> W["asyncio 会话 · 唤醒与输入时效"]
        W --> A["Agent · 场馆目录"]
        A --> S["BehaviorSupervisor"]
        S --> F["默认 Fake 后端"]
        S --> N["可选 Nav2 后端 · 独立 context 与 executor"]
        R["可选 RGB owner · 唯一采集"] --> D["检测 · 跟踪 · Master"]
        R --> V["最新帧快照"]
        V -->|按需取帧| A
        D --> M["Master 状态缓存"]
        M --> A
        M --> F
        R --> P["PerceptionNode · 可选 ROS executor"]
        D --> P
        F --> T["任务反馈与会话日志"]
        N --> T
        T --> I
    end
    N -->|Action 与租约| G["外部 Nav2 与 C++ 运动入口"]
    P --> O["RGB 与 Master 诊断订阅者"]
```

- [会话](../ros2_ws/src/companionbot_behavior/companionbot_behavior/runtime/session.py)管理唤醒、输入、Agent、语音、任务监控与退出。启用音频时，Vosk 负责本地唤醒，正式 app 的问句识别默认 SenseVoice。休眠不发问答模型请求、不取问答帧，已开启的相机仍可继续感知。
- [InteractionROS](../ros2_ws/src/companionbot_behavior/companionbot_behavior/ros/runtime.py) 静态组合 interaction 与可选 perception，共享 rclpy Context，各有独立的 SingleThreadedExecutor 线程。交互和感知发布回调不执行模型推理或控制算法。Python 异常可传播，共进程仍共享 GIL、内存和原生崩溃风险。
- [感知 owner](../ros2_ws/src/companionbot_perception/companionbot_perception/runtime/owner.py) 明确传入 `legacy_metric_depth=False`。采集线程交付不可变帧，Master 状态用于查询和 Fake 前置检查。本地消费者不从 DDS 绕回读图。ROS 观察通道各自只保留最新值，有订阅者才序列化，替换和无订阅均计数。
- [Nav2 后端](../ros2_ws/src/companionbot_behavior/companionbot_behavior/runtime/nav2_backend.py) 独立持有 Action 客户端、租约服务客户端和五个生命周期查询客户端。任务启用时要求目录修订与绑定一致。交互线程按主机时间运行，仿真导航客户端单独使用仿真时间。

## 进程之外的消费者

| 组合 | 输入与处理 | 消费者和失效边界 |
| --- | --- | --- |
| 正式仿真带路 | `NavigationIngressRuntime` 收取任务租约、速度、激光、里程计、AMCL 和 TF，和同进程 `NavigationRuntime` 共享 C++ `MotionAuthority` | `TwoPathProducer` 生成批量参考，C99 执行接收和安全仲裁。Python runner 每 2 ms 传入控制时刻估计，取回参考，不经 DDS 往返 |
| 建图及冻结实验 | [建图](SLAM_MAPPING.md)使用有限预授权路线。合成跟随场景用原 packet_link，`frozen_sim` 单独降采样控制遥测 | 这些诊断不会由交互应用自动启动，也没有对外的轮端控制服务 |
| RGB-D 人物观测 | 书店 `rgbd_config` 产生采集消息。另行启动的检测和 C++ 几何节点输出 `PersonObservationArray` | 记录、markers 和社会层 SHADOW 消费。旧 `visual_companion_config` 已限定为研究，两个来源都不能授权视觉 FOLLOW |
| Lite A 与 Full 硬件 | `run_profile` 先核验设备，启动 `hardware.launch.py` 和共享权限的 `HardwareMotionRuntime`。只有 Full 显式启用任务导航且选中 nav2 才继续进入交互会话 | Lite A 可接有限操作文件。两者都需要真实且及时的 MCU 状态和映射后的估计时刻。物理 arm 始终留在 MCU。独立按键固件 B 不运行这个 Pi 进程 |

`FOLLOW` 与 `GUIDE_TO` 互斥，切换必须先撤权再显式授权。原生 `FollowController` 组合状态历史、radial KF、Governor 和 BearingYaw。跟随授权依赖有效观测、历史姿态、扫描和制动净距。跟随专属视觉失效只撤销对应的授权。共享健康失败仍可停止导航。详见[原生 Follow 合同](../models/minisegway/native_runtime/follow_native_contract.md)与[参考块生命周期](../models/minisegway/native_runtime/full_reference_contract.md)。

## 怎样核对一条请求

1. 从 `interaction/input` 返回的 `input_id` 查会话 JSONL 中的 `input_received` 和 `input_decision`。满载拒绝新普通输入，本地停止或取消会清理已有排队意图。
2. 按 `turn_id`、`request_id` 和 `task_id` 找 Supervisor 结果。文字轮次结束与导航完成分开，任务还可能被拒绝、取消、失败或状态未知。
3. 核对 `*_runtime.json` 的 `execution_backend`。Nav2 组合再核对 Action 终态、`navigation_controls.jsonl` 的租约及 `navigation_commands.jsonl` 的命令。当前交互事件和诊断的后端名固定为 `fake`，本地拒绝结果也可能带默认标签，见[开发清单 A1](DEVELOPMENT_PLAN.md#无设备即可推进)。
4. 硬件组合另查 `hardware_preflight.json`、`hardware_runtime.json` 与 MCU 实际返回的状态。请求窗口结束和程序退出不能证明电机已经断能。

历史图记录保存在工作区 `models/minisegway/runtime_architecture/results/20261021T1335/ros_runtime_run2/`，覆盖当时的文字、回放、有限仿真和退出。探针只是临时消费者。旧回放出现的 `perception/relative` 不能代表当前正式运行路径。

## ROS 接口合同

以下相对名称位于启动 namespace 下，正式默认是 `/companionbot`。交互业务消息的 Header 为发布时间，原始来源另存。空间与 RGB-D 按各自的估计时刻或采集时刻解释。设备组合和独立通信诊断均可启动 `mcu_bridge`，命令发送默认关闭，详见[跨语言合同](CROSS_LANGUAGE_EMBEDDED.md)。

| Topic / Service | 类型 | QoS / 执行意义 |
| --- | --- | --- |
| `camera/color` | ColorFrame / BGR8 Image | sensor_data，best effort / volatile / keep-last 5；原 1280×720 profile，不缩放 K |
| `perception/master` | MasterStatus | 同 sensor_data；source epoch/sequence、state/visible；不授权运动 |
| `perception/relative` | RelativeObservation | 保留的历史诊断接口。正式 RGB 模式不生产米制观测，不能据 topic 存在推断有数据 |
| `robot/state` | RobotSnapshot | reliable / volatile / depth 10，转发后端状态，`hardware_execution_ready=false` |
| `behavior/feedback` | BehaviorFeedback | reliable / volatile / depth 32；task/input/turn/request/destination/progress；ACCEPT 不等于完成 |
| `interaction/events` | std_msgs/String JSON | reliable / volatile / depth 32；UI/诊断，不能代替 typed feedback 授权 |
| `diagnostics` | diagnostic_msgs/DiagnosticArray | reliable / volatile / depth 10；各 node 自己发布，默认 host steady 1 Hz；带 PID、运行状态、age/error/容量计数 |
| `sim/control` / `/clock` | ControlTelemetry / rosgraph_msgs/Clock | sensor_data；timer 名义 50 Hz、可合并旧样本，统计 superseded；完整 run history 独立保存 |
| `interaction/input` | UserInput | 同 boot clock、v2 source/epoch/sequence、text_submitted、source age [0,1] s；成功返回 queued/reason/input_id；消费前再次检查同一 deadline |
| `interaction/cancel` / `interaction/stop` | std_srvs/Trigger | 本地优先控制投递；success 仅表示入队，不能宣称实体取消/停止 |

`UserInput.Response.input_id` 是本工程的接口增量；旧字段 `queued/reason` 保留。必须重建使用旧 ROSIDL 生成代码的所有客户端；没有声称旧 DDS wire schema 可混用。SourceStamp contract version 仍为 2，冻结 binary packet protocol 仍为 1，两者不同。

文字 service 在 STARTING、STOPPING、ERROR 时拒绝普通请求。cancel/stop 在 STARTING 可投递。首个成功接纳的 source/epoch 绑定本次运行，拒绝不会推进 watermark。成功入队的普通请求在消费前再次核对期限。任务状态包括 ACCEPT、RUNNING、COMPLETED、REJECT、FAILED、CANCEL_REQUESTED、CANCEL 和 UNKNOWN。

Color/Master/relative 的 ROS 与本地 buffer 使用同一次采集运行的 source epoch；原 Camera 时间仍是 host read-complete，不是曝光或 media PTS。`received_at_s` 为 ROS observer 槽接纳时刻；relative 的 produced time 保留 geometry result-ready。跨机接收者必须另记自己的 arrival time。`linux-boot:<boot_id>` 只证明同 Linux kernel 的 perf clock，不能跨 Pi/STM32 相减。`reference epoch` 不等于 `source epoch`。

`ControlTelemetry.requested_wheels_nm` 明确是 **allocator 之后**的轮端请求，`actuator_wheels_nm` 是实际施加输出；完整 history 另存 `u_sum_request`、软件 clip 后 `u_sum`、`u_diff_request/used`、allocated wheels 与 actual。遥测消息没有假造缺失的 pre-allocation scalar；saturation/fallback/rejection/failure 仍看原始 history 与状态日志。

默认交互没有 map/odom 定位。可选 `camera_tf` 只广播临时外参 `base_link → camera_optical_frame`，不能与 RSP 同时发布同一条边。旧 `robot_leveled_axle` 没有动态 TF。独立空间图保留物理倾角，缺定位不发布 map→odom。交互节点拒绝切换 `use_sim_time=true`，MuJoCo 的 `/clock` 不改变相机、Agent 或 MCU 期限。

## 交互会话的生命周期、错误与配置

- app 建立配置/日志 → ROS context 与 node → 相机 owner/首帧 → 音频 → RUNNING；感知诊断在原推理链首次产出后才标 RUNNING。无相机模式不创建 perception node/topic publisher，Master 为 UNAVAILABLE。
- STARTING / RUNNING / STOPPING / CLOSED / ERROR 是本应用运行状态，**不是 ROS ManagedNode lifecycle**。没有热 reset/reconfigure、lifecycle manager 或自动 respawn。restart 是完整进程重启并生成新 epoch。
- 独立 executor 的异常由 `check_health()` 传到 session；monitor/camera 异常不会静默失活。诊断可在 Agent loop 延迟时独立报告 session_tick age，但它不是实体 watchdog。
- 退出先关闭 ingress，再取消 monitor/Agent/backend task、停止音频/相机，清空 buffers，最后 shutdown executors/context。每项异步 cleanup 的错误均记入 manifest，后续资源仍清理；required process 非零退出让 launch 同样失败。SIGTERM、有限 lifetime 在首帧前也生效。
- native 模型加载/设备 read 的不可中断阻塞仍受库行为限制；Python 线程不是强制隔离边界。正式 launch 给正常模型/worker 退出留时限，最终进程管理仍可能升级信号，不能承诺任意驱动挂死都能无损关闭。
- 每次运行保存 `<run_id>.jsonl`、`<run_id>_runtime.json` 与原感知 metrics；manifest 含配置、解释器、node/executor、队列/合并计数、错误类型和 threads_stopped。默认路径是 `models/minisegway/runtime_architecture/results/sessions/<uuid>/`，不覆盖历史实验。
- 原 `stage8/config/agent.json` / knowledge、`stage7/config/final_demo.json` / calibration 与所有冻结 control config 各司其职。安装的 `bringup/config/interaction.yaml` 只配置 ROS adapter 周期。launch 的 `params_file`、`namespace`、`agent_config` 可显式指定；adapter 周期参数只读，重启修改，不暗改算法配置。

## 当前入口与调试

```bash
cd ~/projects/CompanionBot
source scripts/env.sh
python -c 'import sys; print(sys.executable); print(sys.version)'
python -m pip --version
bash scripts/build_ros.sh
source scripts/env.sh

# 同一个正式 app；可直接终端输入：
python scripts/demo_stage8_interaction.py --no-camera --fake --headless --no-mic --no-tts --ros

# 正式 bringup，默认无设备 / Fake / headless；通过 ROS service 输入：
ros2 launch companionbot_bringup interaction.launch.py

# 正式入口的回放，不自动选择 Master：
ros2 launch companionbot_bringup interaction.launch.py no_camera:=false \
  video:=/absolute/path/to/1280x720.avi exit_after:=20.0

ros2 node list
ros2 node info /companionbot/interaction
ros2 node info /companionbot/perception
ros2 topic info /companionbot/perception/master --verbose
ros2 topic echo /companionbot/diagnostics

# 有限仿真遥测诊断，无 ROS actuator 输入：
ros2 launch companionbot_bringup simulation.launch.py duration_s:=8.0
```

launch 不接终端 stdin；需要终端交互用上面的根脚本。实体相机/音频/GUI 仅由用户亲自操作。首次 Linux 安装、模型来源与历史设备限制仍参考 [Linux 迁移记录](../models/minisegway/stage9/RUNNING.md)中的环境/资产章节；其旧验收命令属于历史。

WSL 的 VS Code C/C++ IntelliSense 使用实际构建生成的编译数据库。`build_ros.sh` 已启用 [CMake 编译命令导出](https://cmake.org/cmake/help/latest/variable/CMAKE_EXPORT_COMPILE_COMMANDS.html)，无需手工重复维护 ROS、Ruckig、OpenCV 或 pybind11 的 include/defines。当前本地 `.vscode/settings.json`（按仓库约定忽略）使用以下配置；构建由 colcon 负责，避免单个 interfaces CMake 项目覆盖其他包的 IntelliSense。新环境可复制这些设置，原有个人设置保留。若编辑器仍保留旧诊断，由用户执行一次 `C/C++: Reset IntelliSense Database` 并重新打开文件；此操作不是构建验收的一部分。

```json
{
  "cmake.configureOnOpen": false,
  "C_Cpp.default.configurationProvider": "",
  "C_Cpp.default.compilerPath": "/usr/bin/c++",
  "C_Cpp.default.compileCommands": [
    "${workspaceFolder}/ros2_ws/build/companionbot_interfaces/compile_commands.json",
    "${workspaceFolder}/ros2_ws/build/companionbot_control/compile_commands.json",
    "${workspaceFolder}/ros2_ws/build/companionbot_follow/compile_commands.json",
    "${workspaceFolder}/ros2_ws/build/companionbot_perception/compile_commands.json",
    "${workspaceFolder}/ros2_ws/build/companionbot_simulation/compile_commands.json"
  ]
}
```

验收命令如下；新实验将示例输出路径替换为当前工程的独立会话目录，不覆盖历史证据：

```bash
python -c 'import sys; print(sys.executable); print(sys.version)'
python -m pip --version
python -m pytest -q -p no:cacheprovider tests ros2_ws/src
python -m colcon --log-base ros2_ws/log test --build-base ros2_ws/build --install-base ros2_ws/install
python -m colcon --log-base ros2_ws/log test-result --test-result-base ros2_ws/build --verbose
python tools/verification/verify_runtime_ros.py --output-dir models/minisegway/runtime_architecture/results/YOUR_SESSION/ros
python tools/verification/smoke_stage9_perception_ros.py --output-dir models/minisegway/runtime_architecture/results/YOUR_SESSION/perception
python tools/verification/verify_stage9_control.py --output-dir models/minisegway/runtime_architecture/results/YOUR_SESSION/control
python tools/verification/verify_stage9_control.py --extended-baseline --output-dir models/minisegway/runtime_architecture/results/YOUR_SESSION/extended_control
python tools/verification/verify_stage9_stream.py --output-dir models/minisegway/runtime_architecture/results/YOUR_SESSION/reference_stream
python tools/verification/verify_stage9_dynamic.py --output-dir models/minisegway/runtime_architecture/results/YOUR_SESSION/dynamic_control
```

完整 clean build 命令、结果、偏差和交付索引见 [本工程报告](../models/minisegway/runtime_architecture/final_report.md)。诊断 smokes 使用 localhost 隔离 domain（94 测试 / 97 正式回放验收 / 98 显式 track-1 fixture），不会连接用户机器人。

## 相关证据

初始运行架构的[上游取舍](../models/minisegway/runtime_architecture/UPSTREAM_DECISIONS.md)和[原生迁移报告](../models/minisegway/native_runtime/final_report.md)保留各自的验收范围。后续能力与限制见 [CURRENT_STATE](../CURRENT_STATE.md)。相机、硬件和授权边界按[架构总览](ARCHITECTURE.md)区分运行组合。
