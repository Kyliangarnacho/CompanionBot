# Python / C++ / STM32 C/HAL 工程合同

[架构总览](ARCHITECTURE.md) · [运行与任务接口](RUNTIME_ARCHITECTURE.md) · [空间状态](SPATIAL_STATE.md) · 工作区硬件合同 `docs/HARDWARE_V1.md`

本页维护运动参考、串口和 MCU 的接口。**Full 和 Lite A 由 Pi 生成参考，Lite B 由独立编译的本地按键源生成参考。** 三者共用 C99 接收与安全逻辑，默认固件禁用电机输出，实体执行与时限均未通过验收。Full 仍为 HOLD，Lite 的采购判定不授予运动权限。

## 职责与实际部署

| 实现位置 | 输入与处理 | 输出与权限边界 |
| --- | --- | --- |
| Python · behavior、perception、bringup | 交互、目录检索、视觉、任务审核、启动组合和设备预检 | Agent 只请求高层行为。正式 RGB 路径禁用旧米制深度，RGB-D 观测没有运动权限，见工作区 `docs/RGBD_PERCEPTION.md` |
| C++ · follow | `NavigationIngressRuntime` 检查导航输入，`MotionAuthority` 裁决任务与租约，`TwoPathProducer` 管理轨迹生命周期 | 批量 ReferenceBlock 与 yaw。跟随库另有 KF、Governor 和 BearingYaw，正式视觉 FOLLOW 尚未获准 |
| C++ · simulation/native、control/src | 仿真用 `NavigationRuntime` 调度内存传输，Pi 用 `HardwareMotionRuntime` 消费真实反馈并调度命令 | 两者复用 follow 的权限与参考逻辑。硬件 worker 负责心跳，不能把此责任移给 bridge |
| C++ · control/src | `mcu_bridge` 通过 `SerialPort` 独占串口，执行有界排队、分帧、时限和会话校验 | 转发有效命令，返回状态和传感快照。独立 `spatial_state` 消费合格的 BalanceState，发布里程计与动态姿态 TF |
| C99 · control/native | 固定容量接收、仲裁、制动与恢复、姿态与编码器估计、LQR、yaw PD、纵向优先分配、wire codec | 主机和固件编译同一源码，独立于 ROS、HAL、堆、操作系统与验收真值。控制周期 2 ms |
| C/HAL · firmware | G474 的 TIM6、USART2 DMA、IWDG、传感采集、输出与故障处理 | MCU 检查本地 arm 边沿、健康和时限。板级适配器驱动 PWM，实际转矩未知时保持无效 |

九个 ROS 包的职责见[架构总览](ARCHITECTURE.md#改一个功能时找哪里)。control 使用 ament_cmake 和 ament_cmake_python。`firmware/COLCON_IGNORE` 将独立交叉编译工程排除在 ROS 包发现之外。唯一正式入口为 `scripts/demo_stage8_interaction.py`。硬件 profile 调用 `hardware.launch.py`，独立的 `mcu_transport.launch.py` 仅用于通信诊断。两者不能同时持有同一串口。

| 组合 | 指令来源与反馈 | 设备和当前范围 |
| --- | --- | --- |
| Full | 仅在 profile 启用任务导航、正式入口选择 Nav2 且前置检查通过时，接收 [Action 与运动租约](RETAIL_NAVIGATION.md) | LSM6DSOX、编码器、DRV8874，另需 A1 与 D435。空间发布和任务导航各有显式条件 |
| Lite A | 有限操作文件经 Pi 同一运动权限与参考生成器发送。零速参考也要求合格反馈 | MPU6050、编码器、DRV8833。仅要求 MCU 设备，默认关闭空间发布，仍检查映射后的控制时刻。无任务导航 |
| Lite B | `local_operator.c` 在本地生成参考、心跳与 yaw。已 arm 后需新的按键边沿，松开、双键或满 2 s 请求停止 | 同 Lite 器件，独立固件。正常运行下 UART 允许只读诊断与安全 STOP，拒绝运动、心跳及恢复接管。A 失联不会切入 B |

```mermaid
flowchart TB
  subgraph PI["Pi 5 · 仅 Full 或 Lite A"]
    I["Full 导航入口或 Lite A 有限请求"] --> A["MotionAuthority"]
    A --> P["HardwareMotionRuntime 与 TwoPathProducer"]
    P -->|mcu/tx| B["mcu_bridge 与独占 SerialPort"]
    B -->|mcu/rx 与 mcu/sensors| P
    B -->|空间资格通过时| S["BalanceState 与 IMU"]
  end
  subgraph STM["STM32G474RE · 默认禁能"]
    U["USART2 DMA 与 wire v2"] -->|Full 或 A| R["C99 接收、仲裁、制动与恢复"]
    L["仅 B 的本地按键源"] --> R
    D["board_io 传感采集"] --> C["本地估计与控制"]
    R --> C
    C --> G["物理 arm、时限与故障检查"]
    G --> H["board_io 输出"]
    D --> T["STATUS 与 SENSOR 快照"]
    C --> T
    T --> U
  end
  B <-->|ST-LINK VCP 与 UART| U
```

**仿真与历史对照。** 正式带路仿真由原生运行时调用共享 C99 接收和安全逻辑，冻结运行器负责物理与控制调度。Python 仍承担有限建图路线、冻结参考对照、FULL 低频 SciPy 求解及 slope、payload、Q 研究。原跨语言主机实验用 Python 仲裁影子逐 tick 核对 C 输出，固件不依赖该影子。PTY 联调使用真实 ROS、串口软件和模拟字节端点，不能证明设备已执行。历史[选型依据](../models/minisegway/cross_language_embedded/UPSTREAM_AND_HARDWARE.md)、[验收报告](../models/minisegway/cross_language_embedded/final_report.md)和工作区 `models/minisegway/rgbd_foundation/native_closeout.md` 分别保留原范围。

## 跨语言目录与复用

```text
ros2_ws/src/companionbot_follow/src/  C++ authority / ingress / reference production
ros2_ws/src/companionbot_control/
  CMakeLists.txt                 ament C/C++/Python build
  native/include/companionbot/   C ABI / state / wire definitions
  native/src/                   shared C algorithms and bounded wire parser
  native/test/                  standalone C regression + malformed stream checks
  include/companionbot_control/  SerialPort / device clock / hardware motion / spatial interfaces
  src/                          C++ hardware runtime / POSIX transport / bridge / spatial nodes
  companionbot_control/runtime/ native.py / embedded_link.py / Python reference runtime
ros2_ws/src/companionbot_simulation/native/src/  navigation_runtime.cpp
ros2_ws/src/companionbot_simulation/companionbot_simulation/runtime/
  native_backend.py             explicit C acceptance backend + diagnostic mirror
firmware/
  app/                          scheduling / HAL callbacks / local output gates
  boards/nucleo_g474re/          CubeMX ioc / Core / board_io / MDK-ARM project
  generated/                    frozen numerical header + source SHA256 manifest
  cmake/                        ARM GNU toolchain
  CMakeLists.txt / upstream.lock.json / reference_hardware.json
tools/embedded/                 fetch / local toolchain / export / project generation
tools/verification/             explicit host, sim, PTY and capacity diagnostics
models/minisegway/cross_language_embedded/
  final_report.md / learning_log.md / UPSTREAM_AND_HARDWARE.md
  results/                      this engineering session's configs, logs, histories, plots, builds
.venv/embedded/                 ignored official ST sources / compiler / derived startup
```

`firmware/UPSTREAM.md`记录确切来源和许可证。ST startup/system/HAL不自行重写；GCC linker从官方模板在build目录派生，主SRAM96KiB、CCM32KiB、8KiB栈、0heap。Keil也使用官方ARM startup的ignored派生副本，只调整栈/heap常量。C core保留double并禁止fast-math和FMA收缩；G474只有单精度硬件FPU，固件WCET仍须DWT实测，不能以x86性能替代。

## Pi / MCU 数据流与安全

以下时序适用于 Full 和 Lite A 的正常串口控制。B 在 MCU 内调用同一接收和仲裁函数。维护模式的命令资格独立于正常控制。

```mermaid
sequenceDiagram
  participant Pi as Pi producer（显式组合）
  participant B as C++ bridge
  participant M as MCU UART/main
  participant C as MCU 500Hz C core
  M-->>B: status(session, sample_tick, reference_epoch, flags/counters)
  B->>M: 可选时钟探针 6，带 nonce
  M-->>B: 时钟回复 130 与独立 SENSOR 129
  B-->>Pi: mcu/rx 与 mcu/sensors，另记主机接收时间
  Pi->>B: future ReferenceBlock + host deadline + MCU expiry tick
  B->>B: schema / queue / status freshness / session / deadlines
  B->>M: COBS(frame + CRC32)，不代发heartbeat
  M->>M: CRC / session / local deadline / sequence / epoch
  M->>C: decoded samples，bounded active + next
  loop 每2ms，MCU本地
    C->>C: local sensorized estimate → safety → LQR/yaw → allocator
    C-->>M: requested / software-limited / allocated wheels
    M->>M: 本地 arm 和故障检查，分别记录写入结果与实际反馈
  end
  Note over Pi,C: 上游断流时 MCU 依本地超时制动，平衡控制仍受物理输出门禁约束
  M-->>B: 50Hz status；actual未知为NaN且actual_valid=false
```

- `LONGITUDINAL_STOP`只接管纵向，yaw仍走fresh latest；`HARD_STOP`同时使yaw本地衰减到0。每个被接受的新sequence HARD_STOP在所有状态立即形成撤销屏障：reference epoch递增，active/next、pending/armed resume及旧恢复资格全部失效；不重启已在进行的制动、不清除独立fault，重复/陈旧sequence明确拒绝。恢复需要正确authority、当前epoch、future block，HARD恢复另需停止后的新鲜yaw。保留heartbeat150ms、starvation margin12ms、yaw timeout200ms/decay0.8rad/s²。
- 固件startup在估计有效和首块实际到期前不伪造运行控制；随后可在禁用电机时消费reference并输出诊断。物理arm只能来自board adapter的本地边沿；要求健康传感器/驱动、fresh heartbeat、NORMAL、低速度、姿态和角速度处于窗口内，参考位置接近估计值且速度与 yaw 接近零。该gate尚未用真实电路验证。Agent/ROS没有arm字段。
- I/O错误、控制deadline overrun、异常倾角/运算、运行中传感器故障会禁用实际输出，关键故障锁存。软件safety brake保持平衡控制，与物理输出禁用分开。IWDG名义250ms监控主循环服务，LSI误差/真实复位未测。
- 串口队列最多8帧，status为latest；有效safety会清除排队旧意图。TX按8N1线速预算限速，并在绝对deadline内等待driver output queue排空；write成功不等于远端接收，USB私有FIFO仍未实测。队列有待发数据时worker不额外等待5ms。partial write失败后不重放半帧/旧指令；worker错误传播至主进程非零退出，关闭时best-effort清除driver待发数据，须显式重启。设备session改变清队列，不自动恢复运动或代发heartbeat。
- ROS 在内部可信域部署。`allow_command_tx` 是只读配置，不承担身份认证。behavior 不发布 wire 命令。Pi 侧控制由硬件运行时发送，MCU 仍对每条命令和实际输出作最终检查。

### 嵌入式 wire v2

冻结 simulation `PiMcuPacket`/JSON及ReferenceBlock binary v1保持原样。新硬件协议是独立的**外层v2**；MCU不解析JSON，参考块字节完整复用。Python `command_from_packet` 仅为显式转换工具，正式硬件运行时直接生成有界消息。

每个串口包：`COBS(raw) + 0x00`。raw为小端 `version:u8=2, kind:u8, payload_len:u16, session:u32, sequence:u32, tick:u32, payload, crc32:u32`。CRC-32/ISO-HDLC覆盖header＋payload，不含CRC；校验向量`123456789 → 0xCBF43926`。payload上限672B，raw上限692B，编码缓冲696B；收包超长丢弃到下一delimiter。固定内存、无对齐struct强转。

| kind | payload | tick语义 |
| --- | --- | --- |
| 1 Reference | 原v1 `<IIIIddIf>` 40B header＋25×`<6f>`；总640B。每样本`p,v,a,theta_lean,theta_dot,u_ff_after_lifecycle` | 外层是有效截止tick；内部start_control_tick是执行起点，dt固定0.002。内外sequence必须一致。 |
| 2 Heartbeat | 空；sequence仍须递增 | 接收端用本地receipt tick更新健康，不读取host absolute time。 |
| 3 Yaw | `<d>` yaw rate target，保持原JSON roundtrip的binary64精度 | 本地receipt与timeout决定freshness。 |
| 4 Safety | `<BH>` authority（0 HARD / 1 LONGITUDINAL）＋reason code | BRAKE/HARD_STOP映射HARD；原因码由来源分配，硬件运行时另存本次会话自己发出的 STOP 原因，不能按文本相同恢复独立 MCU 故障。 |
| 5 Resume | `<IB>` reference epoch＋authority | 恢复必须满足MCU当前状态、epoch、fresh rearm规则。 |
| 6 / 130 Clock | 请求 4 B nonce，回复 20 B，含 nonce 和设备接收、编码前的微秒时刻 | 用于时钟映射，不能刷新心跳 |
| 7 / 131 Maintenance | 16 B 维护请求与 32 B 状态 | 仅专用工具与本地维护启动路径。正常 bridge 不转发维护请求 |
| 8 / 132 Identity | 空请求与以 NUL 结尾的 ASCII 身份，含标定头 SHA256 | 独立工具在同一 MCU 会话核对。正常 bridge 尚未自动核对该身份 |
| 128 Status | 144 B，布局如下 | MCU 采样 tick，主机另记到达时刻 |
| 129 Sensor | 128 B，schema 1，含传感、姿态、估计、供电与板级标志 | 同一控制快照保留估计时刻、DRDY 和读出完成时刻。原始可读与标定有效分列 |

扩展布局见工作区 `models/minisegway/v1_hardware/wire_extension.md`。旧接收端可拒绝未知 kind 后继续解析原 STATUS。身份工具和维护工具必须单独持有串口。维护模式拒绝正常运动命令，受限脉冲需本地维护资格和新的 arm 边沿，退出维护需要重启。

Status字节0–31是8个u32：reference_epoch、safety_state、reason、fault bits、最后一个非零receive rejection（锁存）、rejection总数、deadline overrun数、flags。flags bit0 actual_valid、bit1 armed、bit2 estimator_valid（当前sensor故障时清除）、bit3 sum_clipped、bit4 differential_clipped、bit5 allocator_guard_clipped。32–111是20个f32：估计`p,v,theta,theta_dot,psi,r`；reference六字段；sum requested/limited、diff requested/used；allocated左右；actual左右。112–143是8个u32原因计数：ok/invalid/epoch-or-session/stale/capacity/sequence/underrun/state。CRC丢包也计invalid；core内underrun另由状态reason/计数记录。

`cb_board_write_torques` 拒绝写入时，固件锁存 actuator 故障并禁能。写入获准仅表示板级接受请求，只有两侧实际反馈均为有限值才置 `actual_valid`。当前板级没有实际转矩测量，保留 NaN，不能填零或复制 allocated。Full 的 IPROPI 仅作有条件的电流诊断，Lite 不提供该电流反馈。

故障位：1 sensor、2 actuator、4 overrun、8 UART、16 RX overflow、32 not armed、64 controller、128 tilt、256 tick exhaustion。reason 2 heartbeat、3 starvation、4 missing reference；外部Pi reason可自定义非零u16。C++ diagnostics另分tx_disabled、link_failed、device_stale、host_deadline、host_clock、session、mcu_deadline、schema、queue_full、superseded、rx_sequence、rx_schema及framing/CRC计数。

`mcu/tx`、`mcu/rx`使用新增有界`McuFrame.msg`。`host_clock_id`必须匹配本机`linux-boot:<boot_id>`，延续既有同内核clock proof；TX的`host_deadline_monotonic_ns`属于**当前Linux内核CLOCK_MONOTONIC**，至多100ms未来；RX同字段是本地arrival。设备status超250ms时bridge拒绝TX；MCU自己的截止tick不得落后且至多125ticks未来。tick/sequence不允许绕回，固件在tick耗尽前禁用输出，需重启建立新会话。

MCU 调度 tick、扩展 DWT 微秒计时和 Pi 时钟分开处理。bridge 用四时间戳估计 MCU 到主机单调时钟的映射及不确定性。`mcu/sensors` 可保留未映射的原始快照，运动运行时只接受已映射且有效的反馈。显式开启空间发布还要检查采样、读出和估计时刻顺序，叠加 IMU 源误差与 ROS 时间配对误差后不超过 2 ms，详见[空间合同](SPATIAL_STATE.md)。实际设备误差界仍待测量，MCU 在本地裁决过期。boot session使用UID和备份寄存器计数，不宣称跨断电绝对唯一或密码学认证；串口断连需重启bridge，物理arm不自动恢复。`generated_time_s`只是保留的producer元数据，不能把host perf time伪装成设备控制时间。

921600 8N1 下一块参考约 7.2 ms。下面分别列出原基线和设备扩展的字节预算，实体 USB/UART 延迟未测。115200不适合保持25×2ms完整块流，不能靠降低控制频率绕过。

### UART 与本地控制的补充时序合同

COBS最坏长度为 `raw + floor(raw/254) + 2`（含delimiter）。640B ReferenceBlock连同header/CRC为660B raw、最多664B wire；heartbeat/yaw/safety/resume/status分别最多22/30/25/27/166B。原基线中20Hz reference、20Hz heartbeat、20Hz yaw合计Pi→MCU最多 **14,320 B/s**，921600 8N1利用率 **15.54%**；反向50Hz status为 **8,300 B/s / 9.01%**。全双工按方向分别核算。115200下正向需求已达124.31%，保持默认921600，不放宽任何安全期限。

硬件组合另按 50 Hz SENSOR 和最多 50 Hz 探针往返估算。每帧上界分别为 150 B、26 B 请求、42 B 回复。计入原基线后，Pi→MCU 为 15,620 B/s，MCU→Pi 为 17,900 B/s。该估算不含安全命令突发、维护或 USB 缓冲，不保证每个快照均成功送达。

两块reference＋heartbeat＋yaw的突发线速时间约14.97ms；八块reference为57.64ms，含一块已在途为64.84ms。八帧队列不是八块可执行reference窗口，MCU仍只有active/next，超载需拒绝并本地制动。接口没有承诺接纳任意publisher速率；受控负载、超载和故障结果见当前final_report的补充验证部分。

1024B circular DMA在满线速下每半缓冲约5.56ms、全缓冲11.11ms；4095B可用ring约44.43ms。每2ms线速最多约184.3B，poll的768B解析预算是字节上限，不是已证实的CPU吞吐。连续无IDLE时还应计入至多半缓冲的交付等待；主机限速PTY没有模拟真实HAL IRQ耗时。next block须在当前块开始后38ms之前收到，扣除7.21ms线速、5.56ms DMA批次及2ms控制相位，剩约23.24ms留给host/USB/parser/clock不确定性；再计idle worker最多5ms，约剩18.24ms。这是工程预算，实体链路时延仍待实测。

`SerialPort::transmission_time`向上取整线速时间；bridge的host/MCU expiry gate计入该时间。driver排空用有期限的TIOCOUTQ查询，未调用可能无限阻塞的tcdrain；再保守等待一帧线速，避免把kernel接受当作可无限积压的传输能力。TIOCOUTQ不能证明USB转接器FIFO或远端已收到，MCU本地deadline、reference epoch和receipt-age仍是最后裁决。

固件将TIM6 ISR释放时间与主循环开始时间一并记录；写出actuator请求前检查“自本次ISR释放已到2ms”或“下一tick已释放”，触发FAULT_OVERRUN并锁存输出禁用。返回后还检测board写入期间的超时。此机制不能认证IRQ入口延迟、被屏蔽/合并的硬件更新事件或未来BSP的阻塞上限。

`cb_timing`是供SWD只读观察的DWT最大值：release latency、control、release-to-output、sensor、estimator、arbitration、feedback、actuator、单byte parser/dispatch（含delimiter完整CRC）、status、RX callback、ring高水位及control/full-control计数。callback不含HAL IRQ前导；各段可能包含抢占，不能简单相加当作WCET。板级适配已实现，启动和禁能路径的计时无法代表完整负载。

170MHz下2ms是340,000 cycles。购板后的**待验收预算**：ISR→主循环≤200µs，control body（含BSP及抢占）≤1400µs，其他前台不可中断服务≤150µs，预留250µs；总计2ms。当前没有测得其中任一板上上限，也没有据此宣布有250µs真实余量。仍保留double和原libm算法，未改float32、gain或控制周期。

## 构建、验证与烧录

所有项目Python命令使用仓库`.venv/bin/python`。在Ubuntu/WSL先核对环境；没有将系统Python作为项目运行环境。ARM GNU包只解包到`.venv/embedded/native`，不需系统安装：

```bash
cd ~/projects/CompanionBot
source scripts/env.sh
.venv/bin/python -c 'import sys; print(sys.executable); print(sys.version)'
.venv/bin/python -m pip --version

# 首次准备；下载的是锁定Ubuntu Noble软件包、ST官方源，保留许可证
.venv/bin/python tools/embedded/bootstrap_toolchain.py --download
.venv/bin/python tools/embedded/fetch_upstream.py
.venv/bin/python tools/embedded/fetch_imu.py
.venv/bin/python tools/embedded/export_frozen_config.py --check
.venv/bin/python tools/embedded/generate_board_projects.py --check

bash scripts/build_ros.sh
source scripts/env.sh
# 默认 Full，示例路径须替换为独立会话
bash scripts/build_firmware.sh models/minisegway/v1_hardware/results/YOUR_SESSION/firmware_build
```

Lite 须向 `scripts/build_firmware.sh` 第二个参数传入对应的 `cost_revision/firmware/lite_A.h` 或 `lite_B.h`，各自用独立构建目录。核对发布清单中的驱动、IMU、操作源及标定头摘要。不要将默认 Full 产物用于 Lite。

若使用独立Arm GNU发行版，可CMake传`-DARM_GCC_ROOT=/path/to/prefix`；ST源可传`-DSTM32CUBE_G4_ROOT=/path/to/STM32CubeG4`，须保持lock所列提交。`export_frozen_config.py`无`--check`会重新导出，但baseline比较中不得顺手改来源参数。

主机独立C构建无需ROS：

```bash
cmake -S ros2_ws/src/companionbot_control/native \
  -B models/minisegway/cross_language_embedded/results/YOUR_SESSION/host_build \
  -DBUILD_SHARED_LIBS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build models/minisegway/cross_language_embedded/results/YOUR_SESSION/host_build -j4
ctest --test-dir models/minisegway/cross_language_embedded/results/YOUR_SESSION/host_build --output-on-failure
# 不使用ROS安装态库时，显式指定该build中的libcompanionbot_core.so
```

显式软件验收，均有限、无GUI/实体设备：

```bash
.venv/bin/python -m pytest -q -p no:cacheprovider tests ros2_ws/src
.venv/bin/python tools/verification/verify_cross_language.py --backend native --suite baseline --output-dir models/minisegway/cross_language_embedded/results/YOUR_SESSION/native_baseline
# suite还支持radial / safety / dynamic / stream；--backend python用于公平对照
.venv/bin/python tools/verification/verify_embedded_bridge.py --output-dir models/minisegway/cross_language_embedded/results/YOUR_SESSION/bridge_pty
.venv/bin/python tools/verification/benchmark_embedded_perception.py --output-dir models/minisegway/cross_language_embedded/results/YOUR_SESSION/capacity
```

ROS测试需要本机socket；不能把沙箱禁止socket当作算法失败，也不能把PTY当成实物成功。capacity脚本可原样在Pi上执行，默认使用现有模型与分辨率，输出raw latency、RSS、模型hash和机器架构。

购板后的通信入口由用户在自己的终端执行，`device`按真实by-id路径填写；默认只读，不发送命令：

```bash
ros2 launch companionbot_bringup mcu_transport.launch.py device:=/dev/serial/by-id/ACTUAL_STLINK_VCP
ros2 topic echo /companionbot/mcu/rx
ros2 topic echo /companionbot/diagnostics
```

只有显式 `allow_command_tx:=true` 才接纳符合时限的命令。该参数不能解除默认固件的禁能状态，也不能代替本地 arm。

ARM 构建生成 ELF、HEX、BIN、map 和发布清单。用 `bash scripts/flash_firmware.sh --build-dir <构建目录>` 可只核验清单和查看烧录命令。实体烧录、板型核对和首次调试由用户按对应变体的手册操作。

本轮没有执行烧录、控制桌面、打开viewer/CubeMX/Keil。`.ioc`来自官方模板且做了静态一致性检查，**尚未经过CubeMX打开/再生成**；`.uvprojx`为实际文件清单、设备、include、scatter、ARM Compiler 6配置，**尚未通过MDK编译**。需要GUI核对时由用户操作：打开ioc检查170MHz/USART2/TIM6/DMA/IWDG；先生成到本工程results下的review副本；再核对USER CODE及外部app/callback和Keil source groups。不要直接让CubeMX覆盖共享C core、外部依赖或冻结配置。

Keil MDK5安装项目所列G4 DFP并选择可用ARM Compiler 6后，打开`firmware/boards/nucleo_g474re/MDK-ARM/companionbot_g474.uvprojx`；8KiB栈的startup派生副本须由脚本在Windows自己的`.venv`中生成。MDK软件/授权和最终ARMClang代码尺寸未验，不把GNU交叉编译称为MDK通过。

## 实物接入的明确边界

`board_io.h`是实际硬件适配合同：IMU必须给出已去startup bias、按冻结算法轴定义变换的accel/gyro和本地sample age；编码器提供正确方向、展开后的左右count；Nm请求必须经实测驱动/电流/torque校准，actual只来自真实反馈。`cb_board_physical_arm_requested`须接本地物理条件，不能改成ROS参数或常量true。

Full 和 Lite 对应不同的器件、引脚与标定头。尚未实测 UART 误码、时钟漂移、DMA IRQ 延迟、DWT 最坏执行时间、看门狗复位、物理 arm、倒地与失联行为。高级slope EKF/supervisor、payload ID/Q诊断尚不在固件；主机使用C数值核心＋原Python高级模块做回归，不等于已移植整套高级运行时。以后替换板或电机应保留C core、ReferenceBlock和ROS接口，只改HAL/board_io及经确认的物理参数。
