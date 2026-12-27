# companionbot_control

底层混合包：共享C99控制核心、C++串口/ROS基础设施及冻结Python行为对照；没有已验证的物理actuator。

- `core/`：原 nominal ID-LQR、yaw PD、allocator、安全制动、Stage 4 runtime；probe/ID 保持原诊断与 Q-OFF 边界。
- `estimation/`：原 longitudinal/slope/slip estimator，从旧 sim 归属过来，不依赖 MuJoCo/GT。
- `sensors/encoder.py`：单份 encoder profile/loader，plant 与 estimator 共用类型。
- `runtime/mcu.py`：原 wire reference DTO、ACTIVE/NEXT receiver、MCUSafetyArbiter；`yaw_reference.py` 为 latest-yaw freshness。500 Hz 语义不变。
- `native/`：独立C99 estimator/LQR/yaw/allocator/reference/safety/brake及v2 wire库，供主机和STM32链接同一源码。
- `src/hardware_motion.cpp`：硬件组合的 C++ worker。复用 follow 的 MotionAuthority 与 TwoPathProducer，按 MCU 状态和已映射的估计时刻发送参考块、心跳、yaw 及安全命令。
- `src/mcu_bridge.cpp`、`src/serial_port.cpp`：独占串口、校验有界队列、时钟、session 和 deadline，发布状态及传感快照。bridge 不代发心跳，不调度 500 Hz 控制。
- `src/spatial_state_node.cpp`、`src/spatial_state.cpp`：C++ 空间节点检查 BalanceState 的来源、时序和几何，输出 odom、JointState、动态 body TF 与诊断。无执行器权限。
- `runtime/native.py`、`embedded_link.py`：有ABI校验的主机binding、显式simulation packet→embedded wire转换；`ros/packets.py`原v1诊断envelope保持。
- CMake/CTest + `test/`：packet wire、estimator/runtime/yaw authority及C/Python数值/安全回归，不复制测试。

ROS 构建使用 ament_cmake＋ament_cmake_python，原 Python 源码仍可通过根 editable bootstrap 导入。`_hardware_runtime` 链接 follow 原生库，共享 C99 核心独立于 ROS、plant 和视觉库。根 `firmware/` 含 STM32G474 的 Full 和 Lite 板级适配。PTY 验收仅覆盖软件，实际设备时序与执行仍待实测，未知实际转矩保持无效。见 [跨语言合同](../../../docs/CROSS_LANGUAGE_EMBEDDED.md) 和 [运行架构](../../../docs/RUNTIME_ARCHITECTURE.md)。

`estimation/spatial.py` 在仿真中提供被动姿态估计，并保留 SE(2) 积分测试对照，`ros/spatial_state.py` 仅转交原生可执行文件。`src/tf_authority.cpp` 用实际 rclcpp GID 审计 TF owner/parent，冲突时关闭 required graph，未知 Graph 身份只可限时等待。见 [空间合同](../../../docs/SPATIAL_STATE.md)。
