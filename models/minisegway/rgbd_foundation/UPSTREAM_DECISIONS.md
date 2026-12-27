# RGB-D / Social Perception 上游取舍

本轮仅实现无运动权限的人物观测。源码缓存位于 ignored `.venv/assets/rgbd_upstream/`，commit、逐文件 SHA256 与许可证 SHA 见 [social_upstream.lock.json](social_upstream.lock.json)。没有把 HuNavSim / social layer 加入 Jazzy workspace、依赖或运行图。以下为源码审查结论，兼容性推断不等于移植构建通过。

| 上游 / 已读实际源码 | Borrow / Adapt / Reject | Jazzy 与工程成本 |
| --- | --- | --- |
| [HuNavSim v1.0-humble](https://github.com/robotics-upo/hunav_sim/tree/d97ac2c96b5de1ef9cd8835f99718504a4a005ae)：`hunav_agent_manager/src/{bt_node,agent_manager,bt_functions}.cpp`、行为树 XML、Agent/Agents/ComputeAgents、package.xml | Borrow 两人相遇、横穿、静止等场景描述和未来评测指标思路。Adapt 仅未来仿真 wrapper 边界。Reject 本轮引入整个 SFM/BT/模拟器控制或把其 `/people` 当真实感知 | 该版本以 Humble 验证；依赖 lightsfm、people_msgs、nav2_behavior_tree、BehaviorTree.CPP。Jazzy 需逐包 API/BT ABI 与构建审查、MuJoCo wrapper、时钟/reset/物理控制因果验证，成本高。本轮未安装/编译 |
| [nav2_social_costmap_plugin humble](https://github.com/robotics-upo/nav2_social_costmap_plugin/tree/398a7e5e9937189a5a4b19000bc30a025421e103)：`src/social_layer.cpp`、`include/.../social_layer.hpp`、plugin XML | Borrow Layer 插件入口、速度方向相关非对称 Gaussian 的可读 baseline。Adapt 仅下一轮对有效观测、未知速度、TTL/epoch/协方差和清除行为的显式处理。Reject 直接启用、直接信任旧 `/people` 或本轮写 costmap | Humble 源码，非 Jazzy 官方依赖。本轮未构建；需要 Layer lifecycle、pluginlib、people_msgs、tf2 API、线程/更新窗口审查与回归。原 `peopleCallback` 保存最后消息，未见人物 freshness/epoch 门禁，不能把停止发布当作自动清除 |
| [Nav2 1.3.12](https://github.com/ros-navigation/navigation2/tree/6be3614013ec586051b86c97b919b293281490fe)：`nav2_costmap_2d` Layer/LayeredCostmap 与 installed Jazzy headers | Borrow 现有官方插件组合、边界更新与锁语义。下一轮 Adapt 一个独立 social layer 消费 typed Observation。Reject 本轮修改现有 Costmap/RPP | 与本机官方 Nav2 baseline 一致；维护唯一地图、估计 TF 与 MotionAuthority。层的 stale/清除/footprint 合同需单独验收 |
| 同版本 `nav2_collision_monitor/src/{collision_monitor_node,source}.cpp` | Borrow 成熟传感器 source timeout、TF 与 stop/slowdown 语义研究；Reject 本轮串接新的 cmd_vel authority 或代替 MCU STOP | 其处理会产生受限 Twist，并有默认秒级 source timeout、停止发布期限；不能复制默认值替代本仓本地安全合同。未来需明确与唯一 authority 的组合及失联行为 |
| 同版本 `nav2_costmap_2d/plugins/costmap_filters/speed_filter.cpp` | Borrow 已有区域 mask→SpeedLimit 标准接口。Reject 把静态 mask 机制冒充实时人物空间模型或本轮启用 | 读取 CostmapFilterInfo/OccupancyGrid mask，在机器人当前 mask cell 计算速度百分比或绝对限速；需要下一轮明确消费者与过期数据行为 |

HuNav `BTnode::computeAgentsService` 从模拟器请求复制 robot/current_agents 后更新状态并返回下一状态，其真值消息属于仿真控制而非相机量测。`publish_people` 将 `position.z` 填 yaw、`velocity.z` 填 angular_vel，reliability 恒为 1；这些语义不能迁入本工程真实米制三维 Point/Vector3，更不能借用其 actor ID/group/behavior 作为视觉身份。当前 PersonObservation 的 track_id 只在 source epoch 中短期关联，位置是可见躯干表面，速度未知时显式 invalid。

社会层旧源码把位置和 position+velocity 当两个 Point 经 TF 相减转换速度；新合同直接标明 odom 速度坐标与 validity，未来 adapter 必须避免把未知 NaN 变成零速，也不能用当前机器人相对速度代替人物世界运动。Gaussian 的社会尺度是后续行为实验参数，不是本轮感知测量噪声。

D435、MuJoCo 与 ROS 感知机制的具体实现取舍见 [sensor_adapter.md](sensor_adapter.md) 与 [RGB-D 合同](../../../docs/RGBD_PERCEPTION.md)。真实硬件唯一参考仍为 Pi 5 / Jazzy + 单台 D435 + 规划中的低成本 2D LiDAR + STM32G474/HAL + encoder/IMU。没有新增硬件、RL、MPPI、controller 或人群仿真系统。

## 大图 DDS 传输的有限取舍

本机实际为 `rmw_fastrtps_cpp 8.4.4` / `Fast DDS 2.14.6`，非已安装 Cyclone DDS。已读对应版本 [SharedMemTransport.cpp](https://github.com/eProsima/Fast-DDS/blob/v2.14.6/src/cpp/rtps/transport/shared_mem/SharedMemTransport.cpp)、[SharedMemManager.hpp](https://github.com/eProsima/Fast-DDS/blob/v2.14.6/src/cpp/rtps/transport/shared_mem/SharedMemManager.hpp)、[XML schema](https://github.com/eProsima/Fast-DDS/blob/v2.14.6/resources/xsd/fastRTPS_profiles.xsd) 和 [rmw participant.cpp](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_shared_cpp/src/participant.cpp)，不是仅凭 README 调参。源码的默认 SHM segment 为 512 KiB；640×480 RGB 为 921600 B，float Depth 为 1228800 B，均超过该容量。同机双方启用 SHM 时，Fast DDS 优先使用 SHM，而不是同时依靠 UDP 重发；[官方 SHM 文档](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/transport/shared_memory/shared_memory.html) 明确说明过小 segment 的覆盖丢数据风险。因此现有接收损失不能未经传输证据就命名为 UDP fragment loss。

Borrow 官方 participant transport XML；Adapt 为显式可选的 [rgbd_fastdds.xml](config/rgbd_fastdds.xml)：SHM segment 16 MiB、单 transport message 上限 2 MiB，保留普通 UDPv4 discovery/remote 能力。XML 的官方字段是 `segment_size` 和 `maxMessageSize`。2 MiB 覆盖当前完整序列化图像及头部，16 MiB 给多帧 RGB/Depth 与多个读取者留出有限缓冲。内存成本是每个使用该 profile 的 participant 最多建立一个约 16 MiB segment，另有管理开销、DDS history 与反序列化副本；不是零拷贝，也不能把进程 RSS 相加当唯一物理内存。本机 `/dev/shm` 容量约 3.9 GiB，此配置不代表 Pi 5 内存/实时性验收。

作用域仅是本工程有限 RGB-D harness 的进程环境 `FASTRTPS_DEFAULT_PROFILES_FILE=/absolute/path/rgbd_fastdds.xml`；不写入全局环境脚本，不修改 kernel sysctl，不切换 RMW，不安装新依赖，不设置 `RMW_FASTRTPS_USE_QOS_FROM_XML=1`。XML 不含 writer/reader QoS、reliability、history、deadline 或控制参数。`rmw_fastrtps` 的 LOCALHOST discovery 分支会追加默认 SHM/UDP transport，故该次对照显式保留原运行的 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`；不能把另一台机器的默认 LOCALHOST 与本实验混同。profile 必须传入 source、detector、geometry 和 recorder 等实际进程，记录路径/SHA 与环境。

有限验收只比较同一 8 Hz 配置下不使用/使用 profile，保留 15 Hz 初始运行和全部失败，不改变 0.2 s source/host 门禁、plant、AI 或几何。比较每个实际消费者的 RGB/Depth 接收数、相同 source pair、观察年龄、资源与控制影响；profile 未经实测不能预先写 PASS。没有改善或造成其他退化则记录边界并停止该分支，不继续更换中间件/驱动。8 Hz 是 renderer 实测吞吐后的显式参考配置调整，独立于该传输 ablation，不冒称原 15 Hz 达标。

Reject 本轮用增大 ROS history、改 RELIABLE 或 ASYNCHRONOUS 来掩盖 source deadline；这些设置可能改变排队/阻塞成本，且无法补足 renderer 的 15 Hz 预算。Reject 本轮宣称 loaned/zero-copy：标准 `sensor_msgs/Image` 的无界 data 不满足 Fast DDS [Data-sharing 的 bounded type 条件](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/transport/datasharing.html)。`image_transport 5.1.8` 与 `compressed_depth_image_transport 4.0.7` 已安装，Borrow 其标准后续可选接口，但目前 raw Image 发布/订阅不会因安装插件自动压缩。已读 [4.0.7 codec.cpp](https://github.com/ros-perception/image_transport_plugins/blob/4.0.7/compressed_depth_image_transport/src/codec.cpp)：32FC1 的 compressedDepth 经 16-bit inverse-depth 量化，不能当作逐值无损优化；还增加 encode/decode CPU 与延迟。因此不在此次有限传输修复中改变像素度量或添加重发布链。
