# CompanionBot ROS 2 workspace

[架构总览](../docs/ARCHITECTURE.md)列出九个包的输入、输出和职责。包是编译与安装单位，节点负责通信，进程负责部署。以下按启动组合索引，文件均在 [companionbot_bringup/launch](src/companionbot_bringup/launch/)。

| 组合 | 实际启动范围 | 继续阅读 |
| --- | --- | --- |
| `interaction.launch.py` | 正式 app 的 ROS wrapper。默认离线、无设备、Fake。相机启用时同进程增加 perception 节点 | [交互进程与服务](../docs/RUNTIME_ARCHITECTURE.md) |
| `simulation.launch.py` | 单独运行 frozen_sim，向外提供遥测与仿真时钟 | [仿真包](src/companionbot_simulation/README.md) |
| `spatial_simulation.launch.py` | 组合 spatial_sim、spatial_state、tf_authority 和 robot_state_publisher | [空间与 TF](../docs/SPATIAL_STATE.md) |
| `slam_simulation.launch.py`、`slam.launch.py`、`map_review.launch.py` | 有限建图组合、上游 SLAM 启动、已保存地图复查 | [建图合同](../docs/SLAM_MAPPING.md) |
| `retail_simulation.launch.py`、`navigation.launch.py` | 书店选择建图或定位。定位组合启动 AMCL 和 Nav2。交互客户端独立启动 | [场馆导航](../docs/RETAIL_NAVIGATION.md) |
| `hardware.launch.py`、`mcu_transport.launch.py` | 前者由正式脚本的 hardware 组合调用，后者为独立通信诊断。不能同时占用同一串口 | [硬件与协议](../docs/CROSS_LANGUAGE_EMBEDDED.md) |

在仓库根使用 `source scripts/env.sh`、`bash scripts/build_ros.sh`、再次 source，然后 `ros2 launch companionbot_bringup interaction.launch.py`。各 package README 指出本地 owner 与 adapter。系统/实际数据流图、接口/生命周期/依赖、参数与调试命令统一见 [运行架构](../docs/RUNTIME_ARCHITECTURE.md)。原 stage9 文档保留为迁移记录。

`build/`、`install/`、`log/` 为生成产物。修改接口后用仓库脚本重建并重新加载 overlay。500 Hz 控制与 1 kHz 仿真物理保持本地调度。Bookstore 的 Nav2 已有物理仿真证据，实体执行与视觉跟随仍待验收。

空间数据链的节点/TF/time/迁移合同和有限运行命令见 [空间状态](../docs/SPATIAL_STATE.md)。description 不复制第三方 CAD，标准 robot_state_publisher 负责轮关节与传感器挂载。
