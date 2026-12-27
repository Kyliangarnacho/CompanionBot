# companionbot_bringup

统一管理启动组合、设备预检和必要进程的退出。正式交互委托给 behavior，运动授权与控制仍由 follow、control 和 MCU 负责。

- `launch/interaction.launch.py`：唯一正式 bringup，启动 behavior app，按相机配置组合 interaction/perception；默认无设备/Fake/headless/no_mic/no_tts。可选 camera_tf 独立进程。
- `config/interaction.yaml`：安装的 ROS adapter 参数；支持 namespace/params_file/agent_config，算法沿用原配置；`companionbot_bringup/processes.py` 统一 required-process 退出，保留失败状态。
- `launch/retail_simulation.launch.py`：Bookstore 建图与定位互斥。定位组合通过 `navigation.launch.py` 启动 AMCL 和 Nav2，默认 BASELINE。SHADOW 只观测社会代价，SOCIAL 运动资格未通过。见 [商业场景导航](../../../docs/RETAIL_NAVIGATION.md)。
- `companionbot_bringup/hardware_profile.py`：根脚本显式启用 hardware 后，检查设备、标定与运行选项，组合原生运动运行时和 `launch/hardware.launch.py`。缺设备即失败，无仿真回退。
- `launch/hardware.launch.py`：启动 MCU bridge。Full 另含 LiDAR、D435 驱动与时间适配、设备监测，按配置启用空间链和导航。Lite 仅要求 MCU，不提供导航或 FOLLOW。默认运动关闭。
- `launch/simulation.launch.py`：有限冻结控制遥测诊断，启动 simulation frozen_sim。
- `launch/mcu_transport.launch.py`＋`config/mcu_bridge.yaml`：显式设备通信调试，默认command TX关闭，不启动planner/Agent/电机；协议及操作见 [跨语言合同](../../../docs/CROSS_LANGUAGE_EMBEDDED.md)。
- setup.cfg：原根依赖/authority/唯一入口检查。

完整依赖见 `package.xml`。在仓库根执行 `source scripts/env.sh` 后可运行以下命令。

```bash
ros2 launch companionbot_bringup interaction.launch.py
# 有限诊断：
ros2 launch companionbot_bringup simulation.launch.py duration_s:=8.0
```

launch 不接终端 stdin；终端交互用根正式脚本。`interaction.launch.py` 可选择 Nav2 客户端，所需定位和导航服务由独立组合启动。配置、参数/service 合同与启动退出见 [运行架构](../../../docs/RUNTIME_ARCHITECTURE.md)。

`spatial_simulation.launch.py` 是有限无 GUI 空间诊断，启动 spatial_sim、spatial_state、C++ tf_authority 与官方 robot_state_publisher；同一几何/LiDAR 配置路径供仿真与 TF 消费。参数、手动 RViz 与能力边界见 [空间合同](../../../docs/SPATIAL_STATE.md)。

`slam.launch.py` 包含上游原版 online_async_launch；`slam_simulation.launch.py` 组合既有空间图与有限 mapping intent 序列，保留 MCU safety；`map_review.launch.py` 仅使用官方 map_server。参数、四种地图文件、手动 RViz 与边界见 [建图合同](../../../docs/SLAM_MAPPING.md)。
