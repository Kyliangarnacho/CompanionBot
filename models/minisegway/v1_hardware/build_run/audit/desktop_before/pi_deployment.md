# Pi5 device software and deployment

本轮提供真实设备诊断 profile、官方驱动组合、源码锁定部署和MCU传感/时间适配。**这不是可运行的硬件导航release**：现有NavigationRuntime使用同进程仿真链，producer→真实串口的主链尚未完成；本profile不创建Agent、FakeRobot或第二套authority，不发送Reference/heartbeat/resume。原simulation和正式交互模式保持。

## 上游实际审查与选择

- **Borrow** [realsense-ros 4.56.4](https://github.com/realsenseai/realsense-ros/tree/4.56.4)，Apache2.0；实际读`realsense2_camera/src/base_realsense_node.cpp`的`frameSystemTimeSec`、`setBaseTime`、`publishMetadata`及`launch/rs_launch.py`，不是只读README。该release明确加入Ubuntu24/Jazzy。SDK锁[v2.56.5](https://github.com/realsenseai/librealsense/tree/v2.56.5)，源码RSUSB backend，避免为Pi内核运行未知补丁；不同时安装系统版本SDK。ARM64构建、USB带宽与温升尚未实测。
- **Adapt** [SLAMTEC sllidar_ros2 commit34300099](https://github.com/Slamtec/sllidar_ros2/commit/34300099fadfc772965962dec837bf436706188f)，实际读`src/sllidar_node.cpp`的参数、health、scan发布和退出路径。A1使用115200、5.5Hz初值，原厂USB adapter。scan header来自阻塞`grabScanDataHq`之前的host now，**不是设备采样时钟**；保留原raw时间，remap到`hardware/raw_scan`，不发布可供导航冒充合格的`scan`。
- **Reject** 为接入驱动引入micro-ROS普通差速PID、第二套ros2_control authority、伪TF、自动恢复arm或将arrival写成采样。相机`publish_tf=false`，没有已标定挂载就不发TF。正常RGB/Depth/CameraInfo及原厂JSON metadata仍可供实测/标定。

精确ref与许可证在`hardware/pi5/upstream.lock.json`，第三方原件下载到忽略的`.venv/hardware_ws`。构建记录resolved commit、apt与Python版本；当前联网克隆在WSL代理不可达，不能声称已完成Pi原生依赖/驱动编译。

## 可执行准备

用户先准备Ubuntu24.04 ARM64及[官方ROS2 Jazzy apt源](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)，再运行：

```bash
bash scripts/hardware_pi_prepare.sh
bash scripts/hardware_pi_build.sh
source scripts/hardware_env.sh
.venv/bin/python tools/hardware/devices.py --inventory
```

prepare核ARM64/Ubuntu，建立独立3.12 system-site-packages venv，核解释器/pip，再装仓库依赖。Pi5上的CPU torch/model wheel、ARM64 MuJoCo/Ruckig构建及4GB内存仍需本机执行；缺包或版本失败立即退出，不改用WSL或系统Python冒充。

将真实三个USB serial填写`hardware/pi5/profile.json`，不要修改未接受的标定/运动字段。确认权限后：

```bash
.venv/bin/python tools/hardware/devices.py --udev-rules > models/minisegway/v1_hardware/results/99-companionbot.rules
sudo install -m 0644 models/minisegway/v1_hardware/results/99-companionbot.rules /etc/udev/rules.d/99-companionbot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --hardware-config hardware/pi5/profile.json --hardware-preflight-only
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --hardware-config hardware/pi5/profile.json --exit-after 30
```

USB serial和稳定串口symlink必须同一sysfs ancestry；D435检查8086:0b07和SuperSpeed。检查ROS包与审查版本。空serial、无设备或非Pi主机均nonzero。入口startup10s内必须有真实MCU status/RGB/depth/scan；MCU status丢250ms、image丢500ms、scan丢750ms让required graph失败。这些是receipt liveness，不能认证采集年龄或物理安全。

正式simulation仍使用原命令，可显式加`--platform-profile simulation`。硬件模式不接旧相机、不使用`--fake`。正常硬件profile处于`UNARMED_DIAGNOSTICS`，不提供运动任务。

## MCU空间与时间接口

新增兼容wire v2消息详`wire_extension.md`。桥仍默认禁command TX；硬件profile仅启用50Hz只读clock nonce。四时刻区间包含UART、USB和调度延迟，按G474 HSI保守5%工程包络增长（不假定100ppm晶振）。映射过旧、区间过宽、源时间反转/重复/过期、IMU age超过5ms均不可有效发布。

`publish_device_spatial`默认false。开启需要真实标定证据、geometry_id和`imu_source_uncertainty_s`，该项至少1.201ms覆盖833Hz相位，另必须实测DRDY IRQ、读缓存关联和LPF group delay；不能只把默认填写成下限。总clock+IMU+hostROS配对uncertainty不得超过2ms；否则unavailable。原500Hz被动roll/Euler yaw、wheel PLL和pitch/path经过128B coherent telemetry输出，桥可发布`BalanceState`及`imu/data_raw`，由原spatial_state接唯一odom authority。**当前硬件profile没有自动启动它，也没有未标定URDF/外参**。

`mcu/sensors`始终保留原始诊断dto，电流值只代表驱动有效窗口的瞬时幅值，duty是软件输出，不是actual torque；actual Nm保持unknown。源epoch变化后已运行的空间owner要求显式重启；不连接旧odom。

## 首次只读标定

电机支路断开、机器人固定、轮子悬空：

```bash
.venv/bin/python tools/hardware/calibrate.py --capture-seconds 10 --output models/minisegway/v1_hardware/results/stationary.jsonl
.venv/bin/python tools/hardware/calibrate.py --input models/minisegway/v1_hardware/results/stationary.jsonl --output models/minisegway/v1_hardware/results/stationary_proposal.json
```

程序只订阅`/companionbot/mcu/sensors`，记录原us时间、六轴SI、轮体相对角及电气反馈；不会命令电机。>=100帧、非有限值、gyro明显运动/轮变化均拒绝静止proposal。输出偏置/噪声/重力及待办，`physical_sensor_calibration_accepted=false`。六面尺度/轴向、人工整圈计数/符号、时延和电机电压模型还需真实证据。未合格输出不变成自动arm许可。

## 启动/退出与自动启动

同一app监视设备与required launch；Ctrl+C、有限时长或子进程故障结束整图，先SIGINT再有界TERM/KILL，保存`hardware_preflight.json`、`hardware_runtime.json`和ROS日志。没有respawn/重放任务。`hardware/pi5/companionbot-hardware.service.in`仅模板；用户填实际`@ROOT@/@USER@/@PROFILE@`并完成手动诊断后，可自行安装/enable。`Restart=no`、`KillMode=control-group`，开机仍不arm。本轮未安装服务。

## 无实体实际验证

同venv pytest覆盖profile/udev/未标定拒绝/缺设备与128B单位解码；native DeviceClock验证未知/过宽/过期/漂移。`tools/hardware/verify_device_bridge.py`使用PTY、生产C++ bridge和真实DDS，覆盖raw源数据、四时刻探针、总uncertainty、duplicate/reorder及MCU失联退出；fixture明确不是设备。

首次沙箱阻止localhost sockets/getifaddrs，负结果在`results/pi/bridge_extensions`和`bridge_existing`；经授权允许本地socket后同样的测试在`bridge_extensions_network`及`bridge_existing_network`通过。后一组原有19项transport回归通过；扩展8项通过，收到147份raw、131份source spatial、154份仅clock探针，command TX为0。不能推及Pi/G474实体时序。三包build通过；初轮编译API/警告失败已修正，保留build日志。

## D435 typed metadata实现与新增验证

`hardware_rgbd.py`消费锁定官方`realsense2_camera_msgs/Metadata`的frame_number、clock_domain、frame_timestamp（毫秒），按exact Header连接RGB/aligned depth/CameraInfo及各元数据，保留原设备来源。未标定明确invalid；只有设备serial/host boot epoch、证据SHA、有效设备时间区间、clock映射≤2ms、同步≤5ms及已确认counter关系全部匹配才可valid。重启/水位回退/唯一Graph endpoint变化要求重启source，不伪称Python可取得逐消息GID。

官方4.56.4的`fix_depth_scale`把输出16UC1统一为毫米，不能把设备可调depth_units原值不加处理地当ROS尺度。原始JSON里的其他timestamp保持SDK单位，不静默替换source。

`results/pi/rgbd_adapter_fixture_03/summary.json`使用实际官方Metadata包与生产adapter、真实DDS，5项/53份metadata通过（未知映射invalid、合格fixture可valid、device source/pair身份、错counter拒绝、reset重启）。前两轮Jazzy MessageInfo API错误保持原始日志。所有fixture明确synthetic，不进入生产profile，也不认证D435/Pi。tag已升级精确commit并在部署脚本比对SHA。

最终依赖修正：`behavior.app`不import bringup；唯一根脚本将硬件runner显式注入同一app，simulation/正式ROS业务默认不变。直接运行packaged app的hardware参数会拒绝，提示使用唯一正式根入口。

收口补验：正常SIGINT处理修正后`results/pi/rgbd_adapter_shutdown/summary.json`的7项/55份metadata通过，包含已标定/未标定两种进程正常退出；没有重复运行实体或运动场景。
