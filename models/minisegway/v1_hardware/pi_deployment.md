# Pi Runtime Release — 安装与运行

唯一正式入口仍是`scripts/demo_stage8_interaction.py`。hardware profile组合原Agent/Supervisor、原Nav2 backend和唯一C++ MotionAuthority，再由`HardwareMotionRuntime`持有原TwoPathProducer/Ruckig，经原C++ MCU Bridge到UART；不创建软件MCU。默认未使能，实体资格见[qualification](qualification.json)。完整首次上电顺序见[commissioning](commissioning.md)。

## 部署与设备

```bash
bash scripts/hardware_pi_prepare.sh
bash scripts/hardware_pi_build.sh
source scripts/hardware_env.sh
.venv/bin/python tools/hardware/devices.py --inventory
.venv/bin/python tools/hardware/deployment.py versions --output models/minisegway/v1_hardware/build_run/deployment/pi_versions_001.json
```

prepare仅接受Ubuntu24.04 ARM64；创建本机3.12 system-site-packages venv，核对同解释器pip，安装官方Jazzy源/ROS依赖、OpenOCD和commissioning依赖。build复用锁定RealSense4.56.4/librealsense2.56.5 RSUSB和SLAMTEC源码，第三方保存在忽略的`.venv/hardware_ws`，逐commit核对并原生构建。不复制WSL venv，不使用x86构建证明Pi性能。

`hardware/pi5/profile.json`是唯一设备profile，填写真实serial后用`devices.py --udev-rules`生成规则，安装步骤见commissioning。MCU/LiDAR symlink必须与配置serial的sysfs ancestry一致；D435要求原USB3线/SuperSpeed。空serial、错误设备、版本或权限均拒绝；没有仿真fallback。USB/风扇供电预算仍有采购阻断，不因软件识别成功放行。

## 三个运行阶段，同一个profile

- 默认`motion_enabled=false`：真实传感器/UART自检，保持DISARMED。不可用原因显示在preflight、runtime与MCU诊断中。
- 完成真实sensor/geometry/actuator资格后，`motion_enabled=true`且`task_navigation_enabled=false`：同一producer发送静止参考，允许人按原条件进行首次低风险静止平衡；无地图时不启Nav2任务。物理arm仍完全由MCU本地决定。
- 定位/扫描/地图配置合格后，`task_navigation_enabled=true`并选择原`--navigation-mode nav2`：同一Agent/Supervisor运行原任务与取消链，不复制导航程序。

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --no-mic --no-tts --hardware-config hardware/pi5/profile.json --hardware-preflight-only
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --no-mic --no-tts --hardware-config hardware/pi5/profile.json --exit-after 30
# 仅真实资格与本机地图绑定已接受后：
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --no-mic --no-tts --hardware-config hardware/pi5/profile.json --navigation-mode nav2 --ros
```

`--no-camera`禁用旧应用camera runner，D435仍由正式hardware launch的官方驱动拥有。hardware不接受`--fake`。FOLLOW原真实视觉资格未取得，保持明确拒绝；本轮没有认证实体FOLLOW或社会导航。

## 实际几何和时间

生成本轮制造配置的候选文件：

```bash
.venv/bin/python tools/hardware/export_runtime_geometry.py --output-dir models/minisegway/v1_hardware/build_run/pi/geometry_template
```

输出geometry.json、navigation_geometry.json、robot.urdf与profile_paths.json，当前轮距312.6mm、轮半径45mm。它们是可编辑且可读取的预算模板；真实轴向/安装位置/包络核验前`physical_geometry_calibration_accepted=false`。不把历史220mm仿真geometry静默用于实体。D435/LiDAR未知外参不生成假TF，必须实测补齐。

profile引用`calibration_file`，显式接受sensor/geometry/actuator三项并附真实证据；spatial还要求geometry_id和测得IMU源时间误差。任务导航另需geometry_config、robot_description_file、navigation_geometry_config、lidar_timing_calibration_file、navigation_bindings和catalog_file。LiDAR timing schema由`hardware_lidar.py load_calibration`定义，未标定只发布raw_scan；D435 timing schema沿用`hardware_rgbd.py`与`rgbd_timing.example.json`。

STATUS128与SENSOR129使用真实session和单调序号；桥通过四时刻probe映射MCU horizon至host monotonic并携带有效位/不确定性。生产者以该区间推导MCU tick，arrival只用于freshness，未映射/过期拒绝；Agent source time与MCU reference域显式转换。原640B块不变。ROS McuFrame DTO增加时间映射字段，旧ROSIDL消费者须随workspace重建；wire v2及129尺寸不变。

`BalanceState`只来自合格传感/时间DTO，由原SpatialState持有唯一odom和物理TF；AMCL/SLAM持有定位TF。没有定位/时钟覆盖不补identity或清零pitch。实际Nm始终unknown，电流只是有效窗口幅值；温度无传感器时unavailable。

STOP/CANCEL通过原MotionAuthority到MCU safety，旧任务/reference不恢复；MCU session改变锁定进程重启。独立失联/underrun不能由恢复heartbeat或新旧Nav2 cmd自动解除。Linux进程退出不能代替MCU安全和物理急停。

## 可选systemd

```bash
.venv/bin/python tools/hardware/deployment.py service --profile "$PWD/hardware/pi5/profile.json" --output models/minisegway/v1_hardware/build_run/deployment/operator_001/companionbot-hardware.service
systemd-analyze verify models/minisegway/v1_hardware/build_run/deployment/operator_001/companionbot-hardware.service
```

渲染不安装。用户手动预检通过后可亲自将文件安装到`/etc/systemd/system/`并enable；模板`Restart=no`、整组退出，无自动arm/任务重放。若要启动Nav2任务，应在人工核对profile与任务入口后明确配置ExecStart参数。本轮未安装或启动服务。

## 验证边界

固定软件端到端工具为`tools/verification/verify_hardware_motion.py`；确切文件名/结果以当前final_report索引为准。测试边界使用PTY/C99和显式传感/导航观测夹具，走生产C++权限/producer/bridge。真实硬件ready始终false；无实体的默认正式入口应nonzero并列出缺失，不用测试端点使其通过。Pi ARM64原生安装、USB/温升、真实串口/时序和实体运动均未实测。上游部署Borrow/Adapt/Reject见[记录](build_run/deployment/UPSTREAM.md)。

AMCL官方transient-local首次pose已由原reader匹配消费，晚订阅对照与一次正式Agent/Nav2修后复验通过；不再依赖碰巧赶上首次发布，也不注入pose。全部证据见[Pi验证](build_run/pi/validation_summary.json)。
