# V1 Commissioning Kit

当前整机采购/带电放行仍以[qualification](qualification.json)为准。以下命令是已实现工具；步骤中的通过条件必须由真实记录支持。没有设备时只做构建、PTY和默认DISARMED检查。本轮不采购、不烧录、不进行实体运动。

## 1. 断电装配与首次供电

按[唯一BOM](BOM.csv)、[机械包](build_run/mechanical/)与[电气包](build_run/electrical/)核对精确型号/孔位/轴堆叠，再执行包内装配顺序。电机轴只传递转矩；轮载由独立轴承座承受。轮距和底板是显式制造修订，禁止照旧220mm布局混装。用卡尺、扭矩工具、螺纹规核对D轴夹紧、轴向间隙、轴承对中、轮胎/线束净空；称重并保存逐件质量，供应商质量不是本机称量。

关键电源保护仍HOLD时停在断电装配，不连接Pi或电机。先在有保险的限流电源上，用万用表、示波器和电子负载检查电气包的5V窗口、启动/卸载阶跃、短路/反灌、急停断能与泄放波形；记录BMS满电拒收条件。未知保护指标不勾选通过。DRV8874改板、VREF/IPROPI与IMODE/PMODE必须按选定4035实物核对，不能直接插入原G2线束。

## 2. Pi5原生部署

Ubuntu24.04 ARM64、Pi5 4GB、独立本机venv；电机支路断开。prepare安装官方Jazzy源和依赖，不安装systemd服务、不arm。

```bash
bash scripts/hardware_pi_prepare.sh
bash scripts/hardware_pi_build.sh
source scripts/hardware_env.sh
.venv/bin/python tools/hardware/devices.py --inventory
```

填写`hardware/pi5/profile.json`的真实MCU/LiDAR/D435 serial，再执行：

```bash
.venv/bin/python tools/hardware/devices.py --udev-rules > models/minisegway/v1_hardware/build_run/deployment/99-companionbot.rules
sudo install -m 0644 models/minisegway/v1_hardware/build_run/deployment/99-companionbot.rules /etc/udev/rules.d/99-companionbot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

包版本、USB ancestry/USB3、权限或设备缺失即退出。禁止用PTY填入正式profile。部署源锁、版本导出和可选systemd见[pi_deployment](pi_deployment.md)。本机x86脚本检查不算Pi原生通过。

## 3. ARM构建、ST-LINK烧录与身份

首先用默认未使能header，电机拔下、驱动主电源断开。新会话目录不得覆盖已有证据。

```bash
source scripts/env.sh
.venv/bin/python -c 'import sys; print(sys.executable, sys.version)'
.venv/bin/python -m pip --version
.venv/bin/python tools/embedded/bootstrap_toolchain.py --download
.venv/bin/python tools/embedded/fetch_upstream.py
.venv/bin/python tools/embedded/fetch_imu.py
bash scripts/build_firmware.sh models/minisegway/v1_hardware/build_run/commissioning_001/firmware
# 默认仅核对产物SHA并打印OpenOCD命令，不接触ST-LINK：
bash scripts/flash_firmware.sh --build-dir models/minisegway/v1_hardware/build_run/commissioning_001/firmware
# 用户在核对G474RE、SWD及电机断电后，亲自执行：
bash scripts/flash_firmware.sh --build-dir models/minisegway/v1_hardware/build_run/commissioning_001/firmware --execute
```

烧录必须verify/readback；固件`cb_firmware_identity`含wire/schema/driver与实际header SHA。UART只读identity或SWD读回与manifest核对；session不是固件版本。准确工具与命令见[firmware](firmware.md)。烧录/CLI驱动失败保持断电，不跳过verify。

## 4. 安全未使能整链自检

保持`motion_enabled=false`、未按physical arm，真实设备连接、轮子悬空且机身固定。

```bash
source scripts/hardware_env.sh
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --no-mic --no-tts --hardware-config hardware/pi5/profile.json --hardware-preflight-only
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --no-mic --no-tts --hardware-config hardware/pi5/profile.json --exit-after 30
# 第二个终端，同环境：
.venv/bin/python tools/hardware/commission.py --capture-seconds 10 --output models/minisegway/v1_hardware/build_run/commissioning_001/unarmed.json
```

工具只读真实STATUS/SENSOR，显示session、安全状态、IMU/encoder、母线、电流有效窗、nFAULT/急停和缺失资格；缺数据/故障nonzero，保存原始JSONL。默认未校准可能明确失败，这是正确结果。无温度传感器时temperature unavailable；IPROPI不是实际Nm。切断SPI/编码器/驱动或UART后必须看到对应故障/失联，不能用假数据使profile通过。

## 5. 传感器、编码器和IMU标定

机体固定不动，只手动向前转被测轮一整圈；正转定义为前进方向。另一轮保持静止，采集开始/结束各停一秒。

```bash
.venv/bin/python tools/hardware/commission.py --capture-seconds 12 --encoder-side left --signed-turns 1 --output models/minisegway/v1_hardware/build_run/commissioning_001/encoder_left.json
.venv/bin/python tools/hardware/commission.py --capture-seconds 12 --encoder-side right --signed-turns 1 --output models/minisegway/v1_hardware/build_run/commissioning_001/encoder_right.json
```

每轮还要反转重复一次，`--signed-turns -1`且新输出名。程序核对选轮约2π、符号、另一轮不动、session/序号；64counts/motor-rev已含x4，50:1为3200/output-rev。未校准原始轮角只供方向/尺度检查，不作为合格空间状态。

```bash
.venv/bin/python tools/hardware/calibrate.py --capture-seconds 10 --output models/minisegway/v1_hardware/build_run/commissioning_001/stationary.jsonl
.venv/bin/python tools/hardware/calibrate.py --input models/minisegway/v1_hardware/build_run/commissioning_001/stationary.jsonl --output models/minisegway/v1_hardware/build_run/commissioning_001/imu_proposal.json
```

静止proposal不自动接受。proposal同时输出ROS与board/core偏置；header的GYRO_BIAS_X/Y/Z必须用`gyro_bias_board_rad_s=[ROS_y,-ROS_x,ROS_z]`，不能直接复制ROS数组。该值是已加载固件减偏后的残差，默认header偏置为零；再次标定须在已核身份的当前board偏置上加残差，不能覆盖成残差本身。另做六面重力方向/尺度和手动绕各轴旋转：ROS为前/左/上右手系，pitch正方向nose-down，不能改K符号补偿接反。记录DRDY、SPI关联/滤波延迟、时钟误差与实际挂载。IMU源时间、D435 metadata、LiDAR扫描区间或外参缺界时保持SpatialState/Nav2 unavailable。配置header生成schema、独立sensor/controller/bench资格见firmware.md。

## 6. 受保护支架上的独立空载电机脉冲

仅在电源/急停/硬限流实测合格后进行；默认固件拒绝。准备含真实限流/接线证据的**独立BENCH_QUALIFIED配置**，PC9维护跳线在启动时为高；正常运动与维护启动互斥。先关闭正式app和bridge，确认串口只有维护工具占有。轮子悬空、机身约束、人员远离，一人掌握物理急停。

```bash
.venv/bin/python tools/embedded/motor_bench.py --device /dev/companionbot/mcu --side left --duty 0.05 --duration-ms 500 --fixture-secured --output models/minisegway/v1_hardware/build_run/commissioning_001/bench_left.json
```

命令只进入最多5s待按窗口；新按下并持续保持本地physical arm才输出，松开停止。MCU硬界单轮≤10%duty、≤1000ms；故障/急停/超时停止；工具退出发STOP。对左右轮分别做正/负短脉冲，使用新证据名。示波器核对PH/EN/SLP、VREF限流和IPROPI，记录电机/编码器方向、空载电流、实际母线与温升；软件completed只表示脉冲调度完成，不能写成转矩标定通过。通信失败依赖MCU本地期限，不能反复发命令求转动。

## 7. 首次低风险平衡

拆除PC9维护跳线并重启正常固件。先完成机械承重、保护、电流/电压模型、方向、IMU/时钟及本地2ms最坏时序验收；采用上一轮已保存硬件K与I0=0修正，**本轮不重新综合/调参**。真实证据经Owner接受后生成独立header，默认发布二进制不被就地改资格。

系绳、防倒支架、两人配合、轮前后无人，先启动同一hardware profile并保持零参考。确认fresh heartbeat、NORMAL、近零速度/参考、姿态在原本地arm窗口；再由人新按physical arm。先只观察静止平衡，再测试原STOP/CANCEL和链路失联；每阶段记录实际传感/状态/输出、急停与失败原因。缺任何前置条件停在诊断，不通过Agent任务绕过。软件STOP可继续平衡；物理急停失能后会倒。

## 8. 安全退出与恢复

正常Ctrl+C触发任务撤销/有界STOP与整图关闭；核对本地状态，不把Linux退出当硬件断能。失控风险先按物理急停并防倒，再断电。保存原始日志/波形后检查供电、时间、坐标、接线和权限原因。MCU重启/session改变、过期/断流或独立故障后不恢复旧task/reference；按报告要求重启、自检、新任务和新的本地arm边沿恢复。软件不能清除物理故障，也不代发旧heartbeat。

本手册的通过条件不构成实测通过。软件检查、制造资料和采购阻断分别见唯一final_report。
