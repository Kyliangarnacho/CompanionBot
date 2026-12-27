# 从购买到第一次受保护平衡

本轮推荐A，B为延期Pi的同硬件备选。选型/价格条件见[采购指南](Purchase_Guide.md)，实际针脚见[接线图与表](cost_revision/electrical/wiring.md)，孔图见[机械装配](cost_revision/mechanical/assembly.md)。本文件的命令是真实入口；没有实体前HARDWARE_VERIFIED=false。默认固件能读真实传感器但不允许输出，标定和首次试车许可须按以下顺序取得，不能把已经成功平衡作为第一次试车许可的前提。

## 1. 验货、机械装配

买齐BOM准确规格。尤其核电机12V201rpm/21.3比/低流1A堵转版本、DRV8833同图12pin/R150、2S受保护电池持续≥6A。Pi二手验启动/4GB/USB/网络/卡/散热；Nucleo验ST-LINK/SWD/VCP。

先装17mm孔距支架、4mm夹紧轮毂及65×26mm轮，再两块170×120mm板与四110mm柱；轮距180mm。螺钉进入齿箱≤3mm，轴夹持≥8mm、轮载力线距齿箱面≤20mm。支架轴高不符时用包内简单打印件；不靠强扭轴线装配。Pi/MCU在上板，电池双绑带，IMU刚性固定，线不得碰轮。手转顺滑、无轮毂滑动，所有螺钉可拧紧。称整车≤1kg，当前名义预算0.888kg不是实测；超重先去掉非必要物，不装旧重底盘或载荷。

## 2. 断电接线与分支检查

逐端子照图连接，全部公共地。PA8/9/10为TIM1 AF6，**PA11 CH4为AF11**；不要误当四脚同AF。GY-521用3.3V、PB8/PB9 I2C、PC4 INT、AD0地，X朝左/Y朝后/Z朝上。编码器3.3V工作需卖家确认，不能把不兼容5V输出直接接MCU。

电池近端主5A保险、逻辑4A、电机2A；DC-DC固定5V5A到Pi GPIO2/4与GND6/9，电机与大电流回流不经信号地。模块VM旁2200µF/16V。独立双极开关一极断SLEEP请求、模块端1k下拉，另一极反馈PC8；FAULT仅10k上拉到3.3V。总开关DC额定与线径匹配。

先拔Pi和电机，万用表检查极性、短路、保险、失能开关和GND。测转换器空载，再测负载末端4.90–5.15V和温升；超出就停，不能直接接Pi碰碰运气。Pi GPIO供电时不得再插USB-C第二电源。电池只配8.4V CC/CV充电器且离车充电。详细回灌/保护依据见[电源说明](cost_revision/Power_and_Safety.md)。

A：Pi USB数据线接ST-LINK，NUCLEO JP5[1-2]、JP6 ON，按板修订核UM2505。B：同5V转换器到CN7-6 E5V/GND CN7-8，JP5[5-6]、JP6 ON；不能把无USB枚举的充电线当独立运行供电。

## 3. 建立会话、构建和烧录默认禁能固件

以下在仓库根目录执行；不覆盖旧会话。Windows/WSL/Pi各自venv不能复制。

```bash
export LITE=models/minisegway/V1_Lite_Build_Release
export LC="$LITE/cost_revision"
export RUN="$LC/results/first_boot_001"
mkdir -p "$RUN"
export ROS_LOG_DIR="$PWD/$RUN/ros_logs"
readlink -f .venv/bin/python
.venv/bin/python --version
.venv/bin/python -m pip --version
source scripts/env.sh
.venv/bin/python tools/embedded/bootstrap_toolchain.py --download
.venv/bin/python tools/embedded/fetch_upstream.py
.venv/bin/python tools/embedded/fetch_imu.py
bash scripts/build_firmware.sh "$RUN/build_A" "$LC/firmware/lite_A.h"
bash scripts/flash_firmware.sh --build-dir "$RUN/build_A"
```

正常：生成ELF/BIN/HEX/manifest，身份含drv8833/mpu6050/operator=uart，三资格false。最后命令默认只核SHA并显示烧录命令。用户确认电机主电源断开后亲自执行：

```bash
bash scripts/flash_firmware.sh --build-dir "$RUN/build_A" --execute
```

正常：OpenOCD verify通过。失败查数据USB线、ST-LINK、板供电/SWD，不跳过verify。B把build_A/header替换为build_B与`lite_B.h`；身份operator=local-buttons，不能误刷A后期待按钮运动。旧4035固件不用于本次器件。Lite由当前CMake＋条件HAL构建，不用旧Full的CubeMX工程再生覆盖源码。

## 4. A部署Pi，识别真实设备

Pi安装Ubuntu24.04 ARM64。电机支路断开，在Pi执行：

```bash
bash scripts/hardware_pi_prepare.sh lite
bash scripts/hardware_pi_build.sh lite
source scripts/env.sh
.venv/bin/python tools/hardware/devices.py --profile "$LITE/software/pi_profile.json" --inventory
```

将实际ST-LINK序列号填入`software/pi_profile.json`的mcu_usb_serial，921600/8N1保持；不填PTY或易变ttyACM号码。

```bash
.venv/bin/python tools/hardware/devices.py --profile "$LITE/software/pi_profile.json" --udev-rules > "$RUN/99-companionbot.rules"
sudo install -m0644 "$RUN/99-companionbot.rules" /etc/udev/rules.d/99-companionbot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
.venv/bin/python tools/embedded/firmware_identity.py --device /dev/companionbot/mcu --manifest "$RUN/build_A/release_manifest.json"
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --hardware-preflight-only --output-dir "$RUN/preflight"
```

正常：真实Pi/MCU检查，不要求未购相机/雷达。缺设备或串号错误应非零/DISARMED。Pi原生安装/性能尚未在本工程实测；开发机build不是Pi验收。B可用USB仅作首次只读采集/烧录，正式按钮运动拔掉电脑线，使用E5V车载供电。

## 5. 读取IMU与手转编码器，生成标定提案

A启动同一正式入口的未使能诊断：

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --exit-after 45 --output-dir "$RUN/diagnostic"
# 另一终端加载同环境及RUN后：
.venv/bin/python tools/hardware/commission.py --capture-seconds 10 --output "$RUN/unarmed.json"
.venv/bin/python tools/hardware/calibrate.py --capture-seconds 10 --output "$RUN/stationary.jsonl"
.venv/bin/python tools/hardware/calibrate.py --input "$RUN/stationary.jsonl" --output "$RUN/imu_proposal.json"
.venv/bin/python tools/hardware/commission.py --capture-seconds 12 --encoder-side left --signed-turns 1 --output "$RUN/left_forward.json"
.venv/bin/python tools/hardware/commission.py --capture-seconds 12 --encoder-side right --signed-turns 1 --output "$RUN/right_forward.json"
```

B没有Pi时，在已构建本仓库ROS工作区的Ubuntu/WSL主机上，只用真实VCP进行首次只读诊断；这是调试入口，不是绕过A正式Hardware Profile的平台门禁。先用`ls -l /dev/serial/by-id/`找到真实板，禁止PTY；关闭其他串口owner后执行：

```bash
export MCU_VCP=/dev/serial/by-id/实际ST_LINK_VCP设备名
ros2 run companionbot_control mcu_bridge --ros-args -r __ns:=/companionbot -p device:="$MCU_VCP" -p baud:=921600 -p allow_command_tx:=false -p enable_clock_probe:=true -p strict_device_watchdog:=true
# 另一终端用上面相同commission.py/calibrate.py命令采集。
```

采集结束关闭bridge、保存证据；B正式运行使用车载E5V，不连接电脑USB供电。B独立标定文件来自`measured_B.template.json`，生成header时必须加`--local-operator`，不能把A模板直接改名。

静置应约9.81m/s²，WHO_AM_I=0x68，DRDY持续，无掉样/饱和。各轮反转一圈再用`--signed-turns -1`与新文件名记录。AB四倍频名义1022.4，实测不符先查版本/计数定义，不改误差门槛。六面重力、前倾/后倾/偏航验证轴向；gyro偏置提案为当前固件减偏后的残差，板轴为`[ROS_y,-ROS_x,ROS_z]`，重复标定加到已知旧偏置而非覆盖成残差。

MPU6050滤波名义延迟2ms，真实DRDY、读出和估计horizon分别保留。Lite不通过降低不确定性去伪造Full的2ms空间资格；默认不发布TF/空间状态，但实际MCU控制反馈仍进入原硬件运动路径。

## 6. 接受传感标定，再做支架受限电机测试

复制对应模板并填写实际值及真实证据路径：

```bash
cp "$LC/firmware/measured_A.template.json" "$RUN/measured_A.json"
nano "$RUN/measured_A.json"
```

先接受传感/方向/尺度数据，补`sensor_evidence`路径并将`calibration_accepted`设true；保留`lqr_qualified=false`。电源、独立失能、R150/FAULT和机械固定检查合格后，补`bench_evidence`并设置`bench_qualified=true`，允许有限脉冲；证据是本次实测记录，不是本手册或测试夹具。

```bash
.venv/bin/python tools/embedded/configure_hardware.py --parameters "$LC/hardware_parameters.json" --control "$LC/control.json" --input "$RUN/measured_A.json" --output "$RUN/bench_A.h"
bash scripts/build_firmware.sh "$RUN/bench_build" "$RUN/bench_A.h"
bash scripts/flash_firmware.sh --build-dir "$RUN/bench_build" --execute
```

PC9维护跳线在启动前接3.3V；关闭正式app/bridge，保证一个串口owner。机身固定、轮离地≥30mm、一人守独立失能：

```bash
.venv/bin/python tools/embedded/motor_bench.py --device /dev/companionbot/mcu --side left --duty 0.05 --duration-ms 500 --fixture-secured --output "$RUN/bench_left.json"
```

新按并持续保持本地ARM才输出；松开/超时/FAULT/失能即停。分别做左右及正负，用不同文件名；硬上限10%/1s不变。观察驱动与编码器同向、无卡滞、母线正常，requested/duty与实际转矩分开；没有电流镜时电流/actualNm未知是正常，不能填0或复制请求。正常软件STOP与硬失能会倾倒的区别必须亲自验证。

## 7. 首次受保护平衡许可

拆PC9跳线、重启。当前一次Lite名义检查有限且未达到全部旧settling标准；新K是起点，不是实物认证。确认传感、受限电机方向、供电/FAULT/独立失能和支架均合格后，Owner可写`controller_evidence`为**受保护首次试车许可**，将`lqr_qualified=true`。不要求先成功平衡才能签首次许可，也不能把许可写成平衡验收。保持K不做批量搜索。

生成新的独立header/build并verify烧录；A命令同上，把输出改为trial_A.h/trial_build。B同模板、命令另加`--local-operator`，不会作为UART失联自动fallback。实际轮径/计数/方向/偏置填测量值；缺任何证据不改资格。

A在`cost_revision/software/geometry/sensor_calibration.template.json`独立复制实测文件，填写sensor/geometry/actuator三个accepted标志、同geometry_id和真实evidence_files；profile的calibration_file指向该文件，motion_enabled才改true。publish_device_spatial仍false，task_navigation_enabled仍false，不能伪造地图或相机资格。硬件/固件software_match只说明型号配置匹配，不替代这些实测门禁。

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --exit-after 10 --output-dir "$RUN/first_balance"
```

先零参考、fresh MCU反馈，在原近静止窗口由人新按ARM；保护架限制绝对pitch约±5°，轮前后无人。底板约7°可能触地，不能照旧大车倾角试验。几秒内有持续振荡、接地、欠压/过热/FAULT则停止并保存日志，必要时独立失能，不加大输出求站住。

## 8. 低速前进、转向、停止

静止平衡、正常STOP及故障失联屏障通过后，用同一正式入口：

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --hardware-motion-file "$LITE/software/forward_2s.json" --exit-after 8 --output-dir "$RUN/forward"
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --hardware-motion-file "$LITE/software/turn_left_2s.json" --exit-after 8 --output-dir "$RUN/turn"
```

初始文件为0.03m/s或0.12rad/s、2秒，不自动循环。文件删除/修改、期限或退出撤权STOP；Ctrl+C正常退出。确认实际速度已归零后支撑机身、物理失能、关Pi、总断电。Linux退出不证明驱动已断能，不另起第二实例抢串口发STOP。

B拔电脑线独立供电，使用B固件：原ARM新按使能后，PB0按钮前进、PB1按钮左转，按住有效且每次最多2秒，松开/到期进入原SafetySTOP；重新运动需要新的按钮边沿。UART只读和STOP不能让另一源抢占，硬STOP后不会因恢复按钮自动恢复旧任务。B只是独立运动小车，不提供视觉跟随/导航。
