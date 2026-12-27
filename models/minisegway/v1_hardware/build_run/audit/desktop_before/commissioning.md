# V1 首次部署、来料检查与台架调试

适用本工程唯一候选BOM，当前采购/运动放行状态见final_report与qualification.json。**目前不能按本手册直接完成首次平衡：关键设计及软件退出条件尚未满足。** 以下步骤明确区分已提供命令与尚不可执行的实体阶段；没有默认自动arm、没有软件解除急停。

每次测试建独立目录，禁止覆盖旧证据：

```bash
cd ~/projects/CompanionBot
export ROS_LOG_DIR="$PWD/models/minisegway/v1_hardware/results/commissioning_001/ros_logs"
mkdir -p models/minisegway/v1_hardware/results/commissioning_001
```

## 1. 来料与断电装配

前置：hardware_design.md的采购阻断已关闭，厂家确认轴端允许径向载荷、低端硬限流可满足电机保护；不可将估算当厂家额定。

按BOM核SKU、编码器64 counts/motor-rev已经含x4、50:1减速比和3200 counts/output-rev；不得购买同名不同速比。按assembly_layout.svg与硬件预算放置电池、功率转换器、相机与LiDAR，检查轮毂set screw压在6mm D轴平面，M3孔与#4-40孔不可混用。图中未放行的孔位不能直接加工。外壳、应力释放、绝缘、电池固定、防跌落支架和急停可达性全部检查。

通过：实际尺寸/安装孔/轮轴悬臂/载荷与图纸闭合，逐件称重，空载与0.25kg载物质心复核。失败：保持电池断开，改机械图及预算后重新审查，禁止靠调gain掩盖机械问题。

## 2. 供电台架（Pi、电机均不连接）

前置：使用限流实验电源、万用表、示波器和带保险的线束；急停已经切断驱动支路，泄放器在急停下游。低压电子支路保持独立保险；不得让USB同时作为另一电源反灌Pi。

按电气图检查极性、共地星点、保险与裸露接点。Mean Well模块先调5.1V，使用25W假负载测试输入电压下限、启动/卸载阶跃、纹波、线缆压降和短路保护；实测允许范围按Pi官方电源要求填写，未知值不得判pass。再接Pi，检查5V与GND双线供电、独立保险和USB1.6A策略。GPIO供电没有USB-PD协商，不得仅因额定10A就宣称供电成功。

通过：所有实测值落在厂家允许范围，Pi无undervoltage、重启或USB重连，保险/急停支路符合图。失败：切断电源，保存示波器波形与负载记录；不带故障接入MCU/电机。

## 3. Pi系统准备与依赖

前置：Pi5 4GB、Ubuntu Server24.04 ARM64、联网、有官方ROS2 Jazzy apt源；先安装官方系统更新，用户亲自完成镜像写卡与启动。不在WSL把x86虚拟环境复制到Pi。

```bash
bash scripts/hardware_pi_prepare.sh
bash scripts/hardware_pi_build.sh
source scripts/hardware_env.sh
.venv/bin/python -c 'import sys,platform; print(sys.executable,sys.version,platform.machine())'
.venv/bin/python -m pip --version
```

通过：ARM64原生构建返回0、部署目录记录resolved commits、apt和Python版本。此环境未实际在Pi执行，不能据WSL构建结果勾选。失败：停止后续启动，检查版本、RAM、依赖与日志，不改用系统Python运行项目。

## 4. 交叉编译与用户烧录

前置：项目venv、锁定ST HAL/CMSIS/LSM6DSOX官方源码与工具链已准备；驱动主电源断开，电机拔下。首次只烧录默认未标定、未使能固件。

```bash
.venv/bin/python -c 'import sys; print(sys.executable,sys.version)'
.venv/bin/python -m pip --version
# 首次在Ubuntu/WSL准备锁定工具链与上游缓存：
.venv/bin/python tools/embedded/bootstrap_toolchain.py --download
.venv/bin/python tools/embedded/fetch_upstream.py
.venv/bin/python tools/embedded/fetch_imu.py
.venv/bin/python tools/embedded/fetch_upstream.py --verify-only
.venv/bin/python tools/embedded/export_frozen_config.py --check
.venv/bin/python tools/embedded/generate_board_projects.py --check
bash scripts/build_firmware.sh "$PWD/models/minisegway/v1_hardware/results/commissioning_001/firmware"
sha256sum models/minisegway/v1_hardware/results/commissioning_001/firmware/companionbot_g474.{elf,hex,bin}
```

用户安装官方STM32CubeProgrammer CLI后，亲自运行（本工程未执行真实烧录）：

```bash
STM32_Programmer_CLI -c port=SWD -d models/minisegway/v1_hardware/results/commissioning_001/firmware/companionbot_g474.hex -v -rst
```

通过：CLI设备识别为G474RE，编程与readback verify均成功；用户通过SWD/GDB读取只读`cb_firmware_identity`，与构建manifest身份一致，保留日志。仅收到UART session不构成固件身份验证。失败：保持电机断开，检查ST-LINK、板卡型号、供电及SWD，禁止跳过verify；可烧回先前已核SHA的未使能固件，不能刷未知文件。

## 5. 稳定设备路径与启动自检

前置：D435原USB3线、A1原USB adapter、Nucleo ST-LINK接Pi，电机支路仍断开；serial必须来自真实设备，不能复制其他机器人serial。

```bash
source scripts/hardware_env.sh
.venv/bin/python tools/hardware/devices.py --inventory
# 将真实serial填写到hardware/pi5/profile.json，再生成精确匹配规则：
.venv/bin/python tools/hardware/devices.py --udev-rules > models/minisegway/v1_hardware/results/commissioning_001/99-companionbot.rules
# 用户核对规则后安装（不采用VID/PID通配串口规则）：
sudo install -m 0644 models/minisegway/v1_hardware/results/commissioning_001/99-companionbot.rules /etc/udev/rules.d/99-companionbot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --hardware-config hardware/pi5/profile.json --hardware-preflight-only
```

通过：唯一设备匹配、USB3、串口权限、ROS参数、锁版本和标定检查均通过。缺任何设备或标定则明确nonzero/unavailable；当前空profile预期失败。失败：修复真实设备路径/权限/接线，禁止以symlink指向PTY或传感器替身。

## 6. 无动力传感器与标定

前置：实体固定在支架，轮子悬空，驱动电源隔离；IMU接线轴向按pinout.md，板载physical arm按钮不按下。

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --no-camera --headless --hardware-config hardware/pi5/profile.json --exit-after 30
# 另一终端，只读采集，不会写入MCU或arm：
.venv/bin/python tools/hardware/calibrate.py --capture-seconds 10 --output models/minisegway/v1_hardware/results/commissioning_001/sensors.jsonl
.venv/bin/python tools/hardware/calibrate.py --input models/minisegway/v1_hardware/results/commissioning_001/sensors.jsonl --output models/minisegway/v1_hardware/results/commissioning_001/calibration_proposal.json
```

手动向前转左右轮，确认各自增量、每圈3200计数及轮体相对角语义；倾斜机体，检查六轴单位、重力方向、pitch/roll/yaw符号，避免改变LQR符号补偿接反。静止记录gyro偏置与噪声、温漂；标定程序结果只是候选，不能自动把`calibration_accepted`设true。实测833Hz DRDY、500Hz消费、读数age、断线、饱和、encoder wrap和SPI错误。时钟探针只提供保守区间，IMU滤波/IRQ/相位、LiDAR采集区间与D435采集metadata未获界时，空间/视觉运动仍unavailable。

通过：传感器身份、轴向、计数及故障全部符合；测量证据路径及SHA完整。失败：保持未arm，修接线/轴向/标定，不伪造sensor_valid。校准header使用`tools/embedded/configure_hardware.py --help`所列schema，构建时显式选择该header；旧冻结参数不覆盖。

## 7. 电机空载测试——当前禁止进入

前置退出条件：硬件限流实测合格，急停直接拉低两个SLP并切断驱动电源，供电/泄放/ADC电流有效窗已验证；电机参数、方向和编码器符号有独立记录。**当前没有已验收的独立本地电机台架模式，不能发送ReferenceBlock冒充安全电机测试命令；本阶段未交付为可执行。**

后续必须由本地受限测试模式完成短时低电流正/反转、松按钮停止、故障断能、急停和掉电检查；不得经ROS/Agent模拟physical arm。需要明确时长/电流硬界、实际电流和示波器反馈，之后才能进入8。当前不提供危险的临时PWM命令或“将宏改1即可运行”步骤。

## 8. 支架上的首次平衡——当前禁止进入

前置退出条件：新硬件质量/惯量/摩擦/反电动势与轮端力矩模型已标定；用已有辨识/LQR设计能力生成独立硬件参数并验证，不能使用原K直接放行。本轮6例派生预算模型全部跌倒，原基线保持。

需要系绳、前后防撞支撑与跌落空间，两人配合，一人始终掌握急停。软件STOP仍可能输出转矩维持平衡；急停失能会倾倒，两者不可混同。先验收本地500Hz的DWT各阶段与最坏负载、UART错误/失联、物理按钮边沿、无意外恢复。**目前没有证据满足前置条件，实际平衡步骤不可执行。**

## 9. 正常启动与退出

目前硬件入口只允许运行第6步的无动力诊断；并非正式Agent/Nav2硬件运动模式。相机和LiDAR官方驱动启动退出统一管理，raw_scan不冒充满足采集合同的/scan，禁用重复TF，无硬件map→odom。全硬件状态/时间/外参/producer→串口主链闭合后才能放开正式任务。

当前退出用Ctrl+C或`--exit-after`；进程失败应使整个诊断退出，核对子进程已停止及驱动SLP保持低。物理故障优先按急停，再断总电源，记录原因。不要期待Pi退出代替MCU失联保护。

自动启动是显式选择：仓库提供systemd模板，用户先配置绝对路径和账户、执行同样预检后才安装/enable；本轮未安装或enable任何系统服务，开机不能arm。

## 10. 故障与回退

| 现象 | 检查 | 失败处理 |
|---|---|---|
| USB设备缺失/不稳定 | 精确serial、USB3线、供电、hub和D435数据profile | 输出unavailable，保存dmesg，断电重接后新epoch重启 |
| MCU无状态 | USART2 PA2/3、ST-LINK VCP焊桥、921600/8N1、CRC/session | 不降波特率掩盖带宽不足，不代发heartbeat |
| IMU初始化失败 | WHO_AM_I0x6C、SPI mode/CS、3.3V、INT1轴与DRDY | 禁用输出，保存fault和波形 |
| 编码器跳变/方向错误 | 5V→3.3V整形、A/B、CPR已含x4、TIM2/3及符号 | 改接线/硬件标定，不改gain符号 |
| 供电欠压/驱动故障 | 电池、保险、VREF、CS有效窗、线压降、泄放 | 锁存失能；重新检查，不远程恢复 |
| 时间/TF不可用 | clock interval、source epoch、采集延迟、真实外参、唯一authority | 不使用arrival/latest/identity替代 |
| 软件STOP后仍有电流 | 正常平衡所需输出与实际安全状态 | 如有直接危险使用物理急停，并预防倾倒 |
| 断链/重启后不能恢复 | reference epoch、fresh heartbeat、显式任务与本地arm边沿 | 保持未arm，重新完成自检；不重放旧意图 |

回退始终保留默认未使能固件和配置SHA。任何实体通过结果必须新增原始证据，再更新同一final_report/learning_log与资格判定；禁止用本手册的“通过条件”代替实际通过记录。
