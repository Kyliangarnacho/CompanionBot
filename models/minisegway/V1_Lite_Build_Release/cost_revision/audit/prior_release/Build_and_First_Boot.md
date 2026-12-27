# V1-Lite 装配与首次启动操作表

**当前 PURCHASE_READY=false、HARDWARE_VERIFIED=false。本表不是采购或带电放行单。** 本轮未取得≤2000元、接口完整匹配的整套方案。机械文件是候选加工资料；旧DRV8874固件不能驱动DRI0041。第2–5及8–12步存在明确设计阻塞，不能按本表买齐后直接尝试平衡。第6步可复现参考固件构建，第7步可部署Lite软件；缺设备必须DISARMED退出。

本表将可用命令与未完成条件写在实际操作位置，不把尚不存在的驱动/校准文件写成已经可用。所有命令在仓库根目录执行。每次使用新会话目录，保留失败记录。

```bash
export LITE_RELEASE=models/minisegway/V1_Lite_Build_Release
export LITE_SESSION="$LITE_RELEASE/results/first_boot_001"
mkdir -p "$LITE_SESSION"
export ROS_LOG_DIR="$PWD/$LITE_SESSION/ros_logs"
readlink -f .venv/bin/python
.venv/bin/python --version
.venv/bin/python -m pip --version
```

正常：项目`.venv/bin/python`、Python3.12、pip属于同一venv。Pi上必须另建本机venv，不能复制WSL或Windows的venv。首次系统写卡/SSH由用户操作；无需Agent控制桌面。

## 1. 开箱验货与型号核对

下单前先读[采购指南](Purchase_Guide.md)和[BOM](BOM_Lite.csv)的状态列；未核库存或未匹配部件不下单。当前没有已确认复用件。

```bash
cat "$LITE_RELEASE/qualification.json"
cat "$LITE_RELEASE/BOM_Lite.csv"
```

Pi必须是5代4GB，G474必须为NUCLEO-G474RE，不接受G431/F4替代。电机必须FIT0186对应的12V251rpm型号，两台同批；检查轴径、轴长、M3孔深、编码器AB相及线序。IMU须LSM6DSOX，不能把LSM6DS3/MPU6050接上沿用驱动。二手验货详见指南，未通过退换，不用软件绕过。

## 2. 承重轴、车轮与支架装配

查看[机械装配](mechanical/assembly.md)、孔表和候选CAD。8mm独立轴、每侧两个KP08支承、6→8联轴器传矩；电机输出轴不承受轮载。KP006不是6mm座，禁止按名字误买。轮距候选354mm，不得使用旧312.6mm或220mm配置。

```bash
cat "$LITE_RELEASE/mechanical/candidate_parameters.json"
```

当前停止点：90mm轮与8mm夹紧轮毂、成品轴及联轴器没有闭合国内SKU与完整尺寸。图中的候选孔位不等于供应商到货孔位，不下加工单。将来尺寸一致后按装配表先固定轴承座但留对中余量，穿轴并手转无卡滞，再依供应商力矩锁紧；锁紧后两侧轮轴须共轴且机身不夹紧轴承。异常：松开重对中，不靠电机强转磨合。

## 3. 安装电机、MCU、Pi、IMU和电池

按机械包坐标安装。电机螺钉进入齿箱≤3mm，按实际支架厚度选择螺钉/垫片。IMU刚性固定在候选轮轴附近，PCB轴向依电气文件；不可悬在杜邦线或厚软泡棉上。电池用两条绑带及止挡固定，Pi风扇留进出风与SD卡维修空间，MCU的SWD/USB和本地按钮保持可达。

```bash
cat "$LITE_RELEASE/mechanical/assembly.md"
```

正常：手转轮子不蹭底盘，接头可插拔，全部螺钉可拧紧。当前停止点：电池/驱动/急停的最终尺寸和安装接口尚未确认，不能把候选包络当已验证完整装配。实际总质量、重心、有效轮径需要记录；本轮质量预算不是称量值。

## 4. 接线

逐网查[电气包](electrical/README.md)及图/引脚表；先信号、后电源。电池正极先经近端主保险和总开关，再分别进入驱动/降压支路，负极公共星形回流。编码器5V信号经指定电平转换再进MCU；不直连3.3V输入。USB、MCU、IMU、驱动信号参考共地，电机大电流不得流经IMU地线。

```bash
cat "$LITE_RELEASE/electrical/README.md"
cat models/minisegway/v1_hardware/pinout.md
```

后一个文件只用于核对旧NUCLEO引脚来源，不能当DRI0041适配图。**当前禁止上驱动电：DRI0041不是PH/EN/nSLEEP/IPROPI/nFAULT模块；没有依据跳过厂家换向制动建议。** 未确认的CS/fault不能短接成“正常”；急停也不能只接MCU输入。

## 5. 断电和分支供电检查

主保险拔下、拔下Pi/电机，万用表查正负极、对地短路、各支路连续性、急停与总开关断开状态；用电气图逐端子打勾。保险只能按线径与实际支路保护协调选，不按电机峰值随意放大。

```bash
cat "$LITE_RELEASE/electrical/README.md"
```

当前停止点：独立过流保护、Pi5实际5V窗口、满电BMS拒收时的制动能量去路未闭合。不能用“锂电池一般能吸收回灌”作为保证。后续分支验证应先脱离Pi/电机测降压空载与启动负载、关断和回灌；未知异常时断电，保留测量，不反复上电碰运气。机器人最终必须用车载电池；台式电源只用于调试，不计独立运行通过。

## 6. G474参考固件构建与烧录

以下构建的是**旧Pololu/DRV8874默认未使能固件**，可核工具链及裸板DISARMED，不是匹配FIT0186/DRI0041的可运动固件。不得插上新驱动后按arm。

```bash
source scripts/env.sh
.venv/bin/python tools/embedded/bootstrap_toolchain.py --download
.venv/bin/python tools/embedded/fetch_upstream.py
.venv/bin/python tools/embedded/fetch_imu.py
bash scripts/build_firmware.sh "$LITE_SESSION/reference_firmware"
bash scripts/flash_firmware.sh --build-dir "$LITE_SESSION/reference_firmware"
```

正常：构建ELF/BIN/HEX及manifest，最后一条默认只核SHA并显示烧录命令。用户核对板名、USB/SWD及电机主电源已断开后，可在裸板自行执行：

```bash
bash scripts/flash_firmware.sh --build-dir "$LITE_SESSION/reference_firmware" --execute
```

正常：OpenOCD verify成功。失败：保持驱动断电，查ST-LINK固件/USB线、目标电压、SWD，不跳过verify。发布默认三资格均false。新采购器件驱动适配未完成，不能手改宏为true来“解锁”。

## 7. Pi5部署、串口识别和未使能启动

Pi5安装Ubuntu24.04 ARM64，项目拷贝源码不拷贝`.venv`。Pi先用独立稳定供电且电机支路断开。系统安装命令需要用户在Pi执行；本轮开发机通过不代表Pi原生通过。

```bash
bash scripts/hardware_pi_prepare.sh lite
bash scripts/hardware_pi_build.sh lite
source scripts/env.sh
.venv/bin/python tools/hardware/devices.py --profile "$LITE_RELEASE/software/pi_profile.json" --inventory
```

把实际ST-LINK VCP序列号填入`software/pi_profile.json`的`mcu_usb_serial`；UART仍921600/8N1。USB充电线没有数据时换数据线；不要填PTY、复制其他板序列号或硬编码易变ttyACM编号。

```bash
.venv/bin/python tools/hardware/devices.py --profile "$LITE_RELEASE/software/pi_profile.json" --udev-rules > "$LITE_SESSION/99-companionbot.rules"
sudo install -m 0644 "$LITE_SESSION/99-companionbot.rules" /etc/udev/rules.d/99-companionbot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
.venv/bin/python tools/embedded/firmware_identity.py --device /dev/companionbot/mcu --manifest "$LITE_SESSION/reference_firmware/release_manifest.json"
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE_RELEASE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --hardware-preflight-only --output-dir "$LITE_SESSION/preflight"
```

正常：有真实Pi/MCU时可未使能诊断，无D435/雷达不再作为Lite缺件；当前默认身份/资格/串号不足会明确返回非零、DISARMED。不能声称所有报错只是“还没设备”：Lite执行器匹配仍缺实现。禁止将`hardware_match.json`的false手改true冒充验收。

## 8. 读取和标定真实IMU/编码器

仅在传感器按实际引脚接好，固件身份与驱动确认后执行。保持`motion_enabled=false`，电机主电源断开：

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE_RELEASE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --exit-after 30 --output-dir "$LITE_SESSION/diagnostic"
# 另一个终端加载同一环境及LITE_SESSION后：
.venv/bin/python tools/hardware/commission.py --capture-seconds 10 --output "$LITE_SESSION/unarmed.json"
.venv/bin/python tools/hardware/calibrate.py --capture-seconds 10 --output "$LITE_SESSION/stationary.jsonl"
.venv/bin/python tools/hardware/calibrate.py --input "$LITE_SESSION/stationary.jsonl" --output "$LITE_SESSION/imu_proposal.json"
```

正常：IMU身份0x6c、静止重力约9.81m/s²，陀螺稳定，实际计数随手转变化；缺源时间资格时空间状态unavailable。六面重力与正转验证右手前/左/上；ROS正pitch为低头。偏置proposal为残差，板轴映射`[ROS_y,-ROS_x,ROS_z]`，不能直接复制ROS数组。

```bash
.venv/bin/python tools/hardware/commission.py --capture-seconds 12 --encoder-side left --signed-turns 1 --output "$LITE_SESSION/left_forward.json"
.venv/bin/python tools/hardware/commission.py --capture-seconds 12 --encoder-side right --signed-turns 1 --output "$LITE_SESSION/right_forward.json"
```

再用`--signed-turns -1`及不同输出名反转各一圈。**当前旧固件以3200/counts转角解码，FIT0186暂估约2803.2不匹配，圈数检查预计应失败；不是通过改误差容限解决。** 完整电机计数/极性配置未适配前不得接受结果。SPI错误、编码器不动或跳计数：断驱动电查线序/电平和计时，不伪造读数。

## 9. 支架上左右轮受限测试

只有匹配驱动固件和独立保护已完成、台架电气检查合格，才有资格进入；当前不具备。使用两轮离地≥30mm、机身约束、防倾倒软带的固定支架，一人守急停。关闭正式app，保证只有维护工具占有串口；PC9维护跳线须在启动前接好。

```bash
.venv/bin/python tools/embedded/motor_bench.py --device /dev/companionbot/mcu --side left --duty 0.05 --duration-ms 500 --fixture-secured --output "$LITE_SESSION/bench_left.json"
```

这是真实存在的**旧DRV8874维护工具**，不是DRI0041测试入口；默认固件应拒绝，不能将拒绝改成假成功。合格旧平台上必须新按并保持本地physical arm，松开/超时/故障立即终止；固件上限单轮10%duty/1s。右轮、反向均用新文件。工具completed只说明调度完成，不说明实际转矩。当前Lite驱动不满足5%短脉冲保证，不进行该步。

## 10. 方向和安全停止检查

在匹配硬件受限脉冲后，核对：正驱动使车轮向前，正轮计数向前；机身前倾应让控制轮朝倾倒方向纠正。检查实际急停硬件断能、MCU复位、IMU拔线、UART断流和旧命令不恢复。不能通过修改K符号掩盖接线反向。

```bash
cat "$LITE_RELEASE/software/hardware_match.json"
```

软件STOP会制动至零并可能继续平衡；物理急停切断驱动能量后会倾倒，要由支架接住。断UART本地安全可进入SAFE_HOLD维持平衡，不能把它等同physical DISARM。故障后保存日志，修复原因，按原新任务/本地arm边沿恢复；ROS不能代按按钮或继续旧任务。

## 11. 首次受保护静止平衡

当前阻塞：没有匹配采购SKU的驱动/电源保护，单次Lite名义检查也未通过原settling要求。不得直接在地上全功率尝试。未来满足同套硬件匹配与真实标定后仍使用本地arm、同一正式入口；拆除维护跳线重启，两人保护、短时零参考、轮前后留空。原硬件K保留，不把仿真名义结果当实物通过。

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE_RELEASE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --exit-after 10 --output-dir "$LITE_SESSION/balance"
```

正常目标：真实heartbeat/sensor fresh、接近upright，再由人新按physical arm；稳定零速、无持续饱和/供电跌落。**当前配置该命令只能诊断，不能站立。** 有振荡/方向错/接地/过热就STOP并支架保护，必要时急停；保存数据，不扩大输出求站住。

## 12. 低速前进、转弯和正常停止

新增命令源仅复用原MotionAuthority/TwoPathProducer/UART；无定位不造map→odom，Lite不启动导航/跟随。只有同一硬件配置真正放行才可用于实际调试；当前默认拒绝运动。

```bash
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE_RELEASE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --hardware-motion-file "$LITE_RELEASE/software/forward_2s.json" --exit-after 8 --output-dir "$LITE_SESSION/forward"
.venv/bin/python scripts/demo_stage8_interaction.py --platform-profile hardware --hardware-config "$LITE_RELEASE/software/pi_profile.json" --no-camera --headless --no-mic --no-tts --hardware-motion-file "$LITE_RELEASE/software/turn_left_2s.json" --exit-after 8 --output-dir "$LITE_SESSION/turn"
```

文件规定有限时长和速度，不自动循环；删除/修改文件、到期及退出撤权STOP。Ctrl+C为正常退出，先等本地速度归零与状态确认，再支撑车体、物理失能、关Pi，最后总断电：

```bash
sudo shutdown -h now
```

正常目标：前进/转弯后零速并保留实测日志。MCU重启/断流后不恢复旧命令。当前没有可交付的实体平衡/移动结果，不能把这些条件命令写成已实现整车最低功能。详见[最终报告](final_report.md)与[机器判定](qualification.json)。
