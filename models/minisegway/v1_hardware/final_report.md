# CompanionBot V1 — Build & Run Integration（HOLD）

本轮已修改生产代码并交付承重轮轴CAD、DRV8874接线、G474固件、Pi硬件运行组合及调试程序。**整机采购/加工/带电放行仍HOLD：硬件Release Pack尚不完整，DESIGN_READY=false、SOFTWARE_READY=false、HARDWARE_VERIFIED=false。** 软件贯通与可构建产物不能替代尚未闭合的安装和保护设计。

## 可以直接使用的文件

| 交付 | 实际文件与用途 | 边界 |
|---|---|---|
| Hardware Pack | [唯一BOM](BOM.csv)，[机械装配/工艺](build_run/mechanical/assembly.md)，`design.json`、9件STEP/DXF、`hole_table.csv`、`assembly_envelopes.step` | 54实体主要部件包络装配；采购件非精细CAD，紧固头/线束及若干安装接口未完整建模，不能称完整制造放行 |
| 电气 | [驱动配置](build_run/electrical/driver_configuration.md)、`power_safety.sch/.net`及配套symbol库、`mcu_driver_wiring.csv`、逐腔/端子/电源接线CSV，[pinout](pinout.md) | 选定改装Pololu4035 DRV8874；75元件/71网往返核验，不是ERC或带电验证；电源保护仍HOLD |
| Firmware Release | [独立固件包](build_run/firmware/release/)，ELF/BIN/HEX/map、header、SHA manifest、许可证；[构建与烧录](firmware.md) | 默认sensor/controller/bench三资格均false；可核SHA和显示烧录命令，未真实烧录 |
| Pi Runtime | `hardware/pi5/profile.json`、原正式入口hardware分支、C++`HardwareMotionRuntime`、原bridge/SpatialState、设备/时间适配；[部署命令](pi_deployment.md) | 原Agent/Nav2组合；默认DISARMED；Pi原生依赖/USB/温升与实物时钟/外参未验 |
| Commissioning Kit | [首次上电与调试](commissioning.md)，`commission.py`、`calibrate.py`、`motor_bench.py`、`firmware_identity.py`、`flash_firmware.sh` | 只读自检/编码器/零偏、独立受限脉冲、低风险平衡步骤均有程序；实际放行前置条件不能跳过 |

制造修订明确将轮距220→312.6mm、底板280×290×3mm，标准6mm×50mm轴、双轴承座、夹座、止动环与MOM-15-6-6解耦电机轴轮载。实读官方wheel/hub CAD发现凸字干涉，加六片/轮1mm垫片后交集为零；孔位/公差/装配顺序与螺钉在机械包。旧临时轮距记录保留并标明provisional，不冒充实物失败。最终交付复核修正IMU到z30mm、MCU到x55mm、相机平台顶162.5mm、夹座到齿箱段y57/68及270mm杆；固定六对净空交集全0，原碰撞记录保留在build_run/audit/installation_clearance_before。固件与Pi模板同步刷新来源身份，控制系数不变。逐件安装与质量依据在`component_mounts_and_mass.json`，**实测质量全部未知**，制造变化不追溯改变旧实验条件或稳定性结论。

## 接通的代码链与语义

原Supervisor/Nav2任务→原NavigationIngress服务→**同一个MotionAuthority对象**→原TwoPathProducer/Ruckig→原C++ MCU Bridge→UART→真实C99 receiver/Safety/LQR/Yaw/allocator→HAL PH/EN/SLP。低频reference生产在独立C++ worker，MCU仍TIM6 500Hz，ROS executor不运行控制环。hardware不回退simulation，simulation不打开实体电机。

STATUS128/SENSOR129经原bridge消费，新增ROS DTO的probe映射有效位/horizon/误差界；由映射区间调度MCU tick，arrival只判freshness。合格反馈→原BalanceState/SpatialState/odom/物理TF；未知时钟、外参或定位明确unavailable。640B Reference、wire v2、128/129尺寸不变；维护7/131、身份8/132是显式扩展，ROSIDL消费者须随workspace重建，详见[协议](wire_extension.md)。

DRV8874使用实际PH/EN、nSLEEP、nFAULT、IPROPI与外部VREF配置。Nm保持原请求语义，经Kt/R/Ke及既有I0=0修正得到电压/PWM模型；电流仅有效驱动窗幅值，实际Nm未知、无芯片温度遥测。固件只引用已保存硬件K，不综合、不调参，原C99算法/控制周期保持。PC9维护启动与正常控制互斥，脉冲须独立资格、本地新按并保持physical arm、单轮≤10%duty/≤1s，松开/超时/故障退出；正常Agent不进入维护。

默认未使能、静止平衡和Nav2任务使用同一profile的显式配置。真实FOLLOW视觉资格仍未取得，继续拒绝；本轮没有实体FOLLOW或社会导航验收。完整owner/频率图见[硬件合同](../../../docs/HARDWARE_V1.md)。

## 实测软件检查与保留失败

- 生产ROS包构建通过，ARM固件构建通过（ROM59728B，主RAM20576B，非WCET）；host HAL/app/C99检查通过，独立固件包SHA/许可证核对通过。见[固件验证](build_run/firmware/validation_summary.json)。
- 固定[PTY/C99联调](build_run/pi/e2e_fixture_corrected/summary.json)通过：合法ACQUIRE、真实C99速度/yaw、STOP/CANCEL、安全保持、新任务显式恢复、旧命令不恢复、过期/命令断流/传感断流拒绝、MCU重启要求进程重启。**夹具从原NavigationControl服务边界进入，不含Agent本体；传感/导航观测只在测试边界提供，非实体ready证据。**
- 首轮暴露双块receiver容量与领先量冲突；随后发现无效时钟映射候选覆盖新鲜合格快照；均定位责任后修正。另纠正夹具把既有约2.06s BRAKING误当1.4s内必须SAFE_HOLD、以及将拒绝单个stale cmd误当即时撤销lease的断言。所有失败和软件UDP沙箱拒绝保留；未改安全期限/容差。
- 默认正式入口缺设备检查返回2并列出缺失，状态DISARMED、无仿真fallback：[原始结果](build_run/pi/no_devices/hardware_preflight.json)。
- 必要生产单元回归、标定/方向检查、脚本语法、systemd渲染检查通过；[原SLAM82s/地图与取消结果](build_run/regression/summary.json)。正式Agent/Nav2初轮25s ready失败保留；实际late-reader对照证明volatile漏掉AMCL首次保留pose。原reader匹配官方transient-local/reliable后，[唯一修后正式复验](build_run/regression/formal_navigation_qos_corrected/summary.json)通过两次独立带路任务、原控制和目标误差验收；未注pose、重盖时间或放宽25s。完整[Pi验证](build_run/pi/validation_summary.json)保留所有失败。
- 原设计动力学与冻结控制来源SHA核对，只允许wire enum扩展；本轮没有重新综合K、扫描动力学参数或扩benchmark。CAD/电气SHA和连接一致性见[硬件文件核验](build_run/hardware_artifact_check.json)。

## 具体采购阻断与必须等实物

1. **电源**：SD-50A-5+原TPS259470L候选5V保护窗口被拒绝；USB/风扇1.8A预算超1.6A共享预算；满电BMS回收未知，3778泄放器约171W脉冲缺保证SOA。仍缺可放行的保护/外部供电方案，不能直接带电接Pi/电机。
2. **驱动**：4035需真实改板和独立VREF，静态trip计算不证明动态峰值/热保护。限流、IPROPI、失能和电源复位必须限流台架测波形。
3. **机械/线束**：承重结构已尺寸化，但轴承座/塑料轮载荷寿命、轴夹滑移、四柱强度、紧固头/线缆净空、LiDAR底孔/mast、D435允许螺纹深度、Nucleo边缘夹块、急停/继电器面板及部分端子配对面未闭合。精确列表见[机械缺口](build_run/mechanical/remaining_interfaces.json)与[电气缺口](build_run/electrical/release_status.json)。
4. **实物**：全部质量/CoM、方向/半径/IMU偏置与时延、ADC参考、当前/转矩模型、Pi部署、烧录读回、WCET、故障/急停/回灌/温升、支架平衡均未实测。旧硬件K名义可行结论不自动覆盖新装配。

这些是未完成项，不能统称“只等设备”；完整制造/保护文件尚未放行。保持整机HOLD并交付现有可编辑加工资料，停止本轮控制研究。未采购、真实烧录、GUI操作、commit或push。

## 修改文件与关键输入输出

本轮实际涉及：`firmware/app`及G474 HAL/board_io/board_math/生成header与板级项目；wire枚举；`configure_hardware`及manifest/flash/identity/motor_bench工具；control的hardware_motion/bridge与McuFrame；原behavior/Nav2 session、bringup hardware/profile/lidar；机械/电气/几何导出工具、部署脚本、BOM/pinout/参数及本工程文档。开工已有用户修改不归算为本轮新增。

| 关键实现 | 输入 → 处理 → 输出 |
|---|---|
| `HardwareMotionRuntime` | 同一authority、真实MCU DTO → session/时钟/健康/epoch验证、TwoPath调度 → reference/yaw/heartbeat/STOP |
| `mcu_bridge` | UART/typed命令 → CRC、session、deadline、probe区间 → wire/真实状态与合格空间DTO |
| `cb_board_*` / app | IMU/TIM/ADC/nFAULT/本地按钮、Nm → 2ms估计/原控制、voltage model、物理gate → 状态/PWM/失能，actualNm未知 |
| `maintenance_request/tick` | 独立boot+有界命令 → 单轮/时长/本地按钮与故障门禁 → 脉冲/停止/明确拒绝 |
| `build_run_mechanical/electrical` | canonical与官方接口 → 参数CAD/网连接和一致性检查 → STEP/DXF/孔表/原理图/线束表/HOLD |
| `export_runtime_geometry` | 制造参数 → 原geometry/nav schema与URDF包络 → 明确未接受的模板，无假传感器TF |
| `commission/calibrate/deployment` | 实际遥测/本机版本 → 方向/零偏/设备和配置核验 → 证据/proposal/服务副本，不自动接受或arm |

仓库为唯一演进源；沿用桌面`C:\Users\29603\Desktop\CompanionBot\stage report\V1_Hardware_Ready_Platform\`的独立副本，是否交付及SHA以`build_run/audit/report_delivery.json`为准。旧正本精确保存在`build_run/audit/prior_documents/`，原历史证据保留。
