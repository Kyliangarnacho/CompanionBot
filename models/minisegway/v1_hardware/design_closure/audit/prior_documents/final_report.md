# CompanionBot V1 Hardware-Ready Platform — RC0 / HOLD

本工程已完成一批真实板级实现、设备诊断和验证准备，**尚未达到用户要求的“采购装配后无需再研究接口即可调试”的V1 Release Candidate**。`DESIGN_READY=false`、`SOFTWARE_READY=false`、`HARDWARE_VERIFIED=false`；整机采购、加工和运动放行均HOLD。不能仅把没有实体作为前两项false的理由：本报告明确列出仍未完成的设计与软件。未采购、未真实烧录、未操作GUI、未commit/push。

本报告与[learning_log](learning_log.md)是唯一工程文字正本，仓库本工程目录为源；桌面副本以`results/report_delivery.json`的SHA核验为准。完整原始成功/失败、构建和仿真记录保存在本工程`results/`。

## 交付与真实完成范围

| 交付 | 已落盘实现 | 限制与未完成 |
|---|---|---|
| 采购/机械 | [唯一BOM](BOM.csv)、[硬件设计](hardware_design.md)、[canonical参数](hardware_parameters.json)、带尺寸布局图、电气网表、预算脚本 | 布局图不是最终加工图；轴/轮承载、低端硬限流、线束及5V保护未放行 |
| G474 | 官方ST LSM6DSOX寄存器驱动+SPI HAL、833Hz DRDY、TIM2/3正交编码器、TIM1 PWM、ADC电气诊断、故障关闭、原TIM6/安全核 | 真实SPI/ADC/中断/WCET/电流保护均未测；无精确actualNm；默认禁止输出 |
| UART/空间 | 原v2/640B Reference不变，新增只读clock probe、coherent传感快照；C++保守时钟区间、原始IMU/空间映射 | 没有实测source误差界则unavailable；诊断不等于硬件运动闭环 |
| Pi | 唯一正式脚本显式simulation/hardware profile、精确serial/udev、官方驱动生命周期、D435 typed metadata与资格检查、失联退出、ARM部署与systemd模板 | 硬件分支仅未使能诊断，不创建Fake或第二authority；完整硬件Agent/Nav2 backend和producer→UART未完成 |
| 首次启动 | [commissioning](commissioning.md)、只读标定、用户烧录/身份核验、阶段通过/失败条件 | 电机空载测试模式及初次平衡仍禁止进入；不能把缺实现写成用户可执行命令 |
| 验证 | 原native五套、主机/固件/PTY/ROS及6例独立预算模型 | 软件夹具不作为实体证据；正式Agent/Nav2本轮FAIL，原K派生模型6例均跌倒 |

稳定接口合同见仓库`docs/HARDWARE_V1.md`、[wire_extension](wire_extension.md)，固定平台/控制器/权限保持。当前Social Navigation、FOLLOW与旧Legacy深度资格不因硬件适配改变。

## 审查、上游复用与选型

先审本地AGENTS/CURRENT_STATE、运行/跨语言/空间/RGB-D/零售导航合同、固件/HAL、C++ MCU Bridge、MotionAuthority/NavigationRuntime、C99 estimator/safety/LQR/yaw/allocator、MJCF/URDF、Native/RGB-D/最近Social报告。工作区开工已有大量修改，保留其内容；未把历史已通过或历史失败重写为本工程结果。

[upstream_decisions](upstream_decisions.md)逐项记录实际源码中的Borrow/Adapt/Reject。复用ST HAL/CMSIS及锁定LSM6DSOX寄存器驱动；复用官方RealSense和SLAMTEC设备驱动。读取Linorobot的moveBase/fullStop/publishData，拒绝其50Hz普通差速PID/micro-ROS栈；审ODrive的电流与失能实现作为电气语义参考，未换BLDC/FOC；审ros2_control ResourceManager，未引入第二controller_manager。第三方源码、原厂与派生CAD不进入仓库，锁版本缓存位于忽略的`.venv`。

唯一候选：Pi5 4GB、NUCLEO-G474RE、D435、A1M8原厂USB开发套件；2×Pololu4753 50:1/12V/encoder、2×G22992、90mm轮1435/6mm M3 hub1999/支架1995；LSM6DSOX Adafruit4438；Bioenno BLF1206A成品LFP和MeanWell SD50A5。价格保留2026-10-28观察或预算日期，不冒称未来库存/成交价。只能在BOM标明的少量同尺寸替代件之间采购，速比/轴/螺纹不得随意替换。

## 机械、动力和供电结论

预算空载4.5607kg，与旧MJCF1.02757kg显著不同；r45mm/track220mm，旧42/177mm。完整逐件质心、近似惯量、安装高度和修正记录见canonical参数与预算。早期IMU/Pi轻微干涉、雷达杆穿载物区和外壳已明确修正；六例原动态参数/原模型保留，没有因修正重跑取绿。AABB审查没有认证完整CAD、紧固件、线束弯曲半径或光学遮挡。

电机stall外推不等于连续额定，CPR64已含x4、输出3200。预算分别记录候选1.375A软件电流目标（模型上限约0.4566Nm/轮、最小筛选余量1.1366）与未资格3A硬件chop假设；修正了此前混用两种余量的错误。预算检查给定速度/加速/倾角/载荷下的电压/转矩/电流筛选，不能当任意抗扰证明。冻结0.63Nm/轮和原K保持；6例2s、0/2/5°×0/1kg，1ms physics/2ms control、C99估计只读物理生成IMU和encoder、理想轮端转矩，全部finite但全部跌倒。最终trace、模型、完整输入和图见`results/dynamics_corrected_axes/`。跌倒后轨迹已超预算模型适用范围，不用于实体距离/安全推断。首次六例漏交换ROS惯量与模型轮轴惯量Ixx/Iyy，且使用旧布局，保留为建模偏差记录，不能当精确硬件结论；修正轴映射后按同一固定条件仅复验一次六例，仍全部跌倒。原全BOM JSON在首次实验前未复制，summary保留其SHA，精确保存MJCF与控制输入字段另存`parameters_used.json`；后续脚本已改为同时保存完整输入副本。

执行链为Nm→Kt/I0电流估计→R/Ke目标电压→实测bus归一化PWM，不是精确转矩闭环。CS只在有效drive窗口提供瞬时幅值，其他情况NaN；actualNm始终unknown。G2默认约30A限流不适合电机，10k VREF只是约3A起点，没有公开保证容差，不能放行。电池双stall加逻辑预算超过持续12A；经验证的双3A chop才有预算余量，保护/温升仍须实测。

Pi供电设计用成品DC/DC，仍缺完整GPIO5V过压/反灌保护与线束审签，不能直接接Pi。motorbus与低压支路独立保险、共地回流，急停硬联锁/掉电SLP、母线泄放及PCM拒收能量必须闭合。软件STOP可能继续平衡，物理断能会倾倒；支架和跌落保护不是可选项。

## 固件与Pi接口实现

板级引脚和烧录说明由[pinout](pinout.md)、[firmware](firmware.md)维护。USART2保留ST-LINK VCP，编码器TIM2/3、PWM TIM1、SPI2/INT1、ADC与TIM6明确分配；SWD不复用。默认header从canonical JSON生成，带来源SHA，sensor/controller两个qualification均false。DRDY读前后seq变化拒绝不稳定关联，量程/WHO_AM_I/status/饱和/断流拒绝；encoder回绕与异常独立检查。Error_Handler在关中断前直接关闭PWM/SLP。原安全与physical arm仍本地执行，没有Agent arm字段。

新增wire6/129/130不改变Reference/heartbeat/safety/resume。四时刻探针不代发heartbeat，保留设备source、available、estimate horizon、arrival及epoch。HSI使用保守漂移包络，另外要求真实IMU相位/IRQ/LPF误差；总source映射超2ms则空间unavailable。无定位不发map→odom，无挂载/时钟资格不补identity TF。SLAMTEC原始header隔离为raw_scan，RealSense原metadata保留；typed adapter的clock/sync/counter/epoch资格见pi_deployment，未标定默认invalid。

[pi_deployment](pi_deployment.md)列实际命令、驱动锁、设备识别/失联/lifecycle和标定流程。所有Python保持同一项目3.12 venv。ARM脚本拒绝x86冒充；未执行Pi5原生构建/USB/热/模型部署，不能称这些已通过。systemd只提供opt-in模板，没有安装/enable/自动arm。

## 重要类与函数的输入、处理、输出

| 实现 | 输入→处理→输出 |
|---|---|
| `cb_board_poll/read_sensor` | DRDY、官方寄存器、TIM计数、ADC/故障→一致性/单位/回绕/age→原cb_sensor与独立电气诊断；未知/异常拒绝 |
| `cb_voltage_model/write_torques` | 请求Nm、wheel速度、bus、待标定R/Ke/Kt/I0→电流/电压模型clip、方向/PWM→电气命令接受与duty；不生成actualNm |
| `app control_tick/publish_auxiliary` | TIM6 release、sensor、原reference/safety→共享C99估计/控制/allocator与物理gate→STATUS/129、失能/故障；deadline不放宽 |
| `configure_hardware.generate` | canonical/显式测量与证据→单位/符号/数值/资格检查→独立header与来源SHA；不烧录/arm |
| `DeviceClock.observe/map` | host t1/t4、MCU t2/t3→保守offset interval与漂移扩张→有界映射或unavailable |
| `mcu_bridge publish_sensor` | CRC合格129、clock/source资格→schema/单调/新鲜/误差检查→raw DTO及有资格的BalanceState/IMU；不授权运动 |
| `hardware_profile/preflight` | 本机profile/sysfs/package版本→精确serial/路径/USB/平台/标定验证→错误列表或未使能诊断启动 |
| `calibrate` | 原始129采集/文件→静止/epoch/水位与单位检查→偏置/噪声proposal；不自动接受标定 |
| `budget.calculate / verify_dynamics` | 明确BOM质量几何/电机预算→有限筛选/6例固定K物理实验→全部成功失败证据；不覆盖baseline或认证实体 |

## 验证与偏差

最终检查汇总由`results/verification_summary.json`记录，以下不把fixture数量相加当独立coverage。

- 673项初轮Python测试通过；最终首轮699通过/1项架构测试失败，发现behavior反向依赖bringup；修复为唯一根脚本向原app注入硬件composition，保持包依赖无环，未放宽测试。初次沙箱尝试在DDS接口EPERM后中断，负结果保留。最终依赖/预算修正后**701项pytest通过，9包构建通过，colcon802项/0 errors/0 failures/0 skipped**。随后仅修正常SIGINT处理，并做针对DDS生命周期复验，不重复全部仿真。
- 原native baseline/radial/safety/dynamic/stream五套通过，199300 checked ticks；保留既有严格SAFETY时间parity历史FAIL，不调整tolerance。
- 原82s SLAM通过：41000 control tick、820scan、161×161地图；独立地图评价通过。pending-resume取消通过。
- 原正式Agent/Nav2本轮**FAIL**：25s内未ready，scan224、odom1034、pose0，无运动grant，authority_epoch0；定位发布/发现时序为待查假设，未认证唯一根因。没有重跑取绿、放宽25s或注入pose。
- D435 adapter实际官方Metadata包/生产adapter/真实DDS软件夹具首轮5项、53份metadata通过；正常退出修正后的定向复验7项、55份metadata通过，未标定/错counter/reset拒绝；前两轮Jazzy MessageInfo API错误保留。
- 原UART PTY19项通过，扩展PTY8项通过，真实C++/DDS但MCU是标明的软件夹具；actual hardware ready=false、TX无伪heartbeat。此前socket拒绝和首次编译API/警告失败均保留。
- ARM构建实测ROM57408B、RAM19784B（含8192B栈），33项firmware/board/C99 CTest和9项配置pytest通过。板级HAL故障/回绕/clock/unknown torque及ROS完整检查见最终汇总；DWT虚拟cycles不代表板上WCET。无真实烧录/上电/电机/温升/急停证据。

相对目标的实质偏差：没有正式可采购/加工图纸与全部保护设计；没有完整真实任务串口运动主链；没有独立安全电机台架模式；没有Pi5原生验收。当前硬件入口只提供可靠未使能诊断，不能宣称完成整机硬件release。

## 修改文件与成果保护

本工程修改固件BSP/app/CMake/ioc/项目生成、wire常量与解析、C++bridge、正式app profile分支、bringup及接口注释；新增hardware配置/部署/标定/预算/验证工具、板级host测试、设备时钟、IMU锁文件和工程文档。文档仅补当前能力/限制索引，不搬移或删除历史工程。

逐路径清单和source protection见`results/audit/`；快照覆盖1567文件，其中1002份stage3–6文件SHA保持，AGENTS保持，无快照文件缺失。开工已有修改单独保存，不把它们计为本工程新增。冻结config/model/control参数不改；没有commit/push。只有本工程有明确Owner的测试缓存/临时副本可以清理，支撑成功与失败的原始输出保留。

## 后续退出条件

1. 取得轴/轮载荷依据或完成具体受支撑轴设计；放行最终孔图/线束/保护与刹车能量协调，不再无限换器件。
2. 验证低端硬限流及持续电流策略，完成5V/USB/急停/掉电联锁设计闭合。
3. 完成原唯一authority/producer到真实UART、真实source/geometry/TF及本地受限电机测试闭环；原Nav2定位回归失败有限查因。
4. 用户取得实物后依commissioning逐阶段量测；明确识别实际plant，使用已有辨识/LQR设计能力生成独立硬件参数并验收，不能直接使能旧K。
5. 只有真实器件/烧录/采集/电机/时序/安全证据齐备才可将HARDWARE_VERIFIED改true。当前任何软件通过均不能自动修改这三个放行结论。
