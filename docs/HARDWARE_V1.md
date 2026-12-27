# V1 hardware candidate contract

V1-Lite使用独立[最终采购判定](../models/minisegway/V1_Lite_Build_Release/qualification.json)：推荐A，价格/规格须付款前确认，实体未验。显式`v1_lite`只要求真实MCU设备，不启动D435/A1，不提供导航或FOLLOW资格；未设置变体仍为Full。实际Lite为MPU6050/DRV8833/2S/JGA25-371，独立header与一次LiteK，不复用旧4035参数。

Lite有限body运动消费原真实控制horizon反馈；仍需sensor/geometry/actuator实测证据及本地arm，但不强制空间发布。MPU6050的DRDY/滤波延迟与曝光语义分离，不能把不确定性改小通过Full2ms空间合同，空间pub默认关闭。A复用authority/producer/UART；B用独立编译的真实按键源，原640B块/同Safety，UART不得抢运动，不是Pi失联fallback。软件STOP/进程退出不证明物理DISARM，退出保留末次实际状态及未确认标志。

状态与放行只以[V1 qualification](../models/minisegway/v1_hardware/qualification.json)及同工程[final_report](../models/minisegway/v1_hardware/final_report.md)为准。当前候选处于HOLD；没有实体通过，不能将本接口文档当采购或运动批准。

本轮制造/运行集成资料在[build_run](../models/minisegway/v1_hardware/build_run/)，旧[design_closure](../models/minisegway/v1_hardware/design_closure/)及所有动力学成功/失败保持原样。独立承重轮轴替代直接挂轮；制造配置的轮距/板件变化必须显式记录，不能改写旧实验条件。沿用已保存硬件K/I0修正，不重新综合或调参。

## Canonical sources and ownership

- `models/minisegway/v1_hardware/hardware_parameters.json`：本轮器件、质量和几何预算；`BOM.csv`唯一采购表，价格是观察或预算，不是下单。
- `firmware/generated/frozen_config.*`：原控制比较基线，保持不变。`tools/embedded/configure_hardware.py`从硬件JSON生成独立`hardware_calibration.h`；来源SHA必须一致，默认sensor/controller qualification均false。
- MCU：原500Hz C99 estimator/LQR/yaw/allocator/safety，HAL负责本地采集、TIM6、encoder、PWM/ADC/驱动错误与输出禁止。Pi和Agent没有physical arm权限。
- `hardware/pi5/profile.json`：本机真实serial、已验时序/外参证据与motion配置；不复制硬件控制参数。唯一正式脚本`demo_stage8_interaction.py`通过profile选择硬件组合；缺设备/标定不回退simulation。默认motion_enabled=false。

## 唯一运行数据流

```mermaid
flowchart TD
  U[用户 / 原Agent] --> S[原Supervisor / 原Nav2 backend]
  S --> N[Nav2 / FOLLOW任务]
  N --> A[唯一C++ MotionAuthority]
  A --> P[C++ HardwareMotionRuntime / TwoPathProducer / Ruckig]
  P --> B[C++ MCU Bridge]
  B <-->|UART 921600 / COBS CRC32| R[STM32 Reference Receiver]
  R --> C[原C99 Safety / estimator / LQR / Yaw / allocator]
  C --> H[HAL board_io / physical arm gate]
  H --> D[DRV8874 PH EN / nSLEEP]
  I[LSM6DSOX / TIM encoder / ADC / nFAULT] --> H
  H --> T[STATUS128 / SENSOR129 / CLOCK130]
  T --> B
  B --> O[原SpatialState / 唯一odom和物理TF]
  O --> N
  Q[D435 / LiDAR 官方驱动与时间适配] --> N
  B --> A
```

| 唯一Owner | 输入 → 输出 | 频率/时效 |
|---|---|---|
| Python Agent/Supervisor | 用户意图 → 原任务/取消，不能arm或PWM | 事件驱动，原任务期限 |
| Nav2与原NavigationIngress | 传感/定位/任务 → Twist与权限健康 | 原Nav2参数；源和接收双age |
| C++ MotionAuthority | lease/STOP/反馈 → 唯一授权intent | 原权限合同，无自动恢复 |
| C++ TwoPathProducer硬件组合 | 授权intent/真实MCU状态 → 640B Reference、yaw、heartbeat、安全命令 | 25×2ms块，每50ms；worker不在ROS executor跑500Hz |
| C++ MCU Bridge | typed命令/真实UART → 有界串口与原始状态/空间DTO | 串口worker；session、时钟和双deadline再验 |
| STM32 app / C99 | reference/真实IMU/encoder → Nm请求、allocator、状态 | TIM6 500Hz；本地失联/超时/物理arm |
| HAL board_io | Nm/传感器/硬件故障 → SPI/TIM/ADC、PH/EN/SLP | IMU833Hz、控制500Hz、PWM20kHz |
| 原SpatialState | 合格BalanceState → odom与物理TF | 消息驱动，原120ms source合同 |
| SLAM Toolbox / AMCL | 合格scan/odom/地图 → map→odom | 保留原配置；缺定位不发布假TF |

表中为代码调度合同，非Pi/MCU实测WCET或传感器实时资格。PTY仅在测试边界生成必要传感输入，不能填入正式profile。

## Wire and source time

保留UART921600、COBS/CRC32、outer v2、原144B STATUS和640B ReferenceBlock。扩展kind6/130只读时钟、129 coherent传感快照，及独立维护7/131与身份8/132；布局与消费者迁移见[wire extension](../models/minisegway/v1_hardware/wire_extension.md)。旧消费者拒绝未知kind后仍可解析原STATUS。探针不能更新heartbeat或替代任务producer；维护命令不是Agent导航权限。

MCU控制tick与扩展DWT us不同；XL DRDY、SPI available、estimate horizon及host arrival分别记录。四时刻interval不假定USB双向对称；按HSI保守漂移包络扩张，另计采样相位、IRQ/LPF误差和hostROS配对窗口。没有测得source误差界则空间unavailable，不把arrival写入采集Header。

`BalanceState`仅来自通过传感器/时间/单调性门禁的129，原`spatial_state`仍拥有odom和动态物理姿态。未知相机挂载/采样metadata、LiDAR采集区间或定位不补identity TF。官方SLAMTEC原header保留在raw_scan，当前不得直接当已合格导航scan；相机原metadata保留原厂单位与clock domain。

## Actuation semantics

Nm请求→待标定Kt估计电流→既有I0=0修正的R/Ke电压前馈→实测bus归一化PWM→DRV8874 PH/EN。该链不是精确转矩控制；IPROPI仅在有效drive窗口记录瞬时幅值或NaN，actual Nm保持unknown，芯片无温度遥测时温度unavailable。软件model clip、allocator clip、PWM和电气错误分别保留。

物理arm必须经本地边沿与既有安全条件，且sensor calibration、controller qualification、电源/driver/急停健康均满足。默认二进制保持禁止实际输出。软件STOP仍可能需要平衡转矩；急停联锁和驱动断能独立，失能后可倾倒。状态字段和软件夹具不能代替实体gate。

## Current limits

实际验证和未闭合采购项只见当前报告，不能由图推定通过。首次部署、用户烧录和分阶段退出条件见[commissioning](../models/minisegway/v1_hardware/commissioning.md)。真实source/外参、限流/电源保护与实体运动必须分别验收；软件通过不修改HARDWARE_VERIFIED。无GUI/自动烧录/采购/commit/push。
