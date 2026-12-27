# V1 hardware candidate contract

状态与放行只以[V1 qualification](../models/minisegway/v1_hardware/qualification.json)及同工程[final_report](../models/minisegway/v1_hardware/final_report.md)为准。当前候选处于HOLD；没有实体通过，不能将本接口文档当采购或运动批准。

## Canonical sources and ownership

- `models/minisegway/v1_hardware/hardware_parameters.json`：本轮器件、质量和几何预算；`BOM.csv`唯一采购表，价格是观察或预算，不是下单。
- `firmware/generated/frozen_config.*`：原控制比较基线，保持不变。`tools/embedded/configure_hardware.py`从硬件JSON生成独立`hardware_calibration.h`；来源SHA必须一致，默认sensor/controller qualification均false。
- MCU：原500Hz C99 estimator/LQR/yaw/allocator/safety，HAL负责本地采集、TIM6、encoder、PWM/ADC/驱动错误与输出禁止。Pi和Agent没有physical arm权限。
- `hardware/pi5/profile.json`：本机真实serial、已验时序/外参证据及只读诊断配置；不复制硬件控制参数。唯一正式脚本`demo_stage8_interaction.py`的hardware分支当前明确为未使能诊断，不创建Fake执行或另一authority。

## Wire and source time

保留UART921600、COBS/CRC32、outer v2、原144B STATUS和640B ReferenceBlock。只增kind6只读nonce探针、129 coherent传感/估计快照、130四时刻ACK；布局和迁移见[wire extension](../models/minisegway/v1_hardware/wire_extension.md)。旧消费者拒绝未知kind后仍可解析原STATUS。探针不能更新heartbeat或替代任务producer。

MCU控制tick与扩展DWT us不同；XL DRDY、SPI available、estimate horizon及host arrival分别记录。四时刻interval不假定USB双向对称；按HSI保守漂移包络扩张，另计采样相位、IRQ/LPF误差和hostROS配对窗口。没有测得source误差界则空间unavailable，不把arrival写入采集Header。

`BalanceState`仅来自通过传感器/时间/单调性门禁的129，原`spatial_state`仍拥有odom和动态物理姿态。未知相机挂载/采样metadata、LiDAR采集区间或定位不补identity TF。官方SLAMTEC原header保留在raw_scan，当前不得直接当已合格导航scan；相机原metadata保留原厂单位与clock domain。

## Actuation semantics

Nm请求→待标定Kt/I0估计电流→R/Ke电压前馈→实测bus归一化PWM→G2电压输出。该链不是精确转矩控制；CS仅在drive窗口有效，记录瞬时幅值或NaN，actual Nm保持unknown。软件model clip、allocator clip、PWM和电气错误分别保留。

物理arm必须经本地边沿与既有安全条件，且sensor calibration、controller qualification、电源/driver/急停健康均满足。默认二进制保持禁止实际输出。软件STOP仍可能需要平衡转矩；急停联锁和驱动断能独立，失能后可倾倒。状态字段和软件夹具不能代替实体gate。

## Current limits

完整硬件NavigationRuntime→UART任务主链、真实source/TF资格和安全电机台架模式仍须按本工程报告的未完成项验收；诊断输入输出已实现不等于实体自主运行就绪。首次部署、用户烧录和分阶段退出条件见[commissioning](../models/minisegway/v1_hardware/commissioning.md)。无GUI/自动烧录/采购/commit/push。
