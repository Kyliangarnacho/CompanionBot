# V1 RC qualification gates

## 当前 Build & Run Integration

制造/保护仍HOLD，具体未闭合项以[qualification](qualification.json)、[机械接口](build_run/mechanical/remaining_interfaces.json)和[电气保护](build_run/electrical/release_status.json)为准。独立轴承结构已尺寸化，G474 DRV8874与受限维护、Pi同一权限/producer到UART已实现并作固定软件联调；不能再把这些写成未实现。实物资格仍false。

本轮只做A构建/主要回归、B固定PTY/C99软件贯通及有根因的定向修正、C缺设备正式入口DISARMED。未新增动力学研究或重新综合K。实际结果见[final_report](final_report.md)与build_run/；以下2026-10/11-01计划、失败与退出条件作为历史记录保留，不是新研究任务。


此清单列明采购/实体启动的必要退出条件，勾选必须引用真实证据。

| Gate | 本轮证据类型 | 不能替代的实物证据 |
|---|---|---|
| 型号/孔位/轴连接/支架/紧固 | 官方手册、带尺寸图、干涉预算 | 来料量检、轴承负载与整机装配 |
| 转矩/电流/反灌/热 | 保守预算、公开额定、有限派生模型 | 扭矩常数/摩擦/反电动势标定、堵转限流与温升 |
| 5.1V电源 | 电源规格和线束设计 | 假负载阶跃、纹波、电池欠压、USB峰值实测 |
| 板级IMU/encoder/driver | HAL源码、host夹具、ARM构建 | SPI波形、DRDY时序、轴向、方向、真实ADC |
| 本地安全 | C99/board_io负向夹具、默认未arm | 急停硬件断能、IWDG、物理arm、失联、倾倒保护 |
| 源时间/空间 | 版本化协议、ROS映射边界测试 | MCU时序与USB/驱动采集区间测量、误差界、外参 |
| Pi部署 | 锁定源版本、脚本、host构建 | Pi5 ARM64原生build、USB带宽/断流、持续温升 |
| 初次平衡 | 原K派生模型比较，不调gain | 系绳支架上的辨识、新硬件参数验收和实体响应 |

未通过的设计项是采购阻断，不能用“待首次标定”掩盖器件不兼容。
软件夹具、模拟sensor_valid和模型actual torque都不能作为物理arm依据。

## 2026-11-01 本轮退出判定

**全机HOLD，无采购/加工许可。** 直接挂轮超过Pololu实用径向负载上界是唯一首要阻断；有限独立轴承结构尚未放行。硬件K名义中心载荷有条件通过，但完整参数矩阵失败；G2低流保护拒绝；新驱动、5V/USB、制动SOA、完整机械/线束仍未闭合。各项证据及7项用户问题的明确回答见[final_report](final_report.md)与[qualification](qualification.json)。

STEP/DXF、原理图、逐腔表、10项配置/预算测试及C99重放通过都不能自动勾选上述设计门槛。HARDWARE_VERIFIED固定false，原默认输出禁用。
