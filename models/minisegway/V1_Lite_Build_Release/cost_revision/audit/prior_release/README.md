# V1_Lite_Build_Release

**采购未放行：PURCHASE_READY=false，HARDWARE_VERIFIED=false。** 本包未达到“≤2000元齐套购买后直接装配、烧录并调试平衡”的最终目标。不要据此支付整车物料或加工。没有将未知价格按零计算，也没有把旧固件改名为国产电机固件。

| 资料 | 内容及实际状态 |
|---|---|
| [BOM_Lite.csv](BOM_Lite.csv) / [采购指南](Purchase_Guide.md) | 国内具体链接、SKU、实价/库存/待报价分列；缺兼容驱动及完整总价，不是完整购买清单 |
| [BOM_Full_Upgrade.csv](BOM_Full_Upgrade.csv) | D435/LiDAR等未来升级，不属于Lite预算/功能 |
| [机械](mechanical/assembly.md) / [装配图](mechanical/assembly_layout.svg) | 8件自有STEP/DXF、孔表、独立承重轴候选；采购件尺寸/安装/加工报价未放行 |
| [接线图](electrical/electrical_wiring.svg) / [引脚](electrical/pin_schedule.csv) / [电源说明](electrical/Wiring_and_Power.md) | 精确列已实现模块与明确HOLD接口；不是可直接带电最终图 |
| [软件](software/README.md) / [Lite配置](software/pi_profile.json) | 真实MCU未使能诊断、有限命令接口；FIT0186执行器匹配false，无匹配运动固件 |
| [12步装配与启动](Build_and_First_Boot.md) | 实际命令、正常/失败现象；尚不能执行的步骤就地标明设计阻塞 |
| [最终报告](final_report.md) / [学习日志](learning_log.md) / [机器判定](qualification.json) | 本轮实际完成、验证、偏差和未解决项 |

已观察价格子集1741.83元尚不含驱动、电池/充电、机械、散热/存储、安全、调试辅材和运费，整套总价未知。99元DRI0041不具备本项目要求的兼容依据，已拒绝，不计入可行方案。旧Pololu4035国内来源未闭合。没有证据证明全部国内渠道都无法≤2000元，但本轮未能提供用户要求的可靠齐套方案。

冻结仿真、旧硬件K和既有成功/失败证据保留。新软件检查只证明已实现边界；没有设备、真实烧录、供电、温升或平衡证据。原始结果在本目录`results/`，不把这些记录写成硬件成功。
