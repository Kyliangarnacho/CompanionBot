# 最终成本修订 Borrow / Adapt / Reject（2026-11-11）

当前定版以cost_revision为准，下面2026-11-06表保留为历史，不是当前采购表。

| 对象 | 实际阅读的合同/实现 | 决定 |
|---|---|---|
| 原C99/Pi链 | board_io/app、MotionAuthority/TwoPathProducer/MCU Bridge和已有安全证据 | Borrow同一核心与权限，不新增控制/串口框架 |
| G474引脚 | [ST DS12288表13](https://www.st.com/resource/en/datasheet/stm32g474vb.pdf)、HAL/MSP及实际ARM预处理 | Adapt PA11_CH4为AF11；PA8/9/10为AF6。Full保留，Lite独立IOC |
| MPU6050 | [InvenSense原作者寄存器手册](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf)与所选GY521接口、实际HAL I2C读写 | Adapt14字节big-endian/SI、DRDY与滤波delay；Reject DMP/串口姿态假替代 |
| DRV8833 | [TI手册](https://www.ti.com/lit/ds/symlink/drv8833.pdf)、[波特原理图](https://docs.baud-dance.com/assets/files/DRV8833%E6%A8%A1%E5%9D%97%E5%8E%9F%E7%90%86%E5%9B%BE-a3d00737bfc0170c6cb3ffe63b29d80f.pdf)、[真实PWM示例](https://docs.baud-dance.com/docs/stm32/example/PWM_DRV8833/) | Adapt四PWM/共SLEEP/单FAULT，R150限流；Reject假造电流镜与actualNm |
| JGA25 | [ASLONG参数与安装目录](https://www.aslongdcmotor.com/photo/aslongdcmotor/document/26548/25mm%20Micro%20Spur%20Gear%20Motor_PDF00.pdf)及具体家族国内挂牌 | Adapt低流201rpm变种、4mm轴轻载与编码计数，Reject同名2.6A/280rpm随意混买 |
| B本地源 | 原cb_mcu_dispatch/ReferenceBlock/Safety真实调用 | Adapt排他有限按钮源，不复制Safety、不代理网络heartbeat、不做断流fallback |

# Lite 复用与替代决策（2026-11-06）

本轮范围仅采购、装配和首次烧录可执行性。无新控制器、串口框架或安全状态机。`PURCHASE_READY=false`；未将候选资料混入原V1生产配置。

| 对象 | 借鉴的真实实现/合同 | Borrow / Adapt / Reject与理由 |
|---|---|---|
| 现有Pi→UART→G474 | `firmware/boards/nucleo_g474re/board_io.c`、C99核心、`hardware_motion.cpp`、`mcu_bridge.cpp`、现有build_run原始记录 | **Borrow**。500Hz控制和原权限/超时/禁能门保留；旧成功证据仅适用于既有配置。 |
| STM32CubeG4 | 仓库upstream lock、实际HAL/MSP/中断实现；[ST UM2505](https://www.st.com/resource/en/user_manual/um2505-getting-started-with-stm32g4-series-nucleo64-board-stmicroelectronics.pdf) | **Borrow** G474正式路线；板修订/跳帽按实物核对，不能将G431项目当G474。 |
| 低成本电机 | [FIT0186商品规格及安装图](https://www.dfrobot.com.cn/goods-701.html)、[线序图](https://www.dfrobot.com.cn/image/data/FIT0186/64CPR-encoder.jpg) | **Adapt条件候选**。12V43.8比与现有37mm/6mmD类别接近，但计数、连续转矩、效率、电气常数和支架不能从Pololu复制。2797/700/43.8等厂家不同口径须保留出处并以到货整圈正交计数确认。 |
| 第二电机比较项 | [亚博GM37-520实际PDF](https://www.yahboom.com/Public/download/AR%E5%B9%B3%E8%A1%A1%E8%BD%A6/4.%E4%B8%8B%E8%BD%BD%E4%B8%93%E5%8C%BA/GM37%20%E5%B8%A6%E6%B5%8B%E9%80%9F%E7%A0%81%E7%9B%98.pdf) | **Reject直接替换**。30比/13线不同；缺精确在售SKU与连续转矩。名称“37GB”不是兼容证据。 |
| 现有DRV8874/4035 | 现有board_io和改板限流资料；[厂家电路及接口](https://www.pololu.com/product/4035)、[国内分销交付地](https://www.pololu.com/product/4035/distributors) | **Borrow既有实现，采购HOLD**。接口已有，国内确切SKU/到手价未知；改板电流和温升未实测。不把裸芯片价格当成品模块。 |
| 成熟便宜DRI0041 | [99元国内成品](https://www.dfrobot.com.cn/goods-1332.html)、[厂家引脚/代码/制动与换向要求](https://wiki.dfrobot.com/dri0041/docs/18957) | **Reject**。不能无证忽略厂家反向前制动、建议>0.1s的说明用于500Hz切矩。20kHz周期50µs和最小有效5µs脉宽使<10%测试输出也不保证；FAULT/CS和精确限流不匹配。不是修改引脚就能直接适配。 |
| 廉价承重结构 | [KP08制造商目录](https://www.yang-bearing.com/data/upload/pdf/20171122/1511305149.pdf)、自有三层板STEP/DXF | **Adapt条件候选**。每侧两个8mmKP08+独立轴承担轮载；联轴器只传扭矩。具体轮毂/联轴器/支架SKU和加工报价仍HOLD。**Reject** 将KP006误认6mm座、把轮载重新交给电机悬臂轴。 |
| IMU | 既有LSM6DSOX HAL和ST upstream实现；[模块引脚合同](https://learn.adafruit.com/lsm6dsox-and-ism330dhc-6-dof-imu/pinouts)、[ST数据手册](https://www.st.com.cn/resource/en/datasheet/lsm6dsox.pdf) | **Borrow** 原4438/SPI/DRDY路线，不新增IMU适配；中文采购平台人民币价可读，但国内交付/运费未锁。 |
| 电源模块 | [DFR1025实际规格及接口](https://www.dfrobot.com.cn/goods-3665.html)、[DFR0753比较](https://mall.dfrobot.com.cn/goods-2971.html) | **Adapt条件候选** DFR1025。主动散热和实际Pi端压降须核对。**Reject** 用5V8A/60W宣传代替实际线束供电验收；14.6V铁锂不可接14V上限备选。 |
| 电池与急停 | 现有本地硬件失能/MCU复位/传感/断流合同、[京东具体电池商品](https://item.jd.com/10053435173242.html) | **Borrow** 权限边界，**HOLD** 电池SKU/BMS/回灌保护/精确NC失能模块。软件STOP仍保持平衡；硬件失能可能倾倒，不用其冒充正常停车。 |
| Full升级 | 既有Pi profile、D435和RPLIDAR驱动与资格 | **Borrow** 未来升级路线，Lite首批排除D435/LiDAR，不以缺设备伪造完整导航。升级差额尚未报价，保留unknown。 |

调查停止于两个主驱动候选、两个主要电机比较对象和Pi两个国内渠道。检索偶然发现EVM等条目仅存证，不形成新候选、更不以昂贵评估板成本证明所有低成本方案都不可能。缺口直接表现为采购false，不另建预采购研究阶段或放松验收。
