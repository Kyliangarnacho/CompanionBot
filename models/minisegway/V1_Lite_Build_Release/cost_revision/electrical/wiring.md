# 最终Lite模块接线

按[wiring.svg](wiring.svg)与[54行逐线表](pin_schedule.csv)装配。适用NUCLEO-G474RE MB1367、GY-521八针MPU6050、波特律动12针DRV8833PWPR/150mΩ双感测电阻版、选定3.3V编码器JGA25-371。不是旧Pololu4035的PH/EN线束。图按**模块丝印焊盘名称**连接，不凭杜邦线颜色或猜排针序号。DRV8833当前/实际Nm无测量输出，软件保持unavailable。

## 电源和公共地

- 成品2S锂电包的受BMS保护P+→近端5A DC主保险F1→可靠总开关S1。S1后分两支：2A电机支路F3→DRV8833 VCC，逻辑支路→固定5V5A DC-DC IN+。P-为公共地星点；电机/转换器功率回流分别直接回星点，不能流经MCU/IMU信号地。
- 电机驱动侧就近并2200µF/16V低ESR电容，正极接VCC、负极GND，另并10k/0.25W泄放电阻。电池不得换成3S；模块供电最高10V，2S满充8.4V。电池需同口充放电BMS和匹配8.4V充电器，充电时机器人关机。
- A：DC-DC OUT+经4A逻辑保险F2，以两根短粗线接Pi40pin物理**2和4**；OUT-/星地用两根接**6和9**。用有机械固定/防移位的2×20端子帽，不能松搭杜邦线。先脱离Pi测空载与约3A电阻负载，末端4.90..5.15V合格再接。Pi GPIO供电时USB-C不得再接电源，初次先确认端子帽方向和每脚通断。不要设置虚假的5A供电能力绕过Pi检查。
- A：Pi USB-A通过micro-B数据线接Nucleo CN1(ST-LINK)，JP5只装[1-2]，JP6 ON。串口仍为USART2 PA2/3、921600 8N1。Nucleo不再同时接E5V；USB数据线也是板上逻辑供电，不是电机支路。
- B：同DC-DC的5V经1A逻辑保险接**CN7-6 E5V**，GND接CN7-8；JP5改[5-6]，JP6 ON，正式移动时不接Pi/电脑供电。单纯把5V充电线插CN1但仍用JP5[1-2]，可能因无USB枚举而MCU不供电，故本方案不用该方法。烧录时断电机支路后按ST手册切回对应单一电源，不能并联两个5V源。

低速制动能量与电池余量按本轮总手册检查。2200µF用于瞬态缓冲，不宣称它能吸收任意跌倒/外力/长下坡能量。满电BMS拒收/断开时的母线变化必须在首次支架试验观察；出现超过本配置电压门限、驱动FAULT或复位即停止，不能放大电机输出。这里没有另加昂贵工业泄放系统，也没有忽略回灌边界。

## 独立于软件的失能

使用一个机械锁定双极开关S2，两个触点同一拨杆动作。通过万用表确认引脚后，给线束端子贴以下1..6标签（不是假定所有开关出厂同编号）：

| 极 | common | RUN接点 | OFF接点 |
|---|---|---|---|
| A（实际失能） | 2：PB10经100Ω串联 | 1：驱动SLEEP | 3：不接 |
| B（MCU反馈） | 5：3.3V | 4：PC8 | 6：不接 |

SLEEP在模块接收端固定1kΩ到GND；PC8固定10kΩ到GND。模块自带33kΩ上拉保留。在2S最高8.4V，SLEEP断开或MCU复位高阻时理论≤0.247V；PB10=3.3V经100Ω请求使能时约3.01V。**首次断开/复位用表测实际低/高电平，不能只看MCU日志。** 开关OFF独立断开使能请求，PC8仅报告开关状态；不通过Agent/ROS完成失能。恢复开关不允许自动恢复旧运动，仍须本地B1新按。

软件STOP可继续给平衡扭矩；S2失能使驱动输出高阻，车会倾倒，必须由防倾倒架接住。正常停车先软件STOP、确认零速，支撑车体后S2 OFF；风险时先S2 OFF并接住，再关总电源。Pi正常关机后再断电。

## MCU与实际模块端口

| 功能 | 模块焊盘 | MCU脚与板上位置 |
|---|---|---|
| 左驱动 | IN1 / IN2 | PA8 CN10-23 TIM1_CH1 AF6 / PA9 CN10-21 CH2 AF6 |
| 右驱动 | IN3 / IN4 | PA10 CN10-33 CH3 AF6 / **PA11 CN10-14 CH4 AF11** |
| 实际使能 | SLEEP | PB10 CN10-25→100Ω→S2A→模块；接收端1k下拉 |
| 驱动故障 | FAULT | PC6 CN10-4，10k上拉3.3V；是open-drain，不接电池电压 |
| 左/右电机 | OUT1/OUT2；OUT3/OUT4 | 电机M+/M-，两根绞合；不将编码器线接到OUT |
| 左编码器AB | 黄A/白B（厂家起始线序） | PA0 CN7-28 TIM2_CH1；PA1 CN7-30 CH2，AF1 |
| 右编码器AB | 黄A/白B | PA6 CN10-13 TIM3_CH1；PA7 CN10-15 CH2，AF2 |
| 编码器供电 | 蓝VCC/绿GND | 3.3V CN7-16/GND；卖家必须确认选定3.3V版本，不能直接套5V输出 |
| IMU供电 | VCC/GND | 3.3V CN7-16/GND CN10-9；测芯片实际电源及信号上拉电平 |
| IMU I2C | SCL/SDA | PB8 CN10-3 / PB9 CN10-5，AF4，400kHz |
| IMU采样有效 | INT | PC4 CN10-34，SB33 ON；GY-521 AD0硬接GND，XDA/XCL不接 |
| 电池ADC | 100k/20k分压后1k串联 | PC2 CN7-35，100nF对地；不能把母线直接接ADC |
| 急停反馈 | S2B RUN | PC8 CN10-2，10k下拉 |
| 本地arm | 板上B1 | PC13，SB16 ON/SB21 OFF；必须新边沿 |
| 维护启动 | 通常断开的跳线 | PC9 CN10-1，10k下拉，上电前高才进入原维护模式 |
| B本地有限前进/左转 | 两个常开按钮一端3.3V | PB0 CN7-34 / PB1 CN10-24，各10k下拉；A不接 |

I2C线短于100mm，SCL/SDA各2.2k上拉3.3V；GY-521自带4.7k可保留，并联低态电流仍约2.2mA。PB8兼BOOT0，JP7 OFF，保持软件BOOT选项，不让跳帽驱动SCL。JP8选[2-3]VDD作ADC参考；实际参考电压与分压比仍需标定。VCP桥SB17/SB23 ON、SB18/SB22/SB12/SB20 OFF；PC4仅接IMU，不插会驱动D1的shield。其他未使用旧驱动PB11/PC7/PC0/PC1在Lite不装假反馈。

已复核所选官方原理图：R1/R2为150mΩ，R3为SLEEP到VCC的33k上拉，R4为电源指示LED的5.1k串联电阻；FAULT由U1 pin8直接引出，没有到VCC的板上上拉，所以只加外部10k到MCU3.3V。不能套用把FAULT也上拉到VM的其他板。J1排针含SLEEP/OUT1/OUT2/OUT3/OUT4/FAULT，J2按实际丝印IN1..4/GND/VCC逐名接，不把不同视角的排针序号猜成同顺序。

模块SLEEP/FAULT及150mΩ感测电阻必须都在所选板上；1.3A左右硬件斩波是芯片/板的典型保护阈值，不是电机连续允许电流。电机连续命令采用本轮配置的小电流目标。先在支架上各轮5%短脉冲确认两极性和AB方向，再允许本地arm；没有改K符号补接线反向。

## 接线前后的最小检查

1. 电池/Pi/电机拔下，逐线通断核CSV、极性和GND；核保险额定及端子夹紧。插错电源和信号的接头应做明显不同标记。
2. 测DC-DC末端电压及约3A负载电压，再接Pi；测3.3V、SLEEP OFF/reset和FAULT上拉电平，再接传感器/编码器。
3. 读真实WHO_AM_I=0x68、1kHz DRDY和原始AB计数，做方向/整圈标定；默认DISARMED，读到IMU不等于运动许可。
4. 固定车体/轮悬空，受限维护测试，确认S2 OFF、MCU复位、传感失效及命令失联均不继续旧输出。记录供电/FAULT/温升；实际Nm仍未知。
5. 正常模式首次短时静止平衡与低速命令按总启动手册，两人/侧限位保护。没有实物前这些均不是“已通过”。

接口依据：[ST UM2505 Rev7](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf)（供电和Morpho表）、[G474 AF表](https://www.st.com/resource/en/datasheet/stm32g474vb.pdf)、[模块原理图](https://docs.baud-dance.com/assets/files/DRV8833%E6%A8%A1%E5%9D%97%E5%8E%9F%E7%90%86%E5%9B%BE-a3d00737bfc0170c6cb3ffe63b29d80f.pdf)、[模块手册](https://docs.baud-dance.com/assets/files/DRV8833%E6%A8%A1%E5%9D%97%E4%BD%BF%E7%94%A8%E6%89%8B%E5%86%8C-bdb21ef50b81668ffb11b5575a0dd9e1.pdf)。购买和验货信息不使用美元换算。
