# G474 板级连接合同（候选 rc0）

适用NUCLEO-G474RE / STM32G474RET6 / MB1367。HAL实现是当前可构建配置；`.ioc`与MDK工程由`tools/embedded/generate_board_projects.py`生成并核对。**没有运行CubeMX或Keil GUI，不能把配置文件等同于已验证的GUI再生成工程。**

引脚与板载连接依据ST官方[UM2505 Rev7的7.6.5、7.7、表16](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf)和[STM32G474数据手册](https://www.st.com/resource/en/datasheet/stm32g474rc.pdf)。使用Morpho原理图脚号，插接前对照具体来料板版本、丝印与通断表，不能按Arduino别名猜引脚。

| 用途 | MCU / 复用 | Morpho/板载位置 | 电气与默认状态 |
|---|---|---|---|
| MCU UART TX/RX | PA2/PA3 AF7 USART2 | 板载ST-LINK VCP | 921600 8N1；只接3.3V逻辑，不接RS232 |
| 左编码器A/B | PA0/PA1 AF1 TIM2 | CN7-28 / CN7-30 | TI12、16bit ARR65535，四倍频已包含在3200中 |
| 右编码器A/B | PA6/PA7 AF2 TIM3 | CN10-13 / CN10-15 | 同上；不在这些脚再接SPI1 |
| 左/右PWM | PA8/PA9 AF6 TIM1 CH1/2 | CN10-23 / CN10-21 | 20kHz、ARR8499、上数；启动CCR=0 |
| 左/右DIR | PB0/PB1 GPIO | CN7-34 / CN10-24 | 启动low；实际极性由测量header给定 |
| 左/右本地enable请求 | PB10/PB11 GPIO | CN10-25 / CN10-18 | 启动/故障low；经硬件AND/急停链后到SLP |
| IMU CS | PB12 GPIO | CN10-16 | idle high；3.3V SPI |
| IMU SCK/MISO/MOSI | PB13/14/15 AF5 SPI2 | CN10-30 / CN10-28 / CN10-26 | mode3、5.3125MHz名义值 |
| IMU INT1 | PC4 EXTI4 | CN10-34，SB33 ON | rising XL DRDY；不得与其他输出短接 |
| 左/右CS电流感测 | PC0/PC1 ADC1 IN6/7 | CN7-38 / CN7-36 | 3.3V ADC；drive有效窗测瞬时幅值 |
| 电池母线分压 | PC2 ADC1 IN8 | CN7-35 | 100k/20k、100nF滤波和串联保护；绝不直连电池 |
| 左/右nFLT | PC6/PC7 GPIO | CN10-4 / CN10-19 | open-drain，外部10k上拉3.3V；low故障 |
| 急停链返回 | PC8 GPIO | CN10-2 | high表示链闭合；断线/low禁止输出 |
| physical arm | PC13 GPIO | B1 USER / CN7-23 | 本地新上升沿；不是ROS命令 |
| 只读运行LED | PA5 GPIO | LD2 / CN10-11 | 不作电机PWM/SPI1时钟 |
| 调试 | PA13/PA14 | ST-LINK SWD | 保留，不复用为外设 |
| 本地500Hz调度 | TIM6 | 无外部引脚 | PSC169、ARR1999；不经DDS |
| UART RX/TX DMA | DMA1 CH1/CH2 | 无外部引脚 | RX circular1024B，TX normal；DMAMUX USART2 |
| 看门狗 | IWDG / LSI | 无外部引脚 | nominal250ms，实体温压误差待测 |

## 必须核对的板载桥接

- VCP默认物理连接PA2/PA3：SB17、SB23 ON；SB18、SB22、SB12、SB20 OFF。ST手册称这组信号为LPUART1；本工程在同一PA2/PA3引脚选择USART2 AF7，不改变物理ST-LINK线路。不要把Arduino D0/D1默认PC4/PC5当作PA2/PA3。
- PC4还可能经SB13出现在Arduino D1；本方案只在CN10-34连接IMU INT1，不插入会驱动D1的shield。SB12必须OFF，避免把IMU INT1接到ST-LINK串口发送输出。板上SB33必须ON才能用CN10-34。
- B1保持SB16 ON、SB21 OFF。若B1改接PA0，会与左encoder冲突。
- PC0/PC1的Morpho脚带可选复用：CN7-38选择PC0而非PA15，CN7-36选择PC1而非PB9；选择SB36、SB35 ON，SB37、SB34 OFF，并按来料核通断；不把并联的I2C或shield连接到电流感测。
- ADC代码使用可标定的`CB_HW_ADC_REFERENCE_V`，候选3.3V。JP8选择VDD，实际VREF+和分压比必须测量后写入测量header；不能假设板载3.25V参考等于3.3V。JP6保留供电连接。
- Nucleo由ST-LINK USB供电；不要同时注入另一5V。编码器5V电源经过4路SN74LVC14A的5V容忍输入转换到3.3V；四路A/B均反相不会额外增加CPR。严禁把5V编码器输出直接视为MCU全脚5V容忍。

## 接线与轴向

IMU安装约定为器件输出X朝机器人左、Y朝后、Z朝上；现有C核心pitch轴为gyro[0]、`atan2(accel[1],accel[2])`。给ROS base轴的转换为`{-sensor_y, sensor_x, sensor_z}`，保持右手旋转。Adafruit PCB方向标记、器件封装方向、实际支架方向必须通过重力/转动标定核对，不能从外观推断。

左/右电机反装，候选motor signs为+1/-1；encoder signs候选+1/+1。这些不是实物已确认值。前推轮子时两路最终规范计数均应为正；转向按原差动符号验证，不能改LQR增益弥补接反。

驱动SLP不是急停回路本身：两个PB请求分别经3.3V逻辑AND门，与独立安全链相与；SLP端各有外部下拉，MCU reset/掉电时必须仍为low。急停同时切断电机支路，泄放器保持在驱动侧；PC8仅反馈，不承担独立断能。ADC500Hz诊断不能替代驱动硬件限流/保险。当前低电流限流与断能电路尚未实体验证，保持HOLD。

## Build & Run r1 驱动迁移（2026-11-02）

当前canonical为`v1-build-run-r1`、Pololu4035 DRV8874；上表MCU分配保持。PB0/PB1改称PH，PA8/PA9接EN/IN1；模块PMODE本地GND，IMODE拆R4后高阻，SLEEP拆R2后由原硬件AND驱动；CS offset0/gain1.1205V/A。详细改板、精密VREF、静态trip及未放行项见[驱动合同](build_run/electrical/driver_configuration.md)。不能再套用G2 50mV/40mV每A标度。

新增PC9维护启动跳线输入、接收端10k下拉，通常断开；只在上电时采样并与普通reference互斥。PC13仍为唯一physical arm。PC9接**CN10-1**，已通过ST官方UM2505 Rev7备用文档`dm00556337.pdf`表16核对；3.3V为CN7-16、GND可用CN10-9。仍须对具体来料板丝印/通断确认。B1/PC13按原厂MB1367原理图为VDD按钮+R26 100k下拉，pressed=HIGH；SB16 ON/SB21 OFF。JP8设2-3选择VDD作VREF+，或先实测外部3.25V参考再生成ADC标定，不得把默认外部3.25V当3.3V。 维护入口不归Agent所有。
