# V1 upstream review / Borrow–Adapt–Reject

审查日期 2026-10-28。以下读取实际实现，未把第三方源码或CAD复制入本仓库。URL指向审查位置；本地实际使用版本以firmware锁文件、hardware驱动锁/部署记录为准。浮动分支的审查不等于部署版本固定。

| 上游与实际读到的位置 | 决策及适用边界 | 许可证/来源 |
|---|---|---|
| STM32CubeG4 [TIM_Encoder/main.c](https://github.com/STMicroelectronics/STM32CubeG4/blob/master/Projects/NUCLEO-G474RE/Examples/TIM/TIM_Encoder/Src/main.c)，`MX_TIM1_Init`、`HAL_TIM_Encoder_Start`、`TIM_ENCODERMODE_TI12` | Borrow HAL/CMSIS和既有锁定构建；Adapt 两个编码器TIM、回绕、极性/异常边界；Reject 示例1s延时和用于演示的TIM3转速产生器。TIM6/500Hz本地调度保持。 | ST组件许可证依各子仓库；既有`firmware/upstream.lock.json`为构建来源 |
| ST [LSM6DSOX register driver](https://github.com/STMicroelectronics/lsm6dsox-pid/tree/master)、[器件datasheet](https://www.st.com/resource/en/datasheet/lsm6dsox.pdf)；板级agent审寄存器/轮询实现 | Adapt 平台SPI transaction回调、单位和错误传播；无需MCU上运行Adafruit Python融合。Reject 以WHO_AM_I成功代替完整有效性/时间校验。 | ST标准外设驱动许可见锁定版本LICENSE |
| RealSense ROS [base_realsense_node.cpp](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_camera/src/base_realsense_node.cpp)，`frame_callback`、`frameSystemTimeSec` | Borrow 官方RGB/Depth/CameraInfo和对齐/元数据。硬件时钟模式首帧用host now播种时间基；重置会重新播种；SYSTEM_TIME还会告警metadata缺失。因此仅启动官方node不证明曝光时钟误差界。Adapt 必须保存timestamp_domain/设备epoch/实际映射误差，缺失则unavailable。Reject 将ROS Header直接声明为无误差的真实曝光时间。D435无IMU。 | Apache-2.0 |
| SLAMTEC [sllidar_node.cpp](https://github.com/Slamtec/sllidar_ros2/blob/main/src/sllidar_node.cpp)，`work_loop`、`publish_scan` | Borrow 官方SDK、设备身份/health、A1 115200、角度排列及ROS LaserScan。源码先host`now()`，阻塞`grabScanDataHq`后再now，再把读前时刻作为scan stamp；A1没有每束硬件时间。Adapt 记录host读区间和USB/driver缓冲上界的资格，倾角/扫描内运动仍须审。Reject 把读前时间冒充first-ray source，或凭scan_time等于真实旋转时间。 | BSD-2-Clause（源码完整条款） |
| Linorobot2 Hardware [jazzy/firmware/src/firmware.ino](https://github.com/linorobot/linorobot2_hardware/blob/jazzy/firmware/src/firmware.ino)，`createEntities`、`moveBase`、`fullStop`、`publishData` | Adapt 分离电机方向与encoder方向校准、抬轮诊断、配置轮径/CPR的方法。实际主控50Hz、Twist→运动学→RPM PID、micro-ROS executor与200ms无命令处理，均不满足本车500Hz自平衡责任，因此Reject整栈移植。`USE_FAKE_IMU`、发布时`getTime`盖header和IMU重定向清零姿态不能复用。 | Apache-2.0 |
| ODrive [Firmware/MotorControl/motor.cpp](https://github.com/odriverobotics/ODrive/blob/master/Firmware/MotorControl/motor.cpp)，`ResistanceMeasurementControlLaw`、`Motor::arm/disarm`、`effective_current_lim` | Adapt 电压/电流单位明确、R/L辨识、ADC有效性和失能顺序作为审查依据。ODrive是真正电流控制链，不能用G2 CS的drive-only指示冒充同等能力。Reject 为了使用FOC而换BLDC/新增ODrive主控制器。未复制代码；不声称获得其硬件许可。 | 原仓库许可证需随具体版本核查；本工程无衍生代码再分发 |
| ros2_control Jazzy [hardware_interface/src/resource_manager.cpp](https://github.com/ros-controls/ros2_control/blob/jazzy/hardware_interface/src/resource_manager.cpp)和[Hardware Component文档](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html) | Borrow state/command与生命周期分离、错误传播概念。ResourceManager加载硬件、导出command接口、controller_manager更新的完整模式会与既有MotionAuthority/MCU控制权并存；本轮Reject引入第二套controller_manager。诊断状态走原bridge。 | Apache-2.0 |

## 有限器件比较

- 电机只比较Pololu37D #4752（30:1，330rpm）、#4753（50:1，200rpm）、#4754（70:1，150rpm）。选#4753：同厂真实尺寸、3200输出计数、0.4m/s实验速度保留反电动势裕量；30:1降低低速转矩，70:1牺牲速度并增加减速器问题。不继续扩候选。旧#2824已obsolete，不能作为主采购SKU。数据见[37D厂家表](https://www.pololu.com/product/4753)；三个候选的名义扭矩都是stall外推，不能当持续额定。
- 驱动比较G2#2992、MC33926以及ODrive。G2给出足够电气裕量/3.3V/官方CS与限流；MC33926较小电流裕量，ODrive不适用于本轮DC路线。选G2但低电流限流精度和真实执行器辨识未获资格；并非仅凭额定13A即放行。
- IMU选Adafruit4438/ST LSM6DSOX。厂家页面缺货与目录“in stock”不一致，DigiKey1528-4438-ND公开库存为636，采购时核实同一SKU；未为临时缺货更换芯片。官方板尺寸/引脚/level shifting见[Adafruit4438](https://www.adafruit.com/product/4438)与[pinouts](https://learn.adafruit.com/lsm6dsox-and-ism330dhc-6-dof-imu/pinouts)。SPI保持Vin3.3V逻辑。
- LiDAR只比较A1M8与C1；选成熟A1M8开发套件，主BOM为Adafruit4010原厂套件，包含原USB适配器。低成本与现有官方驱动为主要理由；没有把无硬件source timestamp的问题隐藏为“兼容ROS即就绪”。
- 电源比较小型裸buck与MeanWell SD-50A-5。选后者：真实9.2–18V输入、短路/过载/过压保护和已发布完整数据；代价是0.5kg预算/大外形/约70%效率。Reject无品牌可调buck和未经负载验证即接Pi。本设计仍要求Pi接入前台架负载检查。

## 公开材料访问边界

网页与厂商PDF通过只读web审查；部分错误分支/路径404保留为探索结果，不据此推测实现。命令行下载官方限流图一次因TLS连接失败；没有读取到其图像数值，所以VREF10k仅工程起点，不能标成厂商保证3A。没有购买、发信、烧录或GUI操作。

## 2026-10-30 具体接线件与图纸复核

再次读取[G2#2992真实引脚/限流/安装资料](https://www.pololu.com/product/2992)：md31c SLP默认高，CS只在drive期有效且不能并电容，VREF低设置厂商明确更不准确。没有公开误差界足以将10k起点保证为3A，采购HOLD保留。PCB安装孔为两孔、2.18mm直径，孔差分别15.75mm x/y；不能把整板32.1×20.3mm包络当孔距。#1995原PDF0J653为3×M3、14.8mm base pitch，支架完整安装叠层仍待审签，未伪造为板上孔坐标。

借用TI[SN74LVC2G08 datasheet](https://www.ti.com/lit/ds/symlink/sn74lvc2g08.pdf)的3.3V双AND与Ioff特性作为SLP硬件interlock，DCT为SM8而非SOIC14；Ioff表示断电输出高阻，不等于掉电主动拉低，因此每SLP额外1k下拉且仍需验证对driver内部上拉的低态。[SN74LVC14A datasheet](https://www.ti.com/lit/ds/symlink/sn74lvc14a.pdf)确认D为SOIC14、PW为TSSOP14，输入可到5.5V，修正此前BOM封装歧义。没有引入第二控制器或伪精确电流环。

Molex官方[43025-0600](https://www.molex.com/en-us/products/part-detail/430250600)与[43020-0600](https://www.molex.com/en-us/products/part-detail/430200600)确认6路双排3mm、有锁扣且极化；官方网页提示信息不完整，未获得完整mating-face cavity/压接图，不能凭常见家族印象放行实际接线。16AWG motor power改走PP30，MicroFit信号端子只允许对应24AWG方案，实际规格/腔号仍HOLD。

[Shunt#3778官方材料](https://www.pololu.com/product/3778)仅支持偶发短脉冲，未给本机器人制动/跌倒波形的SOA保证。主BOM改为每个G2 VM-GND各一块、各有本地电容，避免仅电池侧钳位与反接保护后节点覆盖歧义；不能将两板VM输出直接并联，也不据15W名称声称能持续吸收制动能量。

## 2026-11-01 有限设计关闭复核

本轮按最多2机械架构、3直流驱动、2电源方向、1综合+1修正结束；未扩大技术栈。实际资料位置、版本/许可与Borrow/Adapt/Reject分别见[动力学审查](design_closure/dynamics/audit.md)、[机械审查](design_closure/mechanical/audit.md)、[电气审查](design_closure/electrical/audit.md)。

新证据替代旧“仅缺承载依据”的表述：[Pololu4753 FAQ](https://www.pololu.com/product/4753/faqs)给出约1–1.5kgf实用径向/轴向建议，本车直接挂轮已超出，故Reject A。G2低端硬限流仍Reject；DRV8874 carrier4035是有限候选改板设计，未替换默认HAL。SKF626/NBK同轴B具体堆叠不能装入现轮距，未采用；未将第三方CAD或mesh入仓。MuJoCo/SciPy官方实现用于张量/质量矩阵核对、ZOH/DARE及原C99重放，未另写生产控制器。
