# V1 Build & Run r1 硬件设计入口 — HOLD

当前使用`v1-build-run-r1`，设计/采购资格以[qualification](qualification.json)及[final_report](final_report.md)为准。当前机械配置与2026-11-06安装修正以[参数CAD](build_run/mechanical/design.json)、[装配顺序](build_run/mechanical/assembly.md)及[净空核验](build_run/mechanical/installation_clearance_validation.json)为准：轮距312.6mm，底板280×290×3mm，两个电机夹座均落在Ø37齿箱，IMU中心z30mm、MCU中心x55mm、相机平台z159.5..162.5mm、270mm全牙杆。

## Build & Run r1 制造适配（2026-11-02）

本轮现用设计与旧RC0明确分开：canonical配置`v1-build-run-r1`，选择Pololu4035改装DRV8874；独立承重轮轴采用标准双轴承座、50mm D轴、Oldham及止动环，设计轮距312.6mm，底板280×290×3mm。旧220mm模型/参数/控制实验仍冻结在design_closure；未重新综合或调参。当前[BOM](BOM.csv)为唯一采购清单，全部保持采购HOLD。

[自有参数CAD](build_run/mechanical/design.json)、[装配/公差/顺序](build_run/mechanical/assembly.md)、[STEP/DXF检查](build_run/mechanical/assembly_validation.json)、[供应商CAD接口实读](build_run/mechanical/supplier_cad_inspection.json)、[质量与位置来源](build_run/mechanical/component_mounts_and_mass.json)提供实际可检查文件。装配是自有件+明确采购件包络，尚无全紧固件/线缆/跌落负载认证；LiDAR底孔/mast连接、相机允许螺纹深度和部分固定件尚未闭合。

[电气原理图/网表](build_run/electrical/connection_design.json)、[MCU驱动接线](build_run/electrical/mcu_driver_wiring.csv)、[驱动与电源合同](build_run/electrical/driver_configuration.md)、[采购阻断](build_run/electrical/release_status.json)为本版入口。4035具体静态配置已与固件适配；5V保护窗口、USB/风扇预算、制动泄放SOA和改板动态/温升未放行，不能据软件连接测试给实体运动授权。

## 历史设计关闭与RC0上下文（仅保留证据）

以下完整记录原RC0/2026-11-01设计关闭时的状态。旧220mm轮距、G2未迁HAL、49行BOM、旧位置/质量及未实现接口的表述均属当时上下文，不能用于本轮加工、接线或运行；当前唯一BOM与实现由上述r1入口维护。

### 2026-11-01设计关闭复核 — HOLD

当前结论以[qualification](qualification.json)与[final_report](final_report.md)为准。**原直接挂轮方案已拒绝**：较重侧轴反力空载/额定22.483/23.709N超过[Pololu官方FAQ](https://www.pololu.com/product/4753/faqs)约1–1.5kgf实用建议；该建议本身也不是寿命额定。独立支撑、驱动、电源和制造资料见[本轮资料](design_closure/)，均按逐项状态解释，不能把存在STEP或网表视作整机放行。G2低端保护不合格，4035仅有限替换设计，原未使能固件未切换驱动。

以下保留RC0设计上下文；其中旧“缺少承载依据”已经由上述越界证据替代，旧理想转矩实验也由本轮独立实验补充。其余尺寸是预算，不能作为最终加工数据。

### RC0设计上下文 — 未放行

本工程只有[BOM.csv](BOM.csv)这一份主采购清单。它是协调到具体部件的RC0，**DESIGN_READY=false，整机采购/加工HOLD**。主要器件已定，但电机轴径向负载、低电流保护、连接器线束图和最终加工孔图尚未闭合，不能让用户按“正式放行BOM”无条件下单。价格分为查到的公开价和明确标注的预算价；49行总预算见`results/budget.json`/BOM，税、运费、进口和工具另计。主板/相机路线不变，无购买行为。

## 唯一主配置与实物接口

电机为2×Pololu#4753，配2×G2#2992、#1435轮一对、#1999 6mm/M3轮毂一对、2×#1995机加工支架。轮径90mm、轮宽10mm、轴16mm伸出；禁止把3mm压配轮直接硬套6mm轴。轮毂用随附两颗止付螺钉分别顶D平面，轮盘再用独立M3螺钉连接。#1995底部3×M3孔间距14.8mm；电机端紧固有效入牙不得超过厂家3mm，不能因配板厚度变化随意延长螺钉。尺寸/兼容性见[电机](https://www.pololu.com/product/4753)、[轮](https://www.pololu.com/product/1435)、[轮毂](https://www.pololu.com/product/1999)、[支架图](https://www.pololu.com/file/0J653/1995-37D-machined-bracket.pdf)。这证明相互接口匹配，未证明4.8kg载荷的轴承/轮盘寿命。

编码器64 counts/motor-rev已含双边沿双通道，50:1输出3200，不能再乘4。其Vcc最低3.5V，主BOM使用5V并经3.3V SN74LVC14AD（SOIC14，不能把PW/TSSOP当SOIC）施密特缓冲输入TIM；反相A/B同时处理，方向仍由实测校准。电机电流不能穿过板上encoder杜邦线。G474板级引脚、定时器与实际驱动配置以`firmware/boards/nucleo_g474re/`交付为准。

IMU采用Adafruit4438 LSM6DSOX 3.3V SPI，板25.6×17.8×4.6mm，center=(0,0,20)mm，以刚性41.5mm支座连接底板，位于两电机尾部间隙；不能软泡棉隔振导致未知姿态/延迟。驱动只接原C99估计器。A1M8主采购为[Adafruit4010开发套件](https://www.adafruit.com/product/4010)，原USB/电机线一起购入，外包络按98.5×98.5×60mm保守预算。D435只买[D435](https://store.realsenseai.com/buy-realsense-depth-camera-d435.html)，90×25×25mm、前置1/4-20底座固定，连接StarTech USB315AC1M或原盒USB3数据线；两端独立夹线，不把USB插口承受拉力。

## 机械布局、装配关系和限制

`hardware_parameters.json`为几何/质量假设唯一来源，ROS坐标x前y左z上，轴中点为原点。`assembly_layout.svg`为带尺寸的二维布局审查图，**不是已放行加工图**。没有厂商CAD mesh入仓；厂家图按链接引用。底板/电源板/电子板/载物板均280×190×3mm 6061-T6，z=-21.5/45/130/230mm；轮中心y=±110mm（220mm轮距），电机出轴面y=±95mm，机壳向内70mm，两个encoder尾部之间约50mm。底板相对轮内侧留10mm。支架轴高仍须按厂家完整图与垫片叠层确认；板孔、垫柱与护罩的机械审签尚未完成。

电池center=(35,0,81)mm，108×64×69mm；MeanWell converter旋转90°，center=(-75,0,65.5)mm，实际包络x97×y159×z38mm。两者安装于z45mm电源层，x方向间隔7.5mm，不能使用另一电池尺寸直接替换。Pi+散热center=(-55,0,151)mm，Nucleo=(65,35,150)mm；相机=(130,0,175)mm，前伸需支架；LiDAR壳体center=(0,0,355)mm，扫描平面暂估365mm，竖杆位于后缘x=-110mm、z231.5至325mm，20×20×1mm方铝管；130×60×2mm悬臂top z325mm托住雷达底面，不横穿365mm扫描面。载物最大平面120×120mm、高度≤80mm且绑扎，实际光学扫描高度/安装孔必须由A1M8到货版本图确认。

初步脚本仅检查同层主器件AABB相交和外包络，不检查螺钉、USB弯曲半径、散热风道、relay socket或扫描遮挡。没有把`primary_envelope_collisions=[]`当作完整CAD干涉通过。底面直立距地22mm，俯仰5°前后最低点约10mm，跌倒时板角会触地；软保险杠和支架吸收倾倒，不能让相机/雷达先撞地。禁止将载物托盘、机械护罩当作稳定第三轮。

## 质量、重心与动力预算

运行`.venv/bin/python tools/hardware/budget.py`可重算，JSON中逐件记录质量来源，估计项未伪装称重。机身4.5007kg，轮/毂预算0.06kg，空载总4.5607kg；机身CoM x-1.028mm/y-2.066mm/z102.751mm above axle（离地147.751mm）。空载设计静态倾角约+0.573°来自装配布局，不是事后GT theta_eq。0.25kg居中载荷把body CoM抬到约110mm；偏前30mm需额外约0.074Nm总重力矩。1kg只为stress实验，非放行载荷。装配后称重、悬吊/支点测重心与惯量辨识必须取代预算。

原MJCF总1.02757kg、机身0.81737kg、COM高33.686mm、轮半径42mm、轮距177mm；实际预算约4.4倍总质量、3倍COM高度、45mm半径、220mm轮距及完全不同惯量。原LQR和0.63Nm/轮冻结限幅不改变；派生模型测试不证明此增益可安全移植。姿态、IMU/轮体相对角/轴移动三种含义保持。

#4753的12V200rpm约0.942m/s空载速度。5.5A与2.059Nm是stall外推，厂家建议电流≤25%stall的一般连续运行边界不等于负载额定；以1.375A、I0=0.2A估计的轮端持续筛选量约0.456Nm，必须量温验证。低温/热态绕组R、Ke、齿隙/效率、轮胎负载半径皆未辨识。厂家对减速器给出10kg·cm连续负载机械上界，也不能替代电机热约束。CPR3200在45mm轮半径下约0.08836mm/count，0.4m/s每2ms约9.05count，低速量化仍会影响导数。

有限预算固定v=0/0.4/0.6m/s、a=0.5m/s²、滚阻系数0.03、0/2/5°倾角及0/.25/1kg载荷；逐项保存需转矩/电流与余量。预算明确分开两种未标定模型：硬件约3A chopping假设在原allocator限幅后最多0.63Nm/轮，最小筛选余量约1.568；候选固件电压模型的电流目标上限为canonical 1.375A，估计最多0.4566Nm/轮，最小余量约1.137。`pass_screen`、`margin`及总通过结论采用后者，不能借用前者较大余量。两项都是稳态电压模型估算，不保证真实电流或转矩，也不构成厂家连续额定。计算将牵引/滚阻转矩和重力反作用保守相加，未包括任意冲击、俯仰角加速度、齿隙和电感，不是全动态充分证明。全部27个筛选项通过仍不能消除派生MuJoCo负结果或原增益失配。

## 执行链与低电流限流阻断

原C99输出Nm→估计轮端Kt产生电流需求→R与Ke补偿产生目标电压→用测得bus电压求PWM→G2 H桥。该链是**待标定的电压前馈模型**；无高频电流闭环，不保证实际转矩。requested、clipped/allocated、PWM、电流指示和actual torque未知必须分别记录。不要把最后一项填零或请求值。

[G2官方资料](https://www.pololu.com/product/2992)给出CS约50mVoffset+40mV/A，只在drive期有效，刹车和chopping阶段无真实电流覆盖，不能在CS脚并滤波电容。当前md31c的SLP默认上拉使能，必须外部每SLP1k下拉与SN74LVC2G08双AND本地硬件gate（3.3V，E-stop NC2共用interlock，PB10/PB11独立输入10k下拉）。20kHz PWM原理上兼容，低占空settling需示波器确认。

G2默认限流约30A远高于电机，必须改变VREF。官方100k→约16A，低设置更不准确；本BOM10k1%仅是约3A工程起点，未读到完整曲线，不能声称厂商公式或限流保证。台架冷/热、正/反/PWM三相位确认峰值≤3A才可解除此项HOLD；若无法达到，停止，不拿500Hz软件ADC当短路保护，不带电机继续试错。保险保护线束，不是精确电机限流。独立安全评审还须证明持续电流/温升策略，不允许3A长期运行。

## 电池、5V、电流和热

[Bioenno BLF-1206A](https://www.bioennopower.com/products/12v-6ah-lifepo4-battery-pvc)为成品12V6Ah LiFePO4，内含PCM/均衡与过流/欠压/过压保护，12A持续/24A2s，0.7kg；使用厂配14.6V2A充电器，机器人运行时不充电。满电14.6V高于电机12V，驱动必须限制等效电压≤12V。11.8V为初次调试电压下界假设，先安全停靠/支架再掉电，不能等PCM切断才报告低电。

双stall11A加低压34W预算/70%效率，在11.8V加2.5W继电器线圈预算约15.33A，超过电池持续12A，因此没有“电池足够承受永久堵转”的结论。两个经验证3A chop时，保守总加线圈后约10.33A，仍需校验chopping容差/热及Pi突发。主15A、支路7.5A与线径只是线束预算，保险time-current与PCM动作配合未资格。

[SD-50A-5官方datasheet](https://www.meanwell.com/Upload/PDF/SD-50/SD-50-spec.pdf)：9.2–18V→5V10A，可调；本方案设5.10V。低压34W预算（Pi/风扇25W、D4353.5W、A1+USB3W、Nucleo/IMU1.5W、余量1W）在70%效率约14.6W converter热损，保持自然对流/指触护罩；Pi散热必须保留官方ActiveCooler。未测Pi CPU/RSS和板上温度，不称4GB实时性能通过。

Pi只可在converter独立假负载0.5A→5A阶跃、线端4.90–5.20V、纹波/过冲、极性/保险/回流实测后接入。供电通过两路5V pin2/4和足量GND并联，短16AWG主干与真实合规端接；5A输出保险，避免USB-C供电同时接入。GPIO绕过USB-C协商与保护，现有线束/过压保护审签未完成，是放行阻断，不能让用户直接试Pi。官方27W USB-C电源仅作不带电机的bench备选，不能将motor电源接到USB路径。

[Pi官方文档](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html)说明USB下游默认600mA，获5V5A供电才有1.6A。GPIO方案需在真实5A能力验证后显式配置`usb_max_current_enable=1`，这不是伪造PD检测。D435直接USB3、A1 USB2、ST-LINK USB2预计上界接近1.6A，必须实际量启动与持续电流；不足则禁止启动。当前不安装USB扩展，故USB容量不另虚增；若要外接SSD、话筒或超限，只有经审签的独立供电/无上游反灌USB3hub可使用，需重新预算，不能让软件抹掉欠压告警。

## 电气连接与物理急停

见`electrical_wiring.svg`和下列网表；端子号/引脚映射由板级文档给出，未发布的MicroFit cavity图须在接线前补齐。

- BAT+→距端子100mm内15A保险→BlueSea6006总开关→星形分配点。BAT-为唯一大电流回流星点。16AWG电机电源/回流成对，encoder/IMU逻辑地不串联承载motor电流。
- 一支7.5A→SD50→5V分别经5A(Pi)与传感器支路保险；Nucleo优先经Pi/STLINK USB供电，不并联E5V/USB两种电源。IMU用Nucleo3.3V。motor与Pi供电虽共电池，共地不经过USB屏蔽回流。
- 另一支7.5A→K1 PanasonicCB1a-12V NO触点→左右G2 VIN。两块#3778 shunt各并在独立G2的VM/GND，每块驱动另有2200uF，急停后仍跨在各驱动反接保护之后的VM节点；不能把VM当电源输入或并联两板VM，更不能只在电池端钳位。
- Coil链：开关后12V→1A线圈保险→急停NC1→(RESET瞬时NO并联K2保持NO1)→K2coil→GND；同一条件下K2 NO2→K1coil。K2为MY2N-GS-R DC12，K1为CB1a-12V。线圈各并厂商额定抑制二极管（有极性）；断开延迟必须测量。开机/松急停后均需按RESET恢复motorbus，RESET不等于firmware physical arm。没有USB/软件自保持。
- 急停NC2串接3.3V INTERLOCK，同时进入PC8和SN74LVC2G08两路AND；打开NC2即强制两个SLP低，不只作为软件反馈。AND另两输入为PB10/PB11。不得接12V到MCU。输出各1k下拉，MCU使能输入各10k下拉；Ioff断电后为高阻，3.3V掉电而motorbus仍在时SLP是否足够低必须独立测量，未通过不能使能。具体fail-safe线束和K1触点熔焊检测尚未安全认证。

物理急停打开K1，电机失能后车会倒；软件STOP走原安全状态，可能仍需要电机维持平衡。手不能当支架，首次用刚性catch架/软绑带，轮离地30mm、周围至少1m清场；护框在相机/LiDAR触地前接触软垫。

[Pololu3778](https://www.pololu.com/product/3778)设16V，按官方方法经几百欧限流电阻调节，不直接把高压电源压在shunt上。它只处理偶发几十ms脉冲，不能长期吸收下坡/外力推车能量。0.6m/s、4.81kg平动仅约0.866J，还要计轮转动与倾倒势能；该比较不能证明器件脉冲SOA。需测PCM拒收/断开时bus峰值、shunt温升、K1断开尾流，超界就停止。禁止持续下坡、满电回灌和未约束长时间外推。当前缺这一环节的能量/瞬态证据，HOLD。

## 采购及加工阻断与解除条件

1. 厂商公开资料未给电机输出轴承径向负载及轮盘承重。空载约22.4N/轮，0.25kg载荷约23.6N/轮；按3倍冲击约70.8N/轮、10mm悬臂约0.708Nm弯矩。须取得明确载荷许可或完成带轴承支撑的具体图和验证，不能凭6mm钢轴弯曲应力低即认定齿箱安全。
2. #2992在约3A设置没有厂商精度保证；需要原厂确认/受控台架资格，不能强行填true。
3. SVG只有布局/已有部件接口尺寸。四板全孔图、原厂板版本孔位、USB接线净空、LiDAR视场、MicroFit cavity/crimp、完整硬线gate/反接/过压方案尚未放行，因此当前不是用户可据以加工接线的正式完整图纸。
4. 5V保护、USB启动电流、motor反灌和急停开断响应需真实电源/器件测量；无实物不伪称。设计先缺项与后续实体资格在报告分别列明。
5. 原LQR在新plant中的表现以独立派生模型结果为准；旧gain不能当实体稳定性保证。任何新gain必须在独立硬件辨识/验证工程中显式记录，冻结baseline保持。

这些阻断不触发继续搜几十个电机/驱动器或换机器人构型。当前方案的具体缺口、预算及负结果均保留，HARDWARE_VERIFIED始终false。

## 2026-10-30 无实物设计复核

旧IMU中心z136mm与Pi包络相交约0.3mm x/2.3mm z；已经移至原near-axle z20mm。旧中心立柱穿过托盘载物区，并与LiDAR底部相交25mm；已改为后缘方管+悬臂。质量预算保持4.5607kg，COM/盒体惯量随安装关系重算。`results/imu_mount_correction.json`保留旧/新参数与SHA；原六例跌倒结果的输入SHA仍保留，不重跑取绿。惯量仍为盒体近似，新增图只证明明确包络/尺寸，不认证载荷或加工孔位。

电气复核补双AND硬件SLP interlock的具体TI器件、每驱动一块VM端shunt及遗漏的1A/2A保险；修正SN74LVC14APW是TSSOP而非SOIC、16AWG电机线不得接入24AWG MicroFit信号端子。`logical_netlist.csv`列具体逻辑端点，`electrical_wiring.svg`给电源/继电器/门电路关系；实际连接器腔号、压接工艺和继电器底座端子图仍HOLD，不冒充可照图带电接线。

`tools/hardware/budget.py`现在检查11个实际主器件的55组三维包络，含之前遗漏的IMU，未见包络相交；支架、螺钉、线缆弯曲/拉力、载物安全与扫描遮挡仍不在完整CAD资格内。它校核canonical质量/CoM/惯量/CPR/轮径派生值，自动统计BOM。BOM价格沿用10月28日观测/明确预算，其中49行包括3项工具，机器人税运前混合预算1556.03美元、工具320美元，不能据此下单放行。

新接线件/支架的细项重量尚未实测，使用既有线束/紧固件lump预算，不能把预算质量精确小数当称重。低端G2限流、轴承径向负载、Pi GPIO过压保护设计与继电器/钳位保护仍是关键设计/放行阻断。

保险座SKU复核（2026-10-31）：原FHM2缺少所写防水/线径的一手依据；主BOM已改为Littelfuse FHAC0001ZXJ。厂家[FHAC数据表](https://www.littelfuse.com/assetdocs/littelfuse-fuse-holder-ato-fhac-datasheet-rd1?assetguid=272e0b1a-a576-4173-8740-c1eb469efd79)明确列16AWG、32V、20A标准款与IP67保护盖，可装本BOM1–15A ATO保险；价格仍为预算待报价，不冒称成交。电池正极首段应裁短并按合规端接，使保险距端子≤100mm；保险曲线/PCM协调仍未资格。此改正不改变canonical质量lump或固件配置。

