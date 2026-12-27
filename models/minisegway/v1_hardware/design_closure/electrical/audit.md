# 电气设计闭环审查 / 2026-11-01 / HOLD

这是唯一 V1 报告的支撑设计记录，不是另一份最终报告。没有采购、上电、烧录、GUI 或运动操作。交付为连接级设计和可复算证据，**不能直接制造或接上 Pi/电机**。

## 有限决策与剩余边界

驱动仅研究三项：G2 #2992、DRV8874 #4035、DRV8876 #4036。G2 低端限流没有公开保证公差，拒绝把 10k 起点写成合格 3A 保护。#4036 载板室温开放空气持续 1.3A，小于原 1.375A 电流目标，拒绝作为本次替代。选 #4035 进入具体改板设计；仍需完成改板与电机的装配/波形/温升资格。本轮没有引入第四驱动或第二运动控制器。[Pololu G2](https://www.pololu.com/product/2992)、[DRV8874](https://www.pololu.com/product/4035)、[DRV8876](https://www.pololu.com/product/4036)提供载板接口、原理图与热条件。

电源只保留原 MeanWell SD-50A-5 一个 DC/DC 架构，评估 TI TPS259470L 作为保护路径。另读 LTC4365 文档后，没有采用该方案：反向输入保护不能直接证明任意有效输入条件下的输出反向电流阻断。没有继续扩展外置 MOS、PD 电源或新电源栈。具体 TPS 方案经公差计算未放行；其失败不是“没有实体”造成，而是公开规格下输入窗口已经重叠。

制动吸收仍有设计缺口：3778 没有适用本机的保证脉冲 SOA，转子惯量和 BMS 回灌接受界限也没有获得。保留 HOLD，不能要求用户到货后随意把电机接上去验证是否烧毁。

## DRV8874 具体电路及迁移合同

原厂 [0J1862 载板原理图](https://www.pololu.com/file/0J1862/drv887x-single-brushed-dc-motor-driver-carrier-schematic.pdf)的 R2=10k（SLEEP→VREF）、R3=2.49k（IPROPI/CS→GND）、R4=20k（IMODE→GND）。本候选每板：

1. 拆 R2，避免 SLEEP 电平改变限流参考；拆 R4，IMODE 维持板端悬空，禁止拉出线束。
2. PMODE 在板端焊至 GND。悬空会锁为独立半桥，内部限流会被禁用，绝不能当兼容模式。
3. R3 换已核对规格的 2.49kΩ、0.1% 电阻。外接 REF3318AIDBZR 的 DBZ 脚 1=IN/2=OUT/3=GND，IN 接 MCU 3.3V；OUT 经 3.40kΩ 到 VREF，VREF 本地 10.0kΩ 接 GND，两个分压电阻 0.1%。参考输出 1µF、输入 100nF 去耦；每板独立参考。
4. SLEEP 驱动器端 1kΩ 下拉；EN/PH 各驱动器端 10kΩ 下拉；U2 输入 REQ 在 U2 端 10kΩ 下拉。保留原 SN74LVC2G08 与急停 NC2 联锁。不得只把下拉放在线束另一端。

[TI DRV8874 SLVSF66A](https://www.ti.com/lit/ds/symlink/drv8874.pdf)表 6 给出 IMODE Hi-Z 为固定 off-time、短路 OCP 锁断、nFAULT 不因正常 chopping 拉低；原板默认 20k 模式会把正常 chopping 当 FAULT，不能原样沿用。固定 off-time 可支持满占空，仍受波形时序和散热限制。[REF33 SBOS392I](https://www.ti.com/lit/gpn/REF33)用于精密参考，不使用 MCU PWM/DAC 动态提升硬限流。

VREF=1.3432836V。采用规范表的 AIPROPI=450µA/A；数据表应用例出现 455，不混用。CS 标称增益=1.1205V/A，名义 trip=1.1988A。给定参考/分压合计 ±1% 设计预算、R3 ±0.1%、1–2A 区间镜像误差 ±6%，静态阈值区间为 1.11854–1.28939A。±1% 是待检验的整板参考预算，不能从单个参考初始精度直接当作整板已测保证；R3 端串扰、VREF 输入负载、焊接与温漂须纳入装配验收。

该静态上界低于原 1.375A 通用持续电流建议；硬 chopping 与 MCU 的 1.1A 电流目标独立。由于电机电感、换向和电流比较器最大时延没有得到完整界限，**它不是任意瞬时峰值的绝对上界**。1.1/0.6/1.6µs 是 blanking/deglitch/sense delay 的典型值，不能拿典型值证明最大 overshoot。短路保护、正常电流调节和电机热保护是三个不同边界。原厂 25% stall 建议也不是本电机在封闭底盘的认证连续热额定。

生产者为改板载板/校准配置，消费者为同一 G474 `board_io`；PA8/PA9 的 20kHz PWM、PB0/PB1 方向、PB10/PB11 enable、PC6/PC7 fault 可保持原分配。CS 的 50mV+40mV/A G2 公式必须使用独立驱动 profile 改为该标度；仍须保留有效采样窗口、NaN 和 actualNm unknown，不能冒充电流闭环或真实转矩。原固件默认 qualification/physical arm 禁用不因本候选解除。具体参数在 [candidate_parameters.json](candidate_parameters.json)。

## 失能、断线与安全权限

已读取真实 `firmware/boards/nucleo_g474re/board_io.c`、`board_math.c`、`firmware/app/app.c` 与 native `mcu.c`，没有凭流程图推断。板级禁能先清 CCR，再清 PB10/PB11；`actuator_ready` 包含校准、LQR、传感 age、板级 faults 和 PC8。实际转矩继续 NaN。UART/Pi任务失联由既有 C99 `takeover`→BRAKING→SAFE_HOLD 管理，`hard_disarmed` 是恢复运动屏障，**健康 MCU 可以继续平衡，不保证 SLP=0**。原候选 Nucleo 由 Pi USB 供电，整台 Pi 掉电若一起带掉 MCU，则适用 3.3V 失电行；不能凭空假设独立 MCU 供电。

[safety_truth_table.csv](safety_truth_table.csv)逐项列出正常、reset、完全失电、brownout、Pi/UART、急停、REQ/SLP/PWM/DIR/nFAULT/CS/interlock/ground 断线及 VREF 断线。以下边界不可隐藏：

- [U2 Ioff](https://www.ti.com/lit/ds/symlink/sn74lvc2g08.pdf)在 VCC=0 时使输出高阻，必须依靠接收端下拉；它不保证缓慢掉电途中所有电压的逻辑值。没有 BOR option-byte/掉电波形证据，brownout 保留 HOLD。
- 在 **3.3V 确为零** 的条件下，U2 最大 10µA Ioff 与 driver 输入最大 5µA 泄漏合计经 1k 仅约 15mV，低于 driver VIL=.8V。这个静态论证不证明整车掉电后 3.3V 必然为零：常供电 BUS_ADC 分压、CS、USB/逻辑保护结可能产生 phantom 电源，仍须完整掉电/回灌设计和波形审查。
- SLEEP 断线会由本地电阻拉低；PWM 断线是 brake；DIR 断线可能在 PWM 高时切向默认方向。FAULT 断线会被 MCU 上拉伪装为 healthy。地断线可回灌，状态 unknown。
- 急停的 NC1 断线圈链、NC2 清联锁；PC8 是反馈，不是断能执行者。继电器 socket 腔号、DC interrupt、触点焊接失效与二极管引入的释放延迟仍需设计/测试依据，没有宣称安全等级。
- 急停或本地失电会移除平衡转矩，整机会倾倒。机械接住/护罩须单独审查；软件 STOP 保持平衡与物理急停断能不可互换。

## 制动能量与满电拒收

[braking_energy.json](braking_energy.json)保存 54 个固定组合：0/.25/1kg、.4/.6/电机 12V 空载约 .9425m/s、.1/.5s 制动，以及每转子 J=0/1e-6/5e-6kgm² **敏感性假设**。厂家没有提供转子惯量，这三个值不是实测或已证明的不确定区间，不能据此写“覆盖全部硬件”。轮惯量沿用均匀实心轮预算；齿隙/轮毂/转子需实际补齐。

计算 E=½Mv²+2×½Jwheel(v/r)²+2×½Jrotor(Nv/r)²；另列整机倾倒中机身 COM 从当前离地高度下降至地面的重力能上界。功率用 E/t；任意能量进入母线作为保守包络，并非声称实际全部回灌。制动低边 slow-decay 会在电机/桥内耗能；主动减速和失能后体二极管又有不同回流路径。BMS 接受量未知时按零接受量审查。

额定载荷 .25kg、.6m/s、Jrotor=5e-6 敏感性点，直立制动约 3.094J；两个 2200µF 从 14.6V 升至 16V 仅能存约 .09425J。无吸收时理想电容模型升至约 40.24V；这说明现有电容不能代替吸收器，**不预测实际会达到该电压**，实际可能先损坏或被其他寄生通路限制。额外 1kg 只列压力研究。

JSON 同时列出全部能量集中在单个驱动 2200µF、以及其 -20% 电容量的更不利结果，不能默认两块反接保护后的 VM 电容任何状态都平均分担。K1 闭合时回灌还可能抵达 distribution/SD50 输入；其 18V 上界也依赖可靠吸收器，不只是驱动桥的绝对耐压问题。

[3778 原厂](https://www.pololu.com/product/3778)对允许偶发短脉冲和持续过压破坏有明确限制；16V/1.5Ω 对应每板 170.7W 的瞬时电阻功率，不等于“15W”持续额定或本波形 SOA。两板各接独立驱动侧 VM/GND，急停开 K1 后仍在驱动侧，但不能把 VM 跨板短接来补回流。没有电阻脉冲曲线、MOS 线性 SOA 和故障重复频率，保留 HOLD。尚无证据许可连续下坡、满电反复制动或将 TVS 的短脉冲瓦数直接折成任意焦耳。

## Pi5 供电的定量拒绝条件

[MeanWell 2024-11-22 规格](https://www.meanwell.com/Upload/PDF/SD-50/SD-50-SPEC.PDF)的自身 OVP 太高，不能作为 Pi5 的最终过压保护。读 [TPS25947 RevC](https://www.ti.com/lit/ds/symlink/tps25947.pdf)和 [EVM 实际原理图/布局/BOM](https://www.ti.com/lit/ug/slvuc01/slvuc01.pdf)后，生成明确 5A Pi 独立支路：保险、TPS259470L、OV/UV 分压、ILM、dVdt、电容；sensor branch 分开。该 IC 提供真实反向电流阻断，GPIO 与 USB-C 不能并接。

32.7k/10k、0.1% OVP 分压给出静态 trip 5.04368–5.23022V。5.03V 目标加 .01V 校准误差、原模块 .1Vpp ripple，正常峰值 5.09V 已超过最低 trip。最坏热态 RON=.045Ω，5A 再加线束接触 .005Ω 预算，Pi 端只有 4.78V；这没有给出启动、负载阶跃与峰值电流的完整余量。**该具体保护路径 REJECT_AS_RELEASED，不能现场放宽 OVP 得到通过。** 本轮未无限搜索第三种电源模块或调滤波参数。

[Pi 官方供电/USB 合同](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html)和 [USB PD 白皮书](https://pip-assets.raspberrypi.com/categories/685-app-notes-guides-whitepapers/documents/RP-009856-WP-1-USB%20Power%20delivery%20on%20Raspberry%20Pi%205.pdf)区分了 5A 检测和 GPIO 供电；GPIO 接上 10A DC/DC 不会自动完成 PD。无 PD/已验证 override 时下游预算仅 .6A。D435 .7A、A1 .6A、Nucleo .3A 合计 1.6A，风扇 .2A 还共享同一预算；当前合计 1.8A。A1/Nucleo 是预算，非实测峰值。[D400 原厂功耗表](https://www.intelrealsense.com/wp-content/uploads/2022/03/Intel-RealSense-D400-Series-Datasheet-March-2022.pdf)用于 D435 保守包络，不借别的模式平均功耗保证 USB 启动。原总 34W 预算没有分清 Pi 本体和下游是否重复，当前 34.68W 是保守包络，不能变成已验证负载。

需要明确完成一个实际无回灌的 USB 供电路径、正确的电压窗口/启动保护和整车峰值预算后再接 Pi。当前不把 powered hub、切线 USB 或 force 参数偷偷加入已放行 BOM。

## 连接器、网表和制造状态

[connector_cavity_terminal_crimp.csv](connector_cavity_terminal_crimp.csv)给出 5 对连接器 40 个腔位的逐项设计分配，NC 腔不装端子；实际使用 29 对端子。24AWG 需同时满足 1.42–1.85mm 绝缘外径，不能只凭 AWG 接受任意硅胶线。[Molex ATS-638190000 RevG](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/applicationtoolingspecificationpdf/638/63819/ATS-638190000-001.pdf)给出 43030-0007/43031-0007、63819-0000 22–24 腔、strip2.54–2.92mm、24AWG 最小拉力 22.2N。压接高度是参考，必须用规定线材与抽样拉力确认，不能拿通用钳或外观代替。

已成功读 [430250000-SD 共用 receptacle 图](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/430/43025/430250400_sd.pdf)，明确 6/8/10 腔、43030 socket、锁止与第一腔标记；[43020 共用 plug 图](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/430/43020/430200601_sd.pdf?inline=)的文字/部分视觉描述可读，但不能据不完整提取推断每一腔的面对面镜像。插头 face 与端子朝向图、固定路线长度、继电器座端子原图仍 HOLD。指定厂家 circuit 数字，不凭“看起来左上”猜测腔号。

[Anderson 官方标准件](https://www.andersonpower.com/content/dam/app/ecommerce/product-pdfs/DS-PP1545.pdf)明确标准红壳 1327、黑壳 1327G6；1331 是 12–16AWG 接触件。原 1330G4 是黑色装配件 SKU，不应同时被写成裸 housing 再重复买 contact。工具按 [CAT-PPMP](https://www.andersonpower.com/content/dam/app/ecommerce/product-pdfs/CAT-PPMP.pdf)的 1309G2/G8；电源为 16AWG，信号 MicroFit 不承载 16AWG 电机电流。5 对 mated power connections 需每对两端各红/黑壳及触点，数量见 BOM_delta，配对极性/电池原插头/线长仍未释放。

[power_safety.sch](power_safety.sch)和 [power_safety-cache.lib](power_safety-cache.lib)是自有符号的可编辑 KiCad legacy 原理图，逐脚 net label 连通；[power_safety.net](power_safety.net)是 XML 网表，[connection_design.json](connection_design.json)为生成源，[net_connections.csv](net_connections.csv)方便逐端核查。模块引脚使用原板端子名称；未知 socket 没有伪造脚号。包含电源、急停自保持、双 AND、驱动、ADC、encoder level shifting、IMU 与 USB。**仍是连接级设计，未用 KiCad 导入/ERC、未完成 PCB layout/热与寄生验证，不能称为完整放行制造网表。** 器件和腔位的缺项由 release 字段显式保留。

## 上游 Borrow / Adapt / Reject

| 实际读取对象 | 决策 |
|---|---|
| Pololu G2 原理图/CS/低限流文档 | Borrow 引脚、H桥真值与回流语义；Reject 未规定低端公差的 10k→3A 资格。 |
| Pololu 4035 原理图 0J1862，TI DRV8874 表6和 current regulation 实现说明 | Borrow 成熟桥/比较器与 mode；Adapt 上述 R2/R3/R4/PMODE/VREF；Reject 直接沿用默认 IMODE 和 G2 CS 标度。 |
| Pololu 4036 功耗/热条件与 TI DRV8876 | Reject 较低持续载板能力，不进入第四候选。 |
| TI REF33 应用/布局、SN74LVC2G08/SN74LVC14A pin tables | Borrow 固定参考、已发布 level/漏电界限；Adapt 接收端下拉；Reject 把 Ioff 当主动低态和全电源斜坡保证。 |
| TPS25947EVM Fig3-1、布局、BOM；器件 RevC 公差/反向电流段 | Borrow back-to-back FET、分压/ILM/启动保护；Adapt 5V 窗口；Reject 目前具体分压与 SD50 ripple 配合，未照搬12V EVM阈值。 |
| LTC4365 RevB 的 back-to-back MOS 应用 | Reject 把反接保护直接当 true reverse-current blocking；无新增采用方案。 |
| 本地 STM32CubeG4 锁定 HAL `HAL_TIM_PWM_Start`/`HAL_GPIO_WritePin`，native mcu/app/board实现 | Borrow 既有寄存器驱动和 safety；读到 PWM Start 会使能 MOE/CEN、GPIO reset写BRR，所以保留先CCR0/SLP0的板级顺序；Reject 将 heartbeat timeout 等同断能。 |
| Molex 两系列实际尺寸/端子图与工具 ATS；Anderson真实catalog | Borrow 正确 housing/contact/tool/压接；Adapt 自有逐腔信号分配；Reject 未见 face 的镜像和通用家族采购项。 |

STM32CubeG4=v1.6.1 / 1e6984e6cdeb9e5c01f5badbfd18e5cf4345d02f；HAL submodule=d69997c6dcdc2d672afae31fee03713fb033c4a8，以原 `firmware/upstream.lock.json` 为事实源。没有把第三方源码/厂商 CAD 复制入仓。官方资料按版本/修订记录审查，不声称浮动网页是本地部署版本。

## 实际验证、修改文件与停止条件

解释器为本工程 `.venv/bin/python`，解析到 `/usr/bin/python3.12`，Python3.12.3，pip24.0 归属本工程 `.venv/lib/python3.12/site-packages/pip`。运行 `.venv/bin/python tools/hardware/closure_electrical.py`，54 组能量计算和 JSON/XML/CSV/原理图一致性实际完成；结果在 [verification.json](verification.json)。这只是数值与连接数据一致性，不是 SPICE、KiCad ERC 或实物通过。

本分工仅新增 `tools/hardware/closure_electrical.py` 与此电气目录，不改原报告、主 BOM、canonical JSON 或固件默认资格；主任务另行集成。旧成功/失败均未覆盖。直接脚本下载厂商 PDF 因现有代理连接失败，仅使用只读 web 内容；没有绕过网络限制或 GUI。

停止扩候选，保持 HOLD。下一步有信息增益的最小证据为：完成机械方案后固定质量/速度；取得转子惯量和 shunt 波形 SOA 或正式设计额定泄放电路；在公开保证窗口内完成 5V/USB 保护；补原厂 face/socket 图并定路线；之后由用户在限流假负载夹具验证改板 trip/overshoot、掉电/回灌、热与接线。设计缺项应先消除，不能让实体测试代替未设计的保护。
