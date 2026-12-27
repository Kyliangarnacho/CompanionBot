# V1 Balance Plant Feasibility & Hardware Design Closure — HOLD

**结论：HOLD。当前构型不能正式采购、加工或接线放行；DESIGN_READY=false，HARDWARE_VERIFIED=false。** 本轮完成有限设计审查与实验，未完成目标中的制造设计放行。唯一首要阻断是**直接挂轮的径向负载超过37D厂商实用建议，且没有已经闭合的独立承载结构**。下文另列控制范围、电气及制造缺口，不把它们藏在“待实物验证”中。

空载4.5607kg，额定载荷0.25kg时4.8107kg，平均每轮接地静载2.280/2.405kgf；扣除各轮自身0.03kg后，平均轴反力为2.250/2.375kgf。[Pololu官方FAQ](https://www.pololu.com/product/4753/faqs)表示37D尚未详细表征径向/轴向承载，其实用建议约1–1.5kgf/台，超过时应解耦外载。即使用其1.5kgf上沿，额定平均轴静载也高约58%，尚未计冲击；考虑横向重心偏置的最大轴反力约23.709N，高约61%。这是设计拒绝依据，不是宣称已经测出轴承破坏或寿命。

动力学给出了更明确的答案：**预算plant在中心载荷的名义条件下可以被独立硬件K稳定控制，但全注册参数范围没有通过。** 不能说“这台实物必然站不起来”，也不能说“仿真不倒所以可以采购”。

## 七项资格判定

| 要求 | 本轮结论与证据 |
|---|---|
| 电机及机械结构能承载目标载荷吗 | **当前直接挂轮结构拒绝**；有限独立轴承方案未放行。[机械审查](design_closure/mechanical/audit.md)、[载荷计算](design_closure/mechanical/load_calculations.json) |
| 新plant有可行自平衡控制器吗 | **名义中心载荷有条件可行，全范围资格未通过**；修正版额定97/120，压力5/10。[动力学审查](design_closure/dynamics/audit.md) |
| 驱动硬件电流保护合格吗 | **G2不合格**；DRV8874有限替换有静态阈值设计，尚非已放行替换。[电气审查](design_closure/electrical/audit.md) |
| 电源、制动、急停设计闭合吗 | **否**；泄放SOA、5V保护窗口、USB/风扇预算及部分单线故障仍缺口 |
| BOM可以正式采购吗 | **否**；[唯一BOM](BOM.csv)每行明确HOLD，旧价格只是历史观察/预算 |
| 机械和线束可直接制造装配吗 | **否**；已输出真实可编辑CAD/DXF/STEP及电气网表，但缺少的安装接口/腔位仍显式HOLD |
| 什么必须等实体 | 装配质量/CoM/惯量、轮胎半径/摩擦、R/Kt/Ke/L/转子惯量/温升、限流波形、供电启动/反灌、继电器开断、传感时延/极性/WCET、负载与支架上平衡；均未实测 |

[qualification.json](qualification.json)是放行状态唯一机器来源；[hardware_parameters.json](hardware_parameters.json)保留既有RC0物理预算并增加关闭审查索引。原默认G2/HAL仍描述RC0，4035是明确的替换设计分支，未静默安装或激活。候选参数文件只作离线研究，不赋予physical arm权限。

## 动力学根因、一次综合及唯一修正

首先读取旧修正轴模型、完整六条NPZ轨迹、参数副本、原MJCF、冻结K/状态顺序/输入单位、C99 estimator/feedback/yaw/allocator、安全执行链和板级电压模型。旧六例全部保留在[原始结果](results/dynamics_corrected_axes/)，首次轴映射错误的一轮也保留。旧六例在约0.252–0.730s首次超过45°，使用理想转矩，不能据此单独判断电机不足。

原K为`[-2.960185,-4.940195,-8.661980,-0.492105]`，状态为`[p,v,theta-nominal,theta_dot]`，C99返回`-K*x`，输入为两轮转矩之和Nm。完整预算plant配原K具有约`+14.079±16.093j /s`闭环不稳定极点，证明增益与plant失配，不能仅归因于质量倍增。新模型用右手旋转矩阵变换完整惯量张量，保留交叉项/横向CoM，并修正旧派生模型把载荷放在0.30m、而canonical为0.245m的问题；加入实际底板接触和离地间隙，约9.16°底板角即可触地。MuJoCo投影质量矩阵与解析矩阵误差约1.64e-11。[模型与历史审查](design_closure/dynamics/campaign_r1_run/historical_audit.json)

使用原有Q/R、SciPy ZOH/DARE，仅一次综合，得到独立硬件版本：

`K = [-4.764401319, -5.047779496, -18.523698018, -2.017111007]`

[原综合参数](design_closure/dynamics/campaign_r1_run/hardware_control_r1.json)与[唯一修正版](design_closure/dynamics/campaign_r1_correction/hardware_control_r1.json)分别保存。冻结K、控制源码、baseline MJCF、Q/R、allocator上限0.63Nm/轮均未改。使用同一C99估计、LQR、Yaw PD、allocator与板级电压函数；未增加生产控制器或恢复Q actuator。

[预注册矩阵](design_closure/dynamics/preregistration.json)固定每例8s、1ms physics/2ms control；0/±2/±5°×0/0.25kg，12个名义/参数敏感性profile共120例；1kg仅名义与组合逆境共10例压力研究。范围包含11.8V低供电、R比例0.85–1.3、效率0.55–0.8、Ke比例0.9–1.1、质量+15%/惯量+30%/CoM高度+10%、摩擦0.4、IMU噪声/偏置及4ms延迟、L和转子反射惯量假设、载荷前后30mm、DRV8874最低trip假设。**这些是工程敏感性边界，不是厂商保证公差，也不是对连续不确定集合的鲁棒证明。**

| 版本 | 额定通过 | 1kg压力通过 | 结果 |
|---|---:|---:|---|
| 一次主综合，原命令I0补偿 | 18/120 | 2/10 | 名义10例均未满足原settling bands，低速振荡 |
| 唯一修正：仅命令I0补偿0.2→0A | 97/120 | 5/10 | 名义中心载荷10/10通过；全范围仍失败 |

第一轮发现`sign(speed)*I0`在量化速度跨零时引入约0.873V的正负跳变（单侧补偿约0.436V）。唯一修正只禁用未经辨识的命令库仑补偿，**真实plant仍保留I0=0.2A对应的摩擦**；K、Q/R、物理参数及矩阵不变。[修正注册](design_closure/dynamics/finite_correction_registration.json)与两轮成功失败结果全部保存，未继续搜索。

修正版名义额定场景峰值速度约0.244m/s、归档采样峰值绕组电流约1.313A、最长命令饱和36ms。260例均finite，未触底或超过45°，但“不倒”不是完整通过。修正版23个额定失败包括转子惯量上界3例、组合逆境10例，以及偏载10例。偏载10例在接近零末速度时稳定于不同物理平衡姿态，但超过原固定nominal±0.5°门槛；**这不等于动态失稳**。事后静态平衡残差单独计算，不改变原pass/fail，不向控制器输入payload或theta_eq。组合逆境含持续饱和与settling不足，不能掩盖。

执行器有实际R/Ke/效率、电流动态、电压上限及速度影响；软件1.375A目标没有被伪装成实际硬限流。4035的1.1A硬trip profile是排除未知开关overshoot的条件假设；其提案软件电流目标与原默认不同，**本实验未认证完整4035执行链**。物理电流每1ms更新而归档每2ms，峰值/RMS只覆盖归档采样，不提供PWM或遗漏physics tick瞬态上界。逐轮RMS独立复算没有改变分类，修正版最大单轮RMS约0.273A；电流热筛选也不是厂家连续热额定或实测温升。预算惯量、电感、转子惯量及齿隙/轮胎等仍须实体辨识。用完一次综合与一次修正后，本轮停止控制更改。

完整trace、每例MJCF、输入副本、K、来源SHA、日志及独立C99重放位于[动力学目录](design_closure/dynamics/)。1,039,900个控制tick由新编译C99库重放，最大绝对差0；这证明软件执行一致性，不证明物理模型正确。[重放结果](design_closure/dynamics/verification/verification.json)

## 机械承载与制造资料

只评估A直接安装和B独立轴承同轴轮轴。A因厂商载荷建议越界拒绝。B具体评估各电机内移20mm、NBK MOM-15-6-6联轴器、两SKF626轴承及现有轮毂的串联堆叠；双电机尾部只剩9.8mm间隙，轮中心计算需到±125.8mm，与现有±110mm不符，单侧短缺15.8mm。SKF额定能力可以支持进一步结构设计，但不能补齐轴肩、紧固、对中、轮盘和整体安装。**只拒绝这个实际堆叠，不宣称所有独立支撑架构都不可能**；不再增加第三路线。

厂商图还揭示7mm输出轴偏心，以及6mm凸台/16mm自由轴段的基准区别；旧`output_face_y=±95mm`不能直接转为加工基准。轮毂官方厚9.2mm，原12mm描述已在BOM纠正。轴的圆截面应力估计没有替代齿箱轴承、D平面疲劳、轮盘承载或寿命评级。[未知接口清单](design_closure/mechanical/unknown_interfaces.csv)

已生成四块280×190×3mm自有参数板件，各有DXF、STEP、孔表和尺寸PDF，另有四板装配STEP；可由[设计参数](design_closure/mechanical/design_parameters.json)及仓库`tools/hardware/closure_mechanical.py`重建。独立重导入核验实体有效、DXF零审计错误、开孔后体积相符、四板互不相交。Pi等参考孔有明确HOLD；电机、轴承、LiDAR、D435、Nucleo、电池/电源、安全件、完整立柱螺钉与线缆安装**没有被伪造为完成**。实际文件状态见[逐文件放行表](design_closure/mechanical/release_manifest.json)。这些是可编辑的真实尺寸部分成果，**不是完整制造包**。

## 电气保护、供电、制动与线束

只比较G2#2992、DRV8874#4035与DRV8876#4036。G2低端chop无保证误差界而拒绝；4036持续能力不足现预算而拒绝。4035作为有限替换详细设计：PH/EN、3.3V/20kHz，局部PMODE接地；拆R2/R4、IMODE高阻以免正常chop触发原MCU fault，使用独立参考与精密电阻。静态trip名义1.199A，计入误差约1.119–1.289A。其CS约1.1205V/A、无G2的50mV偏移，原HAL标度不兼容，不能直接插入。开关blanking、真实L与温升等尚未证明动态峰值/电机保护闭环。[候选参数与改板要求](design_closure/electrical/candidate_parameters.json)

SLP真值表覆盖MCU复位、3.3V丢失、Pi断电、UART断开、急停及单线断开。**UART失联且MCU仍供电时，原C99 BRAKING→SAFE_HOLD可以继续平衡，SLP不必为0**；hard_disarmed是运动恢复屏障。Pi掉电使USB供电MCU失电时才是另一条失能路径。DRV8874接收端下拉可覆盖SLEEP断线；DIR断线仍可能在PWM高时向默认方向驱动，nFAULT开线被上拉掩盖，地断线可能反灌，不能声称全单故障安全。物理急停失能后车会倒。[完整真值表](design_closure/electrical/safety_truth_table.csv)

按0.6m/s及额定质量，仅平动+轮转动已有约0.871J；两个2200µF电容从14.6到16V名义只能接收约0.094J。若全部机械能进母线且无sink，忽略转子惯量的保守上界电压也约24.68V；未知转子惯量进一步增加能量。54组计算覆盖载荷、速度、制动时间与转子惯量假设，并另列倾倒势能。3778在16V/1.5Ω对应瞬时约171W/块，名称15W不提供这种波形的保证SOA；BMS满电拒收未有明确限值，不能计作dump load。[完整制动计算](design_closure/electrical/braking_energy.json)

保留MeanWell供电方向并评估TPS25947保护；官方USB-C电源只作非电池bench参照，没有引入第三种电源。MeanWell本身5.75–6.75V的OVP不足以保护Pi。具体TPS候选在5A最坏通态/线阻下仅约4.78V，且5.09V正常输入峰值高于最小OV trip约5.044V，保护窗口未闭合，因此拒绝作为已放行设计。USB1.6A还与风扇共享；现上界预算0.7+0.6+0.3+0.2=1.8A，启动峰值也未测。不能因converter10A就宣称Pi或USB可启动。

交付[可编辑连接级原理图](design_closure/electrical/power_safety.sch)、配套symbol库、[完整连接级网表](design_closure/electrical/power_safety.net)、JSON/CSV网表、[逐腔/端子/压接表](design_closure/electrical/connector_cavity_terminal_crimp.csv)和[电源端接表](design_closure/electrical/power_connector_schedule.csv)。原厂模块内部不是自行复刻；连接级73元件/70网/250端点已做XML/JSON往返一致性检查，**未做KiCad导入/ERC或电路仿真**。MicroFit端子/工具/剥线/拉力已有具体依据，但43020配对面方向、线长及部分端接资料仍HOLD；腔号逻辑分配不冒充已确认物理腔位。

## 上游判断、验证与成果保护

本轮Borrow/Adapt/Reject分别写在[动力学](design_closure/dynamics/audit.md)、[机械](design_closure/mechanical/audit.md)、[电气](design_closure/electrical/audit.md)，总索引沿用[upstream_decisions](upstream_decisions.md)。实际读取厂商图/数据表及MuJoCo、SciPy、锁定ST HAL/IMU实现，未只读README；未将第三方源码/CAD/派生mesh放入仓库。CadQuery/ezdxf等只安装在项目`.venv`，记录工具版本。

验证严格分开：

- 动力学260例完整执行和1,039,900tick C99离线重放；不是实体通过。
- 四板STEP/DXF导入、实体/体积/孔表与装配检查通过；没有完整整机干涉/强度/紧固件认证。
- 电气250端点与网表往返一致；没有ERC、SPICE或物理波形验证。
- 当前解释器为项目绝对路径`.venv/bin/python`、Python3.12.3，pip来自同一venv。针对预算/配置的10项pytest在原ROS overlay环境通过；首次未加载overlay的收集失败日志保留，没有换系统Python。
- 冻结配置、CubeG4锁定版本、板级工程生成检查及LSM6DSOX三文件SHA复核通过；默认sensor/controller资格仍0。header及派生MDK工程只更新来源/配置身份SHA；首次最终检查发现MDK仍有旧hash，原失败已保留，按既有生成器刷新后检查通过。中间机械/电气输入SHA与最终JSON因资格元数据不同，原始/中间/最终字节副本及物理字段一致性核验均在audit中；中间元数据副本事后恢复并精确匹配原记录SHA，未恢复或猜测任何实测数据。
- 本轮未改运行算法/HAL/ROS，不重跑整套机器人仿真。RC0既有701pytest/802colcon/33CTest等仅为历史记录；正式Agent/Nav2的25s readiness、pose0失败仍是软件阻断，未注pose、扩大timeout或重跑取绿。

开工已有大量用户修改，保留。1839个既有路径的SHA及精确旧报告/配置在[audit](design_closure/audit/)，最终允许变更路径、链接与文件核验见[验收审计](design_closure/audit/final_artifact_verification.json)。未采购、未烧录、未操作GUI、未commit/push。原始成功与失败均保留，未按“临时缓存”删除失败run。

## 修改文件、重要函数与复现

新增`tools/hardware/closure_dynamics.py`、`verify_closure_dynamics.py`、`closure_mechanical.py`、`closure_electrical.py`、`verify_design_closure.py`及本工程`design_closure/`全部证据。更新唯一BOM、canonical状态/审查索引、qualification、两份现有报告、hardware_design/upstream/验收计划/清单、CURRENT_STATE及HARDWARE_V1合同索引；自动更新默认header来源SHA及MDK派生配置身份，物理参数/K/gate不变。

| 函数/工具 | 输入→处理→输出 |
|---|---|
| `aggregate / make_model / linear_model` | 逐件质量/位置/包络→完整张量/坐标变换/载荷和底板接触→预算MJCF/解析模型 |
| `synthesize / run_case` | 单一名义plant、原Q/R、固定profile→ZOH/DARE、C99 sensor控制、电气plant→独立K、逐tick请求/分配/duty/模拟物理电流转矩及post-hoc轨迹 |
| `verify_closure_dynamics` | 保存sensor/请求/trace→新编译相同C99逐tick重放→差值与来源保护证据 |
| `closure_mechanical` | canonical预算+自有设计参数→CadQuery实体、DXF/PDF/孔表及载荷/净空计算→可编辑DRAFT和逐项HOLD |
| `closure_electrical` | 元件/模块pin及厂商参数→连接网、阈值/能量/故障推导→原理图、网表、逐腔表及明确缺口 |
| `verify_design_closure` | 开工SHA、最终资格/BOM/JSON/链接→内容与保护一致性检查→审计PASS或FAIL；不更改设计资格 |

复现命令及参数见各分项audit。动力学脚本拒绝覆盖已有会话；重放已有证据无需重新综合。所有脚本均为离线诊断/设计工具，唯一正式交互入口仍为`scripts/demo_stage8_interaction.py`。

## 偏差、剩余工作与交付位置

与目标的实质偏差是：**未得到可直接采购加工接线的完整设计，也未得到覆盖全部注册范围的控制资格**。有限研究已停止；不通过扩大轮距、删不利参数、修改偏载门槛、无限搜索K或增加器件栈来制造DESIGN_READY。

解除首要阻断需要受力解耦的具体可装配承载结构或厂商针对实际载荷/悬臂/寿命的书面依据，连同轮盘/轮毂及完整装配一起关闭；当前A/B均不能照图制造。随后仍须独立关闭电流保护、泄放SOA、5V/USB及线束接口、真实plant参数和控制裕量，不能以“解决首要项”自动放行其余项。

仓库是唯一演进源，沿用桌面`C:\Users\29603\Desktop\CompanionBot\stage report\V1_Hardware_Ready_Platform\`保存独立副本；交付是否实际完成及每份SHA以[report_delivery.json](design_closure/audit/report_delivery.json)为准。旧正本已精确归档在`design_closure/audit/prior_documents/`。没有设备之前，HARDWARE_VERIFIED始终false。
