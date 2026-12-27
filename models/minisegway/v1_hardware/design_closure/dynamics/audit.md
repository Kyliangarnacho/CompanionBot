# V1 hardware plant：有限动力学审查与控制结论

日期：2026-11-01。结论：**HOLD，完整不确定性矩阵未通过；没有硬件合格控制器**。额定中心载荷的预算 plant 已证明存在可恢复五种初始倾角的条件性控制候选，不能再把上一轮 6/6 跌倒解释为“4.56kg 必然无法平衡”。没有实体，`HARDWARE_VERIFIED=false`。本文件为本工程技术证据，唯一最终报告仍由父目录维护。

## 输入、冻结及真实数据审查

已阅读根 AGENTS/CURRENT_STATE、上一轮 final_report/hardware_design/upstream_decisions、硬件 JSON/budget、冻结 MJCF/reduced TWIP/LQR Q/R、firmware/generated/frozen_config、app.c、board_io.c、board_math.c，以及 C99 control/estimator 与 Python native binding。正式权限、500Hz control、1ms physics、Q actuator OFF 不变；固件物理输出资格保持 0。

`campaign_r1_run/historical_audit.json` 列出 `results/dynamics_corrected_axes/` 的全部 11 个文件、大小和 SHA256，并完整读取六个 NPZ、两份 MJCF、参数副本和 summary；原 PNG 已查看。原数据没有覆盖。六条完整轨迹初次越过 45° 的时间分别：空载 0/2/5° 为 0.730/0.630/0.534s，1kg 为 0.640/0.526/0.252s。跌倒后的数米行程/近180°姿态不具有真实底盘安全含义。

真实质量预算：body=4.5007kg、双轮=0.0600kg、空载合计=4.5607kg；body COM(ROS)=[−0.001027618, −0.002066345, 0.102751239]m。由相同组件均匀盒模型与平行轴定理恢复完整 ROS tensor：

```
[[ .0499654591,  .0004970568, -.0007517495],
 [ .0004970568,  .0612814778,  .0005109135],
 [-.0007517495,  .0005109135,  .0330645799]] kg m²
```

这仍是包络预算，非厂家 CAD 或实测惯量。机械审查发现的 motor face/boss/偏心及未完成独立轮轴结构没有伪装成已确定新布局；由预注册 +15%质量/+30%惯量/+10%COM高度作敏感性研究，不能替代结构确定后的重算。

数值模型坐标为 +X 轮轴、−Y 前向、+Z 上；采用右手矩阵 `R=[[0,1,0],[-1,0,0],[0,0,1]]`，`COM_model=R COM_ROS`、`I_model=R I_ROS Rᵀ`。旧 frozen 文本把 +X 称“right”与此右手/前向定义有命名歧义；本轮保留其数值 hinge/torque/gyro 语义，不能据模型轮名宣称实体左右接线极性已标定。正轮端转矩绕 +X，滚动沿 −Y，正 pitch 是前倾；控制输入为两轮转矩和，状态顺序 p/v/theta_error/theta_dot，C99 返回 `−Kx`。原左右电机极性、encoder极性仍须实体确认。

上一轮修正后的 Ixx/Iyy 交换本身正确，但仍有模型遗漏：只给 diagonal 舍弃 cross inertia、横向 COM 清零，payload 高度 .300m 与 canonical .245m 不符，车体接触全部禁用。新派生 MJCF 修复这些问题，并加入 280×190×3mm、z=−21.5mm 的真实底板 collision。记录底板四角最小离地间隙和 roll；接触或间隙≤0.5mm即失败，不等到45°。260例均未触底；原45°历史结果仍保留。

静态空载 nominal pitch=0.010000694rad。载荷实际静态平衡姿态只在独立 evaluator 中由质量预算计算，绝不进入 controller/estimator。初始释放没有用 oracle 姿态 warm-start，也没有制造“直立IMU”；与旧试验一样首帧是释放后的动态加速度，原0°首帧估计约−0.005rad，这个启动误差被保留。

## 根因区分

标准二维 TWIP 使用 `q=[p,theta]`，wheel absolute speed=p_dot/r，relative speed=p_dot/r−theta_dot：

```
M = [[m+2mw+2Iw/r², m*h], [m*h, Icom_pitch+m*h²]]
M q_ddot = [u/r, −u] + [0, m*g*h*theta]
```

此处 h 是 COM 前后与高度合成长度；nominal pitch 把该矢量竖直。由完整 MuJoCo `qM` 和相同速度投影 J 独立检查 `Jᵀ M_full J`，最大差 **1.64115e−11kg m²**；cross inertia/横向 COM 完整保留在三维仿真中。

旧 K=[−2.960185,−4.940195,−8.661980,−0.492105] 在新预算 plant 的理想真状态闭环已有 **+14.079±16.093j/s** 不稳定极点。原冻结 plant 的 B_theta 约−1314.45rad/s²/Nm，而新 plant 约−52.06，pitch 动态/输入耦合发生实质变化。因此原六例核心原因是原 K 与新 plant 不匹配；模型遗漏/首帧误差会影响具体轨迹，但不能消除空载已有的不稳定极点。旧轨迹的饱和发生在发散过程中，不能据此单独判定电机能力不足。

## 一次综合、一次有限修正

预注册文件 `preregistration.json` 先于主综合/试验写入；不搜索 Q/R/场景。沿现有 `fixed_lqr.design_from_files` 的 ZOH + SciPy DARE 流程，保持原 Bryson Q/R：Qdiag=[16,1,131.312254,0.25]，R=.6298815823，dt=.002s。仅一次主综合得到：

```
K_hardware_r1 = [−4.764401319, −5.047779496, −18.523698018, −2.017111007]
```

DARE 残差范数1.376e−10；理想转矩闭环离散极点 .94742664±.01143038j、.99769944±.00200106j。此为局部理想模型证据，不是含电气/接触/噪声延迟的硬件稳定裕量认证。

第一轮 `campaign_r1_run/` 使用现 C99 电压前馈的 I0=.2A 命令补偿：额定18/120、压力2/10通过；名义中心额定0/10通过严格settling，但10/10保持站立并恢复大扰动。低速 PLL 符号过零时，`sign(speed)*I0` 带来约 **0.8727V** 的前馈跳变，产生持续低速极限环。

`finite_correction_registration.json` 在复验前固定唯一修正：**仅把命令路径 cb_voltage_model 的 no_load_current 参数 .2→0，关闭未经标定的库仑前馈**；物理 motor I0=.2A、joint frictionloss=Kt_actual*.2、所有 plant 参数和 K/Q/R/场景不变。两轮 `parameters_input.json` 逐字一致。该修正不是把真实电机空载电流改成0。完整矩阵复验后停止，没有第二次 gain 综合，也没有再修改参数取绿。

最终独立控制候选为 `campaign_r1_correction/hardware_control_r1.json`，显式记录物理 I0=.2 与命令补偿0，`deployment_enabled=false`。没有改 firmware frozen K，也没有选择实体输出配置。

## 电机、电气、噪声与有限范围

厂家 #4753 12V/200rpm/I0=.2A、外推 stall5.5A/2.0594Nm。R=12/5.5=2.18182ohm；Ke=(12−R*.2)/(200rpm)=.552123V s/rad；有效 wheel Kt=stall_torque/(5.5−.2)=.388565Nm/A，**已包含减速器损耗，不能再乘一次 nominal效率**。比值 Kt/Ke=.703766 是能量一致的有效输出系数，非实测效率。物理模型为 `L di/dt=V−Ri−Ke*omega_relative`，每1ms用当前速度下的精确一阶电流更新；输出 `Kt_actual*i`、关节库仑摩擦与damping分别计算。controller速度只来自 C99 encoder PLL；真实 joint speed 仅由物理 plant 产生 back EMF。

控制/分配由现 C99 estimator、feedback、yaw PD(.55/.2) 和 allocator执行。每轮 software torque limit=.63Nm，电压模型目标电流1.375A、平均电机电压≤min(bus,12V)。**software current target不等于实际硬件限流**。G2默认30A仅作为物理模型极远cap，R偏差时实际峰流可达1.5195A，日志如实保留。DRV8874_min_trip角落采用电气审查的保守1.1A硬chop假设；未模拟开关纹波/blanking overshoot，不是驱动实体资格。该profile仍使用原1.375A软件命令目标，**不是电气候选4035的软件目标1.1A方案**；这里只证明条件下硬chop下界的动力学敏感性，不能宣称新驱动方案已完成控制资格。

预先固定12 profiles：nominal；11.8V低供电；R×1.30/Ke×1.10/转矩效率系数.55；R×.85/Ke×.9/系数.8；质量×1.15/惯量×1.30/COM高度×1.10；每轮reflected armature .003kgm²；轮胎μ=.4；4ms延迟+IMU accelσ=.03m/s²、gyroσ=.003rad/s、bias=.002rad/s和L=3mH；载荷前/后30mm；DRV8874条件硬chop1.1A；上述不利项组合。默认bus12.8V、μ1、L1mH、armature0。Kt与Ke组合后的有效Kt/Ke约.50.. .889，未出现能量效率>1的模型。

这些是**工程敏感性边界，不是厂家容差或完整连续区间覆盖**。电池最高14.6V由电气预算审查；平均电压cap12V后稳态电机包络等价，未在本动力学矩阵单列14.6V transient。预注册备注曾列L=.5..3mH，但实际固定profile只测试1与3mH，**.5mH端点未覆盖**；不把备注当已测。Rotor inertia、L、齿隙、Kt/R/Ke温度分布及实测摩擦没有公开保证，因此仿真不能证明未知真实电机必然落入上述范围。无PWM开关级瞬态、无齿隙、无电池BMS/母线动态；这些由未闭合实物/电气边界保留。

## 固定验收与结果

初始物理pitch=0/−2/+2/−5/+5°，额定载荷0/.25kg；12profile共120例。额外1kg仅nominal与combined各5例，明确为压力而非额定。每例8s，physics1ms/control2ms；固定seed20261101。通过要求：有限数值、无跌倒/触底/固件.5rad倾倒门越界；末.5s内相对原固定nominal pitch≤.5°、pitch rate≤2°/s、true speed≤.03m/s；全过程speed≤.6m/s，连续命令饱和<.1s，8s RMS current≤1.375A。电流/转矩trace以500Hz记录，物理电流每1ms更新；未保存奇数physics tick、没有PWM开关纹波。峰值和RMS均是归档采样模型指标，不能作为真实瞬态峰值上界。RMS电流仅热筛选，不能替代厂家连续额定/实体温升。

| profile | 原I0前馈：额定通过 | 唯一修正：额定通过 |
|---|---:|---:|
| nominal | 0/10 | 10/10 |
| low_supply | 0/10 | 10/10 |
| hot_low_efficiency | 0/10 | 10/10 |
| cold_high_torque | 0/10 | 10/10 |
| mass_inertia_high | 0/10 | 10/10 |
| rotor_inertia_high | 10/10 | 7/10 |
| low_friction | 0/10 | 10/10 |
| delayed_noisy | 0/10 | 10/10 |
| payload_front | 0/10 | 5/10 |
| payload_rear | 0/10 | 5/10 |
| drv8874_min_trip | 1/10 | 10/10 |
| combined_adverse | 7/10 | 0/10 |
| **总计** | **18/120** | **97/120** |

压力：原2/10→修正5/10，修正nominal5/5、combined0/5。**所有260例均未触底或越过45°；严格失败仍全部保留，不能把“不倒”当通过。**

修正后名义额定10/10：最大速度 .24431m/s，最大峰流1.31273A（单例峰值，非8s持续），最长命令饱和36ms；中心.25kg/+5°末.5s相对实际平衡点峰误差 .0132°、峰rate .286°/s、峰speed .00142m/s。确有真实电压/电流受限的仿真恢复能力，无理想无限转矩。

额定失败23例：rotor upper3例、前/后偏载10例、combined10例。偏载10例稳定在约−.31°/1.33°，这是正确的物理静态平衡姿态，末速度接近0；它们失败于原固定nominal±.5°指标，**不能称为动态失稳或承载能力不足**。`verification/posthoc_equilibria.json` 独立计算实际theta_eq残差说明此区别，但不改变原pass_all、更不输入控制器。真正动态margin未证仍由rotor/combined13例支撑，组合载荷.25kg/+5°末.5s实际平衡残差1.262°、峰rate7.606°/s、speed.1124m/s；组合−5°持续命令饱和最长146ms超过原100ms门槛。

三维roll全过程最大约.0018°（不同case/profile），双轮接地约束下未观察到横向倾倒；这不证明输出轴径向承载资格。

结论：**名义预算plant可以在合理有限电机模型下站起并恢复0/.25kg五倾角；现有限控制候选没有通过全部未知参数范围，不能作为实体平衡的已合格控制器。** 此结果不能推出任何控制器都不可能，但按本轮一次综合/一次修正停止规则，当前控制/执行候选不放行，不再搜索。机械直接承载被原厂FAQ的独立负证据拒绝，另见机械审查。

## 独立验证、复现及接口

环境核对：绝对路径 `/home/kylian/projects/CompanionBot/.venv/bin/python`、Python3.12.3；pip24.0来自同venv；MuJoCo3.2.0、SciPy1.14.1。未安装新依赖、未改解释器。所有MuJoCo运行chdir至本次output目录，warning写本次目录；已有根MUJOCO_LOG.TXT未触碰。

`verify_closure_dynamics.py` 另用当前仓库 control.c/estimator.c/mcu.c/wire.c 重新构建独立host动态库，对260个NPZ全部sensor stream重放 **1,039,900 control ticks**，p/v/theta/theta_dot/反馈与归档逐值最大误差 **0.0**；全部finite。原冻结MJCF/JSON、生产C源码、被测installed native库SHA一致（campaign工具只为唯一修正扩CLI而变化，其前后SHA均保留）。两轮physical input、K/Q/R一致性断言通过。完整结果 `verification/verification.json`。原run的rms_current_a曾把双轮平方合并平均；独立post-hoc重新计算每轮RMS和max，写入posthoc_equilibria.json并检查热筛选分类，原summary不修改。两轮按单轮最大RMS重算的热筛选分类变化均为0；修正轮最大单轮RMS=0.272786A。两个session均保存与原manifest SHA逐字匹配的closure_dynamics_executed.py实际运行代码快照；第一轮源码由唯一已知CLI/修正支持变更逆向恢复后校验SHA完全相等，第二轮是运行时原样副本。

核心函数：

- `aggregate(parameters)`：组件质量/坐标/包络→完整COM与平行轴tensor→body mass/COM/tensor。
- `make_model(parameters,profile,payload)`：预算和预注册扰动→RH惯量变换/额定载荷真实位置/底板接触/物理motor关节→完整派生MJCF。
- `linear_model/synthesize`：未加载预算→TWIP质量/输入方程、原Q/R ZOH/DARE、独立MuJoCo投影→独立K与极点/残差；只首次调用一次。
- `run_case`：模拟生成IMU/counts→现C99估计/feedback/yaw/allocator/board voltage model→物理R/L/Ke/Kt current/torque→独立post-hoc轨迹和固定门槛结果；controller不接触payload/pose/actualtheta_eq。
- `verify_closure_dynamics.main`：260份归档sensor数据→新编当前C源码全量重放/源SHA与两轮一致性检查→JSON验证、post-hoc equilibrium诊断和PNG。

复现命令（输出目录必须新建；工具拒绝覆盖已存在目录）：

```
.venv/bin/python tools/hardware/closure_dynamics.py --output-dir <new_project_session>
.venv/bin/python tools/hardware/closure_dynamics.py --output-dir <new_correction_session> --reuse-control <first_session>/hardware_control_r1.json --disable-unidentified-friction-feedforward
.venv/bin/python tools/hardware/verify_closure_dynamics.py
```

最初一次工具启动因MuJoCo3.2.0无set_mjcb_warning API而在任何模型/综合前退出，记录campaign_r1_console.log；改用set_mju_user_warning并chdir定向日志后才开始唯一综合。没有丢失任何plant失败结果。重复的summary_partial在与最终cases逐项完全相等后清理；空的启动目录已核Owner清理，错误日志保留。

## 上游 Borrow / Adapt / Reject

| 一手资料 / 已读实现 | 判断与边界 |
|---|---|
| [Pololu4753正式规格/37D表](https://www.pololu.com/product/4753) | Borrow 12V、200rpm/.2A、5.5A/21kgcm外推、50:1/3200CPR和厂家10kgcm机械持续上界。Adapt 仅作R/Kt/Ke初值与敏感性范围。Reject 把stall当连续额定或把未给出的效率/L/J当实测。 |
| [MuJoCo3.2.0 user_objects.cc](https://raw.githubusercontent.com/google-deepmind/mujoco/3.2.0/src/user/user_objects.cc)，mjCBody::Compile / GeomFrame / mjuu_fullInertia路径；[inertial规范](https://mujoco.readthedocs.io/en/3.2.0/XMLreference.html#body-inertial) | Borrow fullinertia的COM/body frame语义和显式惯量优先级；源码确认完整tensor由principal-axis分解，不需手工丢cross terms。Adapt RH变换/底板碰撞和独立qM投影。Reject 把Ixx/Iyy简单交换当完整CAD验证或用无碰撞车体声称安全。Apache-2.0；未vendor第三方源码。 |
| 本venv SciPy1.14.1 `_lti_conversion.py`（ZOH矩阵指数支路）与 `_solvers.py`（DARE pencil、QR deflation、balanced QZ、对称/条件数检查），[公开同版本源码](https://github.com/scipy/scipy/blob/v1.14.1/scipy/signal/_lti_conversion.py)、[DARE官方说明](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_discrete_are.html) | Borrow 已有ZOH/DARE实现，逐项读本地真实代码并SHA记录。Adapt 同原Q/R仅换plant。Reject 自写Riccati、无限扫gain/改原baseline。BSD-3-Clause；未复制库源码入仓库。 |
| 现C99 control.c/estimator.c 与 G474 board_math.c/board_io.c | Borrow 实际生产计算/限幅、时间外推、PLL、NaN actual语义。Adapt 仅offline配置电气forward参数，真实摩擦保留。Reject 把CS或software current target等同独立过流保护；模拟物理转矩只标posthoc，不写实体actual成功。 |

实体仍需：装配质量/COM/inertia、motor rotor J/L/R/Kt/Ke/背隙/摩擦、极性、loaded radius、IMU轴/延迟/温漂、电机温升、硬chop ripple/峰值、真实电压/母线/制动。该清单不授权本轮采购、烧录或台架运动。
