# V1 hardware RC：有限验证范围

## 当前 Build & Run Integration

制造/保护仍HOLD，具体未闭合项以[qualification](qualification.json)、[机械接口](build_run/mechanical/remaining_interfaces.json)和[电气保护](build_run/electrical/release_status.json)为准。独立轴承结构已尺寸化，G474 DRV8874与受限维护、Pi同一权限/producer到UART已实现并作固定软件联调；不能再把这些写成未实现。实物资格仍false。

本轮只做A构建/主要回归、B固定PTY/C99软件贯通及有根因的定向修正、C缺设备正式入口DISARMED。未新增动力学研究或重新综合K。实际结果见[final_report](final_report.md)与build_run/；以下2026-10/11-01计划、失败与退出条件作为历史记录保留，不是新研究任务。


开工范围（2026-10-28，无实体）：先固定一套BOM，最多比较3种电机/驱动，禁止以反复换型或增益搜索制造成功。

1. 官方尺寸、孔位、电气、编码器计数、轴连接、供电/反灌与价格逐项登记。预算只证明明确假设，不认证实物额定连续转矩。
2. G474 ARM Release实际交叉构建、Flash/RAM；正式board_io经HAL测试替身验证IMU字节/单位、encoder wrap、故障、PWM/ADC和输出禁止，替身不是设备。
3. C99/firmware CTest、Python现有完整测试、ROS包构建/CTest；UART PTY完整协议与CRC/断流/重连回归。
4. 原native五套199300 tick，原SLAM 82s、原Nav2/正式Agent有限回归各一次；非确定性失败保留，不反复运行取绿。
5. 派生硬件MuJoCo仅三个固定初始pitch（0/2/5deg）×空载/1kg，2s每例，1ms physics/2ms control。只用原K、原轮端限幅及显式理想轮端执行，记录跌倒/饱和；不调gain、不称硬件闭环认证。若详细质量/惯量不齐，使用清楚标明的预算模型并列阻断。
6. 部署脚本语法、设备缺失/错误profile/未标定fail closed、时钟边界与设备metadata软件夹具。x86不能认证Pi5 ARM64原生性能/USB/温升。

DESIGN_READY须所有关键采购/装配/保护参数有证据且无阻断；SOFTWARE_READY须实际设备闭环接口完整且通过无实体可做的验证。HARDWARE_VERIFIED固定false。任一失败不修改冻结truth/tolerance/模型/控制参数，保留原始结果。

## 有限计划修正：惯量坐标错误

收口审查发现第一批脚本把ROS[x前,y左,z上]惯量直接传给模型[X轮轴,-Y前,Z上]，漏交换Ixx/Iyy。旧六例全部保留但不能当精确硬件结论。修正脚本并用最终canonical布局仅再运行原0/2/5deg×0/1kg的6例2s，无增益/限幅/周期改动、不继续搜索；这是修复已证建模错误，非反复取绿。输出独立`results/dynamics_corrected_axes/`并完整复制本次参数，最终动态结论以这批修正模型为准。

## 2026-11-01 独立硬件控制与设计关闭范围

上一轮六例计划/失败不变。本轮开始前固定[campaign_scope](design_closure/campaign_scope.json)与[动力学预注册](design_closure/dynamics/preregistration.json)，额定0/.25kg×0/±2/±5deg×12profile=120例，1kg只10例压力；每例8s。一次原Q/R ZOH/DARE综合、一次[命令摩擦补偿修正](design_closure/dynamics/finite_correction_registration.json)，不降低物理摩擦、不改K、不改门槛。全部260例保留；额定最终97/120，不能放行完整范围。

首要机械阻断与所有电气/制造HOLD见[当前报告](final_report.md)。独立CAD/网表内容检查、已有测试和SHA保护不等于设计或实体通过；未重跑或修复明确留给后续的Agent/Nav2回归。
