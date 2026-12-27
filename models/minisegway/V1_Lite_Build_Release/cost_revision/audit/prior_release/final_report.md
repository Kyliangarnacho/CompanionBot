# V1-Lite Final Purchase & Build Release — 未放行

**PURCHASE_READY=false；HARDWARE_VERIFIED=false。未完成用户要求的≤2000元、购买后无需再设计接口即可组装运行的整机方案。** 本轮交付采购核查、候选制造/接线资料和直接需要的Lite软件适配；没有完整国内购物篮、最终匹配的运动固件或可直接带电的接线设计。不是仅仅“等待实物验收”。

## 采购判定与最接近方案

国内已观察价格：Pi5 4GB 1150、NUCLEO-G474RE 180、FIT0186两台238、原同型IMU98.83、DFR1025降压75，合计**1741.83元**。其中库存、国内发货与运费仍有待确认项；实价/索引证据/库存范围在[BOM](BOM_Lite.csv)、[采购指南](Purchase_Guide.md)和`procurement/evidence.json`分别记录。未取得全套成交报价，最终到手总额为unknown，不能宣称≤2000。无用户已确认拥有的器件按复用扣费。

1800元物料目标仅剩58.17元，尚缺兼容驱动、散热/存储、电池/匹配充电、保险/开关/急停/回灌处理、机械/加工、连接器/工具与运费。99元DRI0041相加虽为1840.83元，但该组合不兼容，不能当可行报价。微雪Pi4GB具体SKU已找到但动态价格未返回；未找到可锁定价格及实物状态的二手链接，未编造二手优惠。以上是本轮未能核实预算的结论，不是证明全市场物理上不可能。

最接近方案保留Pi5/G474，采用FIT0186和8mm独立承重轴、KP08及标准三层板，去掉D435/A1和装饰外壳。但国内90mm轮/8mm轮毂/轴/联轴器/支架实际SKU、驱动与基本电源保护尚未闭合。**没有唯一正式购买型号已全部确定；条件候选不可写成正式选型完成。** 不建议先买一半再补设计，不提出新预采购研究阶段。

DRI0041在[厂商控制资料](https://wiki.dfrobot.com/dri0041/docs/18957)中建议换向前先制动超过0.1s，尤其全占空比。本项目500Hz平衡环没有依据忽略此建议；最小有效脉宽5µs也未覆盖现20kHz的5%维护输出。另缺旧HAL的CS/nFAULT、精确低端限流和相同失能语义，故拒绝。拒绝是兼容证据不足及明确操作建议冲突，不是声称低占空比必然不能转动。不为使用便宜驱动延长原控制周期或伪造反馈。

## 交付、偏差与未解决项

| 要求 | 已交付 | 距离最终放行仍缺什么 |
|---|---|---|
| 国内采购 | 两份CSV、具体商品链接/SKU、实价与待确认、二手验货/下单顺序 | 完整可靠商品、库存和含运费结算总额 |
| 机械 | 8件STEP/DXF、孔表、候选整机包络、装配顺序；每侧双KP08和8mm独立轴 | 轮毂/轴/联轴器/支架国内SKU与真实尺寸、全紧固头/线束净空、加工报价与承载 |
| 电气 | SVG接线、33行实际模块引脚、供电/公共地/急停边界 | 完整SKU逐端子接线、低端保护、Pi5供电窗口、满电BMS拒收的再生能量去路 |
| G474固件 | 原Pololu/DRV8874默认禁能ELF/BIN/HEX/manifest重新构建；原算法不变 | FIT0186计数/电压模型、兼容驱动与电池门限的实际适配；没有最终Lite运动固件 |
| Pi部署/入口 | 原脚本位置参数lite；正式入口真实MCU诊断与有限运动文件；不强制D435/A1 | Pi5 ARM64本机安装/构建/启动未实测；新增有限命令的运动组合仅检查schema/拒绝，未整链验收 |
| 首次调试 | [12步操作表](Build_and_First_Boot.md)、原真实传感采集/标定/受限维护命令及条件 | 步骤2–5、8–12仍有设计/匹配阻塞；当前不能照表完成平衡与移动 |

机械预算总质量2.89112kg；非旋转体2.55112kg、质心约[0.578,0,25.118]mm，轮距354mm、轮径90mm。大部分是明确工程预留，不是实测值；不追溯改变旧V1 plant或旧硬件认证。标准KP006为30mm孔，拒绝将其误当6mm轴承座。

Lite profile明确`hardware_variant=v1_lite`，只检查真实MCU。Full默认设备集保持；没有生成假scan、camera、定位或identity TF。运动需要原sensor/geometry/actuator资格、新配置身份匹配及MCU本地arm。当前匹配false，无法运行FIT0186。有限文件≤5s、0..0.10m/s、±0.20rad/s，复用同一MotionAuthority/TwoPathProducer/MCU Bridge；源文件变动/移除、超时、失联/退出撤权。它的本地会话健康不是障碍感知。

正常STOP可能继续平衡；物理失能可能倾倒。退出报告不再把Linux关闭写为已DISARM，明确物理断能未确认，保存MCU末次观测及时间。这也不将末次观测当作退出后的新反馈。

## 实测验证与边界

- 同一项目`.venv/bin/python`、Python3.12.3及pip路径已核。最近三轮报告、原BOM/CAD/接线/HAL/控制/authority/producer/bridge/profile与原始成功失败已审；来源身份见`results/audit/reviewed_history.json`。开工已有大量修改保留，不归算为本轮新增。
- 原参考ARM固件构建通过：ROM59728B、主RAM20576B，默认sensor/controller/bench资格false；没有真实烧录，不能称新Lite固件通过。HAL/C99 host42项通过。定向Python、受影响ROS包构建及脚本语法结果见[软件验证](results/software/validation_summary.json)。
- 原PTY/UART/C9916项、NavigationIngress/DDS9项回归通过；前者包含合法任务/yaw/STOP/CANCEL、旧命令不恢复、过期/断流/重启屏障，后者为原导航边界。首次沙箱socket受限失败保留；允许本机localhost后原样复验。不是实体结果，未重复大规模Pi→MCU证明或完整导航矩阵。
- 8件自有CAD的STEP/DXF导入/体积回读与自有件相互无体积干涉检查通过；SVG XML和引脚表数量通过。采购件、紧固件和线缆未完整建模，不把格式检查写成全车可制造。
- 仅一个Lite名义工况：2°、8s、无额外payload、1ms physics/2ms control；原硬件K及C99 sensor estimator/LQR/yaw/allocator复用，Q actuator不接回。最终模型未倒、峰值pitch约2.384°，末pitch约−1.210°、速度约0.0492m/s，**原settling标准FAIL**，没有以不倒冒充通过。
- 并行设计补齐先前漏掉的电池承载板后，只修正一次完整质量模型；首轮失败保留在`results/nominal_001`，最终在`results/nominal_final`，偏差说明见`results/nominal_review.json`。两次同一工况都FAIL，没有K调整、换电机取绿或扩矩阵。模型用典型stall/no-load推R/Kt/Ke及假设L/理想有符号电压，仅属乐观方向检查，**没有模拟被拒绝DRI0041的换向制动过程**。当前模型热筛选沿用旧门槛，不是FIT0186连续额定证明。

所有实物质量/方向/传感延迟/WCET/保护/温升/回灌/支架平衡与自主电池移动均未测。无设备不是隐藏设计缺口的理由。详细机器判定见[qualification.json](qualification.json)。

## 实际修改与关键输入输出

本轮修改原bringup的`hardware_profile.py`与hardware launch、正式app参数、Pi prepare/build脚本和hardware runtime退出观测；新增Lite资料及单工况诊断包装。`closure_dynamics.run_case`新增可选软件电流目标字段，默认1.375与旧实验一致，Lite显式用原header1.1；旧配置、模型、K/Q/R与冻结C控制核不改。逐路径清单见`results/audit/modified_files.json`，冻结来源核对见`results/audit/protected_after.json`。

| 实现 | 输入 → 处理 → 输出 |
|---|---|
| `required_devices/load_profile/preflight` | 明确变体/真实USB与校准 → 原身份/权限核查 → Lite仅MCU的未使能结果；不造设备 |
| `load_operator_motion/operator_tick` | 有限本地操作文件 → 范围、源存活、原租约及原runtime健康 → 原authority速度意图/期限STOP；当前采购配置拒绝 |
| `HardwareMotionRuntime::report_json` | 原实际STATUS接收 → 保留末次状态/flags及receipt → 退出观测，不确认物理失能 |
| `hardware_pi_prepare/build` | full/lite参数 → 复用原安装构建，Lite跳过非购设备上游 → 现有workspace/本工程部署记录；不enable或arm |
| `check_lite_nominal` | 候选机械/官方典型电机/旧硬件K → 原sensorized诊断 → 单工况XML/NPZ/FAIL；不写生产header |
| `generate_candidate_cad` | 本目录候选参数/自有孔位 → 自有CAD和占位几何 → STEP/DXF/孔表及制造HOLD |

仓库为唯一演进源；桌面文字独立副本位于`C:\Users\29603\Desktop\CompanionBot\stage report\V1_Lite_Build_Release\`，实际复制与SHA以`results/audit/report_delivery.json`为准。原始日志/配置/历史保存在仓库本工程。没有采购、登录个人账户、GUI操作、commit或push。
