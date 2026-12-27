# Social Navigation: Perception Reliability & Closed-Loop Validation

2026-10-27。正本：`/home/kylian/projects/CompanionBot/models/minisegway/social_navigation_reliability/`。

**最终 SOCIAL Navigation：FAIL，正式动态 BASELINE/SHADOW/SOCIAL 物理消融未启动。** 本轮完成逐帧损耗归因、一个可复现的处理等待优化、同像素ROI负结果、安装Nav2软件规划对照、资格/权限/制动审查与旧DDS夹具修复。有效人物帧仍为1.3–1.4Hz；全局Costmap时效、完整人体几何与社会失效撤权链没有运动资格，另保留本轮真实空间reader gap失败。不能给出碰撞、礼让、任务完成或个人空间改善结论。

唯一正式app、单台D435参考路线、2D LiDAR、Pi5/STM32G474、Smac2D/RPP、MotionAuthority、TwoPathProducer、ReferenceBlock、共享C99 MCU安全、冻结LQR与Q actuator OFF均保持。physics1ms/control2ms，没有新硬件、预测器、深度网络、Controller或运动owner。没有GT感知输入、TTL放宽、旧点保持、自动恢复、GUI操作或commit/push。所有“物理”均指MuJoCo，未取得实体设备/Pi5/STM32实测。

## 验收判定

| 项目 | 本轮实际结论 |
| --- | --- |
| Phase A逐帧审计 | 完成；主损耗是ROI深度质量拒绝，非单纯YOLO吞吐不足 |
| 事件处理优化 | callback到publication等待稳定减少约5.6–5.7ms；有效Hz没有稳定改善 |
| 几何候选 | 离线通过数增加，但覆盖/独立质量不足；未纳入生产 |
| Phase B动态范围 | 未获资格；最大相对速度、最小实体净距、未来最大中断范围均为null |
| Phase C Nav2 | 软件夹具证明Smac响应社会代价；候选BT未接正式launch；真实RGB-D纯规划未取得可保存的合格路径实例 |
| Phase D社会失效权限链 | 未实现、未验收；保持正式SOCIAL资格false，不新增无法验收的状态机 |
| Phase E动态物理消融 | 未执行；八候选只完成静态初查，不能认证一类或原V1要求的两类社会改善 |
| 旧空间DDS十项 | 修fixture后一次10/10通过；原正常网络首帧失败与沙箱受限结果均保留 |
| CPU预算 | 原10.05165pp>10pp的FAIL保留；本轮前两对完整，第三对真实启动gap中止，未完成新预算认证 |
| 冻结回归 | 见下方实测表；独立组合稳定性FAIL不能被单测通过覆盖 |

预注册以 [qualification.json](qualification.json)、[experiments.json](config/experiments.json) 及SHA锁定的原V1 [acceptance](../social_navigation/config/acceptance.json)/[scenarios](../social_navigation/config/scenarios.json) 为准。保留200ms、逐可见人物95%fresh-cycle、原控制/安全/净距与时间路径trade-off门槛。当前用户目标“至少一类动态场景改善”和旧V1“两类场景改善20%”分别判定，二者均未达到。

BASELINE保持完整感知负载但不装社会层；SHADOW计算、记录且不合master；正式SOCIAL合并仍被资格文件拒绝。纯规划merge fixture没有运动消费者，不是SOCIAL运动授权。既有完整链与本轮停止位置如下：

```mermaid
flowchart LR
  RGBD[原RGB-D采集] --> AI[原YOLO / ByteTrack]
  RGBD --> GEO[C++同帧深度 / source-time TF]
  AI --> GEO
  GEO --> OBS[typed PersonObservation]
  OBS --> L[唯一C++ SocialLayer]
  L --> SH[SHADOW诊断 / 不合master]
  L -. 正式SOCIAL资格false .-> CM[Nav2 Costmap]
  SCAN[原LiDAR / Static / Inflation] --> CM
  CM --> SMAC[原Smac2D / RPP]
  SMAC --> AUTH[原C++ MotionAuthority]
  AUTH --> TWO[TwoPathProducer / ReferenceBlock]
  TWO --> MCU[共享C99 MCU Safety / 原LQR]
  MCU --> PHY[MuJoCo物理]
  PHY -. 独立文件 / 退出后 .-> EVAL[post-hoc几何与接触评价]
```

## 为什么8Hz最后只有1.4Hz

上一轮最终SHADOW的完整source逐帧会计如下；30s初始/末端inclusive采样产生241次attempt，不将241/30当成改变了名义8Hz。

| 边界 | 唯一帧数 | 该步损耗/结果 |
| --- | ---: | --- |
| snapshot attempt | 241 | 1份未render；aggregate superseded=1，但旧数据没有逐帧事件，个体原因保留unknown |
| RGB-D render / publish | 240 / 240 | 原证据没有各reader逐topic事件，不能凭总数证明全部consumer收到 |
| YOLO/ByteTrack输出 | 225 | 15份未处理；aggregate latest覆盖15，个体丢失原因旧日志不完整 |
| 可用且recorder接纳的数组 | 220 | 1 metadata_missing、3 source_stale、1 host_source_stale |
| 至少一个可信位置的帧 | **42，即1.40Hz** | 其余178帧全部人物ROI质量拒绝 |

220数组含430个人物候选：**370 ambiguous_depth_boundary、6 overlapping_detections、54有效位置**；54位置分布于42帧，不是54个有效source frame。原local319次仅31次fresh、global65次仅10次fresh。旧检测稳定段wall中位约38ms/P95约55ms；首帧约1.962s导致latest覆盖，首帧成本保留。不能把上述178帧质量拒绝解释为DDS丢帧，也不能以数组available替代人物position_valid。

本轮新审计补齐snapshot/覆盖、render、各topic publication、检测输入/YOLO/tracker、native各输入callback/TF/几何、recorder和实际Costmap fresh状态。以epoch+sequence关联typed消息，stamp-only事件只在唯一映射时关联；status缺epoch时拒绝跨epoch猜测。watchdog重复发失效不是新采集。旧事件缺失继续标unknown。

最终逐帧数据在 [frame_accounting_final](results/frame_accounting_final/) 的五个run子目录；每个均有 `frames.jsonl` 与 `summary.json`，所有outcome相加等于attempt。原source、bbox、深度统计、拒绝原因、各时钟和采纳记录均保留，工具为 [analyze_social_reliability.py](../../../tools/verification/analyze_social_reliability.py)。

### 几何真实原因与有限候选

原ROI为bbox横向30–70%、纵向20–65%，按median±max(0.08m,3%Z)要求至少80%支持，MAD≤0.10m、有效深度≥65%，另拒绝检测重叠。这个门禁同时响应身体曲面/姿态造成的连续深度坡度、框内背景和更近静态遮挡；reason本身不是“真实遮挡”分类。

同source RGB/Depth与独立posed-skin ray抽查给出了两类不同证据。sequence120、track2的原ROI，48/48抽查像素都命中人物skin且渲染深度与skin在1cm内一致，但Z跨2.319–2.636m，median支持仅69.7%，仍被拒绝：存在可见真实人体曲面被宽ROI门禁拒绝的明确实例。另一人物ROI含约7.16m背景；缩小ROI后仍有较近深度与actor skin不一致，不能无条件当作人体测量。没有将全部370次拒绝追溯声明为误拒绝。

唯一离线ROI候选固定为横向35–65%、纵向20–45%，保持深度/支持/MAD门槛。这项隔离试验只评价深度子门禁，不代替跨框overlap、TF、TTL或完整位置资格。相同59个候选的深度子门禁从6个通过增至32个；扣除假设用首帧后，候选31个通过中仅2个具有exact-source独立表面评价，ray-Z RMSE约4.88mm，其余29个没有同源surface证据。这个稀疏结果不能认证质量、遮挡/身份或95%动态覆盖。候选未进入生产，也没有进一步搜索ROI到通过为止。配置与全部结果见 [roi_ablation](config/roi_ablation.json)、[roi_pixel_surface](results/roi_pixel_surface/)。

## 优化前后与完整时效

生产优化仅在原C++ detection callback立即尝试原非阻塞drain，10ms timer保留作缺数据/TF重试，不改处理门禁。新raw-frame诊断最初在render worker压缩，P50约43.46ms/P95约70.44ms，会影响后续帧；改为worker停止后导出，明确属于诊断路径修正。最多64组独立像素引用额外131.25MiB；本轮stride8/30s约63.6MiB，非生产零成本能力。

| 30s相同场景/相同模型/640×480@8Hz | 插桩优化前 | 优化后1 | 优化后2 |
| --- | ---: | ---: | ---: |
| render / detector帧 | 240 / 227 | 241 / 229 | 241 / 230 |
| 有效位置帧 / Hz | 39 / 1.30 | 42 / 1.40 | 39 / 1.30 |
| native callback→publication P50/P95(ms) | 6.026 / 10.045 | 0.314 / 0.559 | 0.386 / 0.612 |
| native几何work P50/P95(ms) | 0.182 / 0.323 | 0.184 / 0.326 | 0.221 / 0.375 |
| YOLO P50/P95(ms)，含冷启动统计另见raw | 34.53 / 69.17 | 34.39 / 40.63 | 36.60 / 60.10 |
| tracker+adapter P50/P95(ms) | 0.499 / 0.979 | 0.491 / 0.767 | 0.545 / 1.048 |
| 有效帧host age P50/P95/P99(ms) | 见逐帧摘要 | 117.21 / 125.69 / 126.39 | 132.04 / 191.80 / 194.83 |
| local fresh / 全部update | 28 / 336 | 32 / 340 | 27 / 353 |
| global fresh / 全部update | 6 / 68 | **0 / 69** | 5 / 72 |

即时处理的局部等待收益可复现，但完整有效Hz与年龄没有稳定改善，不声称整个系统提速。前后raw导出调度不同，YOLO/render整体wall差异不能全部归给native callback。source→render→ROS→YOLO仍串联，初始审核render ready中位约83ms；约130ms完整到达年龄在125ms采样周期中只剩约70ms有效窗口。以理想恒定周期/延迟作示意，要覆盖95%的连续时间，8Hz下到达年龄需约≤81.25ms；这不是依据有限P95推导未来保证。

有效ID的已见source gap最大约1.374s；具体每ID的P50/P95/P99/max与consumer年龄均在逐帧摘要。没有未来最大gap、完整人体误差界、当前最终负载制动界或最坏规划/控制权限延迟，运动范围仍null。采样窗口比例含启动/退出，**不是visibility-qualified逐人95%覆盖**。新审计各标准输入均有实际callback计数、所有成功几何帧有TF ready；native几何与DDS投递不是主要ROI损耗。发送端publish-end到接收callback可以为负，按观测边界记录，不冒称纯DDS单程网络时延。

ByteTrack ID仍只在一个source epoch内短期关联；`velocity_valid`仍不是稳定身体方向资格。遮挡、遗漏/重现、换ID与几何表面变化未得到完整独立身份/方向质量集，`allow_directional=false`保持。不会从actor路线、视线或旧速度推断朝向。

离线真实RGB输入probe确认安装Ultralytics8.4.173、PyTorch2.14.1+cpu、PyTorchBackend，`imgsz=640/rect=true`实际模型forward为`[1,3,480,640]`；同一checkpoint未改。上游首个lazy setup会把请求的2线程改为7，原worker在首帧后恢复2线程；新日志记录实际线程。首帧与模型初始化未隐藏。当前worker thread CPU只包含该线程，不含PyTorch线程池；没有测出纯GIL等待，CPU/RSS与wall差不能被称为GIL归因，也不能外推Pi5。

全部五份30s audit/旧SHADOW/旧BASELINE的15000-tick完整控制history canonical SHA相同，见 [comparison.json](results/frame_accounting_final/comparison.json)。这是静止观测隔离证据，不是社会运动完成率。

## Nav2决策、权限与物理适用范围

实际读取安装Nav2 **1.3.12**与官方锁定源码。Smac2D对≤252的cost计入travel，path-validity只将253/254判invalid；旧BT不会仅为社会软代价重规划。RPP会将pose cost按物理Inflation反解，local社会merge会污染距离语义；每次setPlan还会重置XY到点状态，不能用频繁replan破坏原终点朝向。详见 [安装态决策分析](NAV2_DECISION_ANALYSIS.md) 与 [Borrow/Adapt/Reject](UPSTREAM_DECISIONS.md)。

原生软件夹具使用生产SocialLayer、typed DDS、LayeredCostmap和安装Smac2D，在同一analytic地图/目标下：BASELINE/SHADOW路径6.000m且exact；merge路径约6.42049m，距软件测量anchor最近距离由约0变0.799m。TTL后恢复baseline，独立254保留，goal四元数exact。这个距离不是实体净距。官方PipelineSequence/RateController/PathExpiringTimer/GoalReached候选以2Hz/0.5s检查、距目标0.6m内抑制timer-only replan；mock FollowPath连续性通过，不等于真实Action/租约连续或物理终点姿态已验。

候选只在诊断test中，正式BT保持原路径失效树；未来若获资格，global合社会代价/local仅shadow是避免RPP语义污染的候选，尚未投入运动。master grid和current_在两次update间缓存，global2Hz可能在planner读取时超过200ms，不能靠更快BT或cached current取得授权。

真实RGB-D纯规划保留四次诊断：第一次namespace lifecycle bond错误，第二次状态mode键冲突，第三次完成20s和五组Costmap却因UUID numpy.uint8序列化失败丢失Action结果。修正逐元素int并新增逐结果持久化后，第四次20s、全部5个节点ACTIVE、进程正常退出、无速度publisher/控制器/租约；然而global **零fresh_surface**，五目标全部未触发，`passed=false`。该负结果保留并停止，不延长源或重跑到采样相位有利。没有可报告的真实RGB-D社会路径改善。即使以后有完整Action，独立GetCostmap与planner持锁grid并非原子绑定，接线passed也不能代替时效/因果/物理判定。

Phase B/D的[资格审查](qualification_audit.md)明确唯一接入责任：未来由既有native ingress汇总社会输入与Layer生命周期，把原采集deadline交原MotionAuthority撤权；Backend取消原Action，恢复必须新显式task/epoch。当前没有这个接入，generic350ms watchdog不能替代200ms社会输入合同。fresh_empty不证明环境无人，旧task、位置/方向、MCU恢复不能自动重放。

8项历史Bookstore真实制动trace的post-hoc复算：约0.205m/s初速，最大平面位移0.202589m，MCU SAFE_HOLD约2.052s，持续|纵向物理速度|≤0.03m/s最慢3.492s；首次0.5s低速后仍可能余振越阈。它们不是最终RGB-D/Nav2负载或实体最坏界，不能用0.5m/s²限值代入恒减速度公式冒充实测。

八个原候选均经静态private MuJoCo forward初查。七个有人路由的16ms移动段采样未发现对静态/彼此capsule穿透，仍缺动态视野/遮挡、真实相遇、完整身体与窄通道宽度。迎面路由会穿过固定spawn机器人，等待本身不能保证安全；零actor源实际拒绝，不能用render OFF冒充同负载无人场景。未挑容易场景、改actor路线或放宽门槛。正式三模式消融、STOP/CANCEL/MCU社会故障组合及终点行为均未执行。

## DDS、资源与新增稳定性失败

旧DDS夹具跨短命reader复用publisher，只凭graph匹配和固定等待单发首帧。正常网络单次复现wrong_frame项首帧callbacks=0；尚未注入该fault，不能归责uncertain_mapping门禁。修fixture用当前reader PID的现有diagnostics证明clock已到达后才单发state，无state重发、生产QoS/reader/门限变化；完整十项一次通过。沙箱UDP受限结果、原失败和修后成功分别保留，具体包级根因未知。详见 [诊断](spatial_dds_diagnosis.md)。

CPU预注册顺序B/S、S/B、B/S，每轮30s，每对均须≤原10pp。第一次批次因诊断空ROS参数六次全部startup失败，其CPU差值没有性能意义。修driver后的第一对增量+6.075pp、summed RSS峰差+4.012MiB；第二对−4.544pp、+5.629MiB。第三对BASELINE实际空间source gap退出，第六轮未运行；不补第三pair、不选前两对认证，也不改旧10.05165pp超标FAIL。结果见 [evaluation.json](results/resource_pairs_fixed_driver/evaluation.json)。

本轮失败不是旧首帧fixture：reader已accepted31，callback32在同epoch/GID从Header620ms到780ms，整数gap **160000000ns>120000000ns**，DataWriter序号31→39，缺7个实际publication身份。callback26→27 hiatus约344.711ms，随后5份callback在0.373ms内成burst；source runtime state_superseded=0。没有packet/scheduler trace，不能认定是哪一接收线程、executor、transport缓冲或OS竞争负责，burst数量也不等于实测队列容量。门禁正确失效退出，后续Nav2 shutdown错误为退出后事件。保留 [production_spatial_gap.json](results/frame_accounting_final/production_spatial_gap.json)，不改120ms、不自动恢复或重复启动取绿。

## 修改文件与关键接口

开工时已有V1/Native/RGB-D的大量dirty修改，快照见 `results/initial_manifest.json`；不将它们全部归为本工程。

| 本轮类/函数 | 输入 → 处理 → 输出 |
| --- | --- |
| `RgbdDetector.image/metadata/match/work` | 原像素+完整provenance → 有界配对/latest、原YOLO/ByteTrack → 原typed detections与可选逐帧事件/分段计时；不读depth/GT |
| `PersonObservationNode::drain` | 原同帧缓存/检测/TF → 原全部gate与几何，arrival即尝试、timer重试 → 原typed persons与可选审计；不续TTL |
| `RGBDSession.observe/_render_loop/close` | 原physics snapshot → 私有MjData同源渲染，显式诊断引用上限 → 原RGBDPacket/快照事件/退出后原始帧文件 |
| `RGBDSourcePublisher.publish_pending` | 原latest packet → 原标准四topic → 额外记录构造与各发布边界，无wire变更 |
| `analyze_social_reliability` | 保存的源帧/时钟/事件/arrays/status → 保守关联、拒绝/unknown会计、有限TTL与gap分析 → JSONL、统计、完整history与失败tuple复算 |
| `verify_social_planning` | 原map/AMCL/RGB-D与安装planner → 有界纯规划请求、独立Costmap采样 → Action结果事件/summary；无controller或motion输出 |
| `verify_spatial_protocol` | 当前PID真实clock diagnostics → fixture就绪后单发state/fault → 原十项判定与发现/应用事件 |

产品增量文件为perception的 `ros/rgbd_detector.py`、`native/src/person_observation_node.cpp`，simulation的 `runtime/rgbd.py`、`ros/rgbd_source.py`。SocialLayer数学/源码、标准msg、正式BT/launch、plant/控制/MCU没有本轮增量修改。social包只增加planner/BT测试依赖、原生夹具与候选XML。新增/更新的verification工具、analysis tests、成果ignore、本文/learning与支撑文档、CURRENT_STATE/README/两份合同均在本工程维护；旧audit/regression工具只显式允许本工程独立结果根，原默认与门限保持。

## Tests、偏差、限制与交付

实际使用 `/home/kylian/projects/CompanionBot/.venv/bin/python`、Python3.12.3、同解释器pip24.0，沿用 `scripts/env.sh/build_ros.sh`，日志位于本工程。pytest/colcon有重复与外层，不相加作为coverage。

| 验证 | 实测结果与证据 |
| --- | --- |
| 最终完整build | 9 packages通过；`results/regression/build_summary.json` |
| 最终全量pytest | **654 passed，0 skipped**；`results/pytest_final.{txt,xml}`。首轮653及新增reader归因测试单独日志保留 |
| 完整colcon | **801 tests / 0 errors / 0 failures / 0 skipped**；`results/regression/colcon_test_result.txt` |
| Social三套native/真实DDS/Smac/BT | 全部通过；`results/nav2_planner/final_validation.json`与保存stdout。修正的是fixture TF wait，不是生产tolerance |
| 原Native五套 | 全通过；199300 arbitration tick，最大reference差4.163336e−17，`results/regression/native_summary.json`及各suite原件 |
| MCU撤权 / pending-resume取消 | 共享C99原回归通过；20s物理fixture旧authority撤销，取消后恢复窗口速度峰0.00206155m/s，`results/regression/{mcu_revocation,pending_resume}/summary.json` |
| 原82s SLAM | 通过；820/820扫描source-time TF，21.768m物理路径，地图geometry P95=5.975cm、位置RMSE=1.109cm，原控制/地图/TF/保存加载门禁通过；`results/regression/slam/mapping/{summary,evaluation}.json` |
| 唯一正式app / 原Nav2 | **FAIL**；启动约1s源时间时reader报 `spatial_source_timeout_while_clock_advances`，accepted46/callback46、先前最大gap20ms，尚未取得execution readiness或执行60s任务。`results/regression/formal_navigation/`；不重跑取绿，不归责语言app，根因未定位 |
| 原空间DDS十项 | 初次修后10/10；完整回归中再次10/10。两份通过均不覆盖上述生产gap/timeout |
| RGB-D producer / consumer真实DDS | **27/27、5/5通过**；同帧/单位/K/TF/source-host年龄/epoch/速度历史/断流及消费再次年龄复核，`results/{rgbd_protocol,rgbd_recorder}/summary.json` |
| 保护与安装态 | 1003份冻结成果、47项关键runtime输入SHA全部保持；canonical map `b48c61b3b2bf76d5`、九包、安装Python/launch/msg/policy/实际ELF与upstream版本核对通过；`results/final_audit.json` |
| 历史严格SAFETY时间parity | **原FAIL保留**；两字段3.428e−12>原2e−12，本轮不修改该语义或重复调参，不由其余数值通过改绿 |

因此本轮软件/冻结控制测试通过，但**完整系统回归未通过**：除RGB-D社会资格外，生产空间source的两次实际失效仍未解决。旧Gate0的固定版本10×30s通过范围保持历史事实，不能外推当前所有负载、启动或长期稳定性。

本轮偏差全部保留：一次ROS_LOG_DIR提前建结果目录导致未启动；审计压缩对关键路径的干扰；三个live fixture/持久化错误及第四次无fresh的负结果；空参数CPU批次；真实160ms gap中止最终CPU批次；离线backend probe先引用了旧upstream API属性，修为安装态format后确认实际输入。没有覆盖失败目录，亦未把软件fixture、静止隔离、历史制动与本轮动态物理认证混同。

后续有限工作应先针对原ROI的曲面/背景/遮挡责任与同源独立质量集，再解决planner读取grid的采集deadline及已有authority失效接入；单独定位source reader真实调度/传输停顿。没有证据证明单D435架构本身永远不可能达标，也没有证据授予当前组合运动资格。不得自动升级硬件、TTL、预测或高级社会决策。

指定桌面独立副本为 `C:\Users\29603\Desktop\CompanionBot\stage report\Social_Navigation_Perception_Reliability\`；仓库为唯一正本，交付状态及两份报告的SHA核验以 `results/report_delivery.json` 为准。原始配置、JSONL、history、图、日志及所有成功/失败证据仅保存在仓库工程结果目录。
