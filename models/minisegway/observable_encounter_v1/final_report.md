# Human-Aware Navigation — Observable Encounter V1

仓库正本：`models/minisegway/observable_encounter_v1/`。本轮证据仅来自headless主机软件与MuJoCo；正式SOCIAL运动资格保持 **NO-GO**。交付固定可运行的动态人物场景、独立逐人可见性标签、A/B/C有界几何比较、真实在线采集试验和安装态Nav2消费期限反例。没有人体碰撞、个人空间侵入或礼让改善的正式三模式物理验收结果。

physics 1ms/control 2ms、原机械/LQR/Q actuator OFF、C++ MotionAuthority/TwoPathProducer/ReferenceBlock、MCU C99 Safety、Agent/Supervisor、SLAM Toolbox/AMCL/Smac2D/RPP与唯一正式app保持。正式授权文件仍为false。无新硬件、模型、Controller、预测、TTL放宽、旧点保持、GUI或commit/push。

## 预注册与停止边界

输入SHA、每工作包输入/判定/停止条件见 `config/experiments.json`；场景为 `config/encounters.json`，几何为 `config/rgbd_comparison.json`，Nav2为 `config/nav2_preregistration.json`。沿用原 `social_navigation/config/acceptance.json` 的200ms双年龄、逐可见人95%fresh-cycle及全部物理/权限阈值。

只比较A生产ROI、B上轮窄ROI、C一种OpenCV浮动深度连通候选；C失败即保留A，不调参追加算法。只测试原640×480的8/15Hz，不启动分辨率搜索。Nav2原生接口反例成立即停止正式接入，不添加绕过期限的补丁层。历史A/B时序根因不重新展开研究；新故障才按当次trace有限定位。条件SOCIAL实验没有因局部通过而启动。

## WP1：固定动态场景与独立可见性

开发/held-out预先固定六类，共12case×40s；每case实际运行原人物动画、同一相机和Bookstore渲染，2Hz保存RGB/depth/K、独立每actor native skin depth/像素归属及原YOLO/ByteTrack输出，共960帧。runtime配置可直接传给原RGBDSession，非第二正式Demo。机器人在离线几何评价中固定为历史实测起始物理姿态；完整物理在线SHADOW另列，不能将离线场景称为机器人导航完成。

| 场景 | dev可见分母 | held-out可见分母 |
| --- | ---: | ---: |
| 持续可见相对运动 | 40s / 80采样 | 40s / 80采样 |
| 货架侧方进入并横穿前方走廊 | 22s / 44采样 | 20s / 40采样 |
| 前方停止、等待、离开 | 30s / 60采样 | 32.5s / 65采样 |
| 两人交错与部分遮挡 | 每人40s / 80采样 | 每人40s / 80采样 |
| 真实无人 | 无人物分母，80帧 | 无人物分母，80帧 |
| 遮挡、离开视野 | 16s / 32采样 | 19s / 38采样 |

表内秒数严格是 `可见采样数/2Hz`，不填补相邻采样，不作为200ms连续覆盖证明。逐人像素面积、相机距离、路线/yaw、遮挡类别与source见 `results/encounters/<scene>/visibility.jsonl`。相机内投影、真实可见、其他人物遮挡、同深度歧义和无效/不匹配分别保存。货架进入路线实际穿过y=0前方走廊，但尚无移动机器人真实Action路径交叉证书，不能把固定底盘传感器夹具称为已验收导航相遇。

随后对同一固定相机姿态的真实空场景做一次原生geometry-ID渲染，按原geom名称及robot body ancestry细分已有960帧的静态遮挡，保留在 `results/occlusion_detail.jsonl`、`results/occlusion_summary.json` 和 `results/fixed_camera_occluder_owners_posthoc.npz`。遮挡主要来自货架；两人场景dev/held-out分别有77/78个逐人source样本发生其他人物遮挡；全部样本robot self遮挡像素为0、unresolved像素为0。它是固定相机的逐像素归因，不能复用为移动相机标签，也不将像素样本总和当成连续遮挡时长。

每条路线按实际16ms actor更新采样2501个状态，查询原capsule与静态/机器人/其他人物的 `mj_geomDistance`，12case全部无穿透，最小净距约4.93cm。这个值是固定起点的场景约束验证，既非移动机器人最坏净距，也非个人空间0.6m资格。kinematic mocap/static不会可靠产生data.contact，故不能只查contact。无人场景真正移除actor body/skin，保留相机与处理链；160帧空场景YOLO零检出。dev/held-out空场景配置相同，不算两份独立泛化证据。

完整原件见 `results/encounters/summary.json`、逐case `collision_audit.json` 和 `frame_*_{sensor,posthoc}.npz`。场景不按检测结果修改；部分遮挡/出视野本身是保留的负例。

**旧10.626s现象：不是人物离开视场。** 在原12run精确source中选取142帧，恢复记录的实际camera/底盘姿态及原动画；514份原始skin逐顶点重建完全相等，12run首帧保存RGB-D的全部255280个共同有效depth像素均bit-exact重现。10.626s之后的94帧、188个逐人source样本全部仍有4687–7701个真实可见人体像素，原YOLO/ByteTrack也都有独立像素关联的人物框。184个逐人样本对应原native `ambiguous_depth_boundary` 拒绝；另外4个逐人样本来自2份native array unavailable输出（run01 source12.002s、run04 source45.002s的host_source_stale），不是4次独立array失败。故这些已观测端点的断点在原深度门禁/数组时效，不能归为正常离场、YOLO全部漏检或人物身份完全丢失。有限source采样仍不证明所有相邻时段连续可见，也不将169.374s全段直接计作精确漏检时间。

原件与精确join见 `results/historical_visibility/{summary.json,visibility.jsonl,*_posthoc.npz}`、`results/encounter_accounting{.jsonl,_summary.json}`。原路线存在胶囊与DeskA穿透，独立距离审计原样保留，不以新场景成功覆盖。`SCENARIOS.md`维护方法、复现与限制；`results/encounters/evaluator_snapshot.py`的SHA与原campaign manifest对应，后续历史join字段扩充不改写原campaign脚本证据。

## WP2：唯一几何候选及正式owner

Borrow OpenCV原生 `floodFill` 浮动邻接模式，Adapt为原stride-2 torso采样网格、固定三个深度种子与4邻接；最多4cm相邻optical-Z变化，三种子必须在同一连通区，有效样本/连通比例固定。输出离连通区域像素质心最近的**实际采样点**；不是把区域median投到未采样射线。Reject新增神经分割器、模型、身份预测与候选参数搜索。官方源码/资料与版本见RGB-D工作包证据。

A/B保留原valid fraction/support/MAD/overlap语义。C先计算sensor-only结果，再读取独立标签；标签不进入检测、TF、生产几何或导航。严格区分正确可见表面、背景/其他人物混入、锚点误差、拒绝原因和未知检测身份；不从表面锚点推人体中心/占据/永久身份或校准协方差。

既有177个历史候选与31个独立候选中，C分别接纳156与21；旧416次A/B策略评价不能计作416独立样本。C增加采纳，但三个held-out接纳区域的同actor纯度仅约86.2%–93.1%，低于预注册99%，触发拒绝。小的理想skin锚点误差不能抵消表面混入。旧held-out已被历史工程查看，属于回归集；新固定动态split另作独立评价，不把重复数据当新增资格。

新960帧动态集中的700个真实检测候选逐一运行A/B/C，共2100次策略评价，结果如下。采纳要求原overlap门禁；纯度是独立可见人体像素占所选有效表面采样的比例，不是检测器永久身份。

| 新动态split / 指标 | A生产ROI | B旧窄ROI | C唯一连通候选 |
| --- | ---: | ---: | ---: |
| development：采纳 / 347候选 | 26 | 96 | 127 |
| development：采纳表面纯度<99% | 22 | 9 | 0 |
| development：锚点Z RMSE / P95绝对误差 | 50.94 / 68.72mm | 13.73 / 22.16mm | 0 / 0mm |
| held-out：采纳 / 353候选 | 27 | 99 | 130 |
| held-out：采纳表面纯度<99% | 21 | 7 | **1** |
| held-out：锚点Z RMSE / P95绝对误差 | 53.67 / 70.55mm | 15.51 / 22.51mm | 0 / 0mm |
| held-out：三维锚点RMSE | 54.45mm | 15.80mm | 0mm |

按独立可用可见人物（≥100px）而非检测框计，development/held-out分别有376/382个person-source采样。要求锚点为同actor、支持纯度≥99%、独立表面Z差≤1cm时，检测与离线几何联合正确表面采纳为A 0/376、0/382，B 53/376、51/382，C 127/376、129/382；这包含检测未覆盖和几何拒绝，不冒称纯几何误拒率或在线fresh-cycle。

新held-out再次出现C纯度失败，没有重调4cm、种子或比例。三种策略的新动态采纳锚点均命中可见人体、所选支持无两个actor混入，但这不能抵消表面纯度/几何误差及旧数据的多人混入负例。160个真实空场景帧无检测框，因此没有几何候选；这是空场景检测负例，不冒称已测大量假框拒绝。多人交错/遮挡、出视野、近远距离的逐人可见源采样分母、表面采纳与误差见 `results/rgbd/dynamic_abc_visibility/{rows.jsonl,summary.json}`。C的0误差来自同一理想MuJoCo渲染器的实际采样深度与独立actor隔离depth一致；不等于零实体误差、独立传感器精度或概率校准。A/B独立参考取最近raster像素，另有最多半像素离散差。

**正式唯一几何方案继续是A：原C++ production ROI；保留A不表示A通过本轮新几何或运动资格。** B/C只在离线研究工具中，不创建第二正式几何owner，不进行C在线推广，不再扩候选。`results/rgbd/geometry_abc/{rows.jsonl,summary.json}`保存历史比较。新动态A/B/C离线计算P95约0.472–0.570 / 0.195–0.197 / 0.591–0.617ms；这是Python/OpenCV研究成本，不是C++生产或Pi5预算。成熟实现的Borrow/Adapt/Reject、实际OpenCV5.0.0源码链接及工具边界见 `results/rgbd/upstream_decisions.md`；四个曲面、断层、invalid与背景反例测试通过。

## WP3：真实在线连续观测

同一固定dev_sustained场景、原YOLO checkpoint/ByteTrack、原C++ gate/TF、AMCL/Nav2 SHADOW与冻结控制分别运行8/15Hz各30s。source与host采集年龄不改，真实渲染，不补帧或外推。默认sandbox的socket受限尝试单独保留，正常本机socket窗口使用独立目录，不混算资源。

正常网络原件在 `results/rgbd/cadence_local_socket/`。两轮均完成30000 physics步/15000 control tick、无运动租约/新权限owner，单epoch短期track ID1没有换号。每个实际rendered capture及每个Costmap status source horizon都用原始物理pose和固定route单向重建，再借原生skin渲染确定人物可见性；不插值2Hz标签。8Hz的9份、15Hz的11份已存skin逐顶点exact差均为0；实际raw留样的可见人物像素也核对到原skin。每个capture人物均有至少5003个真实可见像素，最长有效更新间隔不能解释为人物离场。

| 正常30s SHADOW / 指标 | 8Hz | 15Hz |
| --- | ---: | ---: |
| 尝试capture → 实际render/pub | 241 → 241 | 451 → 337 |
| renderer latest覆盖 | 0 | **114** |
| 实际YOLO/ByteTrack处理帧 / source秒 | 232 / 7.73Hz | 325 / 10.83Hz |
| `position_valid`且consumer接受 / source秒 | 74 / 2.47Hz | 89 / 2.97Hz |
| 可见capture分母 / 关联到同actor检测 | 241 / 232 | 337 / 325 |
| acquisition时实际最新consumer仍fresh | 23/241（9.54%） | 13/337（3.86%） |
| 有效更新source间隔 P50 / P95 / P99 / max | .126 / .474 / 5.471 / **16.000s** | .068 / .396 / 3.364 / **16.068s** |
| 有效帧host age P50 / P95 / P99 | 126.5 / 168.5 / 194.6ms | 170.8 / 194.1 / 197.4ms |
| 所有处理帧 acquisition→consumer host age P95 | 178.4ms | **245.4ms** |
| renderer queue age P50 / P95 | .175 / .767ms | 34.92 / 65.78ms |
| RGB+depth render P50 / P95 | 81.20 / 106.27ms | 84.65 / 134.96ms |
| 整图CPU（单核100%）/峰值summed RSS | 255.4% / 2.55GiB | 331.1% / 2.57GiB |
| 原physics边界RTF | .9734 | .9449 |

可见capture时fresh是实际consumer完整数组的接受时间、原采集host age、source age和逐actor检测归属的后验检查。新invalid/空数组仍清除旧人物；不将两次成功之间补成有效覆盖。15Hz虽然多了15个有效位置帧，却增加队列年龄、114次真实snapshot丢弃和过期；本profile明确拒绝提升为默认。两轮资源在独立无其他实验窗口测量，包含仿真、检测、Nav2、诊断和monitor，summed RSS可能重复共享页；不是Pi5或原新增10pp社会层预算认证。

实际local/global Costmap的status发布horizon均可exact join原50Hz物理pose，不缺source。全窗口逐可见人物fresh分别为8Hz local48/344（13.95%）、global16/70（22.86%）；15Hz local32/353（9.07%）、global7/71（9.86%）。**这些分母包含startup与finish grace；原诊断只保存最终五节点ACTIVE，没有首次ready的source时间，所以canonical“explicit readiness之后”的95% fresh-cycle数值为unavailable，不用全窗口比例冒充正式验收。** 后续工具已补readiness事件保存，但本轮新字段未实测，不据此补造旧时间。status horizon在updateCosts之后，也不等于planner读时。

8/15Hz分别有226/271帧通过同帧/时间/TF而进入原native几何；其中152/182帧为`ambiguous_depth_boundary`，74/89帧有效。数组另有8Hz 3次source-stale、3次host-stale，15Hz 10次source-stale、44次host-stale；各有退出后1次原source-timeout。TF-ready不补足有效人物位置，engineering covariance与短期ID1也不构成永久身份/物理速度界。完整ages、位置/epoch/reason、consumer和实际status证据在 `results/rgbd/online_visibility_8hz_final/summary.json` 与 `results/rgbd/online_visibility_15hz/summary.json`，逐capture标签及source均可重用。

保留分析偏差：首次名义16ms乘法重建在晚期skin出现最大2.98e-8m差并触发原exact断言；有限定位为MuJoCo逐1ms累加double与名义乘法差，重现原累加时间后全部归零，未放宽任何容差。一次汇总相对路径错误在完整标签已写后失败，原件保留；复用exact-source标签修汇总，不重复在线试验。8/15Hz外不搜索新profile，C不再扩张。连续感知资格及本轮已知其他前置项不成立，SOCIAL仍不启动。

## WP4：规划读取、缓存、BT与Action

安装Nav2 **Jazzy 1.3.12**。沿用原Smac/SocialLayer native夹具和真实 `ComputePathToPose` Action，仅软件typed anchor/TF，无controller、运动租约或实体人物。native固定相位在source age190ms更新、201ms调用实际Smac：2Hz和20Hz相位均读取仍有社会代价的缓存。提高频率不构成恰200ms期限保证。

`results/nav2_action_04/summary.json`保存真实Action反例：190ms fresh_surface更新后冻结同一grid，201ms Action仍SUCCEEDED并保持绕开anchor的路径；Smac在master mutex内生成的Path stamp为10961000000ns，原source为10760000000ns，Action期间没有Costmap update。下一2Hz update才报告source_stale/清层；fresh_empty后路径exact恢复baseline，目标四元数exact，零速度publisher。没有把GetCostmap或status到达时间当作planner读时。

原path-invalid-only BT不会为≤252的软代价自动重规划。官方PipelineSequence/RateController/PathExpiringTimer/GoalReached候选的软件断言覆盖远离目标的有限重规划、近目标抑制timer重置、路径失效与新goal、单次mock FollowPath和halt。它们不是正式NavigateToPose/任务租约/终点物理连续性验收。原正式BT没有替换。

社会偏好应只进global，local保留原物理障碍/Inflation。安装RPP的 `costConstraint` 在原参数下直接计算：输入free cost0返回0.20m/s，输入社会cost220返回0.0939873m/s，证明其会将社会cost按物理Inflation反解；这不是机器人实际速度。global-only诊断派生配置的local costmap/controller与原配置exact，未被正式launch选择。然而PlannerServer仅等cached isCurrent，Smac读取的master grid不携带逐人物source deadline；原生接口不能保证本轮200ms消费合同。**在此接口边界暂停正式SOCIAL接入**，不重写planner/controller/BT框架，不用外层缓存或延长TTL绕过。详见本工程 [Nav2审查](NAV2_CONSUMPTION.md) 及native/Action证据；前期脚本目录冲突、socket受限、fixture失败全部保留。

## WP5与原系统回归

几何、逐人连续性、planner消费期限及社会失效→唯一authority期限链没有全部通过，所以动态BASELINE/SHADOW/SOCIAL三模式物理消融未执行。无任务完成率/人物物理净距/个人空间侵入/等待或绕行改善结论；软件路径绕开anchor不当作人体物理距离。没有修改权限模型，也没有自动恢复旧任务。

本轮原系统实际回归如下，均为主机软件/MuJoCo，pytest、CTest与外层wrapper有重叠，不相加计coverage。

| 检查 | 实测结果与证据 |
| --- | --- |
| build/install | 原流程九包通过；`results/regression/build_{summary.json,workspace.txt}` |
| 全量pytest | **673 passed / 46.32s**；`regression/{pytest.txt,pytest_junit.xml}`；后续0actor provenance仅增加manifest字段，4项定向测试另通过，不重复全量 |
| colcon | **801 tests / 0 errors / 0 failures / 0 skipped**；`regression/colcon_test_result.txt` |
| C++ Runtime/C99/ReferenceBlock | 原baseline/radial/safety/dynamic/stream五套通过，199300仲裁tick；`regression/native_summary.json`及逐suite原件 |
| 原空间DDS协议/MCU撤权 | 10项原协议通过，原HARD_STOP撤销旧resume/reference通过；`regression/{spatial_protocol,mcu_revocation}/summary.json` |
| 原82s SLAM | 820/820 source-time TF，位置RMSE1.109cm、地图geometry P95=5.975cm，原控制/权限/保存加载全部通过；`regression/slam/mapping/{summary,evaluation}.json` |
| 原正式app/Agent/Nav2 | 两次服务台均实际COMPLETED且task不同，停后3s误差10.965/11.444cm、yaw0.01391/0.01479rad，零障碍接触/意外安全接管；`regression/formal_navigation/summary.json` |
| pending-resume取消 | 原物理夹具通过，旧authority撤销，explicit-restart窗口速度峰0.00206155m/s；`regression/pending_resume/summary.json` |
| 真无人完整RGB-D/SHADOW | 12s、6000 control tick、96帧真实发布、80个detector数组、81个consumer数组；零skin/mocap/人物检测/有效位置、两层社会grid始终空、全部底层进程正常退出且无运动授权；`results/empty_shadow/empty_functional_verdict.json` |
| 环境/成果保护 | pip check通过；source/install审计通过，1003冻结成果与47关键输入SHA保持；`results/release_audit_final.json` |

无人功能回归按运行前 `config/empty_source_regression.json` 判定。原SHADOW夹具要求有人且fresh_surface，故其原 `summary.passed=false` / wrapper exit1原样保留；没有修改该有人断言。上表空场景PASS仅指明确的零actor功能检查，不把原夹具失败改写成通过，也不认证“空检测即整个环境无人”的运行推论。

旧严格SAFETY两个时间字段parity约3.428e−12>2e−12的FAIL、旧新增整图CPU10.05165pp>10pp的FAIL均保持。新8/15资源比较不是原OFF/SHADOW成对预算重认证。原历史160ms DDS身份缺口与正式app watchdog因果仍未决；本轮无新同型故障，不用新回归取代历史失败。没有重跑旧10×60s+2×180s稳定性批次，沿用其原实测边界。

## Modified files与输入、处理、输出

增量以 `results/initial_manifest.json` 和最终变更清单为准，不把开工已有dirty改动归本工程。

| 模块/工具 | 输入 → 处理 → 输出 |
| --- | --- |
| 原 `prepare_rgbd_model` / `RGBDSession` | 显式actors=[] → 移除人物body/skin并处理空topology → 同一RGB-D源的真实无人观测；不改plant/控制 |
| `observable_encounters.py` | 固定route/原资产/相机与历史物理姿态 → 原生RGB-D、逐actor skin隔离、collision距离、原detector → separate sensor/posthoc/逐人分母与历史exact join |
| `classify_encounter_occlusion.py` / `summarize_observable_encounters.py` | 已存同源sensor/posthoc/原检测和native输出 → 原生geom-ID归因及诊断多数表面匹配 → 货架/人物/robot遮挡、明确unknown与逐人拒绝原因；无运行时输入 |
| `test_observable_encounters.py` | 实际空场景overlay、mocap/static穿透反例、可见/遮挡/同深度歧义及固定manifest → 检查相机/plant保留、actor真移除、距离与标签语义 → 4项通过 |
| `encounter_rgbd_geometry.py` | 原RGB/depth/K与检测 → 固定A/B/C、之后独立标签评价 → 全正负例/误差/纯度/拒绝，不反馈生产 |
| `run_encounter_rgbd_cadence.py` | 固定场景与8/15Hz相机配置 → 原完整SHADOW诊断 → source/detection/native/consumer/costmap/resource与trace |
| Nav2 native扩展 / `verify_social_deadline_action.py` | software typed anchor与原SocialLayer/安装Nav2 → deadline前update/后实际规划、缓存清除、原生BT/RPP调用 → 消费反例，不请求motion |
| 原audit/regression工具 | 原锁定输入与安装artifact → 仅增加本工程成果目录白名单 → build/冻结保护/原回归原件 |

生产改动仅零actor支持；另外增加诊断日志字段、软件测试、固定配置及文档索引。最终文件与SHA以收尾清单为准。

成果整理只移除本轮新增工具的4份bytecode缓存，保留全部成功、失败、sandbox与重建偏差证据。Nav2首次默认colcon日志已核Owner后迁入本工程并恢复原链接。MuJoCo曾自动追加根 `MUJOCO_LOG.TXT`；以开工SHA查得15484-byte原前缀并exact恢复，57428-byte追加另存 `results/mujoco_log_appended.txt`，核验见 `results/mujoco_log_recovery.json`。没有删除或重写用户原日志内容。

## 偏差、剩余问题与下一阶段判定

本轮没有获得新的正式生产几何算法或社会物理行为。交付的是可重跑动态场景、独立表面/可见性评价、失败的唯一候选和明确的原生planner接口反例。2Hz离线可见采样不认证连续可见性；有限capsule检查不认证全身占据/移动机器人安全；理想渲染不认证D435材料/invalid-depth/时钟/外参、Pi5热/算力或STM32物理IO/制动；GUI未验收。

正式SOCIAL保持 **NO-GO**。允许复用本轮场景与原感知模块做诊断，不自动开始下一工程。感知表面归属/连续性的责任在原感知链，planner消费期限的责任在Nav2原生网格/规划接口，两者不能互相补偿。唯一运行运动权限仍在既有MotionAuthority；缺失资格不能由SocialLayer或通信bridge恢复。

文字交付目录：`C:\Users\29603\Desktop\CompanionBot\stage report\Observable_Encounter_V1\`。仓库是唯一演进正本；独立副本/SHA与可达性以 `results/report_delivery.json`为准。原始配置、图像、历史、trace与资源留本工程results，不覆盖旧证据。
