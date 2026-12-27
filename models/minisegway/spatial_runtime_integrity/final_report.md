# Spatial Runtime Integrity & RGB-D Observation Qualification

2026-10-27。仓库正本：`/home/kylian/projects/CompanionBot/models/minisegway/spatial_runtime_integrity/`。本文所有 `results/` 均以该正本目录为基准，桌面只交付报告独立副本，原始证据在仓库。原始配置、成功、失败和中间诊断不覆盖历史工程。

**正式 SOCIAL 运动资格仍为 false，下一阶段 Social Navigation 物理执行为 NO-GO。** 本工程不把未复现的空间故障判成已修复，也不把离线几何改善判成完整人物观测资格。Gate A 的历史根因仍需可审计地区分；Gate B 建立有限独立评价数据；Gate C 仅评价原预注册窄 ROI，未更改生产几何；Gate D 当前采样、有效率和 global 缓存不满足完整时效资格。条件式社会物理消融不启动。

## 保持的合同与证据范围

MuJoCo physics 1ms、MCU control 2ms、冻结 LQR、Q actuator OFF、共享 C99 Safety、C++ MotionAuthority/TwoPathProducer/ReferenceBlock、SLAM Toolbox/AMCL/Smac2D/RPP、单台 D435 参考路线与现有 2D LiDAR、Pi5/STM32G474 目标平台均保持。唯一正式 app 与 Agent/Supervisor、PersonObservation/SocialLayer 权限不变。没有增加运动 owner、Controller、摄像机、深度网络、外推、旧点保持、自动重启或宽松期限。Legacy YOLO Depth/自制双目不恢复生产消费。

初始已有大量未提交改动，见 `results/initial_manifest.json`；不把旧 Native/RGB-D/Social 成果归为本工程增量。预注册及输入 SHA 见 [experiments.json](/home/kylian/projects/CompanionBot/models/minisegway/spatial_runtime_integrity/config/experiments.json)、[rgbd_qualification.json](/home/kylian/projects/CompanionBot/models/minisegway/spatial_runtime_integrity/config/rgbd_qualification.json)。原 Social acceptance、120000000ns source gap、200ms 双年龄与逐可见人物 95% fresh-cycle 保持。历史严格 SAFETY 时间 parity 及整图 CPU 预算 FAIL 均保留。

机器可读的[最终资格判定](/home/kylian/projects/CompanionBot/models/minisegway/spatial_runtime_integrity/qualification.json)绑定原始证据与最终回归；它是本工程判定，不替代正式launch资格文件或MCU运动授权。

所有实体相关数值仍未认证。仿真 source-time 连续不等于 host 500Hz 实时，运行成功不等于 Linux 硬实时；同进程/同 boot 的时钟映射只用于对应运行，不能跨重启相减。

## Gate A：分别调查两个历史故障

### A：真实 publication 身份缺失

历史原件是 `../social_navigation_reliability/results/frame_accounting_final/production_spatial_gap.json`：同 epoch/GID，Header 620→780ms，writer 31→39，缺 7 个 reader 所见 publication 身份；最大已保存 callback hiatus 为 344.711296ms。整数 160000000ns 超过原合同，原 reader 正确拒绝。

安装版 Fast DDS 的 `StatelessReader::change_received` 在 history 接纳变化后记录 reception timestamp，rmw 将其传入 MessageInfo。因此历史 DDS reception 聚集说明停顿涉及 history 接纳或更早边界，不能仅解释成“history 中已有全部数据，用户 executor 没 take”。它仍不能区分 transport、middleware 锁、接收线程或 OS 调度，不能从五帧 burst 断言队列实测容量。

官方版本依据：[Fast DDS2.14.6 reader](https://raw.githubusercontent.com/eProsima/Fast-DDS/v2.14.6/src/cpp/rtps/reader/StatelessReader.cpp)、[rmw_fastrtps8.4.4字段映射](https://raw.githubusercontent.com/ros2/rmw_fastrtps/8.4.4/rmw_fastrtps_shared_cpp/src/rmw_take.cpp)。Borrow原reader/MessageInfo身份；Adapt有界诊断和有限归因；Reject把API返回或reception timestamp当packet capture、以QoS扩容掩盖未决停顿。

### B：clock 推进时 watchdog 先执行

历史正式 Nav2 在 readiness 前失败：accepted/callbacks=46，先前最大 source gap 20ms，但 `spatial_source_timeout_while_clock_advances`；旧失败路径未保存 watchdog 当时的完整队列/调度证据，不能追溯确定根因。

新增 test-only 真实 DDS 夹具直接复用原 reader 源码和构建参数，固定三 case 各一次，结果在 `results/executor_order_mechanism_buildfix/summary.json`：正常运行 50/50 CLOSED；150ms executor 停顿且 source/clock 一起暂停 50/50 CLOSED；同样停顿而 source/clock 继续每20ms发布，reader accepted10、最大 gap20ms、零数据拒绝，随后 watchdog 同型失败。clock 从200推进到340ms，executor 停顿实测约150.123ms。独立 clock thread 与 timer 优先调度可以产生该机制；这不是历史 B 的实际归因，也不说明长时间没有新 consumer 输出时失效关闭是错误。未为此修改 watchdog、QoS、线程权限或期限。首轮 fixture 编译失败及修正日志保留。

该机制与安装版 [rclcpp28.1.21 TimeSource](https://raw.githubusercontent.com/ros2/rclcpp/28.1.21/rclcpp/src/rclcpp/time_source.cpp)、[Executor](https://raw.githubusercontent.com/ros2/rclcpp/28.1.21/rclcpp/src/rclcpp/executor.cpp) 实现一致。Borrow既有clock/executor；Adapt test-only调度故障验证；Reject停clock、重盖Header或未经生产证据即改调度器。更细审查见 `results/audit/spatial_evidence_review.md`。

### 新增时序证据与调查边界

实际链为 physics/control observer → SpatialSession 50Hz snapshot → 原 latest 槽 → rclpy publish API → DDS → C++ reader → 原 odom/TF/joints → Nav2。默认关闭的 `COMPANIONBOT_SPATIAL_TRACE_DIR` 开启后，分线程有界内存记录，worker 停止后导出；producer 每线程131072条，reader65536条，覆盖/溢出明确计数。记录 physics tick、原 source double 按原 Header 规则转换的整数 ns、control sequence、创建/入队/覆盖/出队、publish 尝试与返回、reader MessageInfo/GID/writer sequence、接纳/拒绝、executor/watchdog/CPU/空间输出返回及 pacing。没有新 stamp，没有重发旧状态。

`publish return` 是 API 边界，不是 wire 发送证明。callback 可并发早于 publisher 记录 API return，负的该差值不等于负传输延迟。DDS realtime 与 host monotonic 分开；跨进程 host 差只在 CLOCK_MONOTONIC 包围映射和同运行 provenance 下计算。现字段 `tf_publish_return_steady_ns` 在整套 odom/TF/joints 方法返回后采样，是这些 API 已返回的上界，不能解释成单独 TF 调用的精确 return。

watchdog trace 的 ROS 时间在入口采样，条件在 Graph 查询后再次读取 clock；入口时间不一定等于实际 timeout 条件的读数。当前记录不能把 Graph 查询阻塞期间的 clock 进展归因到某个具体锁。已有每0.5s的资源采样提供 per-TID CPU/context-switch 累计数，不能从 wall−CPU 差声称纯 GIL/OS/锁等待。

正常 socket 的 `results/formal_trace/` 完成原60s正式 app/Nav2两次服务台任务与正常退出：3000/3000接纳、精确 producer join、零 writer 缺口。`results/shadow_trace/` 原RGB-D+Nav2 SHADOW 60s亦3000/3000接纳、零缺口。后者存在约799.6ms host callback 间隔，并有约799.5ms producer publication 间隔；相邻 source 仍20ms。这是必须保留的 host 停顿，不能称为 A 重现，更不能以 source 连续认证 host 实时。

最初 `results/baseline_formal/` 也完成原任务，但默认 sandbox 的 AF_UNIX send/INET bind 实测 EPERM、getifaddrs受限；它与正常本机网络不是等价测试。后续运行明确使用允许本机 socket 的环境。原失败与正常网络成功都保留。

**当前没有经过证据确认的生产调度/transport 根因修复。** 诊断替换高频 JSON 格式化为固定 POD ring，是有界观测实现，不宣称解决历史 A/B。有限重复成功不能删除历史阻断；不得由本报告推断所有负载稳定。

## Gate B：有限独立可见表面数据集

数据、采样分母及独立复核以 `results/rgbd_dataset/qualification_review_final.json` 与 `results/rgbd_findings.md` 为准，原summary和首次review保留。历史三份同场景运行保存93个 raw 帧，其中90个具有严格同 epoch/sequence/source 的检测和评价输入；3个缺确切关联的帧保留为排除项。三轮重复不能算三个独立 held-out 场景。原人物动画按16ms更新规则重建 posed skin，先在全部51份历史 skin 上逐顶点 exact 核对，最大差0，再用于单向 post-hoc 标签。

新补集在实验前固定12个 scene（development/held-out 各6）×两个动画相位，共24帧；同一原 Bookstore/人物资产、相机/K/外参来源、原 YOLO/ByteTrack RGB 输入。覆盖预设近远、左右边缘、朝向/动画、背景、重叠与前后遮挡。两帧检测无框也保留。历史177个候选×两策略=354次ROI评价；独立31候选×两策略=62次，总416次，不将策略数算成独立样本数。

在生产算法原 stride-2 网格上逐采样像素标记同一最近可见 skin、其他人物、前景遮挡、无人物射线背景、invalid/unmatched 几何等；保留全部比例和候选负例。未采样像素不作认证。GT只在独立渲染/评价文件使用，不进入 detector、Depth、track选择、TF估计或生产控制。

存在干净采样网格的人体曲面因 support 门禁而拒绝的明确见证：历史sequence48/track3的440个采样点均为同一可见skin，但support=.78636；独立development `dev_middle_front_0` support=.70635；窄ROI held-out `test_edge_right_0`仍因support=.76786拒绝。也存在输出锚点射线完全不命中人物、median约7.1–7.4m的背景负例（`dev_far_side_0/1`）。这些只证明各自采样/锚点的事实，不能把全部 `ambiguous_depth_boundary` 宣布误拒，也不能把任何含背景/多人像素的 ROI 一律宣布绝对不可测。ray 最近人物标签不等于 ByteTrack 的真实身份。

未覆盖完整跨时身份、长遮挡换ID、移动人物epoch切换、不同人物/服装/材料总体、实体invalid-depth统计与每个Costmap周期的独立可见性。这是可独立评价的有限数据集，不是完整人物/硬件认证。

现有历史数据另完成一次有限temporal复核（`results/rgbd_temporal_coverage.{json,md}`）：三个真实run各单epoch，均有ID1于4.376s消失、ID3于5.750s出现，中间10个实际detector数组仅有ID2。严格采样表面见证在4s的ID1和6s的ID3均属于同一个rendered actor0，证明有限端点的换标签事实；5s的ID2窄ROI同时含actor1的198点与actor0的121点且子门禁通过，是多人合框/归属未决的保留负例。没有把稀疏端点补成整段可见性/永久身份，也没有将三个startup epoch当作运行中epoch切换。typed epoch故障夹具只认证软件拒绝合同。

离线生产子门禁还与实际native输出对齐（`results/rgbd_geometry_native_alignment.{json,md}`）：177候选中159个有exact epoch/sequence/track/source且consumer新鲜可比较，16个有效、143个同reason拒绝，布尔全部一致；其余18因源/consumer失效不可比较。已存median/MAD/support数值差最大0，只限这些保存记录，不宣称NumPy与C++浮点实现bitexact或完整在线资格。

## Gate C：唯一有限候选，生产不提升

只比较旧预注册窄ROI（横35–65%、纵20–45%）与原生产ROI（横30–70%、纵20–65%），保留原有效比例、median支持、MAD和overlap子门禁。生产时间/TF/epoch合同未改；离线候选没有取得这套完整在线验证。没有继续搜索ROI或替代模型。

离线depth+overlap子门禁，历史通过18/177→96/177；独立development通过6/14→10/14，held-out通过0/17→7/17。窄ROI held-out接纳锚点的 ray optical-Z RMSE约21.17mm、P95 absolute约30.71mm，development约13.36mm RMSE。这些仅对应同锚点射线最近 posed skin 的Z误差；不能当作人物中心、完整三维/body几何、永久身份或校准协方差误差。

窄ROI仍有误拒及混入/多人归属未决，未跑完整在线 TF/TTL/Costmap 候选，没有制造候选有效Hz、consumer采纳率或CPU/RSS数值。**候选不进入生产，停止进一步模型/参数研究。** 原生产几何和所有负结果保留；表中离线改善不改变 motion qualification。

## Gate D：完整时效不合格

旧30s逐帧分析的最终边界复核和本轮60s实际consumer见 `results/rgbd_timeliness_review/`、`results/rgbd_current_shadow_timeliness.json`，更早的timeliness输出原样保留。不能用数组Hz或有效帧P95代替逐人覆盖。

本轮60s source 中实际42个有效位置帧，仅0.70Hz；有效帧host-age P50/P95/P99约124.628/129.089/130.939ms，最小剩余TTL约68.499ms。track2已观察有效样本source gap P95/P99/max约0.4744/1.19472/1.374s。最后一个有效source为10.626s，到60s有49.374s右删失“没有新有效位置更新”的窗口；没有连续独立可见性分母，不能把它擅称49.374s持续可见漏检或精确TTL过期时长。

独立重复批次进一步保留长段负结果：十个60s窗口只有32–42个有效位置帧（0.533–0.700Hz），两个180s窗口只有41/42帧（0.228/0.233Hz）；12轮最后有效source都为10.626s，180s末端没有新有效样本更新的右删失窗口达169.374s。逐人、Costmap、年龄与资源明细见 `results/campaign_analysis/{summary.json,findings.md}`。不把这个窗口冒充已证连续可见性，也不能用早期有效帧年龄分布掩盖它。

实际local 32/649次update有fresh surface，global 0/131。这是全部update分母，不是逐可见人物95%覆盖。TF成功只证明已处理几何帧的source-time覆盖，不能补不可用人物位置。工程协方差不是标定概率置信界。

8Hz周期125ms、假设恒定130ms到达延迟，即使每帧有效也仅剩70ms有效窗口，理想连续覆盖约56%；95%理想覆盖所需恒定延迟≤81.25ms。此算式是采样示意，不是用P95推导未来最坏保证。当前低有效率进一步缩小窗口。

global原2Hz更新周期500ms，大于200ms有效期；master cost/current在两次update之间缓存。update时fresh不证明planner实际读取时fresh；加快local不改善global资格。本轮没有取得source-specific planner持锁读取时刻，GetCostmap/Layer诊断不能代替，正式社会代价读取时效继续未认证。没有延长TTL、持旧人或速度外推。

未开展新的帧率/分辨率搜索：当前独立几何/身份与global缓存/权限前置项未过，吞吐局部改善不足以给出完整资格。历史15Hz渲染失败保留。本结论适用于当前实测软件profile，不宣称穷尽D435所有模式或证明硬件路线永久不可行。

## 回归、重复观测与资源

构建使用项目绝对路径 `.venv/bin/python`，Python3.12.3及同解释器pip；沿用原env/build流程，9包实际构建通过。source/install、冻结资产与47关键输入在 `results/release_audit_before.json` 中核验：1003份冻结成果保持。

固定同软件/负载的10×60s、2×180s原RGB-D+YOLO/ByteTrack+AMCL/Nav2 SHADOW已全部完成，前后均实测干净Graph，authority epoch=0、无ACQUIRE/控制请求，无SOCIAL master merge。总960s source、480000 control tick、48000 snapshot、47999 publish API返回/reader callbacks/accepted/exact joins，零拒绝、零writer身份缺口、零已publish却未callback；所有trace无覆盖丢弃。见 `results/stability_campaign/summary.json`、`results/campaign_analysis/summary.json` 及逐run原件。

**不是零损失**：run11（180s）source2.720s/control sequence1360已入latest槽，随后tick2740时被覆盖，未尝试publish；reader从2.700→2.740s、writer135→136连续。真实40ms gap符合原120ms合同；这个已定位producer损失不是历史A复现。其余11轮最大source gap20ms。本批次最大host publish间隔954.985ms、callback954.321ms，source仍只进20ms，继续保留startup wall停顿边界。

资源采样整图CPU约278.48–308.21%（单核100%计）、峰值summed RSS约2.56–3.55GiB，含仿真/渲染/推理/Nav2/诊断；已有monitor自身约5.45–6.12%单核，观测并非零成本，采样还可能漏掉短命进程和退出尾部。既无Pi5实测，也不是原新增10pp预算的成对重认证。跨独立run只求样本/时长总数，不把不同epoch/boot的timestamp拼成连续时间。

最终实际回归如下。pytest、colcon及外层CTest存在重叠，不能相加当coverage；物理均为MuJoCo，不是实体。

| 验证 | 实测结果与证据（均在results） |
| --- | --- |
| 构建/安装 | 9包build通过，最后control/simulation时钟映射诊断增量build通过；`build/{stdout,alignment_stdout}.txt` |
| 最终全量pytest | **665 passed**，42.22s；`regression/pytest_after_fixture.{txt,xml}`。初轮664 pass/1 fail原件与`tests_summary.json`的false保留；原因是绕过构造器的旧fixture未初始化新增关闭态trace字段，仅补`timing_trace=None`后复验，原两次计时/默认不采样断言未改 |
| colcon | **801 tests / 0 errors / 0 failures / 0 skipped**，`regression/colcon_test_result.txt` |
| 原空间物理/数学 | 五场景与7000行被动ablation逐值exact，控制/源/坐标/协方差原门禁通过；C++/Python五输入共2200样本，pose/covariance最大差1.085e−19<原3e−12；`regression/{spatial_foundation,native_spatial}/summary.json`。微基准不作新提速认证 |
| 空间真实DDS/TF | 700/700 state/odom/joints/IMU，140 scan均有source-time TF；首IMU0.019s早于第一动态TF0.020s的一份历史仍unavailable，无假回填。原IMU断流、错parent/重复authority、退出清理通过；`regression/spatial_ros/summary.json` |
| 空间typed协议/边界 | 原10项通过；独立实际reader精确120000000ns接受、超1ns/逆转1ns拒绝3项通过；`regression/{spatial_protocol,spatial_time_boundary}/summary.json` |
| RGB-D真实DDS协议/consumer | 原27+5项通过，`regression/{rgbd_protocol,rgbd_recorder}/summary.json`；不替代测量物理资格 |
| 原Native五套/C99/ReferenceBlock | 全通过，199300仲裁tick，最大reference差4.163336e−17；`regression/native_summary.json`及各`native_*/cross_language_verification.json`。MCU HARD_STOP撤旧resume/reference原回归通过 |
| 原82s SLAM | 820/820扫描source-time TF；路径21.768m、地图geometry P95=5.975cm、位置RMSE=1.105cm、原地图/控制/保存加载门禁通过；`regression/slam/mapping/{summary,evaluation}.json` |
| 原正式app/Nav2 | 60s完整Action两次服务台、不同task、正常退出，3s后位置误差10.39/10.92cm、yaw约0.0394/0.0404rad，零障碍接触/非预期接管；`regression/formal_navigation/summary.json`。这是原导航回归，不是动态SOCIAL |
| pending-resume取消 | 原20s物理夹具通过，旧authority撤销，取消后恢复窗口速度峰0.00206155m/s；`regression/pending_resume/summary.json` |
| 环境/保护 | pip check通过；最终source/install/map审计及1003冻结成果、47关键输入SHA保持，`release_audit_final.json` |

新分析边界测试及软件机制夹具也有各自原件；首次fixture编译的GCC subobject-linkage失败、缺overlay的测试启动失败、离线汇总路径/tuple错误及修复后输出保留，不冒充传感器或物理失败，也不从最终结果中删掉。未用失败后替换运行取得稳定性批次通过。

原来严格SAFETY两个时间字段约3.428e−12>2e−12的FAIL、整图新增CPU10.05165pp>10pp的FAIL保持；没有改容差或用另一次有利样本覆盖。新资源观测仅为所测主机的完整图，summed RSS可能重复计算共享页，不是Pi5预算或热稳定承诺。

## Modified files 与关键输入/处理/输出

以下是相对 `results/initial_manifest.json` 的本工程增量，不是整个dirty工作区：

- runtime：`ros2_ws/src/companionbot_control/src/spatial_state_node.cpp`；simulation的 `ros/spatial_sim.py`、`runtime/spatial_session.py`、新增 `runtime/spatial_trace.py`。
- 新post-hoc/诊断工具：`tools/verification/analyze_spatial_runtime_trace.py`、`generate_rgbd_qualification.py`、`qualify_rgbd_surfaces.py`、`qualify_rgbd_timeliness.py`、`summarize_rgbd_qualification.py`、`summarize_spatial_runtime_campaign.py`、`verify_spatial_executor_order.{cpp,py}`、`verify_spatial_runtime_integrity.py`。构建后的原验证入口不变；额外原回归调用driver保存在本工程results。
- 测试：新增 `tests/test_spatial_runtime_trace.py`、`test_rgbd_surface_qualification.py`；`test_rgbd_sensor.py`仅为绕过构造器的原fixture补 `timing_trace=None`，保留原计时断言。audit/regr工具仅增加本工程结果目录白名单。
- 文档/配置：本工程两份config、qualification、唯一final_report/learning_log、CURRENT_STATE、README、`docs/{SPATIAL_STATE,RGBD_PERCEPTION,SOCIAL_NAVIGATION}.md`及`.gitignore`。最终逐文件SHA与新增/修改/未变归属保存在 `results/final_working_changes.json`。

| 类/函数或工具 | 输入 → 处理 → 输出 |
| --- | --- |
| `SpatialTrace`、`SpatialSession.observe`、`SpatialSimulation.observe/publish_pending` | 原physics/source/queue事实 → 可关闭有界tuple事件 → shutdown后producer JSONL；不反馈控制 |
| `SpatialStateNode`诊断ring | 原MessageInfo/SourceGate/odom/clock → 固定POD及可选有界完整trace → 原odom/TF/joints与退出证据；原门禁不变 |
| `analyze_spatial_runtime_trace` | exact epoch/sequence/Header及映射/资源原件 → 事实关联、未知和独立pacing分析 → posthoc JSON；不制造writer身份 |
| `verify_spatial_executor_order` | 原reader源码与真实DDS → 三项有限调度机制夹具 → 机制证据；不替代历史归因或正式ELF |
| `verify_spatial_runtime_integrity` | 固定源码/配置/ELF、原SHADOW组合 → 串行干净启动与source/reader/authority检查 → 每轮证据、首失败停止 |
| RGB-D生成/表面/时效/汇总工具 | 原像素、真实RGB检测、确切source与独立posthoc skin/status → 固定数据集/候选评价 → 全部正负例及缺失资格；不进入生产 |

只对原audit/regression工具增加本工程独立结果根，不改变原默认测试和门槛。工程新增配置、分析测试、成果ignore、本文/learning、CURRENT_STATE及相关合同索引属于增量；具体最终文件SHA见收尾清单。没有commit/push、GUI或未确认Owner清理。

## 最终判定、偏差与剩余问题

- Gate A：新链路证据与有限机制验证完成；历史A的具体停顿/丢失位置、历史B实际因果仍未决。保留阻断，不为通过而改runtime合同。
- Gate B：有限独立评价集建立；完整身份/中断/逐cycle可见性与实体统计未覆盖。
- Gate C：一个原候选离线改善，不推广生产，不追加候选搜索。
- Gate D：当前profile的覆盖与planner实际读取资格不成立；未给硬件路线下永久不可能结论。
- 条件社会闭环：不启动。社会失效到唯一权限deadline链仍未实现/验收，不添加无法验收的第二状态机；SOCIAL授权false。

**NO-GO：不进入下一阶段Social Navigation动态物理研究。** 后续应先以独立工程明确空间调度阻断、可信人物归属/可见性与global实际读取期限，再决定是否值得进入社会行为；不是换硬件/网络/Controller或继续自动调参。

无实体D435、Pi5、STM32执行/时钟/热稳定/物理制动验证；无GUI人工验收。桌面文字交付目录为 `C:\Users\29603\Desktop\CompanionBot\stage report\Spatial_Runtime_Integrity_RGBD_Qualification\`（WSL `/mnt/c/Users/29603/Desktop/CompanionBot/stage report/Spatial_Runtime_Integrity_RGBD_Qualification/`）。两份报告使用独立文件副本，SHA与非同一文件检查记录在 `results/report_delivery.json`；仓库为唯一演进正本。
