# Social Perception & Human-Aware Navigation V1

更新：2026-10-27。正本：`/home/kylian/projects/CompanionBot/models/minisegway/social_navigation/`。当前交付范围为仿真与主机软件。**正式 SOCIAL 运动验收未通过，动态行人 BASELINE/SOCIAL 物理消融未执行。** 已有观测无法持续覆盖原200ms TTL，速度方向也未获证据支持；本轮按停止条件保留阻断，不增加硬件、预测器、Controller 或后续工程。

唯一正式交互入口、AMCL→Smac2D→RPP→MotionAuthority→TwoPathProducer→共享C99 MCU Safety 保持；1ms physics、2ms control、冻结LQR/Ruckig、Q actuator OFF、ReferenceBlock与本地deadline不改。没有GT观测、单目/双目fallback、第二Agent或motion owner。未commit/push或操作GUI。

## 已实现与责任

新 `companionbot_social_navigation` 是第九个功能包。原八包分别负责事实感知、控制、估计、行为、仿真和组合，没有合适的社会costmap职责；将Nav2插件独立，避免把规划偏好塞入perception/control/simulation。包只含唯一C++ Layer及可测试的表面偏好模型。

| 类/函数 | 输入 → 处理 → 输出 |
| --- | --- |
| `ObservationGate::ingest/freshness` | typed PersonObservationArray与实际ROS/同boot host time → provenance、整数Header/source、epoch/sequence、200ms双年龄、anchor/协方差与逐人有效性 → 本帧完整表面集合或明确失效；不续位置 |
| `kernel/Kernel::cost` | 测得surface、现有footprint、工程协方差/age预算 → 有限支持Gaussian偏好 → 0或10–220亚致命代价；不恢复人体中心 |
| `SocialLayer::updateBounds` | 最新有界消息、父Costmap TF → acquisition-time位置/协方差变换、odom速度旋转、old/new世界范围并集 → 当前核/重算范围及可用状态 |
| `SocialLayer::updateCosts` | 同一快照与父master窗口 → 再查TTL/provenance、逐cell max融合或shadow只计算 → 保留253/254/255，发布标准0–100诊断grid及分段耗时/拒绝状态 |
| `activate/deactivate/reset` | 原Nav2生命周期 → 有界快照/短期方向资格清除、旧范围保留待重算、publisher启停 → 不重放旧观测，不发布运动 |
| `social_parameters` | 原唯一nav2.yaml、BASELINE/SHADOW/SOCIAL选择 → 仅在Inflation后增社会层，工程资格检查 → 同一Nav2参数组合；当前SOCIAL显式拒绝 |
| `verify_social_shadow/analyze_social_shadow` | 实际Bookstore/RGB-D/原AI/typed DDS与原Nav2 → 不申请租约的有限组合与退出后独立分析 → 原始观测、图、资源和完整控制历史对照 |

位置仍为 `visible_torso_surface`。核核心=`robot circumscribed radius + 2*sqrt(lambda_max(C_xy)) + 0.5m/s*age`，外侧cutoff距离neutral/side=0.60m、front=0.90m、rear=0.45m；峰220、cutoff10。0.5m/s是实验偏好适用假设，协方差为未标定工程假设，均不是完整人体/制动安全界。参数根据现有0.174m footprint、0.20m/s导航速度及0.6m表面净间距目标起步，未通过物理消融调优，未降低真实障碍或安全距离。

默认 `allow_directional=false`。方向代码要求可信odom速度、至少4份新连续有效ID观测、speed>3最大速度sigma且speed≤0.5m/s；遗漏/invalid/epoch清资格，不估计第二套Tracker。当前所有旧30/34个velocity_valid样本均未满足方向门禁；未知速度使用旋转不变核。当前clock mapping只认可已有仿真合同，未认证未来D435设备时钟。

## 上游与真实数据流

完整[Borrow/Adapt/Reject](UPSTREAM_DECISIONS.md)与逐文件[版本/许可/SHA锁](social_upstream.lock.json)已交付。读取social插件实际C++、HuNavSim指定v2.0的BT/行为/评价，以及本机Nav2 1.3.12的Layer、Costmap2DROS、LayeredCostmap、Obstacle/Inflation、Smac/RPP/BT源码。旧插件无TTL/epoch、update读写锁不对称、仅新bounds、空reset和255峰值均Reject；只借公式和组织。HuNav只借场景/评价思想，不安装其Humble/BT/SFM/LLM依赖；原始RA-L论文的行为、指标和passing/crossing实验也已补充核对，结果并不支持社会层普遍改善所有指标。论文只缓存于ignored资产目录，`pypdf6.1.1`仅在同一venv作离线阅读，不加入机器人运行依赖。

```mermaid
flowchart LR
  RGBD[同一Bookstore RGB-D传感器] --> AI[原YOLO / ByteTrack]
  RGBD --> GEO[C++同帧深度几何]
  AI --> GEO
  TF[原SpatialState / RSP / AMCL<br/>采集时刻TF，保留pitch] --> GEO
  GEO --> OBS[typed PersonObservationArray<br/>visible torso surface]
  OBS --> L[唯一C++ SocialLayer]
  TF --> L
  L --> SH[当前SHADOW grid/status]
  L -->|SOCIAL资格当前false| CM[原Nav2 Costmap]
  SCAN[原LiDAR / Static / Inflation] --> CM
  CM --> NAV[原Smac2D / RPP / BT]
  NAV --> AUTH[C++ MotionAuthority]
  AUTH --> REF[TwoPathProducer / ReferenceBlock]
  REF --> MCU[共享C99 MCU Safety / 原LQR]
  MCU --> PHY[MuJoCo物理]
  PHY -. 独立文件，退出后 .-> E[post-hoc评价]
```

冻结BT只在路径碰撞invalid时重规划，≤252社会cost不会使路径invalid。RPP对附加cost的缩速反解也不再具有原物理Inflation距离含义。因此本轮不声称已实现动态绕行、提前等待或舒适性改善。

## Gate 0

[完整诊断](gate0_diagnosis.md)：真实C++ reader/DDS夹具证明 Header恰120000000ns时double差为0.1200000000000001，原reader误拒绝。修复在Header整数时间比较层，超1ns和时间逆转仍拒绝，无epsilon、重盖戳、吞异常或120ms放宽。旧shm2失败未记录old/new tuple，不能追溯断言那一次的具体原因。

`results/gate0/fixed_integer_10x30/summary.json`：固定软件/配置下**10×30s全部通过**，实际reader15000/15000接纳，各最大gap20ms、0拒绝；40个受监测进程均0退出，前后Graph干净，无TF authority冲突、无navigation ingress/意外motion grant。范围是原Bookstore RGB-D＋空间组合，不能替代SOCIAL运动或长期/实体稳定认证。

## 实际shadow与资源

最终真实组合 `results/shadow_final/` 与相同30s/地图/脚本/seed/感知负载的 `results/baseline_final/` 均完成，五个Nav2节点ACTIVE、四个受监测进程0退出。没有请求NavigationControl，commands/controls received均0、authorized=false。`results/shadow_pair_final.json`保留原始摘要SHA与复算脚本，**两轮15000个完整控制history逐字段exact**；这是静止shadow隔离证据，不是运动社会消融或无人场景验收。

| 实测 | BASELINE | SHADOW |
| --- | ---: | ---: |
| 有效人物位置帧/source秒 | 1.40Hz | 1.40Hz |
| 有效位置数组wall age P50/P95/P99 | 131.2/140.6/141.2ms | 123.2/135.3/165.0ms |
| owned-tree CPU，共同采样窗口，100%=一核 | 263.8% | 273.8% |
| peak summed process RSS | 2539.5MiB | 2533.3MiB |
| planner CPU / peak RSS | 4.51% / 76.91MiB | 4.86% / 79.36MiB |
| controller CPU / peak RSS | 4.57% / 73.82MiB | 5.18% / 75.95MiB |

最终整图CPU增量10.05165个单核百分点，超过预设10点预算，**该整图CPU预算未通过**；没有放宽或再跑挑选有利pair。planner/controller合计增量约0.956个百分点、RSS峰值相加增约4.58MiB，核计算较轻不能改写整图预算结果。前一版本pair `shadow_04/baseline_01`及分析保留为诊断，不替换最终对照。单pair不支持提速结论。RSS可能重复shared pages；/proc 0.5s采样有短进程/退出尾部缺口，监测开销已计入。完整负载约2.5GiB主机进程RSS求和，对Pi5 4GB及热/持续吞吐有显著迁移风险，未认证Pi5。

SHADOW local 319次更新仅31次fresh_surface（9.72%，含启动/退出），global 65次仅10次（15.38%）；分别28/10张非空grid，最后均全零。数值差异包含bounds→costs再次TTL拒绝。此比例不是visibility-qualified逐人coverage，只说明实际update时可用窗口稀疏。Layer完整bounds+costs耗时local P95/P99=0.232/0.289ms（max0.455ms），global=0.296/0.376ms（max0.459ms），远小于原100ms/500ms周期；主要阻断是观测覆盖和几何/方向资格，不是核计算。

旧两轮12s原始数据的乐观freshness上界、per-ID gap及相对速度条件式推导见[perception_envelope](perception_envelope.md)。缺少可信最大更新gap、完整人体误差界与同场景制动trace，**没有已认证的正数最大相对运动范围**；8Hz发布不等于8Hz可信跟踪。

## Tests、偏差与剩余事项

实际最终验证如下；pytest与colcon有重复/外层，不相加作为coverage。旧两个SAFETY时间字段3.428e−12>2e−12继续FAIL，本轮未改该语义、不重跑无限优化。

| 验证 | 实际结果与本工程证据 |
| --- | --- |
| 最终九包build | PASS；`results/regression_final_build/build_summary.json`，原build也保留 |
| 完整pytest（root＋package owners） | **647 passed，0 skipped**；`results/full_pytest_final.{txt,xml}`。最初root-only622与旧643的差异已核对为原25项owner测试＋本轮4项，不删除测试 |
| 完整colcon | **800 tests / 0 errors / 0 failures / 0 skipped**；`results/final_colcon_result.txt`，最终受影响social包另复验；计数含外层 |
| Social native＋真实pluginlib/LayeredCostmap/DDS | PASS，2/2；`results/social_ctest_final.txt`、`final_social_colcon.txt`。涵盖TF、全grid保留253/254/255、移动/TTL/空帧跨phase/epoch/invalid/TF history loss、reset/resize/rolling、shadow exact、不可在线暗改policy与无motion publisher |
| 原Native五套 | PASS；`results/regression/native_summary.json`及各suite JSON。199300仲裁tick，reference最大差4.1633e−17；原阈值保持 |
| MCU HARD_STOP/resume | PASS；`results/regression/mcu_revocation/summary.json`，共享C99与colcon原native tests通过；非STM32上板 |
| 原82s SLAM＋地图评价 | PASS；41000control ticks、820/820 source-time TF，21.768m、161×161图、几何P95=5.975cm、位置RMSE=1.105cm，原门禁与TF authority通过；`results/regression/slam/mapping/{summary,evaluation}.json` |
| 唯一正式app / 原Nav2 60s | PASS；同服务台两个新task COMPLETED，3s停稳误差11.49/11.97cm，零障碍接触/意外接管；`results/regression/formal_navigation/summary.json`，原入口/离线FunctionModel、无SOCIAL |
| 原pending-resume取消 | PASS；20s物理夹具取消旧恢复，后续速度峰值0.00206155m/s，原门禁通过；`results/regression/pending_resume/summary.json` |
| 原空间DDS协议10-case工具 | **未通过**；原run与唯一独立retry均只完成前5项，第6项`uncertain_mapping`的初始有效帧未进入reader（callbacks=0/accepted=0）并startup timeout，尚未进入该项fault injection。后4项未执行。`results/regression/spatial_protocol*/`保留；不改生产门限、不继续重试、不称全部回归通过 |
| 安装态SOCIAL资格拒绝 | PASS（预期非零）；`results/social_qualification_rejection.txt`在创建Nav2进程前明确拒绝未获资格的模式 |
| 保护与版本 | PASS；1003份冻结Stage3–6及47项关键源/输入SHA未变，地图version、安装Python/msg/launch/policy、实际ELF一致；`results/final_audit.json`。Gate0全部7个固定hash与最终安装态一致，见`gate0_final_version_check.json` |

旧空间DDS夹具两次失败只能定位到“首帧未进入reader”的生产/消费发现边界，不能据此命名为DDS实际丢帧或整数时间修复回归。它没有触发时间gap异常，但其独立startup问题未解决，**本轮不宣称所有DDS启动场景或所有回归均稳定通过**。Gate0通过结论限于明确固定profile的10次完整真实RGB-D组合。

八类公平场景及所有指标已在测试前固定于[acceptance.json](config/acceptance.json)与[scenarios.json](config/scenarios.json)，含成功/失败、真实接触、实体表面净间距/侵入积分、提前减速/等待、路径/时间、速度/犹豫/急停、资源、视觉age/拒绝和MCU/reference门禁。场景为候选设计，尚待真实几何/可见性preflight；无行人且感知ON路径目前也尚缺零actor源配置。**没有执行正式BASELINE/SOCIAL动态物理任务，故完成率、碰撞/个人空间改善、运动停止/取消数据均不可提供。** 不以静止zero command冒称运动验收。

保留负结果：首个shadow目录被driver ROS_LOG_DIR预创建，未启动；shadow_02未完成AMCL lifecycle，原因未独立隔离；shadow_03诊断uint8 bytes JSON序列化异常导致主动清图退出，已修工具。软件fixture早期错误使用逆向测试clock、依赖无bounds时必有costs回调及覆盖瞬态拒绝reason，失败日志保留，按实际API语义修fixture，不改生产TTL或障碍门限。只读review发现的空人物TTL跨phase漏洞已修复并纳入fixture。最终还补齐新失效帧推进source水位、重复unavailable保持失效的反重放回归；迟到旧成功帧不得恢复位置。TF loss软件fixture明确使用可清除的动态TF历史，未把static缓存clear假设当生产失败。

当前SOCIAL launch资格明确false；观测失效需要社会能力任务通过原Supervisor/MotionAuthority等待的完整运动链也未验收，未新增owner代替。方向建模、动态绕行、突入制动距离内的人、真实D435、Pi5/STM32、长期运行、GUI人工反馈均不认证。下一步仅建议先证明现有硬件路线上的持续可信观测与几何/时钟范围，再在原权限链开展固定场景，未授权进入工程三。

## 修改文件与交付

主要新增：`companionbot_social_navigation/{include,src,test,CMakeLists.txt,package.xml,social_layer.xml,README.md}`；bringup的`social_navigation.py`、policy/qualification配置；`verify_social_gate0*.py`、`verify_social_shadow.py`、`analyze_social_shadow.py`、`verify_social_regression.py`、`audit_social_release.py`和4项配置pytest；本工程唯一报告/learning与支撑分析/上游锁、合同。主要增量修改：spatial reader/core/header/test；navigation/retail launch及bringup依赖；PersonObservationArray仅注释迁移（wire版本/字段不变）；README、运行/空间/RGB-D合同、CURRENT_STATE与成果ignore。开工已有RGB-D改动保留，不把全部git dirty归为本工程。

仓库为正本，指定桌面目录 `C:\Users\29603\Desktop\CompanionBot\stage report\Social_Perception_Human_Aware_Navigation_V1\` 只保存独立副本；最终交付状态、SHA和源/安装审计以`results/report_delivery.json`及`results/final_audit.json`为准。未将raw配置、JSONL、history、日志、图放入桌面长期报告目录。
