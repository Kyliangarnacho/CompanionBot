# 感知、权限与动态场景资格审查

本文件支撑本工程唯一 `final_report.md`，不是第二份报告。2026-10-27 的源码审查和历史离线复算均不授予 SOCIAL 运动资格。预注册门槛见 [qualification.json](qualification.json)；原 V1 [acceptance.json](../social_navigation/config/acceptance.json) 与 [scenarios.json](../social_navigation/config/scenarios.json) 保持正本，使用 SHA 和 JSON pointer 引用，不复制为另一份可独立修改的门槛。

## 当前可证明与不可证明的范围

原 200ms source/wall 双年龄、95% 的逐可见人物实际 Costmap cycle 覆盖、对称核、零人物/静态障碍接触、原控制/MCU 门禁均保留。个人实体表面净距 0.6m 是工程礼让指标，不是已经证明的制动距离。旧 V1 要求至少两类场景侵入时间降低 20%；本轮用户的总体成功目标是至少一类预先确定的动态场景改善。交付必须分别判定，不能用达到一类目标将旧两类验收改为 PASS。

当前能证明的运动范围仍为 **无已认证的正数最大机器人/人物相对速度**。同样没有已认证的最小实体净距或未来最大观测中断时长。有限运行的 P95、P99、最大 gap 只能描述已经发生的样本；发布 8Hz 或一度收到 fresh_empty 均不能建立未来持续观测上界。

对具体场景，应核对 `D_available >= E_geometry + V_relative*(A+G+T_decision) + D_stop + V_person*T_stop`，若允许人物加速须另加相应有界项。`E_geometry` 要由完整人物实体/关联误差界支持，不能用 torso surface 到 actor origin 的单次差补固定半径。`G` 若不能证明未来有界，必须由既有唯一 authority 在原有效期到期时撤销并证明实际停止过程；不能外推旧位置。当前感知失效接入尚未实现，不能用这条条件式给出数字证书。

## 真实责任链及最小正确接入点

| 当前实现 | 已有行为 | 社会能力缺口 |
| --- | --- | --- |
| `BehaviorSupervisor.submit/poll/_apply` | 唯一任务 ledger；先核机器人 readiness，GUIDE_TO 交唯一 navigation backend；STOP/WAIT 取消原任务；旧反馈不能复活 terminal task | `BehaviorRequest` 没有社会能力字段，不能假定所有 GUIDE_TO 已要求/监控社会感知 |
| `Nav2NavigationBackend.start/monitor/cancel` | 显式 ACQUIRE 后发单一 NavigateToPose；每约350ms RENEW；RENEW拒绝时 STOP 再 cancel Action；取消先撤权后等 Nav2 回执 | 没有 PersonObservation 或 Layer 生命周期输入；仅持续 RENEW 不证明社会可用 |
| `NavigationIngressRuntime::health` | controller 唯一 GID、scan、odom、map→odom、AMCL covariance 汇总到原 `MotionAuthority::update_health`；50ms wall timer，命令/服务时另查 health | 没有 RGB-D/person/Costmap layer 输入；generic health timeout=350ms 不能替代采集起算的200ms社会输入期限 |
| `MotionAuthority::update_health/check_locked/stop_locked` | health=false 即撤销 task/source/latest intent，推进 authority epoch，产生单一待处理 STOP；失效 owner 的 RENEW 不能重新获取权限 | 社会 deadline 尚未由这个 owner 消费；不应新增第二 owner 或让 Layer 发停 |
| `NavigationRuntime::motion_step` 与共享 MCU C99 | 消费同一个 authority 的撤销；撤销 ReferenceBlock，进入原安全制动；新显式 authority epoch、原生 MCU recovery 条件及物理 gate 决定能否恢复 | 原机制可复用，但未验证社会输入断流到实际物理停止的组合 |
| `SocialLayer` / `ObservationGate` | 每帧完整替换；source/host/TF/epoch gate；原 TTL、无位置不续旧点；清本层 old bounds；不发布运动 | `current=true` 在 SHADOW 下只表示不阻碍基础导航；fresh_empty 也只说明本帧无有效人物，不是环境无人证书 |

最小正确方案是：显式社会任务策略由既有组合传至原 native ingress；在同一个 ingress 汇总感知与 Layer 生命周期可用性，并交原 MotionAuthority 强制原采集 deadline。Observer/Layer 只报告事实，Supervisor/Backend 保留任务与 Action owner。失效先撤销，再由原 Backend 终止 Action；恢复只更新能力状态，不重新发 ACQUIRE、旧 goal、旧方向、位置或 MCU resume。这里是待实现方案，本轮若 Phase A 或身体/时效资格失败就停止对应运动分支，避免增加未可验收的权限代码。

不能只在 Python monitor 每350ms查一条诊断后发 WAIT：这既延长了原200ms有效期，也会把 executor 停顿转移给邻接模块。预注册要求有效期到期后≤50ms完成既有 authority 撤销，并另测 executor 卡住时仍失效关闭；未通过前该数字是目标，不是调度保证。

此外，200ms目前只在Layer的bounds/costs更新阶段检查。原global Costmap为2Hz，master社会cost与`current_`可缓存到下一update；planner读取`isCurrent()`不再检查采集年龄。正常500ms周期中，update时恰近200ms的输入，其旧cost在下次清除前可能对应近700ms source age；调度停顿不能视为有界。详见 [Nav2 cache/TTL审查](NAV2_DECISION_ANALYSIS.md)。这不改变原200ms合同，却说明当前实现不能证明所有planner读取均遵守该期限；不能以“下一次update确实清了”替代正式运动的端到端时效资格。

## 失效状态表

| 观测事实 | 规划层输出 | 需要社会能力的任务/恢复要求 |
| --- | --- | --- |
| 来源、同步、时间和 TF 有效，人物位置可信 | 当前采集帧的对称表面偏好 | 还需 Layer/Costmap ACTIVE 与完整资格；可用输入本身不授权运动 |
| 新鲜合法空数组 | 清本层代价；标记 fresh_empty | 只证明本次无检测。已知人物突然遗漏或可能遮挡时，不能认定其已离开并继续旧任务 |
| 检测有人但所有位置 invalid | all_positions_rejected、清旧代价 | 位置不可用；原 authority 等待/停止并撤销旧任务 |
| 部分人物 invalid/消失/ID改变 | 只保留本帧各自可信位置；遗漏者立即撤销方向资格 | 任务覆盖判断不能因“还有另一个人有效”而掩盖遗漏者；禁止持旧点/速度续轨迹 |
| 人物确实离开视野 | 传感器只能证明当前视野中的测量；无跨视野人体保证 | 旧任务不可因 fresh_empty 自动重放；重新运动须新显式任务/epoch与重新通过当前能力检查 |
| RGB-D、detections 或 PersonObservation 断流 | 下次Layer更新复核原采集200ms门禁并清代价；两次更新之间master仍可能缓存，不重盖戳 | 既有 authority deadline 到期撤销；不依赖“最后一次成功的诊断”续命；该接入尚未实现 |
| source/host 时钟不可比较、TF缺失、epoch改变/反转 | unavailable；清本层及方向历史 | 新 epoch 不继承旧授权；能力恢复也不自动恢复旧 Action |
| Costmap inactive、update失败、Layer进程/诊断断流 | 不能认定社会偏好已经采纳 | 需要社会能力的任务必须等待/停止；不能仅因 camera 正常而绕过 |
| 用户STOP/CANCEL、任务切换 | 按原 owner 取消 | 撤销优先于Action回执；旧task/goal/恢复窗口不可复活 |
| 独立MCU故障 | 原本地安全链接管 | 社会输入恢复不得清除独立故障、代发heartbeat或物理arm |

其中“不能证明无人”与“位置 invalid”是不同事实，但都不能成为社会任务继续运动的证明。任务允许几何导航降级必须是明确策略且报告 social unavailable；当前 SOCIAL资格不能以隐式降级获得。

## 历史真实制动 trace 的离线复算

输入是 Native Runtime 已保存的八项 Bookstore 固定方向物理夹具；完整 SHA、2ms采样派生CSV及定义在 [braking_prior/summary.json](results/braking_prior/summary.json)。复算工具为 [analyze_social_braking_prior.py](../../../tools/verification/analyze_social_braking_prior.py)。本次没有新仿真或 motion grant，GT仅退出后离线读取。

| 原夹具 | MCU takeover时刻(s) | 实际初速(m/s) | takeover后最大平面位移(m) | MCU SAFE_HOLD耗时(s) | 纵向物理速度持续≤0.03m/s耗时(s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| STOP / WAIT / CANCEL | 6.000 | 0.2051 | 0.20244 | 2.052 | 3.460 |
| command_expiry | 6.200 | 0.2053 | 0.20259 | 2.052 | 3.492 |
| lease_expiry | 6.660 | 0.1989 | 0.19698 | 2.052 | 3.222 |
| scan/localization health loss | 6.000 | 0.2051 | 0.20244 | 2.052 | 3.460 |
| cancel_during_resume（首次停止） | 6.000 | 0.2051 | 0.20244 | 2.052 | 3.460 |

“持续”指直到下一次显式 ACQUIRE 前的所有剩余记录均不越阈，且至少还有0.5s观察窗口。STOP首次出现连续0.5s低于0.03的起点为7.518s，随后仍越阈，不能据此宣称停稳。全区间累计平面路程约0.276m；与最大前向位移约0.202m不同，制动后余振必须如实保留。≤0.02m/s持续阈值要4.212–4.300s，不能把MCU状态切换当成物理零速。

八项trace中第一份存储SAFETY参考位于takeover后约2ms；这是冻结control tick采样分辨率，不是包含真实DDS、Action、sensor callback或主机调度的延迟上界。command/lease在6s停止注入后分别至6.2/6.66s才takeover也反映各自watchdog合同，不能借来满足社会200ms有效性。

这些历史夹具无最终RGB-D/Nav2 Action负载，且基本直行、单次初始状态，不认证满速度、转向、不同payload、急突入、Pi5或实体制动。原 `safe_max_deceleration=0.5m/s²` 与 jerk=0.8m/s³ 是限制，不是可立即获得的恒定减速度，不能代入 `v²/(2a)` 取代以上物理trace。

本轮预注册的新制动实验目标是：同最终负载、nominal0.20m/s直行、实测初速≤0.21m/s且yaw rate≤0.02rad/s，takeover后最大平面位移≤0.25m，真实物理速度≤0.03m/s并持续至新授权的耗时≤4s。该目标以既有有限结果留工程余量，尚未实测本轮组合，也不是未来上界。其他初始条件必须另行预注册，不通过放宽目标容忍失败。

## 八场景 preflight 与停止边界

保留八个候选原路由、seed42、每模式三次；BASELINE/SHADOW/SOCIAL均保持相同感知与诊断负载。静态preflight工具 [verify_social_scene_preflight.py](../../../tools/verification/verify_social_scene_preflight.py) 仅对原人物contact capsule与Bookstore静态几何采样，原始结果见 [scene_preflight/summary.json](results/scene_preflight/summary.json)。它不调用 detector、renderer、ROS或physics step，不是动态导航物理验收；固定机器人原点的几何FOV探针也不等于实际动态可见性。

| 原候选场景 | 还须成立的条件；不成立即标blocked |
| --- | --- |
| single_head_on | 同一Action下确实发生迎面交会，人物在当前相机覆盖内且满足逐人95%fresh-cycle；实体净距和礼让/减速由真实轨迹证明 |
| single_crossing | 固定actor时间确实穿越机器人实际路线；不能将不相遇的成功到点算作避让改善 |
| stationary_at_shelf | 人物确实位于原货架旁、原接触几何不改；新位置/朝向不影响原到点yaw门槛 |
| two_crossing_occlusion | actor之间无实体穿透，实际图像发生遮挡；遗漏/换ID撤销方向，不用GT修关联 |
| temporary_narrow_aisle_blockage | 必须测原通道实体自由宽度并证明符合单列阻塞；原候选坐标未证实为狭窄通道，不能凭名字认定 |
| person_leaves_clear_old_cost | 本层TTL/下次update清旧代价，静态/激光障碍保留；人物离视野后新显式任务才能继续 |
| observation_faults | source drop/invalid/new-ID逐项独立注入；需要原authority→ReferenceBlock→MCU→物理stop证据。软件fixture与物理遮挡分开 |
| no_people_baseline_equivalence | 原source和model-preparer均要求1–4actors，零actor会拒绝。Render OFF不满足同感知负载；未新增并验证零actor支持前保持blocked |

这次静态采样的七个有人候选均未发现contact capsule对静态家具或彼此的穿透，**不能据此宣称场景preflight全部通过**。`single_head_on` 的原路由最终停在ROS `[0,0.2,0]`；机器人固定于原始spawn时有65个负净距contact样本，说明“原地等待”无法自动保证该脚本安全，须由实际机器人/人物动态几何判断。未修改任何路由。

同一几何FOV探针显示原点机器人yaw=0时，head_on/crossing等候选1m高路由点全部不在画面；假设机器人已转到yaw=π/2时，head_on为581/691、crossing为378/378采样点入框。shelf候选在上述两个原点heading均不入框。这些只是声明了假设姿态的几何检查，不含遮挡或detector；它们明确表明不能将balance阶段的影子coverage当作八个实际导航场景的coverage。

用户要求的STOP/CANCEL与独立MCU故障还需同人/同Action的独立系统故障变体；旧八个候选没有该完整可运行注入器，不能由上表observation_faults或历史native fixture自动替代。

本轮相同观测blocker只做预注册的有限候选与重复次数。若优化后原95%覆盖、实体几何/时钟/制动范围或唯一权限失效链任一必要项未成立，正式SOCIAL运动不启动；保留纯规划/SHADOW和负结果。已证某场景不可观测时，仅停止该场景，不改变硬件、TTL、控制律、人的脚本或挑容易的路由制造结果。

## 必需测试与当前状态

当前新增已执行的是历史8trace离线复算；静态preflight的执行结果以其独立summary为准。没有执行正式SOCIAL/BASELINE动态运动或社会失效权限组合。后续若前置资格通过，需要先测：

- 同帧同步/年龄/唯一来源/epoch/位置/TF/空帧/部分人物失效和反重放的真实DDS数据流。
- 社会freshness到期、ingress executor卡顿、Costmap deactivate/timeout/process loss时，旧authority和ReferenceBlock及时撤销；新观测不得隐式恢复。
- WAIT/STOP/CANCEL/任务切换与MCU独立故障，包含pending resume窗口；保留原Agent、MCU与Nav2终点姿态回归。
- 同最终负载制动与实际Nav2规划/控制/权限最坏适用延迟；测actual/limited/requested分别记录，不填未知actual为零。
- 八场景全部preflight后按冻结配置成对运行；失败/等待/超时进入任务完成率与时间/路径trade-off，不丢弃。

本审查没有修改产品权限代码、生产资格、TTL、控制/MCU参数或原实验阈值。新资格JSON不是启动证书，`social_motion_qualified=false`；它不替代正式launch持有的qualification文件及其证据绑定。
