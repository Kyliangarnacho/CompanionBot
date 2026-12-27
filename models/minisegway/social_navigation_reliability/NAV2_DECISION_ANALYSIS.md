# Nav2 社会代价决策链审查

2026-10-27。本文件是本工程的实现/证据说明，不是另一份 final_report。正式 SOCIAL 运动资格仍为 false；本子任务没有更换冻结正式 BT、RPP、Smac2D、运动租约或控制链。

## 安装态与实现依据

实际安装 `nav2_planner`、`nav2_smac_planner`、`nav2_regulated_pure_pursuit_controller`、`nav2_behavior_tree`、`nav2_bt_navigator` 的 package.xml 均为 **1.3.12**。读取的源码固定在官方 commit `6be3614013ec586051b86c97b919b293281490fe`，原审查文件及其 SHA 沿用上一工程 [source lock](../social_navigation/social_upstream.lock.json)。本次另读的四个官方 BT 实现、URL/SHA、安装 ELF/package SHA 见 [nav2_installed_source_lock.json](nav2_installed_source_lock.json)。第三方源码只放 ignored `.venv/assets/social_reliability_upstream/`。

| 真实实现 | 对本项目的影响 |
| --- | --- |
| `nav2_smac_planner/src/node_2d.cpp::getTraversalCost` | 每条网格边使用 `distance * (1 + cost_travel_multiplier * cell_cost/252)`；原 multiplier=2。因此 10–220 的社会软代价有能力改变新计算路径，无须提高到障碍代价或换 Planner。 |
| `smac_planner_2d.cpp::createPlan` | 保持原 smoothing、tolerance、`use_final_approach_orientation=false`。非空路径的最后四元数覆盖为原 goal 四元数；这不等于 RPP 已完成物理朝向。 |
| `nav2_planner/src/planner_server.cpp::isPathValid` | 半径模式对253/254判 invalid；≤252软代价不会让原路径失效。当前官方 path-invalid-only BT 因而不会仅因社会偏好变化保证再规划。 |
| `regulated_pure_pursuit_controller.cpp::applyConstraints` / `regulation_functions.hpp::costConstraint` | RPP 在机器人当前 pose 的 cost 上套原物理 Inflation 的指数反解，不能区分社会层来源。把社会 cost 合到 local master 会改变其物理距离含义；该速度变化不能被当作正确社会制动证据。RPP 的 curvature/approach/collision 分支保持原职责。 |
| `regulated_pure_pursuit_controller.cpp::setPlan` | 每次新路径将 `has_reached_xy_tolerance_` 清为 false。该具体机制与旧工程反复 replanning 破坏终点朝向的失败相符；不能只保留最后 pose 朝向就宣称修复了到点过程。 |
| 官方 `PipelineSequence` | 下游 FollowPath 已运行后，前面的 planner RUNNING 可以继续 tick FollowPath。它保留 BT 中的执行连续性，未为 CompanionBot 新建 Action owner；真实外层 Action、MCU 租约与取消仍需运动回归。 |

## Borrow / Adapt / Reject 与候选选择

- **Borrow**：原 Smac2D、RPP、单 NavigateToPose owner；官方 `PipelineSequence`、`RateController`、`PathExpiringTimer`、`GoalReached` 的实现与插件。没有复制/重写规划器或 Controller。
- **Adapt，仅诊断候选**：保持原 selectors、path validity 与 changed-goal 检查；在最大2Hz的 planning 检查中，对有效路径增加0.5s path expiry；目标距离≤0.6m时抑制单由 timer 引发的 replan，继续原 FollowPath 的到点/转向。原路径真的 invalid 或目标更新时仍可重规划。0.6m 是候选 replan suppression radius，与原 RPP approach 区相同；它绝不是原0.08m completion tolerance，也不代表近端社会行为合格。
- **Adapt，仅纯规划试验**：将社会贡献合并到 global costmap，保留 local costmap 的原 physical Obstacle/Inflation 语义。若未来运动实验采用该组合，local 社会计算应只作 shadow；不能为了回避污染关闭原物理 cost regulation。当前实际 runner 只启动 global planners，没有任何 controller。
- **Reject**：直接替换为包含 Spin、BackUp、ClearCostmap、多次 Recovery 的整套官方树；无条件周期 replan 进入终点过程；提高社会代价至253/254制造 invalid；将社会 Gaussian 当成 RPP 物理障碍距离；自动重发导航任务或增加运动 owner。

候选树为 [`social_replanning_candidate.xml`](../../../ros2_ws/src/companionbot_social_navigation/test/social_replanning_candidate.xml)，仅由诊断测试显式读取，**未被正式 launch 选择或安装为正式默认树**。`goal_reached_tol=0.6` 必须由候选运行显式配置；生产 launch 当前没有这个参数变化。

`RateController` 用 host high-resolution clock，`PathExpiringTimer` 用 ROS clock，且后者在首次观察或路径改变时重置计时。二者叠加只提供 planner 检查频率上限，不能把“2Hz cap”称为每0.5s必定取得一次 fresh 人物路径：有限RTF、首次tick、相位、planning RUNNING和 Costmap current 等待均可增加间隔。当前候选不是200ms端到端时限证明，正式选择保持冻结 BT，直到感知与实际运动门禁允许针对该候选执行原终点朝向/Action/权限回归。

## 已执行的原生软件规划与 BT 夹具

[`results/nav2_planner/`](results/nav2_planner/) 使用生产 SocialLayer/pluginlib、真实 typed DDS、实际 Nav2 LayeredCostmap 和安装 Smac2D。输入人物/TF/静态cell均是明确标注的 analytic software fixture，没有读取 actor GT，也不是当前 RGB-D 测量。它验证接线能力，不是 Bookstore 物理礼让。

| 同一夹具地图/起终点 | BASELINE | SHADOW | 社会 merge |
| --- | ---: | ---: | ---: |
| 路径点数 | 121 | 121 | 121 |
| 路径长，m（CSV有舍入） | 6.000 | 6.000 | 6.42049 |
| 最近夹具 surface anchor 距离，m | 约0 | 约0 | 0.799022 |

原生断言还验证：SHADOW path pose exact 等于 BASELINE；TTL过后重新规划恢复同 BASELINE；独立254物理障碍不被清除；全部路径最后 goal quaternion exact。不能把0.799m解释为人体表面净距、个人空间安全值或实际机器人执行结果。路径长代价约增加7.01%，仅属于该软件地图。

BT夹具加载安装官方 PipelineSequence/RateController/PathExpiringTimer/GoalReached；selector、goal-update、path-validity 和 ComputePath/FollowPath 为 mock。实际计数为：1.7s远端区间2次planner start，1.2s近端timer区间0次额外planner，physical-invalid/changed-goal各1次；FollowPath只有1次start，planner RUNNING期间无halt，显式 halt 后1次halt。它不能验证真实 ROS Action UUID、授权租约连续或 MCU取消。

初次执行退出0且所有断言通过，但同步预加载TF的 BT 夹具错误使用了0.2s TF等待，产生 tf2“无listener thread”诊断。随后仅测试源码将等待设0（预加载缓存直接查询），生产0.2s tolerance保持。主agent最终全包构建及完整colcon已复验修正版，social三个原生test全部通过，见 [final_validation.json](results/nav2_planner/final_validation.json) 及保存的stdout。初次数字/限制仍保留于 [analysis.json](results/nav2_planner/analysis.json)，不覆盖as-run原件。

## Live RGB-D纯规划诊断的实际状态

[`verify_social_planning.py`](../../../tools/verification/verify_social_planning.py) 是显式诊断，不经正式 launch 的 SOCIAL 资格路径，也没有启动 MotionAuthority/Controller/BT Navigator/NavigateToPose。它复用原 Bookstore balance 物理、原RGB-D和YOLO/ByteTrack/C++人物源、原AMCL/map及三个安装 Smac2D planner（BASELINE、SHADOW、PLANNING_MERGE）。源只运行预定20s，五个已有目的地按预固定顺序触发，允许未执行，不延长源等待凑结果。所有实际观测保持原采集时间与200ms gate，不注入人物、TF或速度。

本子任务执行了三次，并按有界调查停止，保留全部失败：

1. `nav2_live_01`：root lifecycle manager 纳管 namespaced planner，官方 bond topic/id不对应；仅第一个planner部分activate，其余未active。属于诊断组合fixture错误，不是生产DDS/感知故障。
2. `nav2_live_02`：改为每个planner namespace一个官方 lifecycle manager后，状态行 `dict(mode=..., **values)` 与Layer导出的mode键冲突，TypeError主动清理。没有通过live感知/规划验证。
3. `nav2_live_03`：已完成20s source及五组Costmap快照；最终 summary 的 Action UUID 包含numpy.uint8，JSON序列化失败。**Action结果未落盘，不能恢复或宣称这次live规划通过，也不能以Costmap图/快照推断路径变化。** 本子任务未再启动ROS实验；后续修复/独立复验由主agent统一处理。

最小修复是在goalhandle保存时使用 `[int(v) for v in handle.goal_id.uuid]`，不能用保持numpy scalar的 `list(...)`。检查须覆盖非空UUID实际元素类型；只序列化默认 `ComputePathToPose.Result()` 不包含goalhandle，不能发现此错误。主agent后续证据不得覆盖上述三个失败目录。

主agent已完成一次有界独立复验 [nav2_live_serialization_fixed](results/nav2_live_serialization_fixed/)。采用逐元素int与逐结果落盘；20s source完整、全部planner/定位节点ACTIVE、所有受监测进程0退出、无controller/速度publisher/租约。然而本次global两个社会层没有一次fresh_surface，五个目的地均未触发，summary.passed=false。此结果没有取得任何实际Action路径；没有延长源或再跑以选择有利相位，前三次失败均保持。

## Cache/TTL 与仍未获资格的行为

SocialLayer 在 `updateBounds/updateCosts` 复核TTL；`current_` 是 update 的缓存结果，`isCurrent()` 本身不会在planner查询时重新检查年龄。原global costmap为2Hz，因此一次fresh update所留下的软cost可以到下一update才清除；在两个update之间，planner不能仅凭cached `current_`证明当前仍有≤200ms人物输入。若update时采集年龄接近200ms，正常500ms更新间隔末端读取到的该帧旧cost所对应source age可接近700ms；调度停顿还可能增加这个间隔，500ms不能称为已证明的最坏上界。原200ms门槛没有被修改，但当前“update时检查200ms”不等于“所有planner读取时均≤200ms”，此断点阻止正式社会运动资格。

当前live工具在fresh_surface状态当次提交规划，并记录trigger/source seq/结果host time。同一序列及结果时推算host age≤200ms、完整保存实际Action，是把某次结果称作fresh实例的必要佐证；还须分别核对source age、TF与实际costmap输入。`GetCostmap`快照和`ComputePathToPose`是独立并发请求，诊断到达也不与planner持锁读取grid原子绑定。因此trigger/result诊断满足该条件仍不能独立证明路径使用了该采集帧，或证明路径差异由该帧社会cost导致；不能用快照图补齐这条因果证据。

工具的 `summary.passed` 只检查至少一组模式均返回成功Action、生命周期与无motion publisher，并没有将上述freshness、原子输入关联、SHADOW路径exact或路径改善纳入conjunction。该字段最多表示live纯规划接线检查完成，不能被总报告直接解释为可信社会路径或SOCIAL验收通过。后续统计必须保留这层判定范围。

此外，planner可能在社会输入恢复后完成先前等待的 ComputePathAction。Layer没有任务epoch或恢复权限，因此这不能自动恢复原社会任务。必须由现有Supervisor/MotionAuthority按任务/epoch撤销、等待和重新授权；不能让Layer发速度解决。当前没有任何本子任务的运动授权或物理成功结论。

需要后续实测的范围是：同一已资格化观测下的Bookstore路径/等待差异，原终点姿态回归，外层Action/目标朝向/运动租约/ReferenceBlock/MCU连续性，社会失效与新授权规则。观测持续性、制动、独立实体几何和完整权限证据不足时，本分支只能交付软件规划能力及明确未通过的live/运动结果。
