# Social Perception & Human-Aware Navigation V1：上游取舍

审查日期：2026-10-26。先读取本地 AGENTS/CURRENT_STATE、Retail Navigation 合同、既有八包职责、RGB-D typed 消息及上一轮上游记录；本工程的运行/验收状态由唯一 `final_report.md` 维护。下述审查不等于第三方 Jazzy 移植或实体性能通过。

## 版本、来源与许可

精确版本、所读文件 URL/字节数/SHA256 在 [social_upstream.lock.json](social_upstream.lock.json)。源码仅下载至 ignored `.venv/assets/social_upstream/`，不进入仓库。独立于上一轮 `.venv/assets/rgbd_upstream/`，没有覆盖旧源码证据。

| 上游 | 本轮固定版本 | 实际许可与用途 |
| --- | --- | --- |
| [nav2_social_costmap_plugin](https://github.com/robotics-upo/nav2_social_costmap_plugin/tree/398a7e5e9937189a5a4b19000bc30a025421e103) | humble，`398a7e5e9937189a5a4b19000bc30a025421e103` | MIT，Service Robotics Lab 2023；读取 LICENSE、C++/header、plugin XML、CMake/package，借公式和 Layer 组织，不作为 workspace 依赖 |
| [HuNavSim](https://github.com/robotics-upo/hunav_sim/tree/35c2d81fc0e8166a3d124558fd718dd03e8a914c) | 实时 API 解析 v2.0，`35c2d81fc0e8166a3d124558fd718dd03e8a914c`（2026-09-08） | MIT，Service Robotics Lab 2022；读取 agent manager/BT/阻挡/等待/避让节点、消息、评价实现及构建文件；只借场景与指标思路 |
| [Nav2](https://github.com/ros-navigation/navigation2/tree/6be3614013ec586051b86c97b919b293281490fe) | 已安装 Jazzy 1.3.12 的固定 tag commit `6be3614013ec586051b86c97b919b293281490fe` | repository Apache-2.0；costmap 文件含 BSD-3-Clause 历史许可，package 列两者。读取 Layer、LayeredCostmap、Costmap2DROS、CostmapLayer、Obstacle/Inflation、ObservationBuffer、Smac2D、RPP、planner/BT；保留现有官方二进制 |

在线 GitHub connector transport 失败后，使用只读网络访问固定源码。Web 缓存的 HuNav v2.0 历史页只到旧的 `8ecd594...`，不能证明当前分支；本轮以实时 GitHub API 得到的 `35c2d81...` 为锁定依据。上一轮锁定的是 v1.0-humble，不能拿它代替用户指定的 v2.0。HuNav v2.0 package.xml 仍写 1.0.0，因此以 commit 区分，不凭包版本号判兼容。

## Borrow / Adapt / Reject

| 机制 / 实际源码 | 判断 | 本工程处理与代价 |
| --- | --- | --- |
| Nav2 `Layer::initialize`、pluginlib XML、`Costmap2DROS::{on_configure,on_activate,start,stop,on_deactivate,on_cleanup}` | Borrow | 使用唯一官方 Layer ABI/父 costmap 的 TF、clock、callback group。初次 `on_activate` 先置 `stopped_=true`，`start()` 确实调用每个 layer 的 `activate()`；deactivate 经 stop 调每个 layer，再 join map thread。因此自有 lifecycle publisher 可随父生命周期开启/关闭，无须配置阶段提前激活 |
| Nav2 `LayeredCostmap::updateMap`、`CostmapLayer::{updateWithMax,updateWithMaxWithoutUnknownOverwrite}` | Borrow + Adapt | 官方持 master mutex，先滚动 origin，再收集各层只扩大不缩小的 bounds，对 union rectangle reset 后按插件顺序重建。社会层保留上一轮与本轮世界范围的 union，才能清除消失/移动/失效旧代价；直接 Layer 不另存一张会漂移的 occupancy map。max 融合保留 253/254/255，社会值上限 252 |
| Nav2 `InflationLayer::{updateBounds,updateCosts,onFootprintChanged}` | Borrow | 真实静态图、LiDAR 障碍与其 inflation 保持。社会层放在 inflation 后，用亚致命偏好表达社会空间；不把偏好重新当作待膨胀实体，也不减小原 footprint/inflation |
| Nav2 `ObstacleLayer` 与 `ObservationBuffer::{bufferCloud,purgeStaleObservations,isCurrent}` | Borrow 边界，Reject 代替社会 TTL | 传感器 observation persistence/current 与 ray clearing 各有原责任。上次非空人物消息不会因为 costmap 自身循环自动过期；社会输入必须独立检查 acquisition age 和同主机 wall age。TTL 到期清旧范围，同时报告语义不可用 |
| SocialLayer `gaussian/get_radius`、前/后半平面及速度方向 | Borrow 数学思想，Adapt 几何与参数 | 旋转各向异性 Gaussian 与 cutoff 有界范围可读、可解释；位置/速度未知不补零。尺度改为本机器人 footprint 与观测不确定性上的表面距离偏好，方向必须通过独立速度质量门禁；不复制 0.25、5 倍速度、255 峰值等默认值 |
| SocialLayer 最后消息、mutex、`updateBounds/updateCosts/reset` | Reject 直接移植 | callback 写持 mutex，但两个 update 读不持该 mutex；非空最后消息无 TTL/epoch；只报新 bounds；reset 为空。存在数据竞争、过期持续代价和旧范围残影风险。原空列表刷新全图不能修复静默断流。新实现用有界 latest snapshot、明确失效、old/new bounds和生命周期清除 |
| SocialLayer `/people`、TF、grid 发布 | Reject 旧协议，Adapt 官方 TF | 原实现把 position 与 position+velocity 作两个 Point TF 相减，可处理同一 frame 的向量；本工程位置在 acquisition-time base/odom/map，速度明确在 odom，二者各自转换。精确时刻 TF 不可用即拒绝，无 latest fallback。旧 `OccupancyGrid` 直接塞 0–255 入 int8 的数值语义不沿用，诊断 grid 映射到标准 0–100 |
| HuNav `BTnode::computeAgentsService/publish_people` | Borrow 仿真边界，Reject 运行观测 | 输入为模拟器 robot/current_agents，输出为下一模拟状态，不能称 RGB-D 感知。`publish_people` 把 yaw 放 position.z、angular velocity 放 velocity.z，reliability 固定 1；actor ID/group/behavior/goals 都不能迁入 typed 人物事实或 planner |
| HuNav `AgentManager`、`block_robot_node`、`stop_and_wait_timer_action_node`、`go_to_node`、`avoid_robot_node` | Borrow 场景组织，Reject 整套迁移 | 阻挡、停等、普通目标行走和避让围绕当前模拟人/机器人状态和 BT duration 工作；适合启发迎面、横穿、阻挡、离开等固定脚本。完整依赖 lightsfm、BT、ROS 包与不同 simulator wrapper，且 v2.0 新增交互/LLM/GUI工具，均超出本轮必要范围；不安装、不加入运行图 |
| HuNav `hunav_evaluator_node.py`、`hunav_metrics.py`、`sfm.py` | Borrow 指标类别，Adapt 独立后处理，Reject 原数值实现照抄 | 路径/时间、最小间距、侵入、停止、碰撞、速度变化是有用指标；本机用实际 collision 几何和同 source-time 独立 GT 后处理，保留失败、接触与任务结果，禁止 evaluator GT 反馈给 Layer |
| Nav2 Collision Monitor / SpeedFilter | Reject 本轮额外接入 | 不增第二 cmd_vel 仲裁、Safety Owner 或静态 mask 冒充人物模型。MCU STOP 和现有 MotionAuthority 权限保持 |

## 几何与参数的适用范围

上游核函数可写成 `A exp(-0.5[(u²/v_front_or_rear)+(w²/v_side)])`，`u/w` 为按可信运动方向旋转后的局部坐标；`v` 是方差（m²），不是 sigma。cutoff 的半径 `sqrt(-2 v log(cutoff/A))` 需要 `0 < cutoff < A`、有限正方差。物体观察位置必须先有可信语义；这个公式不能从表面点恢复身体中心。

本工程只允许在 `visible_torso_surface` 上定义有界偏好：核心含机器人现有 footprint、位置不确定性与有条件的年龄位移预算，其外延为预定社会距离参数。它没有声称恢复人体中心、人体半径、地面接触点、人体背面或真实 personal-space 边界。静止/未知速度采用旋转不变代价；方向仅在 source/epoch/ID 连续且速度显著超过协方差不确定性时使用。缺观测、重复 ID、重启和 TF 失效清历史。`max_surface_speed` 是此偏好模型的适用假设，并非由观测担保的突然冲入防护能力。

峰值≤252避免与 `INSCRIBED_INFLATED_OBSTACLE=253`、`LETHAL_OBSTACLE=254`、`NO_INFORMATION=255` 混淆。原项目 amplitude 255 不能复制。偏好和测量 covariance 各有责任，社会尺度不能伪装成观测精度；表面运动也不能无证据称作人体朝向。

## 原 Nav2 链的实际能力边界

已读固定 [planner_server.cpp](https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_planner/src/planner_server.cpp)、[IsPathValid](https://github.com/ros-navigation/navigation2/blob/6be3614013ec586051b86c97b919b293281490fe/nav2_behavior_tree/plugins/condition/is_path_valid_condition.cpp)、本机 installed `navigate_w_replanning_only_if_path_becomes_invalid.xml`：无新目标时，BT 仅在路径 invalid 才调用 Smac；radius 模式路径校验只因 253/254 失败。≤252 的社会偏好可影响实际新规划，却通常不会让已有路径 invalid，故不能把彩色 costmap 推断为移动行人出现后自动重新绕行。本工程不为展示动态绕行更换冻结 BT 或重写 planner。

已读固定 RPP `regulation_functions.hpp::costConstraint`：它把机器人当前位置 cost 按物理 inflation 的指数关系反解“距离”，再缩速。这一反解对社会 Gaussian 不再具有真实障碍距离含义；只能作为既有 RPP 对附加偏好的响应，需实际对照验证。它不是未来行人轨迹预测，也不能仅凭前方高 cost 承诺提前等待/停止。亚致命社会峰值也不会充当独立硬停机制。

## HuNav 评价实现的具体不复用项

固定版本的 `agent_distance` 减两个圆半径，`space_intrusions` 对各 sample 的分类比例计数；这与本工程真实 mesh/collision surface 间距和不等采样率的时间积分不同。碰撞函数以圆间距 `<0.02m` 并按角度/速度归类，每个 sample 都可能计数，不能替代物理接触事件数。`time_not_moving` 有 `abs(r.angular_vel < 0.02)` 的布尔表达式问题；`avg_overacceleration` 用 `Δv/Δt²`，未作相邻加速度差，不是通常 jerk。evaluator 的两序列按最短长度截断不等于 timestamp 对齐。上述代码只用于理解指标和失败机制，不作为本工程验收计算器。

正式物理 SOCIAL 是否允许由 Gate 0 与实际感知覆盖/方向质量决定，和插件软件 fixture 是否通过分开报告。没有实体 D435/Pi5/STM32、没有 GUI 人工验收；不认证额外硬件、RL、第二 tracker/controller 或后续工程。

## 原始论文补充核对

已实际读取 Pérez-Higueras 等的 [HuNavSim 原论文](https://arxiv.org/abs/2305.01303)（RA-L 2023，DOI `10.1109/LRA.2023.3316072`），重点为§III的wrapper/BT与个体行为、§IV/Table I的多指标、§V的passing/crossing/combined实验及Tables II–III。Borrow可重复相遇和同时报告效率、安全、侵入、停止与运动变化；不把其模拟器agent状态作为感知输入，也不移植DWB/SFW。论文的crossing结果中，SCL部分距离/侵入指标出现退化，支持本工程拒绝“社会代价必然改善所有指标”的结论。论文明确舒适性度量尚无统一充分标准；本工程0.6m为预设工程表面距离目标，不能称为由论文认证的人体中心半径或普适舒适阈值。

论文PDF仅在ignored `.venv/assets/social_upstream/papers/`，URL/字节数/SHA见本工程`results/paper_source.json`和上游lock；未把论文或第三方原文放入仓库/桌面。论文出版许可不从代码MIT许可推定。读取工具用项目venv中的`pypdf==6.1.1`，仅作离线文献解析，无机器人运行依赖。
