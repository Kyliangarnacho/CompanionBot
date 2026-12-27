# Social Perception / Human-Aware Navigation V1 合同

本合同描述 `PersonObservationArray → Social Costmap Layer` 的职责与有效性边界。原实现见 [V1报告](../models/minisegway/social_navigation/final_report.md)，既有闭环研究见[可靠性工程报告](../models/minisegway/social_navigation_reliability/final_report.md)，当前上游资格见[空间运行与RGB-D资格报告](../models/minisegway/spatial_runtime_integrity/final_report.md)；合同的存在不表示运动验收通过。未来硬件仍为单台 D435、规划中的 2D LiDAR、Pi5 与 STM32G474/HAL；当前只有仿真与主机软件证据。

当前SOCIAL运动资格保持false。有限独立表面评价不能代替逐可见人物的实际consumer覆盖、200ms采集年龄和planner读取资格；原global2Hz缓存/current也不能作为读取时仍新鲜的证明。生产ROI、TTL和默认方向权限保持，唯一窄ROI候选只留离线证据，不进入社会物理闭环。

[Observable Encounter V1](../models/minisegway/observable_encounter_v1/final_report.md)在安装Nav2 1.3.12的实际Smac与ComputePathToPose Action中验证：190ms时fresh的网格到201ms仍能被读取，cached current和提高update频率不能提供逐source期限。下一update才清除过期代价。社会偏好若未来获得接入资格，应只进入global，local保留物理Inflation供RPP使用；此语义选择本身不解决读取期限。当前原生接口未通过200ms合同，正式BT/配置与SOCIAL授权继续保持原状；软件Action反例不认证NavigateToPose连续性或动态礼让。

## 单一数据流与权限

```mermaid
flowchart LR
  SENSOR[现有标准 RGB-D / acquisition metadata] --> AI[原 YOLO / ByteTrack]
  SENSOR --> GEO[C++ PersonObservationNode]
  AI --> GEO
  TF[原 RSP / spatial_state / AMCL<br/>采集时间 TF，保留 pitch] --> GEO
  GEO --> PERSON[typed PersonObservationArray<br/>visible_torso_surface]
  PERSON --> LAYER[唯一 C++ Human-Aware Layer<br/>有效性 / TTL / 测得表面偏好]
  TF --> LAYER
  LAYER --> SHADOW[shadow 诊断 / 不合并 master]
  LAYER -->|仅经资格审查的 SOCIAL 配置| COST[既有 Nav2 Costmap2D]
  SCAN[原 LiDAR ObstacleLayer] --> COST
  MAP[原 StaticLayer / InflationLayer] --> COST
  COST --> NAV[原 Smac2D / RPP]
  NAV --> AUTH[原 C++ MotionAuthority]
  AUTH --> PRODUCER[原 TwoPathProducer / ReferenceBlock]
  PRODUCER --> MCU[共享 C99 MCU Safety / 冻结 LQR]
  GT[独立 actor / robot GT 文件] -. 退出后读取 .-> EVAL[post-hoc 物理 / 社会距离评价]
```

Layer 不拥有相机、Tracker、定位、Agent、Supervisor、运动授权或安全状态机；不发布 `cmd_vel`、ReferenceBlock、SafetyCommand 或恢复请求。BASELINE、shadow 与 SOCIAL 使用同一 Nav2 主链、地图、footprint、速度限幅和 MCU 合同；只有配置选择的社会层是否合并代价不同。没有单目/自制双目 fallback。实验视觉不恢复 FOLLOW。

## typed 输入与时间几何

生产者合同由 [RGBD_PERCEPTION](RGBD_PERCEPTION.md)维护。`available=true` 只是本帧来源/几何可处理，每个人仍须独立 `position_valid=true`。空检测数组只说明这次未提供人物，不能证明整个环境无人。

社会消费者必须在实际消费和 Costmap 更新时复核：

- 支持的 contract version、唯一 observation publisher、非空 source/epoch/clock provenance、可比较的时钟、source sequence 与采集 Header 单调性。新 epoch 清除旧集合及任何短期方向连续性；旧 epoch 不得重新激活。
- 由原始整数纳秒 Header 求 ROS source age；同 Linux boot / `host_perf_counter` 才能计算 acquisition→consumer wall age。两类年龄都不得超过现有 200ms。陌生 boot、设备映射未知、超过既有20ms提前窗口的未来戳、非法同步/映射界限返回 unavailable，不能把 unknown 当零年龄。
- 使用**采集时刻**的 TF，将位置从消息 `header.frame_id` 转换到当前 Costmap global frame；局部为 odom，地图为 map。不得用 latest TF、identity、当前 base pose 或清零 pitch 补历史。速度只按 odom→global 的旋转变换，不加平移，也不重新解释为相对机器人速度。
- 位置、协方差必须有限且满足对称/非负等数值约束；anchor 必须是已支持的 `visible_torso_surface`。position invalid、未知 anchor、过大不确定性或缺 TF 时，不保留上一次位置。

`source_age_s` 是 producer 处理时的记录值，不能代替 consumer 重新测得的年龄。ROS source、host monotonic、reference epoch 和 MCU 本地时间不互减。消息到达后的寿命不重新从 200ms 开始计时；原采集戳不重打。

## 可见表面偏好，不恢复人体中心

当前位置来自 torso ROI 的稳健 optical-Z 深度，通过完整采集姿态 TF 得到。它是可见表面的测量锚点；不等于身体几何中心、脚点、人体占据区域或个人空间真实中心。稀疏 actor-origin 偏差不能作为一个固定身体半径校正量。既有 position covariance 含未标定的工程 floor，不具有经过实验确认的概率覆盖率。

V1 社会层在**测得表面锚点周围**产生有限支持的软代价，并显式携带其工程不确定性。这是机器人接近该观测表面的通行偏好，不能用它声称全人体碰撞几何已经重建，也不能将曲线画得像个人空间就声称满足真实个人空间边界。核的尺度是实验偏好参数；covariance 描述测量假设，两者分开解释。

社会代价最多为 252，采用与 master 的逐格 max 合成；不得将 unknown、inscribed 或 lethal 变为较低代价。实体占据继续由原 LiDAR / StaticLayer / InflationLayer负责。社会层过期时只撤销本层贡献，不能清掉真实障碍。没有人物中心证据时，评价个人空间使用独立 post-hoc 的实体几何距离；不以距离本层 Gaussian 中心冒充距离人体中心。

## 速度与短期身份

`velocity_valid` 当前表示至少四份 odom 表面锚点、最多八份/0.6s 历史的简单线性回归通过生产者门禁；它不是经过验证的身体中心速度或人物意图。ByteTrack ID 仅在 source epoch 内短期关联。几何可行的同 ID 身份交换和表面外观变化仍可能穿过现有连续性检查。

速度未知或速度质量不足时只允许无方向偏置的对称核；静止观测不能从机器人视线、bbox 方向或 actor 脚本推断朝向。运动方向只可在明确启用且通过新的质量与真实数据验证后使用。保守的软件方向门禁包括：

- 有效 odom 速度和有限、数值有效的二维速度协方差；速度大于三倍最大主轴工程标准差 `speed > 3 * sqrt(lambda_max(C_v))`。此比例是拒绝不稳定方向的工程门禁，不是已经标定的三 sigma 概率保证。
- 至少四份重新连续的有效人物观测；新 epoch、ID 新出现/重现、任何遗漏或位置失效都撤销本层方向连续性。该门禁只降低使用资格，不估计第二套速度或建立另一套 Tracker。
- 遮挡、重复 ID、重叠检测、来源失效时不用旧速度续轨迹，也不根据脚本未来位置外推。

默认 `allow_directional=false`。既有两轮 RGB-D 原始数据的全部 30/34 个 `velocity_valid` 样本均未满足上述 speed/uncertainty 比例；当前不能宣称已验证方向性人物社会空间。[观测能力分析](../models/minisegway/social_navigation/perception_envelope.md)保留数值、输入 SHA 和逐帧关联变化。

已发现生产者的一个明确边界：显式 invalid person 立即删该 ID 历史，array failure 清所有历史，但仅遗漏一帧且 0.3s 内重获同 ID 可能沿用旧历史。社会消费者按上述“任何遗漏重置方向资格”处理；不将文档中的“重获 unknown”泛化为生产者已保证所有短时遗漏。默认对称 shadow 不依赖这种速度连续性。

## 生命周期、TTL 与清除

新失效帧同样推进可信source水位，阻止迟到旧成功帧恢复代价；同一采集的重复unavailable通知只清除，不恢复。每个 accepted array 是完整快照，替换本层旧人物集合；没有 ID 对应关系也不延续旧位置。available=false、invalid position、空快照、TTL 到期、source epoch 改变、停止发布或 TF 不可用，必须通过旧范围与新范围的并集请求重算，清除本层残影。滚动窗口移动、resize、reset、deactivate/reactivate 同样不能把旧 cell 坐标当作新窗口世界位置。线程间交换有界快照；subscription 与 update 不得同时修改同一可变人物列表。

shadow 应执行与 SOCIAL 相同的输入 gate、核计算、更新与清除，并输出可核查计数/状态，但不将本层结果合并到 master。正常清除不等于社会能力可用。状态必须区分新鲜可用输入、明确无有效人物位置、观测失效和未运行；不会把后面三种全部记为正常 Social Navigation。

需要社会能力的任务，只能经原 Supervisor/MotionAuthority 的既有等待/撤销能力处理失效。Layer 无权恢复或直接发停；尚无已验证的失效→既有等待链路时，正式 SOCIAL 任务资格保持 false。几何导航降级若明确允许，日志与反馈必须标注社会能力 unavailable。

## 既有 BT 与可证明行为

冻结导航使用官方 `navigate_w_replanning_only_if_path_becomes_invalid.xml`。新增软代价可能影响首次 Smac 规划和 RPP 的 cost-regulated 速度，但不能仅据软代价改变就声称既有路径会自动重新绕行。是否触发重规划须审查实际 Nav2 路径有效性阈值并记录 Action/路径证据。旧工程曾因无条件重规划导致终点朝向失败；更换官方 BT 也必须作为显式、受控变更通过原物理到点回归。

不增加 Velocity Smoother、Recovery 控制器、Collision Monitor 仲裁或第二个 Controller。任何“减速”“等待”“绕行”的结论分别由实际参考/执行速度、既有任务等待原因、规划和物理路径支持，不能由几张 Costmap 图替代。

后续可靠性审查确认：TTL复核发生在 `updateBounds/updateCosts`，master grid与 `current_` 在两次更新间缓存。global 2Hz不保证planner读取时人物年龄仍≤200ms；正常更新周期之外的调度停顿也没有已证上界。因此Layer门禁通过、cached current或更频繁BT重规划都不能单独授予动态运动资格。仅诊断的周期/近目标保护候选树尚未接入正式launch，详见 [Nav2决策分析](../models/minisegway/social_navigation_reliability/NAV2_DECISION_ANALYSIS.md)。

## 资格与公平评价

Gate 0 必须在固定软件/配置下完成至少十次独立干净启动、每次至少三十秒组合运行，并解释原异常、正常退出、无 TF authority 冲突与意外 motion grant。Gate 0 未过不启用正式 SOCIAL 物理验收。

观测 gate 还需要证明有效人物更新间隔、当前年龄、TF 和方向/不确定性足够覆盖预定相对速度，且社会能力丢失能经原权限链等待。8Hz 发布频率不等于 8Hz 有效人物更新。200ms TTL 与当前 10Hz 局部/2Hz 全局 Costmap 更新有明显采样窗口问题，不能通过延长 TTL 隐藏。

固定[验收配置](../models/minisegway/social_navigation/config/acceptance.json)和[八类场景设计](../models/minisegway/social_navigation/config/scenarios.json)区分预先定义、已执行、blocked 与通过。所有成功/失败均保留；BASELINE 和 SOCIAL 成对使用同一世界、地图、起始状态、行人脚本、seed、速度/控制/安全参数。GT 只驱动演员或离线评价，运行层不读取 actor ID/位置/速度/未来轨迹。

真实碰撞取原 MuJoCo contact 与独立几何检查；净间距取机器人碰撞体与人物几何，不用两个 actor-origin 的距离。个人空间侵入是明确距离阈值下的工程评价目标，不声称普适的人类舒适度模型。原 MCU safety 接管、reference 时效、取消和任务完成必须一并记录。没有实体设备、Pi5 或人工 GUI 验收。
