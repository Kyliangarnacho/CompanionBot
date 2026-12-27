# Nav2 消费边界：Observable Encounter V1

本工作包结论是 **NO-GO**：安装态 Nav2 的全局 master grid 与 `current` 没有绑定人物 source deadline。已用真实 `ComputePathToPose` Action 取得 201ms 旧社会代价仍改变路径的反例。200ms 合同、原 BT、RPP、控制与权限均未改；未以提高 Costmap Hz 或外部检查补丁绕过。

## 输入与预注册

开工读取原 `CURRENT_STATE.md`、RGB-D/社会/空间/导航合同、最近工程报告、原 Nav2 审查及 source locks、生产 SocialLayer、launch 和 BT。先保存 [预注册](config/nav2_preregistration.json)，再执行有限试验。安装包是 Jazzy **1.3.12**；官方版本源码基于 commit `6be3614013ec586051b86c97b919b293281490fe`。本次实际读取缓存源 SHA、安装 ELF/headers、dpkg 包版本见 [source_lock](results/nav2_review/source_lock.json)。版本与 hash 记录不宣称 Debian ELF 是本地可复现编译的产物。

官方依据为 [PlannerServer](https://raw.githubusercontent.com/ros-navigation/navigation2/6be3614013ec586051b86c97b919b293281490fe/nav2_planner/src/planner_server.cpp)、[Smac2D](https://raw.githubusercontent.com/ros-navigation/navigation2/6be3614013ec586051b86c97b919b293281490fe/nav2_smac_planner/src/smac_planner_2d.cpp)、[LayeredCostmap](https://raw.githubusercontent.com/ros-navigation/navigation2/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/src/layered_costmap.cpp)、[Layer API](https://raw.githubusercontent.com/ros-navigation/navigation2/6be3614013ec586051b86c97b919b293281490fe/nav2_costmap_2d/include/nav2_costmap_2d/layer.hpp)、[RPP regulation](https://raw.githubusercontent.com/ros-navigation/navigation2/6be3614013ec586051b86c97b919b293281490fe/nav2_regulated_pure_pursuit_controller/include/nav2_regulated_pure_pursuit_controller/regulation_functions.hpp)。不是只阅读 README。浏览器部分 raw URL 返回 cache miss 时沿用已锁定本地完整实现，不把检索失败当成源代码不存在。

## Borrow / Adapt / Reject

| 决定 | 实际处理与边界 |
| --- | --- |
| Borrow | 原生 Smac2D、Costmap2D/StaticLayer/Inflation、单 PlannerServer Action、官方 PipelineSequence/RateController/PathExpiringTimer/GoalReached。 |
| Adapt，仅诊断 | 仅 global 合并社会软代价，local 原 Obstacle/Inflation 和 RPP 参数保持 exact。独立派生 [配置](results/nav2_review/global_only_diagnostic.yaml) 与 [一致性](results/nav2_review/global_only_derivation.json) 只允许 global_costmap 不同，未被正式 launch 选择。 |
| Adapt，仅已有候选验证 | 沿用上一轮唯一有界 BT 候选：远端检查 expiry、近端抑制 timer-only replan，物理 invalid/changed goal 仍触发。没有增加第二种 BT 分支。 |
| Reject | local 合并后让 RPP 把社会软代价反解为物理障碍距离；用253/254制造重规划；延长TTL；用更高更新频率声称严格deadline；额外 Planner/BT patch 或第二套 Stop/权限链。 |

global-only 是当前唯一保留物理 Inflation 语义的消费组合，但**未获得正式接入资格**。原正式配置与双层 SHADOW 诊断保持；本轮没有将未资格化组合接入 SOCIAL。

## 原生软件因果验证

扩展既有 `social_planner_integration`，输入来自明确标注的 analytic typed DDS fixture，非 RGB-D 测量、非 GT 人物中心。它用生产 SocialLayer、真实 pluginlib 与安装 Smac2D。固定 source clock 是反例夹具控制变量，不参与任何生产时钟、实体或运动验收。证据 [最终 stdout](results/nav2_native_final/stdout.txt) / [路径](results/nav2_native_final/paths.csv)，构建 [stdout](results/nav2_native/build_stdout.txt)。

| 检查 | 实测 |
| --- | --- |
| 2Hz、20Hz 两种更新相位 | 均在 source age190ms 写入社会网格；仅11ms后、source age201ms，cached `isCurrent()` 仍true，Smac返回与fresh社会路径exact相同的路径。显式下一次update立即清层且current=false。 |
| 基线/影子/社会纯规划 | BASELINE与SHADOW pose exact；社会路径最邻近fixture锚点距离由约0变0.799022m，121点；TTL清除后恢复baseline；独立254静态障碍保留，最后goal四元数exact。 |
| 安装 RPP `costConstraint` 直接调用 | 原参数4.0/0.35m/0.8，free cost0返回0.20m/s；输入社会cost220后变0.0939873m/s。接口没有cost来源，按物理Inflation反解。该数字不是机器人实际速度。 |
| 官方有界BT候选 | 1.7s远端2次plan；近端1.2s timer不增plan；physical-invalid与changed-goal各1次；FollowPath单次start、planner RUNNING期间无halt、显式cancel/halt后1次halt。 |

2/20Hz测试手动控制 `updateMap` 相位，只证明更新间隔内deadline反例；**不认证真实20Hz调度或资源成本**。既然50ms周期内也存在合法反例，不再无效扩大高频性能搜索。

BT测试用安装官方节点与 mock ComputePath/FollowPath，不能称真实NavigateToPose、FollowPath Action UUID或MCU生命周期通过。原 path-invalid-only BT 不会仅因≤252软cost变化保证重规划；已有候选仅解决有界timer检查，不解决source deadline。

## 安装态真实 Action 反例

工具为 [`verify_social_deadline_action.py`](../../../tools/verification/verify_social_deadline_action.py)。它在隔离domain106运行实际安装 PlannerServer，官方 StaticLayer/Inflation、生产 SocialLayer，发布独立 analytic map/TF/人物数组；不启动controller、NavigateToPose、MotionAuthority或运动租约。输入、UUID、结果、逐次Layer事件、参数和ELF SHA全部保存于 [nav2_action_04](results/nav2_action_04/summary.json)。

本次关键顺序：

1. 人物sequence18 source=`10760000000ns`；Costmap在ROS time=`10950000000ns` 更新，source age=`190000000ns`，`fresh_surface/current=true`，1060个社会格点。
2. 不再发布人物。fixture推进source clock到`10961000000ns`，实际 `ComputePathToPose` 接收新goal UUID，返回 `SUCCEEDED/error_code=0`；路径仍绕开该锚点，最邻近路径距离0.900000007m。
3. **路径header stamp=`10961000000ns`。** Smac在持有master mutex之后构造这个stamp并读取同一网格，故这次实际读网格阶段source age为`201000000ns`。不是从GetCostmap快照或status到达时间推断读时。整个Action期间无Costmap update；没有其他人物publisher或新人物frame可解释路径变化。
4. 下一次真实2Hz更新报告`source_stale/current=false`，surface/cells归零。后续fresh-empty更新允许新的规划Action，其路径pose exact回到baseline，目标四元数exact。三次成功Action有各自UUID；Action成功不等于任务或实体运动完成。

PlannerServer的`waitForCostmap()`只查询cached current；Layer API的`isCurrent()`返回上一update状态。Smac锁保证同次读取网格一致，却不执行人物TTL复查。cache缺少source元数据和读取时deadline验证就是本次责任边界。即使将global2Hz提高，source在update时已接近200ms时仍会在下一update之前过期。没有有限频率能单独证明严格deadline。

原始失败完整保留：`nav2_action_01`在启动前因env预建输出目录产生FileExistsError（无ROS实验）；`02`因沙箱拒绝ROS socket而service发现超时；`03`第一次真实Action夹具只放社会层，empty没有有效更新bounds，因此等待fresh-empty超时，未提交Action。修正夹具加入官方静态地图与Inflation后，第二次真实试验`04`完成预注册反例。未修改生产Layer以修夹具、未扩大尝试次数挑选社会成功。

## 明确停止与未执行项

**正式SOCIAL暂停在“PlannerServer/Smac读取master grid时没有人物source deadline”的原生接口边界。** 不新增补丁层绕过，也不通过TTL、缓存或假测量取得运动资格。现有权限系统中“社会任务感知/规划资格失效→撤销/安全等待”的完整链仍未实现与验收；不能由Layer擅自补一套Stop。

真实NavigateToPose有界BT、旧路径在持续任务中的消费时限、恢复后新task/epoch、最终物理朝向、MCU取消与受控SOCIAL公平物理三模式均未执行。感知与空间资格即使另有改善，也不能越过本责任边界。原SLAM/Nav2/正式Agent回归由工程统一验收，不能将本软件夹具当成物理回归或礼让成果。

本轮生产源与配置未改。实际源改动仅既有native测试、其test_depend及新诊断工具；原始输出集中本工程成果目录。首次误用默认colcon log的本轮7个文件已核Owner、移动与SHA256核对；只恢复已知被本轮修改的`log/latest`，记录见 [relocation](results/nav2_log_relocation.json)，用户原日志未清理。
