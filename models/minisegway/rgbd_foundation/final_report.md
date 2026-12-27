# Native Baseline Consolidation & RGB-D Foundation

更新：2026-10-26。正本：`/home/kylian/projects/CompanionBot/models/minisegway/rgbd_foundation/`；原始配置快照、图像、JSONL、GT、资源数据与成功/失败均在 `results/session_20261026/`，按既有规则忽略进入 Git。桌面为正本的独立副本，SHA 与交付状态见该会话 `report_delivery.json`，不维护第二份演进报告。没有 commit/push、GUI 操作或实体设备测试。

**已实现并做有限软件验收：唯一原生导航基线保留，Bookstore 实际 RGB-D→原 YOLO/ByteTrack→C++ 多人空间观测→typed C++ 消费链可运行。尚未达到组合启动稳定认证或实体/FOLLOW 验收。** 一次 RGB-D 重复运行触发原 spatial_state 时间/序号门禁，保留失败并停止无信息增益的调查；后续成功不覆盖此负例。历史严格时间 metadata parity 也继续 FAIL。

## 正式技术基线

唯一正式交互入口仍为 `scripts/demo_stage8_interaction.py`。默认 Fake；显式 Nav2 使用原 Agent/Supervisor、版本化地图目标、官方 AMCL/Smac2D/RPP/Costmap 与 C++ MotionAuthority→TwoPathProducer/NavigationRuntime→共享 C99 MCU safety。没有第二 Agent、Demo、package、motion owner 或 Pi 安全状态机。Python 保留成熟 AI、MuJoCo 实验、高层组合及 FULL 低频 SciPy 数学求解；原冻结实验/oracle 仍有有效消费者，不为语言比例搬迁。

八包的实际职责、构建产物、当前消费者与完整回归见 [native_closeout.md](native_closeout.md)。原1ms physics / 2ms control、Q actuator OFF、ReferenceBlock v1/25samples/640bytes、限幅、MCU wire、本地失联/物理 arm gate 不变。正式地图 version=`b48c61b3b2bf76d5`，原 YAML/PGM/posegraph 与 binding 保持；SLAM mapping 与 AMCL localization 互斥发布 map→odom，body pitch 和独立 source/reference epoch 语义保持。

可审计配置为 [runtime_baseline.json](config/runtime_baseline.json)。正式 app 的普通 RGB 来自显式 device/video，已无单目 metric depth；RGB-D 默认 unavailable，只有显式模拟 source 或未来合格设备 adapter 才有输入。新人物消息没有 Nav2/FOLLOW/MotionAuthority 消费者，不输出运动意图。

## Legacy 封存

[LEGACY_VISION.md](LEGACY_VISION.md) 逐项列出 C920＋YOLO Depth、自制双 RGB/SGBM、尺度拟合/实验融合的源码、配置和原成功/失败证据。它们原地保留、import 和独立诊断可用；正式 `runtime.owner` 传 `legacy_metric_depth=False`，不构造旧 depth adapter/worker。旧 VisualCompanionSession 向运动 DTO 恒定声明 invalid、reason=`legacy_metric_depth_research_only`，旧证书也不能再赋予生产 motion-valid。

YOLO、ByteTrack、Master 与 OSNet/ReID 保留。RGB-D 失效没有单目、双目或恒定 pitch fallback。原 heldout 深度门禁没有改写为通过，新的理想深度也不解除 FOLLOW 锁止或补发恢复授权。

## RGB-D 合同、硬件参考与实现

唯一未来主视觉为单台 USB RealSense D435，配 Pi5/Jazzy、既有规划2D LiDAR、STM32G474/HAL、encoder/IMU。无新增摄像头、雷达、GPU、云测距或机械变更。已阅读官方 realsense-ros 实际格式映射、alignment 和 depth-scale 源码，复用其标准接口；**本轮未安装驱动、未接 D435、未测 Pi5**。

canonical 合同见 [RGBD_PERCEPTION](../../../docs/RGBD_PERCEPTION.md)、[sensor_adapter.md](sensor_adapter.md)、[perception_notes.md](perception_notes.md)。标准 sensor_msgs Image RGB/Depth/CameraInfo，加 RgbdFrameMetadata v1 描述 SourceStamp v2 的 source/epoch/sequence、采集 Header、clock/mapping、同步上界和有效性。模拟与未来设备只是不同 source adapter，后续仍消费同一几何算法。

模拟复用已有 Bookstore、MJCF、Gazebo walk.dae 人物资产、私有 MjData integration snapshot 和异步渲染。两个独立人物实例有不同位置/轨迹；相同成熟外观不等于永久身份验证。一个 GL worker 恢复同 snapshot、一次 update_scene，再读取匹配 RGB/depth；没有第二物理循环、世界或导航 truth。MuJoCo 官方 Renderer 已将 reverse-Z buffer 转 optical Z metres；内部深度32FC1米、无效NaN，C++也实测支持16UC1毫米。近远裁剪、0.2–8m范围、K、畸变、尺寸、pixel centre、实际 source time均显式记录。

原15Hz配置实跑失败后，根据 pair render P50约91ms/P95约152ms 的实际66.7ms预算不足，**显式将虚拟采集调整为640×480/8Hz**，保留初始15Hz配置快照和全部数据；未改原200ms freshness 或物理控制周期。D435的640×480×15仅为未验证设备参考profile，模拟75°FOV/精确外参并非D435实测标定。

输入按可靠 source关联证明同帧，至多5ms同步上界、至多2ms声明映射不确定性；模拟同snapshot实际skew=0、identity:sim映射。Header 的整数ns与source double显式ns转换核对，不因两次发布时间接近配对。不同source、同epoch换clock/mapping、sequence reset、retired epoch、多publisher、缺Depth/TF、过期和错误K均明确拒绝。采集时刻TF来自原 RSP/spatial_state，保留动态pitch；没有latest/identity补齐。

C++人物位置是 `visible_torso_surface`，并非人体中心/脚点。ROI有效率、MAD、深度多模态/边界、遮挡重叠和layout进行保守拒绝；协方差为未标定的工程假设。odom平面速度只在至少4份有效历史且跨度足够时输出，避免ego-motion污染；丢失/重获/历史不足为unknown。Master身份不扩展为所有行人身份，track ID仅短期关联。

ROS source age和同Linux boot/CLOCK_MONOTONIC墙钟年龄分别检查，均保持200ms。未知跨机时钟不直接相减；最终C++消费者再次检查到达年龄，再决定记录consumer_valid与发布ADD markers。ACCEPT/可用历史位置不被复制成当前运动事实。

## 主要类与真实消费者

| 类/函数 | 输入 → 处理 → 输出 |
| --- | --- |
| `RGBDSession.observe` / `_render_loop` | 原control observer的真实source horizon、sensorized validity与MjData → 有界双buffer复制、私有forward/同场景渲染 → 只含像素、深度、内参、时间的RGBDPacket；不含actor标签/GT |
| `OnboardRGBDRenderer.render` | 同一私有data与相机 → 官方RGB/depth渲染、裁剪/invalid → uint8 RGB和float32 optical-Z米 |
| `RGBDSourcePublisher` | sensor packet latest槽 → 标准Image/CameraInfo和完整acquisition sidecar → 实际DDS topics；不在500Hz线程发布 |
| `RgbdDetector.work` | 标准RGB及其完整metadata → 原PersonDetector/ByteTrack、单latest输入 → PersonDetectionArray；不读depth、TF、actor/GT或身份真值 |
| `metadata_error` / `PersonObservationNode::drain` | typed框、同帧标准数据、source/clock与采集TF → 时序/单位/布局/TF gate、epoch/历史管理 → PersonObservationArray或明确unavailable |
| `associate_depth` | person框、aligned depth、CameraInfo → 内部躯干稳健深度/投影/不确定性 → 表面锚点及validity/reason |
| `Recorder::consume` | 实际订阅PersonObservationArray → source/host到达年龄复核 → JSONL、consumer_valid/reason与短寿命RViz markers；无运动接口 |
| `evaluate_rgbd_posthoc.py` | 退出后读取上述实际记录和独立truth/posed-skin文件 → exact epoch/seq/time配对、独立几何评价 → raw errors/plots；绝不回流运行链 |

## 旧基线验收

- 八包实际构建安装通过；根全量 **643 pytest passed / 0 skipped**。colcon **798 tests / 0 errors / 0 failures / 0 skipped**，最终汇总见会话`colcon_test_result.txt`，不与pytest相加计coverage。Native/MCU/Agent定向206项、旧相机/session/App取消旧深度后的107项、共享C99 8/8及相关Follow CTest均通过。
- 原82s SLAM：41000control ticks、21.768m、820/820扫描source-time TF、161×161/5cm图，geometry P95=5.975cm、pose RMSE=1.105cm，原门禁与清理通过。
- 原正式App/Nav2 60s：不同task两次服务台COMPLETED，3s停稳误差11.153/11.580cm，零障碍接触/意外接管，10个地图markers、正常清理。SLAM1条、Nav2 5条原TF filter日志保留。
- pending-resume20s：12.10s取消阻止旧resume，后续速度峰值0.00206155m/s、旧authority撤销、原门禁通过。HARD_STOP修复仍在唯一共享C99路径。
- 唯一whole-physics复现：旧−4.3%退化未稳定重现，本次约1%差异不作提速结论；停止优化。10000ticks物理/控制exact，但两个SAFETY时间字段差3.428e−12s仍超过原2e−12，**严格全面parity继续FAIL**，未放宽容差。

## 新链验收、资源与负结果

实际DDS软件夹具：原26项protocol、最后新增same-epoch clock change单项、5项typed consumer全部通过；不是声称27项在同一次run全量。包括独立15°pitch矩阵误差2.22e−16m、毫米单位、invalid/boundary、不同source、depth缺失、TF过期、stale/host clock、epoch/reset、多人重叠、odom速度0.10000000000000016m/s、重获unknown和重复publisher。新GL/解析几何/immutable snapshot、独立posthoc evaluator及timing边界测试均通过。

完整实际Bookstore运行使用原RGB人物检测，不用actor class贴标签。两条独立12s证据为`bookstore_8hz_shm1/`和`bookstore_8hz_shm_repeat/`；它们不是导航运动/FOLLOW测试。以下分位数各run独立统计，不平均run分位数。

| 指标 | SHM1 | fresh-domain repeat |
| --- | ---: | ---: |
| 实际rendered / published pairs | 95 / 95 | 96 / 96 |
| probe实际RGB / Depth接收 | 95 / 95 | 93 / 93 |
| render Hz（每source秒） | 7.917 | 8.000 |
| 唯一有效位置帧 / 有效双人帧 | 35 / 8 | 40 / 12 |
| 有效人物位置 / 有历史速度的样本 | 43 / 30 | 52 / 34 |
| 有效位置帧Hz（source秒） | 2.917 | 3.333 |
| 可用消息墙钟年龄P50/P95/P99 | 130/145/149ms | 127/147/182ms |
| **全部**消息墙钟年龄P50/P95/P99 | 134/267/1369ms | 127/214/1079ms |
| physics首末边界RTF | 0.9562 | 0.9699 |
| owned-tree平均CPU（100%=一核） | 262.7% | 247.2% |
| peak summed process RSS | 2035.9MiB | 2043.1MiB |
| physics snapshot wall P95 / max | 25.6µs / 0.425ms | 53.5µs / 4.569ms |
| snapshot thread CPU P95 | 23.2µs | 27.8µs |

可用消息均无>200ms的consumer wall age；上表全消息保留启动旧帧、拒绝和timeout，不以筛掉失败获得整体时效PASS。marker消费者实际读取并失效清除。repeat的93/96接收缺口、detector latest-slot覆盖和深度边界/重叠拒绝全部保留；数量覆盖率不等于逐帧配对证明，逐帧证明由typed gate/元数据负责。

8Hz默认transport运行也有7个有效双人帧，但Depth仅26/95、RGB88/95。有限源码调查发现FastDDS2.14.6默认512KiB SHM segment小于图像；采用官方participant XML的16MiB SHM/2MiB message上限后接收改善。配置仅显式RGB-D进程环境，不改全局脚本、kernel、QoS/history/安全期限。默认raw与profile对照和全部证据见`rgbd_performance_comparison_final.json`及[上游取舍](UPSTREAM_DECISIONS.md)。没有称为零拷贝或UDP根因。

同场景render-OFF为RTF0.9910、CPU81.3%单核计、summed RSS976.3MiB；完整ON/OFF控制history canonical SHA逐值exact，原control gates通过。新链整图RTF相对OFF下降约2.13–3.51%，不得宣称全系统提速。RSS含诊断/AI/渲染进程，shared pages可能重复；/proc采样0.5s，短进程与线程尾值有覆盖限制。snapshot wall尾值超过2ms，有限仿真未改变控制结果也不能认证主机硬实时。数据包括明确记录的posthoc导出/监测开销；OFF同时关闭AI/几何/记录节点，因此CPU/RSS差是完整新增感知与诊断负载，不能全部归因为单独renderer；一段2.6s轻量离线分析可能与fresh repeat的末段相邻/重叠，仅有近似mtime映射，不能当严格无干扰benchmark。

独立GT评价：SHM1/repeat的actor-origin XY offset RMSE为0.04055/0.03980m，**这是表面锚点对origin偏差**。严格同source稀疏posed-surface仅2/4个样本，nearest-surface RMSE0.03265/0.03090m、anchor-ray Z discrepancy RMSE0.05587/0.04664m。无自创PASS精度门禁，样本少，不称全面精度合格或实体D435精度。真实RGB/Depth、exact-source原检测框、误差轨迹与原始评价位于各run `posthoc_evaluation/`。

### 保留失败和停止边界

1. `bookstore_attempt1` 的posthoc skinvert扁平数组导出失败，显式reshape修复；runtime传感器值、控制和容差未改。初次detector错用不存在cache路径触发同权重重复下载，已核对与原yolo26n.pt SHA相同并仅删除任务创建的重复件，后续强制复用原本地checkpoint。
2. 初始15Hz只实际render9.917Hz、61/180 snapshot被覆盖，11条当时producer可用观测的consumer wall age>200ms。保留原运行而后改显式8Hz，并增加同boot host/最终consumer gate；未放宽期限。新harness首次还误用double秒exact比较纳秒Header，修为显式ns相等，旧native严格parity容差不受影响。
3. `bookstore_8hz_shm2` 在1.046s触发原spatial_state `sequence_time_reversal_or_gap`并安全退出。本地52份state每20ms连续且全部发布，现有失败reader日志不足以区分缺帧、排队/乱序或恰120ms的double表示边界；没有证据就不能改门禁。最后fresh-domain成功保留，但不抹除失败；不自动重启/恢复运动，不继续调参。下一次若处理该问题，有限候选只是在失败reader记录old/new seq、整数ns与double dt及实际DDS序列，尚未实施。**组合startup稳定性仍未通过。**
4. 协议软件夹具初期DDS端点显示已发现但首个best-effort reader尚未匹配，首帧丢失证据保留；仅在fixture初始化等待真实端点，不补采集戳或放宽freshness。

## 版本一致性、修改文件与交付

开工Git干净，`source_snapshot_before.json`保留tracked source SHA；原用户文件未覆盖。最终`version_audit_final.json`核对八包、地图binding、typed消息安装副本、Python安装态源hash、实际C++ ELF、显式legacy/no-motion配置。Native附件另核对13项关键输入和四个原生构建产物；最终保护差异逐路径列于`source_protection_final.json`，冻结成果不因清理迁移或删除。

主要源码/配置修改：

- interfaces新增5个msg和生成清单；perception新增C++ geometry/contract/host-clock/observation/recorder、native tests与依赖/入口，新增原YOLO/ByteTrack ROS adapter；正式owner/session只取消旧metric消费。
- simulation新增`core/rgbd_scene.py`、`runtime/rgbd.py`、`ros/rgbd_source.py`，在原SpatialSession/SpatialSimulation与既有launch中显式可选组合；旧visual_companion motion-valid封存，既有视觉几何仅增加显式pixel-centre与actor prefix支持，原默认保持。
- `config/rgbd_{camera,runtime,render_off}.json`、可选FastDDS XML及runtime_baseline；诊断工具verify/audit/analyze/evaluate_rgbd，独立新测试。
- 根README/CURRENT_STATE与运行/空间/嵌入式合同微调；旧Native审计/报告增加历史前言；本工程唯一final_report/learning_log和支撑附件/上游lock。完整Git路径清单见`modified_files_final.json`。

[UPSTREAM_DECISIONS.md](UPSTREAM_DECISIONS.md) 已读HuNavSim和social layer实际源码、消息、BT、plugin接口以及官方Nav2 Costmap/Collision Monitor/Speed Filter，锁定源码与许可证SHA。Borrow成熟机制/未来评测思路；Humble项目需Jazzy构建/API/BT/时钟迁移审查，本轮未装依赖、未移植HuNavSim、未启用任何社会layer、RL、MPPI或新controller。

剩余明确限制：D435设备frame counter/时钟映射/真实内外参与alignment未验，Pi5资源与长期运行未验，真实材料/IR纹理/遮挡噪声未建模；uniform背景完全覆盖误检框时深度单模态仍可能有效，不能宣称解决所有误检。可视化为实际生成marker/图像，未作GUI人工验收。整体启动稳定性、历史严格时间parity和FOLLOW均不认证；本轮交付的是可运行且有失败边界的影子感知基础，不能据此自动开启Social Navigation。
