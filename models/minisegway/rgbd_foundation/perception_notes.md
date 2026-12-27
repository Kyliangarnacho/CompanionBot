# RGB-D 人物空间观测实现与验证说明

这是本工程唯一 final_report 的实现支撑说明，不是另一份验收报告。运行输入不包含 actor ID、模型 class、人物世界位置或 post-hoc GT。新代码未引用 MotionAuthority、ReferenceBlock、FOLLOW、Nav2 Costmap 或任何运动接口。

## 标准消息与 typed 旁路合同

标准 RGB、已对齐 Depth 和 CameraInfo 分别使用 `rgbd/color/image_raw`、`rgbd/aligned_depth_to_color/image_raw` 和 `rgbd/color/camera_info`。Header 保留各自映射到 ROS 时钟的采集时间，深度图不为了 ExactTime 而重盖为 RGB 时间。`RgbdFrameMetadata` 使用 RGB Header 作为索引，另含原 Depth Header；双方 SourceStamp v2 保留 source/epoch/sequence/clock、采集与本机接收/生成 provenance。模拟器的 received_at 是 snapshot 采集时刻的 host monotonic time，不能解释为渲染完成时间。

本版本把两图的 sequence 定义为 source adapter 的同步 RGB-D 观测 bundle sequence。真实 D435 原始设备 frame number 不可凭空等同：将来的官方驱动 adapter 须保存原硬件时间/元数据、给出有证据的配对与同步误差，才产生 bundle。现有仿真同一个 snapshot 的两次渲染具有同一个采集时刻，bound=0。双方使用相同 source/epoch/clock 实例，采集误差不得超过声明 bound；bound 最多 5ms，设备到 ROS 的映射 uncertainty 最多 2ms。这些是本影子输入的接受范围，不改变 MCU 期限或任何运动许可。

`PersonDetectionArray` 输入为同 RGB Header、完整复制的 color SourceStamp、原分辨率及 person box/ByteTrack 短时 ID。`PersonObservationArray` 输出为同采集时刻、默认 `base_footprint`，逐人包含 position_valid/reason、位置协方差、depth/MAD/有效像素比例、velocity_valid 与 odom 轴下短期速度。array.available 表示整帧来源与时间几何可处理；每个人仍必须单独检查 position_valid。空数组表示这次检测没有提供人，不能证明场景无人。ByteTrack ID 只在该 source epoch 的短时历史内关联，没有 Master/ReID 永久身份声明。

## 主要函数的输入、处理、输出

| 函数 / 类 | 输入 → 处理 → 输出 |
| --- | --- |
| `metadata_error` | RGB-D typed sidecar → schema、source/epoch/sequence、frame、clock/mapping、同步界限与仿真 identity mapping 校验 → 明确错误或可处理 bundle |
| `associate_depth` | person box、标准 Depth、CameraInfo → 内侧 torso ROI，16UC1 mm→m 或 32FC1 m，拒绝无效/范围外/混合深度，调用 image_geometry 去畸变/反投影 → optical frame 中可见 torso 表面观测及工程协方差 |
| `PersonObservationNode::drain` | 有界标准消息 cache、检测与 source-time TF → provenance、ROS/同 boot host age、seq/epoch、TF coverage、多人遮挡检查；完整旋转位置与协方差 → typed 无运动权限人物数组 |
| 短期历史回归 | 同 epoch/track 的 source-time odom 位置 → 最多 8 点/0.6s 的简单最小二乘，至少 4 点且覆盖 0.15s → odom 速度及协方差；证据不足保持 unknown |
| `Recorder::consume` | 实际订阅 typed PersonObservationArray → 到达时重新检查 ROS age、同 boot host age 和可用性 → JSONL、仅新鲜位置的 MarkerArray，无命令输出 |

16UC1 的零与 32FC1 的零/NaN/Inf 均无效；有效测距范围 0.20–8.0m。ROI 为 bbox 的 x=[30%,70%]、y=[20%,65%]，每两像素采样。有效占比至少 65%、样本至少 12；至少 80% 深度须在 median 的 max(0.08m,3%z) 内，MAD 不得超过 0.10m。明显重叠超过较小 box 面积 20% 的两个人都拒绝，重复 track ID 全部拒绝。

位置 anchor 明确为 `visible_torso_surface`，不是由单深度表面恢复的身体中心。深度不做经验尺度拟合，也不补偿一个未经证明的身体半径。工程协方差采用至少 2.5cm 的轴向 floor、bbox 内至少 2px/8% 尺寸的像素支持误差，并在 TF 后增加 2cm 的位置 floor；它们不是实测 D435 标定误差或概率覆盖保证。完整 target TF 包括原身体 pitch/roll，不清零姿态。

深度为 optical axial Z。本版本接受 identity CameraInfo.R、无裁剪/缩放的 plumb_bob 或 rational_polynomial；非 identity rectification R、非零投影平移、未知畸变模型及非标准布局显式拒绝。将来若官方驱动输出不同几何，须显式适配，不能把旋转后的 ray 与原 Z 混用。

观测丢失超过 0.3s、异常跳变、拒绝或重获均撤销旧速度历史；同 epoch 序号/时间反转锁存，需显式新 epoch。同 epoch 的 source clock_id/domain 或 ROS mapping id 变化返回 source_clock_changed，不把不同的时钟实例串成历史。epoch 边界清空不含 epoch 的标准图像缓存，首帧可能 unavailable，不复用旧 epoch 图像。记录最多 16 个 retired epoch，更多重启须重新启动 owner。标准消息缓存和检测队列最多 16 帧，单帧最多 64 个检测；pending 的缺数据/缺 TF 等待也受 host deadline 约束。

## 上游源码取舍

| upstream / 实际阅读源 | 判断与本地范围 |
| --- | --- |
| [image_geometry PinholeCameraModel 实现](https://github.com/ros-perception/vision_opencv/blob/ros2/image_geometry/src/pinhole_camera_model.cpp) 和本机 Jazzy header | Borrow `fromCameraInfo`、`rectifyPoint`、`projectPixelTo3dRay`，不重写投影/标定；源码显示 ray.z=1，depth 按 axial Z 使用 |
| [Jazzy tf2_ros buffer.cpp](https://github.com/ros2/geometry2/blob/jazzy/tf2_ros/src/buffer.cpp) 和本机 TransformListener 源码 | Borrow 采集时刻 lookup/interpolation/错误；使用非阻塞 lookup 加本地有界 pending，不调用 latest TF，不伪造 identity coverage |
| [Jazzy message_filters ExactTime 实现](https://github.com/ros2/message_filters/blob/jazzy/include/message_filters/sync_policies/exact_time.h) | Adapt 其 bounded timestamp cache 原则；单独 ExactTime 只校验 Header 时间，不能证明 source epoch/sequence 同帧，且实际 Depth 可有有界原始采集偏差，所以采用额外 typed identity gate 和分别精确 Header 索引。没有自行实现通用同步器 |
| 原 YOLO/ByteTrack 与 upstream 内部 pixel KF | Borrow 原 person 检测与短时关联；不把 pixel KF 当作米制运动状态。米制短时速度用最简单的 source-time odom 位置回归，未增加预测器或另一套多目标身份系统 |

本机使用 Jazzy deb 提供的 image_geometry、tf2_ros 与 OpenCV 4.6 C++ ABI。Python AI 使用原库；没有逐像素 Python↔C++ 跨语言往返。每帧检测框是一条低频 typed 边界。

## 真实验证证据与边界

- `results/session_20261026/protocol_final/summary.json`：26 项实际 DDS 软件夹具全部通过。独立 15° pitch 矩阵验证误差 2.22e−16m，16UC1 mm 一致；source/epoch/clock、复制 provenance、无效深度/边界、缺 Depth/TF、过期、重复 publisher、seq reset 锁存、重获 velocity unknown 均有实际 typed 输出检查。
- `results/session_20261026/protocol_clock_changed/summary.json`：最后新增的 same-epoch clock/mapping 变化单项实际 DDS 回归通过，同时重跑 person_geometry_native 通过；这是 26+1 的两轮证据，不称为同一轮 27 项全量运行。
- `results/session_20261026/recorder_protocol/summary.json`：5 项实际 typed consumer DDS 通过。故意发送 producer.available=true 的迟到消息，host/ROS 过期和未知 boot 时 consumer_valid=false，ADD markers=0；新鲜样本 ADD=1。
- `person_geometry_native` 与保留的 `stereo_depth_native` CTest 均实际通过。后者只证明 Legacy native 源码仍可回归，不赋予米制度量验收或运动授权。
- 最早一次性 DDS startup fixture 在 graph matching 后立即发单帧而超时，原始日志与 partial 失败记录保留。使用标准发现等待后再生成采集样本解决，未放宽 200ms 接受期限或改写采集时间。最终测试各自先证明有效 baseline exchange，再注入单项故障。

这些软件夹具不替代 Bookstore 渲染→原 YOLO→C++ 的真实链验证，也不代表 D435/Pi5 已实测。独立 post-hoc 几何评价必须区分表面 anchor 与 actor 身体中心。bbox 内大面积同深度遮挡、误 person 分类、复杂材料/反射/洞、未标定 TF/协方差及真实 RGB-D 同步仍是设备和后续感知验收缺口。保守重叠拒绝会降低 crossing/occlusion 可用率；本轮不为提高可用率加入新深度模型或预测器。新输出没有任何 motion consumer，不能解除 FOLLOW 锁止。

## 组合 startup 的保留失败与调查停止条件

`results/session_20261026/bookstore_8hz_shm2/` 是必须保留的组合启动失败。spatial_state 在约 1s 仿真时间以 `sequence_time_reversal_or_gap` 非零退出，required-process 策略正确终止整图；不是 RGB-D 节点获得运动权限或安全期限被绕过。本地 `sensorized_state.jsonl` 的 52 条记录从 sequence=10/time=0.02s 到 sequence=520/time=1.04s，每条 sequence 增加 10、时间增加 20ms，runtime 记录 published=52、superseded=0。producer 完整不证明 DDS reader 实际收齐。

已读实际 C++ 实现：该错误合并了序号不增、时间不增及相邻已接受时间差大于 120ms 三种情况。现有失败日志没有该 reader 前后实际收到的 sequence/Header tuple，不能将其确定归因为 DDS reader 丢样、队列积压、到达乱序或浮点边界。独立 probe 完整收到消息，也不能替代失败 reader 的实际接收证据。

只读分析还发现一个需要实际失败 tuple 才能裁定的表示边界：两个整数 ROS Header 恰相隔 120000000ns，转换为 double 秒再相减可得到略大于 0.12 的数，例如 0.74→0.8600000000000001。只有失败 reader 恰接收该 120ms pair 时，这一候选才相关；当前没有这项证据，未将其当成根因，未加 epsilon、未放宽 120ms、未改控制或安全代码。

有限候选排除办法曾提出：下一次诊断只记录失败 reader 的旧/新 sequence、原 Header 整数 ns、dt_ns/dt_double、callback monotonic 与 ROS now；若 RMW 支持，再记录同 publisher GID 的 publication/reception sequence。它能区分 reader 缺样、业务序号错误及表示边界。这里仅记录候选，当前没有继续落地 instrumentation 或重复运行。

已有一次 SHM 成功运行，以及随后 fresh DDS domain 的重复运行通过（93/93 匹配双图、12 帧有效双人 consumer 输出，balance probe 原始证据另存）。fresh-domain 成功不能覆盖 shm2 的失败；目前不能宣称组合 startup 稳定性已认证。调查按有限停止条件结束，不继续重复调参或重构。RGB-D 保持显式启用的无运动权限影子 source，不进入默认导航运行链；后续若要生产组合，须先解决并复验这项稳定性缺口。
