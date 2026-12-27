# RGB-D 与人物空间观测合同 v1

唯一主视觉硬件参考为单台 USB RealSense D435；Pi 5 / Ubuntu 24.04 / ROS 2 Jazzy、规划中的低成本 2D LiDAR、STM32G474/HAL、encoder/IMU 方向保持。本工程没有实体 D435 或 Pi 5，模拟内参与外参不作为设备标定。正式交互入口仍为 `scripts/demo_stage8_interaction.py`，既有八包职责和原导航链保持，新增社会层包职责见 [SOCIAL_NAVIGATION](SOCIAL_NAVIGATION.md)。

独立表面数据集与当前资格见[空间运行与RGB-D报告](../models/minisegway/spatial_runtime_integrity/final_report.md)。GT只作确切source的单向post-hoc评价；原stride-2网格上可见skin、背景/前景混入与invalid分别记录，最近skin射线不等于永久track身份。窄ROI离线改善未推广生产，完整身份/不确定性、逐人时效和planner实际读取仍未认证；200ms双年龄保持。

[Observable Encounter V1](../models/minisegway/observable_encounter_v1/final_report.md)新增固定dev/held-out动态路线及独立原生skin-depth可见性标签。零人物场景移除人物body/skin而保留原相机与处理链。标签仅供离线评价，2Hz场景采样分母不插值成200ms连续可见资格；在线评价另以实际capture重建。A生产ROI、B原窄ROI和C唯一OpenCV浮动深度连通候选有界比较，C独立表面纯度失败，正式几何继续由原C++模块唯一负责。表面连通及实际采样锚点均不认证人体中心、永久身份或概率协方差。

## 单一感知链与权限

```mermaid
flowchart LR
  SIM[原 Bookstore / 原 physics worker] --> SNAP[有界 latest 私有 MjData snapshot]
  SNAP --> RGBD[同一相机 / MjvScene RGB + optical Z depth]
  HW[未来官方 realsense-ros D435 adapter] -. 同一传感器合同 .-> MSG
  RGBD --> MSG[标准 Image / CameraInfo + typed acquisition metadata]
  MSG --> AI[原 YOLO / ByteTrack Python]
  AI --> BOX[typed PersonDetectionArray]
  MSG --> GEO[C++ source/time/depth/K gate]
  BOX --> GEO
  TF[唯一 RSP / spatial_state<br/>采集时间 TF，保留 pitch] --> GEO
  GEO --> OBS[typed PersonObservationArray]
  OBS --> REC[C++ recorder / RViz markers / shadow consumer]
  SIM -. 独立文件，运行链不读 .-> GT[post-hoc GT evaluation]
```

`rgbd/persons` 增加唯一 Nav2 社会层 shadow 消费者；正式 SOCIAL 模式仍受独立工程资格阻断，不发布 cmd_vel、ReferenceBlock、NavigationControl 或 FOLLOW 观测。原 Master/ReID 仅保留原用户选择身份流程，未用于所有行人的身份认证。ByteTrack ID 的范围为一次 source epoch 的短期关联。旧单目 YOLO Depth、自制双 RGB/SGBM 与尺度拟合退出正式度量消费，无 RGB-D failure fallback，保留独立 Legacy/Research 回归。

## 标准输入与同帧证明

Topics 位于 `/companionbot` namespace。标准图像/内参和检测输入为 SensorDataQoS，best effort、volatile，有界缓存；人物数组与 markers 为 reliable depth10。消息可能丢失，不能用预设 Hz 代替实际计数。

| Topic 后缀 | 类型 | 合同 |
| --- | --- | --- |
| `rgbd/color/image_raw` | sensor_msgs/Image | rgb8 或 bgr8，header 是采集 ROS 时间和 optical frame |
| `rgbd/aligned_depth_to_color/image_raw` | sensor_msgs/Image | 与 RGB 同尺寸、同 optical projection；16UC1 每单位 0.001m，或 32FC1 每单位 1m；内部一律 optical-axis Z metres |
| `rgbd/color/camera_info` | sensor_msgs/CameraInfo | 驱动真实 K/D/R/P/尺寸；模拟来自显式 pinhole 配置，禁止套用到实体 |
| `rgbd/metadata` | RgbdFrameMetadata v1 | RGB/Depth SourceStamp v2、各自采集 Header、mapping id/uncertainty、同步上界、aligned/valid/reason、sensor model |
| `rgbd/detections` | PersonDetectionArray | 原 RGB Header 和完整 SourceStamp 的副本、原尺寸、person bbox、confidence、临时 track_id；非 AI 完成时间 |
| `rgbd/persons` | PersonObservationArray v1 | 原 acquisition stamp/source、输出 frame、source age、同步/映射上界、逐人 position/velocity validity/covariance/reason |
| `rgbd/person_markers` | visualization_msgs/MarkerArray | 真正订阅 typed 人物数组的 C++ recorder 发布；清除旧 markers，仅可视化 |

Header 相近不足以证明同步。metadata 必须给出同一个 source_id/source_epoch/sequence/clock domain/id 的 RGB 与 depth 关联证明；源时间差不超过显式 synchronization_bound（至多5ms），映射声明 uncertainty 至多2ms。仿真为同 snapshot 的严格零 skew、identity:sim 映射；timestamp 与 source time 一致。各标准 topic 同时要求唯一 publisher，不能把两源相同数值时间戳当同帧。检测必须复制完整原 RGB provenance。metadata/图像/检测缺失、epoch/reset、重复源、clock 无映射或不同源均拒绝或 unavailable。

SourceStamp 的 `received_at_s` 在本模拟 adapter 明确记录 snapshot acquisition 的主机 monotonic 时间，`produced_at_s` 是渲染读取完成时间；二者的 received/produced clock domain 为 host_perf_counter、clock id 为 Linux boot id。标准 header 仍为采集 sim source time。C++ recorder 独立记录消费到达的 CLOCK_MONOTONIC 与 boot id；只有同 boot/domain 才计算 acquisition→consumer wall age。ROS source_age 与 wall age 分开报告；仿真减速不能使已过墙钟期限的数据看起来更年轻。跨实体相机/主机必须验证设备时间→ROS 的映射及不确定性，未知时 unavailable。

## 几何、拒绝和不确定性

使用原 optical axes x右/y下/z前，通过 acquisition-time TF 到 `base_footprint`（默认）或显式配置的 `base_link`。动态 body pitch 来自原 sensorized spatial_state，固定 camera mount 仅由 RSP 发布；无 TF 历史不得用 latest/identity/清零 pitch 替代。速度在连续 `odom` 坐标中估计，避免机器人自运动污染。map→odom 仍仅由互斥的 SLAM 或 AMCL 发布。

人物node在检测callback立即尝试原非阻塞同帧处理，10ms wall timer保留作缺帧/TF重试，不延长有效期。可选逐帧审计文件仅记录事实与计时，不改变消息wire。模拟 `sensor_evidence_stride` 仅为诊断：最多64组独立RGB/depth输出引用，worker停止后压缩保存；640×480时上限额外像素内存131.25MiB，不能作为零开销生产配置。逐帧损耗与资格限制见 [可靠性工程报告](../models/minisegway/social_navigation_reliability/final_report.md)。

C++ `associate_depth` 对 person bbox 内部躯干 ROI 取保守稳健深度，处理 16UC1/32FC1 的单位、0/NaN/Inf/范围外、数据 layout、真实 K/D/P、有效像素比例、MAD、多模态边界和检测框重叠。输出 anchor 为 `visible_torso_surface`，不是人体中心/脚点或个人空间边界。遮挡下混入背景、深度不足或重叠歧义均有 reason；深度不能独立确认 person 类别，也不使用 actor class。小框、未标定或不可表达的 projection 拒绝。

协方差包含深度散布、像素/表面支持和 TF 的工程假设下限，尚未标定为真实 D435 噪声或校准可信区间。不能将理想渲染误差称为实体精度。至少4份有效历史、足够时间跨度、无 gap/jump 后才给 odom 平面短期速度；历史不足、失效、遮挡、重获或新 epoch 为 velocity unknown（invalid + NaN），不填零速。无复杂预测器。超过0.2s ROS source age 拒绝；同 Linux boot/host clock 的 snapshot→处理 wall age 也维持0.2s门禁，未知跨机时钟不直接相减。C++ recorder 在到达时再次检查 source/host age 后才画 markers，逐消息记录 consumer_valid/reason；历史坐标事实不自动变成当前可信输入。

## 仿真 source adapter

`RGBDSession` 复用原 SpatialSession/physics observer 和 mjSTATE_INTEGRATION 私有双 buffer；原1ms physics、2ms control 不变。初始15Hz真实负载中 pair render P50约91ms/P95约152ms，超过66.7ms采集预算；保留失败证据后，当前模拟配置显式改为8Hz。两种配置均在首个不早于名义deadline的 control horizon 采样，最多2ms release量化，保留实际 source time。physics 线程只复制状态和交接；一个 GL worker 在私有 MjData 上 setState/forward，不推进物理、不调 controller。

`OnboardRGBDRenderer` 仅 update_scene 一次，RGB/depth 两次读取同一场景。MuJoCo 官方 Renderer 已做 depth buffer→optical-Z metres 和纵向翻转，adapter 不二次转换。裁剪来自 znear/zfar×model extent，并结合0.2–8m范围；无效为 NaN。640×480/15Hz 是虚拟参考，K 使用 ROS 整数 pixel center (319.5,239.5)。抗锯齿/物体轮廓有 raster 边界差异，ROI 内部/独立几何检查与此区别保留。

AWS Bookstore、MJCF plant、原地图、LiDAR、控制律与人物资产来源保持。两人物为既有 Gazebo walk.dae 的独立实例和轨迹，外观相同不提供真人身份验证。没有新世界、第二物理循环或GT观测注入。理想深度未模拟真实 D435 的 IR stereo texture/material/多径/USB传输/标定漂移/遮挡填洞/设备同步噪声。

## 实体 D435 接入路径与缺口

Borrow 官方 [realsense-ros](https://github.com/realsenseai/realsense-ros) 的 RGB、depth、CameraInfo、alignment、frame metadata；按官方 Jazzy 支持版本锁定并记录 librealsense/firmware/USB。参考 profile 为 color/depth 640×480×15、`align_depth.enable:=true`、驱动内部同步开启，先验证设备实际支持与输出 Hz。驱动应发布唯一 camera mount authority，或禁用其重复外参 TF 由 RSP接管，不能两者同时发布同 child。

将其 color/aligned_depth/CameraInfo remap 到以上唯一 topic；source adapter 必须从驱动 frame counter / sensor timestamp / timestamp domain 与测得 clock mapping 生成 metadata。重连生成新 epoch，显式标记同步上界和时钟不确定性，设备无法证明帧配对就 unavailable。`enable_sync` 参数及两个近似 Header 本身不构成已经验证的同步证书。本轮未实现或测试真实设备 metadata adapter、未安装驱动、未连接 D435；这条设备接入与 Pi5 带宽/CPU/温升路径是实体验收缺口，不用模拟参数冒充。

## 有限诊断与证据

先运行 `bash scripts/build_ros.sh` 并 source 同一 `scripts/env.sh`。无 GUI、无运动请求的完整实际检测链：

```bash
export ROS_LOG_DIR="$PWD/models/minisegway/rgbd_foundation/results/YOUR_SESSION/ros_logs"
source scripts/env.sh
.venv/bin/python tools/verification/verify_rgbd_pipeline.py \
  --output-dir models/minisegway/rgbd_foundation/results/YOUR_SESSION/bookstore \
  --dds-profile models/minisegway/rgbd_foundation/config/rgbd_fastdds.xml
```

可选 profile 仅在本命令进程环境生效，采用官方FastDDS SHM容量配置，未修改全局QoS或安全期限。历史重复运行的空间时间门禁失败保留；本轮真实reader整数Header边界修复及10×30s复验见 [Gate 0](../models/minisegway/social_navigation/gate0_diagnosis.md)，120ms未放宽，不代替完整SOCIAL运动验收。

该工具启动已有 spatial_simulation 的 bookstore/balance 组合、原 YOLO/ByteTrack、C++ person_observation 和真实 typed recorder；`--render-off` 只用于同场景有界资源 ablation。`verify_rgbd_protocol.py` 为独立软件故障夹具；不是实体测试。原始成功/失败、GT/配置/资源数据与报告索引见 [RGB-D Foundation](../models/minisegway/rgbd_foundation/final_report.md)。后续社会 Costmap 仅以显式 shadow 验证；没有启用正式 SOCIAL 运动、Collision Monitor、Speed Filter、RL、MPPI 或新 Nav2 Controller。
