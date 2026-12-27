# 上游复用与边界

本工程沿用原 [Nav2/source lock](../social_navigation/social_upstream.lock.json) 与 [RGB-D 合同](../../../docs/RGBD_PERCEPTION.md)，没有增加探测器、深度网络、硬件或控制器。新增安装态锁见 [nav2_installed_source_lock.json](nav2_installed_source_lock.json)。

| 实现依据 | 阅读的实际实现 | Borrow / Adapt / Reject |
| --- | --- | --- |
| RealSense ROS 4.56.4，Apache-2.0 | 官方 [rs_node_setup.cpp](https://github.com/realsenseai/realsense-ros/blob/4.56.4/realsense2_camera/src/rs_node_setup.cpp) 的 `setAvailableSensors`；[base_realsense_node.cpp](https://github.com/realsenseai/realsense-ros/blob/4.56.4/realsense2_camera/src/base_realsense_node.cpp) 的 `frame_callback`、`publishMetadata`、`frameSystemTimeSec` | Borrow 官方 frameset、aligned depth、CameraInfo 与逐帧 metadata 路线；保留本地显式 provenance/clock mapping adapter 合同。驱动的近似同步或 ROS 时间换算本身不能提供测得的设备映射不确定性证书。无设备，未安装或改写驱动。 |
| 安装的 Ultralytics | `engine/predictor.py::preprocess/stream_inference`、`utils/torch_utils.py` CPU thread setting、`trackers/byte_tracker.py::update`；官方 [Predict 合同](https://docs.ultralytics.com/modes/predict/) | Borrow 同一 YOLO checkpoint、PyTorch CPU backend、ByteTrack upstream 与现有 bounded latest 槽。记录冷启动、YOLO、tracker、实际线程及输入参数；Reject 重写 AI、第二检测器、提高算力或隐藏首帧成本。 |
| MuJoCo 3.2 Renderer | 安装 `mujoco/renderer.py::render`；本仓库既有 private MjData、get/setState、同场景 RGB/depth 渲染 | Borrow 原生 optical-Z 转换；每次 `render(out=None)` 创建独立输出。Adapt 仅诊断原始帧导出：最多64组 immutable references，worker停止后压缩。额外 RSS 独立报告；不改传感器分辨率/帧率/内参或物理步长。 |
| Nav2 1.3.12 | 实际 Smac2D traversal、path validity、RPP cost regulation/setPlan、四个官方 BT 节点 | Borrow 原规划/控制插件；Adapt 有界周期与近目标抑制的候选树，仅诊断。Reject Recovery 整树替换、把社会代价变成 lethal、或将 Gaussian 当物理 Inflation 距离。详见 [决策链分析](NAV2_DECISION_ANALYSIS.md)。 |
| 本仓库 C++ 人物 node | 同帧缓存、source-time TF、原200ms双年龄、几何/关联与历史 gate | Adapt 检测到达即 `drain()`，保留10ms timer只作非阻塞重试。没有原生算法重写或时效门限变化。 |

本轮只对一个缩小 torso ROI 的离线候选进行同像素对照；保留原 depth/MAD/support gate，没有将更多有效样本等同于正确人体关联。候选覆盖仍不足、独立质量证据稀疏，未进入生产。第三方源码与派生资产继续只存在 ignored cache；本工程没有复制 upstream 到仓库。
