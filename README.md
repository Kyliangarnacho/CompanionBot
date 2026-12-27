# CompanionBot

V1已有[制造资料、固件和hardware部署入口](docs/HARDWARE_V1.md)，原权限/producer到UART已通过软件联调；整机制造/保护仍HOLD、无实体验证，默认电机输出禁用。

最新[V1-Lite采购与组装包](models/minisegway/V1_Lite_Build_Release/README.md)推荐Pi5＋G474轻量方案A，典型1712元、逐项封顶1970元；含实际器件适配、B独立按钮固件与首次启动资料。关键SKU/报价须付款前确认，默认DISARMED，实物尚未验证。

CompanionBot 是面向双轮自平衡陪伴机器人的研究项目，结合自然交互、视觉感知、目标跟随与平衡控制，探索机器人如何理解用户、持续观察环境并执行受约束的行为。

## 项目功能

| 功能 | 已有能力 | 当前验证范围 |
| --- | --- | --- |
| 视觉感知与目标锁定 | 人物检测、持续跟踪、Master/ReID；RGB-D 多人空间观测基座 | D435 为唯一未来 RGB-D 参考；Bookstore 虚拟传感器与影子观测，实体未测 |
| 目标跟随与运动规划 | 原生 KF/Governor、完整参考生命周期、二维转向、安全接管与单一运动权限 | MuJoCo 仿真；旧米制度量已封存，RGB-D 观测无运动权限，视觉运动跟随尚未验收 |
| C++/C 运行层 | C++ task/lease/epoch、rclcpp 命令与空间节点、批量 ReferenceBlock、共享 C99 MCU 安全核心 | WSL 主机真实构建/运行；Pi 5 实时性与实体执行待测 |
| 自平衡与轮端控制 | 状态估计、纵向 LQR、yaw PD、轮端转矩分配、共享 C 控制核心及 STM32 HAL 工程 | 冻结仿真与主机对照；Pi/MCU 完整实机链仍待接入 |
| 商业场景与自主导航 | AWS Bookstore 完整资产、SLAM Toolbox 建图、AMCL、官方 Nav2 规划/避障与多目标导航 | WSL2 MuJoCo 真实物理与传感器估计；实体 LiDAR、Pi/MCU 执行与 GUI 人工验收待完成 |
| 社会空间代价 | 唯一 C++ Nav2 Layer，消费真实 RGB-D 人物表面观测；固定动态人物测试场景 | 几何候选及规划读取期限未过资格，正式 SOCIAL 运动保持 NO-GO，见[报告](models/minisegway/observable_encounter_v1/final_report.md) |
| 自然交互与行为请求 | 本地语音唤醒、多轮对话、按需视觉问答、场馆检索与歧义澄清、带路、流式语音、打断/取消/休眠 | Supervisor 审核；默认 Fake，显式 Nav2 模式接版本化地图目标与原平衡控制链 |

当前主开发环境是 Ubuntu 24.04 + ROS 2 Jazzy。Windows 的真实设备证据保留；WSL2 使用无设备交互或感知回放，音频可通过 WSLg 桥检查。Bookstore 的实际建图、定位、多目标物理导航和 Agent 带路已验证，见 [商业场景导航与运行方式](docs/RETAIL_NAVIGATION.md)；原房间建图回归见 [二维建图说明](docs/SLAM_MAPPING.md)。实机视觉跟随及硬件执行尚未接通。

## 系统架构

从[架构总览](docs/ARCHITECTURE.md)选择运行模式，查看九个 ROS 包、Pi 与 MCU 的职责，以及带路、视觉和底盘的数据流。查接口和命令可直接进入[交互运行](docs/RUNTIME_ARCHITECTURE.md)、[空间状态](docs/SPATIAL_STATE.md)、[建图](docs/SLAM_MAPPING.md)、[导航](docs/RETAIL_NAVIGATION.md)或[跨语言控制](docs/CROSS_LANGUAGE_EMBEDDED.md)。

[开发策略与任务清单](docs/DEVELOPMENT_PLAN.md)按无设备验证、实体调试和后续研究列出依赖与验收条件。当前能力、限制和历史证据见 [CURRENT_STATE](CURRENT_STATE.md)。

## 已验证能力与关键数据

| 能力 | 证据及适用范围 |
| --- | --- |
| Legacy 感知执行（保留历史） | C920 1280×720 最终无 GUI smoke：300 帧、124 组严格同帧配对、104 条 robot-relative observation；运行过 pending reference 与新 ID ReID reacquire |
| Legacy 感知耗时 | 两次 Windows CPU 短测：depth 12.04–14.03 Hz、infer median 68.59–82.19 ms；detector 主链 25.60–27.23 Hz。两次原始结果均保留，不是 Pi 性能承诺 |
| Legacy depth 代价 | 先前同分辨率对照中，加入 depth 使 detector 吞吐降低 6.12%，median call 增加 6.32 ms |
| 跟随估计与规划 | 带噪转弯 radial velocity RMSE：KF 0.056 vs raw 0.830 m/s；Stage 5 cached-KKT warm planning 3.75 ms，验证中无 reference underrun |
| 平衡与抗扰 | 冻结仿真 baseline 在 ±8° 坡面通过；12/12 个 0.5–1.5 N 短推扰恢复；固定偏载和单轮冲激测试无 fall/轮饱和 |
| 自然交互 | 真实多模态短测首文本 2.070 s、首 SAPI 提交 2.340 s；睡眠零模型请求/零问答取帧，流式取消与任务反馈有回归。耗时为有限开发机测量，非声学起声或普遍延迟保证 |

指标和限制见 [感知报告](models/minisegway/stage7/STAGE7_FINAL_REPORT.md)、[交互报告](models/minisegway/stage8/STAGE8_REPORT.md)、[当前工程状态](CURRENT_STATE.md)、[规划结果](models/minisegway/stage5/results/STAGE5_V1_5_SUMMARY.md)及 [控制 baseline](models/minisegway/stage4/results/final_baseline/STAGE4_FINAL_BASELINE.md)。这些测试不证明真人身份识别准确率、物理距离精度或安全跟随距离。

## 当前状态与实机待办

- 单台 RealSense D435 为未来主视觉参考；当前无设备。标准 RGB/Depth/CameraInfo、source epoch/同步和时间对应 TF 合同见 [RGB-D 人物观测](docs/RGBD_PERCEPTION.md)。
- C920＋YOLO Depth、自制双 RGB/SGBM 和尺度拟合保留 Legacy/Research 源码及失败证据；正式 app 保留 RGB/YOLO/ByteTrack/Master/ReID，默认不加载旧深度模型，不产生旧米制观测。
- RGB-D 人物数组接记录、RViz 和社会 Costmap shadow；正式 SOCIAL 运动与 FOLLOW 均未验收，实体安装/时钟/深度材料噪声与 Pi5 性能仍待验收。
- Stage 3–6 保持冻结。当前 follower 减速场景曾到 0.759 m，不能把目标距离当成硬安全下界；Q actuator production OFF。
- 交互支持受限的完整名字加口头打断，保留按钮/文字入口；尚无可靠 AEC 或远场噪声准确率认证。行为和导航反馈仍为模拟执行，不能等同实体运动或停止。

完整冻结状态：[CURRENT_STATE.md](CURRENT_STATE.md)。调试过程、负结果和阶段决策见 [项目 Learning Log](LEARNING_LOG.md)、[感知日志](models/minisegway/stage7/LEARNING_LOG.md)与[交互日志](models/minisegway/stage8/LEARNING_LOG.md)。

## 快速运行

在 Linux 使用仓库虚拟环境与 Jazzy overlay。当前入口、配置与调试命令见 [Linux / ROS 运行说明](docs/RUNTIME_ARCHITECTURE.md)；其中保留首次安装与设备检查索引，Windows 维护命令仍见原感知/交互运行文档。

```bash
cd ~/projects/CompanionBot
source scripts/env.sh
python -c 'import sys; print(sys.executable); print(sys.version)'
python -m pip --version
bash scripts/build_ros.sh
source scripts/env.sh
```

**视觉感知单层诊断（设备就绪后由用户操作）：**

```bash
python -m companionbot_perception.runtime.session --mode full --camera-device /dev/v4l/by-id/ACTUAL_CAMERA --preview
```

点击人物框后等待 `PENDING_LOCK → LOCKED`；`c` 清除，`q`/Escape 退出。设备路径必须按实测替换并核对标定设备身份。默认从 [final_demo.json](models/minisegway/stage7/config/final_demo.json) 加载 calibration、ReID policy 和 provisional geometry；可用 `--config`、`--opencv-backend`、`--reid-weights` 等参数覆盖对应入口。

当前配置与诊断命令见 [Linux / ROS 运行说明](docs/RUNTIME_ARCHITECTURE.md)；原设备与分层实验记录见 [历史感知运行说明](models/minisegway/stage7/RUNNING.md)。

**仿真跟随可视化（由用户操作）：**

```bash
python -m companionbot_simulation.scenarios.view_stage6_5_manual_2d_follow --duration 300 --realtime-factor 1.0
```

窗口由用户亲自操作。真实视觉与这个 synthetic follower 目前没有连接。

**唯一正式交互 Demo：**

```bash
python scripts/demo_stage8_interaction.py --no-camera --fake --headless --no-mic --no-tts --ros
# ROS launch 同样调用上述正式入口，默认无设备 / Fake / headless：
ros2 launch companionbot_bringup interaction.launch.py
```

示例中的 `--fake` 选择离线模型，导航后端独立默认为 Fake。当前终端模式输入“你好小柒”唤醒；无相机时 Master 不可用，FOLLOW 会被拒绝。找商品可用口语名称或功能描述，必要时补充条件；运动/导航仍为模拟执行。设备就绪后，同一入口可用 `--camera-device`、本地麦克风/TTS 与用户操作的 GUI；相机在休眠中继续感知。选择 Master 可查身份状态，不能据此授权视觉跟随。模型和原交互语义见 [交互运行说明](models/minisegway/stage8/RUNNING.md)，Linux 设备与 launch 参数见 [Linux / ROS 运行说明](docs/RUNTIME_ARCHITECTURE.md)。

**无相机、无 API 的旧文字诊断：**

```bash
python -m companionbot_behavior.runtime.session --fake
```

## 代码与成果索引

```text
ros2_ws/src/
  companionbot_interfaces/     messages/services、source stamps、Pi/MCU codecs
  companionbot_perception/     感知 core/runtime、ROS publishers、diagnostic/benchmark
  companionbot_follow/         运动租约、跟随估计、规划与参考生成
  companionbot_control/        MCU 估计与控制、安全仲裁、串口、硬件运行时与空间状态
  companionbot_behavior/       Agent/Catalog/Supervisor、正式 app、ROS interaction
  companionbot_simulation/     MuJoCo、packet 调度、Stage 1–6 scenarios/实验
  companionbot_description/    派生几何、Xacro 与 RViz 配置
  companionbot_bringup/        运行组合、预检、设备适配与进程管理
  companionbot_social_navigation/  人物表面观测时效检查与 Nav2 影子代价，无运动权限
scripts/                       唯一正式 Demo 薄入口、env/build helper
tools/environment/             Linux 安装与资产恢复
tools/embedded/                ST依赖、冻结参数与CubeMX/Keil配置工具
tools/hardware/                制造检查、设备盘点、只读初检与标定
tools/verification/            软件自动验收与审计
tests/                         跨模块回归
firmware/                      STM32 C/HAL、板级适配、ARM/Keil工程
models/minisegway/
  stage3/ ... stage6/           冻结控制/规划/跟随配置与结果
  stage7/
    config/                    最终 demo 配置
    results/                   最终完整链路 smoke 证据
    stage7_1/ ... stage7_7/     分阶段配置、历史报告与原始结果
    STAGE7_FINAL_REPORT.md      本阶段审查、验证和边界
    LEARNING_LOG.md             调试与试错记录
  stage8/                      Agent配置、最终报告、运行说明、Learning Log
    reference/                 退休helper/早期诊断与完整历史快照
    results/                   成功/失败与真实API/device证据
  stage9/                      Linux/ROS运行、接口边界、迁移报告与本阶段验证
```

第三方实现通过依赖或 `.venv` 缓存使用；模型权重和大体积生成数据保留在本地。MiniSegway 来源、CAD 与许可信息见 [模型说明](models/minisegway/README.md)及仓库已有 provenance/license 文件。
