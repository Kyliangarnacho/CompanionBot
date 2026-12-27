# companionbot_behavior

本包负责交互会话和高层任务。Agent 可以请求行为，不能下发轮端命令、恢复 MCU 或执行物理 arm。

- `app.py`：根脚本 `scripts/demo_stage8_interaction.py` 和 ROS entry 共用 `main`。只有根脚本注入 bringup 的硬件启动函数。
- `runtime/session.py`：正式 asyncio 会话，组合 Agent、目录、后端、监控及清理。单独运行此模块仅供文字诊断。
- `core/`：Vosk 唤醒、问句识别（正式 app 默认 SenseVoice）、流式语音与打断、图像问答、Catalog 和 BehaviorSupervisor。图像只用于当前问答，不能授权行为。
- `runtime/nav2_backend.py`：校验地图绑定，通过 Nav2 Action 处理带路、反馈和取消，通过 NavigationControl 申请或撤销运动租约。实际运动权限由 follow 包裁决。
- `ros/entry.py` + `interaction_bridge.py`：executable interaction，node /companionbot/interaction；只负责 typed robot/feedback、events、input/cancel/stop、diagnostics。
- `ros/runtime.py`：正式 app 的静态组合 owner；共享 context，每个 node 独立 executor 线程，处理异常和关闭。perception node 属于 perception 包。
- `runtime/inbox.py`：同步有界 ingress，64 项、local control 优先、满载拒绝；保留 ROS provenance / input_id / 消费 deadline。
- `ros/input_guard.py`：同机 clock/source/epoch/sequence/freshness gate。
- `diagnostics/`：原 cloud/Stage 8 验收。
- `test/` + setup.cfg：ROS input 与原 Linux/Agent/Catalog/Supervisor/interaction 回归。

仿真模式下，`--fake` 选择离线语言模型，`--navigation-mode` 独立选择默认 Fake 或显式 Nav2 后端。后者要求场馆目录和版本化地图绑定。硬件组合由 bringup 做设备与能力检查，实体执行尚未验收。

`queued` 仅表示入队，`ACCEPT` 仅表示接纳任务。按 `input_id`、`turn_id`、`task_id` 追踪异步反馈。当前 ROS 事件和诊断中的后端名固定为 `fake`，应结合会话 manifest 和具体任务反馈核查。见 [运行架构](../../../docs/RUNTIME_ARCHITECTURE.md)。
