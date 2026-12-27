# Native baseline bounded closeout

本附件属于 RGB-D Foundation 工程，不建立另一份 final_report。复核日期 2026-10-26；实际证据根为 `results/session_20261026/native_baseline/`。无 commit/push、GUI 或实体设备操作。

## 当前 owner 与保留范围

正式入口保持 `scripts/demo_stage8_interaction.py`，默认 Fake、显式 Nav2。`NavigationMotionAdapter` 仅作 DTO/clock 转换并绑定同一个 C++ `MotionAuthority`，没有 Python task/lease/epoch 状态机或 fallback。`build_navigation_reference` 唯一创建 C++ `NavigationRuntime`，由 C++ `TwoPathProducer` 生成原 25-sample / 640-byte ReferenceBlock，直接调用共享 C99 `cb_mcu_safety` / `cb_mcu_step`。rclcpp ingress 和独立 C++ `spatial_state` 均为实际运行消费者。Python 保留原 MuJoCo runner、冻结物理控制、高层 Agent/Supervisor、AI 和 FULL 低频数学求解。

`mapping_motion.py`、`packet_link.py` 及 Python MCU 是原冻结/有限预授权实验的有效消费者；不能为“零 Python”而删除或迁移。`tests/oracles/navigation_motion_python.py` 和 `navigation_packet_link_python.py` 只由显式测试/benchmark 加载，正式导航无其 import。原 Native Migration Audit 的迁移前图已增加醒目的当前 owner 前言，历史正文保留。

八包职责保持：interfaces 提供 typed 合同；control 提供共享 C99 控制/安全、通信与空间状态；follow 提供 native authority/producer/follow；simulation 提供原物理与传感器适配；perception 提供原 AI 和感知几何；behavior 提供原 Agent/Supervisor；description 提供唯一机器人几何/TF 资产；bringup 组合这些 owner。原 map version `b48c61b3b2bf76d5`、mapping/AMCL 的互斥 map→odom、1 ms physics / 2 ms control、Q actuator OFF、ReferenceBlock 和物理 arm 合同均保持。RGB-D 人物输出不进入上述 motion 链。

## HARD_STOP 与数值边界

当前 `native/src/mcu.c` 在接受每个有效新 HARD sequence 时同步 `revoke`：增加 reference epoch，清空 active/next/reference sequence、pending/armed resume，并重新约束新 yaw；适用于 NORMAL、制动和已停止状态。重复/陈旧 sequence 拒绝，独立 heartbeat/starvation fault 不被外部 reason 覆盖。该核同时链接正式 native simulation 与 STM32 固件，不在 Pi 叠加第二状态机。

本轮原 fixture 的 10000 control ticks：消费参考、权限/块/epoch/状态、物理 qpos/qvel、requested/actual torque 保持原比较条件；控制与 reference 门禁通过，全部物理 motion 列 exact。严格全面 parity **仍失败**：`block_start_time_s` 和 `intent_source_time_s` 最大差 `3.4283687000424834e-12 s`，超过既有 `2e-12`。SAFETY DTO 分别来自 Python 的累加 MuJoCo double time 和 native integer tick×dt；NORMAL block start exact，NORMAL generated time 差最大 `3.2951419370874646e-13 s`。两列映射到原 control tick exact 仅解释表示差异，不等同原浮点门禁通过。本轮不改时间戳、physics 或 tolerance。

## 唯一性能复现与停止条件

严格执行原 fixed20s cancel-during-resume：两个独立 functional trace 后以 Python/native/native/Python 四 fresh processes 运行一次。无 AI/GL/DDS/cProfile；source、model、config、环境和已加载库公平性检查通过。原始证据为 `physics_macro_attempt1/`，suite 按严格 metadata FAIL 正确非零退出；所有六个子进程正常，`performance_measurement_valid=true`。

| 同一全窗口两 run 总计 | 历史 Python→native | 本轮唯一复现 Python→native |
| --- | --- | --- |
| wall | 16.989→17.722 s（退化 4.314%） | 17.638→17.476 s（改善 0.918%） |
| process CPU | 18.867→19.689 s（退化 4.356%） | 18.585→18.377 s（改善 1.123%） |
| peak RSS | 665.688→672.598 MiB | 666.047→672.652 MiB |

旧负结果保留，约 4.3% 退化没有在这一次有限复现稳定出现，不能宣布全系统 C++ 提速。三个 probe 方法的总 wall 本轮为 0.728→0.333 s；其余窗口为 16.910→17.142 s，仍由模型/physics/估计/必要日志与报告/调度等未分段部分主导。`bounded_performance_analysis.json` 保留旧/新 SHA、逐模块总量及历史独立 cProfile 索引。历史 profile 不与公平计时混算；本轮没有足够证据把剩余差异归为某个可安全修复的高价值根因，因此停止该性能分支，无额外重复或生产优化。

## 回归记录与限制

- `.venv/bin/python` 为 Python 3.12.3，pip 同属该 venv。实际 native modules、spatial ELF 与 C99 core 的路径/SHA 记录在 `owner_artifacts_before_rgbd_build.json` 和 `owner_artifacts_after_rgbd_build.json`；已消费统一八包新构建。原控制/地图/验收门禁与脚本的 13 项 SHA 均保持，见 `summary.json`。
- 允许本机 socket 的定向 Native/MCU/Agent：`pytest_allowed.txt` / JUnit，**206 passed / 26.60 s**。初次 sandbox 的异步 self-pipe 阻断现场保留为 `pytest.txt`，没有修改 Agent 逻辑掩盖环境限制。
- C99 8/8 CTest 通过，包括 armed cancel、braking revoke、duplicate STOP、lower authority、new authorization 与 heartbeat revoke。首次 follow CTest 未加载 overlay 的导入失败保留；纠正环境后通过六项 native C++/producer/full/algorithm wrappers，另外两项受并发新增 RGB-D 源未安装影响。统一构建后两项重跑均通过，见 `follow_ctest_post_build_wrappers.txt`；不把初次失败覆盖。
- 正式相机 owner 显式 `legacy_metric_depth=False` 后，原 Master/ReID session、正式 Agent/interaction/dataflow/lifecycle/inbox **107 pytest / 6.73 s 通过**，见 `formal_camera_legacy_removal_pytest.txt` / JUnit。保留 RGB / YOLO / ByteTrack / Master / ReID，正式 `session.main` 不创建 Legacy depth adapter/worker；原诊断 CLI 默认仍保留历史算法。该组为软件回归，不冒称新实体相机或模型精度验收。
- 统一构建后的原 **82 s SLAM / posthoc 通过**，见 `slam/mapping/{summary,evaluation}.json`：41000 control ticks / 21.768 m，820/820 scan 均有 source-time TF；原 161×161 / 5 cm 图、geometry P95 5.975 cm、pose RMSE 1.105 cm、125 graph nodes / 208 edges / 84 cross-lap edges，原全部控制/地图门禁通过。保存的是本轮回归诊断成果，不重绑定正式 Bookstore 地图。原 toolbox 1 条 queue-full filter 日志保留，不能称内部零丢弃；本轮未重复已无影响的六项历史 lifecycle 故障。
- **60 s 唯一正式 app / Nav2 通过**，见 `formal_navigation/summary.json`：离线原 FunctionModel → 原 Agent/Supervisor → 实际 Nav2 Action / AMCL / Smac2D / RPP → C++ authority / scheduler / 共享 C99 MCU → 30000 tick 原物理。两个不同 task 到原 service_desk 均完成，3 s 停稳误差 11.153 / 11.580 cm，零障碍接触/意外接管，10 个 bound-goal markers、正常 CLOSED/cleanup。保留 5 条原 TF message-filter 丢弃；未改时间戳/容忍门限。该回归覆盖本次实际影响，不能冒称再次完成历史 190 s 三目标巡游。
- **20 s pending-resume 真实物理回归通过**，见 `pending_resume/summary.json`：12.10 s 取消后旧 authority 撤销、旧恢复没有生效，后续速度峰值 0.00206155 m/s、零意外接管、原全部控制门禁通过。其余七项无改动故障保留上轮证据，本轮不重复占用资源。

`summary.json` 分开记录 `baseline_regression_passed=true` 与 `strict_metadata_parity_passed=false`。正式新构建的运行结果明确 `follow_enabled=false`、`rgbd_source=null`，退出后 `authorized=false` / `mode=NONE`；本附件的旧链回归不把新影子数据接入运动，也不宣称 RGB-D 性能通过。日志中的 source freshness、source-time TF 和 middleware 内部 filter 丢弃是不同量，分别保存于 `retained_tf_filter_messages.json` 和原始数据。

未连接 D435、Pi 5 或 STM32 实体。原视觉 FOLLOW 的深度证书、连续时效和全向 guard 未通过；本轮人物观测不改变其拒绝状态。严格时间字段 parity 与整机性能归因边界继续作为剩余事项。
