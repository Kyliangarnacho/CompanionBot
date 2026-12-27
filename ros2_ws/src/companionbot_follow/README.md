# companionbot_follow

Pi/上位机运动运行库，不执行actuator或物理arm。用ament_cmake＋ament_cmake_python构建；安装的原生模块缺失时明确报错，无Python运行fallback。

- C++ `MotionAuthority`：唯一FOLLOW/GUIDE_TO租约、epoch、freshness与撤销；`FollowController`组合原KF/history/Governor/BearingYaw。
- C++ `TwoPathProducer`：原FULL/LIGHTWEIGHT scheduler/lifecycle与25sample ReferenceBlock；直接复用Ruckig0.19.4。FULL只在接受计划时低频调用原SciPy cached-KKT数学solver。
- `runtime/navigation_motion.py`、`runtime/native_follow.py`：薄DTO/时钟/配置与数学solver组合。rclcpp ingress直接共享同一native owner，不经500Hz DDS往返。
- Python `core/`与`reference_producer.py`保留冻结实验和oracle；不再是正式导航/视觉运动状态机。

书店导航走 C++ 运动入口和共享授权对象。硬件运行时也复用该授权对象与参考生成器。正式交互的 Master 和 RGB-D 多人观测均不能直接授权 FOLLOW，旧渲染深度路径仅供研究。详见[运行架构](../../../docs/RUNTIME_ARCHITECTURE.md)和[跟随门禁](../../../models/minisegway/native_runtime/follow_native_contract.md)。
