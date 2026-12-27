# Observable Encounter V1 — learning log

本文件只保留可复用机制与取舍；资格以同目录唯一 `final_report.md`、`qualification.json` 和 `results/` 原件为准。

1. 最后有效位置更新不是最后可见时间。人物未离场、检测为空、深度拒绝、身份换号必须分别以同source像素和事件关联判定。对没有连续标签的时间段保留unknown，不能把总运行时长直接作为漏检分母。
2. Kinematic mocap与静态世界不一定产生MuJoCo contact。人物路线约束要查询真实collision geom间距；没有contact记录不能证明人物未穿货架。旧路线的碰撞缺陷不授权重写旧证据。
3. 真实无人负例需要零人物几何且保持相机、渲染、检测与消费者负载。关闭render或把人藏在任意远处会改变要验证的条件。
4. 浮动邻接深度连通能适应曲面，但局部深度连续不等于人体归属。OpenCV原生floodFill值得复用；表面像素纯度、负例和独立身份仍需单独评价。采纳率上升与锚点射线误差小均不能替代这项资格。
5. 实际采样点可定义可见表面锚点；单点不能定义人体中心、全身占据、永久身份或校准概率协方差。输出语义应随证据范围收缩。
6. Costmap update时fresh和planner读取时fresh是两个检查点。缓存网格和cached current不携带逐source期限；即使更新20Hz，恰好在200ms前更新、期限后读取仍有反例。应在原生接口边界停止，不用另一层缓存或延长TTL补洞。
7. Global社会软代价与local物理Inflation应有清楚语义。RPP的costConstraint会反解物理Inflation距离，不能将同数值的社会偏好冒充物理净距。global-only仍需通过planner读取期限，不是自动获得运动资格。
8. 软件Action、真实感知SHADOW、MuJoCo物理导航和实体硬件是不同证据层。保存负例并停在未过门禁处，不把软件路径偏移或GetCostmap采样当作社会物理行为改善。
9. 名义FPS增加不保证期限内覆盖。固定640×480从8升15Hz，在同负载中将渲染latest覆盖从0增至114、queue P95从0.77增至65.78ms，consumer age P95从178.4增至245.4ms；更多有效位置帧仍伴随更低fresh覆盖。应检查采集到消费者整链与真实可见分母，不能只优化不足0.4ms的native几何。
10. 严格source相同时，动画相位的浮点计算仍可能不同。MuJoCo逐1ms累加与16ms索引乘法在晚期产生float32 skin差；复现原累加时间后保存skin逐顶点exact，不需要扩大几何容差。此类重建修正只用于post-hoc，不重写原采集时间。
11. Canonical startup readiness的时间必须在线保存。最终ACTIVE状态不能补出首次ready source horizon；全窗口Costmap比例仍可报告，但不能冒充readiness后95%指标。诊断工具补字段与该字段实际验收是两件事。
