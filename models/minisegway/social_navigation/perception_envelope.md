# 人物观测节拍与可适用运动范围

本文件是 Social Navigation 唯一 final_report 的支撑分析。以下是对**上一轮保留的两次 12s balance 原始运行**进行的独立离线计算，不是新 SOCIAL 运动测试。输入、SHA256、完整统计、脚本及定义见 [results/observability_prior/summary.json](results/observability_prior/summary.json) 与 [analyze.py](results/observability_prior/analyze.py)。没有修改旧原始证据。

## 真实有效更新及方向质量

| 指标 | `bookstore_8hz_shm1` | `bookstore_8hz_shm_repeat` |
| --- | ---: | ---: |
| 有效位置数组 / 有效人物位置 | 35 / 43 | 40 / 52 |
| 有效位置帧 / source s | 2.917Hz | 3.333Hz |
| 有效位置数组 wall age P50 / P95 / P99 | 130.1 / 141.2 / 148.0ms | 126.5 / 146.5 / 146.7ms |
| 到达时剩余 wall TTL P50 / 最小值 | 69.9 / 50.8ms | 73.5 / 53.3ms |
| 每 ID 相邻有效位置 source gap P95 / max | 0.876 / 1.376s | 0.3504 / 1.126s |
| 首个有效位置到达的物理运行 offset | 5.183s | 4.142s |
| `velocity_valid` 样本 | 30 | 34 |
| 表面速度 P50 / P95 | 0.107 / 0.342m/s | 0.110 / 0.342m/s |
| 速度协方差最大主轴工程 sigma P50 / P95 | 0.204 / 0.286m/s | 0.205 / 0.300m/s |
| speed / sigma 最大值 | 1.752 | 1.717 |
| speed > 3 sigma 的方向合格样本 | 0 | 0 |

这里有效位置数组的年龄分布与旧报告的“所有 available 数组”分布不同；后者包含可以处理但没有有效人物位置的帧。每 ID gap 是临时 track 的采样事实，不是已证明的人体连续运动间隔。sigma 来自既有未标定工程协方差，比例门禁只能拒绝明显不稳定方向，不能给出真实概率保证。当前没有非对称人物运动方向的证据支持。

逐帧 post-hoc Hungarian 几何关联也发生变化：SHM1 的 track1 在 seq36→37 从 walker_a 改配 walker_b，随后 seq38→49 改回；repeat 的 track2 在 seq37→38、seq40→49 改配两次。这是**逐帧最近几何关联的变化**，并非认证后的永久身份切换计数。它至少说明不能仅用同一个 ByteTrack ID 宣称身份连续，并在遮挡后沿用旧方向。

## freshness 覆盖上界与 Costmap 节拍

对每个 consumer_valid 且至少含一个有效位置的数组，计算 `[recorder 到达, min(采集 host+200ms, 下一整帧到达, physics 结束)]` 的可用区间。新数组会替换旧快照；本计算忽略 ROS source-age gate、实际插件额外消费延迟和 Costmap 调度，因此只是**乐观 wall freshness 上界**。

| 该上界 | SHM1 | repeat |
| --- | ---: | ---: |
| 有限 physics host window | 12.549s | 12.372s |
| 合计可用区间 | 2.373s | 2.806s |
| 全运行可用时间比例 | 18.91% | 22.68% |
| 首个有效位置之后的可用比例 | 32.22% | 34.10% |

这不是社会插件实测 coverage，也不是传感器整机可用率。它说明，即使最终消费者即时处理且没有 costmap 采样损失，当前观测的 200ms 原始采集 TTL 也不能连续提供当前位置。

冻结 local Costmap 10Hz（100ms），global 2Hz（500ms）；当前到达剩余寿命多为 50–84ms。一个完整有效更新可以落在两次 update 之间并在下次 update 前过期。增加 subscriber history 不改变这个事实；保留到下一更新会把过期观测变成当前位置。shadow 必须实测 accepted、expired、更新时有代价和清除的比例；不能把数据源配置 8Hz 等同于可信 8Hz 跟踪。

## 有条件的速度范围推导

设 `A` 为采集到消费的最大有效年龄，`G` 为两次可信人物位置之间的**有证据上界**，`T_decision` 为 costmap/规划/控制/权限链额外延迟上界，`T_stop` 与 `D_stop` 为原控制链在初始速度/加速度状态下的实测停稳时间和位移，`E` 为人物观测/关联/几何误差界。相对闭合速度 `V_rel` 的保守未观测闭合量可写为：

```text
H = A + G + T_decision
D_required >= E + V_rel * H + D_stop + V_person * T_stop
```

其中 `D_required` 是相遇前可用的实体净间距，不是到 torso anchor 或 actor origin 的距离。等式是常速/有界运动下的工程保守分解；人体突然加速还需加速度项，未知意图不能删掉该项。若任务预留的净间距为 `D_budget`，且以上界限均已证明，则可由这条不等式解出该具体场景允许的最大相对速度。观测年龄/更新间隔不能与 sim/host 不同 clock domain 混算。

当前缺少可证明的未来 `G` 上界、身体表面到完整占据的误差界、碰撞距离处的动态速度误差和同场景的 physical braking trace。已有 gap 的 P95 不是最大上界；有限 max 也不是未来保证。因此**没有已认证的正数最大相对速度**，不把当前 3m/s 生产者 sanity cap 当成可导航速度范围。

仅用于理解量级：假设相对闭合速度为 0.35m/s，旧数据最差已观察 gap 1.376s 内就能移动 0.482m，尚未加 200ms 年龄、决策和制动。这不是安全距离证明，也不据此提高现有限幅。导航 desired 0.20m/s、adapter cap0.25m/s 均保持原值。

既有 MCU safety 的 `safe_max_deceleration=0.5m/s²`、jerk0.8m/s³ 是限制值，不是从任何状态都能立刻获得的恒定减速度。其 brake 是 jerk-limited acceleration servo，含速度衰减与隐藏参考交接，不能仅用 `v²/(2*0.5)` 作为整个自平衡机器人实测制动距离；更不能拿 FOLLOW 的独立保守障碍 guard 当作 Nav2 社会安全认证。本轮不改变这些参数。

## 限定资格与停止条件

当前支持继续完成唯一 Layer、离线/native/DDS 故障检查和无 motion 权限的 shadow。对称测得表面偏好不需要假造人物中心或方向；它仍需要每次 update 的时间/TF 有效性。

正式 SOCIAL 物理资格必须另外通过 Gate 0、人物有效性、失效→既有 Supervisor/MotionAuthority 等待链路与固定动态场景预检。当前旧数据不足以支持该资格；后续实际新数据改善与否由报告保留，不通过延长 200ms TTL、压低真实障碍、缩小安全距离、重盖戳、提高硬件配置或增加预测器补齐。相同阻断只做一轮能区分原因的有限调查，没有信息增益则保留失败并停止相关运动分支。

完整感知负载原报告约 CPU247–263%（单核=100%）、summed process RSS2036–2043MiB，含渲染/AI/诊断并可能重复 shared pages；不是本 Layer 开销，也不证明 Pi5 容量。新增 Layer 必须单独测 compute P95/P99、进程 CPU/RSS 与整图影响。D435 同步/时钟/真实材质、Pi5持续吞吐、实体制动和人工 GUI 均未验。
