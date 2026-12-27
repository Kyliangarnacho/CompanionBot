# Observable Encounter V1 场景与独立可见性

唯一固定清单是 `config/encounters.json`；每个 `runtime_config` 可直接交给原 `RGBDSession`，无新运行时人物状态 owner。development/heldout 各六类，每场40s，固定seed42，路线在完整RGB/检测campaign前冻结，未按YOLO结果修改。旧场景、负结果和原始资产保留。

`tools/verification/observable_encounters.py --mode campaign` 是有限离线传感器资格工具，不是正式Demo或运动授权入口。它将原Bookstore、相机、人物骨骼动画和碰撞胶囊放在原第一帧物理底盘姿态；每个场景80个真实2Hz RGB-D帧经原YOLO/ByteTrack，独立post-hoc native skinned depth提供逐人像素分母。它没有积分机器人导航运动，未证明移动机器人与人物路线组合的物理安全，也未宣称任何SOCIAL行为。未来实际Action必须沿用原唯一权限链并重测实际轨迹。

| 类型 | development实际可见采样秒/人 | heldout实际可见采样秒/人 | 范围 |
|---|---:|---:|---|
| sustained | 40 | 40 | 前方纵向往返，启动10s后仍运动和可见 |
| shelf_crossing | 22 | 20 | 从左侧货架遮挡进入前方y=0走廊；尚无移动机器人Action路径交叉证书 |
| stop_wait_leave | 30 | 32.5 | 接近、保持位置、横向离开 |
| two_crossing | 40+40 | 40+40 | 两人不同前向距离横向交错、投影局部遮挡，胶囊保持分离 |
| empty | 无人物 | 无人物 | model内真实0 actor/skin，无藏在镜头外的人物 |
| visibility_loss | 16 | 19 | 先真实可见，再货架遮挡和出视野；不续旧点 |

这里的秒数是 `sum(actual_visible_source_samples)/2Hz`，不是连续积分可见时长；相邻样本间不插值。2Hz样本不能认证200ms TTL或95% costmap fresh-cycle。在线capture需另以相同source实际robot姿态重建可见性，不能复用固定底盘离线标签。

可见像素定义：在同一精确动画/相机姿态，原生MuJoCo逐actor-only skin depth与原完整场景depth在0.2–8m范围内相差不超过已有1cm诊断容差；同深度多人物ambiguity显式排除。全部像素数、图像面积比例、视场、距离、yaw、其他人物遮挡和几何不匹配分别保留。单表面不表示人体中心、完整占据或永久身份。

原始可见性记录先保留静态/robot合并遮挡；`classify_encounter_occlusion.py`随后在相同固定camera姿态真实空场景做一次原生geometry-ID raster，依据原geom名称与robot body ancestry细分同一批像素。`results/occlusion_detail.jsonl`中货架/other static/robot self/unresolved与原合并项逐帧计数exact一致；全部样本robot self与unresolved均为0。两人场景dev/heldout各77/78个逐人source样本有另一人物遮挡。固定姿态的分割不能复用给移动camera；像素样本和不当作连续遮挡时长。

碰撞检查在每16ms真实actor更新状态查询原MuJoCo `mj_geomDistance`，覆盖原world/robot/另一actor胶囊，floor支撑例外。12场×2501状态均无穿透，最小胶囊净距0.04929m。胶囊是原有场景代理，不能称完整蒙皮物理接触边界认证。不能只看`data.contact`：kinematic mocap与静态world的接触过滤会隐藏穿透，本轮有最小反例测试。旧路线人物与DeskA穿透不被新成功覆盖。

Borrow：安装态MuJoCo `Renderer.render`原生逆Z转光轴深度、skin群组选通与`mj_geomDistance`；Adapt：只在独立评价私有model中隔离actor skin；Reject：新增Python rasterizer、人物中心GT替代正式感知、从2Hz插值成连续fresh覆盖。官方接口资料：[Python rendering](https://mujoco.readthedocs.io/en/stable/python.html#rendering)、[mj_geomDistance](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-geomdistance)。本轮还实际读了安装Python Renderer实现，未只读README。

结果在 `results/encounters/`（960份sensor与960份posthoc、每场碰撞/可见性/原检测输出），原运行脚本独立快照 `results/encounters/evaluator_snapshot.py` 与manifest的SHA对应。检测框到人物表面的post-hoc多数关联只用于区分可见漏检/跟踪输出/深度拒绝，不授予在线身份。若raw_person_count>0而无唯一matching track，现有输出不能细分该人的YOLO漏检与ByteTrack拒绝，明确保留unknown。

旧12run在142个精确source点恢复后，514份原skin逐顶点exact，12run首帧已保存的255280个共同有效depth像素也全部bit-exact。10.626s后94帧/188个逐人样本全仍可见（4687–7701像素）且原YOLO/ByteTrack有相应框；184个逐人native输出为ambiguous_depth_boundary拒绝，4个逐人样本来自2份host_source_stale数组（run01 source12.002s、run04 source45.002s）。这排除这些实际source点上的离场/全部YOLO漏检解释，但没有插补全长连续分母。原始对照在 `results/historical_visibility/` 和 `results/encounter_accounting{.jsonl,_summary.json}`。

复现（同一项目venv与headless EGL；输出目录须尚不存在）：

```bash
source scripts/env.sh
MUJOCO_GL=egl .venv/bin/python tools/verification/observable_encounters.py --mode campaign --output-dir models/minisegway/observable_encounter_v1/results/NEW_SCENE_SESSION
MUJOCO_GL=egl .venv/bin/python tools/verification/observable_encounters.py --mode historical --output-dir models/minisegway/observable_encounter_v1/results/NEW_HISTORY_SESSION
.venv/bin/python -m pytest -q tests/test_observable_encounters.py
```

本次已完成campaign，无需再次执行以覆盖原件。既有结果的细分/摘要可执行 `MUJOCO_GL=egl .venv/bin/python tools/verification/classify_encounter_occlusion.py` 与 `.venv/bin/python tools/verification/summarize_observable_encounters.py`；它们只更新本工程派生post-hoc文件。
