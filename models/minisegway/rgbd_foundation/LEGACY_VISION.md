# Legacy / Research 视觉度量清单

封存范围仅为不可靠的米制度量来源；既有 RGB、YOLO person 检测、ByteTrack、Master/OSNet/ReID 均保留。源码、配置、原始成功/失败、训练测试和历史报告均原地保存，没有为归档移动目录或破坏 import。

| 研究路线 | 保留位置 | 当前正式消费边界 |
| --- | --- | --- |
| C920/C920e 单目＋YOLO26 Depth、torso median、provisional geometry | `companionbot_perception/core/{depth,master_depth,robot_geometry}.py`、`runtime/session.py`；`models/minisegway/stage7/` 原报告/证据 | 正式 `runtime/owner.py` 调用 session 时 `legacy_metric_depth=False`，不构造 YoloDepthAdapter，不产生旧米制 relative。显式历史脚本默认行为保留，只用于独立诊断 |
| 两 RGB＋OpenCV StereoSGBM、rectification/quality gates | perception `native/{include,src,test}` 的 stereo_depth、`runtime/stereo.py`；simulation `core/stereo_companion_scene.py`；`native_runtime/config/stereo_*.json` | 正式 launch 的 visual_companion_config 默认仍为空；仅显式旧研究配置可加载；VisualCompanionSession 向 motion DTO 恒定声明 invalid / legacy_metric_depth_research_only，不能凭旧证书恢复运动 |
| 单目 scale/bias、stereo scale-only 辅助、实验融合 | `runtime/rendered.py` 的 VerifiedDepthCalibration；`tools/verification/verify_visual_companion_render.py`、`verify_stereo_release.py` 等原工具；native_runtime 原证据根 | 验证器和证书原门禁不放宽；算法保留研究，生产 adapter 取消运动有效性，不作为 RGB-D fallback |

旧证据统一索引仍为 `models/minisegway/native_runtime/final_report.md`、`learning_log.md` 及 `results/session_20261023/`。单目 heldout RMSE约0.388m，stereo heldout RMSE0.06084m/P950.11031m、age P95239ms；原0.03m/0.09m/0.2s门禁均保持失败。不能以本轮理想 RGB-D 替它们改写结论，不能将算法单测通过当测距验收。

新的标准 RGB-D depth 来源是实际几何渲染或将来官方 D435 驱动，均走同一 typed 时间/几何合同。没有“Depth缺失→YOLODepth”“TF缺失→恒定pitch”或“双目失败→尺度拟合”的生产分支。旧算法的独立 fixture 可以测试其数学输出，但不存在由这些 fixture 授予生产运动的入口。FOLLOW 仍未验收。
