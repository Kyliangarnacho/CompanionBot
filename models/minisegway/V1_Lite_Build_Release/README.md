# V1-Lite 最终采购定版

**推荐A：完整Pi5＋G474运动底盘。典型1712元，逐项最高建议价合计1970元，实际付款硬上限2000元。** 保守预算2078，靠明确单项封顶和同规格备选控制，不把缺少固定闲鱼链接当作不能采购。备用B典型739元，封顶925元，只有A整篮确实无法压到2000才启用。

| 直接使用的资料 | 内容 |
|---|---|
| [A完整BOM](BOM_A.csv) / [B独立小车BOM](BOM_B.csv) / [推荐BOM](BOM_Lite.csv) | 价格类型、低/典型/保守、最高价、来源/关键词、超价动作和验货 |
| [购买顺序与规格](Purchase_Guide.md) | 二手Pi、国产替代、三个关键SKU的付款前确认 |
| [机械图与装配](cost_revision/mechanical/assembly.md) / [接线](cost_revision/electrical/wiring.md) | 两板DXF/STEP、简单打印件、180mm轮距、54行实际模块引脚 |
| [固件A/B](cost_revision/firmware/README.md) / [Pi配置](software/pi_profile.json) | 实际MPU6050/DRV8833/Lite参数，两个独立源，默认DISARMED |
| [从组装到首次平衡](Build_and_First_Boot.md) / [电源边界](cost_revision/Power_and_Safety.md) | 构建、烧录、标定、受限测试及停止步骤 |
| [一页最终报告](final_report.md) / [机器判定](qualification.json) | 选择、费用、节省、匹配程度及未验范围 |

价格不是成交锁价：准确驱动和高流电池仍是有来源锚点的估算，所选低电流电机也须供货方确认对应SKU。先确认这些规格/报价再付款；不能将普通板价格或不同电机参数套入。其余标准件可开始按上限询价/采购。**PURCHASE_READY表示按本包规格及封顶条件采购的方案就绪，不表示库存、结算价或实物已锁定。HARDWARE_VERIFIED=false。**

本轮已交付匹配器件的G474固件，不再使用旧4035参考固件冒充Lite。一次名义检查未跌倒，但原收敛标准未通过，首次受保护平衡仍需实物调试。旧报告/失败、重机械候选和原配置保留为历史；当前只按`cost_revision`机械/电气/参数及本页链接操作。D435/LiDAR见[未来升级清单](BOM_Full_Upgrade.csv)，不计首批成本和功能。
