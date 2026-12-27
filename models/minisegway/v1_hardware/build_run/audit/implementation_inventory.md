# 开工清单（实现用，非放行）

已读当前及design_closure/audit/prior_documents两轮报告、配置与原始失败索引；分工分别追踪机械/电气、HAL/C99、Pi权限/producer/bridge。旧报告精确副本在本目录prior_documents，原始失败不覆盖。

| 状态 | 具体内容 | 本轮处理 |
|---|---|---|
| 直接复用 | C99 Safety/LQR/Yaw/allocator、2ms调度、640B Reference、COBS/CRC32、MotionAuthority、TwoPathProducer/Ruckig、原Agent/Supervisor/Nav2、HAL传感器及编码器 | 不重新综合、不复制状态机；接通设备组合 |
| 部分实现 | RX-only hardware profile、真实传感快照/clock probe、GPIO/ADC/PWM、部署/标定脚本、四板CAD、电气网表 | 完成串口producer/feedback、DRV8874适配、完整承重轮轴和实际部署命令 |
| 真正缺失 | 有界独立电机维护入口、台架命令、装配轴与标准轴承座接口、统一制造装配资料、任务到UART的软件贯通证据 | 新增必要接口与固定联调，不另起导航程序 |
| 等实物 | 精确质量/装配配合、供电阶跃/反灌、限流与温升、极性/传感时延、WCET、烧录读回、实体平衡 | 保持HARDWARE_VERIFIED=false；不得以PTY或HAL替身关闭 |

旧正式Agent/Nav2 readiness25s/pose0失败、直接挂轮径向负载拒绝、G2限流拒绝和原动力学所有失败保持。已有硬件K/I0=0只作独立硬件参数适配，冻结算法及比较条件不变。
