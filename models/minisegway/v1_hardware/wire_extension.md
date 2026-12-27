# Wire v2 read-only hardware extension, sensor schema 1

Outer version2、COBS/CRC32、session/sequence/tick、payload最大672B、原640B ReferenceBlock及144B STATUS全部不变。新固件与新C++ bridge识别以下kind；旧消费者可拒绝未知kind并继续原STATUS。clock probe默认关闭，不经过运动command入口，不更新heartbeat、reference epoch、resume或physical arm。

| Kind | Direction | Bytes | Payload little endian |
|---|---|---:|---|
|6|Pi→MCU|4|nonce u32；session必须本次boot；仅诊断|
|129|MCU→Pi|128|下表sensor schema1，50Hz coherent快照|
|130|MCU→Pi|20|nonce u32、MCU request dispatch us u64、response encode前us u64|

| Offset | Type | Meaning |
|---:|---|---|
|0|u32|schema=1|
|4|u32|flags: bit0 IMUvalid,1 encvalid,2 roll/nav-attitudevalid,3 voltage-model actuation,4 both current samples valid,5 left voltage/current-model clip,6 right clip|
|8/16/24|u64×3|estimate horizon/XL-DRDY source/SPI read-complete us；同MCU单调clock，不是Pi arrival|
|32/44|f32×3 each|ROS base轴accel m/s²、gyro rad/s；core sensor {-sy,sx,sz}转换|
|56/64|f32×2 each|原control channel order的wheel-body相对计数angle/差分rate，rad/rad/s|
|72/76/80/84|f32×4|被动roll/rollrate/navigation Euler yaw/yawrate；不替换control yaw|
|88|f32|bus voltage V|
|92/96|f32×2|左右current sense条件有效drive/brake窗口瞬时幅值A；未测/非有效窗NaN，不是实际Nm|
|100/104|f32×2|软件duty输出；不是actual feedback|
|108|u32|board faults|
|112/116/120/124|f32×4|原estimator path p/velocity/pitch/pitchrate，m/m/s/rad/rad/s|

129准备时保留同一快照；原STATUS先DMA发送后下一poll发送prepared129，不跨tick拼状态。不可因tx_busy用新时间重新盖旧数据。桥分别检查STATUS与129的序号/采样tick，129 horizon严格前进；时钟ACK单独nonce配对。未知flags不能授权运动。

MCU us来自扩展DWT，与2ms调度tick不同：tick是调度/Reference时基，不能直接乘0.002当设备采样时刻。DRDY是XL寄存器就绪事件，尚未测MEMS采集、gyro同ODR相位和滤波group delay。桥用保守时间区间、不假设双向USB延迟相等；ROS Header来自映射source/horizon，arrival仅记metadata provenance。clock interval+source uncertainty>2ms则空间unavailable，禁止arrival/identity fallback。

生产者`firmware/app/app.c`；消费者`mcu_bridge.cpp`、只读`decode_sensor_status`与calibration recorder。既有Reference/heartbeat/safety/resume迁移范围为零；部署新板级功能须升级firmware和bridge才能获得新增诊断。

## Build & Run r1 显式增量（wire2/schema1兼容）

|Kind|Direction|Bytes|Owner / payload|
|---|---|---:|---|
|7|维护工具→MCU|16|schema u32=1, side u32(0left/1right/2STOP), signed duty f32, duration_ms u32|
|8|Pi诊断→MCU|0|只读identity request，本次session|
|131|MCU→维护工具|32|schema u32=1,result u32(CB_*),state u32,remaining_ms u32,board_faults u32,flags u32,requested duty f32,side u32|
|132|MCU→Pi诊断|变长|以NUL结尾ASCII firmware identity，包含实际calibration header SHA256|

7仅由独立`tools/embedded/motor_bench.py`产生，正常bridge TX whitelist不增加。正常boot拒绝7；PC9本地维护boot拒绝正常1/2/3/5，安全4只执行维护STOP。pulse须同session、递增sequence、receipt时frame.tick在当前..当前+250tick、单轮≤10%≤1000ms；pending至多2500tick等physical arm新边沿并按住。状态0idle/1pending/2active/3done/4aborted；完成不授权正常motion，退出维护必须拔跳线重新boot。STOP在维护boot不受sequence拒绝影响，不能恢复旧pulse。固件生产者与单独串口维护消费者同步部署。

129原有bit0..6保持，新增bit7=raw IMU收到、bit8=encoder timer运行（不证明接线完整）、bit9=bench qualification、bit10=维护boot、bit11=physical arm输入、bit12=急停return。未知flag不授权运动。offset56/64现在持续输出真实TIM累计计数经候选CPR/符号换算的相对角/差分速率，供未calibration时人工方向检查；bit1仍只在已接受sensor校准后有效，不把原始诊断伪装成合格估计。路径p/v/pitch/thetadot仍来自原estimator；无合格sensor则NaN。

电气CS从旧G2改为DRV8874的offset0/gain1.1205V/A；允许稳定drive/brake相位诊断，内部chop与ADC异步仍不能提供准确Nm或峰值保证。原640B Reference、144B STATUS、128B SENSOR、clock request/reply结构未变。
