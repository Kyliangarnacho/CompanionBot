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
|56/64|f32×2 each|原control channel order的wheel-body相对PLL angle/rate，rad/rad/s|
|72/76/80/84|f32×4|被动roll/rollrate/navigation Euler yaw/yawrate；不替换control yaw|
|88|f32|bus voltage V|
|92/96|f32×2|左右current sense有效驱动窗口瞬时幅值A；未测/非有效窗NaN，不是实际Nm|
|100/104|f32×2|软件duty输出；不是actual feedback|
|108|u32|board faults|
|112/116/120/124|f32×4|原estimator path p/velocity/pitch/pitchrate，m/m/s/rad/rad/s|

129准备时保留同一快照；原STATUS先DMA发送后下一poll发送prepared129，不跨tick拼状态。不可因tx_busy用新时间重新盖旧数据。桥分别检查STATUS与129的序号/采样tick，129 horizon严格前进；时钟ACK单独nonce配对。未知flags不能授权运动。

MCU us来自扩展DWT，与2ms调度tick不同：tick是调度/Reference时基，不能直接乘0.002当设备采样时刻。DRDY是XL寄存器就绪事件，尚未测MEMS采集、gyro同ODR相位和滤波group delay。桥用保守时间区间、不假设双向USB延迟相等；ROS Header来自映射source/horizon，arrival仅记metadata provenance。clock interval+source uncertainty>2ms则空间unavailable，禁止arrival/identity fallback。

生产者`firmware/app/app.c`；消费者`mcu_bridge.cpp`、只读`decode_sensor_status`与calibration recorder。既有Reference/heartbeat/safety/resume迁移范围为零；部署新板级功能须升级firmware和bridge才能获得新增诊断。
