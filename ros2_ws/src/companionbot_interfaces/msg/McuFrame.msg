# Embedded transport v2 only. Not the frozen simulation PiMcuPacket v1 envelope.
# Commands: 1 ReferenceBlock v1 bytes; 2 heartbeat; 3 yaw f64;
# 4 safety (authority u8, reason u16); 5 resume (epoch u32, authority u8).
# Read-only extension: 6 clock nonce request (separate from command ingress).
# Receive: 128 status (144B), 129 hardware sensors v1 (128B), 130 clock reply (20B).
# Little endian, COBS/CRC32 added by the C++ transport. ReferenceBlock unchanged.
# For TX, control_tick is a deadline in MCU ticks (2 ms), at most 125 ticks ahead.
# For RX, control_tick is the MCU sample tick. Never subtract it from ROS time.
uint8 kind
uint32 session_id
uint32 sequence_id
uint32 control_tick
# TX: absolute CLOCK_MONOTONIC deadline on this Linux host; RX: local arrival.
string<=64 host_clock_id
uint64 host_deadline_monotonic_ns
uint8[<=672] payload

# RX129 only: bounded four-timestamp mapping of its coherent estimate horizon.
# Mapping is independent of spatial/calibration qualification. Never arrival.
bool device_time_mapped
uint64 sample_horizon_monotonic_ns
float64 device_time_uncertainty_s
