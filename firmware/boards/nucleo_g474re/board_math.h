#ifndef CB_BOARD_MATH_H
#define CB_BOARD_MATH_H
#include <stdint.h>
/* Pure board-boundary math, shared by real HAL adapter and host fault tests. */
int cb_encoder_delta(uint16_t now,uint16_t previous,int32_t maximum,int32_t *delta);
int cb_voltage_model(double torque_nm,double wheel_rad_s,double bus_v,
                     double resistance,double kt_wheel,double ke_wheel,double no_load_current,
                     double current_limit,double *duty,int *limited);
int cb_decode_imu(const uint8_t data[12],double accel[3],double gyro[3]);
int cb_voltage_model_bounded(double torque_nm,double wheel_rad_s,double bus_v,
                     double resistance,double kt_wheel,double ke_wheel,double no_load_current,
                     double current_limit,double bus_min,double bus_max,double motor_cap,
                     double *duty,int *limited);
/* MPU6050 burst0x3b: accel xyz, temperature, gyro xyz; big endian. */
int cb_decode_mpu6050(const uint8_t data[14],double accel[3],double gyro[3]);
#endif
