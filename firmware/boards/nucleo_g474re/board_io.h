#ifndef COMPANIONBOT_BOARD_IO_H
#define COMPANIONBOT_BOARD_IO_H
#include "companionbot/control.h"
/* Hardware adapters must transform physical IMU axes into the frozen controller
 * sensor axes (pitch gyro[0], accel tilt atan2(y,z)), unwrap signed counts, remove
 * startup gyro bias, and report real sample age in the MCU monotonic domain. */
int cb_board_read_sensor(cb_sensor *sensor);
void cb_board_init(void);
void cb_board_poll(void);
uint64_t cb_board_time_us(void);
void cb_board_imu_irq(void);
typedef struct {
    uint64_t sample_us,available_us,horizon_us;
    double accel_base[3],gyro_base[3],bus_v,current_a[2],duty[2];
    double wheel_angle[2],wheel_rate[2];
    /* spi_errors is the retained diagnostic field name: SPI in Full, I2C in Lite. */
    uint32_t flags,faults,imu_sequence,spi_errors,encoder_errors,imu_association_rejections;
} cb_board_diagnostics;
const cb_board_diagnostics *cb_board_diagnostic(void);
int cb_board_actuator_ready(void);
/* Maintenance is a distinct boot selection, never a normal Agent command.
 * It still requires the original physical arm input, local interlock and an
 * independently reviewed bench-protection configuration. */
int cb_board_maintenance_boot(void);
int cb_board_bench_ready(void);
int cb_board_write_bench(unsigned side,double duty);
/* Return 1 means electrical command accepted. actual Nm stays NaN unless
 * independently measured; voltage/PWM execution cannot assert actual torque. */
int cb_board_write_torques(double left_nm,double right_nm,double actual_nm[2]);
void cb_board_disable_actuators(void);
int cb_board_physical_arm_requested(void);
unsigned cb_board_local_buttons(void); /* B only: PB0 forward, PB1 left */
uint32_t cb_board_boot_session(void);
#endif
