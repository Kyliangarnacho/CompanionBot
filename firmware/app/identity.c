/* Retained for SWD and read-only UART identity request8/reply132. */
#include "board_profile.h"
const char cb_firmware_identity[] =
#if CB_HW_DRIVER_DRV8833 || CB_HW_IMU_MPU6050
    "CompanionBot-v1-build-run-r1;wire=2;sensor=1;maintenance=1;driver=" CB_HW_DRIVER_ID ";imu=" CB_HW_IMU_ID ";operator=" CB_HW_OPERATOR_ID ";calibration-sha256=" CB_FW_CONFIG_SHA;
#else
    "CompanionBot-v1-build-run-r1;wire=2;sensor=1;maintenance=1;driver=4035-ref3318;calibration-sha256=" CB_FW_CONFIG_SHA;
#endif
