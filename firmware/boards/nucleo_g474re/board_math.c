#include "board_math.h"
#include <math.h>
int cb_encoder_delta(uint16_t now,uint16_t previous,int32_t maximum,int32_t *delta) {
    int32_t d=(int32_t)((uint32_t)(now-previous)&65535u);
    if(d>=32768) d-=65536;
    if(maximum<=0 || maximum>=32768 || d>maximum || d< -maximum) return 0;
    *delta=d; return 1;
}
int cb_voltage_model(double torque,double speed,double bus,double resistance,
                     double kt,double ke,double no_load_current,double current_limit,double *duty,int *limited) {
    return cb_voltage_model_bounded(torque,speed,bus,resistance,kt,ke,no_load_current,
        current_limit,11.8,15.2,12.0,duty,limited);
}
int cb_voltage_model_bounded(double torque,double speed,double bus,double resistance,
                     double kt,double ke,double no_load_current,double current_limit,
                     double bus_min,double bus_max,double motor_cap,double *duty,int *limited) {
    double current,voltage,cap;
    *duty=0; *limited=0;
    if(!isfinite(torque)||!isfinite(speed)||!isfinite(bus)||!isfinite(resistance)||
       !isfinite(kt)||!isfinite(ke)||!isfinite(current_limit)||!isfinite(no_load_current)||
       !isfinite(bus_min)||!isfinite(bus_max)||!isfinite(motor_cap)||bus_min<=0||bus_max<=bus_min||motor_cap<=0||bus<bus_min||bus>bus_max||
       resistance<=0||kt<=0||ke<=0||current_limit<=0||no_load_current<0) return 0;
    current=torque/kt;
    /* Candidate Kt is stall torque/(Istall-I0), so retain I0 explicitly.
     * This Coulomb-friction approximation requires physical identification. */
    if(fabs(speed)>1e-6) current+=copysign(no_load_current,speed);
    else if(fabs(torque)>1e-9) current+=copysign(no_load_current,torque);
    if(fabs(current)>current_limit) { current=copysign(current_limit,current); *limited=1; }
    voltage=current*resistance+ke*speed;
    cap=fmin(bus,motor_cap);
    if(fabs(voltage)>cap) { voltage=copysign(cap,voltage); *limited=1; }
    *duty=voltage/bus; return isfinite(*duty);
}
static int16_t s16(const uint8_t *p) {
    int32_t v=(int32_t)p[0]+256*(int32_t)p[1];
    return (int16_t)(v>=32768?v-65536:v);
}
int cb_decode_imu(const uint8_t data[12],double accel[3],double gyro[3]) {
    unsigned i;
    for(i=0;i<3;i++) {
        int16_t g=s16(data+2*i),a=s16(data+6+2*i);
        if(g>=32760||g<= -32760||a>=32760||a<= -32760) return 0;
        gyro[i]=g*0.0175*(3.14159265358979323846/180.0); /* +/-500dps */
        accel[i]=a*0.000122*9.80665; /* +/-4g */
    }
    return 1;
}
static int16_t be16(const uint8_t *p) {
    uint8_t little[2]={p[1],p[0]}; return s16(little);
}
int cb_decode_mpu6050(const uint8_t data[14],double accel[3],double gyro[3]) {
    unsigned i;
    for(i=0;i<3;i++) {
        int16_t a=be16(data+2*i),g=be16(data+8+2*i);
        if(a>=32760||a<=-32760||g>=32760||g<=-32760) return 0;
        accel[i]=a*(9.80665/8192.0); /* AFS_SEL1 +/-4g */
        gyro[i]=g*((3.14159265358979323846/180.0)/65.5); /* FS_SEL1 +/-500dps */
    }
    return 1;
}
