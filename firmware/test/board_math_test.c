#include "board_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void) {
    int32_t d; double duty,a[3],g[3];int limited;uint8_t data[12]={0};
    assert(cb_encoder_delta(3,65530,200,&d)&&d==9);
    assert(cb_encoder_delta(65530,3,200,&d)&&d== -9);
    assert(!cb_encoder_delta(1000,0,200,&d));
    assert(cb_voltage_model(.2,0,14.6,2.18,.3885,.552,.2,1.375,&duty,&limited));
    assert(duty>0&&duty<1&&!limited);
    assert(cb_voltage_model(20,200,14.6,2.18,.3885,.552,.2,1.375,&duty,&limited));
    assert(limited&&fabs(duty-12/14.6)<1e-12);
    assert(!cb_voltage_model(NAN,0,14.6,2.18,.3885,.552,.2,1.375,&duty,&limited)&&duty==0);
    assert(!cb_voltage_model(.1,0,11,2.18,.3885,.552,.2,1.375,&duty,&limited));
    data[0]=1;data[6]=1;assert(cb_decode_imu(data,a,g));
    assert(fabs(g[0]-.0175*3.14159265358979323846/180)<1e-12);
    assert(fabs(a[0]-.000122*9.80665)<1e-12);
    data[0]=255;data[1]=127;assert(!cb_decode_imu(data,a,g));
    data[0]=0;data[1]=0;data[6]=0;data[7]=128;assert(!cb_decode_imu(data,a,g));
    puts("board boundary units, wrap, clipping, finite, gyro/accel saturation passed");return 0;
}
