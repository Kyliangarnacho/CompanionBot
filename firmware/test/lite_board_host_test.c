/* Actual selected board_io on explicit I2C/GPIO/TIM fixtures, no real hardware. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../boards/nucleo_g474re/board_io.c"
TestDwt test_dwt;
TestTamp test_tamp;
uint32_t SystemCoreClock=170000000u;
TIM_HandleTypeDef htim1,htim2,htim3;
I2C_HandleTypeDef hi2c1;
ADC_HandleTypeDef hadc1;
static uint8_t regs[256];
static unsigned gpio[3],bus_fail,edge_during_burst,bus_adc=1600;
int HAL_I2C_Mem_Read(I2C_HandleTypeDef *h,uint16_t address,uint16_t reg,uint16_t mode,uint8_t *data,uint16_t n,unsigned timeout) {
    (void)h;(void)mode;(void)timeout;assert(address==0xd0);
    if(bus_fail) return 1;
    memcpy(data,regs+reg,n);
    if(edge_during_burst && reg==0x3b) {edge_during_burst=0;test_dwt.CYCCNT+=170;cb_board_imu_irq();}
    if(reg==0x3a) regs[reg]=0;
    return HAL_OK;
}
int HAL_I2C_Mem_Write(I2C_HandleTypeDef *h,uint16_t address,uint16_t reg,uint16_t mode,uint8_t *data,uint16_t n,unsigned timeout) {
    (void)h;(void)mode;(void)timeout;assert(address==0xd0);
    if(bus_fail) return 1;
    memcpy(regs+reg,data,n);if(reg==0x6b && data[0]==0x80) regs[reg]=0;
    return HAL_OK;
}
void HAL_GPIO_WritePin(int p,unsigned mask,int value) {if(value)gpio[p]|=mask;else gpio[p]&=~mask;}
int HAL_GPIO_ReadPin(int p,unsigned mask) {return !!(gpio[p]&mask);}
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h,unsigned c){(void)h;(void)c;return HAL_OK;}
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *h,unsigned c){(void)h;(void)c;return HAL_OK;}
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h,unsigned c){(void)h;(void)c;return HAL_OK;}
int HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h,ADC_ChannelConfTypeDef *c){h->channel=c->Channel;return HAL_OK;}
int HAL_ADC_Start(ADC_HandleTypeDef *h){(void)h;return HAL_OK;}
int HAL_ADC_Stop(ADC_HandleTypeDef *h){(void)h;return HAL_OK;}
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *h,unsigned t){(void)h;(void)t;return HAL_OK;}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h){assert(h->channel==8);return bus_adc;}
void HAL_Delay(unsigned ms){test_dwt.CYCCNT+=ms*170000;}
static void sample(void){test_dwt.CYCCNT+=170000;cb_board_imu_irq();regs[0x3a]=1;cb_board_poll();}
int main(int argc,char **argv) {
    const char *mode=argc>1?argv[1]:"normal";cb_sensor sensor;double actual[2];
    regs[0x75]=!strcmp(mode,"identity")?0:0x68;
    regs[0x3f]=0x20; /* accelZ=8192, one g at +/-4g */
    gpio[GPIOC]=GPIO_PIN_6|GPIO_PIN_8;
    cb_board_init();assert(!htim1.compare[0]&&!htim1.compare[1]&&!htim1.compare[2]&&!htim1.compare[3]);
    assert(!(gpio[GPIOB]&GPIO_PIN_10));
    if(!strcmp(mode,"identity")){assert(!imu_initialized&&(diag.faults&B_IMU));return 0;}
    assert(imu_initialized&&regs[0x19]==0&&regs[0x1a]==1&&regs[0x1b]==8&&regs[0x1c]==8&&regs[0x38]==1);
    sample();(void)cb_board_read_sensor(&sensor);sample();assert(cb_board_read_sensor(&sensor));
    assert(fabs(sensor.accel[2]-9.80665)<1e-12&&sensor.age>=.002);
    assert(isnan(diag.current_a[0])&&isnan(diag.current_a[1])&&!(diag.flags&16));
    if(!strcmp(mode,"i2c")){bus_fail=1;sample();assert(!cb_board_read_sensor(&sensor)&&(diag.faults&B_SPI));}
    else if(!strcmp(mode,"saturation")){regs[0x3b]=0x7f;regs[0x3c]=0xff;sample();assert(diag.faults&B_IMU);}
    else if(!strcmp(mode,"source_race")){uint32_t s=diag.imu_sequence;edge_during_burst=1;sample();assert(diag.imu_sequence==s&&diag.imu_association_rejections==1&&!(diag.flags&1));}
    else if(!strcmp(mode,"fault")){gpio[GPIOC]&=~GPIO_PIN_6;sample();(void)cb_board_read_sensor(&sensor);assert(!cb_board_actuator_ready()&&(diag.faults&B_DRIVER));}
    else if(!strcmp(mode,"power")){bus_adc=2100;sample();(void)cb_board_read_sensor(&sensor);assert(!cb_board_actuator_ready()&&(diag.faults&B_POWER));}
    else {
        assert(cb_board_actuator_ready());assert(cb_board_write_torques(.01,.01,actual));
        assert(isnan(actual[0])&&isnan(actual[1])&&!htim1.compare[0]);
        sample();sample();assert(cb_board_read_sensor(&sensor));assert(cb_board_write_torques(.01,.01,actual));
        assert(htim1.compare[0]>0&&!htim1.compare[1]&&!htim1.compare[2]&&htim1.compare[3]>0);
        assert(cb_board_write_torques(-.01,-.01,actual));
        assert(!htim1.compare[0]&&htim1.compare[1]>0&&htim1.compare[2]>0&&!htim1.compare[3]);
        assert(gpio[GPIOB]&GPIO_PIN_10); /* reversal does not reset common sleep */
        gpio[GPIOC]&=~GPIO_PIN_8;assert(!cb_board_write_torques(.01,.01,actual));
        assert(!htim1.compare[0]&&!htim1.compare[1]&&!htim1.compare[2]&&!htim1.compare[3]&&!(gpio[GPIOB]&GPIO_PIN_10));
    }
    puts("Lite board boundary passed; explicit host fixture only");return 0;
}
