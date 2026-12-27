/* Real board_io and official ST register driver, explicit host HAL fixture. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../boards/nucleo_g474re/board_io.c"
TestDwt test_dwt;
TestTamp test_tamp;
uint32_t SystemCoreClock=170000000u;
TIM_HandleTypeDef htim1,htim2,htim3;
SPI_HandleTypeDef hspi2;
ADC_HandleTypeDef hadc1;
static uint8_t registers[256];
static unsigned gpio[3],spi_fail,edge_during_burst;
int HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h,const uint8_t *tx,uint8_t *rx,uint16_t n,unsigned timeout) {
    unsigned i; (void)h;(void)timeout;
    if(spi_fail) return 1;
    rx[0]=0; for(i=1;i<n;i++) rx[i]=registers[(tx[0]&127u)+i-1];
    if(edge_during_burst && (tx[0]&127u)==LSM6DSOX_OUTX_L_G) {
        edge_during_burst=0; test_dwt.CYCCNT+=170; cb_board_imu_irq();
    }
    return HAL_OK;
}
int HAL_SPI_Transmit(SPI_HandleTypeDef *h,const uint8_t *tx,uint16_t n,unsigned timeout) {
    unsigned i; (void)h;(void)timeout; if(spi_fail) return 1;
    for(i=1;i<n;i++) registers[tx[0]+i-1]=tx[i];
    registers[LSM6DSOX_CTRL3_C]&=~1u; /* explicit self-clearing reset fixture */
    return HAL_OK;
}
void HAL_GPIO_WritePin(int p,unsigned mask,int value) { if(value) gpio[p]|=mask; else gpio[p]&=~mask; }
int HAL_GPIO_ReadPin(int p,unsigned mask) { return !!(gpio[p]&mask); }
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h,unsigned c) {(void)h;(void)c;return HAL_OK;}
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *h,unsigned c) {(void)h;(void)c;return HAL_OK;}
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h,unsigned c) {(void)h;(void)c;return HAL_OK;}
int HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h,ADC_ChannelConfTypeDef *c) {h->channel=c->Channel;return HAL_OK;}
int HAL_ADC_Start(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
int HAL_ADC_Stop(ADC_HandleTypeDef *h) {(void)h;return HAL_OK;}
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *h,unsigned timeout) {(void)h;(void)timeout;htim1.counter+=1000;return HAL_OK;}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h) {return h->channel==8?2800:112;}
void HAL_Delay(unsigned ms) {test_dwt.CYCCNT+=ms*170000;}
static void sample(void) {
    test_dwt.CYCCNT+=204000; cb_board_imu_irq();
    registers[LSM6DSOX_STATUS_REG]=3;
    cb_board_poll();
}
int main(int argc,char **argv) {
    const char *mode=argc>1?argv[1]:"normal"; cb_sensor sensor; double actual[2];
    registers[LSM6DSOX_WHO_AM_I]=LSM6DSOX_ID;
    gpio[GPIOC]=GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8;
    if(!strncmp(mode,"bench",5)) gpio[GPIOC]|=GPIO_PIN_9;
    if(!strcmp(mode,"identity")) registers[LSM6DSOX_WHO_AM_I]=0;
    cb_board_init(); assert(htim1.compare[0]==0 && !(gpio[GPIOB]&GPIO_PIN_10));
    if(!strcmp(mode,"identity")) {assert(diag.faults&B_IMU);assert(!cb_board_actuator_ready());return 0;}
    assert(imu_initialized && (registers[LSM6DSOX_CTRL1_XL]>>4)==7);
    assert((registers[LSM6DSOX_CTRL2_G]>>4)==7);
    sample(); (void)cb_board_read_sensor(&sensor);
    if(!CB_HW_CALIBRATION_ACCEPTED || !CB_HW_LQR_QUALIFIED) {
        sample();(void)cb_board_read_sensor(&sensor);
        htim2.counter=16;sample();(void)cb_board_read_sensor(&sensor);
        assert(diag.wheel_angle[0]>0 && (diag.flags&128u) && (diag.flags&256u));
        gpio[GPIOC]|=GPIO_PIN_13;
        assert(!cb_board_write_bench(0,.05));
        assert(!cb_board_actuator_ready() && !cb_board_write_torques(.5,.5,actual));
        assert(!htim1.compare[0] && !(gpio[GPIOB]&GPIO_PIN_10));
        assert(isnan(actual[0])&&isnan(actual[1]));
        puts("Actual release calibration blocks output despite physical arm input");return 0;
    }
    sample(); assert(cb_board_read_sensor(&sensor));
    if(!strncmp(mode,"bench",5)) {
        assert(cb_board_maintenance_boot() && cb_board_bench_ready() && !cb_board_actuator_ready());
        assert(!cb_board_write_bench(0,.05)); /* no physical button */
        gpio[GPIOC]|=GPIO_PIN_13;assert(cb_board_write_bench(0,.05));assert(htim1.compare[0]==0);
        sample();sample();assert(cb_board_write_bench(0,.05));assert(htim1.compare[0]>0 && !htim1.compare[1]);
        if(!strcmp(mode,"bench_release")) {
            gpio[GPIOC]&=~GPIO_PIN_13;assert(!cb_board_write_bench(0,.05));
        } else {assert(!cb_board_write_bench(0,.11));}
        assert(!htim1.compare[0] && !(gpio[GPIOB]&GPIO_PIN_10));
    } else if(!strcmp(mode,"spi")) {spi_fail=1;sample();assert(diag.faults&B_SPI);assert(!cb_board_actuator_ready());}
    else if(!strcmp(mode,"status")) {
        test_dwt.CYCCNT+=204000;cb_board_imu_irq();registers[LSM6DSOX_STATUS_REG]=1;cb_board_poll();
        assert(!(diag.faults&B_IMU));assert(!cb_board_read_sensor(&sensor));
        test_dwt.CYCCNT+=1020000;assert(!cb_board_read_sensor(&sensor));
    } else if(!strcmp(mode,"saturation")) {
        registers[LSM6DSOX_OUTX_L_G]=255;registers[LSM6DSOX_OUTX_L_G+1]=127;
        sample();assert(diag.faults&B_IMU);assert(!cb_board_read_sensor(&sensor));
    } else if(!strcmp(mode,"encoder")) {
        htim2.counter=1000; sample();assert(!cb_board_read_sensor(&sensor));assert(diag.encoder_errors);
    } else if(!strcmp(mode,"source_race")) {
        uint32_t previous=diag.imu_sequence;
        edge_during_burst=1;sample();
        assert(diag.imu_sequence==previous && diag.imu_association_rejections==1);
        assert(!(diag.flags&1u) && !cb_board_read_sensor(&sensor));
        sample();assert(cb_board_read_sensor(&sensor));
    } else if(!strcmp(mode,"estop")) {
        assert(cb_board_write_torques(.1,.1,actual));assert(isnan(actual[0])&&isnan(actual[1]));
        gpio[GPIOC]&=~GPIO_PIN_8;assert(!cb_board_write_torques(.1,.1,actual));
        assert(!htim1.compare[0] && !(gpio[GPIOB]&GPIO_PIN_10));
    } else if(!strcmp(mode,"current")) {
        gpio[GPIOB]|=GPIO_PIN_10|GPIO_PIN_11;htim1.compare[0]=htim1.compare[1]=8000;htim1.counter=500;
        assert(isfinite(drive_current(0))); htim1.counter=7900;assert(isnan(drive_current(0)));
        htim1.counter=500;htim1.compare[0]=600;assert(isnan(drive_current(0)));
    } else if(!strcmp(mode,"dwt_wrap")) {
        uint64_t before;test_dwt.CYCCNT=0xfffffff0u;before=cb_board_time_us();test_dwt.CYCCNT=170;
        assert(cb_board_time_us()>before);
    } else assert(cb_board_actuator_ready());
    printf("board fixture %s passed (not a physical result)\n",mode); return 0;
}
