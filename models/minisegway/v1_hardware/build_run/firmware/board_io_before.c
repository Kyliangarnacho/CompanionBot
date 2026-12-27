#include "board_io.h"
#include "board_math.h"
#include "main.h"
#include "lsm6dsox_reg.h"
#include CB_HARDWARE_CALIBRATION_HEADER
#include <math.h>
#include <string.h>

enum { B_IMU=1u,B_ENCODER=2u,B_SPI=4u,B_ADC=8u,B_POWER=16u,B_DRIVER=32u,
       B_ESTOP=64u,B_UNCALIBRATED=128u };
static stmdev_ctx_t imu;
static cb_board_diagnostics diag;
static cb_sensor latest;
static uint32_t cycles_last,used_sequence;
static uint64_t cycles_total;
static volatile uint64_t drdy_us;
static volatile uint32_t drdy_sequence;
static uint32_t read_sequence;
static int imu_initialized,encoders_initialized;
static uint16_t previous_counts[2];
static int64_t total_counts[2];
static double wheel_speed[2];
static uint64_t counts_us;
static const double biases[3]={CB_HW_GYRO_BIAS_X,CB_HW_GYRO_BIAS_Y,CB_HW_GYRO_BIAS_Z};

/* DWT wraps in 25.26s. Continuous polling extends it; IWDG resets a stalled
 * process before one wrap. Epoch starts after DWT enable, not reference tick. */
uint64_t cb_board_time_us(void) {
    uint32_t mask=__get_PRIMASK(),now; uint64_t us;
    __disable_irq(); now=DWT->CYCCNT;
    cycles_total+=(uint32_t)(now-cycles_last); cycles_last=now;
    us=cycles_total/(SystemCoreClock/1000000u); __set_PRIMASK(mask); return us;
}
void cb_board_imu_irq(void) { drdy_us=cb_board_time_us(); drdy_sequence++; }
const cb_board_diagnostics *cb_board_diagnostic(void) { return &diag; }
static int32_t spi_read(void *handle,uint8_t reg,uint8_t *data,uint16_t len) {
    uint8_t tx[33]={0},rx[33]; HAL_StatusTypeDef result;
    (void)handle; if(len>32) return -1; tx[0]=reg|0x80u;
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_RESET);
    result=HAL_SPI_TransmitReceive(&hspi2,tx,rx,len+1u,1);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
    if(result!=HAL_OK) { diag.spi_errors++; diag.faults|=B_SPI; return -1; }
    memcpy(data,rx+1,len); return 0;
}
static int32_t spi_write(void *handle,uint8_t reg,const uint8_t *data,uint16_t len) {
    uint8_t tx[33]; HAL_StatusTypeDef result;
    (void)handle; if(len>32) return -1; tx[0]=reg&0x7fu; memcpy(tx+1,data,len);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_RESET);
    result=HAL_SPI_Transmit(&hspi2,tx,len+1u,1);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
    if(result!=HAL_OK) { diag.spi_errors++; diag.faults|=B_SPI; return -1; }
    return 0;
}
void cb_board_disable_actuators(void) {
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,0);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10|GPIO_PIN_11,GPIO_PIN_RESET);
    diag.duty[0]=diag.duty[1]=0; /* register output, not actual Nm */
    diag.flags&=~(8u|16u|32u|64u);
}
void cb_board_init(void) {
    uint8_t id=0,reset=1; unsigned attempts;
    lsm6dsox_pin_int1_route_t route={0};
    memset(&diag,0,sizeof(diag)); diag.bus_v=NAN;
    diag.current_a[0]=diag.current_a[1]=NAN;
    cb_board_disable_actuators();
    if(HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL)!=HAL_OK ||
       HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL)!=HAL_OK ||
       HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1)!=HAL_OK ||
       HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2)!=HAL_OK ||
       HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED)!=HAL_OK) {
        diag.faults|=B_ENCODER|B_ADC; return;
    }
    imu.read_reg=spi_read; imu.write_reg=spi_write;
    if(lsm6dsox_device_id_get(&imu,&id) || id!=LSM6DSOX_ID || lsm6dsox_reset_set(&imu,1)) {
        diag.faults|=B_IMU; return;
    }
    for(attempts=0;attempts<20 && reset;attempts++) {
        HAL_Delay(1); if(lsm6dsox_reset_get(&imu,&reset)) break;
    }
    route.drdy_xl=1; /* XL DRDY timestamp; gyro phase bounded by one ODR. */
    if(reset || lsm6dsox_block_data_update_set(&imu,1) ||
       lsm6dsox_auto_increment_set(&imu,1) ||
       lsm6dsox_xl_full_scale_set(&imu,LSM6DSOX_4g) ||
       lsm6dsox_gy_full_scale_set(&imu,LSM6DSOX_500dps) ||
       lsm6dsox_pin_int1_route_set(&imu,route) ||
       lsm6dsox_gy_data_rate_set(&imu,LSM6DSOX_GY_ODR_833Hz) ||
       lsm6dsox_xl_data_rate_set(&imu,LSM6DSOX_XL_ODR_833Hz)) { diag.faults|=B_IMU; return; }
    imu_initialized=1;
    if(!CB_HW_CALIBRATION_ACCEPTED || !CB_HW_LQR_QUALIFIED) diag.faults|=B_UNCALIBRATED;
}
static int adc_voltage(uint32_t channel,double *v) {
    ADC_ChannelConfTypeDef c={0};
    c.Channel=channel; c.Rank=ADC_REGULAR_RANK_1; c.SamplingTime=ADC_SAMPLETIME_247CYCLES_5;
    c.SingleDiff=ADC_SINGLE_ENDED; c.OffsetNumber=ADC_OFFSET_NONE;
    if(HAL_ADC_ConfigChannel(&hadc1,&c)!=HAL_OK || HAL_ADC_Start(&hadc1)!=HAL_OK ||
       HAL_ADC_PollForConversion(&hadc1,1)!=HAL_OK) { diag.faults|=B_ADC; return 0; }
    *v=HAL_ADC_GetValue(&hadc1)*(CB_HW_ADC_REFERENCE_V/4095.0); (void)HAL_ADC_Stop(&hadc1); return 1;
}
void cb_board_poll(void) {
    uint32_t seq,mask; uint64_t source; uint8_t status,data[12]; unsigned i;
    (void)cb_board_time_us();
    mask=__get_PRIMASK(); __disable_irq(); seq=drdy_sequence; source=drdy_us; __set_PRIMASK(mask);
    if(!imu_initialized || seq==read_sequence) return;
    if(spi_read(0,LSM6DSOX_STATUS_REG,&status,1)) { diag.flags&=~1u; return; }
    /* Gyro may become ready later than XL; defer rather than invent freshness.
     * No FIFO: BDU holds unread words; source phase uncertainty is <=1 ODR
     * plus unmeasured IRQ/filter latency, which blocks deployment qualification. */
    if((status&3u)!=3u) return;
    read_sequence=seq;
    if(spi_read(0,LSM6DSOX_OUTX_L_G,data,12)) {
        diag.faults|=B_IMU; diag.flags&=~1u; return;
    }
    /* A new edge during the SPI read makes the edge/register association
     * ambiguous. Reject this burst; the next poll may consume the newer edge.
     * This does not remove MEMS/filter/IRQ latency uncertainty. */
    mask=__get_PRIMASK(); __disable_irq();
    uint32_t completed_sequence=drdy_sequence;
    __set_PRIMASK(mask);
    if(completed_sequence!=seq) { diag.flags&=~1u; diag.imu_association_rejections++; return; }
    if(!cb_decode_imu(data,latest.accel,latest.gyro)) {
        diag.faults|=B_IMU; diag.flags&=~1u; return;
    }
    for(i=0;i<3;i++) latest.gyro[i]-=biases[i];
    diag.sample_us=source; diag.available_us=cb_board_time_us(); diag.imu_sequence++;
    /* Sensor X left, Y back, Z up is a right-handed mounting. */
    diag.accel_base[0]=-latest.accel[1]; diag.accel_base[1]=latest.accel[0]; diag.accel_base[2]=latest.accel[2];
    diag.gyro_base[0]=-latest.gyro[1]; diag.gyro_base[1]=latest.gyro[0]; diag.gyro_base[2]=latest.gyro[2];
    if(CB_HW_CALIBRATION_ACCEPTED) diag.flags|=1u;
}
static double drive_current(unsigned side) {
    double voltage; uint32_t before,after,compare;
    uint32_t channel=side?TIM_CHANNEL_2:TIM_CHANNEL_1;
    if(HAL_GPIO_ReadPin(GPIOB,side?GPIO_PIN_11:GPIO_PIN_10)==GPIO_PIN_RESET) return NAN;
    compare=__HAL_TIM_GET_COMPARE(&htim1,channel);
    before=__HAL_TIM_GET_COUNTER(&htim1);
    /* Discard switching edges, PWM off, timer wrap, and conversion spanning
     * an edge. Conversion <=7us at42.5MHz; reserve1700ticks(10us). */
    if(before<340u || compare<=before+1700u) return NAN;
    if(!adc_voltage(side?ADC_CHANNEL_7:ADC_CHANNEL_6,&voltage)) return NAN;
    after=__HAL_TIM_GET_COUNTER(&htim1);
    if(after<before || after+340u>=compare) return NAN;
    /* Positive magnitude only while driving; not average, signed current,
     * winding torque, braking current, or a current control feedback. */
    return fmax(0.0,(voltage-.050)/.040);
}
int cb_board_read_sensor(cb_sensor *sensor) {
    uint64_t now=cb_board_time_us(); unsigned i; double v;
    diag.horizon_us=now;
    uint16_t raw[2]={(uint16_t)__HAL_TIM_GET_COUNTER(&htim2),(uint16_t)__HAL_TIM_GET_COUNTER(&htim3)};
    if(!encoders_initialized) {
        previous_counts[0]=raw[0]; previous_counts[1]=raw[1]; counts_us=now; encoders_initialized=1;
    } else {
        double elapsed=(now-counts_us)*1e-6;
        for(i=0;i<2;i++) {
            int32_t delta;
            if(elapsed<=0 || elapsed>.010 || !cb_encoder_delta(raw[i],previous_counts[i],200,&delta)) {
                diag.encoder_errors++; diag.faults|=B_ENCODER; diag.flags&=~2u; return 0;
            }
            total_counts[i]+=delta; wheel_speed[i]=delta*(6.283185307179586/CB_HW_COUNTS_PER_REV)/elapsed;
            previous_counts[i]=raw[i];
        }
        counts_us=now;
        if(CB_HW_CALIBRATION_ACCEPTED) diag.flags|=2u;
    }
    if(adc_voltage(ADC_CHANNEL_8,&v)) diag.bus_v=v*CB_HW_BUS_DIVIDER_RATIO; /* PC2,100k/20k +100nF */
    diag.current_a[0]=drive_current(0); diag.current_a[1]=drive_current(1);
    if(isfinite(diag.current_a[0]) && isfinite(diag.current_a[1])) diag.flags|=16u;
    else diag.flags&=~16u;
    if((isfinite(diag.current_a[0]) && diag.current_a[0]>3.0) ||
       (isfinite(diag.current_a[1]) && diag.current_a[1]>3.0)) diag.faults|=B_DRIVER;
    if(!isfinite(diag.bus_v)||diag.bus_v<11.8||diag.bus_v>15.2) diag.faults|=B_POWER;
    if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_6)==GPIO_PIN_RESET || HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_7)==GPIO_PIN_RESET) diag.faults|=B_DRIVER;
    if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_RESET) diag.faults|=B_ESTOP;
    if(!imu_initialized || used_sequence==diag.imu_sequence || !diag.sample_us || now<diag.available_us ||
       now-diag.sample_us>5000u || !(diag.flags&1u)) return 0;
    used_sequence=diag.imu_sequence;
    *sensor=latest; sensor->age=(now-diag.sample_us)*1e-6; sensor->extrapolate=1;
    sensor->counts[0]=total_counts[0]; sensor->counts[1]=total_counts[1];
    return (diag.flags&3u)==3u && !(diag.faults&(B_IMU|B_SPI|B_ENCODER));
}
int cb_board_actuator_ready(void) {
    return CB_HW_CALIBRATION_ACCEPTED && CB_HW_LQR_QUALIFIED && !diag.faults &&
           (diag.flags&3u)==3u && cb_board_time_us()-diag.sample_us<=5000u &&
           HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_SET;
}
int cb_board_physical_arm_requested(void) { return HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13)==GPIO_PIN_SET; }
int cb_board_write_torques(double left,double right,double actual[2]) {
    double torque[2]={left,right},duty[2]; unsigned i; int limited;
    actual[0]=actual[1]=NAN;
    if(!cb_board_actuator_ready()) { cb_board_disable_actuators(); return 0; }
    diag.flags&=~(32u|64u);
    for(i=0;i<2;i++) {
      if(!cb_voltage_model(torque[i],wheel_speed[i]*(i?CB_HW_RIGHT_SIGN:CB_HW_LEFT_SIGN),diag.bus_v,
        CB_HW_RESISTANCE_OHM,CB_HW_KT_WHEEL_NM_A,CB_HW_KE_WHEEL_V_S_RAD,CB_HW_NO_LOAD_CURRENT_A,
        CB_HW_CURRENT_LIMIT_A,&duty[i],&limited)) { cb_board_disable_actuators(); return 0; }
      if(limited) diag.flags|=(i?64u:32u);
    }
    duty[0]*=CB_HW_MOTOR_LEFT_SIGN; duty[1]*=CB_HW_MOTOR_RIGHT_SIGN;
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,duty[0]>=0?GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,duty[1]>=0?GPIO_PIN_SET:GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(uint32_t)(fabs(duty[0])*8500));
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,(uint32_t)(fabs(duty[1])*8500));
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10|GPIO_PIN_11,GPIO_PIN_SET);
    diag.duty[0]=duty[0]; diag.duty[1]=duty[1]; diag.flags|=8u;
    return 1;
}
uint32_t cb_board_boot_session(void) {
    uint32_t counter,session;
    __HAL_RCC_PWR_CLK_ENABLE(); HAL_PWR_EnableBkUpAccess(); __HAL_RCC_RTCAPB_CLK_ENABLE();
    counter=TAMP->BKP0R+1u; if(!counter) counter=1; TAMP->BKP0R=counter;
    session=HAL_GetUIDw0()^HAL_GetUIDw1()^HAL_GetUIDw2()^counter;
    return session?session:counter;
}
void HAL_GPIO_EXTI_Callback(uint16_t pin) { if(pin==GPIO_PIN_4) cb_board_imu_irq(); }
