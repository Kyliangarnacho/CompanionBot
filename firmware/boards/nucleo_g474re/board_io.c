#include "board_io.h"
#include "board_math.h"
#include "main.h"
#include "board_profile.h"
#if !CB_HW_IMU_MPU6050
#include "lsm6dsox_reg.h"
#endif
#include <math.h>
#include <string.h>

enum { B_IMU=1u,B_ENCODER=2u,B_SPI=4u,B_ADC=8u,B_POWER=16u,B_DRIVER=32u,
       B_ESTOP=64u,B_UNCALIBRATED=128u };
#if !CB_HW_IMU_MPU6050
static stmdev_ctx_t imu;
#endif
static cb_board_diagnostics diag;
static cb_sensor latest;
static uint32_t cycles_last,used_sequence;
static uint64_t cycles_total;
static volatile uint64_t drdy_us;
static volatile uint32_t drdy_sequence;
static uint32_t read_sequence;
static int imu_initialized,encoders_initialized,maintenance_boot;
static uint64_t driver_wake_us[2];
static int driver_awake[2];
#if !CB_HW_DRIVER_DRV8833
static int driver_direction[2];
#endif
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
#if !CB_HW_IMU_MPU6050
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
#else
/* Borrow register semantics from InvenSense RM-MPU-6000A; no DMP, FIFO,
 * identity substitute, or online calibration. The original estimator is used. */
static int mpu_read(uint8_t reg,uint8_t *data,uint16_t len) {
    if(HAL_I2C_Mem_Read(&hi2c1,0x68u<<1,reg,I2C_MEMADD_SIZE_8BIT,data,len,1)!=HAL_OK) {
        diag.spi_errors++; diag.faults|=B_SPI; return 0;
    }
    return 1;
}
static int mpu_write(uint8_t reg,uint8_t value) {
    if(HAL_I2C_Mem_Write(&hi2c1,0x68u<<1,reg,I2C_MEMADD_SIZE_8BIT,&value,1,1)!=HAL_OK) {
        diag.spi_errors++; diag.faults|=B_SPI; return 0;
    }
    return 1;
}
static int mpu_init(void) {
    uint8_t id;
    const uint8_t registers[]={0x6b,0x6c,0x19,0x1a,0x1b,0x1c,0x37,0x38};
    const uint8_t values[]={1,0,0,1,8,8,0,1};
    unsigned i;
    if(!mpu_read(0x75,&id,1)||id!=0x68||!mpu_write(0x6b,0x80)) return 0;
    HAL_Delay(100);
    for(i=0;i<sizeof(registers);i++) {
        if(!mpu_write(registers[i],values[i])||!mpu_read(registers[i],&id,1)||id!=values[i]) return 0;
    }
    /* 1kHz data-ready, ±4g, ±500dps, DLPF1: gyro1.9ms/accel2.0ms nominal
     * group delay. DRDY remains a register-availability timestamp; unmeasured
     * phase/filter uncertainty must not be asserted as exposure qualification. */
    return 1;
}
#endif
void cb_board_disable_actuators(void) {
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,0);
#if CB_HW_DRIVER_DRV8833
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,0);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,0);
#endif
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10|GPIO_PIN_11,GPIO_PIN_RESET);
    diag.duty[0]=diag.duty[1]=0; /* register output, not actual Nm */
    diag.flags&=~(8u|16u|32u|64u);
    driver_awake[0]=driver_awake[1]=0;
}
void cb_board_init(void) {
#if !CB_HW_IMU_MPU6050
    uint8_t id=0,reset=1; unsigned attempts;
    lsm6dsox_pin_int1_route_t route={0};
#endif
    memset(&diag,0,sizeof(diag)); diag.bus_v=NAN;
    maintenance_boot=HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_9)==GPIO_PIN_SET;
    if(maintenance_boot) diag.flags|=1024u;
    if(CB_HW_BENCH_QUALIFIED) diag.flags|=512u;
    diag.current_a[0]=diag.current_a[1]=NAN;
    cb_board_disable_actuators();
    if(HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL)!=HAL_OK ||
       HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL)!=HAL_OK ||
       HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1)!=HAL_OK ||
       HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2)!=HAL_OK ||
       HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED)!=HAL_OK) {
        diag.faults|=B_ENCODER|B_ADC; return;
    }
    diag.flags|=256u; /* running timer, not proof of connected encoder */
#if CB_HW_DRIVER_DRV8833
    if(HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3)!=HAL_OK || HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4)!=HAL_OK) {
        diag.faults|=B_DRIVER; return;
    }
#endif
#if CB_HW_IMU_MPU6050
    if(!mpu_init()) { diag.faults|=B_IMU; return; }
#else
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
#endif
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
    uint32_t seq,mask; uint64_t source; uint8_t status,data[14]; unsigned i;
    (void)cb_board_time_us();
    mask=__get_PRIMASK(); __disable_irq(); seq=drdy_sequence; source=drdy_us; __set_PRIMASK(mask);
    if(!imu_initialized || seq==read_sequence) return;
#if CB_HW_IMU_MPU6050
    if(!mpu_read(0x3a,&status,1)) { diag.flags&=~1u; return; }
    if(!(status&1u)) return;
    read_sequence=seq;
    if(!mpu_read(0x3b,data,14)) { diag.faults|=B_IMU; diag.flags&=~1u; return; }
#else
    if(spi_read(0,LSM6DSOX_STATUS_REG,&status,1)) { diag.flags&=~1u; return; }
    /* Gyro may become ready later than XL; defer rather than invent freshness.
     * No FIFO: BDU holds unread words; source phase uncertainty is <=1 ODR
     * plus unmeasured IRQ/filter latency, which blocks deployment qualification. */
    if((status&3u)!=3u) return;
    read_sequence=seq;
    if(spi_read(0,LSM6DSOX_OUTX_L_G,data,12)) {
        diag.faults|=B_IMU; diag.flags&=~1u; return;
    }
#endif
    /* A new edge during the SPI read makes the edge/register association
     * ambiguous. Reject this burst; the next poll may consume the newer edge.
     * This does not remove MEMS/filter/IRQ latency uncertainty. */
    mask=__get_PRIMASK(); __disable_irq();
    uint32_t completed_sequence=drdy_sequence;
    __set_PRIMASK(mask);
    if(completed_sequence!=seq) { diag.flags&=~1u; diag.imu_association_rejections++; return; }
#if CB_HW_IMU_MPU6050
    if(!cb_decode_mpu6050(data,latest.accel,latest.gyro)) {
#else
    if(!cb_decode_imu(data,latest.accel,latest.gyro)) {
#endif
        diag.faults|=B_IMU; diag.flags&=~1u; return;
    }
    for(i=0;i<3;i++) latest.gyro[i]-=biases[i];
    diag.sample_us=source; diag.available_us=cb_board_time_us(); diag.imu_sequence++;
    /* Sensor X left, Y back, Z up is a right-handed mounting. */
    diag.accel_base[0]=-latest.accel[1]; diag.accel_base[1]=latest.accel[0]; diag.accel_base[2]=latest.accel[2];
    diag.gyro_base[0]=-latest.gyro[1]; diag.gyro_base[1]=latest.gyro[0]; diag.gyro_base[2]=latest.gyro[2];
    diag.flags|=128u; /* raw response is available even before calibration */
    if(CB_HW_CALIBRATION_ACCEPTED) diag.flags|=1u;
}
#if !CB_HW_DRIVER_DRV8833
static double drive_current(unsigned side) {
    double voltage; uint32_t before,after,compare;
    uint32_t channel=side?TIM_CHANNEL_2:TIM_CHANNEL_1;
    if(HAL_GPIO_ReadPin(GPIOB,side?GPIO_PIN_11:GPIO_PIN_10)==GPIO_PIN_RESET) return NAN;
    compare=__HAL_TIM_GET_COMPARE(&htim1,channel);
    before=__HAL_TIM_GET_COUNTER(&htim1);
    /* PH/EN drive/brake retains a conducting low-side FET in both phases.
     * Reserve 2us at each switching edge plus <=7us ADC conversion. Internal
     * fixed-off-time chopping is not synchronized to this timer: this is a
     * diagnostic mirror sample, not an absolute current/torque guarantee. */
    if(before<340u || (before<compare && compare<=before+1700u) ||
       (before>=compare && before<compare+340u) || before+1700u>=8500u) return NAN;
    if(!adc_voltage(side?ADC_CHANNEL_7:ADC_CHANNEL_6,&voltage)) return NAN;
    after=__HAL_TIM_GET_COUNTER(&htim1);
    if(after<before || (before<compare && after+340u>=compare)) return NAN;
    if(voltage>=CB_HW_ADC_REFERENCE_V*.995) { diag.faults|=B_ADC; return NAN; }
    return fmax(0.0,(voltage-CB_HW_SENSE_OFFSET_V)/CB_HW_SENSE_V_PER_A);
}
#endif
static int driver_faulted(void) {
    if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_6)==GPIO_PIN_RESET) return 1;
#if !CB_HW_DRIVER_DRV8833
    if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_7)==GPIO_PIN_RESET) return 1;
#endif
    return 0;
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
        for(i=0;i<2;i++) {
            double sign=i?CB_HW_RIGHT_SIGN:CB_HW_LEFT_SIGN;
            diag.wheel_angle[i]=total_counts[i]*(6.283185307179586/CB_HW_COUNTS_PER_REV)*sign;
            diag.wheel_rate[i]=wheel_speed[i]*sign;
        }
        if(CB_HW_CALIBRATION_ACCEPTED) diag.flags|=2u;
    }
    if(adc_voltage(ADC_CHANNEL_8,&v)) diag.bus_v=v*CB_HW_BUS_DIVIDER_RATIO; /* PC2,100k/20k +100nF */
#if CB_HW_DRIVER_DRV8833
    /* This module exposes fault/current regulation, not a current monitor. */
    diag.current_a[0]=diag.current_a[1]=NAN;
#else
    diag.current_a[0]=drive_current(0); diag.current_a[1]=drive_current(1);
#endif
    if(isfinite(diag.current_a[0]) && isfinite(diag.current_a[1])) diag.flags|=16u;
    else diag.flags&=~16u;
    if((isfinite(diag.current_a[0]) && diag.current_a[0]>1.4) ||
       (isfinite(diag.current_a[1]) && diag.current_a[1]>1.4)) diag.faults|=B_DRIVER;
    if(!isfinite(diag.bus_v)||diag.bus_v<CB_HW_BUS_MIN_V||diag.bus_v>CB_HW_BUS_MAX_V) diag.faults|=B_POWER;
    if(driver_faulted()) diag.faults|=B_DRIVER;
    if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_RESET) diag.faults|=B_ESTOP;
    diag.flags&=~(2048u|4096u);
    if(cb_board_physical_arm_requested()) diag.flags|=2048u;
    if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_SET) diag.flags|=4096u;
    if(!imu_initialized || used_sequence==diag.imu_sequence || !diag.sample_us || now<diag.available_us ||
       now-diag.sample_us>5000u || !(diag.flags&1u)) return 0;
    used_sequence=diag.imu_sequence;
    *sensor=latest; sensor->age=(now-diag.sample_us)*1e-6+CB_HW_IMU_FILTER_DELAY_S; sensor->extrapolate=1;
    sensor->counts[0]=total_counts[0]; sensor->counts[1]=total_counts[1];
    return (diag.flags&3u)==3u && !(diag.faults&(B_IMU|B_SPI|B_ENCODER));
}
int cb_board_actuator_ready(void) {
    return !maintenance_boot && CB_HW_CALIBRATION_ACCEPTED && CB_HW_LQR_QUALIFIED && !diag.faults &&
           (diag.flags&3u)==3u && cb_board_time_us()-diag.sample_us<=5000u &&
           HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_SET;
}
int cb_board_physical_arm_requested(void) { return HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13)==GPIO_PIN_SET; }
unsigned cb_board_local_buttons(void) {
#if CB_HW_LOCAL_OPERATOR
    return (HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)==GPIO_PIN_SET?1u:0u)|
        (HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)==GPIO_PIN_SET?2u:0u);
#else
    return 0;
#endif
}
static void drive_pwm(unsigned side,double duty) {
#if CB_HW_DRIVER_DRV8833
    const uint32_t positive[2]={TIM_CHANNEL_1,TIM_CHANNEL_3};
    const uint32_t negative[2]={TIM_CHANNEL_2,TIM_CHANNEL_4};
    uint64_t now=cb_board_time_us();
    /* Single module shares nSLEEP. Wake only on enable, never on reversal.
     * Opposite bridge inputs always zero first; chip implements deadtime. */
    __HAL_TIM_SET_COMPARE(&htim1,positive[side],0);
    __HAL_TIM_SET_COMPARE(&htim1,negative[side],0);
    if(!driver_awake[0]) {
        HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);
        driver_awake[0]=1; driver_wake_us[0]=now;
    }
    if(now-driver_wake_us[0]<2000u) { diag.duty[side]=0; return; }
    __HAL_TIM_SET_COMPARE(&htim1,duty>=0?positive[side]:negative[side],(uint32_t)(fabs(duty)*8500));
    diag.duty[side]=duty;
#else
    uint32_t channel=side?TIM_CHANNEL_2:TIM_CHANNEL_1;
    uint16_t sleep=side?GPIO_PIN_11:GPIO_PIN_10,phase=side?GPIO_PIN_1:GPIO_PIN_0;
    int direction=duty>=0; uint64_t now=cb_board_time_us();
    if(!driver_awake[side] || driver_direction[side]!=direction) {
        HAL_GPIO_WritePin(GPIOB,sleep,GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1,channel,0);
        HAL_GPIO_WritePin(GPIOB,phase,direction?GPIO_PIN_SET:GPIO_PIN_RESET);
        driver_direction[side]=direction; driver_awake[side]=1; driver_wake_us[side]=now;
        HAL_GPIO_WritePin(GPIOB,sleep,GPIO_PIN_SET); diag.duty[side]=0; return;
    }
    /* Datasheet tWAKE typical1ms, no max guarantee. Reserve a full control
     * period; real wake/current waveform remains a commissioning requirement. */
    if(now-driver_wake_us[side]<2000u) { diag.duty[side]=0; return; }
    __HAL_TIM_SET_COMPARE(&htim1,channel,(uint32_t)(fabs(duty)*8500));
    diag.duty[side]=duty;
#endif
}
int cb_board_write_torques(double left,double right,double actual[2]) {
    double torque[2]={left,right},duty[2]; unsigned i; int limited;
    actual[0]=actual[1]=NAN;
    if(!cb_board_actuator_ready()) { cb_board_disable_actuators(); return 0; }
    diag.flags&=~(32u|64u);
    for(i=0;i<2;i++) {
      if(!cb_voltage_model_bounded(torque[i],wheel_speed[i]*(i?CB_HW_RIGHT_SIGN:CB_HW_LEFT_SIGN),diag.bus_v,
        CB_HW_RESISTANCE_OHM,CB_HW_KT_WHEEL_NM_A,CB_HW_KE_WHEEL_V_S_RAD,CB_HW_NO_LOAD_CURRENT_A,
        CB_HW_CURRENT_LIMIT_A,CB_HW_BUS_MIN_V,CB_HW_BUS_MAX_V,CB_HW_MOTOR_VOLTAGE_CAP_V,&duty[i],&limited)) { cb_board_disable_actuators(); return 0; }
      if(limited) diag.flags|=(i?64u:32u);
    }
    duty[0]*=CB_HW_MOTOR_LEFT_SIGN; duty[1]*=CB_HW_MOTOR_RIGHT_SIGN;
    for(i=0;i<2;i++) drive_pwm(i,duty[i]);
    diag.flags|=8u;
    return 1;
}
int cb_board_maintenance_boot(void) { return maintenance_boot; }
int cb_board_bench_ready(void) {
    uint64_t now=cb_board_time_us();
    return maintenance_boot && CB_HW_BENCH_QUALIFIED &&
        HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_9)==GPIO_PIN_SET &&
        !(diag.faults&~B_UNCALIBRATED) && (diag.flags&(128u|256u))==(128u|256u) &&
        now>=diag.sample_us && now-diag.sample_us<=5000u &&
        HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8)==GPIO_PIN_SET &&
        !driver_faulted() &&
        isfinite(diag.bus_v) && diag.bus_v>=CB_HW_BUS_MIN_V && diag.bus_v<=CB_HW_BUS_MAX_V;
}
int cb_board_write_bench(unsigned side,double duty) {
    if(side>1 || !isfinite(duty) || fabs(duty)>.10 || !cb_board_bench_ready() ||
       !cb_board_physical_arm_requested()) { cb_board_disable_actuators(); return 0; }
    drive_pwm(side,duty); diag.flags|=8u; return 1;
}

uint32_t cb_board_boot_session(void) {
    uint32_t counter,session;
    __HAL_RCC_PWR_CLK_ENABLE(); HAL_PWR_EnableBkUpAccess(); __HAL_RCC_RTCAPB_CLK_ENABLE();
    counter=TAMP->BKP0R+1u; if(!counter) counter=1; TAMP->BKP0R=counter;
    session=HAL_GetUIDw0()^HAL_GetUIDw1()^HAL_GetUIDw2()^counter;
    return session?session:counter;
}
void HAL_GPIO_EXTI_Callback(uint16_t pin) { if(pin==GPIO_PIN_4) cb_board_imu_irq(); }
