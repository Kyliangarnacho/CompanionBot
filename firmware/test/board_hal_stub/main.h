#ifndef CB_BOARD_HAL_STUB_H
#define CB_BOARD_HAL_STUB_H
#include <stdint.h>
typedef struct { uint32_t CYCCNT; } TestDwt;
extern TestDwt test_dwt;
#define DWT (&test_dwt)
extern uint32_t SystemCoreClock;
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
typedef int HAL_StatusTypeDef;
enum { HAL_OK=0,GPIO_PIN_RESET=0,GPIO_PIN_SET=1,GPIOB=1,GPIOC=2 };
#define GPIO_PIN_0 (1u<<0)
#define GPIO_PIN_1 (1u<<1)
#define GPIO_PIN_4 (1u<<4)
#define GPIO_PIN_6 (1u<<6)
#define GPIO_PIN_7 (1u<<7)
#define GPIO_PIN_8 (1u<<8)
#define GPIO_PIN_9 (1u<<9)
#define GPIO_PIN_10 (1u<<10)
#define GPIO_PIN_11 (1u<<11)
#define GPIO_PIN_12 (1u<<12)
#define GPIO_PIN_13 (1u<<13)
typedef struct { int unused; } SPI_HandleTypeDef;
typedef struct { int unused; } I2C_HandleTypeDef;
typedef struct { uint32_t counter,compare[4]; } TIM_HandleTypeDef;
typedef struct { uint32_t channel; } ADC_HandleTypeDef;
typedef struct { uint32_t Channel,Rank,SamplingTime,SingleDiff,OffsetNumber; } ADC_ChannelConfTypeDef;
extern TIM_HandleTypeDef htim1,htim2,htim3;
extern SPI_HandleTypeDef hspi2;
extern I2C_HandleTypeDef hi2c1;
extern ADC_HandleTypeDef hadc1;
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 1
#define TIM_CHANNEL_3 2
#define TIM_CHANNEL_4 3
#define TIM_CHANNEL_ALL 3
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->compare[c]=(v))
#define __HAL_TIM_GET_COMPARE(t,c) ((t)->compare[c])
#define __HAL_TIM_GET_COUNTER(t) ((t)->counter)
#define ADC_CHANNEL_6 6
#define ADC_CHANNEL_7 7
#define ADC_CHANNEL_8 8
#define ADC_REGULAR_RANK_1 1
#define ADC_SAMPLETIME_247CYCLES_5 247
#define ADC_SINGLE_ENDED 0
#define ADC_OFFSET_NONE 0
int HAL_SPI_TransmitReceive(SPI_HandleTypeDef *,const uint8_t *,uint8_t *,uint16_t,unsigned);
int HAL_SPI_Transmit(SPI_HandleTypeDef *,const uint8_t *,uint16_t,unsigned);
#define I2C_MEMADD_SIZE_8BIT 1
int HAL_I2C_Mem_Read(I2C_HandleTypeDef *,uint16_t,uint16_t,uint16_t,uint8_t *,uint16_t,unsigned);
int HAL_I2C_Mem_Write(I2C_HandleTypeDef *,uint16_t,uint16_t,uint16_t,uint8_t *,uint16_t,unsigned);
void HAL_GPIO_WritePin(int,unsigned,int);
int HAL_GPIO_ReadPin(int,unsigned);
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *,unsigned);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *,unsigned);
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *,unsigned);
int HAL_ADC_ConfigChannel(ADC_HandleTypeDef *,ADC_ChannelConfTypeDef *);
int HAL_ADC_Start(ADC_HandleTypeDef *);
int HAL_ADC_Stop(ADC_HandleTypeDef *);
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *,unsigned);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *);
void HAL_Delay(unsigned);
#define __HAL_RCC_PWR_CLK_ENABLE() ((void)0)
#define HAL_PWR_EnableBkUpAccess() ((void)0)
#define __HAL_RCC_RTCAPB_CLK_ENABLE() ((void)0)
#define HAL_GetUIDw0() 11u
#define HAL_GetUIDw1() 12u
#define HAL_GetUIDw2() 13u
typedef struct { uint32_t BKP0R; } TestTamp;
extern TestTamp test_tamp;
#define TAMP (&test_tamp)
#endif
