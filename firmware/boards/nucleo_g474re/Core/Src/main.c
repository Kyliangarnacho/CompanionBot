/* Board configuration adapted from ST CubeG4 NUCLEO-G474RE HAL templates.
 * Peripheral drivers/startup/system remain unmodified external ST sources. */
#include "main.h"
#include "board_profile.h"
/* USER CODE BEGIN Includes */
#include "app.h"
/* USER CODE END Includes */
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx, hdma_usart2_tx;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim1,htim2,htim3;
SPI_HandleTypeDef hspi2;
I2C_HandleTypeDef hi2c1;
ADC_HandleTypeDef hadc1;
IWDG_HandleTypeDef hiwdg;

static void SystemClock_Config(void) {
    RCC_OscInitTypeDef osc={0}; RCC_ClkInitTypeDef clk={0};
    if(HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST)!=HAL_OK) Error_Handler();
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
    osc.HSIState=RCC_HSI_ON; osc.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT; osc.LSIState=RCC_LSI_ON;
    osc.PLL.PLLState=RCC_PLL_ON; osc.PLL.PLLSource=RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM=RCC_PLLM_DIV4; osc.PLL.PLLN=85;
    osc.PLL.PLLP=RCC_PLLP_DIV2; osc.PLL.PLLQ=RCC_PLLQ_DIV2; osc.PLL.PLLR=RCC_PLLR_DIV2;
    if(HAL_RCC_OscConfig(&osc)!=HAL_OK) Error_Handler();
    clk.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK; clk.AHBCLKDivider=RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider=RCC_HCLK_DIV1; clk.APB2CLKDivider=RCC_HCLK_DIV1;
    if(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_4)!=HAL_OK) Error_Handler();
}
static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef gpio={0}; __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET);
    gpio.Pin=GPIO_PIN_5; gpio.Mode=GPIO_MODE_OUTPUT_PP; gpio.Pull=GPIO_NOPULL;
    gpio.Speed=GPIO_SPEED_FREQ_LOW; HAL_GPIO_Init(GPIOA,&gpio);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
    gpio.Pin=GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12;
#if !CB_HW_DRIVER_DRV8833
    gpio.Pin|=GPIO_PIN_0|GPIO_PIN_1; /* Full PH outputs only. */
#endif
    HAL_GPIO_Init(GPIOB,&gpio);
#if CB_HW_DRIVER_DRV8833
    /* Both Lite variants retain B's button wiring safely. A ignores buttons;
     * never transiently configure these 3.3V-connected inputs as low outputs. */
    gpio.Pin=GPIO_PIN_0|GPIO_PIN_1; gpio.Mode=GPIO_MODE_INPUT; gpio.Pull=GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB,&gpio);
#endif
    gpio.Pin=GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_13;
    gpio.Mode=GPIO_MODE_INPUT; gpio.Pull=GPIO_PULLDOWN; HAL_GPIO_Init(GPIOC,&gpio);
    /* FLT open drain: external 10k to 3.3V; estop chain return and B1 pull down. */
    gpio.Pin=GPIO_PIN_4; gpio.Mode=GPIO_MODE_IT_RISING; gpio.Pull=GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC,&gpio);
    HAL_NVIC_SetPriority(EXTI4_IRQn,1,0); HAL_NVIC_EnableIRQ(EXTI4_IRQn);
}
static void MX_Board_Peripherals_Init(void) {
    TIM_Encoder_InitTypeDef encoder={0}; TIM_OC_InitTypeDef pwm={0};
    htim2.Instance=TIM2; htim3.Instance=TIM3;
    htim2.Init.Prescaler=htim3.Init.Prescaler=0;
    htim2.Init.CounterMode=htim3.Init.CounterMode=TIM_COUNTERMODE_UP;
    htim2.Init.Period=htim3.Init.Period=65535;
    htim2.Init.ClockDivision=htim3.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
    encoder.EncoderMode=TIM_ENCODERMODE_TI12;
    encoder.IC1Polarity=encoder.IC2Polarity=TIM_ICPOLARITY_RISING;
    encoder.IC1Selection=encoder.IC2Selection=TIM_ICSELECTION_DIRECTTI;
    encoder.IC1Prescaler=encoder.IC2Prescaler=TIM_ICPSC_DIV1;
    encoder.IC1Filter=encoder.IC2Filter=6;
    if(HAL_TIM_Encoder_Init(&htim2,&encoder)!=HAL_OK || HAL_TIM_Encoder_Init(&htim3,&encoder)!=HAL_OK) Error_Handler();
    htim1.Instance=TIM1; htim1.Init.Prescaler=0; htim1.Init.CounterMode=TIM_COUNTERMODE_UP;
    htim1.Init.Period=8499; htim1.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
    htim1.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_ENABLE;
    if(HAL_TIM_PWM_Init(&htim1)!=HAL_OK) Error_Handler();
    pwm.OCMode=TIM_OCMODE_PWM1; pwm.Pulse=0; pwm.OCPolarity=TIM_OCPOLARITY_HIGH;
    pwm.OCNPolarity=TIM_OCNPOLARITY_HIGH; pwm.OCFastMode=TIM_OCFAST_DISABLE;
    pwm.OCIdleState=TIM_OCIDLESTATE_RESET; pwm.OCNIdleState=TIM_OCNIDLESTATE_RESET;
    if(HAL_TIM_PWM_ConfigChannel(&htim1,&pwm,TIM_CHANNEL_1)!=HAL_OK ||
       HAL_TIM_PWM_ConfigChannel(&htim1,&pwm,TIM_CHANNEL_2)!=HAL_OK) Error_Handler();
#if CB_HW_DRIVER_DRV8833
    if(HAL_TIM_PWM_ConfigChannel(&htim1,&pwm,TIM_CHANNEL_3)!=HAL_OK ||
       HAL_TIM_PWM_ConfigChannel(&htim1,&pwm,TIM_CHANNEL_4)!=HAL_OK) Error_Handler();
#endif
#if CB_HW_IMU_MPU6050
    RCC_PeriphCLKInitTypeDef i2c_clock={0};
    i2c_clock.PeriphClockSelection=RCC_PERIPHCLK_I2C1;
    i2c_clock.I2c1ClockSelection=RCC_I2C1CLKSOURCE_PCLK1;
    if(HAL_RCCEx_PeriphCLKConfig(&i2c_clock)!=HAL_OK) Error_Handler();
    hi2c1.Instance=I2C1;
    /* PCLK1=170MHz; Fast-mode, conservative <=400kHz, filter on/DNF0.
     * PRESC8/SCLDEL9/SDADEL0/SCLH20/SCLL27: divider period2.594us
     * before analog/synchronizer/edge delays. Measure bus edges on arrival. */
    hi2c1.Init.Timing=0x8090141Bu;
    hi2c1.Init.OwnAddress1=0; hi2c1.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE; hi2c1.Init.OwnAddress2=0;
    hi2c1.Init.OwnAddress2Masks=I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE; hi2c1.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
    if(HAL_I2C_Init(&hi2c1)!=HAL_OK || HAL_I2CEx_ConfigAnalogFilter(&hi2c1,I2C_ANALOGFILTER_ENABLE)!=HAL_OK ||
       HAL_I2CEx_ConfigDigitalFilter(&hi2c1,0)!=HAL_OK) Error_Handler();
#endif
    hspi2.Instance=SPI2; hspi2.Init.Mode=SPI_MODE_MASTER; hspi2.Init.Direction=SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize=SPI_DATASIZE_8BIT; hspi2.Init.CLKPolarity=SPI_POLARITY_HIGH;
    hspi2.Init.CLKPhase=SPI_PHASE_2EDGE; hspi2.Init.NSS=SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_32; /* 5.3125MHz <10MHz */
    hspi2.Init.FirstBit=SPI_FIRSTBIT_MSB; hspi2.Init.TIMode=SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation=SPI_CRCCALCULATION_DISABLE; hspi2.Init.NSSPMode=SPI_NSS_PULSE_DISABLE;
    if(HAL_SPI_Init(&hspi2)!=HAL_OK) Error_Handler();
    hadc1.Instance=ADC1; hadc1.Init.ClockPrescaler=ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution=ADC_RESOLUTION_12B; hadc1.Init.DataAlign=ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation=0; hadc1.Init.ScanConvMode=ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection=ADC_EOC_SINGLE_CONV; hadc1.Init.LowPowerAutoWait=DISABLE;
    hadc1.Init.ContinuousConvMode=DISABLE; hadc1.Init.NbrOfConversion=1;
    hadc1.Init.DiscontinuousConvMode=DISABLE; hadc1.Init.ExternalTrigConv=ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge=ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests=DISABLE; hadc1.Init.Overrun=ADC_OVR_DATA_PRESERVED;
    hadc1.Init.OversamplingMode=DISABLE;
    if(HAL_ADC_Init(&hadc1)!=HAL_OK) Error_Handler();
}
static void MX_DMA_Init(void) {
    __HAL_RCC_DMAMUX1_CLK_ENABLE(); __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn,2,0); HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn,2,0); HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}
static void MX_USART2_UART_Init(void) {
    huart2.Instance=USART2; huart2.Init.BaudRate=921600; huart2.Init.WordLength=UART_WORDLENGTH_8B;
    huart2.Init.StopBits=UART_STOPBITS_1; huart2.Init.Parity=UART_PARITY_NONE;
    huart2.Init.Mode=UART_MODE_TX_RX; huart2.Init.HwFlowCtl=UART_HWCONTROL_NONE;
    huart2.Init.OverSampling=UART_OVERSAMPLING_16; huart2.Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler=UART_PRESCALER_DIV1; huart2.AdvancedInit.AdvFeatureInit=UART_ADVFEATURE_NO_INIT;
    if(HAL_UART_Init(&huart2)!=HAL_OK || HAL_UARTEx_DisableFifoMode(&huart2)!=HAL_OK) Error_Handler();
}
static void MX_TIM6_Init(void) {
    htim6.Instance=TIM6; htim6.Init.Prescaler=169; htim6.Init.CounterMode=TIM_COUNTERMODE_UP;
    htim6.Init.Period=1999; htim6.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;
    if(HAL_TIM_Base_Init(&htim6)!=HAL_OK) Error_Handler();
}
static void MX_IWDG_Init(void) {
    hiwdg.Instance=IWDG; hiwdg.Init.Prescaler=IWDG_PRESCALER_64;
    hiwdg.Init.Window=IWDG_WINDOW_DISABLE; hiwdg.Init.Reload=124;
    if(HAL_IWDG_Init(&hiwdg)!=HAL_OK) Error_Handler();
}
int main(void) {
    HAL_Init(); SystemClock_Config(); MX_GPIO_Init(); MX_DMA_Init();
    MX_USART2_UART_Init(); MX_TIM6_Init(); MX_Board_Peripherals_Init(); MX_IWDG_Init();
    /* USER CODE BEGIN 2 */
    cb_app_init();
    /* USER CODE END 2 */
    /* USER CODE BEGIN WHILE */
    while(1) {
        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
        cb_app_poll();
    }
    /* USER CODE END 3 */
}
void Error_Handler(void) {
    /* Fault handlers cannot rely on HAL, the main loop, or a working timer.
     * Remove local drive enables immediately; external pull-downs and the
     * physical emergency circuit remain the independent output boundary. */
    GPIOB->BRR=GPIO_PIN_10|GPIO_PIN_11;
    TIM1->CCR1=0; TIM1->CCR2=0;
#if CB_HW_DRIVER_DRV8833
    TIM1->CCR3=0; TIM1->CCR4=0;
#endif
    __DSB(); __disable_irq(); for(;;) {}
}
