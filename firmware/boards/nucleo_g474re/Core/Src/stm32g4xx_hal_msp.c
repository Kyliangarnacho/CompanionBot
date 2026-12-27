#include "main.h"
#include "board_profile.h"
void HAL_MspInit(void) {
    __HAL_RCC_SYSCFG_CLK_ENABLE(); __HAL_RCC_PWR_CLK_ENABLE();
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    HAL_PWREx_DisableUCPDDeadBattery();
}
void HAL_UART_MspInit(UART_HandleTypeDef *uart) {
    GPIO_InitTypeDef gpio={0};
    if(uart->Instance!=USART2) return;
    __HAL_RCC_USART2_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin=GPIO_PIN_2|GPIO_PIN_3; gpio.Mode=GPIO_MODE_AF_PP; gpio.Pull=GPIO_PULLUP;
    gpio.Speed=GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate=GPIO_AF7_USART2; HAL_GPIO_Init(GPIOA,&gpio);
    hdma_usart2_rx.Instance=DMA1_Channel1; hdma_usart2_rx.Init.Request=DMA_REQUEST_USART2_RX;
    hdma_usart2_rx.Init.Direction=DMA_PERIPH_TO_MEMORY; hdma_usart2_rx.Init.PeriphInc=DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc=DMA_MINC_ENABLE; hdma_usart2_rx.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE; hdma_usart2_rx.Init.Mode=DMA_CIRCULAR;
    hdma_usart2_rx.Init.Priority=DMA_PRIORITY_HIGH;
    if(HAL_DMA_Init(&hdma_usart2_rx)!=HAL_OK) Error_Handler();
    __HAL_LINKDMA(uart,hdmarx,hdma_usart2_rx);
    hdma_usart2_tx.Instance=DMA1_Channel2; hdma_usart2_tx.Init.Request=DMA_REQUEST_USART2_TX;
    hdma_usart2_tx.Init.Direction=DMA_MEMORY_TO_PERIPH; hdma_usart2_tx.Init.PeriphInc=DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc=DMA_MINC_ENABLE; hdma_usart2_tx.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE; hdma_usart2_tx.Init.Mode=DMA_NORMAL;
    hdma_usart2_tx.Init.Priority=DMA_PRIORITY_LOW;
    if(HAL_DMA_Init(&hdma_usart2_tx)!=HAL_OK) Error_Handler();
    __HAL_LINKDMA(uart,hdmatx,hdma_usart2_tx);
    HAL_NVIC_SetPriority(USART2_IRQn,2,0); HAL_NVIC_EnableIRQ(USART2_IRQn);
}
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *timer) {
    if(timer->Instance!=TIM6) return;
    __HAL_RCC_TIM6_CLK_ENABLE(); HAL_NVIC_SetPriority(TIM6_DAC_IRQn,1,0); HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}
void HAL_SPI_MspInit(SPI_HandleTypeDef *spi) {
    GPIO_InitTypeDef gpio={0}; if(spi->Instance!=SPI2) return;
    __HAL_RCC_SPI2_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin=GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15; gpio.Mode=GPIO_MODE_AF_PP;
    gpio.Pull=GPIO_NOPULL; gpio.Speed=GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate=GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB,&gpio);
}
void HAL_I2C_MspInit(I2C_HandleTypeDef *i2c) {
#if CB_HW_IMU_MPU6050
    GPIO_InitTypeDef gpio={0}; if(i2c->Instance!=I2C1) return;
    __HAL_RCC_I2C1_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin=GPIO_PIN_8|GPIO_PIN_9; gpio.Mode=GPIO_MODE_AF_OD;
    gpio.Pull=GPIO_NOPULL; gpio.Speed=GPIO_SPEED_FREQ_VERY_HIGH; gpio.Alternate=GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB,&gpio); /* module/external pullups terminate at3.3V */
#else
    (void)i2c;
#endif
}
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *timer) {
    GPIO_InitTypeDef gpio={0}; __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Mode=GPIO_MODE_AF_PP; gpio.Pull=GPIO_NOPULL; gpio.Speed=GPIO_SPEED_FREQ_HIGH;
    if(timer->Instance==TIM2) { __HAL_RCC_TIM2_CLK_ENABLE(); gpio.Pin=GPIO_PIN_0|GPIO_PIN_1; gpio.Alternate=GPIO_AF1_TIM2; }
    else if(timer->Instance==TIM3) { __HAL_RCC_TIM3_CLK_ENABLE(); gpio.Pin=GPIO_PIN_6|GPIO_PIN_7; gpio.Alternate=GPIO_AF2_TIM3; }
    else return;
    HAL_GPIO_Init(GPIOA,&gpio);
}
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer) {
    GPIO_InitTypeDef gpio={0}; if(timer->Instance!=TIM1) return;
    __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin=GPIO_PIN_8|GPIO_PIN_9; gpio.Mode=GPIO_MODE_AF_PP; gpio.Pull=GPIO_PULLDOWN;
#if CB_HW_DRIVER_DRV8833
    gpio.Pin|=GPIO_PIN_10;
#endif
    gpio.Speed=GPIO_SPEED_FREQ_HIGH; gpio.Alternate=GPIO_AF6_TIM1; HAL_GPIO_Init(GPIOA,&gpio);
#if CB_HW_DRIVER_DRV8833
    /* STM32G474 datasheet AF table: PA11 CH4 is AF11, not AF6 (CH1N).
     * Keep the existing Full PA8/PA9 mux unchanged. */
    gpio.Pin=GPIO_PIN_11; gpio.Alternate=GPIO_AF11_TIM1; HAL_GPIO_Init(GPIOA,&gpio);
#endif
}
void HAL_ADC_MspInit(ADC_HandleTypeDef *adc) {
    GPIO_InitTypeDef gpio={0}; if(adc->Instance!=ADC1) return;
    __HAL_RCC_ADC12_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Pin=GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2; gpio.Mode=GPIO_MODE_ANALOG; gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC,&gpio);
}
