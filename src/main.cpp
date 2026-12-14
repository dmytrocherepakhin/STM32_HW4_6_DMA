#include "stm32f4xx_hal.h"
#include <stdio.h>

#define ADC_MAX 4095U
#define LOG_PERIOD_MS 1000U

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

static volatile uint16_t adc_value = 0;

static char log_buf[32]; /* read by DMA */

void Error_Handler(void);

/* ====================== init ====================== */

static void GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* PA1: analog input (potentiometer) */
    g.Pin = GPIO_PIN_1;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);

    /* PA2: USART2 TX */
    g.Pin = GPIO_PIN_2;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);
}

static void DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    hdma_adc1.Instance = DMA2_Stream0;
    hdma_adc1.Init.Channel = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_DISABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
    {
        Error_Handler();
    }
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    hdma_usart2_tx.Instance = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)
    {
        Error_Handler();
    }
    __HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);

    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

static void UART2_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

static void ADC1_Init(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4; /* 16 MHz / 4 = 4 MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = DISABLE;      /* single channel */
    hadc1.Init.ContinuousConvMode = ENABLE; /* never stop */
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = ENABLE; /* needed for circular DMA */
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    ADC_ChannelConfTypeDef c = {0};
    c.Channel = ADC_CHANNEL_1;
    c.Rank = 1;
    c.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(ADC_IRQn, 1, 0); /* overrun errors */
    HAL_NVIC_EnableIRQ(ADC_IRQn);
}

/* ====================== processing ====================== */

static void log_values(void)
{
    if (huart2.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    uint16_t pot = adc_value;
    uint16_t pot_percent = pot * 100U / ADC_MAX;

    int len = snprintf(log_buf, sizeof(log_buf),
                       "POT raw=%4lu %3lu%%\r\n",
                       (unsigned long)pot, (unsigned long)pot_percent);

    if (len <= 0 || len >= (int)sizeof(log_buf))
    {
        Error_Handler();
    }

    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)log_buf, (uint16_t)len) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ====================== main ====================== */

int main(void)
{
    HAL_Init();
    GPIO_Init();
    DMA_Init(); /* before the peripherals that use it */
    UART2_Init();
    ADC1_Init();

    /* start once, DMA does the rest */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_value, 1) != HAL_OK)
    {
        Error_Handler();
    }

    /* Disable unnecessary ADC DMA transfer interrupts */
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);

    uint32_t last_log = HAL_GetTick();

    while (1)
    {
        if (HAL_GetTick() - last_log >= LOG_PERIOD_MS)
        {
            last_log += LOG_PERIOD_MS;
            log_values();
        }
        __WFI(); /* sleep until the next interrupt */
    }
}

/* ====================== interrupts ====================== */

#ifdef __cplusplus
extern "C"
{
#endif
    void SysTick_Handler(void)
    {
        HAL_IncTick();
    }

    void DMA2_Stream0_IRQHandler(void)
    {
        HAL_DMA_IRQHandler(&hdma_adc1);
    }

    void DMA1_Stream6_IRQHandler(void)
    {
        HAL_DMA_IRQHandler(&hdma_usart2_tx);
    }

    void USART2_IRQHandler(void)
    {
        HAL_UART_IRQHandler(&huart2);
    }

    void ADC_IRQHandler(void)
    {
        HAL_ADC_IRQHandler(&hadc1);
    }

    void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
    {
        if (hadc->Instance == ADC1)
        {
            Error_Handler();
        }
    }

    void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
    {
        if (huart->Instance == USART2)
        {
            Error_Handler();
        }
    }
#ifdef __cplusplus
}
#endif

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}
