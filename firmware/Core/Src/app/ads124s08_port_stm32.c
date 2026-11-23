/**
 * @file    ads124s08_port_stm32.c
 * @brief   STM32G4 HAL glue for the ADS124S08 driver (NUCLEO-G431RB).
 *
 * Pins (CubeMX user labels): ADC_CS PB12, ADC_START PB1, ADC_RESET PB2,
 * ADC_DRDY PC6 (EXTI falling edge). SPI2 mode 1. TIM2 free-running at 1 MHz.
 */
#include "app/ads124s08_port_stm32.h"

#include "main.h"
#include "spi.h"
#include "tim.h"

#define SPI_TIMEOUT_MS 10u

static volatile bool s_drdy_flag;

void ads_port_drdy_isr(void)
{
    s_drdy_flag = true;
}

static int port_spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n)
{
    (void)ctx;
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)tx, rx,
                                                   (uint16_t)n, SPI_TIMEOUT_MS);
    return (st == HAL_OK) ? 0 : -1;
}

static void port_cs(void *ctx, bool level)
{
    (void)ctx;
    HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void port_start(void *ctx, bool level)
{
    (void)ctx;
    if (level) {
        /* Forget any old DRDY edge so drdy_wait() only sees this conversion. */
        s_drdy_flag = false;
    }
    HAL_GPIO_WritePin(ADC_START_GPIO_Port, ADC_START_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void port_reset(void *ctx, bool level)
{
    (void)ctx;
    HAL_GPIO_WritePin(ADC_RESET_GPIO_Port, ADC_RESET_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool port_drdy_wait(void *ctx, uint32_t timeout_ms)
{
    (void)ctx;
    const uint32_t t0 = HAL_GetTick();
    while (!s_drdy_flag) {
        if ((HAL_GetTick() - t0) >= timeout_ms) {
            return false;
        }
    }
    s_drdy_flag = false;
    return true;
}

static void port_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    const uint32_t t0 = __HAL_TIM_GET_COUNTER(&htim2);
    while ((uint32_t)(__HAL_TIM_GET_COUNTER(&htim2) - t0) < us) {
        /* busy wait; TIM2 ticks at 1 MHz */
    }
}

static const ads124s08_io_t s_io = {
    .spi_xfer  = port_spi_xfer,
    .cs        = port_cs,
    .start     = port_start,
    .reset     = port_reset,
    .drdy_wait = port_drdy_wait,
    .delay_us  = port_delay_us,
    .ctx       = NULL,
};

const ads124s08_io_t *ads_port_init(void)
{
    /* TIM2 is the 1 us timebase for delay_us and sample timestamps. */
    HAL_TIM_Base_Start(&htim2);
    s_drdy_flag = false;
    return &s_io;
}

uint32_t ads_port_micros(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}

/* HAL calls this for every EXTI line. Only ONE definition may exist in the
 * project: if another module needs EXTI later, add its pin check here. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ADC_DRDY_Pin) {
        ads_port_drdy_isr();
    }
}
