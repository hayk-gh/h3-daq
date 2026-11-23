/**
 * @file    app_main.c
 * @brief   H3-DAQ application: ADS124S08 bring-up.
 *
 * Reads Vsense (AIN0) and Isense (AIN1), both against AINCOM, and prints the
 * ADC input voltage to the ST-Link USB serial port (LPUART1, 115200 8N1).
 * Conversion to kV / uA comes later in frontend.c.
 *
 * LED LD2: slow blink (1 Hz) = ADC running
 *          fast blink (5 Hz) = ADC not found / error (retries every 2 s)
 */
#include "app/app_main.h"

#include <stdio.h>

#include "main.h"
#include "usart.h"
#include "app/ads124s08.h"
#include "app/ads124s08_port_stm32.h"

#define SAMPLE_PERIOD_MS 500u
#define RETRY_PERIOD_MS  2000u

/* ADC inputs from the v3 front end (single-ended against AINCOM). */
#define AIN_VSENSE ADS_AIN(0)
#define AIN_ISENSE ADS_AIN(1)

static ads124s08_t s_adc;
static const ads124s08_io_t *s_adc_io;
static bool     s_adc_ok;
static uint32_t s_last_sample_ms;
static uint32_t s_last_retry_ms;
static uint32_t s_last_blink_ms;

/* printf -> LPUART1 (ST-Link USB serial port) */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&hlpuart1, &c, 1u, 10u);
    return ch;
}

/* Start on the least sensitive ranges so nothing saturates at power-up:
 * V-sense 40 kV range (GS3 = 1), I-sense 1.1 mA range (GS2 = 1, GS1 = 0).
 * GS1 and GS2 must never both be high. */
static void set_safe_ranges(void)
{
    HAL_GPIO_WritePin(GS1_GPIO_Port, GS1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GS2_GPIO_Port, GS2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GS3_GPIO_Port, GS3_Pin, GPIO_PIN_SET);
}

static void try_init_adc(void)
{
    const ads_cfg_t cfg = ADS_CFG_DEFAULT;
    int rc = ads_init(&s_adc, s_adc_io, &cfg);
    s_adc_ok = (rc == ADS_OK);
    if (s_adc_ok) {
        printf("ADS124S08 ready (ID reg 0x%02X)\r\n", s_adc.dev_id);
    } else {
        printf("ADS124S08 init failed: %s (%d)\r\n", ads_strerror(rc), rc);
    }
}

/* Select an input, convert once, print the ADC input voltage in microvolts.
 * Returns the driver error code. */
static int read_and_print(const char *name, uint8_t ain)
{
    int rc = ads_select(&s_adc, ain, ADS_AINCOM, 1u); /* gain 1 = PGA bypassed */
    int32_t code = 0;
    uint8_t status = 0;
    if (rc == ADS_OK) {
        rc = ads_convert(&s_adc, &code, &status);
    }
    if (rc != ADS_OK) {
        printf("%s: %s (%d)\r\n", name, ads_strerror(rc), rc);
        return rc;
    }
    /* newlib-nano printf has no %f by default, so print microvolts as an integer. */
    const long uv = (long)(ads_code_to_volts(&s_adc, code) * 1.0e6f);
    printf("%s: code=%ld  %ld uV  status=0x%02X\r\n", name, (long)code, uv, status);

    if (status & ADS_STATUS_FL_POR) {
        printf("warning: ADC reset itself - re-initialising\r\n");
        return ADS_ERR_NOT_READY;
    }
    return ADS_OK;
}

void app_init(void)
{
    printf("\r\nH3-DAQ firmware boot\r\n");
    set_safe_ranges();
    s_adc_io = ads_port_init();
    try_init_adc();
    s_last_retry_ms = HAL_GetTick();
}

void app_loop(void)
{
    const uint32_t now = HAL_GetTick();

    /* Heartbeat LED: slow = OK, fast = ADC problem */
    const uint32_t blink = s_adc_ok ? 500u : 100u;
    if ((now - s_last_blink_ms) >= blink) {
        s_last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    if (!s_adc_ok) {
        if ((now - s_last_retry_ms) >= RETRY_PERIOD_MS) {
            s_last_retry_ms = now;
            try_init_adc();
        }
        return;
    }

    if ((now - s_last_sample_ms) >= SAMPLE_PERIOD_MS) {
        s_last_sample_ms = now;
        printf("t=%lu us\r\n", (unsigned long)ads_port_micros());
        int rc = read_and_print("Vsense", AIN_VSENSE);
        if (rc == ADS_OK) {
            rc = read_and_print("Isense", AIN_ISENSE);
        }
        /* Lost contact with the ADC: re-initialise on the next retry. */
        if (rc == ADS_ERR_TIMEOUT || rc == ADS_ERR_IO ||
            rc == ADS_ERR_VERIFY  || rc == ADS_ERR_NOT_READY) {
            s_adc_ok = false;
            s_last_retry_ms = now;
        }
    }
}
