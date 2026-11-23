/**
 * @file    app_main.c
 * @brief   H3-DAQ application: measure DUT voltage and leakage current.
 *
 * Every 500 ms: auto-ranged DUT voltage and current, printed to the ST-Link
 * USB serial port (LPUART1, 115200 8N1).
 *
 * At boot the front end is zero-calibrated: HV MUST BE OFF when the board
 * powers up or resets.
 *
 * LED LD2: slow blink (1 Hz) = running
 *          fast blink (5 Hz) = ADC not found / error (retries every 2 s)
 */
#include "app/app_main.h"

#include <stdio.h>

#include "main.h"
#include "usart.h"
#include "app/ads124s08.h"
#include "app/ads124s08_port_stm32.h"
#include "app/frontend.h"

/* Which front end is connected: FE_BOARD_PROTO_25V (115k / 10k divider)
 * or FE_BOARD_REAL (200 Meg / 10k divider). */
#define H3DAQ_BOARD FE_BOARD_PROTO_25V

#define SAMPLE_PERIOD_MS 500u
#define RETRY_PERIOD_MS  2000u

/* ADC inputs from the v3 front end (single-ended against AINCOM). */
#define AIN_VSENSE ADS_AIN(0)
#define AIN_ISENSE ADS_AIN(1)

static ads124s08_t s_adc;
static const ads124s08_io_t *s_adc_io;
static fe_t     s_fe;
static bool     s_ok;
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

/* ------------------------------------------------ front-end hardware glue */

static int fe_hw_read_adc(void *ctx, uint8_t channel, float *volts, uint8_t *status)
{
    (void)ctx;
    const uint8_t ain = (channel == FE_CH_VSENSE) ? AIN_VSENSE : AIN_ISENSE;
    int rc = ads_select(&s_adc, ain, ADS_AINCOM, 1u); /* gain 1 = PGA bypassed */
    int32_t code = 0;
    if (rc == ADS_OK) {
        rc = ads_convert(&s_adc, &code, status);
    }
    if (rc == ADS_OK) {
        *volts = ads_code_to_volts(&s_adc, code);
    }
    return rc;
}

static void fe_hw_set_pin(void *ctx, fe_pin_t pin, bool level)
{
    (void)ctx;
    const GPIO_PinState st = level ? GPIO_PIN_SET : GPIO_PIN_RESET;
    switch (pin) {
    case FE_PIN_GS1: HAL_GPIO_WritePin(GS1_GPIO_Port, GS1_Pin, st); break;
    case FE_PIN_GS2: HAL_GPIO_WritePin(GS2_GPIO_Port, GS2_Pin, st); break;
    case FE_PIN_GS3: HAL_GPIO_WritePin(GS3_GPIO_Port, GS3_Pin, st); break;
    default: break;
    }
}

static void fe_hw_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static const fe_io_t s_fe_io = {
    .read_adc = fe_hw_read_adc,
    .set_pin  = fe_hw_set_pin,
    .delay_ms = fe_hw_delay_ms,
    .ctx      = NULL,
};

/* ------------------------------------------------------------ helpers */

static const char *vrange_name(uint8_t r) { return (r == FE_V_40KV) ? "40kV" : "500V"; }
static const char *irange_name(uint8_t r)
{
    return (r == FE_I_1MA) ? "1.1mA" : (r == FE_I_130UA) ? "130uA" : "12uA";
}

/* Bring up the ADC, then zero-calibrate the front end (HV must be off). */
static void try_start(void)
{
    const ads_cfg_t cfg = ADS_CFG_DEFAULT;
    int rc = ads_init(&s_adc, s_adc_io, &cfg);
    if (rc != ADS_OK) {
        printf("ADS124S08 init failed: %s (%d)\r\n", ads_strerror(rc), rc);
        s_ok = false;
        return;
    }
    printf("ADS124S08 ready (ID reg 0x%02X)\r\n", s_adc.dev_id);

    printf("Zero calibration - HV must be OFF...\r\n");
    rc = fe_zero_voltage(&s_fe);
    if (rc == FE_OK) {
        rc = fe_zero_current(&s_fe);
    }
    if (rc != FE_OK) {
        printf("zero cal failed: %s (%d)\r\n", ads_strerror(rc), rc);
        s_ok = false;
        return;
    }
    /* Offsets in microvolts at the ADC input, for the log. */
    printf("offsets uV: V[40kV]=%ld V[500V]=%ld I[1.1mA]=%ld I[130uA]=%ld I[12uA]=%ld\r\n",
           (long)(s_fe.cal.v_offset[FE_V_40KV] * 1e6f),
           (long)(s_fe.cal.v_offset[FE_V_500V] * 1e6f),
           (long)(s_fe.cal.i_offset[FE_I_1MA] * 1e6f),
           (long)(s_fe.cal.i_offset[FE_I_130UA] * 1e6f),
           (long)(s_fe.cal.i_offset[FE_I_12UA] * 1e6f));
    s_ok = true;
}

/* ------------------------------------------------------------ app entry */

void app_init(void)
{
    printf("\r\nH3-DAQ firmware boot\r\n");
    const fe_board_t board = H3DAQ_BOARD;
    fe_init(&s_fe, &s_fe_io, &board);     /* least sensitive ranges first */
    s_adc_io = ads_port_init();
    try_start();
    s_last_retry_ms = HAL_GetTick();
}

void app_loop(void)
{
    const uint32_t now = HAL_GetTick();

    /* Heartbeat LED: slow = OK, fast = problem */
    const uint32_t blink = s_ok ? 500u : 100u;
    if ((now - s_last_blink_ms) >= blink) {
        s_last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    if (!s_ok) {
        if ((now - s_last_retry_ms) >= RETRY_PERIOD_MS) {
            s_last_retry_ms = now;
            try_start();
        }
        return;
    }

    if ((now - s_last_sample_ms) < SAMPLE_PERIOD_MS) {
        return;
    }
    s_last_sample_ms = now;

    fe_reading_t v, i;
    int rc = fe_read_voltage(&s_fe, true, &v);
    if (rc == FE_OK) {
        rc = fe_read_current(&s_fe, true, &i);
    }
    if (rc != FE_OK) {
        printf("measure failed: %s (%d)\r\n", ads_strerror(rc), rc);
        s_ok = false;               /* re-init ADC + re-zero on next retry */
        s_last_retry_ms = now;
        return;
    }

    /* No %f in newlib-nano printf: print mV and nA as integers. */
    printf("t=%lu ms  V=%ld mV [%s]%s  I=%ld nA [%s]%s\r\n",
           (unsigned long)now,
           (long)(v.value * 1e3f), vrange_name(v.range), v.overrange ? " OVER" : "",
           (long)(i.value * 1e9f), irange_name(i.range), i.overrange ? " OVER" : "");

    if ((v.adc_status | i.adc_status) & ADS_STATUS_FL_POR) {
        printf("warning: ADC reset itself - re-initialising\r\n");
        s_ok = false;
        s_last_retry_ms = now;
    }
}
