/**
 * @file    app_main.c
 * @brief   H3-DAQ application: measure DUT voltage and leakage current and
 *          stream them to the host as binary frames (see proto.h).
 *
 * Output goes to BOTH the ST-Link USB serial port (LPUART1) and the RS-485
 * port (USART1), 115200 8N1. Read it with host/h3daq_logger.py; a plain
 * serial terminal will show unreadable bytes.
 *
 * Every 500 ms: one V_DUT and one I_DUT sample frame.
 * Every 1 s:    one status frame (uptime, fault flags, dropped frames).
 * Messages for humans go out as LOG frames (app_log), shown by the logger.
 *
 * At boot the front end is zero-calibrated: HV MUST BE OFF when the board
 * powers up or resets.
 *
 * LED LD2: slow blink (1 Hz) = running
 *          fast blink (5 Hz) = ADC not found / error (retries every 2 s)
 */
#include "app/app_main.h"

#include <stdarg.h>
#include <stdio.h>

#include "main.h"
#include "usart.h"
#include "app/ads124s08.h"
#include "app/ads124s08_port_stm32.h"
#include "app/frontend.h"
#include "app/proto.h"

/* Which front end is connected: FE_BOARD_PROTO_25V (115k / 10k divider)
 * or FE_BOARD_REAL (200 Meg / 10k divider). */
#define H3DAQ_BOARD FE_BOARD_PROTO_25V

#define FW_VERSION        0x0001u   /* major << 8 | minor -> "0.1" */
#define SAMPLE_PERIOD_MS  500u
#define STATUS_PERIOD_MS  1000u
#define RETRY_PERIOD_MS   2000u
#define UART_TIMEOUT_MS   50u

/* ADC inputs from the v3 front end (single-ended against AINCOM). */
#define AIN_VSENSE ADS_AIN(0)
#define AIN_ISENSE ADS_AIN(1)

static ads124s08_t s_adc;
static const ads124s08_io_t *s_adc_io;
static fe_t     s_fe;
static proto_t  s_proto;
static bool     s_ok;
static uint32_t s_faults;           /* PROTO_F_* seen since the last status frame */
static uint32_t s_last_sample_ms;
static uint32_t s_last_status_ms;
static uint32_t s_last_retry_ms;
static uint32_t s_last_blink_ms;

/* ------------------------------------------------------------ host link */

/* Send a frame on USB (LPUART1) and RS-485 (USART1). The ISO1452 is
 * full-duplex, so its driver stays enabled (RS485_DE high). */
static int link_write(void *ctx, const uint8_t *buf, size_t n)
{
    (void)ctx;
    HAL_StatusTypeDef usb = HAL_UART_Transmit(&hlpuart1, (uint8_t *)buf, (uint16_t)n, UART_TIMEOUT_MS);
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, UART_TIMEOUT_MS);
    return (usb == HAL_OK) ? 0 : -1;
}

/* printf-style message to the host, sent as a LOG frame. */
static void app_log(const char *fmt, ...)
{
    char text[PROTO_MAX_PAYLOAD + 1];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    proto_send_log(&s_proto, text);
}

/* printf() is not used any more: raw text would corrupt the binary stream.
 * Kept so a stray printf() does nothing instead of crashing. Use app_log(). */
int __io_putchar(int ch)
{
    return ch;
}

static void send_sample(uint8_t channel, const fe_reading_t *r)
{
    proto_sample_t s = {
        .timestamp_us = ads_port_micros(),
        .channel      = channel,
        .flags        = (uint8_t)((r->range << PROTO_SF_RANGE_SHIFT) & PROTO_SF_RANGE_MASK),
        .raw          = (int32_t)(r->adc_v * 1.0e6f),   /* ADC input, microvolts */
        .value        = r->value,
    };
    if (r->overrange) {
        s.flags |= PROTO_SF_OVERRANGE;
        s_faults |= PROTO_F_ADC_OVERRANGE;
    }
    proto_send_sample(&s_proto, &s);
}

static void send_status(uint32_t now)
{
    proto_status_t st = {
        .uptime_s   = now / 1000u,
        .faults     = s_faults,
        .dropped    = s_proto.dropped,
        .fw_version = FW_VERSION,
    };
    proto_send_status(&s_proto, &st);
    s_faults = 0; /* report each fault in at least one status frame, then clear */
}

static uint32_t fault_for(int rc)
{
    switch (rc) {
    case ADS_ERR_TIMEOUT:   return PROTO_F_ADC_TIMEOUT;
    case ADS_ERR_CRC:       return PROTO_F_ADC_CRC;
    case ADS_ERR_VERIFY:
    case ADS_ERR_NOT_READY:
    case ADS_ERR_ID:        return PROTO_F_ADC_CONFIG_LOST;
    default:                return PROTO_F_ADC_TIMEOUT;
    }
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

/* ------------------------------------------------------------ start-up */

/* Bring up the ADC, then zero-calibrate the front end (HV must be off). */
static void try_start(void)
{
    const ads_cfg_t cfg = ADS_CFG_DEFAULT;
    int rc = ads_init(&s_adc, s_adc_io, &cfg);
    if (rc != ADS_OK) {
        app_log("ADS124S08 init failed: %s (%d)", ads_strerror(rc), rc);
        s_faults |= fault_for(rc);
        s_ok = false;
        return;
    }
    app_log("ADS124S08 ready (ID reg 0x%02X)", s_adc.dev_id);

    app_log("Zero calibration - HV must be OFF");
    rc = fe_zero_voltage(&s_fe);
    if (rc == FE_OK) {
        rc = fe_zero_current(&s_fe);
    }
    if (rc != FE_OK) {
        app_log("zero cal failed: %s (%d)", ads_strerror(rc), rc);
        s_faults |= fault_for(rc) | PROTO_F_CAL_INVALID;
        s_ok = false;
        return;
    }
    app_log("offsets uV: V[40kV]=%ld V[500V]=%ld I[1.1mA]=%ld I[130uA]=%ld I[12uA]=%ld",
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
    proto_init(&s_proto, link_write, NULL);
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET); /* full duplex: driver on */

    app_log("H3-DAQ firmware %u.%u boot", FW_VERSION >> 8, FW_VERSION & 0xFFu);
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

    /* Status frame every second, even when the ADC is down. */
    if ((now - s_last_status_ms) >= STATUS_PERIOD_MS) {
        s_last_status_ms = now;
        send_status(now);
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
        send_sample(PROTO_CH_VDUT, &v);
        rc = fe_read_current(&s_fe, true, &i);
    }
    if (rc == FE_OK) {
        send_sample(PROTO_CH_IDUT, &i);
    }
    if (rc != FE_OK) {
        app_log("measure failed: %s (%d)", ads_strerror(rc), rc);
        s_faults |= fault_for(rc);
        s_ok = false;               /* re-init ADC + re-zero on next retry */
        s_last_retry_ms = now;
        return;
    }

    if ((v.adc_status | i.adc_status) & ADS_STATUS_FL_POR) {
        app_log("ADC reset itself - re-initialising");
        s_faults |= PROTO_F_ADC_CONFIG_LOST;
        s_ok = false;
        s_last_retry_ms = now;
    }
}
