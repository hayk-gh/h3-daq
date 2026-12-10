/**
 * @file    adc_internal.c
 * @brief   Backup ADC on the STM32's ADC1. See adc_internal.h.
 */
#include "app/adc_internal.h"

#include "adc.h"

#define ADCI_TIMEOUT_MS  20u
/* With x256 oversampling and a 4-bit right shift, full scale is 4095 * 16. */
#define ADCI_FULL_SCALE  65520.0f

static int read_raw(uint32_t channel, uint32_t *raw)
{
    ADC_ChannelConfTypeDef c = {0};
    c.Channel      = channel;
    c.Rank         = ADC_REGULAR_RANK_1;
    c.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
    c.SingleDiff   = ADC_SINGLE_ENDED;
    c.OffsetNumber = ADC_OFFSET_NONE;
    c.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK ||
        HAL_ADC_Start(&hadc1) != HAL_OK) {
        return ADCI_ERR_HAL;
    }
    const HAL_StatusTypeDef st = HAL_ADC_PollForConversion(&hadc1, ADCI_TIMEOUT_MS);
    *raw = HAL_ADC_GetValue(&hadc1);
    (void)HAL_ADC_Stop(&hadc1);
    return (st == HAL_OK) ? ADCI_OK : ADCI_ERR_HAL;
}

int adci_init(void)
{
    return (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) == HAL_OK) ? ADCI_OK
                                                                            : ADCI_ERR_HAL;
}

int adci_read(uint8_t channel, float *volts)
{
    uint32_t ref = 0, pin = 0;
    int rc = read_raw(ADC_CHANNEL_VREFINT, &ref);
    if (rc == ADCI_OK) {
        rc = read_raw((channel == 0u) ? ADC_CHANNEL_1 : ADC_CHANNEL_2, &pin);
    }
    if (rc != ADCI_OK || ref == 0u) {
        return ADCI_ERR_HAL;
    }
    /* Actual VDDA from the factory-calibrated internal reference (12-bit). */
    const float vdda = (float)__HAL_ADC_CALC_VREFANALOG_VOLTAGE(ref >> 4, ADC_RESOLUTION_12B)
                       / 1000.0f;
    *volts = (float)pin * vdda / ADCI_FULL_SCALE;
    return ADCI_OK;
}
