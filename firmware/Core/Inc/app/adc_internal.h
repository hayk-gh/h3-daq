/**
 * @file    adc_internal.h
 * @brief   Backup ADC: the STM32G431's own ADC1, used when the ADS124S08 is
 *          missing or broken.
 *
 *   Vsense -> PA0 (ADC1_IN1)      Isense -> PA1 (ADC1_IN2)
 *
 * 12-bit ADC with x256 hardware oversampling (CubeMX setting) -> 16-bit
 * results, about 50 uV per step. The supply (VDDA, about 3.3 V) is measured
 * on every reading through the internal reference VREFINT, so the result
 * stays right if the 3.3 V rail is a little off.
 *
 * Input range 0 ... VDDA. Much less precise than the ADS124S08 (0.3 uV/step),
 * but fine for checking gains, auto-ranging and rough values.
 */
#ifndef APP_ADC_INTERNAL_H
#define APP_ADC_INTERNAL_H

#include <stdint.h>

#define ADCI_OK       0
#define ADCI_ERR_HAL  (-20)

/* Calibrate ADC1. Call once before adci_read(). */
int adci_init(void);

/* Read channel 0 = Vsense (PA0) or 1 = Isense (PA1). volts = pin voltage. */
int adci_read(uint8_t channel, float *volts);

#endif /* APP_ADC_INTERNAL_H */
