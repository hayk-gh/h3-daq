/**
 * @file    ads124s08_port_stm32.h
 * @brief   STM32G4 HAL glue for the ADS124S08 driver.
 */
#ifndef APP_ADS124S08_PORT_STM32_H
#define APP_ADS124S08_PORT_STM32_H

#include "app/ads124s08.h"

/* Starts TIM2 and returns the I/O table to pass to ads_init(). */
const ads124s08_io_t *ads_port_init(void);

/* Microseconds since TIM2 started (wraps every ~71.6 min). */
uint32_t ads_port_micros(void);

/* DRDY falling-edge handler (called from HAL_GPIO_EXTI_Callback). */
void ads_port_drdy_isr(void);

#endif /* APP_ADS124S08_PORT_STM32_H */
