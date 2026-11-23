#include "app/app_main.h"

#include <stdio.h>

#include "main.h"
#include "usart.h"

static uint32_t s_last_blink_ms;
static uint32_t s_last_print_ms;

/* printf -> LPUART1 (ST-Link USB serial port) */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&hlpuart1, &c, 1u, 10u);
    return ch;
}

void app_init(void)
{
    printf("\r\nH3-DAQ firmware boot\r\n");
}

void app_loop(void)
{
    const uint32_t now = HAL_GetTick();

    if ((now - s_last_blink_ms) >= 500u) {
        s_last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    if ((now - s_last_print_ms) >= 1000u) {
        s_last_print_ms = now;
        printf("alive, t = %lu ms\r\n", (unsigned long)now);
    }
}
