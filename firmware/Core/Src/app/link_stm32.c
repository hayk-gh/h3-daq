/**
 * @file    link_stm32.c
 * @brief   Host link on the STM32: USB serial (LPUART1) + RS-485 (USART1).
 */
#include "app/link_stm32.h"

#include "main.h"
#include "usart.h"

#define UART_TX_TIMEOUT_MS 50u
#define RX_RING_SIZE       256u   /* power of two */

typedef struct {
    UART_HandleTypeDef *huart;
    volatile uint16_t   head;     /* written by the interrupt */
    volatile uint16_t   tail;     /* written by the main loop */
    uint8_t             ring[RX_RING_SIZE];
    uint8_t             rx_byte;  /* HAL receives into this, one byte at a time */
} rx_port_t;

static rx_port_t s_port[LINK_NUM_PORTS];
static volatile uint32_t s_overflows;

static void arm(rx_port_t *p)
{
    (void)HAL_UART_Receive_IT(p->huart, &p->rx_byte, 1u);
}

void link_init(void)
{
    s_port[LINK_PORT_USB].huart   = &hlpuart1;
    s_port[LINK_PORT_RS485].huart = &huart1;
    for (uint8_t i = 0; i < LINK_NUM_PORTS; i++) {
        s_port[i].head = 0u;
        s_port[i].tail = 0u;
        arm(&s_port[i]);
    }
    /* ISO1452 is full duplex: keep its driver enabled. */
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
}

int link_write(void *ctx, const uint8_t *buf, size_t n)
{
    (void)ctx;
    HAL_StatusTypeDef usb = HAL_UART_Transmit(&hlpuart1, (uint8_t *)buf, (uint16_t)n, UART_TX_TIMEOUT_MS);
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, UART_TX_TIMEOUT_MS);
    return (usb == HAL_OK) ? 0 : -1;
}

void link_service(void)
{
    for (uint8_t i = 0; i < LINK_NUM_PORTS; i++) {
        if (s_port[i].huart->RxState == HAL_UART_STATE_READY) {
            arm(&s_port[i]);      /* not receiving: start again */
        }
    }
}

bool link_read(uint8_t port, uint8_t *byte)
{
    if (port >= LINK_NUM_PORTS) {
        return false;
    }
    rx_port_t *p = &s_port[port];
    if (p->tail == p->head) {
        return false;
    }
    *byte = p->ring[p->tail];
    p->tail = (uint16_t)((p->tail + 1u) & (RX_RING_SIZE - 1u));
    return true;
}

uint32_t link_rx_overflows(void)
{
    return s_overflows;
}

static rx_port_t *port_for(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < LINK_NUM_PORTS; i++) {
        if (s_port[i].huart == huart) {
            return &s_port[i];
        }
    }
    return NULL;
}

/* HAL calls these for every UART. Only ONE definition of each may exist in
 * the project: if another module needs UART receive, add it here. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    rx_port_t *p = port_for(huart);
    if (p == NULL) {
        return;
    }
    const uint16_t next = (uint16_t)((p->head + 1u) & (RX_RING_SIZE - 1u));
    if (next == p->tail) {
        s_overflows++;            /* ring full: drop the byte */
    } else {
        p->ring[p->head] = p->rx_byte;
        p->head = next;
    }
    arm(p);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    /* Noise / overrun / framing error: HAL has stopped receiving. Restart it;
     * a damaged frame fails its CRC and the parser resyncs. */
    rx_port_t *p = port_for(huart);
    if (p != NULL) {
        arm(p);
    }
}
