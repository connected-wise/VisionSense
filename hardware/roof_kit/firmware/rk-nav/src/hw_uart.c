/* SPDX-License-Identifier: Apache-2.0 */
/* The two UARTs of the receiver. Built like common/stm32g474/rk_uart1.c: the DMA receives without end into a ring and sends from a ring. */
#include "hw.h"
#include "rk_port.h"
#include "rk_ring.h"

#define RX0 8192u /* the receiver sends about 14 KB per second here and once in 10 s 4 KB more, the main loop can be blocked for 200 ms */
#define RX1 8192u /* a second of raw data in one burst waits here until the link has room */
#define TX_SIZE 2048u

typedef struct {
    USART_TypeDef *usart;
    DMA_Channel_TypeDef *rx, *tx;
    DMAMUX_Channel_TypeDef *rx_mux, *tx_mux;
    uint8_t rx_request, tx_request; /* MEM */
    uint32_t tx_clear;
    uint32_t rx_size;
    uint8_t *rx_buf, *tx_buf;
} port_t;

static uint8_t rx0[RX0], rx1[RX1], tx0[TX_SIZE], tx1[TX_SIZE];
static const port_t ports[2] = {
    {USART3, DMA1_Channel5, DMA1_Channel6, DMAMUX1_Channel4, DMAMUX1_Channel5, 28, 29, DMA_IFCR_CGIF6, RX0, rx0, tx0},
    {USART2, DMA1_Channel7, DMA1_Channel8, DMAMUX1_Channel6, DMAMUX1_Channel7, 26, 27, DMA_IFCR_CGIF8, RX1, rx1, tx1},
};
static struct {
    rk_ring_t tx;
    volatile uint32_t sending;
    uint32_t rx_tail;
} state[2];

/* Interrupts off, or from the DMA interrupt. */
static void start_tx(unsigned i)
{
    const port_t *p = &ports[i];
    const uint8_t *d;
    const uint32_t n = rk_ring_peek(&state[i].tx, &d);

    if (state[i].sending != 0u || n == 0u)
        return;
    state[i].sending = n;
    p->tx->CCR &= ~DMA_CCR_EN;
    p->tx->CMAR = (uint32_t)(uintptr_t)d;
    p->tx->CNDTR = n;
    p->tx->CCR |= DMA_CCR_EN;
}

static void sent(unsigned i)
{
    DMA1->IFCR = ports[i].tx_clear;
    rk_ring_skip(&state[i].tx, state[i].sending);
    state[i].sending = 0;
    start_tx(i);
}
void DMA1_Channel6_IRQHandler(void);
void DMA1_Channel6_IRQHandler(void) { sent(0); }
void DMA1_Channel8_IRQHandler(void);
void DMA1_Channel8_IRQHandler(void) { sent(1); }

void hw_uart_init(uint32_t baud)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN | RCC_APB1ENR1_USART3EN;
    (void)RCC->APB1ENR1;
    for (unsigned i = 0; i < 2u; i++) {
        const port_t *p = &ports[i];
        (void)rk_ring_init(&state[i].tx, p->tx_buf, TX_SIZE);
        p->usart->CR1 = 0;
        p->usart->CR2 = 0;
        p->usart->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
        p->rx_mux->CCR = p->rx_request;
        p->tx_mux->CCR = p->tx_request;
        p->rx->CPAR = (uint32_t)(uintptr_t)&p->usart->RDR;
        p->rx->CMAR = (uint32_t)(uintptr_t)p->rx_buf;
        p->rx->CNDTR = p->rx_size;
        p->rx->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_1 | DMA_CCR_EN;
        p->tx->CPAR = (uint32_t)(uintptr_t)&p->usart->TDR;
        p->tx->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_TEIE;
        hw_uart_baud(i, baud);
    }
    NVIC_SetPriority(DMA1_Channel6_IRQn, 6);
    NVIC_SetPriority(DMA1_Channel8_IRQn, 6);
    NVIC_EnableIRQ(DMA1_Channel6_IRQn);
    NVIC_EnableIRQ(DMA1_Channel8_IRQn);
}

void hw_uart_baud(unsigned port, uint32_t baud)
{
    USART_TypeDef *u = ports[port].usart;
    u->CR1 = 0;
    u->BRR = (RK_SYSCLK_HZ + baud / 2u) / baud;
    u->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;
}

bool hw_uart_send(unsigned port, const uint8_t *data, size_t len)
{
    if (len > TX_SIZE || !rk_ring_write(&state[port].tx, data, (uint32_t)len))
        return false;
    const uint32_t m = rk_irq_save();
    start_tx(port);
    rk_irq_restore(m);
    return true;
}

size_t hw_uart_read(unsigned port, uint8_t *data, size_t cap)
{
    const port_t *p = &ports[port];
    const uint32_t head = (p->rx_size - p->rx->CNDTR) % p->rx_size;
    uint32_t tail = state[port].rx_tail;
    size_t n = 0;

    if ((p->usart->ISR & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE)) != 0u) /* the checksum of the blocks finds the damage */
        p->usart->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF;
    while (n < cap && tail != head) {
        data[n++] = p->rx_buf[tail];
        tail = (tail + 1u) % p->rx_size;
    }
    state[port].rx_tail = tail;
    return n;
}
