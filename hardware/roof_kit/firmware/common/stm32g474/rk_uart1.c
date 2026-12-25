/* SPDX-License-Identifier: Apache-2.0 */
/* USART1 to the module. DMA1 channel 1 receives without end into a ring, DMA1 channel 2 sends from a ring.
   The request numbers of the DMAMUX were found in an excerpt for the STM32L4 family only, to be checked in RM0440. */
#include "rk_port.h"
#include "rk_ring.h"

#define DMAMUX_USART1_RX 24u
#define DMAMUX_USART1_TX 25u
#define RX_SIZE 4096u /* 44 ms at 921600 baud, more than the 25 ms that a page erase can block the main loop */
#define TX_SIZE 4096u

static uint8_t rx_buf[RX_SIZE], tx_buf[TX_SIZE];
static uint32_t rx_tail, errors;
static rk_ring_t tx;
static volatile uint32_t tx_running;
static uint64_t rx_time, char_ns;

/* Interrupts off, or from the DMA interrupt. */
static void start_tx(void)
{
    const uint8_t *p;
    const uint32_t n = rk_ring_peek(&tx, &p);

    if (tx_running != 0u || n == 0u)
        return;
    tx_running = n;
    DMA1_Channel2->CCR &= ~DMA_CCR_EN;
    DMA1_Channel2->CMAR = (uint32_t)(uintptr_t)p;
    DMA1_Channel2->CNDTR = n;
    USART1->ICR = USART_ICR_TCCF;
    DMA1_Channel2->CCR |= DMA_CCR_EN;
}

void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel2_IRQHandler(void)
{
    DMA1->IFCR = DMA_IFCR_CGIF2;
    rk_ring_skip(&tx, tx_running);
    tx_running = 0;
    start_tx();
}

/* The line has been quiet for one character after the last byte. */
void USART1_IRQHandler(void);
void USART1_IRQHandler(void)
{
    USART1->ICR = USART_ICR_IDLECF;
    rx_time = rk_uptime_ns() - char_ns;
}

void rk_uart1_init(uint32_t baud)
{
    char_ns = 10000000000u / baud;
    (void)rk_ring_init(&tx, tx_buf, TX_SIZE);
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
    USART1->BRR = (RK_SYSCLK_HZ + baud / 2u) / baud;

    DMAMUX1_Channel0->CCR = DMAMUX_USART1_RX; /* DMAMUX channel n belongs to DMA1 channel n + 1 */
    DMAMUX1_Channel1->CCR = DMAMUX_USART1_TX;
    DMA1_Channel1->CPAR = (uint32_t)(uintptr_t)&USART1->RDR;
    DMA1_Channel1->CMAR = (uint32_t)(uintptr_t)rx_buf;
    DMA1_Channel1->CNDTR = RX_SIZE;
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_1 | DMA_CCR_EN;
    DMA1_Channel2->CPAR = (uint32_t)(uintptr_t)&USART1->TDR;
    DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_TEIE;
    NVIC_SetPriority(DMA1_Channel2_IRQn, 6);
    NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    NVIC_SetPriority(USART1_IRQn, 4);
    NVIC_EnableIRQ(USART1_IRQn);
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_IDLEIE;
}

bool rk_uart1_send(const uint8_t *data, size_t len)
{
    if (len > TX_SIZE || !rk_ring_write(&tx, data, (uint32_t)len))
        return false;
    const uint32_t m = rk_irq_save();
    start_tx();
    rk_irq_restore(m);
    return true;
}

size_t rk_uart1_read(uint8_t *data, size_t cap)
{
    const uint32_t head = (RX_SIZE - DMA1_Channel1->CNDTR) % RX_SIZE;
    size_t n = 0;

    if ((USART1->ISR & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE)) != 0u) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF;
        errors++;
    }
    while (n < cap && rx_tail != head) {
        data[n++] = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1u) % RX_SIZE;
    }
    return n;
}

uint64_t rk_uart1_rx_time(void)
{
    const uint32_t m = rk_irq_save();
    const uint64_t t = rx_time;
    rk_irq_restore(m);
    return t;
}

uint32_t rk_uart1_errors(void) { return errors; }
bool rk_uart1_idle(void) { return rk_ring_used(&tx) == 0u && (USART1->ISR & USART_ISR_TC) != 0u; }
