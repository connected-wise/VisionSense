/* SPDX-License-Identifier: Apache-2.0 */
/* SPI1 to the IMU, 10.6 MHz. The IMU binding of the Linux kernel uses clock polarity 1 and phase 1. */
#include <string.h>

#include "hw.h"
#include "rk_nav_pins.h"
#include "rk_port.h"

#define DMAMUX_SPI1_RX 10u /* MEM */
#define DMAMUX_SPI1_TX 11u /* MEM */
#define LIMIT_LOOPS 20000u

static uint8_t tx_buf[IMU_BURST], rx_buf[IMU_BURST];
static volatile bool running;

static void select_chip(bool on) { rk_gpio_write(RK_IMU_NCS_PORT, RK_IMU_NCS_PIN, !on); }

static void stop(void)
{
    DMA1_Channel3->CCR = 0;
    DMA1_Channel4->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3 | DMA_IFCR_CGIF4;
    SPI1->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    running = false;
}

void hw_spi_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    (void)RCC->AHB1ENR;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_SSM | SPI_CR1_SSI | 3u << SPI_CR1_BR_Pos; /* 170 MHz / 16 */
    SPI1->CR2 = 7u << SPI_CR2_DS_Pos | SPI_CR2_FRXTH;                                                        /* 8 bits */
    DMAMUX1_Channel2->CCR = DMAMUX_SPI1_RX;
    DMAMUX1_Channel3->CCR = DMAMUX_SPI1_TX;
    DMA1_Channel3->CPAR = (uint32_t)(uintptr_t)&SPI1->DR;
    DMA1_Channel3->CMAR = (uint32_t)(uintptr_t)rx_buf;
    DMA1_Channel4->CPAR = (uint32_t)(uintptr_t)&SPI1->DR;
    DMA1_Channel4->CMAR = (uint32_t)(uintptr_t)tx_buf;
    /* The same priority as the timer: both work on the state of the IMU and must not interrupt each other. */
    NVIC_SetPriority(DMA1_Channel3_IRQn, 0);
    NVIC_EnableIRQ(DMA1_Channel3_IRQn);
    SPI1->CR1 |= SPI_CR1_SPE;
}

bool hw_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    volatile uint8_t *const data = (volatile uint8_t *)&SPI1->DR; /* byte access, else two bytes go out */
    bool ok = true;

    const uint32_t m = rk_irq_save();
    if (running) { /* a burst that is not over or never ended. Its sample is not wanted any more */
        stop();
        NVIC_ClearPendingIRQ(DMA1_Channel3_IRQn);
        rk_delay_us(2); /* the last byte leaves */
        select_chip(false);
        rk_delay_us(1);
    }
    rk_irq_restore(m);
    while ((SPI1->SR & SPI_SR_RXNE) != 0u)
        (void)*data;
    select_chip(true);
    for (size_t i = 0; i < len && ok; i++) {
        uint32_t n = LIMIT_LOOPS;
        *data = tx[i];
        while ((SPI1->SR & SPI_SR_RXNE) == 0u && --n != 0u) {
        }
        ok = n != 0u;
        rx[i] = *data;
    }
    select_chip(false);
    rk_delay_us(1); /* pause between two accesses */
    return ok;
}

/* From the timer interrupt. */
bool hw_spi_burst(uint8_t reg)
{
    if (running)
        return false;
    running = true;
    memset(tx_buf, 0, sizeof tx_buf);
    tx_buf[0] = reg;
    select_chip(true);
    DMA1->IFCR = DMA_IFCR_CGIF3 | DMA_IFCR_CGIF4;
    DMA1_Channel3->CNDTR = IMU_BURST;
    DMA1_Channel4->CNDTR = IMU_BURST;
    SPI1->CR2 |= SPI_CR2_RXDMAEN;
    DMA1_Channel3->CCR = DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_PL_1 | DMA_CCR_PL_0 | DMA_CCR_EN;
    DMA1_Channel4->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_PL_1 | DMA_CCR_EN;
    SPI1->CR2 |= SPI_CR2_TXDMAEN;
    return true;
}

void DMA1_Channel3_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void)
{
    const bool good = (DMA1->ISR & (DMA_ISR_TEIF3 | DMA_ISR_TEIF4)) == 0u;

    select_chip(false);
    stop();
    hw_on_burst(&rx_buf[1], good);
}
