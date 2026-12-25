/* SPDX-License-Identifier: Apache-2.0 */
/* FDCAN1 on PA11 and PA12, CAN FD with 500 kbit/s and 2 Mbit/s as in protocol.yaml.
   Register names from the CMSIS device header. The bits of a frame in the message memory are those of drivers/net/can/m_can/m_can.c in
   Linux, which drives the same core. The fixed layout of the message memory in the STM32G4 (28 standard filters, 8 extended filters, two
   receive queues of 3, 3 events, 3 transmit buffers, 18 words per frame) is from memory of RM0440 and must be compared with it. */
#include <string.h>

#include "board.h"

#define RAM_EXT_FILTER (SRAMCAN_BASE + 0x070u)
#define RAM_RX0 (SRAMCAN_BASE + 0x0b0u)
#define RAM_TX (SRAMCAN_BASE + 0x278u)
#define RAM_SIZE 0x350u
#define FRAME_BYTES 72u
#define ID_EXTENDED (1uL << 30)
#define ID_REMOTE (1uL << 29)
#define DLC_FDF (1uL << 21)
#define DLC_BRS (1uL << 20)

/* 170 MHz / 5 = 34 MHz. 68 steps per bit, sample at 81 %; 17 steps per fast bit, sample at 76 %. */
#define CLOCK_DIV 5u
#define N_SEG1 54u
#define N_SEG2 13u
#define D_SEG1 12u
#define D_SEG2 4u
_Static_assert(RK_SYSCLK_HZ / CLOCK_DIV / (1u + N_SEG1 + N_SEG2) == 500000u && RK_SYSCLK_HZ / CLOCK_DIV / (1u + D_SEG1 + D_SEG2) == 2000000u, "bit rates");

#define RX_QUEUE 16u
#define TX_QUEUE 32u
#define ALONE_MS 500u

static hw_can_frame_t rx[RX_QUEUE];
static volatile uint8_t rx_in, rx_out;
static struct {
    uint32_t id;
    uint8_t len, data[64];
} tx[TX_QUEUE];
static uint8_t tx_in, tx_out;
static uint32_t sent_at, off_at;
static bool alone, off;

static const uint8_t dlc_len[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
static volatile uint32_t *word(uint32_t addr) { return (volatile uint32_t *)(uintptr_t)addr; }

void board_can_init(void)
{
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | RCC_CCIPR_FDCANSEL_1; /* PCLK1, 170 MHz (memory) */
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    FDCAN1->CCCR &= ~FDCAN_CCCR_CSR;
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    for (uint32_t i = 0; (FDCAN1->CCCR & FDCAN_CCCR_INIT) == 0u && i < 100000u; i++) {
    }
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN1->CCCR |= FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE;
    for (uint32_t i = 0; i < RAM_SIZE; i += 4u)
        *word(SRAMCAN_BASE + i) = 0;
    FDCAN1->NBTP = (N_SEG2 - 1u) << FDCAN_NBTP_NSJW_Pos | (CLOCK_DIV - 1u) << FDCAN_NBTP_NBRP_Pos | (N_SEG1 - 1u) << FDCAN_NBTP_NTSEG1_Pos | (N_SEG2 - 1u) << FDCAN_NBTP_NTSEG2_Pos;
    /* No compensation of the transceiver delay: m_can.c switches it on only above 2.5 Mbit/s. */
    FDCAN1->DBTP = (CLOCK_DIV - 1u) << FDCAN_DBTP_DBRP_Pos | (D_SEG1 - 1u) << FDCAN_DBTP_DTSEG1_Pos | (D_SEG2 - 1u) << FDCAN_DBTP_DTSEG2_Pos | (D_SEG2 - 1u) << FDCAN_DBTP_DSJW_Pos;
    /* One mask filter for the identifiers of the kit, everything else is dropped. */
    *word(RAM_EXT_FILTER) = 1uL << 29 | 0x15000000u;
    *word(RAM_EXT_FILTER + 4u) = 2uL << 30 | 0x1f000000u;
    FDCAN1->RXGFC = 1uL << FDCAN_RXGFC_LSE_Pos | 2uL << FDCAN_RXGFC_ANFE_Pos | 2uL << FDCAN_RXGFC_ANFS_Pos | 1uL << FDCAN_RXGFC_RRFE_Pos | 1uL << FDCAN_RXGFC_RRFS_Pos;
    const uint32_t flags = FDCAN1->IR; /* writing a one clears a flag */
    FDCAN1->IR = flags;
    FDCAN1->IE = FDCAN_IE_RF0NE;
    FDCAN1->ILE = FDCAN_ILE_EINT0;
    rk_pin_run(&board_pins[RK_AT_CAN_RX]);
    rk_pin_run(&board_pins[RK_AT_CAN_TX]);
    NVIC_SetPriority(FDCAN1_IT0_IRQn, 5);
    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
}

void FDCAN1_IT0_IRQHandler(void);
void FDCAN1_IT0_IRQHandler(void)
{
    const uint64_t t = rk_uptime_ns();

    FDCAN1->IR = FDCAN_IR_RF0N;
    while ((FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) != 0u) {
        const uint32_t n = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos, at = RAM_RX0 + n * FRAME_BYTES;
        const uint32_t id = *word(at), info = *word(at + 4u);
        const uint8_t next = (uint8_t)((rx_in + 1u) % RX_QUEUE);
        if ((id & ID_EXTENDED) != 0u && (id & ID_REMOTE) == 0u && next != rx_out) {
            hw_can_frame_t *f = &rx[rx_in];
            f->id = id & 0x1fffffffu;
            f->len = dlc_len[info >> 16 & 15u];
            f->time_ns = t;
            for (uint32_t i = 0; i < f->len; i += 4u) {
                const uint32_t w = *word(at + 8u + i);
                memcpy(&f->data[i], &w, 4);
            }
            rx_in = next;
        }
        FDCAN1->RXF0A = n;
    }
}

bool hw_can_read(hw_can_frame_t *f)
{
    if (rx_out == rx_in)
        return false;
    *f = rx[rx_out];
    rx_out = (uint8_t)((rx_out + 1u) % RX_QUEUE);
    return true;
}

size_t hw_can_free(void) { return TX_QUEUE - 1u - (tx_in + TX_QUEUE - tx_out) % TX_QUEUE; }

bool hw_can_send(uint32_t id, const uint8_t *data, size_t len)
{
    if (alone && tx_in != tx_out)
        return true; /* nobody listens. One frame waits as a test, the rest is not worth a fault */
    if (hw_can_free() == 0u || len > 64u)
        return false;
    tx[tx_in].id = id;
    tx[tx_in].len = (uint8_t)len;
    memcpy(tx[tx_in].data, data, len);
    tx_in = (uint8_t)((tx_in + 1u) % TX_QUEUE);
    return true;
}

static void start_tx(void)
{
    while (tx_out != tx_in && (FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) == 0u) {
        const uint32_t n = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos, at = RAM_TX + n * FRAME_BYTES;
        uint32_t dlc = 0;
        while (dlc_len[dlc] < tx[tx_out].len)
            dlc++;
        *word(at) = tx[tx_out].id | ID_EXTENDED;
        *word(at + 4u) = dlc << 16 | DLC_FDF | DLC_BRS;
        for (uint32_t i = 0; i < dlc_len[dlc]; i += 4u) {
            uint32_t w;
            memcpy(&w, &tx[tx_out].data[i], 4);
            *word(at + 8u + i) = w;
        }
        if (FDCAN1->TXBRP == 0u)
            sent_at = rk_millis();
        FDCAN1->TXBAR = 1uL << n;
        tx_out = (uint8_t)((tx_out + 1u) % TX_QUEUE);
    }
}

bool hw_can_poll(void)
{
    const uint32_t now = rk_millis();
    static uint32_t waiting;

    if ((FDCAN1->PSR & FDCAN_PSR_BO) != 0u) {
        /* The controller has stopped itself. Clearing INIT lets it come back after 128 idle phases of the bus. */
        if (!off)
            off_at = now;
        off = true;
        if (now - off_at >= 1000u) {
            off_at = now;
            FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
        }
        tx_out = tx_in;
        return false;
    }
    off = false;
    /* Without another node nobody confirms a frame and the controller repeats it for ever. */
    const uint32_t pending = FDCAN1->TXBRP;
    if (pending == 0u || pending != waiting) {
        if (pending != 0u || waiting != 0u)
            alone = alone && pending != 0u;
        waiting = pending;
        sent_at = now;
    } else if (now - sent_at > ALONE_MS) {
        alone = true;
        FDCAN1->TXBCR = pending;
        tx_out = tx_in;
        sent_at = now;
    }
    start_tx();
    return true;
}
