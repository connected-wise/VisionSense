/* SPDX-License-Identifier: Apache-2.0 */
/* Boot loader of RK-PWR, 32 KB at the start of the flash. It holds the converters first, then decides which program runs (src/boot/slots.h).
   A normal start checks the CRC of the program at 16 MHz, writes nothing, and jumps. After any longer work the chip is reset once more, so
   the program always begins with a chip in reset state. */
#include "board.h"
#include "boot_flash.h"
#include "key.h"
#include "recover.h"
#include "rk_fw_info.h"
#include "rk_proto.h"

RK_FW_INFO(RK_BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, RKP_SCHEMA);

static recover_t recovery;

static void fast(void)
{
    static bool done;
    if (!done)
        (void)rk_clock_init(RK_HSE_HZ);
    done = true;
}

static __NO_RETURN void jump(uint32_t addr)
{
    const uint32_t *v = (const uint32_t *)(uintptr_t)addr;

    SCB->VTOR = addr;
    __DSB();
    __ISB();
    __ASM volatile("msr msp, %0\n bx %1" ::"r"(v[0]), "r"(v[1]));
    __builtin_unreachable();
}

/* Tells the program where it comes from and why the chip was reset. */
static void leave_note(early_t *e, uint8_t slot, uint8_t go)
{
    e->k.slot = slot;
    e->k.reset_cause = e->cause;
    e->k.go = go;
    e->k.loader = go == 0u ? 1u : 0u;
    keep_save(KEEP_STORE, &e->k);
}

static __NO_RETURN void recover(early_t *e, bool asked)
{
    fast();
    (void)board_init(); /* also puts the fans to full speed */
    rk_uart1_init(RKP_BAUD);
    board_can_init();
    recover_start_t s = {.flash = boot_flash(), .public_key = update_public_key, .log_base = RK_FLASH_LOG, .log_pages = RK_FLASH_LOG_PAGES, .build_id = RK_BUILD_ID,
                         .reset_cause = e->cause, .fw_major = RK_VERSION_MAJOR, .fw_minor = RK_VERSION_MINOR, .fw_patch = RK_VERSION_PATCH, .asked = asked};
    rk_uid(s.uid);
    recover_init(&recovery, &s, &e->k);
    for (;;) {
        const recover_next_t next = recover_poll(&recovery);
        if (next == RECOVER_WAIT) {
            __WFI(); /* the clock wakes it up every millisecond */
            continue;
        }
        if (next == RECOVER_RESTART)
            NVIC_SystemReset();
        /* Nobody sends a program. Save the battery: everything off, wake up with the service bus. */
        hw_en_main(false);
        keep_erase(KEEP_STORE);
        for (uint32_t i = 0; i < 20u; i++) {
            expand_tick(&recovery.expand, RK_OUTEXP_ALL_OFF, RK_SYSEXP_CAN_STB | RK_SYSEXP_OFF_12V, rk_millis());
            rk_delay_us(1000);
        }
        board_off_enter();
        while ((board_off_wait() & (WAKE_CAN | WAKE_PIN)) == 0u)
            rk_iwdg_kick();
        NVIC_SystemReset();
    }
}

int main(void)
{
    early_t e;
    uint8_t slot = RKP_SLOT_SLOT_RUN;

    board_early(&e, true);
    rk_iwdg_start(500);
    if (e.go == GO_START) {
        slot = e.slot;
    } else {
        if (e.go == GO_STAY)
            recover(&e, true);
        slots_t s = {.flash = boot_flash(), .board = RK_BOARD_ID, .public_key = update_public_key, .alive = rk_iwdg_kick, .fast = fast};
        switch (boot_decide(&s)) {
        case BOOT_GO_TRIAL:
            slot = RKP_SLOT_SLOT_TRIAL;
            break;
        case BOOT_GO_PREVIOUS:
            slot = RKP_SLOT_SLOT_PREVIOUS;
            break;
        case BOOT_GO_RECOVERY:
            recover(&e, false);
        case BOOT_GO_RUN:
        case BOOT_GO_BARE:
        default:
            break;
        }
        if (s.worked) {
            leave_note(&e, slot, GO_START);
            NVIC_SystemReset();
        }
    }
    leave_note(&e, slot, 0);
    rk_iwdg_kick();
    jump(SLOT_RUN_ADDR);
}
