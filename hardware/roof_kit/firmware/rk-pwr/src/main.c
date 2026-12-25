/* SPDX-License-Identifier: Apache-2.0 */
/* Start and main loop of RK-PWR on the chip. The order of the first lines matters: the converters hold themselves for 0.7 to 1.3 s
   after a reset, then EN_MAIN has to be high again. */
#include "app.h"
#include "board.h"
#include "key.h"
#include "rk_fw_info.h"
#include "rk_log.h"

RK_FW_INFO(RK_BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, RKP_SCHEMA);

static app_t app;
static uint32_t busy_us, load_at, tick_longest;
static uint8_t load;

static void tick(uint32_t now) { ctl_tick(&app.ctl, now); }

static void heartbeat(rkp_heartbeat_t *h)
{
    h->cpu_load = load;
    h->stack_free = (uint16_t)rk_stack_free();
}

static void measure_load(void)
{
    const uint32_t now = rk_micros(), window = now - load_at;

    if (window < 1000000u)
        return;
    const uint32_t ticks = board_tick_time(&tick_longest);
    const uint32_t percent = (busy_us + ticks) / (window / 100u);
    load = (uint8_t)(percent > 100u ? 100u : percent);
    load_at = now;
    busy_us = 0;
}

static __NO_RETURN void restart(app_next_t how)
{
    const uint32_t start = rk_millis();

    board_tick_stop();
    rk_iwdg_kick();
    while (!rk_uart1_idle() && rk_millis() - start < 50u) {
    }
    if (how == APP_BOOT_LOADER) {
        app.ctl.pwr.k.go = GO_STAY;
        keep_save(KEEP_STORE, &app.ctl.pwr.k);
    }
    if (how == APP_UPDATE)
        rk_crash(RK_CRASH_UPDATE, 0, 0); /* only writes down the reason of the reset */
    NVIC_SystemReset();
}

/* Section 12.5 of DESIGN.md. Every way out of it is a reset, so the program always begins from the same state. */
static void off(void)
{
    unsigned wake;

    board_tick_stop();
    rk_iwdg_kick();
    if (!ctl_off_enter(&app.ctl)) { /* an expander does not answer: stay awake and show the fault */
        app.ctl.pwr.awake_at = app.ctl.now;
        board_tick_start(tick);
        return;
    }
    board_off_enter();
    do {
        wake = board_off_wait();
        rk_iwdg_kick();
    } while ((wake & WAKE_CAN) == 0u && !ctl_off_poll(&app.ctl));
    NVIC_SystemReset();
}

int main(void)
{
    early_t e;

    board_early(&e, false);
    const rk_crash_record_t crash = rk_crash_take();
    rk_iwdg_start(500);
    const bool crystal = rk_clock_init(RK_HSE_HZ);
    const bool good = board_init();
    rk_uart1_init(RKP_BAUD);
    board_can_init();

    app_start_t s = {.flash = rk_flash_g4(), .public_key = update_public_key, .factory = board_factory(), .store = KEEP_STORE, .param_a = RK_FLASH_PARAM_A,
                     .param_b = RK_FLASH_PARAM_B, .log_base = RK_FLASH_LOG, .log_pages = RK_FLASH_LOG_PAGES, .reset_cause = e.cause, .slot = e.slot,
                     .fw_major = RK_VERSION_MAJOR, .fw_minor = RK_VERSION_MINOR, .fw_patch = RK_VERSION_PATCH, .build_id = RK_BUILD_ID, .clock_fallback = !crystal,
                     .self_test_failed = !good, .heartbeat = heartbeat};
    rk_uid(s.uid);
    app_init(&app, &s);
    if (crash.kind != RK_CRASH_NONE && crash.kind != RK_CRASH_UPDATE) {
        rk_node_event(&app.node, RKP_EVENT_CRASH, (uint8_t)crash.kind, RKP_LEVEL_ERROR, (int32_t)crash.pc);
        rk_log(RK_LOG_ERROR, "crash %lu pc %08lx lr %08lx cfsr %08lx", (unsigned long)crash.kind, (unsigned long)crash.pc, (unsigned long)crash.lr, (unsigned long)crash.cfsr);
    }
    if (e.cause == RKP_RESET_CAUSE_WATCHDOG)
        rk_node_event(&app.node, RKP_EVENT_WATCHDOG, 255, RKP_LEVEL_ERROR, 0);
    (void)rk_stack_free(); /* paints the free part of the stack */
    load_at = rk_micros();
    board_tick_start(tick);
    for (;;) {
        const uint32_t start = rk_micros();
        const app_next_t next = app_poll(&app);
        busy_us += rk_micros() - start;
        measure_load();
        if (next == APP_SLEEP)
            off();
        else if (next != APP_RUN)
            restart(next);
        __WFI();
    }
}
