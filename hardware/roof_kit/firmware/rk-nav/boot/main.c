/* SPDX-License-Identifier: Apache-2.0 */
/* Boot loader of RK-NAV, the first 32 KB of the flash. It is written once over SWD and never changes itself.
   Normal start: finish a waiting update, start the firmware. It runs from the internal oscillator with every pin in its start state.
   It stays and takes a new image over the link when no image is good, or when the firmware asked for it with RESET mode BOOT_LOADER. */
#include <string.h>

#include "boot.h"
#include "boot_flash.h"
#include "handover.h"
#include "rk_fw_info.h"
#include "rk_nav_pins.h"
#include "rk_node.h"
#include "rk_port.h"
#include "update.h"

#define WATCHDOG_MS 4000u /* the check of a signature takes the longest without a service */
#define STAY_MS 60000u    /* without a command, then the firmware is started after all */

RK_FW_INFO(RK_BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, RKP_SCHEMA);

enum { RK_NAV_PIN_TABLE(RK_PIN_INDEX) PIN_COUNT };
static const rk_pin_t pins[] = {RK_NAV_PIN_TABLE(RK_PIN_ENTRY)};
static const uint8_t public_key[] = {BOOT_KEY};
_Static_assert(sizeof public_key == 32u, "PUBKEY must have 64 hex digits");

static rk_params_t no_params; /* the settings belong to the firmware */
static rk_evlog_t events;
static rk_node_t node;
static bootlog_t bootlog;
static update_t update;
static uint32_t reset_at, last_command;

static void alive(void *ctx)
{
    (void)ctx;
    rk_iwdg_kick();
}

__NO_RETURN static void start_firmware(void)
{
    const uint32_t *v = (const uint32_t *)RK_SLOT_RUN;

    rk_iwdg_kick();
    SCB->VTOR = RK_SLOT_RUN;
    __DSB();
    __ISB();
    __asm volatile("msr msp, %0\n"
                   "bx %1\n" ::"r"(v[0]), "r"(v[1]));
    __builtin_unreachable();
}

/* ------------------------------------------------------------------ recovery over the link */
static bool uart_send(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    return rk_uart1_send(data, len);
}

static uint64_t now_ns(void *ctx, uint8_t *flags)
{
    (void)ctx;
    *flags = 0;
    return rk_uptime_ns();
}

static uint8_t command(void *ctx, unsigned link, const rkp_frame_t *f)
{
    rkp_reset_t m;

    (void)ctx;
    if (f->type == RKP_ID_HOST_STATE)
        return RK_NO_ACK;
    last_command = rk_millis();
    if (f->type != RKP_ID_RESET)
        return update_command(&update, f->type, f->payload, f->len, rk_node_service(&node, link), rk_millis());
    if (rkp_reset_decode(&m, f->payload, f->len) != RKP_OK || m.mode != RKP_RESET_MODE_NORMAL)
        return RKP_RESULT_BAD_VALUE;
    reset_at = rk_millis() + 100u; /* the ACK goes out first */
    return RKP_RESULT_OK;
}

static void send_status(void)
{
    rkp_fw_status_t m;
    update_status(&update, &m);
    RK_NODE_SEND(&node, RK_LINK_UART, FW_STATUS, fw_status, &m);
}

static bool get(void *ctx, unsigned link, uint8_t type)
{
    (void)ctx;
    (void)link;
    if (type != RKP_ID_FW_STATUS)
        return false;
    send_status();
    return true;
}

static void heartbeat(void *ctx, rkp_heartbeat_t *h)
{
    (void)ctx;
    h->stack_free = (uint16_t)rk_stack_free();
}

static bool service_allowed(void *ctx, unsigned link)
{
    (void)ctx;
    (void)link;
    return true; /* its only use here is an image with a lower version */
}

static const rk_node_config_t config = {
    .board = RK_BOARD_ID, .hw_rev = RK_HW_REV, .fw_major = RK_VERSION_MAJOR, .fw_minor = RK_VERSION_MINOR, .fw_patch = RK_VERSION_PATCH, .build_id = RK_BUILD_ID,
    .uart_send = uart_send, .now_ns = now_ns, .command = command, .get = get, .heartbeat = heartbeat, .service_allowed = service_allowed};

__NO_RETURN static void recovery(bool asked)
{
    uint8_t uid[12], buf[256];
    uint32_t next_text = 0;

    const uint8_t cause = rk_reset_cause();
    (void)rk_crash_take(); /* the next start is a normal one again */
    (void)rk_clock_init(RK_HSE_HZ);
    rk_evlog_init(&events, rk_flash_g4(), RK_FLASH_LOG, RK_FLASH_LOG_PAGES);
    bootlog_open(&bootlog, rk_flash_g4(), RK_FLASH_FREE);
    rk_pin_run(&pins[RK_AT_LINK_TX]);
    rk_pin_run(&pins[RK_AT_LINK_RX]);
    rk_uart1_init(RKP_BAUD);
    rk_uid(uid);
    rk_node_init(&node, &config, &no_params, &events, cause, RKP_SLOT_NO_LOADER, uid, rk_millis());
    rk_log_init(rk_node_log_sink, &node, RK_LOG_INFO);
    update_init(&update, &bootlog, RK_SLOT_DOWNLOAD, RK_SLOT_BYTES, RK_SLOT_RUN, RK_BOARD_ID);
    last_command = rk_millis();
    for (;;) {
        size_t n;
        while ((n = rk_uart1_read(buf, sizeof buf)) != 0u)
            rk_node_uart_rx(&node, buf, n, rk_uart1_rx_time(), rk_millis());
        rk_node_tick(&node, rk_millis());
        update_poll(&update, rk_millis());
        if (update.changed) {
            update.changed = false;
            send_status();
        }
        const uint32_t now = rk_millis();
        if ((int32_t)(now - next_text) >= 0) {
            next_text = now + 5000u;
            rk_log(RK_LOG_WARN, asked ? "boot loader, waits for an image" : "boot loader, no good firmware");
        }
        rk_gpio_write(RK_LED_SYNC_PORT, RK_LED_SYNC_PIN, now / 250u % 2u == 0u); /* both LEDs in turn */
        rk_gpio_write(RK_LED_FAULT_PORT, RK_LED_FAULT_PIN, now / 250u % 2u != 0u);
        if ((reset_at != 0u && (int32_t)(now - reset_at) >= 0) || (asked && now - last_command > STAY_MS))
            rk_crash(RK_CRASH_UPDATE, 0, 0); /* reset cause UPDATE */
        rk_iwdg_kick();
        __WFI();
    }
}

extern const uint8_t _stack_top[]; /* linker script. The record is the first thing behind the stack */

int main(void)
{
    static const boot_t b = {.run = RK_SLOT_RUN, .download = RK_SLOT_DOWNLOAD, .slot_bytes = RK_SLOT_BYTES, .log = RK_FLASH_FREE, .board = RK_BOARD_ID,
                             .key = public_key, .alive = alive};
    boot_t boot = b;
    const volatile rk_crash_record_t *record = (const volatile rk_crash_record_t *)(const volatile void *)_stack_top;

    boot.flash = boot_flash();
    rk_pins_start(pins, PIN_COUNT);
    rk_iwdg_start(WATCHDOG_MS);
    /* Only looked at here. The firmware reads the record and the reset flags of the chip after a normal start. */
    const bool asked = record->magic == HANDOVER_CRASH_MAGIC && record->kind == RK_CRASH_UPDATE && record->pc == HANDOVER_STAY;
    if (!asked && boot_decide(&boot) != BOOT_NOTHING)
        start_firmware();
    recovery(asked);
}
