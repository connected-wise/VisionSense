/* SPDX-License-Identifier: Apache-2.0 */
/* The smallest firmware that lives on either board: pins in their safe start state, clock, settings, event log, watchdog and the protocol
   on the module UART. It switches nothing on. The board firmware starts from a copy of this file. */
#include <string.h>

#include "rk_fw_info.h"
#include "rk_node.h"
#include "rk_port.h"
#include "rk_sched.h"
#include "rk_wdt.h"

#if defined(RK_BOARD_PWR)
#include "rk_pwr_pins.h"
#define PIN_TABLE RK_PWR_PIN_TABLE
#define PARAM_TABLE RKP_PWR_PARAM_TABLE
#define PARAM_COUNT RKP_PWR_PARAM_COUNT
#define PIN_UART_TX RK_AT_UART_TX
#define PIN_UART_RX RK_AT_UART_RX
#elif defined(RK_BOARD_NAV)
#include "rk_nav_pins.h"
#define PIN_TABLE RK_NAV_PIN_TABLE
#define PARAM_TABLE RKP_NAV_PARAM_TABLE
#define PARAM_COUNT RKP_NAV_PARAM_COUNT
#define PIN_UART_TX RK_AT_LINK_TX
#define PIN_UART_RX RK_AT_LINK_RX
#else
#error "BOARD must be pwr or nav"
#endif
/* The fault bits 24, 25 and 26 mean the same on both boards. */
_Static_assert(RKP_POWER_FAULTS_CLOCK == RKP_NAV_FAULTS_CLOCK && RKP_POWER_FAULTS_SETTINGS == RKP_NAV_FAULTS_SETTINGS &&
                   RKP_POWER_FAULTS_EVENT_LOG == RKP_NAV_FAULTS_EVENT_LOG, "common fault bits");

RK_FW_INFO(RK_BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, RKP_SCHEMA);

enum { PIN_TABLE(RK_PIN_INDEX) PIN_COUNT };
static const rk_pin_t pins[] = {PIN_TABLE(RK_PIN_ENTRY)};
static const rk_param_def_t param_defs[] = {PARAM_TABLE(RK_PARAM_DEF)};
_Static_assert(sizeof param_defs / sizeof param_defs[0] == PARAM_COUNT, "parameter table");

static uint32_t param_values[PARAM_COUNT];
static rk_store_t store;
static rk_params_t params;
static rk_evlog_t events;
static rk_node_t node;
static rk_sched_t sched;
static rk_wdt_t wdt;
static uint8_t wdt_link;
static uint32_t faults;
static uint32_t reset_at; /* 0: no reset is waiting */

static bool uart_send(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    return rk_uart1_send(data, len);
}

static uint64_t now_ns(void *ctx, uint8_t *flags)
{
    (void)ctx;
    *flags = 0; /* time since the start, not locked to GNSS */
    return rk_uptime_ns();
}

static uint8_t command(void *ctx, unsigned link, const rkp_frame_t *f)
{
    rkp_reset_t m;

    (void)ctx;
    (void)link;
    if (f->type != RKP_ID_RESET)
        return RKP_RESULT_UNKNOWN;
    if (rkp_reset_decode(&m, f->payload, f->len) != RKP_OK || (m.mode != RKP_RESET_MODE_NORMAL && m.mode != RKP_RESET_MODE_FACTORY_PARAMETERS))
        return RKP_RESULT_BAD_VALUE;
    if (m.mode == RKP_RESET_MODE_FACTORY_PARAMETERS) {
        rk_params_defaults(&params);
        if (rk_params_save(&params) != RK_PARAM_OK)
            return RKP_RESULT_FAILED;
    }
    reset_at = rk_millis() + 100u; /* the ACK goes out first */
    if (reset_at == 0u)
        reset_at = 1u;
    return RKP_RESULT_OK;
}

static bool get(void *ctx, unsigned link, uint8_t type)
{
    (void)ctx;
    (void)link;
    (void)type;
    return false;
}

static void heartbeat(void *ctx, rkp_heartbeat_t *h)
{
    (void)ctx;
    h->faults = faults | (events.lost != 0u ? RKP_POWER_FAULTS_EVENT_LOG : 0u);
    h->cpu_load = sched.load;
    h->stack_free = (uint16_t)rk_stack_free();
}

static bool service_allowed(void *ctx, unsigned link)
{
    (void)ctx;
    (void)link;
    return true;
}

static const rk_node_config_t config = {
    .board = RK_BOARD_ID, .hw_rev = RK_HW_REV, .fw_major = RK_VERSION_MAJOR, .fw_minor = RK_VERSION_MINOR, .fw_patch = RK_VERSION_PATCH, .build_id = RK_BUILD_ID,
    .uart_send = uart_send, .now_ns = now_ns, .command = command, .get = get, .heartbeat = heartbeat, .service_allowed = service_allowed};

static void task_link(void *arg)
{
    uint8_t buf[256];
    size_t n;

    (void)arg;
    while ((n = rk_uart1_read(buf, sizeof buf)) != 0u)
        rk_node_uart_rx(&node, buf, n, rk_uart1_rx_time(), rk_millis());
    rk_node_tick(&node, rk_millis());
    if (reset_at != 0u && rk_millis() - reset_at < 0x80000000u)
        NVIC_SystemReset();
    rk_wdt_checkin(&wdt, wdt_link, rk_millis());
}

static void task_watchdog(void *arg)
{
    (void)arg;
    if (rk_wdt_ok(&wdt, rk_millis()))
        rk_iwdg_kick();
    else
        rk_crash_note_task(wdt.failed);
}

static rk_task_t tasks[] = {
    {.name = "link", .run = task_link, .period_ms = 5},
    {.name = "watchdog", .run = task_watchdog, .period_ms = 50, .offset_ms = 3},
};

int main(void)
{
    uint8_t uid[12];

    rk_pins_start(pins, PIN_COUNT);
    const uint8_t cause = rk_reset_cause(); /* reads the crash record, so it comes before rk_crash_take */
    const rk_crash_record_t crash = rk_crash_take();
    rk_iwdg_start(1000);
    const bool crystal = rk_clock_init(RK_HSE_HZ);
    if (!crystal)
        faults |= RKP_POWER_FAULTS_CLOCK;

    rk_store_init(&store, rk_flash_g4(), RK_FLASH_PARAM_A, RK_FLASH_PARAM_B);
    if (rk_params_init(&params, param_defs, param_values, PARAM_COUNT, &store) < 0)
        faults |= RKP_POWER_FAULTS_SETTINGS;
    rk_evlog_init(&events, rk_flash_g4(), RK_FLASH_LOG, RK_FLASH_LOG_PAGES);

    rk_pin_run(&pins[PIN_UART_TX]);
    rk_pin_run(&pins[PIN_UART_RX]);
    rk_uart1_init(RKP_BAUD);
    rk_uid(uid);
    rk_node_init(&node, &config, &params, &events, cause, RKP_SLOT_NO_LOADER, uid, rk_millis());
    rk_log_init(rk_node_log_sink, &node, RK_LOG_INFO);

    rk_node_event(&node, RKP_EVENT_START, 255, RKP_LEVEL_INFO, cause);
    if (crash.kind != RK_CRASH_NONE) {
        rk_node_event(&node, RKP_EVENT_CRASH, (uint8_t)crash.kind, RKP_LEVEL_ERROR, (int32_t)crash.pc);
        rk_log(RK_LOG_ERROR, "crash %lu pc %08lx lr %08lx cfsr %08lx", (unsigned long)crash.kind, (unsigned long)crash.pc, (unsigned long)crash.lr, (unsigned long)crash.cfsr);
    }
    if (cause == RKP_RESET_CAUSE_WATCHDOG)
        rk_node_event(&node, RKP_EVENT_WATCHDOG, 255, RKP_LEVEL_ERROR, (int32_t)crash.wdt_task);
    if (!crystal)
        rk_node_event(&node, RKP_EVENT_CLOCK_FALLBACK, 255, RKP_LEVEL_WARN, 0);

    rk_wdt_init(&wdt);
    wdt_link = rk_wdt_add(&wdt, 200, rk_millis());
    rk_sched_init(&sched, tasks, sizeof tasks / sizeof tasks[0], rk_micros, rk_millis());
    for (;;) {
        if (rk_sched_poll(&sched, rk_millis()) != 0u)
            __WFI();
    }
}
