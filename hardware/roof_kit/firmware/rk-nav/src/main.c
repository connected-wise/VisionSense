/* SPDX-License-Identifier: Apache-2.0 */
/* RK-NAV on the STM32G474: connects the registers with nav.c. Built from common/base/main.c. */
#include <string.h>

#include "handover.h"
#include "hw.h"
#include "nav.h"
#include "rk_fw_info.h"
#include "rk_nav_pins.h"
#include "rk_port.h"
#include "rk_sched.h"
#include "rk_wdt.h"

#define WATCHDOG_MS 1000u
#define TASK_LIMIT_MS 600u /* clearing the event log erases 8 pages in one go, about 200 ms */

RK_FW_INFO(RK_BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, RKP_SCHEMA);

enum { RK_NAV_PIN_TABLE(RK_PIN_INDEX) PIN_COUNT };
static const rk_pin_t pins[] = {RK_NAV_PIN_TABLE(RK_PIN_ENTRY)};
static const rk_param_def_t param_defs[] = {RKP_NAV_PARAM_TABLE(RK_PARAM_DEF)};
_Static_assert(sizeof param_defs / sizeof param_defs[0] == RKP_NAV_PARAM_COUNT, "parameter table");

static uint32_t param_values[RKP_NAV_PARAM_COUNT];
static rk_store_t store;
static rk_params_t params;
static rk_evlog_t events;
static bootlog_t bootlog;
static nav_t nav;
static rk_sched_t sched;
static rk_wdt_t wdt;
static uint8_t wdt_nav, wdt_measure;
static bool adc_works;

/* ------------------------------------------------------------------ interrupts */
void hw_on_pps(uint64_t tick) { nav_isr_pps(&nav, tick); }
void hw_on_imu_edge(uint64_t tick, uint32_t missed) { nav_isr_imu(&nav, tick, missed); }
void hw_on_compare(unsigned channel) { nav_isr_compare(&nav, channel); }
void hw_on_burst(const uint8_t *data, bool good) { imu_burst_done(&nav.imu, data, good); }

/* ------------------------------------------------------------------ hardware for nav.c */
static uint64_t h_tick(void *ctx) { (void)ctx; return hw_timer_tick(); }
static uint32_t h_lock(void *ctx) { (void)ctx; return rk_irq_save(); }
static void h_unlock(void *ctx, uint32_t m) { (void)ctx; rk_irq_restore(m); }
static void h_compare(void *ctx, unsigned channel, pulse_order_t o) { (void)ctx; hw_timer_compare(channel, o); }
static void h_pps_capture(void *ctx, bool on) { (void)ctx; hw_timer_pps_capture(on); }
static void h_supply(void *ctx, bool on) { (void)ctx; rk_gpio_write(RK_3V3A_EN_PORT, RK_3V3A_EN_PIN, on); }
static bool h_power_good(void *ctx) { (void)ctx; return rk_gpio_read(RK_3V3A_PG_PORT, RK_3V3A_PG_PIN); }

/* The pins that drive chips on the 3V3A rail. Without the rail they would feed these chips through their inputs. */
static void h_outputs(void *ctx, bool on)
{
    static const uint8_t driven[] = {RK_AT_IMU_NCS, RK_AT_SPI_SCK_MCU, RK_AT_IMU_MISO, RK_AT_SPI_MOSI_MCU, RK_AT_USART3_TX, RK_AT_USART3_RX, RK_AT_USART2_TX, RK_AT_USART2_RX};
    (void)ctx;
    for (size_t i = 0; i < sizeof driven; i++) {
        if (on)
            rk_pin_run(&pins[driven[i]]);
        else
            rk_pin_start(&pins[driven[i]]);
    }
}

static void h_pps_levels(void *ctx, bool *gnss, bool *own)
{
    (void)ctx;
    *gnss = rk_gpio_read(RK_GNSS_PPS_PORT, RK_GNSS_PPS_PIN);
    *own = rk_gpio_read(RK_PPS_SYN_PORT, RK_PPS_SYN_PIN);
}
static void h_pps_select(void *ctx, bool own) { (void)ctx; rk_gpio_write(RK_PPS_SEL_PORT, RK_PPS_SEL_PIN, own); }
static void h_leds(void *ctx, bool sync, bool fault)
{
    (void)ctx;
    rk_gpio_write(RK_LED_SYNC_PORT, RK_LED_SYNC_PIN, !sync);
    rk_gpio_write(RK_LED_FAULT_PORT, RK_LED_FAULT_PIN, !fault);
}
static bool h_link_send(void *ctx, const uint8_t *d, size_t len) { (void)ctx; return rk_uart1_send(d, len); }
static uint64_t h_link_uptime(void *ctx) { (void)ctx; return rk_uptime_ns(); }
static bool h_gnss_send(void *ctx, unsigned port, const uint8_t *d, size_t len) { (void)ctx; return hw_uart_send(port, d, len); }
static void h_gnss_baud(void *ctx, unsigned port, uint32_t baud) { (void)ctx; hw_uart_baud(port, baud); }
static void h_gnss_reset(void *ctx, bool low) { (void)ctx; rk_gpio_write(RK_GNSS_NRST_PORT, RK_GNSS_NRST_PIN, !low); }
static size_t h_gnss_read(void *ctx, unsigned port, uint8_t *d, size_t cap) { (void)ctx; return hw_uart_read(port, d, cap); }
static void h_load(void *ctx, uint8_t *cpu, uint16_t *stack_free)
{
    (void)ctx;
    *cpu = sched.load;
    *stack_free = (uint16_t)rk_stack_free();
}
static bool h_transfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len) { (void)ctx; return hw_spi_transfer(tx, rx, len); }
static bool h_burst(void *ctx, uint8_t reg) { (void)ctx; return hw_spi_burst(reg); }
static void h_edges(void *ctx, bool on) { (void)ctx; hw_timer_imu_capture(on); }

static void h_restart(void *ctx, uint8_t mode)
{
    (void)ctx;
    if (mode == RKP_RESET_MODE_BOOT_LOADER)
        rk_crash(RK_CRASH_UPDATE, HANDOVER_STAY, 0);
    if (nav.boot != NULL && nav.update.state == RKP_FW_STATE_READY)
        rk_crash(RK_CRASH_UPDATE, 0, 0); /* reset cause UPDATE */
    NVIC_SystemReset();
}

static const nav_hw_t hw = {
    .tick = h_tick, .lock = h_lock, .unlock = h_unlock, .compare = h_compare, .pps_capture = h_pps_capture, .supply = h_supply, .outputs = h_outputs,
    .power_good = h_power_good, .pps_levels = h_pps_levels, .pps_select = h_pps_select, .leds = h_leds, .link_send = h_link_send, .link_uptime_ns = h_link_uptime,
    .gnss_send = h_gnss_send, .gnss_baud = h_gnss_baud, .gnss_reset = h_gnss_reset, .gnss_read = h_gnss_read, .restart = h_restart, .load = h_load,
    .imu = {.transfer = h_transfer, .burst = h_burst, .edges = h_edges}};

/* ------------------------------------------------------------------ tasks */
static void task_nav(void *arg)
{
    uint8_t buf[256];
    size_t n;

    (void)arg;
    while ((n = rk_uart1_read(buf, sizeof buf)) != 0u)
        nav_link_rx(&nav, buf, n, rk_uart1_rx_time(), rk_millis());
    nav_poll(&nav, rk_millis());
    rk_wdt_checkin(&wdt, wdt_nav, rk_millis());
}

/* The last value stays for two failed reads. */
static int16_t board_temperature(void)
{
    static int16_t last = HEALTH_UNKNOWN;
    static uint8_t missing;
    uint8_t t[2];

    if (hw_i2c_read_register(RK_TMP102_ADDR, 0, t, sizeof t)) {
        last = health_tmp102(t);
        missing = 0;
    } else if (++missing >= 3u) {
        last = HEALTH_UNKNOWN;
        missing = 3;
    }
    return last;
}

static void task_measure(void *arg)
{
    static uint32_t round;
    static int16_t board = HEALTH_UNKNOWN;
    hw_analog_t a;

    (void)arg;
    if (round++ % 10u == 0u)
        board = board_temperature();
    if (adc_works && hw_analog_read(&a))
        nav_measured(&nav, health_input_mv(a.input, a.reference, a.cal_reference, RK_VIN_SENSE_RATIO), board,
                     health_chip_temperature(a.chip, a.reference, a.cal_reference, a.cal30, a.cal130));
    else
        nav_measured(&nav, 0, board, HEALTH_UNKNOWN); /* 0 V sets the fault of the input voltage */
    rk_wdt_checkin(&wdt, wdt_measure, rk_millis());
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
    {.name = "nav", .run = task_nav, .period_ms = 1},
    {.name = "measure", .run = task_measure, .period_ms = 100, .offset_ms = 7},
    {.name = "watchdog", .run = task_watchdog, .period_ms = 50, .offset_ms = 3},
};

/* What the boot loader has done, from its log. */
static uint8_t running_slot(void)
{
    if (RK_APP_START != RK_SLOT_RUN)
        return RKP_SLOT_NO_LOADER;
    bootlog_open(&bootlog, rk_flash_g4(), RK_FLASH_FREE);
    if (bootlog.area >= 0 && bootlog.phase == BL_TRIAL)
        return RKP_SLOT_SLOT_TRIAL;
    return bootlog.area >= 0 && bootlog.phase == BL_REVERTED ? RKP_SLOT_SLOT_PREVIOUS : RKP_SLOT_SLOT_RUN;
}

int main(void)
{
    rk_pins_start(pins, PIN_COUNT);
    nav_start_t start = {.major = RK_VERSION_MAJOR, .minor = RK_VERSION_MINOR, .patch = RK_VERSION_PATCH, .build_id = RK_BUILD_ID};
    start.cause = rk_reset_cause(); /* reads the crash record, so it comes before rk_crash_take */
    const rk_crash_record_t crash = rk_crash_take();
    rk_iwdg_start(WATCHDOG_MS);
    const bool crystal = rk_clock_init(RK_HSE_HZ);
    if (!crystal)
        start.faults |= RKP_NAV_FAULTS_CLOCK;

    rk_store_init(&store, rk_flash_g4(), RK_FLASH_PARAM_A, RK_FLASH_PARAM_B);
    if (rk_params_init(&params, param_defs, param_values, RKP_NAV_PARAM_COUNT, &store) < 0)
        start.faults |= RKP_NAV_FAULTS_SETTINGS;
    rk_evlog_init(&events, rk_flash_g4(), RK_FLASH_LOG, RK_FLASH_LOG_PAGES);
    if ((FLASH->OPTR & FLASH_OPTR_DBANK) == 0u) /* nothing can be stored and no update works */
        start.faults |= RKP_NAV_FAULTS_FLASH;
    start.slot = running_slot();
    rk_uid(start.uid);

    static const uint8_t own[] = {RK_AT_LINK_TX, RK_AT_LINK_RX, RK_AT_GNSS_PPS, RK_AT_IMU_INT1, RK_AT_I2C_SCL, RK_AT_I2C_SDA};
    for (size_t i = 0; i < sizeof own; i++)
        rk_pin_run(&pins[own[i]]);
    rk_uart1_init(RKP_BAUD);
    hw_uart_init(GNSS_BAUD);
    hw_spi_init();
    hw_i2c_init();
    adc_works = hw_analog_init();
    hw_timer_init();
    rk_pin_run(&pins[RK_AT_FSYNC_MCU]); /* the timer holds both low already */
    rk_pin_run(&pins[RK_AT_PPS_SYN]);

    nav_init(&nav, &hw, &start, &params, &events, start.slot == RKP_SLOT_NO_LOADER ? NULL : &bootlog, rk_millis());
    rk_log_init(rk_node_log_sink, &nav.node, RK_LOG_INFO);
    rk_node_event(&nav.node, RKP_EVENT_START, 255, RKP_LEVEL_INFO, start.cause);
    if (crash.kind != RK_CRASH_NONE && crash.kind != RK_CRASH_UPDATE) {
        rk_node_event(&nav.node, RKP_EVENT_CRASH, (uint8_t)crash.kind, RKP_LEVEL_ERROR, (int32_t)crash.pc);
        rk_log(RK_LOG_ERROR, "crash %lu pc %08lx lr %08lx cfsr %08lx", (unsigned long)crash.kind, (unsigned long)crash.pc, (unsigned long)crash.lr, (unsigned long)crash.cfsr);
    }
    if (start.cause == RKP_RESET_CAUSE_WATCHDOG)
        rk_node_event(&nav.node, RKP_EVENT_WATCHDOG, 255, RKP_LEVEL_ERROR, (int32_t)crash.wdt_task);
    if (!crystal)
        rk_node_event(&nav.node, RKP_EVENT_CLOCK_FALLBACK, 255, RKP_LEVEL_WARN, 0);

    rk_wdt_init(&wdt);
    wdt_nav = rk_wdt_add(&wdt, TASK_LIMIT_MS, rk_millis());
    wdt_measure = rk_wdt_add(&wdt, TASK_LIMIT_MS + 100u, rk_millis());
    rk_sched_init(&sched, tasks, sizeof tasks / sizeof tasks[0], rk_micros, rk_millis());
    for (;;) {
        if (rk_sched_poll(&sched, rk_millis()) != 0u)
            __WFI();
    }
}
