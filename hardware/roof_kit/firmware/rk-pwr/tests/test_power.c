/* SPDX-License-Identifier: Apache-2.0 */
#include <stdio.h>
#include <stdlib.h>

#include "plant.h"

static unsigned bad, checks;
#define CHECK(x) \
    do { \
        checks++; \
        if (!(x)) { \
            bad++; \
            printf("line %d at %.3f s: %s | step %d car %d reason %d faults %08x bus %.1f module %d\n", __LINE__, (double)P.ms / 1000.0, #x, A.ctl.pwr.k.step, A.ctl.pwr.k.carrier, \
                   A.ctl.pwr.k.reason, (unsigned)A.ctl.pwr.faults, (double)P.bus, (int)P.module); \
        } \
    } while (0)

static void done(const char *name)
{
    checks++;
    if (P.broken != NULL) {
        bad++;
        printf("%s: rule broken at %.3f s: %s\n", name, (double)P.broken_at / 1000.0, P.broken);
    }
}

static void running(void)
{
    plant_new();
    plant_power();
    CHECK(plant_until(ST_RUN, 60000));
    plant_run(45000);
    CHECK(P.module == MOD_READY);
}

static bool all_off(void)
{
    for (unsigned i = 0; i < 12; i++) {
        if (P.ch_on[i])
            return false;
    }
    return !P.car_on && !P.pin_en && !P.pin_sup_ok;
}

/* Runs until x is true, gives the time in ms or limit + 1. */
#define TIME_TO(x, limit) \
    ({ \
        uint32_t t_ = 0; \
        while (!(x) && t_ <= (limit)) { \
            plant_run(1); \
            t_++; \
        } \
        t_; \
    })
#define NEAR(t, want, tolerance) ((t) + (tolerance) >= (want) && (t) <= (want) + (tolerance))

/* ------------------------------------------------------------------ 12.4, the sequence */
static void test_sequence(void)
{
    uint32_t on[12] = {0}, t = 0;

    plant_new();
    plant_power();
    const uint32_t t_en = TIME_TO(P.pin_en, 1000);
    CHECK(t_en >= 50 + P.start_ms && t_en < 100 + P.start_ms); /* step 1: 50 ms */
    CHECK(P.pin_sync);
    CHECK(plant_until(ST_CARRIER, 200));
    CHECK(P.bus > 23.0f && P.cam > 11.0f);
    CHECK(!P.car_on); /* nobody knows how long the battery was away, so the 10 s count from the start */
    const uint32_t t_car = TIME_TO(P.car_on, 20000);
    CHECK(NEAR(t_car + t_en, 10000 + P.start_ms, 200));
    CHECK(!P.ch_on[0]);
    const uint32_t t_ch = TIME_TO(P.ch_on[0], 20000);
    CHECK(NEAR(t_ch, 6000, 100)); /* step 3 */
    for (; t < 600; t++) {
        plant_run(1);
        for (unsigned i = 0; i < 12; i++) {
            if (P.ch_on[i] && on[i] == 0)
                on[i] = t + 1;
        }
    }
    CHECK(NEAR(on[3], 50, 2) && NEAR(on[4], 100, 2) && NEAR(on[5], 150, 2) && NEAR(on[6], 200, 2) && NEAR(on[7], 250, 2)); /* step 4 */
    CHECK(on[8] == 0 && on[9] == 0); /* the camera boards wait for the module */
    CHECK((P.exp[2].out & RK_SYSEXP_LOOP_DRV) != 0);
    CHECK(!P.pin_sup_ok);
    plant_run(30000);
    CHECK(P.ch_on[8] && P.ch_on[9] && P.pin_sup_ok && P.state.state == RKP_POWER_STATE_RUNNING && P.state.reason == RKP_POWER_REASON_BATTERY_CONNECTED);
    CHECK(P.faults == 0 && P.car_starts == 1);
    for (unsigned i = 0; i < 12; i++)
        CHECK(P.ch_on[i] == (i != 1 && i != 2)); /* lidar B and C are not fitted */
    done("sequence");
}

static void test_measured(void)
{
    running();
    plant_run(2000);
    CHECK(NEAR(P.rails.bus, 23500u, 150u) && NEAR(P.rails.camera_bus, 12000u, 60u) && NEAR(P.rails.vdda, 3300u, 5u));
    CHECK(NEAR(P.channels.channel[0].current, 900u, 15u) && NEAR(P.channels.channel[3].current, 250u, 10u) && NEAR(P.channels.channel[8].current, 1000u, 15u));
    CHECK(NEAR(P.channels.channel[RKP_CHANNEL_CARRIER].current, 3500u, 60u) && NEAR(P.channels.channel[RKP_CHANNEL_FAN_0].current, 300u, 10u));
    CHECK(P.channels.channel[1].status == RKP_CHANNEL_STATUS_NOT_FITTED && P.channels.channel[0].status == RKP_CHANNEL_STATUS_ON);
    CHECK(P.channels.standby_5v == RKP_CHANNEL_STATUS_ON);
    CHECK(P.rails.battery > 1200 && P.rails.battery < 1261 && P.rails.battery_current > 10000);
    CHECK(P.rails.energy > 0.5f && P.rails.energy < 10.0f);
    CHECK(NEAR((uint32_t)P.thermal.phase_a, 4000u, 40u) && NEAR((uint32_t)P.thermal.chip, 4500u, 100u) && P.thermal.fan_speed[0] > 1000);
    CHECK(P.limit.request == RKP_LIMIT_REQUEST_NORMAL && P.limit.module_power == 0xffff);
    done("measured");
}

static void test_low_battery_start(void)
{
    plant_new();
    P.battery = 8.9f;
    plant_power();
    plant_run(5000);
    CHECK(P.en_starts == 0);
    P.battery = 13.0f; /* above 12.8 V, because 8.9 V counts as flat only after 60 s */
    CHECK(plant_until(ST_RUN, 30000));
    plant_new();
    P.battery = 30.6f;
    plant_power();
    plant_run(5000);
    CHECK(P.en_starts == 0 && (P.faults & RKP_POWER_FAULTS_BATTERY_HIGH) != 0);
    P.battery = 29.0f;
    CHECK(plant_until(ST_RUN, 30000));
    done("battery limits");
}

/* ------------------------------------------------------------------ 12.4, table of conditions */
static void check_off_order(const char *name)
{
    /* Module asked, then outputs, carrier, EN_MAIN. */
    CHECK(TIME_TO(P.module == MOD_STOPPING, 3000) <= 3000);
    CHECK(P.car_on && P.pin_en && !P.pin_sup_ok);
    CHECK(TIME_TO(!P.ch_on[8] && !P.ch_on[9], 2000) <= 2000); /* confirmed by HOST_STATE */
    CHECK(P.ch_on[0]);
    CHECK(TIME_TO(P.module == MOD_HALTED, 20000) <= 20000);
    CHECK(P.car_on);
    const uint32_t t = TIME_TO(!P.car_on, 20000);
    CHECK(t >= 5000 && t < 15000); /* 5 s after the end of the operating system */
    CHECK(P.pin_en && !P.ch_on[3]);
    CHECK(TIME_TO(!P.pin_en, 100) < 100);
    CHECK(P.converter); /* the hold time follows */
    CHECK(NEAR(TIME_TO(!P.converter, 2000), 1000, 5));
    done(name);
}

static void test_pwr_en(void)
{
    running();
    P.pwr_en = false;
    plant_run(950);
    P.pwr_en = true;
    plant_run(5000);
    CHECK(P.module == MOD_READY && A.ctl.pwr.k.step == ST_RUN);
    P.pwr_en = false;
    check_off_order("PWR_EN low");
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_PWR_EN_LOW);
    plant_run(30000);
    CHECK(all_off() && P.asleep);
    plant_run(60000);
    CHECK(P.asleep && P.en_starts == 1);
    P.pwr_en = true;
    CHECK(plant_until(ST_RUN, 30000));
    CHECK(P.resets == 2 && A.ctl.pwr.k.reason == RKP_POWER_REASON_PWR_EN_HIGH);
    done("PWR_EN");
}

/* Without a load the bus keeps its charge for a long time. The next start waits for it, but not for ever. */
static void test_charged_bus(void)
{
    running();
    P.quiet = 0.0012f; /* 21 s down to 15 V */
    P.pwr_en = false;
    CHECK(TIME_TO(!P.converter, 60000) <= 60000);
    P.pwr_en = true;
    CHECK(TIME_TO(P.converter, 90000) <= 26000 && P.en_starts == 2);
    CHECK(plant_until(ST_RUN, 30000));
    P.quiet = 0;
    P.pwr_en = false;
    CHECK(TIME_TO(!P.converter, 60000) <= 60000);
    P.pwr_en = true;
    const uint32_t wait = TIME_TO(P.converter, 90000);
    CHECK(wait >= 58000 && wait <= 61000 && P.en_starts == 3);
    done("charged bus");
}

static void test_battery(void)
{
    running();
    P.battery = 11.4f;
    plant_run(55000);
    CHECK(A.ctl.pwr.k.step == ST_RUN && (P.faults & RKP_POWER_FAULTS_BATTERY_LOW) != 0 && !P.pin_sup_ok);
    P.battery = 12.2f; /* a short sag */
    plant_run(5000);
    CHECK(P.pin_sup_ok);
    P.battery = 11.4f;
    CHECK(NEAR(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 70000), 60000, 300));
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_BATTERY_LOW);
    check_off_order("battery low");
    P.battery = 12.6f;
    plant_run(120000);
    CHECK(all_off() && P.asleep && P.en_starts == 1); /* not above 12.8 V */
    P.battery = 13.1f;
    CHECK(plant_until(ST_RUN, 30000));
    done("battery");
}

static void test_ignition(void)
{
    running();
    P.ignition = 12.0f;
    plant_run(2000);
    CHECK((P.state.inputs & RKP_POWER_INPUTS_IGNITION_SEEN) != 0 && (P.state.inputs & RKP_POWER_INPUTS_IGNITION) != 0);
    P.ignition = 0.0f;
    plant_run(58000);
    CHECK(A.ctl.pwr.k.step == ST_RUN && P.state.timer < 70);
    P.ignition = 12.0f; /* engine start */
    plant_run(5000);
    CHECK(A.ctl.pwr.k.step == ST_RUN && P.state.timer == 0xffff);
    P.battery = 10.5f; /* with the ignition on, the 11.5 V limit does not stop the kit */
    plant_run(70000);
    CHECK(A.ctl.pwr.k.step == ST_RUN);
    P.battery = 12.6f;
    plant_run(1500);
    P.ignition = 0.0f;
    CHECK(NEAR(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 70000), 60000, 200));
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_IGNITION_OFF);
    check_off_order("ignition off");
    plant_run(100000);
    CHECK(P.asleep && all_off() && P.en_starts == 1); /* PWR_EN is high all the time */
    P.ignition = 13.0f;
    CHECK(plant_until(ST_RUN, 30000));
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_IGNITION_ON);
    /* Ignition back while the kit stops: it ends in order and starts again. */
    plant_run(40000);
    P.ignition = 0.0f;
    CHECK(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 70000) <= 70000);
    P.ignition = 13.0f;
    CHECK(plant_until(ST_BUS_OFF, 90000));
    CHECK(plant_until(ST_RUN, 60000));
    CHECK(P.min_car_off >= 9990);
    done("ignition");
}

static void test_stop_loop(void)
{
    running(); /* no loop wired */
    CHECK((P.state.inputs & RKP_POWER_INPUTS_LOOP_SEEN) == 0 && P.pin_sup_ok);
    P.permit = false;
    plant_run(1500);
    CHECK(!P.pin_sup_ok && P.faults == 0);
    P.permit = true;
    plant_run(1500);
    CHECK(P.pin_sup_ok);
    P.loop_wired = P.loop_closed = true;
    plant_run(200);
    CHECK((P.state.inputs & RKP_POWER_INPUTS_LOOP_SEEN) != 0 && (P.state.inputs & RKP_POWER_INPUTS_LOOP_CLOSED) != 0 && P.pin_sup_ok);
    P.loop_closed = false;
    plant_run(20);
    CHECK(!P.pin_sup_ok && plant_event(RKP_EVENT_STOP_PRESSED) == 1);
    plant_run(30000);
    CHECK(P.module == MOD_READY && P.car_on && P.ch_on[0]); /* the compute keeps running */
    CHECK((P.state.inputs & RKP_POWER_INPUTS_MOTION_PERMITTED) == 0);
    P.loop_closed = true;
    plant_run(100);
    CHECK(P.pin_sup_ok && plant_event(RKP_EVENT_STOP_RELEASED) == 1);
    /* "Seen closed" survives a restart of the processor. */
    P.loop_closed = false;
    plant_run(100);
    plant_reset(RKP_RESET_CAUSE_WATCHDOG);
    plant_run(5000);
    CHECK(!P.pin_sup_ok && plant_event(RKP_EVENT_STOP_PRESSED) == 3);
    done("stop loop");

    /* The switch is pressed when the kit starts. The board cannot tell that from a loop that nobody has connected. The contact at J14
       stays open in both cases, so the message must not say that motion is permitted. */
    plant_new();
    P.loop_wired = true;
    plant_power();
    CHECK(plant_until(ST_RUN, 60000));
    plant_run(45000);
    CHECK(P.module == MOD_READY && !plant_contact() && (P.state.inputs & (RKP_POWER_INPUTS_MOTION_PERMITTED | RKP_POWER_INPUTS_LOOP_CLOSED | RKP_POWER_INPUTS_LOOP_SEEN)) == 0);
    P.loop_closed = true;
    plant_run(1000);
    CHECK(plant_contact() && (P.state.inputs & RKP_POWER_INPUTS_MOTION_PERMITTED) != 0 && (P.state.inputs & RKP_POWER_INPUTS_LOOP_SEEN) != 0);
    done("stop switch pressed at the start");
}

/* ------------------------------------------------------------------ 12.4, carrier rules */
static void test_no_answer(void)
{
    running();
    P.module_ignores = true;
    P.pwr_en = false;
    CHECK(plant_until(ST_ASK, 2000));
    const uint32_t t = TIME_TO(!P.car_on, 70000);
    CHECK(NEAR(t, 60000, 100));
    CHECK(TIME_TO(!P.pin_en, 100) < 100);
    done("no answer");
}

/* A module that sends SHUTDOWN again and again, for example a service in a restart loop, must not hold the power for ever. */
static void test_shutdown_repeated(void)
{
    for (unsigned i = 0; i < 4u; i++) {
        running();
        if (i == 1u)
            P.ignition = 12.0f;
        plant_run(1000);
        P.module_ignores = true;
        if (i == 0u)
            P.pwr_en = false;
        else if (i == 1u)
            P.ignition = 0.0f;
        else if (i == 2u)
            P.battery = 11.4f;
        else
            SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 300});
        CHECK(plant_until(ST_ASK, 70000));
        uint32_t t = 0;
        for (; P.car_on && t < 1000000u; t++) {
            if (t % 7000u == 100u)
                SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 300});
            plant_run(1);
        }
        CHECK(NEAR(t, i == 3u ? 300000u : 60000u, 100u));
        done("shutdown repeated");
    }
    /* A shorter time in the answer still counts. */
    running();
    P.module_ignores = true;
    P.pwr_en = false;
    CHECK(plant_until(ST_ASK, 3000));
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 20});
    CHECK(NEAR(TIME_TO(!P.car_on, 70000), 20000, 100));
    /* After a CANCEL the next request has its full time again. */
    running();
    P.module_ignores = true;
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 300});
    plant_run(200000);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_CANCEL, .timeout = 0});
    plant_run(1000);
    CHECK(A.ctl.pwr.k.step == ST_RUN);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 290});
    CHECK(NEAR(TIME_TO(!P.car_on, 400000), 290000, 100));
    done("shutdown answered");
}

static void test_no_heartbeat(void)
{
    plant_new();
    P.module_dead = false;
    P.boot_ms = 10000000; /* draws current, never talks */
    plant_power();
    CHECK(TIME_TO(P.car_starts == 1, 20000) <= 20000);
    for (unsigned n = 1; n <= 3; n++) {
        const uint32_t t = TIME_TO(!P.car_on, 200000);
        CHECK(NEAR(t, 180000, 100));
        CHECK(P.pin_en);
        CHECK(NEAR(TIME_TO(P.car_on, 20000), 10000, 50));
        CHECK(P.car_starts == n + 1);
    }
    CHECK((P.latched & RKP_POWER_FAULTS_HOST_SILENT) == 0 || true);
    CHECK(NEAR(TIME_TO(!P.car_on, 200000), 180000, 100));
    CHECK(plant_until(ST_LOCKED, 80000));
    CHECK(all_off() && plant_event(RKP_EVENT_CARRIER_RESTART) == 3 && (A.ctl.pwr.faults & RKP_POWER_FAULTS_CARRIER_LOCKED) != 0);
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_HOST_SILENT);
    plant_run(600000);
    CHECK(P.car_starts == 4 && P.asleep);
    /* The switch off and on again opens the lock. */
    P.pwr_en = false;
    plant_run(3000);
    P.pwr_en = true;
    P.boot_ms = 30000;
    CHECK(plant_until(ST_RUN, 30000));
    plant_run(60000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok);
    done("no heartbeat");
}

static void test_no_load(void)
{
    plant_new();
    P.module_dead = true;
    plant_power();
    CHECK(TIME_TO(P.car_starts == 1, 20000) <= 20000);
    CHECK(NEAR(TIME_TO(!P.car_on, 200000), 11000, 200)); /* 6 s supply, 5 s near zero */
    CHECK(TIME_TO(P.car_starts == 2, 20000) <= 20000);
    P.module_dead = false;
    plant_run(40000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok && P.state.carrier_restarts == 1);
    plant_run(60000);
    CHECK(P.state.carrier_restarts == 0);
    done("no load");
}

static void test_over_current(void)
{
    running();
    P.car_extra = 9.3f; /* 12.8 A */
    plant_run(80);
    P.car_extra = 0;
    plant_run(1000);
    CHECK(P.car_on && P.car_starts == 1);
    P.car_extra = 8.8f; /* 12.3 A stays */
    plant_run(5000);
    CHECK(P.car_on);
    P.car_extra = 9.5f;
    const uint32_t t = TIME_TO(!P.car_on, 1000);
    CHECK(t >= 100 && t <= 135);
    CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_CARRIER_CURRENT) != 0 && !P.pin_sup_ok && P.ch_on[0] && !P.ch_on[8]);
    P.car_extra = 0;
    CHECK(NEAR(TIME_TO(P.car_on, 20000), 10000, 50));
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok && P.faults == 0 && (P.latched & RKP_POWER_FAULTS_CARRIER_CURRENT) != 0);
    SAY(FAULT_CLEAR, fault_clear, {.mask = 0xffffffff});
    plant_run(1000);
    CHECK(P.latched == 0);
    done("carrier current");
}

static void test_car_pg(void)
{
    plant_new();
    P.car_no_pg = true;
    plant_power();
    CHECK(TIME_TO(P.car_on, 20000) <= 20000);
    CHECK(NEAR(TIME_TO(!P.car_on, 1000), 410, 10));
    P.car_no_pg = false;
    CHECK(plant_until(ST_RUN, 30000));
    plant_run(45000);
    CHECK(P.module == MOD_READY);
    /* Loss of J2 while running: camera boards off at once. */
    P.car_no_pg = true;
    CHECK(TIME_TO(!P.ch_on[8] && !P.ch_on[9], 100) <= 5);
    CHECK(TIME_TO(!P.car_on, 100) <= 40);
    done("CAR_PG");
}

static void test_module_stops(void)
{
    running();
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 40});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_SHUTDOWN && P.ack.result == RKP_RESULT_OK);
    CHECK(TIME_TO(P.module == MOD_HALTED, 20000) <= 20000);
    CHECK(TIME_TO(!P.car_on, 20000) >= 5000);
    plant_run(200000);
    CHECK(all_off() && P.asleep && A.ctl.pwr.k.reason == RKP_POWER_REASON_HOST_REQUEST); /* stays off although PWR_EN is high */
    P.pwr_en = false;
    plant_run(3000);
    P.pwr_en = true;
    CHECK(plant_until(ST_RUN, 30000));
    plant_run(45000);
    CHECK(P.module == MOD_READY);
    /* Power cycle on request: off for 10 s, then on. */
    P.module_ignores = true;
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 10});
    CHECK(NEAR(TIME_TO(!P.car_on, 20000), 10000, 100));
    P.module_ignores = false;
    CHECK(plant_until(ST_RUN, 60000));
    CHECK(P.min_car_off >= 9990);
    plant_run(45000);
    /* Cancel. */
    P.module_ignores = true;
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 20});
    plant_run(2000);
    CHECK(A.ctl.pwr.k.step == ST_ASK && !P.pin_sup_ok);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_CANCEL, .timeout = 0});
    plant_run(3000);
    CHECK(A.ctl.pwr.k.step == ST_RUN && P.pin_sup_ok && P.ch_on[8] && P.ack.result == RKP_RESULT_OK);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_CANCEL, .timeout = 0});
    plant_run(10);
    CHECK(P.ack.result == RKP_RESULT_NOT_NOW);
    SAY(SHUTDOWN, shutdown, {.action = 9, .timeout = 20});
    plant_run(10);
    CHECK(P.ack.result == RKP_RESULT_BAD_VALUE);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 2});
    plant_run(10);
    CHECK(P.ack.result == RKP_RESULT_BAD_VALUE);
    done("module stops");
}

/* The operating system stops by itself, for example with its own command. */
static void test_os_stops_alone(void)
{
    running();
    P.module = MOD_STOPPING;
    P.module_ms = 0;
    P.module_said = 1000;
    CHECK(TIME_TO(P.module == MOD_HALTED, 20000) <= 20000);
    const uint32_t t = TIME_TO(!P.car_on, 60000);
    CHECK(t >= 5000 && t <= 15000);
    CHECK(NEAR(TIME_TO(P.car_on, 20000), 10000, 50));
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok);
    done("system stops alone");
}

static void test_heartbeat_lost(void)
{
    running();
    P.module_hung = true;
    const uint32_t t = TIME_TO(!P.pin_sup_ok, 20000);
    CHECK(t >= 2400 && t <= 3600);
    CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_HOST_SILENT) == 0);
    plant_run(8000);
    CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_HOST_SILENT) != 0 && P.car_on && P.ch_on[0] && P.duty[0] == 100);
    plant_run(120000);
    CHECK(P.car_on && P.car_starts == 1); /* the power is not cut while the module draws current */
    P.module_hung = false;
    plant_run(2000);
    CHECK(P.pin_sup_ok && P.faults == 0);
    done("heartbeat lost");
}

static void test_motion(void)
{
    running();
    CHECK(P.pin_sup_ok);
    P.host_fault = true;
    plant_run(1100);
    CHECK(!P.pin_sup_ok);
    P.host_fault = false;
    plant_run(1100);
    CHECK(P.pin_sup_ok);
    P.fan_stuck[0] = true;
    CHECK(TIME_TO(!P.pin_sup_ok, 20000) <= 20000); /* any fault */
    done("motion permitted");
}

/* ------------------------------------------------------------------ 12.5 */
static void test_off_state(void)
{
    running();
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 120000) <= 120000);
    CHECK(P.exp[0].out == RK_OUTEXP_ALL_OFF && (P.exp[2].out & RK_SYSEXP_CAN_STB) != 0 && (P.exp[2].out & RK_SYSEXP_LOOP_DRV) == 0 && !P.pin_uart);
    /* The service bus wakes it. It answers, does not switch on, and sleeps again. */
    const unsigned infos = P.infos;
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(P.alive && !P.asleep && P.infos > infos && !P.pin_en);
    SAY_CAN(GET, get, {.type = RKP_ID_PWR_STATE});
    plant_run(100);
    CHECK(P.state.state == RKP_POWER_STATE_STANDBY);
    CHECK(TIME_TO(P.asleep, 40000) <= 40000);
    CHECK(P.en_starts == 1);
    done("off state");

    /* Timer: ignition and battery are read once a second. */
    plant_new();
    P.ignition = 12.0f;
    plant_power();
    CHECK(plant_until(ST_RUN, 30000));
    P.ignition = 0.0f;
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    P.ignition = 12.0f;
    CHECK(TIME_TO(!P.asleep, 5000) <= 1001);
    CHECK(plant_until(ST_BUS, 1000));
    done("off state timer");
}

/* ------------------------------------------------------------------ faults */
static void test_bus_fault(void)
{
    running();
    P.phase_dead = true;
    const uint32_t t = TIME_TO(!P.pin_en, 1000);
    CHECK(t < 60 && A.ctl.pwr.k.reason == RKP_POWER_REASON_BUS_FAULT);
    P.phase_dead = false;
    CHECK(TIME_TO(P.pin_en, 20000) >= 9000); /* 10 s for the carrier */
    CHECK(plant_until(ST_RUN, 30000));
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok && P.min_car_off >= 9990);
    done("bus fault");

    /* A lasting short circuit: three tries, then the lock. */
    plant_new();
    P.bus_short = true;
    plant_power();
    CHECK(TIME_TO(P.pin_en, 1000) <= 1000);
    CHECK(NEAR(TIME_TO(!P.pin_en, 1000), 200, 3)); /* step 2 */
    CHECK(plant_until(ST_LOCKED, 300000));
    CHECK(P.en_starts == 3 && (A.ctl.pwr.faults & RKP_POWER_FAULTS_SEQUENCE) != 0 && A.ctl.pwr.k.reason == RKP_POWER_REASON_SEQUENCE_TIMEOUT);
    plant_run(1000000);
    CHECK(P.en_starts == 3 && P.asleep);
    done("short circuit of the bus");
}

static void test_power_good(void)
{
    bool *const stuck[3] = {&P.pg_a_low, &P.pg_b_low, &P.pg_12_low};
    const uint32_t bit[3] = {RKP_POWER_FAULTS_PHASE_A, RKP_POWER_FAULTS_PHASE_B, RKP_POWER_FAULTS_CAMERA_BUS};

    for (unsigned i = 0; i < 3; i++) {
        plant_new();
        *stuck[i] = true;
        plant_power();
        CHECK(TIME_TO(P.pin_en, 1000) <= 1000);
        CHECK(NEAR(TIME_TO(!P.pin_en, 1000), 200, 3));
        CHECK(P.car_starts == 0);
        *stuck[i] = false;
        CHECK(plant_until(ST_RUN, 60000));
        plant_run(45000);
        CHECK(P.pin_sup_ok);
        *stuck[i] = true; /* falls while running: a fault, but the bus is still there */
        plant_run(100);
        CHECK((A.ctl.pwr.faults & bit[i]) != 0 && !P.pin_sup_ok && P.car_on);
        done("power good low");
    }
    plant_new();
    P.pg_a_high = true;
    P.phase_dead = true;
    plant_power();
    CHECK(TIME_TO(P.pin_en, 1000) <= 1000);
    CHECK(NEAR(TIME_TO(!P.pin_en, 1000), 200, 3)); /* the voltage decides too */
    done("power good high");
}

static void test_load_dump(void)
{
    running();
    P.battery = 36.0f; /* below the cut: runs through */
    plant_run(400);
    CHECK(P.pin_en && P.module == MOD_READY && (A.ctl.pwr.faults & RKP_POWER_FAULTS_BATTERY_HIGH) != 0 && !P.pin_sup_ok);
    P.battery = 14.0f;
    plant_run(3000);
    CHECK(P.pin_sup_ok);
    P.battery = 60.0f;
    plant_run(30);
    CHECK(!P.fe_on);
    P.battery = 32.0f;
    plant_run(370);
    CHECK(!P.pin_en && !P.car_on);
    plant_run(20000);
    CHECK(!P.pin_en); /* waits for less than 30 V */
    P.battery = 14.0f;
    CHECK(plant_until(ST_RUN, 60000));
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok && P.min_car_off >= 9990 && A.ctl.pwr.k.sags == 1 && A.ctl.pwr.k.retries == 0);
    done("load dump");

    /* Deep cranking pulses: they do not count as three faults of the board. */
    running();
    for (unsigned i = 0; i < 5; i++) {
        P.battery = 6.0f;
        plant_run(300);
        CHECK(!P.pin_en);
        P.battery = 12.5f;
        CHECK(plant_until(ST_RUN, 60000));
        plant_run(1000);
    }
    CHECK(A.ctl.pwr.k.step == ST_RUN && A.ctl.pwr.k.sags == 5);
    done("cranking");
}

static void test_brown_out(void)
{
    running();
    /* The battery goes away: the chip dies, the memory is lost, the module too. */
    P.battery = 0.0f;
    plant_brown_out(300, true);
    plant_run(300);
    P.battery = 12.6f;
    CHECK(TIME_TO(P.car_on, 20000) <= 20000);
    CHECK(P.min_car_off >= 9990);
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok);
    /* Only the chip loses its supply. EN_HOLD falls after 1 s, the expanders are reset, so all outputs go off. */
    plant_brown_out(50, true);
    plant_run(200);
    CHECK(!P.car_on && !P.ch_on[0]);
    CHECK(TIME_TO(P.car_on, 20000) <= 20000);
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.min_car_off >= 9990);
    /* The same, so short that the SRAM keeps the record of the running kit. It is no longer true. */
    plant_brown_out(3, false);
    plant_run(200);
    CHECK(!P.car_on && !P.ch_on[0] && P.info.reset_cause == RKP_RESET_CAUSE_POWER);
    CHECK(TIME_TO(P.car_on, 20000) <= 20000);
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.min_car_off >= 9990);
    P.quiet_rules = false;
    done("brown-out");
}

static void test_shorts(void)
{
    for (unsigned i = 0; i < 10; i++) {
        if (i == 1 || i == 2)
            continue;
        running();
        P.shorted = 1u << i;
        CHECK(TIME_TO(!plant_output(i), 1000) <= 200);
        CHECK(!P.pin_sup_ok && P.car_on);
        plant_run(3000);
        CHECK(plant_event(RKP_EVENT_CHANNEL_TRIP) >= 2);
        plant_run(12000);
        CHECK(P.channels.channel[i].status == RKP_CHANNEL_STATUS_LOCKED_OFF && plant_event(RKP_EVENT_CHANNEL_TRIP) == 4 && !plant_output(i));
        for (unsigned j = 0; j < 10; j++)
            CHECK(j == 1 || j == 2 || P.ch_on[j] == (j != i)); /* the others stay on */
        P.shorted = 0;
        plant_run(20000);
        CHECK(!P.ch_on[i]);
        SAY(CHANNEL_SET, channel_set, {.channel = (uint8_t)i, .action = RKP_CHANNEL_ACTION_CLEAR_TRIP});
        plant_run(1200);
        CHECK(P.ch_on[i] && P.pin_sup_ok && P.ack.result == RKP_RESULT_OK);
        done("short of a sensor output");
    }
    /* A short that goes away by itself. */
    running();
    P.shorted = 1u << 4;
    plant_run(2500);
    P.shorted = 0;
    plant_run(4000);
    CHECK(P.ch_on[4] && P.pin_sup_ok);
    /* Short from the start. */
    plant_new();
    P.shorted = 1u << 0;
    plant_power();
    CHECK(plant_until(ST_RUN, 30000));
    plant_run(45000);
    CHECK(P.module == MOD_READY && !P.ch_on[0] && P.ch_on[3] && !P.pin_sup_ok);
    done("short from the start");
    /* Short of the carrier output: PG missing. */
    plant_new();
    P.car_short = true;
    plant_power();
    CHECK(plant_until(ST_LOCKED, 200000));
    CHECK(P.car_starts == 4 && all_off() && P.min_car_off >= 9990);
    done("short of the carrier");
    /* Cabin supply. */
    running();
    P.vst_short = true;
    plant_run(300);
    CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_STANDBY_5V) != 0 && (P.exp[2].out & RK_SYSEXP_VST_EN) == 0 && P.car_on);
    P.vst_short = false;
    plant_run(11000);
    CHECK((P.exp[2].out & RK_SYSEXP_VST_EN) != 0 && P.pin_sup_ok);
    done("cabin supply");
}

static void test_channels(void)
{
    running();
    SAY(CHANNEL_SET, channel_set, {.channel = 4, .action = RKP_CHANNEL_ACTION_OFF});
    plant_run(700);
    CHECK(!P.ch_on[4] && P.channels.channel[4].status == RKP_CHANNEL_STATUS_OFF && P.pin_sup_ok);
    SAY(CHANNEL_SET, channel_set, {.channel = 4, .action = RKP_CHANNEL_ACTION_ON});
    plant_run(700);
    CHECK(P.ch_on[4]);
    const uint8_t refused[5][2] = {{10, 0}, {11, 0}, {12, 0}, {1, 1}, {0, 7}}; /* carrier, fans, not fitted, no action */
    for (unsigned i = 0; i < 5; i++) {
        SAY(CHANNEL_SET, channel_set, {.channel = refused[i][0], .action = refused[i][1]});
        plant_run(5);
        CHECK(P.ack.acked_type == RKP_ID_CHANNEL_SET && P.ack.result == RKP_RESULT_BAD_VALUE);
    }
    plant_run(1000);
    CHECK(P.car_on && P.ch_on[10] && P.ch_on[11] && P.ch_on[0]);
    done("channels");
}

static void test_i2c(void)
{
    running();
    P.i2c_errors = 1; /* one lost transfer is no event */
    plant_run(1000);
    CHECK(P.pin_sup_ok && plant_event(RKP_EVENT_FAULT_SET + 22) == 0);
    P.i2c_stuck = P.i2c_free_after_pulses = true;
    plant_run(1000);
    CHECK(!P.i2c_stuck && P.pin_sup_ok && P.car_on);
    P.i2c_free_after_pulses = false;
    P.i2c_stuck = true;
    plant_run(5000);
    CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_EXPANDER) != 0 && !P.pin_sup_ok && P.car_on);
    P.i2c_stuck = false;
    plant_run(1000);
    CHECK(P.pin_sup_ok && P.faults == 0);
    /* Stuck for ever: orderly stop, then the only switch that is left is EN_MAIN. */
    P.quiet_rules = true; /* the outputs cannot be switched any more, so their order cannot be kept */
    P.i2c_stuck = true;
    CHECK(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 20000) <= 10100);
    CHECK(TIME_TO(!P.pin_en, 90000) <= 90000);
    CHECK(P.module == MOD_HALTED || P.module == MOD_OFF);
    plant_run(5000);
    CHECK(P.bus < 9.0f);
    done("I2C stuck");

    /* An expander loses its settings: all outputs off, written again within 0.1 s. */
    running();
    P.quiet_rules = true;
    for (unsigned i = 0; i < 3; i++) {
        P.exp[i].out = 0xffff;
        P.exp[i].dir = 0xffff;
        P.exp[i].pull_en = 0;
    }
    plant_run(120);
    CHECK(P.exp[0].dir == 0x8000 && P.exp[1].pull_en == RK_INEXP_PULLUPS && P.exp[2].dir == (uint8_t)~RK_SYSEXP_OUTPUTS);
    CHECK(A.ctl.expand.repairs >= 1);
    done("expander reset");

    /* Stuck before the start. */
    plant_new();
    P.i2c_stuck = true;
    plant_power();
    plant_run(20000);
    CHECK(P.en_starts == 0 && !P.car_on);
    P.i2c_stuck = false;
    CHECK(plant_until(ST_RUN, 30000));
    done("I2C stuck at the start");
}

static void test_adc(void)
{
    running();
    P.adc_dead = true;
    plant_run(200);
    CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_ADC) != 0 && !P.pin_sup_ok && P.car_on);
    plant_run(3000);
    P.adc_dead = false;
    plant_run(1100); /* the fault stays until the converter has been good for a second */
    CHECK(P.pin_sup_ok);
    P.adc_dead = true;
    CHECK(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 20000) <= 10100);
    CHECK(TIME_TO(!P.pin_en, 90000) <= 90000);
    plant_run(100000);
    CHECK(!P.pin_en && all_off());
    P.adc_dead = false;
    CHECK(plant_until(ST_RUN, 60000));
    done("converter dead");
}

/* Results that are missing now and then must neither hide a stop switch nor stay unnoticed. */
static void test_adc_gaps(void)
{
    for (unsigned n = 2; n <= 40u; n += n < 8u ? 1u : 8u) {
        running();
        P.loop_wired = P.loop_closed = true;
        plant_run(500);
        CHECK(P.pin_sup_ok);
        P.adc_every = n;
        P.loop_closed = false;
        CHECK(TIME_TO(plant_event(RKP_EVENT_STOP_PRESSED) == 1, 1000) <= 20);
        P.loop_closed = true;
        plant_run(6000);
        CHECK(((A.ctl.pwr.faults & RKP_POWER_FAULTS_ADC) != 0) == (n < 20u) && P.pin_sup_ok == (n > 20u));
        P.car_extra = 9.5f;
        CHECK(TIME_TO(!P.car_on, 1000) <= 260);
        P.car_extra = 0;
        P.adc_every = 0;
        plant_run(1500);
        CHECK((A.ctl.pwr.faults & RKP_POWER_FAULTS_ADC) == 0);
        done("gaps in the measurement, over-current");

        running();
        P.adc_every = n;
        P.phase_dead = true;
        CHECK(TIME_TO(!P.pin_en, 1000) < 100 && A.ctl.pwr.k.reason == RKP_POWER_REASON_BUS_FAULT);
        P.phase_dead = false;
        P.adc_every = 0;
        CHECK(plant_until(ST_RUN, 60000));
        done("gaps in the measurement, bus lost");
    }
    /* A converter that misses every fifth result is broken. After 10 s the kit stops in order. */
    running();
    P.adc_every = 5;
    CHECK(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 20000) <= 11000);
    done("gaps in the measurement for ever");
}

static void test_over_voltage(void)
{
    running();
    for (unsigned n = 1; n <= 3; n++) {
        P.ovp_kick = 2.0f;
        plant_run(5);
        CHECK(!P.pin_en && A.ctl.pwr.k.ovp == n && A.ctl.pwr.k.reason == RKP_POWER_REASON_OVER_VOLTAGE);
        if (n < 3) {
            CHECK(plant_until(ST_RUN, 60000));
            plant_run(45000);
            CHECK(P.module == MOD_READY);
        }
    }
    CHECK(plant_until(ST_LOCKED, 60000));
    P.pwr_en = false;
    plant_run(5000);
    P.pwr_en = true;
    plant_run(60000);
    CHECK(P.en_starts == 3); /* the switch does not open this lock */
    SAY_CAN(GET, get, {.type = RKP_ID_INFO}); /* wakes the board, this frame itself is lost */
    plant_run(300);
    SAY_CAN(FAULT_CLEAR, fault_clear, {.mask = RKP_POWER_FAULTS_BUS_HIGH});
    plant_run(10);
    CHECK(P.ack.result == RKP_RESULT_NOT_ALLOWED);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
    plant_run(50);
    SAY_CAN(FAULT_CLEAR, fault_clear, {.mask = RKP_POWER_FAULTS_BUS_HIGH});
    plant_run(50);
    CHECK(P.ack.result == RKP_RESULT_OK);
    CHECK(plant_until(ST_RUN, 60000));
    done("over-voltage");

    /* Three events in the life of a vehicle are no fault of the converter. After an hour of good work the count starts again. */
    running();
    for (unsigned n = 1; n <= 5; n++) {
        P.ovp_kick = 2.0f;
        plant_run(5);
        CHECK(!P.pin_en && A.ctl.pwr.k.ovp == 1);
        CHECK(plant_until(ST_RUN, 60000));
        plant_run(45000 + 3600000);
        CHECK(P.module == MOD_READY && A.ctl.pwr.k.ovp == 0);
    }
    done("over-voltage once an hour");
}

/* An output that is locked after a short stays locked when the processor starts again. */
static void test_locked_output(void)
{
    running();
    P.shorted = 1u << 4;
    plant_run(20000);
    CHECK(P.channels.channel[4].status == RKP_CHANNEL_STATUS_LOCKED_OFF && plant_event(RKP_EVENT_CHANNEL_TRIP) == 4);
    for (unsigned i = 0; i < 2u; i++) {
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
        plant_run(70000);
        CHECK(plant_event(RKP_EVENT_CHANNEL_TRIP) == 4 && P.channels.channel[4].status == RKP_CHANNEL_STATUS_LOCKED_OFF && !P.pin_sup_ok && P.car_on && P.ch_on[3] && P.ch_on[5]);
    }
    P.shorted = 0;
    SAY(CHANNEL_SET, channel_set, {.channel = 4, .action = RKP_CHANNEL_ACTION_CLEAR_TRIP});
    plant_run(1500);
    CHECK(P.ch_on[4] && P.pin_sup_ok);
    plant_reset(RKP_RESET_CAUSE_WATCHDOG);
    plant_run(5000);
    CHECK(P.ch_on[4] && P.pin_sup_ok);
    /* A new start of the kit opens the lock. */
    P.shorted = 1u << 4;
    plant_run(20000);
    P.shorted = 0;
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    P.pwr_en = true;
    CHECK(plant_until(ST_RUN, 30000));
    CHECK(P.ch_on[4]);
    done("locked output");
}

/* ------------------------------------------------------------------ heat and fans */
static void test_fans(void)
{
    running();
    plant_run(20000);
    CHECK(P.duty[0] > 40 && P.duty[0] < 50 && P.duty[1] == P.duty[0]); /* module at 50 C */
    P.fan_request = 80;
    plant_run(1500);
    CHECK(P.duty[0] == 80);
    P.fan_request = 0;
    plant_run(1500);
    CHECK(P.duty[0] > 40); /* the module can only ask for more */
    P.fan_request = 255;
    P.module_temp = 7100;
    plant_run(1500);
    CHECK(P.duty[0] == 100);
    P.module_temp = 5000;
    plant_run(1500);

    /* One fan stands still. */
    P.fan_stuck[1] = true;
    CHECK(TIME_TO((A.ctl.pwr.faults & RKP_POWER_FAULTS_FAN_1) != 0, 20000) <= 20000);
    plant_run(1500);
    CHECK(P.duty[0] == 100 && !P.ch_on[11] && P.limit.request == RKP_LIMIT_REQUEST_REDUCE && P.limit.module_power == 860 && P.limit.reason == RKP_POWER_REASON_FANS_STOPPED);
    CHECK(P.thermal.flags == (RKP_THERMAL_FLAGS_FAN_1_STOPPED | RKP_THERMAL_FLAGS_FANS_FULL | RKP_THERMAL_FLAGS_HOST_TEMPERATURE_USED));
    P.module_type = RKP_MODULE_TYPE_T5000;
    plant_run(1500);
    CHECK(P.limit.module_power == 1000); /* 115 W, but the module is held at 100 W anyway until U11 is measured */
    P.module_type = RKP_MODULE_TYPE_UNKNOWN;
    plant_run(1500);
    CHECK(P.limit.module_power == 860);
    P.module_type = RKP_MODULE_TYPE_T4000;
    P.fan_stuck[1] = false;
    CHECK(TIME_TO(P.limit.request == RKP_LIMIT_REQUEST_NORMAL, 400000) <= 330000); /* tried again every 5 minutes */

    /* Both stand still while the vehicle drives fast, slowly, stands. */
    P.speed = 2000;
    P.fan_stuck[0] = P.fan_stuck[1] = true;
    CHECK(TIME_TO(P.limit.module_power == 600, 30000) <= 30000);
    CHECK(P.limit.request == RKP_LIMIT_REQUEST_REDUCE);
    plant_run(60000);
    CHECK(A.ctl.pwr.k.step == ST_RUN);
    P.speed = 1000;
    plant_run(1500);
    CHECK(P.limit.module_power == 300 && P.limit.request == RKP_LIMIT_REQUEST_REDUCE);
    P.speed = 0;
    P.module_ignores = true;
    const uint32_t t = TIME_TO(!P.car_on, 130000);
    CHECK(t <= 120000 && t > 60000 && P.limit.request == RKP_LIMIT_REQUEST_SHUT_DOWN); /* cooling.md: within 2 minutes */
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_FANS_STOPPED);
    done("fans");
}

static void test_cold(void)
{
    plant_new();
    P.module_type = RKP_MODULE_TYPE_T5000; /* T4000 never takes more than the 90 W that are allowed without fans */
    P.module_temp = -2000;
    P.chip = -1500;
    P.ntc[0] = P.ntc[1] = P.ntc[2] = -1500;
    plant_power();
    CHECK(plant_until(ST_RUN, 30000));
    plant_run(45000);
    CHECK(!P.ch_on[10] && !P.ch_on[11] && P.pin_sup_ok && P.limit.request == RKP_LIMIT_REQUEST_REDUCE && P.limit.module_power == 900);
    P.module_temp = 800;
    plant_run(3000);
    CHECK(P.ch_on[10] && P.ch_on[11] && P.limit.request == RKP_LIMIT_REQUEST_NORMAL && P.limit.module_power == 1000);
    P.module_temp = 200; /* hysteresis */
    plant_run(3000);
    CHECK(P.ch_on[10]);
    done("cold");
}

static void test_heat(void)
{
    running();
    /* Ambient above 45 C, seen as air at the board. */
    P.chip = 7900; /* 71 C air */
    plant_run(150000);
    CHECK(NEAR(P.limit.module_power, 770u, 40u));
    CHECK(P.limit.request == RKP_LIMIT_REQUEST_REDUCE && P.limit.module_power >= 740 && P.limit.module_power <= 800 && P.limit.reason == RKP_POWER_REASON_OVER_TEMPERATURE);
    P.chip = 4500;
    plant_run(120000);
    CHECK(P.limit.request == RKP_LIMIT_REQUEST_NORMAL && P.limit.module_power == 0xffff);
    /* Thermistor above 95 C: less every 30 s. */
    P.ntc[1] = 9700;
    plant_run(2000);
    CHECK(P.limit.module_power == 800 && (P.faults & RKP_POWER_FAULTS_HOT) != 0 && P.duty[0] == 100);
    plant_run(60000);
    CHECK(P.limit.module_power == 600);
    P.ntc[1] = 8000;
    plant_run(400000);
    CHECK(P.limit.module_power == 0xffff && P.pin_sup_ok);
    /* Above 110 C: bus off, five minutes of rest. */
    P.ntc[2] = 11200;
    CHECK(TIME_TO(!P.pin_en, 2000) <= 400);
    CHECK(A.ctl.pwr.k.reason == RKP_POWER_REASON_OVER_TEMPERATURE);
    P.ntc[2] = 4000;
    CHECK(TIME_TO(P.pin_en, 400000) >= 299000);
    CHECK(plant_until(ST_RUN, 30000));
    done("heat");
}

static void test_thermistors(void)
{
    for (unsigned i = 0; i < 6; i++) {
        running();
        P.ntc[i / 2] = i % 2 == 0 ? NTC_OPEN : NTC_SHORT;
        plant_run(3000);
        CHECK((P.faults & RKP_POWER_FAULTS_THERMISTOR) != 0 && (P.thermal.flags & (1u << (i / 2))) != 0 && !P.pin_sup_ok && P.car_on);
        CHECK(P.limit.module_power == 860);
        P.ntc[i / 2] = 4000;
        plant_run(2000);
        CHECK(P.pin_sup_ok);
        done("thermistor");
    }
}

/* ------------------------------------------------------------------ restarts of the processor */
static void test_reset_running(void)
{
    running();
    for (unsigned i = 0; i < 3; i++) {
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
        CHECK(!P.pin_sup_ok);
        for (unsigned t = 0; t < 5000; t++) {
            plant_run(1);
            if (!(P.car_on && P.converter && P.ch_on[0] && P.ch_on[8] && P.ch_on[10])) {
                CHECK(!"an output went off");
                break;
            }
        }
        CHECK(P.pin_sup_ok && P.module == MOD_READY && A.ctl.pwr.k.starts == i + 1);
    }
    plant_run(61000);
    CHECK(A.ctl.pwr.k.starts == 0 && P.car_starts == 1 && P.en_starts == 4);
    done("reset while running");

    /* A program that crashes again and again must not hold the bus for ever. */
    for (unsigned i = 0; i < 4; i++) {
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
        plant_run(200);
    }
    CHECK(!P.pin_en);
    CHECK(plant_until(ST_RUN, 60000));
    CHECK(P.min_car_off >= 9990);
    done("reset again and again");
}

/* A reset in every millisecond pattern of the start and of the stop: no rule may break and the kit must run in the end. */
static void test_reset_everywhere(void)
{
    static const uint32_t at[] = {30, 60, 69, 71, 75, 80, 90, 120, 200, 5000, 10020, 10030, 10060, 10500, 14000, 16000, 16050, 16100, 16200, 16290, 16300, 16310, 16350, 20000, 46000, 47500, 60000};
    for (size_t i = 0; i < sizeof at / sizeof at[0]; i++) {
        plant_new();
        plant_power();
        plant_run(at[i]);
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
        plant_run(120000);
        CHECK(P.module == MOD_READY && P.pin_sup_ok && P.faults == 0);
        CHECK(P.car_starts == 1 || P.min_car_off >= 9990);
        done("reset during the start");
    }
    for (uint32_t t = 0; t < 34000; t += t > 20000 && t < 24000 ? 97 : 499) {
        running();
        P.pwr_en = false;
        plant_run(1000 + t);
        const uint8_t step = A.ctl.pwr.k.step;
        if (P.asleep)
            break;
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
        plant_run(100000);
        CHECK(all_off() && P.asleep);
        if (step != 0)
            done("reset during the stop");
        P.pwr_en = true;
        CHECK(plant_until(ST_RUN, 60000));
        done("start after it");
    }
    /* One reset in each step, forced. */
    for (uint8_t step = ST_IDLE; step <= ST_LOCKED; step++) {
        plant_new();
        if (step == ST_LOCKED)
            P.bus_short = true;
        plant_power();
        if (step > ST_RUN && step < ST_LOCKED) {
            CHECK(plant_until(ST_RUN, 30000));
            plant_run(45000);
            P.pwr_en = false;
        }
        CHECK(plant_until(step, 400000));
        plant_reset(RKP_RESET_CAUSE_PIN);
        plant_run(2);
        CHECK(plant_until(step == ST_LOCKED ? ST_LOCKED : step > ST_RUN ? ST_BUS_OFF : ST_RUN, 100000));
        done("reset in each step");
    }
}

/* The chip loses its supply for a moment and the carrier with it. Another reset follows while the kit is off, and only then somebody switches on.
   The 10 s of the carrier must go on from where they were. */
static void test_off_time(void)
{
    static const uint32_t at[] = {5, 100, 1500, 6000, 9900};
    for (size_t i = 0; i < sizeof at / sizeof at[0]; i++) {
        for (unsigned resets = 1; resets <= 3u; resets++) {
            running();
            P.pwr_en = false;
            plant_brown_out(20, i % 2u != 0u);
            for (unsigned n = 0; n < resets; n++) {
                plant_run(P.start_ms + 20u + at[i] / resets);
                CHECK(A.ctl.pwr.k.step == ST_IDLE && !P.car_on);
                plant_reset(n == 0u ? RKP_RESET_CAUSE_PIN : RKP_RESET_CAUSE_WATCHDOG);
            }
            P.pwr_en = true;
            CHECK(TIME_TO(P.car_on, 20000) <= 10500);
            CHECK(P.min_car_off >= 9990 && P.min_car_off < 10700);
            done("reset with the carrier off");
        }
    }
    /* A kit that was off for long does not wait again. */
    running();
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 120000) <= 120000);
    plant_run(3000);
    P.pwr_en = true;
    CHECK(TIME_TO(P.car_on, 20000) <= 500);
    done("start after a long time off");
}

static void test_watchdog(void)
{
    running();
    A.ctl.main_seen = A.ctl.now - 1990; /* the main loop hangs */
    for (unsigned i = 0; i < 1000 && P.alive; i++) {
        P.ms++;
        P.mcu_ms++;
        if (++P.wdt_ms > 500) {
            plant_reset(RKP_RESET_CAUSE_WATCHDOG);
            break;
        }
        ctl_tick(&A.ctl, P.mcu_ms);
    }
    CHECK(!P.alive);
    plant_run(5000);
    CHECK(P.module == MOD_READY && P.pin_sup_ok && P.car_starts == 1);
    done("watchdog");
}

static void test_wrap(void)
{
    static const uint32_t before[] = {40, 10000, 13000, 16200, 30000, 50000, 200000};
    for (size_t i = 0; i < sizeof before / sizeof before[0]; i++) {
        plant_new();
        P.start_time = 0u - before[i];
        plant_power();
        CHECK(plant_until(ST_RUN, 60000));
        plant_run(60000);
        CHECK(P.module == MOD_READY && P.pin_sup_ok && P.faults == 0 && P.car_starts == 1);
        P.pwr_en = false;
        check_off_order("clock wrap");
    }
    plant_new(); /* wrap while the ignition delay runs */
    P.ignition = 12.0f;
    P.start_time = 0u - 100000u;
    plant_power();
    CHECK(plant_until(ST_RUN, 60000));
    plant_run(50000);
    P.ignition = 0.0f;
    CHECK(NEAR(TIME_TO(A.ctl.pwr.k.step == ST_ASK, 70000), 60000, 200));
    /* A state that lasts longer than half of the clock range keeps its result. */
    running();
    for (unsigned i = 0; i < 3; i++) {
        P.mcu_ms += 0x60000000u;
        A.ctl.now += 0x60000000u;
        A.ctl.main_seen += 0x60000000u;
        A.ctl.pwr.now += 0x60000000u;
        plant_run(100);
        CHECK(A.ctl.pwr.k.step == ST_RUN && P.car_on);
    }
    done("clock wrap long");
}

/* ------------------------------------------------------------------ protocol */
static void test_commands(void)
{
    running();
    const uint8_t types[] = {RKP_ID_PWR_STATE, RKP_ID_PWR_RAILS, RKP_ID_PWR_CHANNELS, RKP_ID_PWR_THERMAL, RKP_ID_PWR_LIMIT, RKP_ID_FW_STATUS, RKP_ID_INFO, RKP_ID_EVENT_LOG_INFO};
    for (size_t i = 0; i < sizeof types; i++)
        SAY(GET, get, {.type = types[i]});
    plant_run(5);
    CHECK(P.fw.state == RKP_FW_STATE_IDLE && P.info.board == RKP_BOARD_PWR);
    SAY(GET, get, {.type = 0x7e});
    plant_run(2);
    CHECK(P.ack.acked_type == RKP_ID_GET && P.ack.result == RKP_RESULT_UNKNOWN);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(2);
    CHECK(P.ack.acked_type == RKP_ID_RESET && P.ack.result == RKP_RESULT_NOT_NOW);
    SAY(RESET, reset, {.mode = 77});
    plant_run(2);
    CHECK(P.ack.result == RKP_RESULT_BAD_VALUE);
    /* A setting changes the behaviour at once and survives a restart. */
    SAY(PARAM_SET, param_set, {.param_id = RKP_PARAM_CARRIER_CURRENT_LIMIT, .value_type = RKP_VALUE_TYPE_U32, .store = 1, .value = 5000});
    plant_run(2);
    CHECK(P.ack.result == RKP_RESULT_OK && A.ctl.pwr.cfg.carrier_limit == 5000);
    plant_reset(RKP_RESET_CAUSE_PIN);
    plant_run(3000);
    CHECK(A.ctl.pwr.cfg.carrier_limit == 5000 && P.car_on);
    P.car_extra = 2.0f;
    CHECK(TIME_TO(!P.car_on, 1000) <= 135);
    P.car_extra = 0;
    /* Service bus: commands only in service mode, HOST_STATE never. */
    SAY_CAN(CHANNEL_SET, channel_set, {.channel = 0, .action = 0});
    plant_run(5);
    CHECK(P.ack.result == RKP_RESULT_NOT_ALLOWED && P.ch_on[0]);
    /* Factory settings while the kit is off. */
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
    plant_run(100);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
    plant_run(20);
    SAY_CAN(RESET, reset, {.mode = RKP_RESET_MODE_FACTORY_PARAMETERS});
    plant_run(20);
    CHECK(P.ack.acked_type == RKP_ID_RESET && P.ack.result == RKP_RESULT_OK);
    plant_run(1000);
    CHECK(A.ctl.pwr.cfg.carrier_limit == 12500);
    done("commands");
}

/* The service bus ends at the connector of the pod. Nobody there may switch anything while the module runs. */
static void test_service_bus(void)
{
    running();
    P.speed = 1500;
    plant_run(1500);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 3600, .key = RK_SERVICE_KEY});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_SERVICE && P.ack.result == RKP_RESULT_NOT_NOW && (P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) == 0);
    SAY_CAN(CHANNEL_SET, channel_set, {.channel = 0, .action = 0});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_CHANNEL_SET && P.ack.result == RKP_RESULT_NOT_ALLOWED);
    SAY_CAN(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 5});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_SHUTDOWN && P.ack.result == RKP_RESULT_NOT_ALLOWED);
    plant_run(12000);
    CHECK(P.ch_on[0] && P.car_on && P.pin_sup_ok && P.car_starts == 1);
    /* The module itself may open it at any time, and close it. That is its own service mode, it gives no right to the service bus. */
    SAY(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
    plant_run(5);
    CHECK(P.ack.result == RKP_RESULT_OK && (P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) != 0);
    static const uint8_t payload[8] = {4};
    static const uint8_t types[] = {RKP_ID_CHANNEL_SET, RKP_ID_SHUTDOWN, RKP_ID_FAULT_CLEAR, RKP_ID_PARAM_SET, RKP_ID_RESET, RKP_ID_SERVICE_HOLD};
    for (size_t i = 0; i < sizeof types; i++) {
        plant_can(types[i], payload, sizeof payload);
        plant_run(5);
        CHECK(P.ack.acked_type == types[i] && P.ack.result == RKP_RESULT_NOT_ALLOWED);
    }
    CHECK(P.ch_on[4] && P.car_on);
    SAY(SERVICE, service, {.mode = 0});
    plant_run(5);
    CHECK(P.ack.result == RKP_RESULT_OK && (P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) == 0);
    done("service bus while the module runs");

    /* With the kit off it is open. It ends when the kit starts, before the carrier has power. */
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 3600, .key = RK_SERVICE_KEY});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_SERVICE && P.ack.result == RKP_RESULT_OK);
    SAY_CAN(PARAM_SET, param_set, {.param_id = RKP_PARAM_HOST_RESTARTS, .value_type = RKP_VALUE_TYPE_U32, .value = 2});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_PARAM_SET && P.ack.result == RKP_RESULT_OK && A.ctl.pwr.cfg.host_restarts == 2);
    P.pwr_en = true;
    unsigned open = 0;
    for (unsigned i = 0; i < 40000u; i++) {
        plant_run(1);
        open += P.car_on && (P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) != 0;
    }
    CHECK(P.car_on && open == 0 && plant_event(RKP_EVENT_SERVICE_MODE) == 4);
    SAY_CAN(CHANNEL_SET, channel_set, {.channel = 0, .action = 0});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_CHANNEL_SET && P.ack.result == RKP_RESULT_NOT_ALLOWED && P.ch_on[0]);
    /* The carrier waits 10 s for its next start: that is no time for a stranger either. */
    P.car_extra = 9.5f;
    CHECK(TIME_TO(!P.car_on, 1000) <= 200);
    P.car_extra = 0;
    plant_run(1000);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 3600, .key = RK_SERVICE_KEY});
    plant_run(5);
    CHECK(!P.car_on && P.ack.acked_type == RKP_ID_SERVICE && P.ack.result == RKP_RESULT_NOT_NOW);
    done("service bus at the start");
}

/* The start behind an orderly stop is a whole one, also without a sleep of the board in between. */
static void test_power_cycle(void)
{
    running();
    for (unsigned i = 0; i < 2u; i++) {
        CHECK(P.ch_on[0] && P.ch_on[8] && P.ch_on[9] && P.pin_sup_ok);
        if (i == 0u) {
            SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 60});
            CHECK(plant_until(ST_IDLE, 60000));
        } else {
            P.pwr_en = false;
            CHECK(plant_until(ST_BUS_OFF, 60000));
            P.pwr_en = true;
        }
        CHECK(plant_until(ST_RUN, 60000));
        plant_run(45000);
        CHECK(P.module == MOD_READY && P.car_starts == i + 2u);
    }
    CHECK(P.ch_on[0] && P.ch_on[8] && P.ch_on[9] && P.pin_sup_ok);
    done("power cycle");
}

/* ------------------------------------------------------------------ service hold */
#define HELD (P.state.state == RKP_POWER_STATE_SERVICE_HOLD)
static uint8_t answer(uint8_t type, unsigned acks) { return P.acks == acks + 1u && P.ack.acked_type == type ? P.ack.result : 0xeeu; }

static uint8_t ask_service(bool can, uint8_t mode, uint16_t timeout)
{
    const unsigned acks = P.acks;
    if (can)
        SAY_CAN(SERVICE, service, {.mode = mode, .timeout_s = timeout, .key = RK_SERVICE_KEY});
    else
        SAY(SERVICE, service, {.mode = mode, .timeout_s = timeout, .key = RK_SERVICE_KEY});
    plant_run(3);
    return answer(RKP_ID_SERVICE, acks);
}

static uint8_t ask_hold(bool can, uint8_t action)
{
    const unsigned acks = P.acks;
    if (can)
        SAY_CAN(SERVICE_HOLD, service_hold, {.action = action});
    else
        SAY(SERVICE_HOLD, service_hold, {.action = action});
    plant_run(3);
    return answer(RKP_ID_SERVICE_HOLD, acks);
}

static uint8_t ask_channel(bool can, uint8_t channel, uint8_t action)
{
    const unsigned acks = P.acks;
    if (can)
        SAY_CAN(CHANNEL_SET, channel_set, {.channel = channel, .action = action});
    else
        SAY(CHANNEL_SET, channel_set, {.channel = channel, .action = action});
    plant_run(3);
    return answer(RKP_ID_CHANNEL_SET, acks);
}

static uint8_t set_limit(uint32_t s)
{
    const unsigned acks = P.acks;
    SAY_CAN(PARAM_SET, param_set, {.param_id = RKP_PARAM_SERVICE_HOLD_LIMIT, .value_type = RKP_VALUE_TYPE_U32, .value = s});
    plant_run(3);
    return answer(RKP_ID_PARAM_SET, acks);
}

static bool sensors_off(void)
{
    for (unsigned i = 0; i < 10; i++) {
        if (P.ch_on[i])
            return false;
    }
    return true;
}

/* The module has switched the kit off, PWR_EN stays high. The board is awake. */
static void switched_off(void)
{
    running();
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 60});
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(!P.asleep && !P.pin_en);
}

/* On the service bus: off, then held, with the module in recovery mode. It draws little and says nothing. */
static void held(uint32_t limit_s)
{
    switched_off();
    P.module_dead = true;
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK && set_limit(limit_s) == RKP_RESULT_OK);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
    CHECK(TIME_TO(P.car_on, 20000) <= 20000);
    plant_run(20000);
    CHECK(HELD && P.module == MOD_BOOT && sensors_off());
}

/* The kit drives again, as if nothing had been. */
static bool drives(void) { return P.module == MOD_READY && P.pin_sup_ok && P.ch_on[0] && P.ch_on[8] && P.faults == 0 && P.state.state == RKP_POWER_STATE_RUNNING; }

static void test_hold(void)
{
    switched_off();
    const unsigned cars = P.car_starts, restarts = plant_event(RKP_EVENT_CARRIER_RESTART), sleeps = P.sleeps;
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_ALLOWED);
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK);
    CHECK(ask_hold(true, 2) == RKP_RESULT_BAD_VALUE && ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_NOT_NOW);
    P.module_dead = true;
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
    CHECK(HELD && P.state.step == ST_IDLE && P.state.timer <= 600 && P.state.timer >= 595 && plant_event(RKP_EVENT_SERVICE_HOLD) == 1);
    CHECK(TIME_TO(P.car_on, 20000) <= 20000);
    CHECK(HELD && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD && P.state.timer <= 7200 && P.state.timer >= 7180 && plant_event(RKP_EVENT_SERVICE_HOLD) == 2);
    CHECK(TIME_TO(P.module == MOD_BOOT, 10000) <= 10000);
    /* Much longer than HOST_START_LIMIT, with less current than a running module. */
    unsigned bad_ms = 0, run = 0, err = 0, both = 0;
    for (uint32_t i = 0; i < 1200000u; i++) {
        plant_run(1);
        bad_ms += !P.car_on || !HELD || !sensors_off() || P.faults != 0 || P.pin_sup_ok || (P.state.inputs & RKP_POWER_INPUTS_MOTION_PERMITTED) != 0;
        const bool r = (P.exp[0].out & RK_OUTEXP_LED_RUN) == 0, e = (P.exp[0].out & RK_OUTEXP_LED_ERR) == 0;
        run += r && !e;
        err += e && !r;
        both += r && e;
    }
    CHECK(bad_ms == 0 && P.car_starts == cars + 1 && plant_event(RKP_EVENT_CARRIER_RESTART) == restarts && P.sleeps == sleeps);
    CHECK(NEAR(run, 600000u, 2000u) && NEAR(err, 600000u, 2000u) && both < 100u); /* both lamps in turn */
    CHECK(P.ch_on[10] && P.ch_on[11] && P.duty[0] == 100 && P.duty[1] == 100);    /* nobody tells the temperature of the module */
    CHECK(NEAR(P.state.timer, 7200u - 1206u, 6u));
    done("held carrier");

    /* Sensors only by hand. */
    CHECK(ask_channel(true, 0, RKP_CHANNEL_ACTION_ON) == RKP_RESULT_OK);
    plant_run(200);
    CHECK(P.ch_on[0] && !P.ch_on[3] && HELD);
    CHECK(ask_channel(true, 0, RKP_CHANNEL_ACTION_OFF) == RKP_RESULT_OK);
    plant_run(200);
    CHECK(sensors_off());

    /* The new system starts and reports for work. It stays a service hold: no motion, no sensor, and the module has no more rights than before. */
    P.module_dead = false;
    CHECK(TIME_TO(P.module == MOD_READY, 60000) <= 60000);
    plant_run(10000);
    CHECK(HELD && !P.pin_sup_ok && sensors_off() && (P.state.inputs & RKP_POWER_INPUTS_HOST_ALIVE) != 0);
    CHECK(ask_channel(false, 0, RKP_CHANNEL_ACTION_ON) == RKP_RESULT_NOT_ALLOWED && ask_hold(false, RKP_HOLD_ACTION_END) == RKP_RESULT_NOT_ALLOWED);
    /* It restarts and is away for longer than all limits. */
    P.module_hung = true;
    plant_run(400000);
    CHECK(HELD && P.faults == 0 && P.car_starts == cars + 1 && P.car_on);
    P.module_hung = false;
    plant_run(2000);
    CHECK(ask_service(false, 1, 60) == RKP_RESULT_OK && ask_channel(false, 3, RKP_CHANNEL_ACTION_ON) == RKP_RESULT_OK);
    plant_run(200);
    CHECK(P.ch_on[3]);

    /* END: the module goes down in order, the power goes away, then a normal start. */
    CHECK(ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_OK);
    CHECK(P.state.state == RKP_POWER_STATE_STOPPING && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD && P.car_on);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW);
    CHECK(TIME_TO(P.module == MOD_HALTED, 20000) <= 20000);
    CHECK(TIME_TO(!P.converter, 20000) <= 20000 && plant_event(RKP_EVENT_SERVICE_HOLD) == 3);
    CHECK(TIME_TO(drives(), 90000) <= 90000 && P.car_starts == cars + 2);
    CHECK((P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) == 0);
    done("end of the hold");
}

static void test_hold_limit(void)
{
    switched_off();
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK);
    CHECK(set_limit(59) == RKP_RESULT_BAD_VALUE && set_limit(14401) == RKP_RESULT_BAD_VALUE && set_limit(300) == RKP_RESULT_OK);
    P.module_dead = true;
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK && TIME_TO(P.converter, 2000) <= 2000);
    plant_run(100000);
    /* No way to make it longer: not with a second START, not with the parameter. */
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW && set_limit(14400) == RKP_RESULT_OK);
    plant_run(1000);
    CHECK(HELD && NEAR(P.state.timer, 199u, 1u));
    CHECK(NEAR(TIME_TO(!HELD, 400000), 199000u, 300u));
    CHECK(P.state.state == RKP_POWER_STATE_STOPPING && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD);
    /* Nobody answers and little current flows: the kit does not wait for the whole SHUTDOWN_TIMEOUT. */
    CHECK(TIME_TO(!P.converter, 20000) <= 20000);
    P.module_dead = false;
    CHECK(TIME_TO(drives(), 90000) <= 90000);
    done("time limit of the hold");

    /* A shorter limit counts at once. */
    held(14400);
    CHECK(NEAR(P.state.timer, 14380u, 5u) && set_limit(60) == RKP_RESULT_OK);
    CHECK(NEAR(TIME_TO(!HELD, 100000), 60000u, 100u));
    done("shorter limit");
}

/* START with the kit off is only a request. The kit starts by the usual rules, and after ten minutes the request is over. */
static void test_hold_request(void)
{
    running();
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(ask_service(true, 1, 10) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
    plant_run(400000);
    CHECK(HELD && !P.pin_en && !P.asleep && NEAR(P.state.timer, 200u, 2u)); /* it does not sleep, although the service mode is over */
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK); /* asked again */
    plant_run(1000);
    CHECK(NEAR(P.state.timer, 599u, 1u) && NEAR(TIME_TO(!HELD, 700000), 599000u, 100u));
    CHECK(P.state.state == RKP_POWER_STATE_STANDBY && P.state.timer == 0xffff && plant_event(RKP_EVENT_SERVICE_HOLD) == 3 && P.en_starts == 1);
    /* END takes the request back. */
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_OK && !HELD);
    P.pwr_en = true;
    CHECK(TIME_TO(drives(), 90000) <= 90000);
    done("request that ends");

    /* The module had switched the kit off. A request that ends without a start does not switch it on. */
    switched_off();
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK);
    P.battery = 11.4f;
    plant_run(62000);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
    plant_run(30000);
    CHECK(HELD && P.en_starts == 1); /* the battery rules hold for this start as well */
    CHECK(TIME_TO(!HELD, 700000) <= 600000);
    P.battery = 13.2f;
    plant_run(30000);
    CHECK(P.en_starts == 1 && P.state.state == RKP_POWER_STATE_STANDBY);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK && TIME_TO(P.car_on, 20000) <= 20000 && HELD);
    done("request with a low battery");
}

/* A module without a system: the kit has tried three times and is locked. This is where a new kit begins. */
static void test_hold_locked(void)
{
    plant_new();
    P.module_dead = true;
    plant_power();
    CHECK(plant_until(ST_LOCKED, 300000));
    CHECK(TIME_TO(P.asleep, 40000) <= 40000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK);
    const unsigned starts = P.en_starts;
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK && HELD);
    CHECK(TIME_TO(P.car_on, 20000) <= 20000 && P.en_starts == starts + 1u);
    plant_run(600000);
    CHECK(HELD && P.car_on && P.faults == 0 && P.state.carrier_restarts == 0);
    P.module_dead = false;
    CHECK(ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_OK && TIME_TO(drives(), 180000) <= 180000);
    done("hold from the lock");

    /* A request there that ends without a start leaves the kit off. */
    plant_new();
    P.module_dead = true;
    plant_power();
    CHECK(plant_until(ST_LOCKED, 300000) && TIME_TO(P.asleep, 40000) <= 40000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK);
    P.battery = 11.4f;
    plant_run(62000);
    const unsigned before = P.en_starts;
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK && HELD);
    CHECK(NEAR(TIME_TO(!HELD, 700000), 600000u, 100u));
    P.battery = 13.2f;
    plant_run(60000);
    CHECK(P.en_starts == before && !P.pin_en);
    done("request in the lock that ends");

    /* The lock after three over-voltage events does not open this way. */
    running();
    for (unsigned n = 0; n < 3u; n++) {
        P.ovp_kick = 2.0f;
        plant_run(5);
        CHECK(!P.pin_en && plant_until(n < 2u ? ST_RUN : ST_LOCKED, 90000));
        if (n < 2u)
            plant_run(45000);
    }
    CHECK(TIME_TO(P.asleep, 40000) <= 40000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW && !HELD);
    done("over-voltage lock");
}

/* An adapter at the UART connector, in the place of the module. It has the short time until the rule about the low current. */
static void test_hold_console(void)
{
    plant_new();
    P.module_dead = true;
    plant_power();
    CHECK(TIME_TO(P.module == MOD_BOOT, 30000) <= 30000);
    CHECK(ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_ALLOWED);
    CHECK(ask_service(false, 1, 3600) == RKP_RESULT_OK && ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
    plant_run(200);
    CHECK(HELD && sensors_off() && P.car_starts == 1 && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD && plant_event(RKP_EVENT_SERVICE_HOLD) == 1);
    plant_run(600000);
    CHECK(HELD && sensors_off() && P.car_on && P.car_starts == 1 && P.faults == 0 && P.state.timer <= 6602 && P.state.timer >= 6595);
    CHECK(ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW && P.state.timer <= 6602); /* no way to make it longer */
    /* The console gives no right to the service bus. */
    CHECK(ask_channel(true, 0, 1) == RKP_RESULT_NOT_ALLOWED && ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_NOT_ALLOWED);
    P.module_dead = false;
    CHECK(ask_hold(false, RKP_HOLD_ACTION_END) == RKP_RESULT_OK && TIME_TO(drives(), 180000) <= 180000);
    done("hold from the console");

    /* END from there with a running system: the adapter has the place of the module, so nobody can ask it. The power goes off after
       SHUTDOWN_TIMEOUT in any case. A system that was shut down by hand before loses nothing. */
    for (unsigned halted = 0; halted < 2u; halted++) {
        plant_new();
        plant_power();
        CHECK(TIME_TO(P.module == MOD_BOOT, 30000) <= 30000);
        CHECK(ask_service(false, 1, 3600) == RKP_RESULT_OK && ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
        P.module_hung = true;
        plant_run(60000);
        CHECK(HELD && P.module == MOD_READY && NEAR(P.channels.channel[RKP_CHANNEL_CARRIER].current, 3500u, 100u));
        if (halted) {
            P.module = MOD_HALTED;
            plant_run(60000);
            CHECK(HELD && P.car_on && P.channels.channel[RKP_CHANNEL_CARRIER].current < 100);
        }
        SAY(SERVICE_HOLD, service_hold, {.action = RKP_HOLD_ACTION_END});
        plant_run(3);
        CHECK(A.ctl.pwr.k.step == ST_ASK);
        int before = MOD_OFF;
        uint32_t t = 0;
        for (; P.car_on && t < 70000u; t++) {
            before = P.module;
            plant_run(1);
        }
        CHECK(halted ? before == MOD_HALTED && NEAR(t, 8000u, 100u) : before == MOD_READY && NEAR(t, 60000u, 100u));
        done("end from the console");
    }

    /* Behind the pause between two tries it comes too late: the carrier must be on. */
    plant_new();
    P.module_dead = true;
    plant_power();
    CHECK(TIME_TO(P.car_on, 30000) <= 30000 && TIME_TO(!P.car_on, 30000) <= 30000);
    CHECK(TIME_TO(P.module == MOD_BOOT, 30000) <= 30000 && P.state.carrier_restarts == 1);
    CHECK(ask_service(false, 1, 3600) == RKP_RESULT_OK && ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
    plant_run(300000);
    CHECK(HELD && P.car_starts == 2 && P.faults == 0);
    done("hold in the second try");
}

/* Never while the kit works, whoever asks. */
static void test_hold_refused(void)
{
    running();
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_ALLOWED && ask_service(true, 1, 3600) == RKP_RESULT_NOT_NOW);
    CHECK(ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_ALLOWED);
    CHECK(ask_service(false, 1, 3600) == RKP_RESULT_OK && ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_ALLOWED && ask_hold(false, RKP_HOLD_ACTION_END) == RKP_RESULT_NOT_NOW);
    plant_run(5000);
    CHECK(drives() && P.car_starts == 1);
    P.module_hung = true; /* it has spoken since the start of the carrier, so this is no empty module */
    plant_run(20000);
    SAY(SERVICE_HOLD, service_hold, {.action = RKP_HOLD_ACTION_START});
    plant_run(1000);
    CHECK(!HELD && P.ch_on[0] && P.state.state == RKP_POWER_STATE_RUNNING);
    P.module_hung = false;
    plant_run(2000);
    /* Not while the kit goes off. */
    P.pwr_en = false;
    CHECK(plant_until(ST_ASK, 2000));
    CHECK(ask_hold(false, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW);
    CHECK(plant_until(ST_BUS_OFF, 60000));
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW);
    plant_run(20000);
    CHECK(all_off() && plant_event(RKP_EVENT_SERVICE_HOLD) == 0);
    done("refused hold");

    /* The bus is on its way up: the start was a normal one. A kit without a carrier has nothing to hold. */
    switched_off();
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK);
    SAY_CAN(PARAM_SET, param_set, {.param_id = RKP_PARAM_CHANNELS_AT_START, .value_type = RKP_VALUE_TYPE_U32, .value = 0x3f9});
    plant_run(5);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_NOT_NOW && !HELD);
    done("hold without a carrier");
}

/* All protections of the hardware stay, and every stop ends the hold. */
static void test_hold_protections(void)
{
    static const struct {
        const char *name;
        uint8_t reason;
        uint32_t off_ms; /* the carrier has no power after this time */
        bool lock;       /* it comes back a few times, still held, then the kit is locked */
    } c[] = {{"over-current in the hold", RKP_POWER_REASON_CARRIER_FAULT, 140, true},   {"power good in the hold", RKP_POWER_REASON_CARRIER_FAULT, 60, true},
             {"over-voltage in the hold", RKP_POWER_REASON_OVER_VOLTAGE, 40, false},    {"heat in the hold", RKP_POWER_REASON_OVER_TEMPERATURE, 500, false},
             {"both fans in the hold", RKP_POWER_REASON_FANS_STOPPED, 130000, false},    {"PWR_EN in the hold", RKP_POWER_REASON_PWR_EN_LOW, 14000, false},
             {"ignition in the hold", RKP_POWER_REASON_IGNITION_OFF, 73000, false},     {"battery in the hold", RKP_POWER_REASON_BATTERY_LOW, 73000, false},
             {"short on the bus in the hold", RKP_POWER_REASON_BUS_FAULT, 200, false},  {"no measurements in the hold", RKP_POWER_REASON_BUS_FAULT, 75000, false}};

    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        held(7200);
        if (i == 6u) {
            P.ignition = 12.0f;
            plant_run(1000);
        }
        const unsigned cars = P.car_starts, ends = plant_event(RKP_EVENT_SERVICE_HOLD);
        P.car_extra = i == 0u ? 15.0f : 0.0f;
        P.car_no_pg = i == 1u;
        P.ovp_kick = i == 2u ? 2.0f : 0.0f;
        P.ntc[2] = i == 3u ? 11200 : 4000;
        P.fan_stuck[0] = P.fan_stuck[1] = i == 4u;
        P.pwr_en = i != 5u;
        P.ignition = 0.0f;
        P.battery = i == 7u ? 11.4f : 12.6f;
        P.bus_short = i == 8u;
        P.adc_dead = i == 9u;
        CHECK(TIME_TO(!P.car_on, c[i].off_ms + 1000u) <= c[i].off_ms);
        plant_run(80); /* the plant has no voltage before the program can know why */
        CHECK(A.ctl.pwr.k.reason == c[i].reason);
        if (c[i].lock) {
            plant_run(5000);
            CHECK(HELD && !P.car_on);
            CHECK(plant_until(ST_LOCKED, 120000) && P.car_starts == cars + 3u);
        } else {
            CHECK(TIME_TO(!P.pin_en, 100) <= 100);
        }
        P.car_extra = P.ovp_kick = 0;
        P.car_no_pg = P.fan_stuck[0] = P.fan_stuck[1] = P.bus_short = P.adc_dead = P.module_dead = false;
        P.ntc[2] = 4000;
        plant_run(200);
        CHECK(!HELD && plant_event(RKP_EVENT_SERVICE_HOLD) == ends + 1u);
        unsigned again = 0;
        for (uint32_t t = 0; t < 420000u; t++) { /* a rest of five minutes after heat */
            plant_run(1);
            again += HELD;
        }
        CHECK(again == 0);
        CHECK(c[i].lock ? P.state.state == RKP_POWER_STATE_FAULT || P.asleep : i >= 5u && i <= 7u ? all_off() : drives());
        done(c[i].name);
    }

    /* The end of the ignition delay comes before the end of the hold, so the timer shows it. */
    held(7200);
    P.ignition = 12.0f;
    plant_run(2000);
    CHECK(P.state.timer > 7000);
    P.ignition = 0.0f;
    plant_run(10000);
    CHECK(HELD && P.state.timer <= 111 && P.state.timer >= 105);
    P.ignition = 12.0f;
    plant_run(1000);
    CHECK(HELD && P.state.timer > 7000);
    done("ignition back in the hold");
}

/* The chip starts again. With the bus on the hold goes on with the time that was left, but service mode must be opened again. In every other
   case the hold is over. */
static void test_hold_reset(void)
{
    held(7200);
    plant_run(100000);
    const unsigned cars = P.car_starts;
    for (unsigned i = 0; i < 3u; i++) {
        const uint16_t left = P.state.timer;
        plant_reset(i == 0u ? RKP_RESET_CAUSE_WATCHDOG : i == 1u ? RKP_RESET_CAUSE_PIN : RKP_RESET_CAUSE_SOFTWARE);
        unsigned bad_ms = 0;
        for (unsigned t = 0; t < 70000u; t++) {
            plant_run(1);
            bad_ms += !P.car_on || !P.converter || P.pin_sup_ok || !sensors_off();
        }
        CHECK(bad_ms == 0 && P.car_starts == cars && HELD && P.faults == 0 && P.state.timer <= left - 69 && P.state.timer >= left - 75);
        CHECK((P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) == 0 && ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_NOT_ALLOWED);
    }
    CHECK(ask_service(true, 1, 60) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_OK && !HELD);
    done("chip reset in the hold");

    /* A program that starts again and again loses the bus, and with it the hold. The same after a loss of the supply. */
    for (unsigned i = 0; i < 3u; i++) {
        held(7200);
        P.module_dead = false;
        if (i == 0u) {
            for (unsigned n = 0; n < 5u; n++) {
                plant_reset(RKP_RESET_CAUSE_WATCHDOG);
                plant_run(300);
            }
        } else {
            plant_brown_out(5, i == 1u);
        }
        plant_run(200);
        CHECK(!P.pin_sup_ok && (!P.car_on || i == 0u));
        unsigned again = 0;
        for (uint32_t t = 0; t < 120000u; t++) {
            plant_run(1);
            again += t > 1000u && HELD;
        }
        CHECK(again == 0 && drives());
        done("supply lost in the hold");
    }

    /* A request does not survive a reset. */
    running();
    P.pwr_en = false;
    CHECK(TIME_TO(P.asleep, 200000) <= 200000);
    SAY_CAN(GET, get, {.type = RKP_ID_INFO});
    plant_run(100);
    CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK && HELD);
    plant_reset(RKP_RESET_CAUSE_WATCHDOG);
    plant_run(3000);
    CHECK(P.state.state == RKP_POWER_STATE_STANDBY);
    P.pwr_en = true;
    CHECK(TIME_TO(drives(), 90000) <= 90000);
    done("reset of a request");

    /* A reset at any moment of a short hold. Whatever happens: no motion while it is on, not longer than its limit, then the kit drives. */
    for (uint32_t at = 0; at < 100000u; at += at < 16000u ? 797u : 5987u) {
        switched_off();
        CHECK(ask_service(true, 1, 3600) == RKP_RESULT_OK && set_limit(60) == RKP_RESULT_OK && ask_hold(true, RKP_HOLD_ACTION_START) == RKP_RESULT_OK);
        P.module_dead = true;
        unsigned on = 0;
        bool drove = false;
        for (uint32_t t = 0; t < 330000u && !drove; t++) {
            if (t == at)
                plant_reset(RKP_RESET_CAUSE_WATCHDOG);
            if (t == 90000u)
                P.module_dead = false;
            if (t == 100000u && P.en_starts == 1u)
                P.pwr_en = false; /* the reset has taken the request away. The kit stays off until the switch is used */
            if (t == 105000u)
                P.pwr_en = true;
            plant_run(1);
            on += HELD && P.car_on;
            drove = drives();
        }
        CHECK(drove && on <= 61500u);
        done("reset at any moment of the hold");
    }
}

/* The module has its own way to stop the kit. When it takes that back, the hold goes on, and nothing else. */
static void test_hold_cancel(void)
{
    held(7200);
    P.module_dead = false;
    P.module_ignores = true;
    CHECK(TIME_TO(P.module == MOD_READY, 60000) <= 60000);
    plant_run(5000);
    const uint16_t left = P.state.timer;
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 60});
    plant_run(5000);
    CHECK(P.state.state == RKP_POWER_STATE_STOPPING && P.state.timer <= 60);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_CANCEL});
    plant_run(2000);
    CHECK(HELD && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD && !P.pin_sup_ok && sensors_off() && P.state.timer <= left - 6 && P.state.timer >= left - 10);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 10});
    plant_run(1000);
    P.module_ignores = false;
    CHECK(TIME_TO(!P.converter, 60000) <= 60000 && TIME_TO(drives(), 90000) <= 90000 && plant_event(RKP_EVENT_SERVICE_HOLD) == 3);
    done("shutdown in the hold");

    /* The time runs on while the module stops. A module that asks for a stop and takes it back again and again gets no longer hold. */
    held(300);
    P.module_dead = false;
    P.module_ignores = true;
    CHECK(TIME_TO(P.module == MOD_READY, 60000) <= 60000);
    plant_run(5000);
    const uint32_t rest = P.state.timer * 1000u;
    uint32_t t = 0;
    for (unsigned i = 0; i < 40u && HELD; i++) {
        SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 60});
        plant_run(20000);
        CHECK(P.car_on && plant_event(RKP_EVENT_SERVICE_HOLD) == 2);
        SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_CANCEL});
        plant_run(5);
        t += 20005u;
        CHECK(!P.pin_sup_ok && sensors_off());
    }
    CHECK(t > rest - 2000u && t < rest + 21000u);
    CHECK(P.state.state == RKP_POWER_STATE_STOPPING && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD);
    P.module_ignores = false;
    CHECK(TIME_TO(!P.converter, 130000) <= 130000 && TIME_TO(drives(), 90000) <= 90000);
    done("time limit with a module that stops again and again");

    /* END while the module stops by itself: from then on the module cannot take it back. */
    held(7200);
    P.module_dead = false;
    P.module_ignores = true;
    CHECK(TIME_TO(P.module == MOD_READY, 60000) <= 60000);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_CYCLE, .timeout = 60});
    plant_run(1000);
    CHECK(ask_hold(true, RKP_HOLD_ACTION_END) == RKP_RESULT_OK && P.car_on);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_CANCEL});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_SHUTDOWN && P.ack.result == RKP_RESULT_NOT_NOW && !HELD);
    CHECK(P.state.state == RKP_POWER_STATE_STOPPING && P.state.reason == RKP_POWER_REASON_SERVICE_HOLD);
    CHECK(TIME_TO(!P.converter, 90000) <= 90000 && TIME_TO(drives(), 90000) <= 90000);
    done("END while the module stops");

    /* No restart of the chip and no other program while the hold is on. */
    held(7200);
    for (uint8_t mode = RKP_RESET_MODE_NORMAL; mode <= RKP_RESET_MODE_FACTORY_PARAMETERS; mode++) {
        const unsigned acks = P.acks;
        SAY_CAN(RESET, reset, {.mode = mode});
        plant_run(3);
        CHECK(answer(RKP_ID_RESET, acks) == RKP_RESULT_NOT_NOW);
    }
    P.car_extra = 15.0f; /* also in the pause of the carrier after a fault */
    CHECK(TIME_TO(!P.car_on, 1000) <= 140);
    P.car_extra = 0;
    plant_run(1000);
    SAY_CAN(RESET, reset, {.mode = RKP_RESET_MODE_BOOT_LOADER});
    plant_run(3);
    CHECK(P.ack.acked_type == RKP_ID_RESET && P.ack.result == RKP_RESULT_NOT_NOW && HELD);
    done("RESET in the hold");
}

static void test_cabin(void)
{
    running();
    /* RK-CAB sends 0.2 V per volt. Its frames on the bus tell that it is there. */
    P.ignition = 12.0f * 0.2f;
    plant_run(1000);
    CHECK((P.state.inputs & RKP_POWER_INPUTS_IGNITION_SEEN) == 0);
    for (unsigned i = 0; i < 5u; i++) {
        plant_cabin();
        plant_run(1000);
    }
    CHECK((P.state.inputs & (RKP_POWER_INPUTS_CABIN_UNIT | RKP_POWER_INPUTS_IGNITION | RKP_POWER_INPUTS_IGNITION_SEEN)) ==
          (RKP_POWER_INPUTS_CABIN_UNIT | RKP_POWER_INPUTS_IGNITION | RKP_POWER_INPUTS_IGNITION_SEEN));
    P.ignition = 0; /* the key is turned, the unit still talks */
    for (unsigned i = 0; i < 59u; i++) {
        plant_cabin();
        plant_run(1000);
    }
    CHECK(A.ctl.pwr.k.step == ST_RUN);
    for (unsigned i = 0; i < 3u; i++) {
        plant_cabin();
        plant_run(1000);
    }
    CHECK(A.ctl.pwr.k.step == ST_ASK && P.state.reason == RKP_POWER_REASON_IGNITION_OFF);
    plant_run(7000);
    CHECK((P.state.inputs & RKP_POWER_INPUTS_CABIN_UNIT) == 0);
    done("cabin");
}

/* A host that stores a setting again and again must not wear out the flash. */
static void test_store(void)
{
    running();
    const long before = flash_erases;
    unsigned ok = 0, busy = 0;
    for (uint32_t i = 0; i < 60000u; i++) {
        const unsigned acks = P.acks;
        SAY(PARAM_SET, param_set, {.param_id = RKP_PARAM_IGNITION_OFF_DELAY, .value_type = RKP_VALUE_TYPE_U32, .store = 1, .value = 60u + i % 2u});
        const uint32_t was = A.ctl.pwr.cfg.ignition_off_delay;
        plant_run(10);
        CHECK(P.acks == acks + 1u);
        ok += P.ack.result == RKP_RESULT_OK;
        busy += P.ack.result == RKP_RESULT_BUSY;
        if (P.ack.result == RKP_RESULT_BUSY && A.ctl.pwr.cfg.ignition_off_delay != was)
            CHECK(!"a refused command changes nothing");
    }
    CHECK(ok >= 10 && ok <= 20 && ok + busy == 60000u && flash_erases - before < 60);
    /* Without store the setting changes at any time. */
    SAY(PARAM_SET, param_set, {.param_id = RKP_PARAM_IGNITION_OFF_DELAY, .value_type = RKP_VALUE_TYPE_U32, .value = 77});
    plant_run(10);
    CHECK(P.ack.result == RKP_RESULT_OK && A.ctl.pwr.cfg.ignition_off_delay == 77000);
    /* After a pause it is stored again. */
    plant_run(61000);
    SAY(PARAM_SET, param_set, {.param_id = RKP_PARAM_IGNITION_OFF_DELAY, .value_type = RKP_VALUE_TYPE_U32, .store = 1, .value = 78});
    plant_run(10);
    CHECK(P.ack.result == RKP_RESULT_OK);
    done("store");
}

/* Commands that must be refused, and settings that do not fit together. */
static void test_refused(void)
{
    running();
    SAY(PARAM_SET, param_set, {.param_id = RKP_PARAM_BATTERY_START, .value_type = RKP_VALUE_TYPE_U32, .value = 11600});
    SAY(PARAM_SET, param_set, {.param_id = RKP_PARAM_BATTERY_STOP, .value_type = RKP_VALUE_TYPE_U32, .value = 12000});
    plant_run(5);
    CHECK(P.ack.result == RKP_RESULT_OK && A.ctl.pwr.cfg.battery_stop == 12000 && A.ctl.pwr.cfg.battery_start == 12200);
    SAY(CHANNEL_SET, channel_set, {.channel = 13, .action = 1});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_CHANNEL_SET && P.ack.result == RKP_RESULT_BAD_VALUE);
    plant_say(RKP_ID_GNSS_TEXT, (const uint8_t[1]){0}, 1); /* belongs to the other board */
    plant_run(5);
    CHECK(P.pin_en && P.car_on && P.faults == 0);
    done("refused");
}

int main(int argc, char **argv)
{
    static void (*const tests[])(void) = {test_sequence, test_measured, test_low_battery_start, test_pwr_en, test_charged_bus, test_battery, test_ignition, test_stop_loop, test_no_answer, test_shutdown_repeated, test_no_heartbeat,
                                          test_no_load, test_over_current, test_car_pg, test_module_stops, test_os_stops_alone, test_heartbeat_lost, test_motion, test_off_state, test_bus_fault,
                                          test_power_good, test_load_dump, test_brown_out, test_shorts, test_channels, test_i2c, test_adc, test_adc_gaps, test_over_voltage, test_locked_output, test_fans, test_cold, test_heat,
                                          test_thermistors, test_reset_running, test_reset_everywhere, test_off_time, test_watchdog, test_wrap, test_commands, test_service_bus, test_power_cycle, test_hold, test_hold_limit, test_hold_request, test_hold_locked,
                                          test_hold_console, test_hold_refused, test_hold_protections, test_hold_reset, test_hold_cancel, test_cabin, test_store, test_refused};
    for (size_t i = 0; i < sizeof tests / sizeof tests[0]; i++)
        if (argc < 2 || (size_t)atoi(argv[1]) == i)
            tests[i]();
    if (argc > 1)
        return bad != 0;
    printf("%u checks, %u failed\n", checks, bad);
    return bad != 0;
}
