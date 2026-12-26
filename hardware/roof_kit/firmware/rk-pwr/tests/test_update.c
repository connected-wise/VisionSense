/* SPDX-License-Identifier: Apache-2.0 */
/* Boot loader and update: the three slots, the download over the link, power cuts at every step, the way back, the recovery mode. */
#include <stdio.h>
#include <string.h>

#include "check.h"
#include "ed25519.h"
#include "plant.h"
#include "recover.h"
#include "rk_crc32.h"
#include "vectors.h"

#define FW_AT(addr) (&F[(addr) - 0x08000000u])
static uint8_t program[SLOT_IMAGE_MAX];

/* The same bytes as program() in make_vectors.py. */
static uint32_t image(unsigned version, uint32_t start)
{
    const uint32_t size = test_program[version].size;
    uint32_t x = version;

    memset(program, 0xff, sizeof program);
    for (uint32_t i = 0; i < size; i++) {
        x = x * 1103515245u + 12345u;
        program[i] = (uint8_t)(x >> 16);
    }
    const uint32_t v[2] = {0x20002000u, start + 0x321u}, info[7] = {0x57464b52u, 2u | version << 16, 0, version, 0, size, start};
    memcpy(program, v, sizeof v);
    memcpy(&program[0x200], info, sizeof info);
    return size;
}

static void put(uint32_t slot, unsigned version)
{
    slot_trailer_t t;
    const uint32_t size = image(version, SLOT_RUN_ADDR);

    memset(FW_AT(slot), 0xff, SLOT_SIZE);
    memcpy(FW_AT(slot), program, size);
    slot_trailer_fill(&t, RKP_BOARD_PWR, size, rk_crc32(0, program, size), test_program[version].sha256, test_program[version].signature);
    memcpy(FW_AT(slot + SLOT_IMAGE_MAX), &t, sizeof t);
}
static unsigned version_in(uint32_t slot)
{
    slot_trailer_t t;
    const slots_t s = {.flash = &flash_model, .board = RKP_BOARD_PWR, .alive = NULL};
    return slot_trailer(&s, slot, &t) ? *FW_AT(slot + 0x206u) : 0u;
}
/* Whole and equal to the original. */
static bool holds(uint32_t slot, unsigned version)
{
    const uint32_t size = image(version, SLOT_RUN_ADDR);
    return version_in(slot) == version && memcmp(FW_AT(slot), program, size) == 0;
}

static unsigned alive_calls;
static void alive(void) { alive_calls++; }
static slots_t slots(void) { return (slots_t){.flash = &flash_model, .board = RKP_BOARD_PWR, .public_key = test_public_key, .alive = alive, .fast = alive}; }
static boot_go_t boot(void)
{
    slots_t s = slots();
    return boot_decide(&s);
}
static boot_record_t record(void)
{
    rk_store_t st;
    boot_record_t r;
    boot_record_load(&flash_model, &st, &r);
    return r;
}

/* ------------------------------------------------------------------ download without a link */
static rkp_fw_begin_t begin_for(unsigned version)
{
    rkp_fw_begin_t b = {.target = RKP_BOARD_PWR, .image_size = test_program[version].size};
    memcpy(b.sha256, test_program[version].sha256, 32);
    memcpy(b.signature, test_program[version].signature, 64);
    return b;
}
static void settle(update_t *u, uint32_t now)
{
    for (unsigned i = 0; i < 400u && (u->state == RKP_FW_STATE_ERASING || u->state == RKP_FW_STATE_VERIFYING); i++)
        update_poll(u, now);
}
static uint8_t send_all(update_t *u, uint32_t size, uint32_t piece)
{
    rkp_fw_data_t d;
    for (uint32_t at = 0; at < size; at += piece) {
        d.offset = at;
        d.data_len = (uint8_t)(size - at < piece ? size - at : piece);
        memcpy(d.data, &program[at], d.data_len);
        const uint8_t r = update_data(u, &d, 0);
        if (r != RKP_RESULT_OK)
            return r;
    }
    return RKP_RESULT_OK;
}
static bool allow_older; /* service mode is on */
static void download(update_t *u, unsigned version, bool backup)
{
    const slots_t s = slots();
    const rkp_fw_begin_t b = begin_for(version);
    const rkp_fw_end_t e = {.action = RKP_FW_ACTION_VERIFY_AND_USE};

    update_init(u, &s, backup);
    (void)image(version, SLOT_RUN_ADDR);
    (void)update_begin(u, &b, allow_older, 0);
    settle(u, 0);
    (void)send_all(u, test_program[version].size, 128);
    (void)update_end(u, &e, 0);
    settle(u, 0);
}

static void test_normal(void)
{
    update_t u;

    flash_erase_all();
    CHECK(boot() == BOOT_GO_RECOVERY);
    put(SLOT_RUN_ADDR, 1);
    CHECK(boot() == BOOT_GO_RUN && boot() == BOOT_GO_RUN);
    CHECK(record().state == BOOT_IDLE && record().tries == 0);
    /* Written over SWD, without a trailer. */
    memset(FW_AT(SLOT_RUN_ADDR + SLOT_IMAGE_MAX), 0xff, SLOT_PAGE);
    CHECK(boot() == BOOT_GO_BARE);
    F[SLOT_RUN_ADDR - 0x08000000u + 0x204u] = RKP_BOARD_NAV;
    CHECK(boot() == BOOT_GO_RECOVERY);

    flash_erase_all();
    put(SLOT_RUN_ADDR, 1);
    download(&u, 2, true);
    CHECK(u.state == RKP_FW_STATE_READY && u.error == RKP_FW_ERROR_NONE);
    CHECK(holds(SLOT_RUN_ADDR, 1) && holds(SLOT_NEW_ADDR, 2) && holds(SLOT_OLD_ADDR, 1));
    CHECK(boot() == BOOT_GO_RUN); /* nothing happens without update_install */
    CHECK(update_install(&u));
    CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 2) && record().tries == 1);
    CHECK(boot_confirm(&flash_model) && record().state == BOOT_IDLE && record().result == BOOT_CONFIRMED && record().updates == 1);
    CHECK(boot() == BOOT_GO_RUN && holds(SLOT_RUN_ADDR, 2) && holds(SLOT_OLD_ADDR, 1));
    CHECK(boot_confirm(&flash_model) && record().updates == 1); /* a second time changes nothing */

    /* The next one is never confirmed: three starts, then the old one. */
    download(&u, 3, true);
    CHECK(update_install(&u) && holds(SLOT_OLD_ADDR, 2));
    for (unsigned i = 0; i < BOOT_TRIES; i++)
        CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 3));
    CHECK(boot() == BOOT_GO_PREVIOUS && holds(SLOT_RUN_ADDR, 2) && record().result == BOOT_REVERTED);
    CHECK(boot() == BOOT_GO_RUN);

    /* A damaged program is replaced by the last good one. */
    F[SLOT_RUN_ADDR - 0x08000000u + 3000u] ^= 4u;
    CHECK(boot() == BOOT_GO_PREVIOUS && holds(SLOT_RUN_ADDR, 2));
    /* RUN and OLD damaged: the download slot is left. */
    F[SLOT_RUN_ADDR - 0x08000000u + 3000u] ^= 4u;
    F[SLOT_OLD_ADDR - 0x08000000u + 3000u] ^= 4u;
    CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 3));

    /* The first program came over SWD without a trailer, so there is no copy of it in OLD. The update fails three times. */
    flash_erase_all();
    put(SLOT_RUN_ADDR, 1);
    memset(FW_AT(SLOT_RUN_ADDR + SLOT_IMAGE_MAX), 0xff, SLOT_PAGE);
    CHECK(boot() == BOOT_GO_BARE);
    download(&u, 2, true);
    CHECK(u.state == RKP_FW_STATE_READY && update_install(&u));
    for (unsigned i = 0; i < BOOT_TRIES; i++)
        CHECK(boot() == BOOT_GO_TRIAL);
    CHECK(boot() == BOOT_GO_RUN && holds(SLOT_RUN_ADDR, 2) && record().state == BOOT_IDLE && record().result == BOOT_NO_WAY_BACK);
    CHECK(boot() == BOOT_GO_RUN);
    download(&u, 3, true); /* a better one is still welcome */
    CHECK(u.state == RKP_FW_STATE_READY && update_install(&u) && boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 3) && holds(SLOT_OLD_ADDR, 2));
    /* OLD is good but cannot be copied now: that is not the end, the next start tries again. */
    CHECK(boot() == BOOT_GO_TRIAL && boot() == BOOT_GO_TRIAL);
    flash_steps_left = 5;
    (void)boot();
    flash_steps_left = -1;
    CHECK(record().state == BOOT_REVERT && boot() == BOOT_GO_PREVIOUS && holds(SLOT_RUN_ADDR, 2));

    /* A program with a good CRC and a wrong signature in the NEW slot never starts. */
    flash_erase_all();
    put(SLOT_NEW_ADDR, 2);
    slot_trailer_t t;
    memcpy(&t, FW_AT(SLOT_NEW_ADDR + SLOT_IMAGE_MAX), sizeof t);
    t.signature[5] ^= 1u;
    slot_trailer_fill(&t, RKP_BOARD_PWR, t.size, t.crc32, test_program[2].sha256, t.signature);
    memcpy(FW_AT(SLOT_NEW_ADDR + SLOT_IMAGE_MAX), &t, sizeof t);
    CHECK(boot() == BOOT_GO_RECOVERY);
    /* The same during an update: the old program stays. */
    put(SLOT_RUN_ADDR, 1);
    rk_store_t st;
    boot_record_t r;
    boot_record_load(&flash_model, &st, &r);
    r = (boot_record_t){.state = BOOT_INSTALL};
    CHECK(boot_record_save(&st, &r));
    CHECK(boot() == BOOT_GO_RUN && holds(SLOT_RUN_ADDR, 1) && record().result == BOOT_REFUSED);
}

static void test_refused(void)
{
    const rkp_fw_end_t use = {.action = RKP_FW_ACTION_VERIFY_AND_USE}, stop = {.action = RKP_FW_ACTION_ABORT};
    const slots_t s = slots();
    rkp_fw_begin_t b;
    rkp_fw_data_t d = {.data_len = 8};
    update_t u;

    flash_erase_all();
    put(SLOT_RUN_ADDR, 1);
    update_init(&u, &s, true);
    CHECK(update_data(&u, &d, 0) == RKP_RESULT_NOT_NOW && update_end(&u, &use, 0) == RKP_RESULT_NOT_NOW && !update_install(&u));
    b = begin_for(2);
    b.target = RKP_BOARD_NAV;
    CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_BAD_VALUE && u.error == RKP_FW_ERROR_WRONG_TARGET);
    b = begin_for(2);
    b.image_size = SLOT_IMAGE_MAX + 1u;
    CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_BAD_VALUE && u.error == RKP_FW_ERROR_TOO_LARGE);
    b.image_size = 100;
    CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_BAD_VALUE);

    /* Wrong pieces, then the right ones with a break of the link in between. */
    b = begin_for(2);
    const uint32_t size = image(2, SLOT_RUN_ADDR);
    CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_OK && update_data(&u, &d, 0) == RKP_RESULT_BUSY);
    settle(&u, 0);
    CHECK(u.state == RKP_FW_STATE_RECEIVING && update_changed(&u) && !update_changed(&u));
    d.offset = 8;
    CHECK(update_data(&u, &d, 0) == RKP_RESULT_BAD_VALUE && update_changed(&u) && update_status(&u).next_offset == 0);
    d.offset = 0;
    d.data_len = 7;
    CHECK(update_data(&u, &d, 0) == RKP_RESULT_BAD_VALUE);
    d.data_len = 0;
    CHECK(update_data(&u, &d, 0) == RKP_RESULT_BAD_VALUE);
    CHECK(send_all(&u, 4096, 64) == RKP_RESULT_OK && update_end(&u, &use, 0) == RKP_RESULT_NOT_NOW);
    CHECK(update_begin(&u, &b, false, 5) == RKP_RESULT_OK && update_status(&u).next_offset == 4096);
    d.offset = 4096;
    for (; d.offset < size; d.offset += d.data_len) {
        d.data_len = (uint8_t)(size - d.offset < 64u ? size - d.offset : 64u);
        memcpy(d.data, &program[d.offset], d.data_len);
        CHECK(update_data(&u, &d, 5) == RKP_RESULT_OK);
    }
    d.offset = size;
    d.data_len = 8;
    CHECK(update_data(&u, &d, 5) == RKP_RESULT_BAD_VALUE); /* behind the end */
    CHECK(update_end(&u, &use, 5) == RKP_RESULT_OK && update_end(&u, &stop, 5) == RKP_RESULT_BUSY && update_begin(&u, &b, false, 5) == RKP_RESULT_BUSY);
    settle(&u, 5);
    CHECK(u.state == RKP_FW_STATE_READY);
    CHECK(update_end(&u, &stop, 5) == RKP_RESULT_OK && u.state == RKP_FW_STATE_IDLE && !update_install(&u));

    /* Timeout. */
    CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_OK);
    settle(&u, 0);
    update_poll(&u, UPDATE_TIMEOUT + 1u);
    CHECK(u.state == RKP_FW_STATE_FAILED && u.error == RKP_FW_ERROR_TIMEOUT);

    /* One wrong bit in the data, in the hash, in the signature. An image for another start address with a good signature. */
    for (unsigned i = 0; i < 4u; i++) {
        static const uint8_t want[4] = {RKP_FW_ERROR_HASH, RKP_FW_ERROR_HASH, RKP_FW_ERROR_SIGNATURE, RKP_FW_ERROR_WRONG_TARGET};
        b = begin_for(2);
        (void)image(2, i == 3u ? 0x08000000u : SLOT_RUN_ADDR);
        if (i == 0u)
            program[5000] ^= 0x10u;
        if (i == 1u)
            b.sha256[31] ^= 1u;
        if (i == 2u)
            b.signature[63] ^= 1u;
        if (i == 3u) {
            memcpy(b.sha256, test_wrong_sha256, 32);
            memcpy(b.signature, test_wrong_signature, 64);
        }
        CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_OK);
        settle(&u, 0);
        CHECK(send_all(&u, size, 128) == RKP_RESULT_OK && update_end(&u, &use, 0) == RKP_RESULT_OK);
        settle(&u, 0);
        CHECK(u.state == RKP_FW_STATE_FAILED && u.error == want[i]);
        CHECK(!update_install(&u) && boot() == BOOT_GO_RUN && holds(SLOT_RUN_ADDR, 1));
    }
    /* A program on trial takes no new one, it still needs the old one. */
    download(&u, 2, true);
    CHECK(update_install(&u) && boot() == BOOT_GO_TRIAL);
    b = begin_for(3);
    update_init(&u, &s, true);
    CHECK(update_begin(&u, &b, false, 0) == RKP_RESULT_NOT_NOW);
}

/* The power goes away after n words or pages, and once more during the repair. The board must always start one of the two programs whole. */
static void test_power_cuts(void)
{
    static uint8_t start[sizeof F], before[sizeof F];
    unsigned cuts = 0, old = 0, fresh = 0;
    update_t u;

    flash_erase_all();
    put(SLOT_RUN_ADDR, 1);
    put(SLOT_OLD_ADDR, 3);
    memcpy(start, F, sizeof F);
    memcpy(before, F, sizeof F);
    for (long n = 0; n < 20000; n += 13) { /* the limit is only for a program that never installs anything */
        memcpy(F, start, sizeof F);
        flash_steps_left = n;
        download(&u, 2, true);
        const bool ready = update_install(&u);
        const bool all = ready && boot() == BOOT_GO_TRIAL && flash_steps_left > 0;
        flash_steps_left = n * 7 % 1500;
        if (!all)
            (void)boot();
        flash_steps_left = -1;
        const boot_go_t go = boot();
        const unsigned v = version_in(SLOT_RUN_ADDR);
        CHECK((go == BOOT_GO_RUN || go == BOOT_GO_TRIAL) && (v == 1 || v == 2) && holds(SLOT_RUN_ADDR, v));
        CHECK(!ready || v == 2);              /* what was accepted gets installed */
        CHECK(v != 2 || holds(SLOT_OLD_ADDR, 1)); /* and the way back exists */
        cuts++;
        *(v == 2 ? &fresh : &old) += 1u;
        if (all)
            break;
    }
    /* The same on the way back. */
    memcpy(F, start, sizeof F);
    download(&u, 2, true);
    CHECK(update_install(&u) && boot() == BOOT_GO_TRIAL && boot() == BOOT_GO_TRIAL && boot() == BOOT_GO_TRIAL);
    memcpy(start, F, sizeof F);
    for (long n = 0; n < 20000; n += 13) {
        memcpy(F, start, sizeof F);
        flash_steps_left = n;
        (void)boot();
        const bool all = flash_steps_left > 0;
        flash_steps_left = n * 5 % 700;
        (void)boot();
        flash_steps_left = -1;
        (void)boot();
        CHECK(holds(SLOT_RUN_ADDR, 1) && boot() == BOOT_GO_RUN);
        cuts++;
        if (all)
            break;
    }
    printf("  %u power cuts, %u ended with the old program, %u with the new one\n", cuts, old, fresh);
    CHECK(old > 20 && fresh > 20 && cuts < 1000); /* both ways came to their end */

    /* Word by word through the first page of the copy. In one place the run slot has half of an information block, without the last part of the
       version. That is no newer program, so the installation must go on. */
    unsigned half = 0;
    memcpy(F, before, sizeof F);
    download(&u, 2, true);
    CHECK(update_install(&u));
    memcpy(start, F, sizeof F);
    for (long n = 0; n < 400; n++) {
        const uint32_t erased[2] = {0xffffffffu, 0xffffffffu};
        memcpy(F, start, sizeof F);
        flash_steps_left = n;
        (void)boot();
        flash_steps_left = -1;
        half += *FW_AT(SLOT_RUN_ADDR + 0x206u) == 2u && memcmp(FW_AT(SLOT_RUN_ADDR + 0x208u), erased, sizeof erased) == 0;
        CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 2) && holds(SLOT_OLD_ADDR, 1));
    }
    CHECK(half == 1);
}

/* An older program is refused, unless service mode was on when its FW_BEGIN came. The ways back never ask for the version. */
static void test_older(void)
{
    static uint8_t start[sizeof F];
    const rkp_fw_end_t use = {.action = RKP_FW_ACTION_VERIFY_AND_USE};
    update_t u;
    rk_store_t st;

    flash_erase_all();
    put(SLOT_RUN_ADDR, 2);
    put(SLOT_OLD_ADDR, 3);
    download(&u, 1, true);
    CHECK(u.state == RKP_FW_STATE_FAILED && u.error == RKP_FW_ERROR_OLDER);
    CHECK(version_in(SLOT_NEW_ADDR) == 0 && holds(SLOT_OLD_ADDR, 3) && !update_install(&u) && boot() == BOOT_GO_RUN && holds(SLOT_RUN_ADDR, 2));
    download(&u, 2, true); /* the same version once more is no step back */
    CHECK(u.state == RKP_FW_STATE_READY);
    /* The last FW_BEGIN counts, also when it only goes on after a break of the link. */
    for (unsigned i = 0; i < 2u; i++) {
        const slots_t s = slots();
        const rkp_fw_begin_t b = begin_for(1);
        update_init(&u, &s, true);
        (void)image(1, SLOT_RUN_ADDR);
        CHECK(update_begin(&u, &b, i == 0u, 0) == RKP_RESULT_OK);
        settle(&u, 0);
        CHECK(update_begin(&u, &b, i != 0u, 0) == RKP_RESULT_OK && send_all(&u, test_program[1].size, 128) == RKP_RESULT_OK && update_end(&u, &use, 0) == RKP_RESULT_OK);
        settle(&u, 0);
        CHECK(i == 0u ? u.state == RKP_FW_STATE_FAILED && u.error == RKP_FW_ERROR_OLDER : u.state == RKP_FW_STATE_READY);
    }

    /* In service mode it goes in. It is on trial like every other one, and the way back leads to the newer one. */
    allow_older = true;
    download(&u, 1, true);
    allow_older = false;
    CHECK(u.state == RKP_FW_STATE_READY && holds(SLOT_OLD_ADDR, 2) && update_install(&u));
    memcpy(start, F, sizeof F);
    for (unsigned i = 0; i < BOOT_TRIES; i++)
        CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 1));
    CHECK(boot() == BOOT_GO_PREVIOUS && holds(SLOT_RUN_ADDR, 2) && record().result == BOOT_REVERTED);
    /* The permission does not get lost with the power in the middle of the installation. */
    bool whole = false;
    for (long n = 0; n < 40000 && !whole; n += 7) {
        memcpy(F, start, sizeof F);
        flash_steps_left = n;
        whole = boot() == BOOT_GO_TRIAL && flash_steps_left > 0;
        flash_steps_left = -1;
        CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 1) && holds(SLOT_OLD_ADDR, 2));
    }
    CHECK(whole);
    CHECK(boot_confirm(&flash_model) && boot() == BOOT_GO_RUN);
    /* And it does not stay for the next one. */
    download(&u, 3, true);
    CHECK(update_install(&u) && record().older_ok == 0 && boot() == BOOT_GO_TRIAL && boot_confirm(&flash_model));
    download(&u, 2, true);
    CHECK(u.error == RKP_FW_ERROR_OLDER);

    /* The boot loader looks once more, whatever the program before it has allowed. */
    for (uint8_t i = 0; i < 2u; i++) {
        boot_record_t r;
        flash_erase_all();
        put(SLOT_RUN_ADDR, 2);
        put(SLOT_NEW_ADDR, 1);
        boot_record_load(&flash_model, &st, &r);
        r = (boot_record_t){.state = BOOT_INSTALL, .older_ok = i};
        CHECK(boot_record_save(&st, &r));
        CHECK(i == 0u ? boot() == BOOT_GO_RUN && holds(SLOT_RUN_ADDR, 2) && record().result == BOOT_REFUSED : boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 1));
    }

    /* A new one that fails goes back to a lower version, and a damaged RUN slot takes what is there. */
    flash_erase_all();
    put(SLOT_RUN_ADDR, 1);
    download(&u, 3, true);
    CHECK(update_install(&u) && boot() == BOOT_GO_TRIAL && boot() == BOOT_GO_TRIAL && boot() == BOOT_GO_TRIAL && boot() == BOOT_GO_PREVIOUS && holds(SLOT_RUN_ADDR, 1));
    flash_erase_all();
    put(SLOT_RUN_ADDR, 3);
    put(SLOT_NEW_ADDR, 1);
    F[SLOT_RUN_ADDR - 0x08000000u + 3000u] ^= 4u;
    CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 1));
}

/* ------------------------------------------------------------------ over the link, with the kit running */
static void send_program(unsigned version)
{
    const uint32_t size = image(version, SLOT_RUN_ADDR);
    const rkp_fw_begin_t b = begin_for(version);
    uint8_t p[RKP_PAYLOAD_MAX];

    plant_say(RKP_ID_FW_BEGIN, p, (size_t)rkp_fw_begin_encode(&b, p, sizeof p));
    for (unsigned i = 0; i < 2000u && P.fw.state != RKP_FW_STATE_RECEIVING; i++)
        plant_run(1);
    while (P.fw.state == RKP_FW_STATE_RECEIVING && A.update.next < size) {
        rkp_fw_data_t d = {.offset = A.update.next};
        d.data_len = (uint8_t)(size - d.offset < 192u ? size - d.offset : 192u);
        memcpy(d.data, &program[d.offset], d.data_len);
        plant_say(RKP_ID_FW_DATA, p, (size_t)rkp_fw_data_encode(&d, p, sizeof p));
        plant_run(3);
    }
    SAY(FW_END, fw_end, {.action = RKP_FW_ACTION_VERIFY_AND_USE});
    for (unsigned i = 0; i < 2000u && P.fw.state != RKP_FW_STATE_READY && P.fw.state != RKP_FW_STATE_FAILED; i++)
        plant_run(1);
}

static void start_kit(void)
{
    plant_new();
    P.loader = true;
    put(SLOT_RUN_ADDR, 1);
    plant_power();
    CHECK(plant_until(ST_RUN, 60000));
    plant_run(45000);
    CHECK(P.module == MOD_READY && P.info.slot == RKP_SLOT_SLOT_RUN);
}

static void test_running_kit(void)
{
    start_kit();
    send_program(2);
    CHECK(P.fw.state == RKP_FW_STATE_READY && P.pin_sup_ok);
    const unsigned cars = P.car_starts, starts = P.en_starts;
    P.start_ms = 1500; /* checking and copying takes the boot loader about this long */
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    unsigned lost = 0, permitted = 0;
    for (unsigned i = 0; i < 7000u; i++) {
        plant_run(1);
        permitted += i >= 2u && P.restarts_update == 0u && P.pin_sup_ok; /* nobody watches the vehicle during the restart */
        lost += P.converter && P.car_on && P.ch_on[0] ? 0u : 1u;
    }
    CHECK(P.restarts_update == 1 && lost == 0 && permitted == 0);
    CHECK(holds(SLOT_RUN_ADDR, 2) && P.info.slot == RKP_SLOT_SLOT_TRIAL && record().state == BOOT_TRIAL);
    CHECK(P.car_on && P.car_starts == cars && P.en_starts <= starts + 1u && P.pin_sup_ok);
    plant_run(31000);
    CHECK(record().state == BOOT_IDLE && record().result == BOOT_CONFIRMED);
    CHECK(P.broken == NULL);
    if (P.broken != NULL)
        printf("  %s at %llu\n", P.broken, (unsigned long long)P.broken_at);

    /* The new program cannot talk to the module: back to the old one, the kit stays on. */
    send_program(3);
    CHECK(P.fw.state == RKP_FW_STATE_READY);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(2000);
    CHECK(holds(SLOT_RUN_ADDR, 3));
    P.module_hung = true;
    for (unsigned i = 0; i < 500000u && version_in(SLOT_RUN_ADDR) != 2u; i++)
        plant_run(1);
    P.module_hung = false;
    plant_run(1000);
    CHECK(holds(SLOT_RUN_ADDR, 2) && record().result != BOOT_CONFIRMED);
    plant_run(60000);
    CHECK(P.info.slot == RKP_SLOT_SLOT_PREVIOUS && P.module == MOD_READY && P.pin_sup_ok);
}

/* The rule about the version, as the module sees it. Only its own service mode counts. */
static void test_older_kit(void)
{
    start_kit();
    put(SLOT_RUN_ADDR, 2);
    send_program(1);
    CHECK(P.fw.state == RKP_FW_STATE_FAILED && P.fw.error == RKP_FW_ERROR_OLDER && P.pin_sup_ok);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(3000);
    CHECK(P.ack.acked_type == RKP_ID_RESET && P.ack.result == RKP_RESULT_NOT_NOW && holds(SLOT_RUN_ADDR, 2) && P.resets == 1);
    SAY(SERVICE, service, {.mode = 1, .timeout_s = 1, .key = RK_SERVICE_KEY});
    plant_run(5);
    send_program(1); /* the time of the service mode is over long before the end */
    plant_run(1000);
    CHECK((P.state.inputs & RKP_POWER_INPUTS_SERVICE_MODE) == 0 && P.fw.state == RKP_FW_STATE_READY);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(3000);
    CHECK(holds(SLOT_RUN_ADDR, 1) && P.info.slot == RKP_SLOT_SLOT_TRIAL && P.car_on && P.car_starts == 1);
    P.module_hung = true;
    for (unsigned i = 0; i < 500000u && version_in(SLOT_RUN_ADDR) != 2u; i++)
        plant_run(1);
    P.module_hung = false;
    plant_run(60000);
    CHECK(holds(SLOT_RUN_ADDR, 2) && P.info.slot == RKP_SLOT_SLOT_PREVIOUS && P.module == MOD_READY && P.pin_sup_ok);
}

/* A program on trial during a service hold: the silent module is no fault of the program, so there is no restart and no way back. */
static void test_trial_in_hold(void)
{
    start_kit();
    send_program(2);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(3000);
    CHECK(P.info.slot == RKP_SLOT_SLOT_TRIAL);
    SAY(SHUTDOWN, shutdown, {.action = RKP_SHUTDOWN_ACTION_POWER_OFF, .timeout = 60});
    CHECK(plant_until(ST_BUS_OFF, 90000) && plant_until(ST_IDLE, 60000));
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 3600, .key = RK_SERVICE_KEY});
    plant_run(5);
    SAY_CAN(SERVICE_HOLD, service_hold, {.action = RKP_HOLD_ACTION_START});
    plant_run(5);
    CHECK(P.ack.acked_type == RKP_ID_SERVICE_HOLD && P.ack.result == RKP_RESULT_OK);
    for (unsigned i = 0; i < 90000u && P.module != MOD_READY; i++)
        plant_run(1);
    plant_run(5000);
    P.module_hung = true;
    const unsigned resets = P.resets;
    plant_run(300000);
    CHECK(P.resets == resets && P.state.state == RKP_POWER_STATE_SERVICE_HOLD && P.car_on && record().state == BOOT_TRIAL);
    CHECK(P.broken == NULL);
}

/* A program on trial, and the kit goes off before the module has confirmed it. Frames of other units on the service bus wake the board again and
   again. These starts say nothing about the program, so they are no tries. */
static void test_trial_and_bus(void)
{
    start_kit();
    send_program(2);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(3000);
    CHECK(P.info.slot == RKP_SLOT_SLOT_TRIAL && record().tries == 1);
    P.pwr_en = false;
    const long erases = flash_erases;
    for (unsigned i = 0; i < 12u; i++) {
        for (unsigned t = 0; t < 120000u && !P.asleep; t++)
            plant_run(1);
        CHECK(P.asleep);
        const unsigned resets = P.resets;
        plant_cabin();
        plant_run(200);
        CHECK(P.resets == resets + 1u && P.alive && !P.asleep && !P.pin_en);
        CHECK(P.info.slot == RKP_SLOT_SLOT_TRIAL && holds(SLOT_RUN_ADDR, 2) && record().state == BOOT_TRIAL && record().tries == 1);
    }
    CHECK(flash_erases - erases < 4); /* no wear by a talkative bus */
    /* A frame and the wish to run at the same moment are a start like any other. */
    for (unsigned t = 0; t < 120000u && !P.asleep; t++)
        plant_run(1);
    P.pwr_en = true;
    plant_cabin();
    plant_run(200);
    CHECK(record().tries == 2);
    CHECK(plant_until(ST_RUN, 60000));
    plant_run(75000);
    CHECK(record().state == BOOT_IDLE && record().result == BOOT_CONFIRMED && holds(SLOT_RUN_ADDR, 2) && P.pin_sup_ok);

    /* A program that crashes behind such a start still goes away. */
    send_program(3);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    plant_run(3000);
    CHECK(record().tries == 1 && holds(SLOT_RUN_ADDR, 3));
    P.pwr_en = false;
    for (unsigned t = 0; t < 120000u && !P.asleep; t++)
        plant_run(1);
    plant_cabin();
    for (unsigned i = 0; i < 3u; i++) {
        plant_run(200);
        CHECK(record().tries == 1 + i && holds(SLOT_RUN_ADDR, 3));
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
    }
    plant_run(5000);
    CHECK(holds(SLOT_RUN_ADDR, 2) && record().state == BOOT_IDLE && P.info.slot == RKP_SLOT_SLOT_PREVIOUS);
    CHECK(P.broken == NULL);
}

/* The supply of the chip dips. The boot loader clears the reset flags, so the program knows about it only from the record. The SRAM can
   still hold the record of the running kit. */
static void test_dip(void)
{
    for (unsigned i = 0; i < 6u; i++) {
        start_kit();
        plant_run(i % 3u * 51u); /* the newest record is in the one or in the other copy */
        P.pwr_en = i < 3u;
        const unsigned starts = P.en_starts;
        plant_brown_out(5, false);
        unsigned high = 0;
        for (unsigned t = 0; t < 45u; t++) { /* the start needs 50 ms of a stable wish */
            plant_run(1);
            high += P.pin_en || P.held;
        }
        CHECK(high == 0 && !P.car_on && !P.ch_on[0]);
        plant_run(5000);
        CHECK(P.info.reset_cause == RKP_RESET_CAUSE_POWER && !P.car_on && P.en_starts == starts + (i < 3u ? 1u : 0u));
        plant_run(60000);
        CHECK(i < 3u ? P.module == MOD_READY && P.pin_sup_ok && P.min_car_off >= 9990 : !P.pin_en && !P.car_on);
        CHECK(P.broken == NULL);
    }
}

/* ------------------------------------------------------------------ recovery mode */
static recover_t R;
static recover_next_t recover_run(unsigned ms)
{
    recover_next_t n = RECOVER_WAIT;
    for (unsigned i = 0; i < ms && n == RECOVER_WAIT; i++) {
        P.mcu_ms++;
        n = recover_poll(&R);
    }
    return n;
}

static void recover_start(const keep_t *k, bool asked)
{
    const recover_start_t s = {.flash = &flash_model, .public_key = test_public_key, .log_base = 0x08079000u, .log_pages = 8, .reset_cause = RKP_RESET_CAUSE_POWER, .fw_minor = 9, .asked = asked};
    P.alive = true;
    recover_init(&R, &s, k);
}

static void recover_send(unsigned version, bool can)
{
    void (*const say)(uint8_t, const uint8_t *, size_t) = can ? plant_can : plant_say;
    const uint32_t size = image(version, SLOT_RUN_ADDR);
    const rkp_fw_begin_t b = begin_for(version);
    uint8_t p[RKP_PAYLOAD_MAX];

    say(RKP_ID_FW_BEGIN, p, (size_t)rkp_fw_begin_encode(&b, p, sizeof p));
    (void)recover_run(20);
    CHECK(P.fw.state == RKP_FW_STATE_RECEIVING);
    for (uint32_t at = 0; at < size; at += 192u) {
        rkp_fw_data_t d = {.offset = at};
        d.data_len = (uint8_t)(size - d.offset < 192u ? size - d.offset : 192u);
        memcpy(d.data, &program[d.offset], d.data_len);
        say(RKP_ID_FW_DATA, p, (size_t)rkp_fw_data_encode(&d, p, sizeof p));
        (void)recover_run(2);
        CHECK(P.ack.acked_type == RKP_ID_FW_DATA && P.ack.result == RKP_RESULT_OK);
    }
    const rkp_fw_end_t e = {.action = RKP_FW_ACTION_VERIFY_AND_USE};
    say(RKP_ID_FW_END, p, (size_t)rkp_fw_end_encode(&e, p, sizeof p));
    (void)recover_run(20);
}
static void recover_download(unsigned version, bool can)
{
    recover_send(version, can);
    CHECK(P.fw.state == RKP_FW_STATE_READY);
}

static void test_recovery(void)
{
    keep_t k = {0};

    /* The kit is off, the board has no program: over the service bus. */
    plant_new();
    CHECK(boot() == BOOT_GO_RECOVERY);
    recover_start(&k, false);
    CHECK(recover_run(3200) == RECOVER_WAIT && P.infos >= 1 && P.info.fw_minor == 9 && P.info.slot == RKP_SLOT_NO_LOADER);
    CHECK((P.exp[2].out & RK_SYSEXP_CAN_STB) == 0 && (P.exp[2].dir & RK_SYSEXP_CAN_STB) == 0 && P.exp[0].out == RK_OUTEXP_ALL_OFF && !P.pin_en && !P.pin_uart);
    recover_download(2, true);
    SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 5, .key = RK_SERVICE_KEY});
    (void)recover_run(5);
    SAY_CAN(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    CHECK(recover_run(200) == RECOVER_RESTART);
    CHECK(boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 2));
    CHECK(boot_confirm(&flash_model));

    /* The program got lost while the kit was on: the module sends it over the UART. */
    plant_new();
    k.bus_on = 1;
    k.carrier = CAR_UP;
    k.outexp = RK_OUTEXP_EN_LID0 | RK_OUTEXP_LED_ERR;
    k.sysexp = RK_SYSEXP_CAN_STB;
    recover_start(&k, false);
    P.module = MOD_READY;
    CHECK(recover_run(100) == RECOVER_WAIT && P.pin_uart && P.exp[0].out == k.outexp && P.exp[2].out == 0);
    recover_download(3, false);
    SAY(CHANNEL_SET, channel_set, {.channel = 0, .action = 0});
    (void)recover_run(5);
    CHECK(P.ack.result == RKP_RESULT_NOT_NOW);
    SAY(GET, get, {.type = RKP_ID_FW_STATUS});
    P.fw.state = 0;
    (void)recover_run(5);
    CHECK(P.fw.state == RKP_FW_STATE_READY);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_BOOT_LOADER});
    CHECK(recover_run(200) == RECOVER_WAIT && P.ack.result == RKP_RESULT_BAD_VALUE);
    SAY(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    CHECK(recover_run(200) == RECOVER_RESTART && boot() == BOOT_GO_TRIAL && holds(SLOT_RUN_ADDR, 3));

    /* The boot loader was asked for, a good program is there. The version counts here as well, and each link has its own service mode. */
    put(SLOT_RUN_ADDR, 3);
    for (unsigned i = 0; i < 4u; i++) {
        const bool can = i == 1u || i == 2u;
        memset(FW_AT(SLOT_NEW_ADDR), 0xff, SLOT_SIZE);
        recover_start(&k, true);
        if (i == 1u || i == 3u)
            SAY(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
        if (i == 2u)
            SAY_CAN(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
        (void)recover_run(5);
        recover_send(2, can);
        CHECK(i < 2u ? P.fw.state == RKP_FW_STATE_FAILED && P.fw.error == RKP_FW_ERROR_OLDER : P.fw.state == RKP_FW_STATE_READY);
    }

    /* Nobody sends anything. */
    recover_start(&k, false);
    CHECK(recover_run(RECOVER_LIMIT - 1000u) == RECOVER_WAIT && recover_run(2000) == RECOVER_SLEEP);
    recover_start(&k, true);
    CHECK(recover_run(RECOVER_ASKED - 1000u) == RECOVER_WAIT && recover_run(2000) == RECOVER_RESTART);
}

int main(void)
{
    test_normal();
    test_refused();
    test_power_cuts();
    test_older();
    test_running_kit();
    test_older_kit();
    test_trial_in_hold();
    test_trial_and_bus();
    test_dip();
    test_recovery();
    CHECK(alive_calls > 1000);
    return check_result("test_update");
}
