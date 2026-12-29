/* SPDX-License-Identifier: Apache-2.0 */
/* Update over the link and boot loader on a model of the flash: signatures, hash, every kind of wrong image, the way back when the new
   image does not confirm itself, and a loss of power at every erase and every write. */
#include "boot.h"
#include "ed25519.h"
#include "flash_model.h"
#include "rk_fw_info.h"
#include "update.h"
#include "vectors.h"

#define RUN 0x08008000u
#define DOWNLOAD 0x08040000u
#define SLOT (224u * 1024u)
#define LOG 0x0807d000u
#define BOARD 1u

static uint8_t old_image[SLOT], new_image[SLOT];
static unsigned long alive_calls;

static void put32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4u; i++)
        p[i] = (uint8_t)(v >> (8u * i));
}

/* As image() in make_vectors.py. */
static void make_image(uint8_t *out, const image_vector_t *v)
{
    uint32_t x = v->seed;
    uint8_t w[4];
    for (uint32_t i = 0; i < v->size; i++) {
        if (i % 4u == 0u) {
            x = x * 1664525u + 1013904223u;
            put32(w, x);
        }
        out[i] = w[i % 4u];
    }
    const uint32_t info[7] = {RK_FW_MAGIC, v->board | v->version, v->patch, 0, 0, v->size, v->start};
    put32(out, 0x20002000u);
    put32(out + 4, v->start + 0x401u);
    for (unsigned i = 0; i < 7u; i++)
        put32(out + 0x200u + 4u * i, info[i]);
}

static void alive(void *ctx)
{
    (void)ctx;
    alive_calls++;
}
static const boot_t loader = {.flash = &fl_flash, .run = RUN, .download = DOWNLOAD, .slot_bytes = SLOT, .log = LOG, .board = BOARD, .key = test_key, .alive = alive};

static const uint8_t *slot(uint32_t addr) { return &fl.data[addr - FL_BASE]; }

/* Puts an image into the flash without the update path. */
static void flash_image(uint32_t addr, const uint8_t *image, uint32_t size)
{
    static uint8_t buf[SLOT];
    memset(buf, 0xff, sizeof buf);
    memcpy(buf, image, size);
    for (uint32_t at = 0; at < size; at += FL_PAGE)
        CHECK(fl_erase(NULL, addr + at) == 0);
    CHECK(fl_program(NULL, addr, buf, (size + 7u) / 8u * 8u) == 0);
}

/* ------------------------------------------------------------------ */
static void test_crypto(void)
{
    for (size_t i = 0; i < sizeof ed_vectors / sizeof ed_vectors[0]; i++) {
        const ed_vector_t *v = &ed_vectors[i];
        CHECK(ed25519_verify(v->key, v->message, v->len, v->signature) == (v->good != 0u));
        sha256_t s;
        uint8_t h[32];
        sha256_init(&s);
        for (uint32_t at = 0; at < v->len;) {
            uint32_t n = 1u + below(20);
            n = n > v->len - at ? v->len - at : n;
            sha256_add(&s, &v->message[at], n);
            at += n;
        }
        sha256_end(&s, h);
        CHECK(memcmp(h, v->sha256, 32) == 0);
    }
    static const uint8_t long_message[ED25519_MESSAGE_MAX + 1u];
    CHECK(!ed25519_verify(ed_vectors[0].key, long_message, sizeof long_message, ed_vectors[0].signature));
}

/* ------------------------------------------------------------------ the update as the host sends it */
static uint32_t ms;
static bool service; /* mode of the link when FW_BEGIN comes */

static uint8_t send_begin(update_t *u, const image_vector_t *v, uint8_t target)
{
    rkp_fw_begin_t m = {.target = target, .image_size = v->size};
    uint8_t buf[RKP_PAYLOAD_MAX];
    memcpy(m.sha256, v->sha256, 32);
    memcpy(m.signature, v->signature, 64);
    const int n = rkp_fw_begin_encode(&m, buf, sizeof buf);
    CHECK(n > 0);
    return update_command(u, RKP_ID_FW_BEGIN, buf, (size_t)n, service, ms);
}

static uint8_t send_data(update_t *u, const uint8_t *image, uint32_t offset, uint32_t len)
{
    rkp_fw_data_t m = {.offset = offset, .data_len = (uint8_t)len};
    uint8_t buf[RKP_PAYLOAD_MAX];
    memcpy(m.data, image + offset, len);
    const int n = rkp_fw_data_encode(&m, buf, sizeof buf);
    CHECK(n > 0);
    return update_command(u, RKP_ID_FW_DATA, buf, (size_t)n, service, ms);
}

static uint8_t send_end(update_t *u, uint8_t action)
{
    uint8_t buf[RKP_PAYLOAD_MAX];
    const rkp_fw_end_t m = {.action = action};
    const int n = rkp_fw_end_encode(&m, buf, sizeof buf);
    CHECK(n > 0);
    return update_command(u, RKP_ID_FW_END, buf, (size_t)n, service, ms);
}

static uint8_t state(const update_t *u, uint8_t *error)
{
    rkp_fw_status_t s;
    update_status(u, &s);
    if (error != NULL)
        *error = s.error;
    return s.state;
}

static void start_update(update_t *u, bootlog_t *l)
{
    bootlog_open(l, &fl_flash, LOG);
    update_init(u, l, DOWNLOAD, SLOT, RUN, BOARD);
}

static void erase_all(update_t *u)
{
    for (unsigned i = 0; i < 200u && state(u, NULL) == RKP_FW_STATE_ERASING; i++)
        update_poll(u, ++ms);
    CHECK(state(u, NULL) == RKP_FW_STATE_RECEIVING);
}

/* Sends everything up to FW_END, with lost and repeated blocks if noisy. Returns the state behind the check. */
static uint8_t transfer(update_t *u, const uint8_t *image, const image_vector_t *v, bool noisy, uint8_t *error)
{
    CHECK(send_begin(u, v, BOARD) == RKP_RESULT_OK);
    CHECK(send_data(u, image, 0, 8) == RKP_RESULT_BUSY);
    CHECK(send_end(u, RKP_FW_ACTION_VERIFY_AND_USE) == RKP_RESULT_NOT_NOW);
    erase_all(u);
    for (uint32_t at = 0; at < v->size;) {
        const uint32_t n = v->size - at < 232u ? v->size - at : 232u;
        if (noisy && below(10) == 0u && at + 232u + 8u <= v->size) { /* one block is lost, the next one comes */
            uint8_t e;
            CHECK(send_data(u, image, at + 232u, 8) == RKP_RESULT_BAD_VALUE);
            CHECK(state(u, &e) == RKP_FW_STATE_RECEIVING && e == RKP_FW_ERROR_OFFSET && u->next_offset == at);
        }
        CHECK(send_data(u, image, at, n) == RKP_RESULT_OK);
        if (noisy && below(10) == 0u) /* the ACK is lost, the block comes again */
            CHECK(send_data(u, image, at, n) == RKP_RESULT_OK);
        at += n;
        ms++;
        update_poll(u, ms);
    }
    CHECK(send_end(u, RKP_FW_ACTION_VERIFY_AND_USE) == RKP_RESULT_OK);
    CHECK(send_begin(u, v, BOARD) == RKP_RESULT_BUSY && send_end(u, RKP_FW_ACTION_ABORT) == RKP_RESULT_NOT_NOW);
    for (unsigned i = 0; i < 200u && state(u, NULL) == RKP_FW_STATE_VERIFYING; i++)
        update_poll(u, ++ms);
    return state(u, error);
}

static void test_update(void)
{
    static update_t u;
    static bootlog_t l;
    uint8_t e;
    image_vector_t v = images[2];

    fl_new();
    fl.low = DOWNLOAD;
    make_image(new_image, &images[2]);
    start_update(&u, &l);
    CHECK(l.area < 0 && state(&u, &e) == RKP_FW_STATE_IDLE);
    CHECK(send_data(&u, new_image, 0, 8) == RKP_RESULT_NOT_NOW);
    CHECK(send_begin(&u, &v, 2) == RKP_RESULT_BAD_VALUE && state(&u, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_WRONG_TARGET);
    v.size = SLOT - FL_PAGE + 1u;
    CHECK(send_begin(&u, &v, BOARD) == RKP_RESULT_BAD_VALUE && state(&u, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_TOO_LARGE);
    v = images[2];
    CHECK(transfer(&u, new_image, &v, true, &e) == RKP_FW_STATE_READY && e == RKP_FW_ERROR_NONE);
    CHECK(memcmp(slot(DOWNLOAD), new_image, v.size) == 0 && l.area == 0 && l.phase == BL_NEW);

    /* The state is still there after a restart of the firmware. */
    start_update(&u, &l);
    CHECK(l.area == 0 && state(&u, &e) == RKP_FW_STATE_READY && u.image_size == v.size);

    /* A break of the link: the same FW_BEGIN goes on where it was. */
    CHECK(send_begin(&u, &v, BOARD) == RKP_RESULT_OK);
    erase_all(&u);
    CHECK(send_data(&u, new_image, 0, 232) == RKP_RESULT_OK && send_begin(&u, &v, BOARD) == RKP_RESULT_OK);
    CHECK(state(&u, &e) == RKP_FW_STATE_RECEIVING && u.next_offset == 232u);
    CHECK(send_data(&u, new_image, 232, 12) == RKP_RESULT_BAD_VALUE); /* only the last block may have an odd length */
    CHECK(send_end(&u, 7) == RKP_RESULT_BAD_VALUE);
    CHECK(send_end(&u, RKP_FW_ACTION_ABORT) == RKP_RESULT_OK && state(&u, NULL) == RKP_FW_STATE_IDLE);

    /* No data for two minutes. */
    CHECK(send_begin(&u, &v, BOARD) == RKP_RESULT_OK);
    erase_all(&u);
    ms += UPDATE_TIMEOUT_MS + 1u;
    update_poll(&u, ms);
    CHECK(state(&u, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_TIMEOUT);

    /* Damaged on the way, then an image that is linked for another address. */
    new_image[5000] ^= 1u;
    CHECK(transfer(&u, new_image, &v, false, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_HASH);
    make_image(new_image, &images[4]);
    CHECK(transfer(&u, new_image, &images[4], false, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_WRONG_TARGET);
    make_image(new_image, &images[3]);
    CHECK(transfer(&u, new_image, &images[3], false, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_WRONG_TARGET);
    uint8_t junk[3] = {0};
    CHECK(update_command(&u, RKP_ID_FW_BEGIN, junk, 3, false, ms) == RKP_RESULT_BAD_VALUE && update_command(&u, RKP_ID_FW_DATA, junk, 3, false, ms) == RKP_RESULT_BAD_VALUE);
    CHECK(update_command(&u, RKP_ID_FW_END, junk, 0, false, ms) == RKP_RESULT_BAD_VALUE && update_command(&u, RKP_ID_RESET, junk, 1, false, ms) == RKP_RESULT_UNKNOWN);
    CHECK(fl.misuse == 0u);
}

/* ------------------------------------------------------------------ */
static void prepare(const image_vector_t *was, const image_vector_t *next)
{
    static bootlog_t l;
    fl_new();
    fl.low = RUN;
    make_image(old_image, was);
    make_image(new_image, next);
    flash_image(RUN, old_image, was->size);
    flash_image(DOWNLOAD, new_image, next->size);
    bootlog_open(&l, &fl_flash, LOG);
    CHECK(bootlog_begin(&l, next->size, next->sha256, next->signature, service));
}

static bool in_run(const uint8_t *image, uint32_t size) { return memcmp(slot(RUN), image, size) == 0; }

static bool in_run_and_confirm(void)
{
    bootlog_t l;
    bootlog_open(&l, &fl_flash, LOG);
    return l.phase == BL_TRIAL && bootlog_add(&l, BL_CONFIRMED, 0);
}

static void test_loader(void)
{
    static const uint8_t pairs[][2] = {{0, 1}, {1, 0}, {0, 2}, {2, 0}, {5, 2}, {2, 5}, {5, 5}, {6, 6}}; /* longer, shorter, largest */
    bootlog_t l;

    fl_new();
    CHECK(boot_decide(&loader) == BOOT_NOTHING);
    for (size_t i = 0; i < sizeof pairs / sizeof pairs[0]; i++) {
        const image_vector_t *a = &images[pairs[i][0]], *b = &images[pairs[i][1]];
        /* The new image confirms itself. */
        prepare(a, b);
        CHECK(boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, b->size));
        CHECK(memcmp(slot(DOWNLOAD), old_image, a->size) == 0);
        CHECK(in_run_and_confirm());
        for (unsigned k = 0; k < 3u; k++)
            CHECK(boot_decide(&loader) == BOOT_RUN && in_run(new_image, b->size));
        /* It does not: three starts, then the old one. */
        prepare(a, b);
        for (unsigned k = 0; k < BL_TRIALS; k++)
            CHECK(boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, b->size));
        CHECK(boot_decide(&loader) == BOOT_PREVIOUS && in_run(old_image, a->size));
        CHECK(boot_decide(&loader) == BOOT_PREVIOUS && in_run(old_image, a->size));
        CHECK(fl.misuse == 0u);
    }

    /* Wrong images never reach the run slot. */
    for (unsigned k = 0; k < 6u; k++) {
        static const uint8_t why[6] = {RKP_FW_ERROR_SIGNATURE, RKP_FW_ERROR_HASH, RKP_FW_ERROR_WRONG_TARGET, RKP_FW_ERROR_WRONG_TARGET, RKP_FW_ERROR_SIGNATURE, RKP_FW_ERROR_TOO_LARGE};
        image_vector_t v = images[k == 2u ? 3 : k == 3u ? 4 : 1];
        if (k == 0u)
            v.signature[40] ^= 4u;
        if (k == 1u)
            v.sha256[3] ^= 1u;
        if (k == 5u)
            v.size = SLOT;
        prepare(&images[0], &v);
        boot_t other = loader;
        if (k == 4u)
            other.key = ed_vectors[0].key; /* a loader with another key */
        CHECK(boot_decide(&other) == BOOT_RUN && in_run(old_image, images[0].size));
        bootlog_open(&l, &fl_flash, LOG);
        CHECK(l.phase == BL_REJECTED && l.arg == why[k]);
        CHECK(boot_decide(&other) == BOOT_RUN && in_run(old_image, images[0].size));
        update_t u;
        update_init(&u, &l, DOWNLOAD, SLOT, RUN, BOARD);
        CHECK(u.state == RKP_FW_STATE_FAILED && u.error == why[k]);
    }

    /* No image in the run slot: the recovery mode has loaded one. Without an old image it stays on trial. */
    prepare(&images[0], &images[1]);
    for (uint32_t p = 0; p < SLOT; p += FL_PAGE)
        CHECK(fl_erase(NULL, RUN + p) == 0);
    for (unsigned k = 0; k < 6u; k++)
        CHECK(boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, images[1].size));

    /* Ten updates in a row, the two records take turns. */
    fl_new();
    bootlog_open(&l, &fl_flash, LOG);
    for (unsigned k = 0; k < 10u; k++) {
        CHECK(bootlog_begin(&l, 1000u + k, images[0].sha256, images[0].signature, false) && bootlog_add(&l, BL_CONFIRMED, 0));
        bootlog_open(&l, &fl_flash, LOG);
        CHECK(l.header.image_size == 1000u + k && l.phase == BL_CONFIRMED && l.area == (int8_t)(k % 2u));
    }
    CHECK(fl.misuse == 0u);
}

/* An older image is refused, unless service mode was on when its FW_BEGIN came. The way back never asks for the version. */
static void test_older(void)
{
    const image_vector_t *newer = &images[7], *older = &images[8]; /* 0.2.0 and 0.1.65535 */
    static update_t u;
    static bootlog_t l;
    uint8_t e;

    /* Over the link: it is refused before the boot loader hears of it. */
    fl_new();
    make_image(old_image, newer);
    make_image(new_image, older);
    flash_image(RUN, old_image, newer->size);
    fl.low = DOWNLOAD;
    start_update(&u, &l);
    CHECK(transfer(&u, new_image, older, true, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_OLDER && l.area < 0);
    CHECK(boot_decide(&loader) == BOOT_RUN);
    CHECK(transfer(&u, old_image, newer, false, &e) == RKP_FW_STATE_READY); /* the same version once more is no step back */
    /* The last FW_BEGIN counts, also when it only goes on after a break of the link. */
    for (unsigned k = 0; k < 2u; k++) {
        service = k == 0u;
        CHECK(send_begin(&u, older, BOARD) == RKP_RESULT_OK);
        erase_all(&u);
        CHECK(send_data(&u, new_image, 0, 232) == RKP_RESULT_OK);
        service = k != 0u;
        CHECK(send_begin(&u, older, BOARD) == RKP_RESULT_OK && u.next_offset == 232u);
        service = !service; /* what is on or off later changes nothing */
        for (uint32_t at = 232u; at < older->size; at += 232u)
            CHECK(send_data(&u, new_image, at, older->size - at < 232u ? older->size - at : 232u) == RKP_RESULT_OK);
        CHECK(send_end(&u, RKP_FW_ACTION_VERIFY_AND_USE) == RKP_RESULT_OK);
        for (unsigned i = 0; i < 200u && state(&u, NULL) == RKP_FW_STATE_VERIFYING; i++)
            update_poll(&u, ++ms);
        CHECK(k == 0u ? state(&u, &e) == RKP_FW_STATE_FAILED && e == RKP_FW_ERROR_OLDER : state(&u, &e) == RKP_FW_STATE_READY);
    }
    service = false;
    fl.low = RUN;
    CHECK(l.header.older_ok == 1u && boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, older->size));
    /* It is on trial like every other one, and the way back leads to the newer one. */
    CHECK(boot_decide(&loader) == BOOT_TRIAL && boot_decide(&loader) == BOOT_TRIAL && boot_decide(&loader) == BOOT_PREVIOUS && in_run(old_image, newer->size));

    /* The boot loader looks once more, whatever the firmware before it has allowed. */
    prepare(newer, older);
    CHECK(boot_decide(&loader) == BOOT_RUN && in_run(old_image, newer->size));
    bootlog_open(&l, &fl_flash, LOG);
    CHECK(l.phase == BL_REJECTED && l.arg == RKP_FW_ERROR_OLDER);
    service = true;
    prepare(newer, older);
    CHECK(boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, older->size) && in_run_and_confirm() && boot_decide(&loader) == BOOT_RUN);
    service = false;

    /* A new one that does not confirm itself goes back to a lower version. */
    prepare(older, newer);
    for (unsigned k = 0; k < BL_TRIALS; k++)
        CHECK(boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, newer->size));
    CHECK(boot_decide(&loader) == BOOT_PREVIOUS && in_run(old_image, older->size));
    /* A run slot without an image has no version, and the version of one that cannot start does not count. */
    for (unsigned k = 0; k < 2u; k++) {
        prepare(newer, older);
        if (k == 0u)
            CHECK(fl_erase(NULL, RUN) == 0);
        else
            memset(&fl.data[RUN - FL_BASE], 0, 8);
        CHECK(boot_decide(&loader) == BOOT_TRIAL && in_run(new_image, older->size));
    }
    CHECK(fl.misuse == 0u);
}

/* The number of erases and writes of one whole life: exchange, three trials, exchange back. */
static unsigned long life(bool *done)
{
    *done = false;
    for (unsigned k = 0; k < 12u; k++) {
        const boot_result_t r = boot_decide(&loader);
        CHECK(r == BOOT_TRIAL || r == BOOT_PREVIOUS);
        if (r == BOOT_TRIAL)
            CHECK(in_run(new_image, images[2].size));
        if (r == BOOT_PREVIOUS) {
            CHECK(in_run(old_image, images[6].size));
            *done = true;
            break;
        }
    }
    return fl.steps;
}

static void test_power_cuts(void)
{
    static uint8_t start_data[FL_SIZE];
    static bool start_written[FL_SIZE / 8u];
    static bool done;
    static unsigned long total, cuts;
    static long at;

    prepare(&images[6], &images[2]);
    memcpy(start_data, fl.data, sizeof start_data);
    memcpy(start_written, fl.written, sizeof start_written);
    fl.steps = 0;
    total = life(&done);
    CHECK(done && fl.misuse == 0u);
    /* The flash behind the cut keeps its damage. A second and a third cut may hit the repair. */
    for (at = 0; at < (long)total; at++) {
        fl_new();
        fl.low = RUN;
        memcpy(fl.data, start_data, sizeof start_data);
        memcpy(fl.written, start_written, sizeof start_written);
        fl.steps_left = at;
        static int more;
        more = at % 3 == 0 ? 2 : 0;
        if (setjmp(fl.cut) != 0) {
            cuts++;
            fl.steps_left = more-- > 0 ? (long)below(1500) : -1;
        }
        (void)life(&done);
        CHECK(done && fl.misuse == 0u);
    }
    printf("power cut at each of %lu erases and writes of an update and its way back, %lu cuts in all: the board always starts, and always with a whole image\n", total, cuts);
}

int main(void)
{
    test_crypto();
    test_update();
    test_loader();
    test_older();
    test_power_cuts();
    printf("PASS test_boot, %lu checks\n", checks);
    return 0;
}
