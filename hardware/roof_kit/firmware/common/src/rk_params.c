/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_params.h"

#include <string.h>

typedef struct {
    uint32_t id_type, raw;
} entry_t;

#define MAX_COUNT 96u

static float f32(uint32_t raw)
{
    float v;
    memcpy(&v, &raw, sizeof v);
    return v;
}

static int32_t i32(uint32_t raw)
{
    int32_t v;
    memcpy(&v, &raw, sizeof v);
    return v;
}

static bool in_limits(const rk_param_def_t *d, uint32_t raw)
{
    switch (d->type) {
    case 0:
        return raw >= d->min && raw <= d->max;
    case 1:
        return i32(raw) >= i32(d->min) && i32(raw) <= i32(d->max);
    case 2:
        return f32(raw) >= f32(d->min) && f32(raw) <= f32(d->max); /* false for NaN */
    default:
        return false;
    }
}

static size_t find(const rk_params_t *p, uint16_t id)
{
    size_t i = 0;
    while (i < p->count && p->def[i].id != id)
        i++;
    return i;
}

void rk_params_defaults(rk_params_t *p)
{
    for (size_t i = 0; i < p->count; i++)
        (void)rk_params_set(p, p->def[i].id, p->def[i].type, p->def[i].def);
}

rk_store_result_t rk_params_init(rk_params_t *p, const rk_param_def_t *def, uint32_t *value, size_t count, rk_store_t *store)
{
    entry_t e[MAX_COUNT];
    size_t len = 0;

    *p = (rk_params_t){.def = def, .value = value, .count = count, .store = store};
    for (size_t i = 0; i < count; i++)
        value[i] = def[i].def;
    const rk_store_result_t r = rk_store_load(store, e, sizeof e, &len);
    if (r == RK_STORE_OK || r == RK_STORE_ONE_COPY) {
        for (size_t i = 0; i < len / sizeof e[0]; i++)
            (void)rk_params_set(p, (uint16_t)(e[i].id_type & 0xffffu), (uint8_t)((e[i].id_type >> 16) & 0xffu), e[i].raw);
    }
    memset(p->changed, 0, sizeof p->changed);
    return r;
}

bool rk_params_get(const rk_params_t *p, uint16_t id, uint8_t *type, uint32_t *raw)
{
    const size_t i = find(p, id);
    if (i == p->count)
        return false;
    *type = p->def[i].type;
    *raw = p->value[i];
    return true;
}

rk_param_result_t rk_params_set(rk_params_t *p, uint16_t id, uint8_t type, uint32_t raw)
{
    const size_t i = find(p, id);
    if (i == p->count || i >= MAX_COUNT)
        return RK_PARAM_UNKNOWN;
    if (type != p->def[i].type || !in_limits(&p->def[i], raw))
        return RK_PARAM_BAD_VALUE;
    if (p->value[i] != raw)
        p->changed[i / 8u] |= (uint8_t)(1u << (i % 8u));
    p->value[i] = raw;
    return RK_PARAM_OK;
}

rk_param_result_t rk_params_save(rk_params_t *p)
{
    entry_t e[MAX_COUNT];

    if (p->count > MAX_COUNT)
        return RK_PARAM_FLASH;
    for (size_t i = 0; i < p->count; i++)
        e[i] = (entry_t){(uint32_t)p->def[i].id | ((uint32_t)p->def[i].type << 16), p->value[i]};
    if (rk_store_save(p->store, e, p->count * sizeof e[0]) != RK_STORE_OK)
        return RK_PARAM_FLASH;
    memset(p->changed, 0, sizeof p->changed);
    return RK_PARAM_OK;
}

bool rk_params_is_stored(const rk_params_t *p, uint16_t id)
{
    const size_t i = find(p, id);
    return i < p->count && (p->changed[i / 8u] & (1u << (i % 8u))) == 0u;
}

uint32_t rk_param_u32(const rk_params_t *p, uint16_t id)
{
    const size_t i = find(p, id);
    return i < p->count ? p->value[i] : 0u;
}

int32_t rk_param_i32(const rk_params_t *p, uint16_t id) { return i32(rk_param_u32(p, id)); }
float rk_param_f32(const rk_params_t *p, uint16_t id) { return f32(rk_param_u32(p, id)); }
