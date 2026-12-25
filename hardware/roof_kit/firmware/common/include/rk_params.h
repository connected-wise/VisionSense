/* SPDX-License-Identifier: Apache-2.0 */
/* Parameters of protocol.yaml in memory, with limits, kept in an rk_store. Values are stored with their number, so a new firmware keeps
   what it still knows and takes the default for the rest. */
#ifndef RK_PARAMS_H
#define RK_PARAMS_H
#include "rk_store.h"

typedef struct {
    uint16_t id;
    uint8_t type; /* enum rkp_value_type: 0 u32, 1 i32, 2 f32 */
    uint32_t def, min, max;
} rk_param_def_t;

/* static const rk_param_def_t defs[] = {RKP_PWR_PARAM_TABLE(RK_PARAM_DEF)}; */
#define RK_PARAM_DEF(name, id, type, def, min, max) {id, type, def, min, max},

typedef enum { RK_PARAM_OK = 0, RK_PARAM_UNKNOWN = 1, RK_PARAM_BAD_VALUE = 2, RK_PARAM_FLASH = 5 } rk_param_result_t; /* same numbers as enum rkp_result */

typedef struct {
    const rk_param_def_t *def;
    uint32_t *value; /* count entries */
    size_t count;
    rk_store_t *store;
    uint8_t changed[(96u + 7u) / 8u]; /* one bit per entry: the value differs from the flash */
} rk_params_t;

/* Sets the defaults, then reads the flash. The result is that of rk_store_load. Values outside of their limits are replaced by the default. */
rk_store_result_t rk_params_init(rk_params_t *p, const rk_param_def_t *def, uint32_t *value, size_t count, rk_store_t *store);
void rk_params_defaults(rk_params_t *p);
/* False if the parameter is unknown. */
bool rk_params_get(const rk_params_t *p, uint16_t id, uint8_t *type, uint32_t *raw);
rk_param_result_t rk_params_set(rk_params_t *p, uint16_t id, uint8_t type, uint32_t raw);
/* Writes all values. The caller must be able to wait for a page erase, about 25 ms. */
rk_param_result_t rk_params_save(rk_params_t *p);
/* True if the value in use is the one that the next start will bring. */
bool rk_params_is_stored(const rk_params_t *p, uint16_t id);
/* For the firmware itself. An unknown number gives 0. */
uint32_t rk_param_u32(const rk_params_t *p, uint16_t id);
int32_t rk_param_i32(const rk_params_t *p, uint16_t id);
float rk_param_f32(const rk_params_t *p, uint16_t id);
#endif
