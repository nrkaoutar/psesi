/*
 *
 * topology:
 *   NCM main board -> i2c1 / i2c2 -> probes -> channels -> supported observables
 *
 * Runtime measurement model:
 *   channel sample -> list of {observable, value}
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ============================================================
 * 1) ENUMS
 * ============================================================
 */

/* Probe types*/
typedef enum ncm_probe_kind_e {
    NCM_PROBE_KIND_UNKNOWN = 0, /* forced unknown to the value 0 */
    NCM_PROBE_KIND_ATX,       /* p-ATX */
    NCM_PROBE_KIND_PCIE,      /* p-PCIe */
    NCM_PROBE_KIND_UPD_PLUS,  /* p-UPD+ */
    NCM_PROBE_KIND_COUNT      /* helper value */
} ncm_probe_kind_t;


/* Rail (channels) types */
typedef enum ncm_rail_kind_e {
    NCM_RAIL_KIND_UNKNOWN = 0, /* forced unknown to 0 */

    /* ATX / CPU rails */
    NCM_RAIL_ATX_5V,            /* = 1 */
    NCM_RAIL_ATX_5VSB,          /* = 2*/
    NCM_RAIL_ATX_3V3,           /* = 3 */
    NCM_RAIL_ATX_12V,           /* = 4 */
    NCM_RAIL_EPS12V_CPU,        /* = 5 */

    /* GPU rail */
    NCM_RAIL_GPU_12V,           /* = 6 */

    /* Mini-PC input */
    NCM_RAIL_COAX_19V,          /* = 7 */

    NCM_RAIL_KIND_COUNT         /* = 8 */
} ncm_rail_kind_t;


/* Observable kinds */
typedef enum ncm_observable_e {
    NCM_OBS_UNKNOWN = 0,

    NCM_OBS_VOLTAGE_V,
    NCM_OBS_CURRENT_A,
    NCM_OBS_POWER_W,
    NCM_OBS_ENERGY_J,
    NCM_OBS_TEMPERATURE_C,

    NCM_OBS_COUNT             
} ncm_observable_t;


/* ============================================================
 * 2) STRUCTURES (topology)
 * ============================================================
 */

/*
 * observable on a channel.
 * Example: VOLTAGE, CURRENT, ENERGY.
 */
typedef struct ncm_observable_desc_s {
    ncm_observable_t kind;
} ncm_observable_desc_t;


/*
 * One channel of one probe.
 */
typedef struct ncm_channel_s {
    uint32_t channel_id;   
    bool     is_used;      /* false if documented as "unused" */

    ncm_rail_kind_t rail_kind;

    /* observables for this channel*/
    const ncm_observable_desc_t *supported_observables;
    size_t supported_observable_count; /* number of elements in this tab*/
} ncm_channel_t;


/*
 * One probe connected on an I2C chain.
 */
typedef struct ncm_probe_s {
    uint32_t probe_id;            /* probe ID */
    ncm_probe_kind_t kind;

    /*  sampling rate at probe level */
    uint32_t sampling_rate_hz;    /* 0 if unspecified */

    const ncm_channel_t *channels;
    size_t channel_count;
} ncm_probe_t;


/*
 * One I2C chain on the NCM main board.
 */
typedef struct ncm_i2c_chain_s {
    uint32_t chain_id;            /* API convention: 0 for i2c1, 1 for i2c2 */

    /* Optional sampling rate at chain level */
    uint32_t sampling_rate_hz;    /* 0 if unspecified */

    const ncm_probe_t *probes;
    size_t probe_count;
} ncm_i2c_chain_t;


/*
 * Main NCM board attached to a node.
 */
typedef struct ncm_main_board_s {
    /*
     * node id 
     */
    uint32_t id;

    /*
     * Optional sampling rate at main-board level
     * (0 if unspecified)
     */
    uint32_t sampling_rate_hz;

    /*
     * Optional sample counter 
     */
    uint32_t n_samples;

    /* chains (NULL if absent / not connected) */
    const ncm_i2c_chain_t *i2c1;
    const ncm_i2c_chain_t *i2c2;
} ncm_main_board_t;


typedef struct ncm_node_s {
    const char *node_name;              /* e.g., "az4-a7900-1" */
    const ncm_main_board_t *main_board; 
} ncm_node_t;


/* ============================================================
 * 3) RUNTIME MEASUREMENT (values)
 * ============================================================
 */

/* One measured value = {observable, value} */
typedef struct ncm_observable_value_s {
    ncm_observable_t kind;
    double value;
} ncm_observable_value_t;


/*
 * One measured sample on one channel at one timestamp.
 *
 * We identify the channel with:
 * - chain_id
 * - probe_id
 * - channel_id
 *
 */
typedef struct ncm_channel_sample_s {
    uint64_t timestamp_ns;

    uint32_t chain_id;    /* 0 for i2c1, 1 for i2c2 */
    uint32_t probe_id;
    uint32_t channel_id;

    const ncm_observable_value_t *values;
    size_t value_count;
} ncm_channel_sample_t;


