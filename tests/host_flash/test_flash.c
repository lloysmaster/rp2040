#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "config/fc_config_flash.h"
#include "hardware/flash.h"

#define FLASH_BYTES 2097152u
#define RESERVED_BYTES (2u * FLASH_SECTOR_SIZE)
#define SLOT0_OFFSET (FLASH_BYTES - RESERVED_BYTES)
#define SLOT1_OFFSET (FLASH_BYTES - FLASH_SECTOR_SIZE)
#define RECORD_HEADER_BYTES 12u
#define RECORD_PAYLOAD_BYTES 106u
#define RECORD_CRC_OFFSET (RECORD_HEADER_BYTES + RECORD_PAYLOAD_BYTES)
#define RECORD_COMMIT_PAGE_OFFSET FLASH_PAGE_SIZE
#define RECORD_END_OFFSET (RECORD_COMMIT_PAGE_OFFSET + 4u)
_Static_assert(RECORD_END_OFFSET <= FLASH_SECTOR_SIZE, "data and commit pages must fit one Flash sector");

uint8_t sim_flash[FLASH_BYTES];
static fc_config_t runtime_config;
static uint8_t fail_pid_axis_once = UINT8_MAX;
static bool fail_tuning_once;
static bool fail_filter_once;
static bool fail_rates_once;
static jmp_buf power_cut_env;
static bool power_cut_enabled;
static size_t power_cut_after_bytes;
static unsigned power_cut_program_call;
static bool power_cut_during_erase;
static size_t erase_cut_after_bytes;
static bool reject_flash_operation;
static unsigned safe_execute_calls;
static unsigned reject_flash_call;
static bool corrupt_data_after_program;
static unsigned erase_calls;
static unsigned program_calls;

static uint32_t test_crc32(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i=0u; i<length; ++i) {
        crc ^= data[i];
        for (uint8_t bit=0u; bit<8u; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}

static void write_u32_le(uint8_t *p, uint32_t value)
{
    p[0]=(uint8_t)value; p[1]=(uint8_t)(value>>8);
    p[2]=(uint8_t)(value>>16); p[3]=(uint8_t)(value>>24);
}

static void rewrite_slot_sequence(size_t slot_offset, uint32_t sequence)
{
    uint8_t *slot = sim_flash + slot_offset;
    write_u32_le(slot + 8u, sequence);
    write_u32_le(slot + RECORD_CRC_OFFSET, test_crc32(slot, RECORD_CRC_OFFSET));
}

/* Runtime API doubles: production fc_config_capture/validate are compiled below. */
bool attitude_get_pid(uint8_t axis, float *kp, float *ki, float *kd, float *kff)
{
    if (axis >= 3u || !kp || !ki || !kd || !kff) return false;
    *kp = runtime_config.pid[axis].kp;
    *ki = runtime_config.pid[axis].ki;
    *kd = runtime_config.pid[axis].kd;
    *kff = runtime_config.pid[axis].kff;
    return true;
}

bool attitude_get_msp_tuning_config(attitude_msp_tuning_config_t *out)
{
    if (!out) return false;
    memcpy(out->ff_gain_milli, runtime_config.advanced.ff_gain_milli, sizeof(out->ff_gain_milli));
    memcpy(out->ff_limit, runtime_config.advanced.ff_limit, sizeof(out->ff_limit));
    out->iterm_relax_mask = runtime_config.advanced.iterm_relax_mask;
    out->iterm_relax_rate_dhz = runtime_config.advanced.iterm_relax_rate_dhz;
    out->anti_gravity_enabled = runtime_config.advanced.anti_gravity_enabled;
    out->anti_gravity_throttle_delta = runtime_config.advanced.anti_gravity_throttle_delta;
    out->anti_gravity_boost_milli = runtime_config.advanced.anti_gravity_boost_milli;
    out->anti_gravity_decay_ms = runtime_config.advanced.anti_gravity_decay_ms;
    return true;
}

bool attitude_get_filter_config(attitude_filter_config_t *out)
{
    if (!out) return false;
    out->gyro_lpf1_hz = runtime_config.filters.gyro_lpf1_hz;
    out->gyro_lpf2_hz = runtime_config.filters.gyro_lpf2_hz;
    out->dterm_lpf_hz = runtime_config.filters.dterm_lpf_hz;
    out->dynamic_notch_q_x100 = runtime_config.filters.dynamic_notch_q_x100;
    out->dynamic_notch_min_hz = runtime_config.filters.dynamic_notch_min_hz;
    out->dynamic_notch_max_hz = runtime_config.filters.dynamic_notch_max_hz;
    return true;
}

void attitude_get_rate_config(rates_config_t *out)
{
    if (out) *out = runtime_config.rates;
}

uint8_t attitude_set_pid(uint8_t axis, float kp, float ki, float kd, float kff)
{
    if (axis >= 3u) return (uint8_t)(PID_STATUS_OK + 1u);
    if (fail_pid_axis_once == axis) {
        fail_pid_axis_once = UINT8_MAX;
        return (uint8_t)(PID_STATUS_OK + 1u);
    }
    runtime_config.pid[axis].kp = kp;
    runtime_config.pid[axis].ki = ki;
    runtime_config.pid[axis].kd = kd;
    runtime_config.pid[axis].kff = kff;
    return PID_STATUS_OK;
}
bool attitude_set_msp_tuning_config(const attitude_msp_tuning_config_t *config)
{
    if (config == NULL) return false;
    if (fail_tuning_once) { fail_tuning_once = false; return false; }
    memcpy(runtime_config.advanced.ff_gain_milli, config->ff_gain_milli, sizeof(config->ff_gain_milli));
    memcpy(runtime_config.advanced.ff_limit, config->ff_limit, sizeof(config->ff_limit));
    runtime_config.advanced.iterm_relax_mask = config->iterm_relax_mask;
    runtime_config.advanced.iterm_relax_rate_dhz = config->iterm_relax_rate_dhz;
    runtime_config.advanced.anti_gravity_enabled = config->anti_gravity_enabled;
    runtime_config.advanced.anti_gravity_throttle_delta = config->anti_gravity_throttle_delta;
    runtime_config.advanced.anti_gravity_boost_milli = config->anti_gravity_boost_milli;
    runtime_config.advanced.anti_gravity_decay_ms = config->anti_gravity_decay_ms;
    return true;
}
bool attitude_set_filter_config(const attitude_filter_config_t *config)
{
    if (config == NULL) return false;
    if (fail_filter_once) { fail_filter_once = false; return false; }
    runtime_config.filters.gyro_lpf1_hz = config->gyro_lpf1_hz;
    runtime_config.filters.gyro_lpf2_hz = config->gyro_lpf2_hz;
    runtime_config.filters.dterm_lpf_hz = config->dterm_lpf_hz;
    runtime_config.filters.dynamic_notch_q_x100 = config->dynamic_notch_q_x100;
    runtime_config.filters.dynamic_notch_min_hz = config->dynamic_notch_min_hz;
    runtime_config.filters.dynamic_notch_max_hz = config->dynamic_notch_max_hz;
    return true;
}
bool attitude_set_rate_config(const rates_config_t *config)
{
    if (config == NULL) return false;
    if (fail_rates_once) { fail_rates_once = false; return false; }
    runtime_config.rates = *config;
    return true;
}

void flash_range_erase(uint32_t offset, size_t count)
{
    assert(offset % FLASH_SECTOR_SIZE == 0);
    assert(count == FLASH_SECTOR_SIZE);
    assert(offset + count <= FLASH_BYTES);
    erase_calls++;
    if (power_cut_during_erase) {
        const size_t partial = erase_cut_after_bytes < count ? erase_cut_after_bytes : count;
        memset(sim_flash + offset, 0xFF, partial);
        longjmp(power_cut_env, 1);
    }
    memset(sim_flash + offset, 0xFF, count);
}

void flash_range_program(uint32_t offset, const uint8_t *data, size_t count)
{
    assert(offset % FLASH_PAGE_SIZE == 0);
    assert(count == FLASH_PAGE_SIZE);
    assert(offset + count <= FLASH_BYTES);
    program_calls++;
    if (power_cut_enabled && program_calls == power_cut_program_call) {
        const size_t partial = power_cut_after_bytes < count ? power_cut_after_bytes : count;
        for (size_t i=0;i<partial;i++) sim_flash[offset+i] &= data[i];
        longjmp(power_cut_env, 1);
    }
    for (size_t i=0;i<count;i++) {
        assert((sim_flash[offset+i] & data[i]) == data[i]);
        sim_flash[offset+i] &= data[i];
    }
    if (corrupt_data_after_program && (offset % FLASH_SECTOR_SIZE) == 0u) {
        sim_flash[offset] = 0u; /* inject a deterministic readback/header failure */
        corrupt_data_after_program = false;
    }
}

int flash_safe_execute(void (*func)(void *), void *param, uint32_t timeout_ms)
{
    assert(timeout_ms > 0);
    safe_execute_calls++;
    if (reject_flash_operation || safe_execute_calls == reject_flash_call) return -1;
    if (setjmp(power_cut_env) != 0) {
        power_cut_enabled = false;
        power_cut_during_erase = false;
        return -1;
    }
    func(param);
    return 0;
}

static fc_config_t make_config(float seed)
{
    fc_config_t c = {0};
    c.schema_version = FC_CONFIG_SCHEMA_VERSION;
    for (unsigned i=0;i<3;i++) {
        c.pid[i].kp = 100.0f + seed + (float)i + 0.125f;
        c.pid[i].ki = 70.0f + seed + (float)i + 0.125f;
        c.pid[i].kd = 0.004f + seed * 0.001f;
        c.pid[i].kff = 0.125f + seed * 0.001f;
        c.advanced.ff_gain_milli[i] = (uint16_t)(200 + i);
        c.advanced.ff_limit[i] = (uint16_t)(100 + i);
        c.rates.super_rate[i] = 0.70f + seed * 0.001f;
    }
    c.advanced.iterm_relax_mask = 3;
    c.advanced.iterm_relax_rate_dhz = 50;
    c.advanced.anti_gravity_enabled = true;
    c.advanced.anti_gravity_throttle_delta = 30;
    c.advanced.anti_gravity_boost_milli = 2000;
    c.advanced.anti_gravity_decay_ms = 100;
    c.filters.gyro_lpf1_hz = 100;
    c.filters.gyro_lpf2_hz = 220;
    c.filters.dterm_lpf_hz = 100;
    c.filters.dynamic_notch_q_x100 = 500;
    c.filters.dynamic_notch_min_hz = 130;
    c.filters.dynamic_notch_max_hz = 420;
    c.rates.base_rate_dps = 200.125f;
    c.rates.rc_rate = 1.00001f;
    c.rates.expo = 0.20001f;
    return c;
}

static bool float_near(float a, float b, float tolerance)
{
    const float difference = (a > b) ? (a - b) : (b - a);
    return difference <= tolerance;
}

static void assert_config_equal(const fc_config_t *a, const fc_config_t *b)
{
    for (unsigned i=0;i<3;i++) {
        assert(float_near(a->pid[i].kp, b->pid[i].kp, 0.126f));
        assert(float_near(a->pid[i].ki, b->pid[i].ki, 0.126f));
        assert(float_near(a->pid[i].kd, b->pid[i].kd, 0.00051f));
        assert(float_near(a->pid[i].kff, b->pid[i].kff, 0.00051f));
        assert(a->advanced.ff_gain_milli[i] == b->advanced.ff_gain_milli[i]);
        assert(a->advanced.ff_limit[i] == b->advanced.ff_limit[i]);
        assert(float_near(a->rates.super_rate[i], b->rates.super_rate[i], 0.0000051f));
    }
    assert(a->advanced.iterm_relax_mask == b->advanced.iterm_relax_mask);
    assert(a->advanced.iterm_relax_rate_dhz == b->advanced.iterm_relax_rate_dhz);
    assert(a->advanced.anti_gravity_enabled == b->advanced.anti_gravity_enabled);
    assert(a->advanced.anti_gravity_throttle_delta == b->advanced.anti_gravity_throttle_delta);
    assert(a->advanced.anti_gravity_boost_milli == b->advanced.anti_gravity_boost_milli);
    assert(a->advanced.anti_gravity_decay_ms == b->advanced.anti_gravity_decay_ms);
    assert(a->filters.gyro_lpf1_hz == b->filters.gyro_lpf1_hz);
    assert(a->filters.gyro_lpf2_hz == b->filters.gyro_lpf2_hz);
    assert(a->filters.dterm_lpf_hz == b->filters.dterm_lpf_hz);
    assert(a->filters.dynamic_notch_q_x100 == b->filters.dynamic_notch_q_x100);
    assert(a->filters.dynamic_notch_min_hz == b->filters.dynamic_notch_min_hz);
    assert(a->filters.dynamic_notch_max_hz == b->filters.dynamic_notch_max_hz);
    assert(float_near(a->rates.base_rate_dps, b->rates.base_rate_dps, 0.00051f));
    assert(float_near(a->rates.rc_rate, b->rates.rc_rate, 0.0000051f));
    assert(float_near(a->rates.expo, b->rates.expo, 0.0000051f));
}

static void simulate_reboot_and_check(const fc_config_t *expected)
{
    fc_config_t restored = {0};
    assert(fc_config_flash_load(&restored));
    assert_config_equal(&restored, expected);
}

static void save_config(float seed)
{
    runtime_config = make_config(seed);
    assert(fc_config_flash_save(true));
    simulate_reboot_and_check(&runtime_config);
}

static void test_empty_flash_and_round_trip(void)
{
    fc_config_t restored;
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    assert(!fc_config_flash_load(&restored));

    runtime_config = make_config(0.0f);
    assert(!fc_config_flash_save(false));
    assert(fc_config_flash_save(true));
    simulate_reboot_and_check(&runtime_config);
    assert(sim_flash[SLOT0_OFFSET] != 0xFF);

    runtime_config = make_config(1.0f);
    assert(fc_config_flash_save(true));
    simulate_reboot_and_check(&runtime_config);
    assert(sim_flash[SLOT1_OFFSET] != 0xFF);
    puts("[PASS] functional: empty flash, disarmed gate, A/B round-trip, quantization");
}

static void test_power_loss_points(void)
{
    static const size_t data_cut_points[] = {
        0u, 1u, 8u, 11u, 12u, 32u, 64u,
        RECORD_CRC_OFFSET - 1u, RECORD_CRC_OFFSET, FLASH_PAGE_SIZE - 1u
    };
    static const size_t commit_cut_points[] = {0u, 1u, 2u, 3u};

    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(10.0f); /* slot 0 */
    save_config(11.0f); /* slot 1; this must survive every interrupted update */

    for (size_t i=0;i<sizeof(data_cut_points)/sizeof(data_cut_points[0]);i++) {
        runtime_config = make_config(20.0f + (float)i);
        power_cut_after_bytes = data_cut_points[i];
        power_cut_program_call = program_calls + 1u; /* first page: record data */
        power_cut_enabled = true;
        assert(!fc_config_flash_save(true));
        power_cut_enabled = false;
        runtime_config = make_config(11.0f);
        simulate_reboot_and_check(&runtime_config);
    }
    puts("[PASS] recovery: interrupted data-page programming leaves prior slot valid");

    for (size_t i=0;i<sizeof(commit_cut_points)/sizeof(commit_cut_points[0]);i++) {
        runtime_config = make_config(25.0f + (float)i);
        power_cut_after_bytes = commit_cut_points[i];
        power_cut_program_call = program_calls + 2u; /* second page: commit marker */
        power_cut_enabled = true;
        assert(!fc_config_flash_save(true));
        power_cut_enabled = false;
        runtime_config = make_config(11.0f);
        simulate_reboot_and_check(&runtime_config);
    }
    puts("[PASS] recovery: partial commit-page programming never validates an incomplete record");

    save_config(30.0f); /* a later complete save must recover and reuse the other slot */

    /* Erase interruption targets the older slot; the newest slot must survive. */
    static const size_t erase_cuts[] = {0u, 1u, FLASH_SECTOR_SIZE / 2u, FLASH_SECTOR_SIZE - 1u};
    for (size_t i=0;i<sizeof(erase_cuts)/sizeof(erase_cuts[0]);i++) {
        memset(sim_flash, 0xFF, sizeof(sim_flash));
        save_config(12.0f);
        save_config(13.0f);
        runtime_config = make_config(14.0f);
        erase_cut_after_bytes = erase_cuts[i];
        power_cut_during_erase = true;
        assert(!fc_config_flash_save(true));
        power_cut_during_erase = false;
        runtime_config = make_config(13.0f);
        simulate_reboot_and_check(&runtime_config);
    }
    puts("[PASS] recovery: interrupted sector erase preserves the newest committed slot (simplified emulator model)");
}

static void test_flash_safe_rejection(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(40.0f);

    /* Reject the first safe operation: no erase/program is allowed to start. */
    reject_flash_operation = true;
    runtime_config = make_config(41.0f);
    assert(!fc_config_flash_save(true));
    reject_flash_operation = false;
    runtime_config = make_config(40.0f);
    simulate_reboot_and_check(&runtime_config);

    /* Reject only the second operation, after data-page readback but before commit. */
    reject_flash_call = safe_execute_calls + 2u;
    runtime_config = make_config(42.0f);
    assert(!fc_config_flash_save(true));
    reject_flash_call = 0u;
    runtime_config = make_config(40.0f);
    simulate_reboot_and_check(&runtime_config);

    /* A damaged data-page readback must prevent the commit-page operation. */
    corrupt_data_after_program = true;
    runtime_config = make_config(43.0f);
    const unsigned operations_before = safe_execute_calls;
    assert(!fc_config_flash_save(true));
    assert(safe_execute_calls == operations_before + 1u);
    corrupt_data_after_program = false;
    runtime_config = make_config(40.0f);
    simulate_reboot_and_check(&runtime_config);

    puts("[PASS] execution failure: rejection before erase and before commit preserves prior record");
    puts("[PASS] readback failure: damaged data page is rejected before commit marker programming");
}

static void test_invalid_numeric_values(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(50.0f);
    /* Every rejected candidate, including numeric failures, must be side-effect free. */
    unsigned erases_before = erase_calls;
    unsigned programs_before = program_calls;

    runtime_config = make_config(51.0f);
    runtime_config.pid[0].kp = -1.0f;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.pid[0].ki = NAN;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.pid[0].kd = INFINITY;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.rates.expo = 1.0e20f;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.pid[0].kff = 5.01f;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.ff_gain_milli[0] = 5001u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.ff_limit[2] = 121u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.iterm_relax_mask = 8u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.iterm_relax_rate_dhz = 0u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.anti_gravity_throttle_delta = 0u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.anti_gravity_boost_milli = 999u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.advanced.anti_gravity_decay_ms = 1001u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.filters.gyro_lpf1_hz = 19u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.filters.dynamic_notch_q_x100 = 99u;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.rates.rc_rate = 0.0f;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.rates.super_rate[0] = 0.96f;
    assert(!fc_config_flash_save(true));

    runtime_config = make_config(51.0f);
    runtime_config.rates.base_rate_dps = 2000.0f;
    runtime_config.rates.rc_rate = 2.0f;
    runtime_config.rates.super_rate[0] = 0.95f;
    assert(!fc_config_flash_save(true));

    /*
     * Capture assigns the current schema version by design, so a stale
     * runtime fixture cannot inject a schema mismatch through save().
     * Exercise the validator directly for this logical-configuration case.
     */
    runtime_config = make_config(51.0f);
    runtime_config.schema_version++;
    assert(!fc_config_validate(&runtime_config));
    assert(erase_calls == erases_before && program_calls == programs_before);

    runtime_config = make_config(51.0f);
    runtime_config.advanced.ff_limit[1] = 0;
    assert(!fc_config_flash_save(true));
    assert(erase_calls == erases_before && program_calls == programs_before);

    runtime_config = make_config(51.0f);
    runtime_config.filters.dynamic_notch_min_hz = 500;
    runtime_config.filters.dynamic_notch_max_hz = 100;
    assert(!fc_config_flash_save(true));
    assert(erase_calls == erases_before && program_calls == programs_before);

    assert(erase_calls == erases_before && program_calls == programs_before);
    runtime_config = make_config(50.0f);
    simulate_reboot_and_check(&runtime_config);
    puts("[PASS] input validation: production validator rejects PID, FF, I-term, Anti-Gravity, filter and rate bounds");
    puts("[PASS] input validation: invalid configs rejected before Flash erase/program; previous record retained");
}

static void test_corrupt_record_fields(void)
{
    static const struct {
        size_t offset;
        const char *name;
    } corruptions[] = {
        {0u, "magic"},
        {4u, "format"},
        {6u, "payload length"},
        {8u, "sequence/header CRC coverage"},
        {RECORD_HEADER_BYTES, "payload"},
        {RECORD_CRC_OFFSET, "CRC"},
        {RECORD_COMMIT_PAGE_OFFSET, "commit marker"}
    };
    uint8_t newest_slot[FLASH_SECTOR_SIZE];

    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(60.0f); /* slot 0, older */
    save_config(61.0f); /* slot 1, newer */
    memcpy(newest_slot, sim_flash + SLOT1_OFFSET, sizeof(newest_slot));

    for (size_t i=0;i<sizeof(corruptions)/sizeof(corruptions[0]);i++) {
        memcpy(sim_flash + SLOT1_OFFSET, newest_slot, sizeof(newest_slot));
        sim_flash[SLOT1_OFFSET + corruptions[i].offset] ^= 0x01u;
        runtime_config = make_config(60.0f);
        simulate_reboot_and_check(&runtime_config);
        printf("[PASS] integrity fallback: corruption in %s\n", corruptions[i].name);
    }
}

static void test_semantically_invalid_payload_with_valid_crc(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(62.0f); /* older slot 0 */
    save_config(63.0f); /* newer slot 1 */

    /* Payload offset 70 is gyro_lpf1_hz. Keep CRC valid but violate its range. */
    uint8_t *newest = sim_flash + SLOT1_OFFSET;
    newest[RECORD_HEADER_BYTES + 70u] = 0u;
    newest[RECORD_HEADER_BYTES + 71u] = 0u;
    write_u32_le(newest + RECORD_CRC_OFFSET,
                 test_crc32(newest, RECORD_CRC_OFFSET));

    runtime_config = make_config(62.0f);
    simulate_reboot_and_check(&runtime_config);
    puts("[PASS] semantic integrity: valid CRC cannot bypass production config validation");
}

static void test_sequence_wraparound(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(80.0f); /* slot 0 */
    save_config(81.0f); /* slot 1 */
    rewrite_slot_sequence(SLOT0_OFFSET, UINT32_MAX);
    rewrite_slot_sequence(SLOT1_OFFSET, 0u);

    runtime_config = make_config(81.0f);
    simulate_reboot_and_check(&runtime_config);

    runtime_config = make_config(82.0f);
    assert(fc_config_flash_save(true));
    simulate_reboot_and_check(&runtime_config);
    puts("[PASS] sequence: wraparound from UINT32_MAX to zero and subsequent save");
}

static void assert_runtime_matches(const fc_config_t *expected)
{
    fc_config_t actual;
    assert(fc_config_capture(&actual));
    assert_config_equal(&actual, expected);
}

static void test_config_apply_and_rollback(void)
{
    const fc_config_t baseline = make_config(90.0f);
    fc_config_t candidate = make_config(91.0f);
    candidate.advanced.ff_gain_milli[0] += 25u;
    candidate.advanced.iterm_relax_rate_dhz += 5u;
    candidate.advanced.anti_gravity_boost_milli += 50u;
    candidate.filters.gyro_lpf1_hz += 10u;
    candidate.filters.gyro_lpf2_hz += 10u;
    candidate.filters.dterm_lpf_hz += 10u;
    candidate.filters.dynamic_notch_q_x100 += 25u;
    candidate.filters.dynamic_notch_min_hz += 10u;
    candidate.filters.dynamic_notch_max_hz += 10u;
    assert(fc_config_validate(&candidate));

    runtime_config = baseline;
    assert(fc_config_apply(&candidate));
    assert_runtime_matches(&candidate);
    puts("[PASS] integration: production fc_config_apply updates PID, advanced tuning, filters and rates");

    runtime_config = baseline;
    fail_pid_axis_once = 1u; /* axis 0 changes; axis 1 rejects; rollback must restore all axes */
    assert(!fc_config_apply(&candidate));
    assert_runtime_matches(&baseline);

    runtime_config = baseline;
    fail_tuning_once = true;
    assert(!fc_config_apply(&candidate));
    assert_runtime_matches(&baseline);

    runtime_config = baseline;
    fail_filter_once = true;
    assert(!fc_config_apply(&candidate));
    assert_runtime_matches(&baseline);

    runtime_config = baseline;
    fail_rates_once = true;
    assert(!fc_config_apply(&candidate));
    assert_runtime_matches(&baseline);

    puts("[PASS] integration: PID, tuning, filter and rate setter failures roll back the complete runtime config");
}

static void test_both_slots_invalid(void)
{
    fc_config_t restored;
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(70.0f);
    save_config(71.0f);
    sim_flash[SLOT0_OFFSET] ^= 0x01u;
    sim_flash[SLOT1_OFFSET] ^= 0x01u;
    memset(&restored, 0xA5, sizeof(restored));
    fc_config_t sentinel = restored;
    assert(!fc_config_flash_load(&restored));
    assert(memcmp(&restored, &sentinel, sizeof(restored)) == 0);
    puts("[PASS] integrity: both slots invalid; load fails without modifying output");
}

int main(void)
{
    test_empty_flash_and_round_trip();
    test_power_loss_points();
    test_flash_safe_rejection();
    test_invalid_numeric_values();
    test_corrupt_record_fields();
    test_semantically_invalid_payload_with_valid_crc();
    test_sequence_wraparound();
    test_both_slots_invalid();
    test_config_apply_and_rollback();

    puts("[PASS] integration boundary: production capture/validate/apply; attitude runtime is mocked with setter fault injection");
    puts("HOST FLASH TESTS: PASS");
    puts("TEST LEVEL: host-side functional/unit simulation; hardware-in-the-loop not performed");
    return 0;
}
