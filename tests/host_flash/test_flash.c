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
#define RECORD_COMMIT_OFFSET (RECORD_CRC_OFFSET + 4u)
#define RECORD_END_OFFSET (RECORD_COMMIT_OFFSET + 4u)

uint8_t sim_flash[FLASH_BYTES];
static fc_config_t runtime_config;
static jmp_buf power_cut_env;
static bool power_cut_enabled;
static size_t power_cut_after_bytes;
static bool reject_flash_operation;
static unsigned erase_calls;
static unsigned program_calls;

bool fc_config_capture(fc_config_t *out)
{
    if (!out) return false;
    *out = runtime_config;
    return true;
}

bool fc_config_validate(const fc_config_t *c)
{
    if (!c || c->schema_version != FC_CONFIG_SCHEMA_VERSION) return false;
    for (unsigned i=0;i<3;i++) {
        if (c->pid[i].kp < 0 || c->pid[i].ki < 0 ||
            c->pid[i].kd < 0 || c->pid[i].kff < 0 ||
            c->advanced.ff_limit[i] == 0 ||
            c->rates.super_rate[i] < 0) return false;
    }
    return c->advanced.iterm_relax_mask <= 7 &&
           c->filters.dynamic_notch_min_hz <= c->filters.dynamic_notch_max_hz;
}

void flash_range_erase(uint32_t offset, size_t count)
{
    assert(offset % FLASH_SECTOR_SIZE == 0);
    assert(count == FLASH_SECTOR_SIZE);
    assert(offset + count <= FLASH_BYTES);
    erase_calls++;
    memset(sim_flash + offset, 0xFF, count);
}

void flash_range_program(uint32_t offset, const uint8_t *data, size_t count)
{
    assert(offset % FLASH_PAGE_SIZE == 0);
    assert(count == FLASH_PAGE_SIZE);
    assert(offset + count <= FLASH_BYTES);
    program_calls++;
    if (power_cut_enabled) {
        const size_t partial = power_cut_after_bytes < count ? power_cut_after_bytes : count;
        for (size_t i=0;i<partial;i++) sim_flash[offset+i] &= data[i];
        longjmp(power_cut_env, 1);
    }
    for (size_t i=0;i<count;i++) {
        assert((sim_flash[offset+i] & data[i]) == data[i]);
        sim_flash[offset+i] &= data[i];
    }
}

int flash_safe_execute(void (*func)(void *), void *param, uint32_t timeout_ms)
{
    assert(timeout_ms > 0);
    if (reject_flash_operation) return -1;
    if (setjmp(power_cut_env) != 0) {
        power_cut_enabled = false;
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
    static const size_t cut_points[] = {
        0u, 1u, 8u, 11u, 12u, 32u, 64u,
        RECORD_CRC_OFFSET - 1u, RECORD_CRC_OFFSET,
        RECORD_COMMIT_OFFSET - 1u, RECORD_COMMIT_OFFSET
    };

    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(10.0f); /* slot 0 */
    save_config(11.0f); /* slot 1; this must survive every interrupted update */

    for (size_t i=0;i<sizeof(cut_points)/sizeof(cut_points[0]);i++) {
        runtime_config = make_config(20.0f + (float)i);
        power_cut_after_bytes = cut_points[i];
        power_cut_enabled = true;
        assert(!fc_config_flash_save(true));
        power_cut_enabled = false;
        runtime_config = make_config(11.0f);
        simulate_reboot_and_check(&runtime_config);
    }

    save_config(30.0f); /* a later complete save must recover and reuse the other slot */
    puts("[PASS] recovery: interrupted page programming before/during record fields");
}

static void test_flash_safe_rejection(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(40.0f);
    reject_flash_operation = true;
    runtime_config = make_config(41.0f);
    assert(!fc_config_flash_save(true));
    reject_flash_operation = false;
    runtime_config = make_config(40.0f);
    simulate_reboot_and_check(&runtime_config);
    puts("[PASS] execution failure: flash_safe_execute rejection preserves committed data");
}

static void test_invalid_numeric_values(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(50.0f);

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

    /* Structurally invalid configs must be rejected before any erase/program. */
    unsigned erases_before = erase_calls;
    unsigned programs_before = program_calls;

    runtime_config = make_config(51.0f);
    runtime_config.schema_version++;
    assert(!fc_config_flash_save(true));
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

    runtime_config = make_config(50.0f);
    simulate_reboot_and_check(&runtime_config);
    puts("[PASS] input validation: numeric and structural invalid configs rejected before Flash erase/program");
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
        {RECORD_COMMIT_OFFSET, "commit marker"}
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

static void test_both_slots_invalid(void)
{
    fc_config_t restored;
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    save_config(70.0f);
    save_config(71.0f);
    sim_flash[SLOT0_OFFSET] ^= 0x01u;
    sim_flash[SLOT1_OFFSET] ^= 0x01u;
    assert(!fc_config_flash_load(&restored));
    puts("[PASS] integrity: load fails cleanly when both slots are invalid");
}

int main(void)
{
    test_empty_flash_and_round_trip();
    test_power_loss_points();
    test_flash_safe_rejection();
    test_invalid_numeric_values();
    test_corrupt_record_fields();
    test_both_slots_invalid();

    puts("HOST FLASH TESTS: PASS");
    puts("TEST LEVEL: host-side functional/unit simulation; hardware-in-the-loop not performed");
    return 0;
}
