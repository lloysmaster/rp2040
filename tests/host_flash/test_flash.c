#include <assert.h>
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
/* Keep the simulated power cut before the record's commit marker. */
#define TEST_RECORD_COMMIT_OFFSET (12u + 106u + 4u)

uint8_t sim_flash[FLASH_BYTES];
static fc_config_t runtime_config;
static jmp_buf power_cut_env;
static bool power_cut_enabled;
static bool reject_flash_operation;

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
    memset(sim_flash + offset, 0xFF, count);
}

void flash_range_program(uint32_t offset, const uint8_t *data, size_t count)
{
    assert(offset % FLASH_PAGE_SIZE == 0);
    assert(count == FLASH_PAGE_SIZE);
    assert(offset + count <= FLASH_BYTES);
    if (power_cut_enabled) {
        /* Simulate power loss before the commit marker is programmed. */
        for (size_t i=0;i<TEST_RECORD_COMMIT_OFFSET;i++) sim_flash[offset+i] &= data[i];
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
        c.pid[i].kp = 100.0f + seed + (float)i;
        c.pid[i].ki = 70.0f + seed + (float)i;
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
    c.rates.base_rate_dps = 200.0f;
    c.rates.rc_rate = 1.0f;
    c.rates.expo = 0.20f;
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
        /* Match the precision used by the on-Flash integer representation. */
        if (!float_near(a->pid[i].kp, b->pid[i].kp, 0.126f)) {
            const uint8_t *slot0 = sim_flash + SLOT0_OFFSET;
            const uint8_t *slot1 = sim_flash + SLOT1_OFFSET;
            const uint32_t raw0 = (uint32_t)slot0[12] | ((uint32_t)slot0[13] << 8) |
                                  ((uint32_t)slot0[14] << 16) | ((uint32_t)slot0[15] << 24);
            const uint32_t raw1 = (uint32_t)slot1[12] | ((uint32_t)slot1[13] << 8) |
                                  ((uint32_t)slot1[14] << 16) | ((uint32_t)slot1[15] << 24);
            fprintf(stderr, "PID[%u].kp mismatch: restored=%.9g expected=%.9g delta=%.9g\n",
                    i, (double)a->pid[i].kp, (double)b->pid[i].kp,
                    (double)(a->pid[i].kp - b->pid[i].kp));
            fprintf(stderr, "raw slot0 kp=%u slot1 kp=%u; expected encoded kp=%u\n",
                    (unsigned)raw0, (unsigned)raw1, (unsigned)(b->pid[i].kp * 4.0f + 0.5f));
            assert(!"PID kp round-trip mismatch");
        }
        assert(float_near(a->pid[i].ki, b->pid[i].ki, 0.126f));   /* 1/4 */
        assert(float_near(a->pid[i].kd, b->pid[i].kd, 0.00051f)); /* 1/1000 */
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

int main(void)
{
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    fc_config_t restored;

    assert(!fc_config_flash_load(&restored));                 /* empty flash */
    runtime_config = make_config(0.0f);
    assert(!fc_config_flash_save(false));                     /* armed save denied */
    assert(fc_config_flash_save(true));                       /* first slot */
    simulate_reboot_and_check(&runtime_config);
    assert(sim_flash[SLOT0_OFFSET] != 0xFF);

    runtime_config = make_config(1.0f);
    assert(fc_config_flash_save(true));                       /* alternate slot */
    simulate_reboot_and_check(&runtime_config);
    assert(sim_flash[SLOT1_OFFSET] != 0xFF);

    /* Power loss halfway through the next page: prior committed slot survives. */
    runtime_config = make_config(2.0f);
    power_cut_enabled = true;
    assert(!fc_config_flash_save(true));
    power_cut_enabled = false;
    /* The second slot remains the last committed generation. */
    runtime_config = make_config(1.0f);
    simulate_reboot_and_check(&runtime_config);

    /* A complete save after the interrupted attempt reuses the erased slot. */
    runtime_config = make_config(2.0f);
    assert(fc_config_flash_save(true));
    simulate_reboot_and_check(&runtime_config);

    /* A failed flash-safe operation must leave the newest committed slot intact. */
    reject_flash_operation = true;
    runtime_config = make_config(3.0f);
    assert(!fc_config_flash_save(true));
    reject_flash_operation = false;
    runtime_config = make_config(2.0f);
    simulate_reboot_and_check(&runtime_config);

    /* Corrupt newest slot; loader must fall back to the previous valid slot. */
    sim_flash[SLOT0_OFFSET + 20] ^= 0x01;
    runtime_config = make_config(1.0f);
    simulate_reboot_and_check(&runtime_config);

    puts("HOST FLASH TESTS: PASS");
    return 0;
}
