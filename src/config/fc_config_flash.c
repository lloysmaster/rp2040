#include "config/fc_config_flash.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "pico/flash.h"
#include "pico/platform.h"

#ifndef PICO_FLASH_SIZE_BYTES
#error "PICO_FLASH_SIZE_BYTES must be supplied by the selected board definition"
#endif

#define FC_FLASH_SECTOR_SIZE  FLASH_SECTOR_SIZE
#define FC_FLASH_PAGE_SIZE    FLASH_PAGE_SIZE
#define FC_FLASH_RESERVED     (FC_FLASH_SECTOR_SIZE * FC_FLASH_SLOT_COUNT)
#define FC_FLASH_MAGIC        0x31434652u /* RFC1 */
#define FC_FLASH_COMMIT       0xC04D17EDu
#define FC_FLASH_FORMAT       1u
#define FC_FLASH_WRITE_TIMEOUT_MS 1000u

/* Serialized payload uses explicit little-endian integer fields; never dump C structs. */
#define FC_PAYLOAD_BYTES 106u
#define FC_HEADER_BYTES  12u
#define FC_CRC_OFFSET    (FC_HEADER_BYTES + FC_PAYLOAD_BYTES)
#define FC_RECORD_BYTES  (FC_CRC_OFFSET + 4u)
#define FC_COMMIT_PAGE_OFFSET FC_FLASH_PAGE_SIZE

_Static_assert((PICO_FLASH_SIZE_BYTES % FC_FLASH_SECTOR_SIZE) == 0,
               "Board Flash size must be erase-sector aligned");
_Static_assert(FC_RECORD_BYTES <= FC_FLASH_PAGE_SIZE,
               "Configuration data must fit in one Flash program page");
_Static_assert((FC_FLASH_PAGE_SIZE * 2u) <= FC_FLASH_SECTOR_SIZE,
               "Configuration data and commit pages must fit in one erase sector");

typedef struct {
    uint32_t offset;
    uint8_t page[FC_FLASH_PAGE_SIZE] __attribute__((aligned(4)));
} flash_write_args_t;

typedef struct {
    bool valid;
    uint32_t sequence;
    uint8_t slot;
    fc_config_t config;
} slot_record_t;

static uint32_t read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
    p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
}
static uint32_t crc32(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i=0u; i<length; ++i) {
        crc ^= data[i];
        for (uint8_t bit=0u; bit<8u; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}
static bool put_scaled_u32(uint8_t *dst, float value, float scale)
{
    if (!(value >= 0.0f)) return false;
    const double scaled = (double)value * (double)scale + 0.5;
    if (!(scaled >= 0.0) || scaled > 4294967295.0) return false;
    put_u32(dst, (uint32_t)scaled);
    return true;
}
static bool encode_config(uint8_t *p, const fc_config_t *c)
{
    for (uint8_t axis=0u; axis<3u; ++axis) {
        if (!put_scaled_u32(p, c->pid[axis].kp, 4.0f)) return false;
        p += 4;
        if (!put_scaled_u32(p, c->pid[axis].ki, 4.0f)) return false;
        p += 4;
        if (!put_scaled_u32(p, c->pid[axis].kd, 1000.0f)) return false;
        p += 4;
        if (!put_scaled_u32(p, c->pid[axis].kff, 1000.0f)) return false;
        p += 4;
    }
    for (uint8_t axis=0u; axis<3u; ++axis) { put_u16(p,c->advanced.ff_gain_milli[axis]); p+=2; }
    for (uint8_t axis=0u; axis<3u; ++axis) { put_u16(p,c->advanced.ff_limit[axis]); p+=2; }
    *p++=c->advanced.iterm_relax_mask;
    put_u16(p,c->advanced.iterm_relax_rate_dhz); p+=2;
    *p++=c->advanced.anti_gravity_enabled ? 1u : 0u;
    put_u16(p,c->advanced.anti_gravity_throttle_delta); p+=2;
    put_u16(p,c->advanced.anti_gravity_boost_milli); p+=2;
    put_u16(p,c->advanced.anti_gravity_decay_ms); p+=2;
    put_u16(p,c->filters.gyro_lpf1_hz); p+=2;
    put_u16(p,c->filters.gyro_lpf2_hz); p+=2;
    put_u16(p,c->filters.dterm_lpf_hz); p+=2;
    put_u16(p,c->filters.dynamic_notch_q_x100); p+=2;
    put_u16(p,c->filters.dynamic_notch_min_hz); p+=2;
    put_u16(p,c->filters.dynamic_notch_max_hz); p+=2;
    if (!put_scaled_u32(p, c->rates.base_rate_dps, 1000.0f)) return false;
    p += 4;
    if (!put_scaled_u32(p, c->rates.rc_rate, 100000.0f)) return false;
    p += 4;
    if (!put_scaled_u32(p, c->rates.expo, 100000.0f)) return false;
    p += 4;
    for (uint8_t axis=0u; axis<3u; ++axis) {
        if (!put_scaled_u32(p,c->rates.super_rate[axis],100000.0f)) return false;
        p+=4;
    }
    return true;
}
static bool decode_config(fc_config_t *c, const uint8_t *p)
{
    if (p[63] > 1u) return false;
    memset(c,0,sizeof(*c));
    c->schema_version=FC_CONFIG_SCHEMA_VERSION;
    for (uint8_t axis=0u; axis<3u; ++axis) {
        c->pid[axis].kp=(float)read_u32(p)/4.0f; p+=4;
        c->pid[axis].ki=(float)read_u32(p)/4.0f; p+=4;
        c->pid[axis].kd=(float)read_u32(p)/1000.0f; p+=4;
        c->pid[axis].kff=(float)read_u32(p)/1000.0f; p+=4;
    }
    for (uint8_t axis=0u; axis<3u; ++axis) { c->advanced.ff_gain_milli[axis]=read_u16(p); p+=2; }
    for (uint8_t axis=0u; axis<3u; ++axis) { c->advanced.ff_limit[axis]=read_u16(p); p+=2; }
    c->advanced.iterm_relax_mask=*p++;
    c->advanced.iterm_relax_rate_dhz=read_u16(p); p+=2;
    c->advanced.anti_gravity_enabled=*p++ != 0u;
    c->advanced.anti_gravity_throttle_delta=read_u16(p); p+=2;
    c->advanced.anti_gravity_boost_milli=read_u16(p); p+=2;
    c->advanced.anti_gravity_decay_ms=read_u16(p); p+=2;
    c->filters.gyro_lpf1_hz=read_u16(p); p+=2;
    c->filters.gyro_lpf2_hz=read_u16(p); p+=2;
    c->filters.dterm_lpf_hz=read_u16(p); p+=2;
    c->filters.dynamic_notch_q_x100=read_u16(p); p+=2;
    c->filters.dynamic_notch_min_hz=read_u16(p); p+=2;
    c->filters.dynamic_notch_max_hz=read_u16(p); p+=2;
    c->rates.base_rate_dps=(float)read_u32(p)/1000.0f; p+=4;
    c->rates.rc_rate=(float)read_u32(p)/100000.0f; p+=4;
    c->rates.expo=(float)read_u32(p)/100000.0f; p+=4;
    for (uint8_t axis=0u; axis<3u; ++axis) { c->rates.super_rate[axis]=(float)read_u32(p)/100000.0f; p+=4; }
    return fc_config_validate(c);
}
static uint32_t slot_offset(uint8_t slot)
{
    return (uint32_t)PICO_FLASH_SIZE_BYTES - FC_FLASH_RESERVED +
           (uint32_t)slot * FC_FLASH_SECTOR_SIZE;
}
static bool read_slot_data(uint8_t slot, slot_record_t *out)
{
    const uint32_t offset=slot_offset(slot);
    const uint8_t *raw=(const uint8_t *)(XIP_BASE+offset);
    if (read_u32(raw)!=FC_FLASH_MAGIC ||
        read_u16(raw+4)!=FC_FLASH_FORMAT ||
        read_u16(raw+6)!=FC_PAYLOAD_BYTES ||
        read_u32(raw+FC_CRC_OFFSET)!=crc32(raw,FC_CRC_OFFSET)) return false;
    fc_config_t candidate;
    if (!decode_config(&candidate,raw+FC_HEADER_BYTES)) return false;
    out->valid=true;
    out->sequence=read_u32(raw+8);
    out->slot=slot;
    out->config=candidate;
    return true;
}
static bool read_slot(uint8_t slot, slot_record_t *out)
{
    const uint32_t commit_offset=slot_offset(slot)+FC_COMMIT_PAGE_OFFSET;
    const uint8_t *commit=(const uint8_t *)(XIP_BASE+commit_offset);
    return read_u32(commit)==FC_FLASH_COMMIT && read_slot_data(slot,out);
}
static bool sequence_newer(uint32_t a,uint32_t b)
{
    return (int32_t)(a-b)>0;
}
bool fc_config_flash_load(fc_config_t *config)
{
    if (config==NULL) return false;
    slot_record_t a={0},b={0};
    const bool va=read_slot(0u,&a), vb=read_slot(1u,&b);
    if (!va && !vb) return false;
    const slot_record_t *chosen = (!vb || (va && sequence_newer(a.sequence,b.sequence))) ? &a : &b;
    *config=chosen->config;
    return true;
}
static void __not_in_flash_func(erase_and_program_data_page)(void *param)
{
    flash_write_args_t *args=(flash_write_args_t *)param;
    flash_range_erase(args->offset,FC_FLASH_SECTOR_SIZE);
    flash_range_program(args->offset,args->page,FC_FLASH_PAGE_SIZE);
}
static void __not_in_flash_func(program_flash_page)(void *param)
{
    flash_write_args_t *args=(flash_write_args_t *)param;
    flash_range_program(args->offset,args->page,FC_FLASH_PAGE_SIZE);
}
bool fc_config_flash_save(bool disarmed)
{
    if (!disarmed || FC_RECORD_BYTES>FC_FLASH_PAGE_SIZE ||
        (PICO_FLASH_SIZE_BYTES<FC_FLASH_RESERVED)) return false;
    fc_config_t config;
    if (!fc_config_capture(&config) || !fc_config_validate(&config)) return false;

    slot_record_t a={0},b={0};
    const bool va=read_slot(0u,&a), vb=read_slot(1u,&b);
    const slot_record_t *newest=NULL;
    if (va && vb) newest=sequence_newer(a.sequence,b.sequence)?&a:&b;
    else if (va) newest=&a;
    else if (vb) newest=&b;

    uint8_t target_slot = newest==NULL ? 0u : (uint8_t)(newest->slot ^ 1u);
    uint32_t sequence = newest==NULL ? 1u : newest->sequence+1u;

    flash_write_args_t args;
    memset(args.page,0xFF,sizeof(args.page));
    put_u32(args.page,FC_FLASH_MAGIC);
    put_u16(args.page+4,FC_FLASH_FORMAT);
    put_u16(args.page+6,FC_PAYLOAD_BYTES);
    put_u32(args.page+8,sequence);
    if (!encode_config(args.page+FC_HEADER_BYTES,&config)) return false;
    put_u32(args.page+FC_CRC_OFFSET,crc32(args.page,FC_CRC_OFFSET));
    args.offset=slot_offset(target_slot);

    /* Phase 1: erase the inactive slot and program only the data page. */
    if (flash_safe_execute(erase_and_program_data_page,&args,FC_FLASH_WRITE_TIMEOUT_MS)!=0)
        return false;

    /* Verify structure, CRC and semantics before making the record valid. */
    slot_record_t data_verify={0};
    if (!read_slot_data(target_slot,&data_verify) || data_verify.sequence!=sequence)
        return false;

    /* Phase 2: commit in a separate, previously erased Flash page. */
    memset(args.page,0xFF,sizeof(args.page));
    put_u32(args.page,FC_FLASH_COMMIT);
    args.offset=slot_offset(target_slot)+FC_COMMIT_PAGE_OFFSET;
    if (flash_safe_execute(program_flash_page,&args,FC_FLASH_WRITE_TIMEOUT_MS)!=0)
        return false;

    slot_record_t verify={0};
    if (!read_slot(target_slot,&verify) || verify.sequence!=sequence)
        return false;
    return true;
}
