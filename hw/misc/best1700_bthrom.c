/*
 * BES best1700 BTH core boot ROM stand-in
 *
 * The sensor hub firmware the BTHC0 core runs (vela_sensor.bin) calls into
 * the core's mask ROM at 0x03000000 through veneers (ldr pc, =0x03xxxxxx,
 * at 0x0c000830 and 0x0c24c3b0) and passes a few ROM functions around as
 * callbacks. No ROM image is available, so this device provides one: every
 * entry point the firmware uses gets a stub, and the stubs either do the
 * job in Thumb code (interrupt masking, the system timer) or hand their
 * arguments to QEMU through a small hypercall window, where the function is
 * implemented in C. Everything else in the ROM is UDF, so a call to an
 * entry point not listed here faults where it can be seen.
 *
 * What each entry point does is read from the firmware's call sites:
 *  - libc: memset (1542 calls, mostly with c = 0), memcpy and memmove (the
 *    firmware wraps them in its own checks), strcmp, strlen, memchr
 *  - hal_trace_printf(attr, fmt, ...): the trace output, sent to the
 *    best1700_bth_log trace event line by line
 *  - int_lock/int_unlock and a second lock pair around BTH_CMU updates:
 *    PRIMASK save/disable/restore
 *  - hal_sys_timer_get: the 16 kHz AON system timer (AON_CMU 0x50); the
 *    millisecond and microsecond to tick conversions; the busy-wait delays
 *    return at once
 *  - the idle loop's sleep: the check that picks a sleep mode returns 0
 *    and the sleep itself is a WFI
 *  - hal_norflash_get_size: 8 MB (bes_chip_flash_init asserts that size);
 *    the geometry query: 64 KB blocks, 4 KB sectors, 256-byte pages
 *    (bes_flash.c asserts the last two)
 *  - hal_cmu_get_crystal_freq: 24 MHz; the sleep timer calibration
 *    (crystal cycles against slow ticks) reports the nominal ratio
 * The rest are initialisation helpers whose return values the firmware
 * ignores or treats 0 as success; they are logged (best1700_bth_rom) and
 * return 0.
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "hw/misc/best1700_bthrom.h"
#include "trace.h"

#define ROM_SIZE            0x10000
#define ROM_DISPATCH        0xF000      /* hypercall dispatcher */
#define HC_ARGS             0x00        /* guest: pointer to r0..r3, stack */
#define HC_CALL             0x04        /* guest: function id, runs it */

#define AON_SYS_TIMER       0x40080050  /* hal_sys_timer_get */
#define SYS_TIMER_HZ        16000
#define XTAL_HZ             24000000    /* the AP's hal_cmu tables */

typedef enum {
    ROM_HC,             /* hypercall */
    ROM_RET,            /* bx lr */
    ROM_INT_LOCK,       /* mrs r0, primask; cpsid i; bx lr */
    ROM_INT_UNLOCK,     /* msr primask, r0; bx lr */
    ROM_TIMER_GET,      /* r0 = AON system timer */
    ROM_WFI,            /* wfi; movs r0, #0; bx lr */
    ROM_RET0,           /* movs r0, #0; bx lr */
} RomKind;

enum {
    F_MEMSET = 1, F_MEMCHR, F_MEMCPY, F_MEMMOVE, F_MEMCMP,
    F_STRCMP, F_STRNCMP, F_STRLEN, F_STRNLEN, F_STRCPY, F_STRCHR, F_STRRCHR,
    F_STRCHRNUL, F_STRSTR, F_TRACE, F_MS_TO_TICKS, F_US_TO_TICKS, F_DELAY,
    F_FLASH_SIZE, F_XTAL_HZ, F_SYSTICK_HZ, F_SLOW_CALIB, F_FLASH_GEOMETRY,
    F_OTHER,
};

typedef struct RomEntry {
    uint32_t addr;
    RomKind kind;
    int fn;
    const char *name;
} RomEntry;

static const RomEntry rom_entries[] = {
    { 0x03000440, ROM_HC, F_MEMSET, "memset" },
    { 0x03000470, ROM_HC, F_MEMCHR, "memchr" },
    { 0x03000510, ROM_HC, F_MEMCPY, "memcpy" },
    { 0x0300061c, ROM_HC, F_MEMMOVE, "memmove" },
    { 0x03000658, ROM_HC, F_STRCMP, "strcmp" },
    { 0x03000840, ROM_HC, F_STRLEN, "strlen" },
    { 0x030025c0, ROM_HC, F_TRACE, "hal_trace_printf" },
    { 0x03002638, ROM_INT_LOCK, 0, "int_lock" },
    { 0x03002646, ROM_INT_UNLOCK, 0, "int_unlock" },
    { 0x030029e0, ROM_INT_LOCK, 0, "lock" },
    { 0x03002a08, ROM_INT_UNLOCK, 0, "unlock" },
    { 0x03002b88, ROM_TIMER_GET, 0, "hal_sys_timer_get" },
    { 0x03002d74, ROM_HC, F_MS_TO_TICKS, "ms_to_ticks" },
    { 0x03002da8, ROM_HC, F_US_TO_TICKS, "us_to_ticks" },
    { 0x03002ba0, ROM_HC, F_DELAY, "hal_sys_timer_delay" },
    { 0x03002bb4, ROM_HC, F_DELAY, "delay_us" },
    { 0x03005c88, ROM_HC, F_DELAY, "delay_us2" },
    { 0x03002a2c, ROM_RET, 0, "init_a" },
    { 0x03002a2e, ROM_RET, 0, "init_b" },
    { 0x03002a30, ROM_HC, F_OTHER, "init_c" },
    { 0x03001194, ROM_HC, F_FLASH_SIZE, "hal_norflash_get_size" },
    /* not identified yet: logged, return 0 */
    { 0x03000504, ROM_HC, F_OTHER, "rom_03000504" },
    { 0x03000d4c, ROM_HC, F_FLASH_GEOMETRY, "hal_norflash_get_geometry" },
    { 0x0300113c, ROM_HC, F_OTHER, "rom_0300113c" },
    { 0x03001158, ROM_HC, F_OTHER, "rom_03001158" },
    { 0x030011a4, ROM_HC, F_OTHER, "hal_norflash_open" },
    { 0x030016f8, ROM_HC, F_OTHER, "flash_cb_030016f8" },
    { 0x03001834, ROM_HC, F_OTHER, "flash_cb_03001834" },
    { 0x03002650, ROM_HC, F_OTHER, "rom_03002650" },
    { 0x0300265c, ROM_HC, F_OTHER, "rom_0300265c" },
    { 0x03002680, ROM_HC, F_OTHER, "rom_03002680" },
    { 0x03002a48, ROM_HC, F_OTHER, "rom_03002a48" },
    { 0x03002a94, ROM_HC, F_OTHER, "rom_03002a94" },
    { 0x03002b50, ROM_HC, F_XTAL_HZ, "hal_cmu_get_crystal_freq" },
    { 0x03002b58, ROM_HC, F_SYSTICK_HZ, "hal_sys_timer_systick_hz" },
    { 0x03002b94, ROM_HC, F_OTHER, "rom_03002b94" },
    { 0x03002d40, ROM_HC, F_OTHER, "rom_03002d40" },
    { 0x03002de4, ROM_HC, F_OTHER, "rom_03002de4" },
    { 0x030042cc, ROM_HC, F_OTHER, "rom_030042cc" },
    { 0x0300442c, ROM_HC, F_OTHER, "norflash_api_register" },
    { 0x03004820, ROM_HC, F_OTHER, "rom_03004820" },
    { 0x0300487c, ROM_HC, F_OTHER, "rom_0300487c" },
    { 0x03004888, ROM_HC, F_OTHER, "rom_03004888" },
    { 0x0300489a, ROM_HC, F_OTHER, "rom_0300489a" },
    { 0x030048c8, ROM_HC, F_OTHER, "rom_030048c8" },
    { 0x03004a8c, ROM_HC, F_OTHER, "rom_03004a8c" },
    { 0x03005b10, ROM_WFI, 0, "hal_sleep_enter" },
    { 0x03005b4c, ROM_RET0, 0, "hal_sleep_check" },
    { 0x03005c1c, ROM_HC, F_SLOW_CALIB, "slow_timer_calib" },
    { 0x03005e08, ROM_HC, F_OTHER, "cb_03005e08" },
};

/*
 * Revision-1 BTH mask ROM (observed in r62 vela_sensor.bin, 4 MiB flash,
 * METAL_ID 1; entry points derived from the firmware's 0x03xxxxxx veneers).
 */
static const RomEntry rom_entries_v1[] = {
    { 0x03000440, ROM_HC, F_MEMCHR, "memchr" },
    { 0x030004e0, ROM_HC, F_MEMCPY, "memcpy" },
    { 0x03000634, ROM_HC, F_MEMSET, "memset" },
    { 0x030006e0, ROM_HC, F_MEMMOVE, "memmove" },
    { 0x03000754, ROM_HC, F_MEMCMP, "memcmp" },
    { 0x030007c0, ROM_HC, F_STRCMP, "strcmp" },
    { 0x0300097c, ROM_HC, F_STRCPY, "strcpy" },
    { 0x03000ac0, ROM_HC, F_STRLEN, "strlen" },
    { 0x03000b9c, ROM_HC, F_STRCHR, "strchr" },
    { 0x03000c20, ROM_HC, F_STRRCHR, "strrchr" },
    { 0x03000cac, ROM_HC, F_STRNCMP, "strncmp" },
    { 0x03000d40, ROM_HC, F_STRNLEN, "strnlen" },
    { 0x03000da8, ROM_HC, F_STRCHRNUL, "strchrnul" },
    { 0x030012c8, ROM_HC, F_FLASH_GEOMETRY, "hal_norflash_get_geometry" },
    { 0x0300172c, ROM_HC, F_OTHER, "rom_0300172c" },
    { 0x03001748, ROM_HC, F_OTHER, "rom_03001748" },
    { 0x03001784, ROM_HC, F_FLASH_SIZE, "hal_norflash_get_size" },
    { 0x03001794, ROM_HC, F_OTHER, "hal_norflash_open" },
    { 0x03002bd4, ROM_HC, F_TRACE, "hal_trace_printf" },
    { 0x03002c50, ROM_INT_LOCK, 0, "int_lock" },
    { 0x03002c5e, ROM_INT_UNLOCK, 0, "int_unlock" },
    { 0x03002c68, ROM_HC, F_OTHER, "rom_03002c68" },
    { 0x03002c74, ROM_HC, F_OTHER, "rom_03002c74" },
    { 0x03002c98, ROM_HC, F_OTHER, "rom_03002c98" },
    { 0x03002ff8, ROM_INT_LOCK, 0, "lock" },
    { 0x03003020, ROM_INT_UNLOCK, 0, "unlock" },
    { 0x03003044, ROM_RET, 0, "init_a" },
    { 0x03003046, ROM_RET, 0, "init_b" },
    { 0x03003138, ROM_HC, F_XTAL_HZ, "hal_cmu_get_crystal_freq" },
    { 0x03003140, ROM_HC, F_SYSTICK_HZ, "hal_sys_timer_systick_hz" },
    { 0x03003148, ROM_HC, F_OTHER, "rom_03003148" },
    { 0x0300315a, ROM_RET0, 0, "hal_sleep_check" },
    { 0x030031b0, ROM_HC, F_OTHER, "rom_030031b0" },
    { 0x030032c0, ROM_TIMER_GET, 0, "hal_sys_timer_get" },
    { 0x030032cc, ROM_HC, F_OTHER, "rom_030032cc" },
    { 0x030032d8, ROM_HC, F_DELAY, "hal_sys_timer_delay" },
    { 0x030032ec, ROM_HC, F_DELAY, "delay_us" },
    { 0x03003478, ROM_HC, F_OTHER, "rom_03003478" },
    { 0x030034ac, ROM_HC, F_MS_TO_TICKS, "ms_to_ticks" },
    { 0x030034e0, ROM_HC, F_US_TO_TICKS, "us_to_ticks" },
    { 0x0300351c, ROM_HC, F_OTHER, "rom_0300351c" },
    { 0x03004b4c, ROM_HC, F_OTHER, "rom_03004b4c" },
    { 0x03004cbc, ROM_HC, F_OTHER, "norflash_api_register" },
    { 0x030050b8, ROM_HC, F_OTHER, "rom_030050b8" },
    { 0x03005118, ROM_HC, F_OTHER, "rom_03005118" },
    { 0x03005124, ROM_HC, F_OTHER, "rom_03005124" },
    { 0x03005150, ROM_HC, F_OTHER, "rom_03005150" },
    { 0x0300533c, ROM_HC, F_OTHER, "rom_0300533c" },
    { 0x03006454, ROM_HC, F_SLOW_CALIB, "slow_timer_calib" },
    { 0x030064bc, ROM_HC, F_DELAY, "delay_us2" },
    { 0x030066fc, ROM_WFI, 0, "hal_sleep_enter" },
};

/*
 * Revision-2 BTH mask ROM (observed in q64gl 4.200.084 vela_sensor.bin;
 * entry points derived from the firmware's 0x03xxxxxx veneers).
 */
static const RomEntry rom_entries_v2[] = {
    { 0x03000440, ROM_HC, F_MEMCHR, "memchr" },
    { 0x030004e0, ROM_HC, F_MEMCPY, "memcpy" },
    { 0x03000634, ROM_HC, F_MEMSET, "memset" },
    { 0x030006e0, ROM_HC, F_MEMMOVE, "memmove" },
    { 0x0300071c, ROM_HC, F_STRCMP, "strcmp" },
    { 0x030008d8, ROM_HC, F_STRCPY, "strcpy" },
    { 0x03000a00, ROM_HC, F_STRLEN, "strlen" },
    { 0x03000f90, ROM_HC, F_FLASH_GEOMETRY, "hal_norflash_get_geometry" },
    { 0x03001020, ROM_HC, F_OTHER, "rom_03001020" },
    { 0x030011a0, ROM_HC, F_OTHER, "rom_030011a0" },
    { 0x030013f4, ROM_HC, F_OTHER, "rom_030013f4" },
    { 0x03001410, ROM_HC, F_OTHER, "rom_03001410" },
    { 0x0300144c, ROM_HC, F_FLASH_SIZE, "hal_norflash_get_size" },
    { 0x0300145c, ROM_HC, F_OTHER, "hal_norflash_open" },
    { 0x030019b8, ROM_HC, F_OTHER, "flash_cb_030019b8" },
    { 0x03001af4, ROM_HC, F_OTHER, "flash_cb_03001af4" },
    { 0x0300289c, ROM_HC, F_TRACE, "hal_trace_printf" },
    { 0x03002918, ROM_INT_LOCK, 0, "int_lock" },
    { 0x03002926, ROM_INT_UNLOCK, 0, "int_unlock" },
    { 0x03002930, ROM_HC, F_OTHER, "rom_03002930" },
    { 0x0300293c, ROM_HC, F_OTHER, "rom_0300293c" },
    { 0x03002960, ROM_HC, F_OTHER, "rom_03002960" },
    { 0x03002cc0, ROM_INT_LOCK, 0, "lock" },
    { 0x03002ce8, ROM_INT_UNLOCK, 0, "unlock" },
    { 0x03002d0c, ROM_RET, 0, "init_a" },
    { 0x03002d0e, ROM_RET, 0, "init_b" },
    { 0x03002d72, ROM_HC, F_OTHER, "rom_03002d72" },
    { 0x03002e2c, ROM_HC, F_XTAL_HZ, "hal_cmu_get_crystal_freq" },
    { 0x03002e34, ROM_HC, F_SYSTICK_HZ, "hal_sys_timer_systick_hz" },
    { 0x03002e3c, ROM_HC, F_OTHER, "rom_03002e3c" },
    { 0x03002e4e, ROM_RET0, 0, "hal_sleep_check" },
    { 0x03002ea4, ROM_HC, F_OTHER, "rom_03002ea4" },
    { 0x03002fb4, ROM_TIMER_GET, 0, "hal_sys_timer_get" },
    { 0x03002fc0, ROM_HC, F_OTHER, "rom_03002fc0" },
    { 0x03002fcc, ROM_HC, F_DELAY, "hal_sys_timer_delay" },
    { 0x03002fe0, ROM_HC, F_DELAY, "delay_us" },
    { 0x0300316c, ROM_HC, F_OTHER, "rom_0300316c" },
    { 0x030031a0, ROM_HC, F_MS_TO_TICKS, "ms_to_ticks" },
    { 0x030031d4, ROM_HC, F_US_TO_TICKS, "us_to_ticks" },
    { 0x03003210, ROM_HC, F_OTHER, "rom_03003210" },
    { 0x0300482c, ROM_HC, F_OTHER, "rom_0300482c" },
    { 0x0300499c, ROM_HC, F_OTHER, "norflash_api_register" },
    { 0x03004d98, ROM_HC, F_OTHER, "rom_03004d98" },
    { 0x03004df8, ROM_HC, F_OTHER, "rom_03004df8" },
    { 0x03004e04, ROM_HC, F_OTHER, "rom_03004e04" },
    { 0x03004e16, ROM_HC, F_OTHER, "rom_03004e16" },
    { 0x03004e44, ROM_HC, F_OTHER, "rom_03004e44" },
    { 0x03005030, ROM_HC, F_OTHER, "rom_03005030" },
    { 0x03006148, ROM_HC, F_SLOW_CALIB, "slow_timer_calib" },
    { 0x030061b0, ROM_HC, F_DELAY, "delay_us2" },
    { 0x03006330, ROM_HC, F_OTHER, "cb_03006330" },
    { 0x030063f0, ROM_WFI, 0, "hal_sleep_enter" },
};

/*
 * Revision-3 BTH mask ROM (observed in q64gl 4.200.026 vela_sensor.bin;
 * entry points derived from the firmware's 0x03xxxxxx veneers). The libc
 * addresses at 0x03000440 and 0x030008d8 differ from revision 2.
 */
static const RomEntry rom_entries_v3[] = {
    { 0x03000440, ROM_HC, F_STRCHR, "strchr" },
    { 0x030004e0, ROM_HC, F_MEMCPY, "memcpy" },
    { 0x03000634, ROM_HC, F_MEMSET, "memset" },
    { 0x030006e0, ROM_HC, F_MEMMOVE, "memmove" },
    { 0x0300071c, ROM_HC, F_STRCMP, "strcmp" },
    { 0x030008d8, ROM_HC, F_STRSTR, "strstr" },
    { 0x03000a00, ROM_HC, F_STRLEN, "strlen" },
    { 0x03000f90, ROM_HC, F_FLASH_GEOMETRY, "hal_norflash_get_geometry" },
    { 0x030013f4, ROM_HC, F_OTHER, "rom_030013f4" },
    { 0x03001410, ROM_HC, F_OTHER, "rom_03001410" },
    { 0x0300144c, ROM_HC, F_FLASH_SIZE, "hal_norflash_get_size" },
    { 0x0300145c, ROM_HC, F_OTHER, "hal_norflash_open" },
    { 0x0300289c, ROM_HC, F_TRACE, "hal_trace_printf" },
    { 0x03002918, ROM_INT_LOCK, 0, "int_lock" },
    { 0x03002926, ROM_INT_UNLOCK, 0, "int_unlock" },
    { 0x03002930, ROM_HC, F_OTHER, "rom_03002930" },
    { 0x0300293c, ROM_HC, F_OTHER, "rom_0300293c" },
    { 0x03002960, ROM_HC, F_OTHER, "rom_03002960" },
    { 0x03002cc0, ROM_INT_LOCK, 0, "lock" },
    { 0x03002ce8, ROM_INT_UNLOCK, 0, "unlock" },
    { 0x03002d0c, ROM_RET, 0, "init_b" },
    { 0x03002d0e, ROM_RET, 0, "init_a" },
    { 0x03002d72, ROM_HC, F_OTHER, "rom_03002d72" },
    { 0x03002e2c, ROM_HC, F_XTAL_HZ, "hal_cmu_get_crystal_freq" },
    { 0x03002e34, ROM_HC, F_SYSTICK_HZ, "hal_sys_timer_systick_hz" },
    { 0x03002e3c, ROM_HC, F_OTHER, "rom_03002e3c" },
    { 0x03002e4e, ROM_HC, F_OTHER, "rom_03002e4e" },
    { 0x03002ea4, ROM_HC, F_OTHER, "rom_03002ea4" },
    { 0x03002fb4, ROM_TIMER_GET, 0, "hal_sys_timer_get" },
    { 0x03002fc0, ROM_HC, F_OTHER, "rom_03002fc0" },
    { 0x03002fcc, ROM_HC, F_DELAY, "hal_sys_timer_delay" },
    { 0x03002fe0, ROM_HC, F_DELAY, "delay_us" },
    { 0x0300316c, ROM_HC, F_OTHER, "rom_0300316c" },
    { 0x030031a0, ROM_HC, F_MS_TO_TICKS, "ms_to_ticks" },
    { 0x030031d4, ROM_HC, F_US_TO_TICKS, "us_to_ticks" },
    { 0x03003210, ROM_HC, F_OTHER, "rom_03003210" },
    { 0x0300482c, ROM_HC, F_OTHER, "rom_0300482c" },
    { 0x0300499c, ROM_HC, F_OTHER, "norflash_api_register" },
    { 0x03004d98, ROM_HC, F_OTHER, "rom_03004d98" },
    { 0x03004df8, ROM_HC, F_OTHER, "rom_03004df8" },
    { 0x03004e04, ROM_HC, F_OTHER, "rom_03004e04" },
    { 0x03004e16, ROM_HC, F_OTHER, "rom_03004e16" },
    { 0x03004e44, ROM_HC, F_OTHER, "rom_03004e44" },
    { 0x03005030, ROM_HC, F_OTHER, "rom_03005030" },
    { 0x03006148, ROM_HC, F_SLOW_CALIB, "slow_timer_calib" },
    { 0x030061b0, ROM_HC, F_DELAY, "delay_us2" },
    { 0x030063f0, ROM_HC, F_OTHER, "rom_030063f0" },
};

static const RomEntry *bthrom_entries_for_rev(uint32_t rom_rev, size_t *count)
{
    switch (rom_rev) {
    case 1:
        *count = ARRAY_SIZE(rom_entries_v1);
        return rom_entries_v1;
    case 2:
        *count = ARRAY_SIZE(rom_entries_v2);
        return rom_entries_v2;
    case 3:
        *count = ARRAY_SIZE(rom_entries_v3);
        return rom_entries_v3;
    default:
        *count = ARRAY_SIZE(rom_entries);
        return rom_entries;
    }
}

static const RomEntry *bthrom_entries(const Best1700BthRomState *s,
                                      size_t *count)
{
    return bthrom_entries_for_rev(s->rom_rev, count);
}

bool best1700_bthrom_has_entry(uint32_t rom_rev, uint32_t addr)
{
    const RomEntry *entries;
    size_t count, i;

    entries = bthrom_entries_for_rev(rom_rev, &count);
    for (i = 0; i < count; i++) {
        if (entries[i].addr == addr) {
            return true;
        }
    }
    return false;
}

/* ---- Thumb encoding ---- */

static void rom_put16(uint8_t *rom, uint32_t off, uint16_t hw)
{
    stw_le_p(rom + off, hw);
}

/* B.W (T4) from the instruction at off to target */
static void rom_put_bw(uint8_t *rom, uint32_t off, uint32_t target)
{
    int32_t imm = (int32_t)(target - (off + 4));
    uint32_t s = (imm >> 24) & 1;
    uint32_t i1 = (imm >> 23) & 1, i2 = (imm >> 22) & 1;
    uint32_t j1 = !(i1 ^ s), j2 = !(i2 ^ s);

    rom_put16(rom, off, 0xF000 | (s << 10) | ((imm >> 12) & 0x3FF));
    rom_put16(rom, off + 2, 0x9000 | (j1 << 13) | (j2 << 11) |
              ((imm >> 1) & 0x7FF));
}

/* LDR Rt, [PC, #imm] to a literal at lit (16-bit encoding) */
static void rom_put_ldr_lit(uint8_t *rom, uint32_t off, int rt, uint32_t lit)
{
    uint32_t pc = (off + 4) & ~3u;

    assert(lit >= pc && !((lit - pc) & 3) && lit - pc < 1024);
    rom_put16(rom, off, 0x4800 | (rt << 8) | ((lit - pc) >> 2));
}

static void bthrom_build(Best1700BthRomState *s, uint8_t *rom)
{
    uint32_t d = ROM_DISPATCH;
    size_t n;
    const RomEntry *entries = bthrom_entries(s, &n);
    unsigned i;

    for (i = 0; i < ROM_SIZE; i += 2) {
        rom_put16(rom, i, 0xDEFE);              /* udf #0xfe */
    }

    /* dispatcher: push {r0-r3}; r3 = sp; r2 = window;
     * strd r3, r12, [r2] (window.args = sp, window.call = r12);
     * pop {r0-r3}; bx lr.
     * The firmware's threads and interrupt handlers all call the ROM, so
     * the window keeps no state between instructions: one STRD hands
     * over the argument pointer and runs the function (an exception
     * cannot split an instruction), and the results come back in the
     * r0/r1 slots of the caller's own stack frame. */
    rom_put16(rom, d + 0x00, 0xB40F);
    rom_put16(rom, d + 0x02, 0x466B);
    rom_put_ldr_lit(rom, d + 0x04, 2, d + 0x10);
    rom_put16(rom, d + 0x06, 0xE9C2);
    rom_put16(rom, d + 0x08, 0x3C00 | (HC_ARGS >> 2));
    rom_put16(rom, d + 0x0A, 0xBC0F);
    rom_put16(rom, d + 0x0C, 0x4770);
    rom_put16(rom, d + 0x0E, 0xBF00);
    stl_le_p(rom + d + 0x10, s->hc_base);

    for (i = 0; i < n; i++) {
        const RomEntry *e = &entries[i];
        uint32_t off = e->addr - s->rom_base;

        switch (e->kind) {
        case ROM_HC:
            rom_put16(rom, off, 0xF04F);        /* mov.w r12, #i */
            rom_put16(rom, off + 2, 0x0C00 | i);
            rom_put_bw(rom, off + 4, d);
            break;
        case ROM_RET:
            rom_put16(rom, off, 0x4770);
            break;
        case ROM_INT_LOCK:
            rom_put16(rom, off, 0xF3EF);        /* mrs r0, primask */
            rom_put16(rom, off + 2, 0x8010);
            rom_put16(rom, off + 4, 0xB672);    /* cpsid i */
            rom_put16(rom, off + 6, 0x4770);
            break;
        case ROM_INT_UNLOCK:
            rom_put16(rom, off, 0xF380);        /* msr primask, r0 */
            rom_put16(rom, off + 2, 0x8810);
            rom_put16(rom, off + 4, 0x4770);
            break;
        case ROM_WFI:
            rom_put16(rom, off, 0xBF30);
            rom_put16(rom, off + 2, 0x2000);
            rom_put16(rom, off + 4, 0x4770);
            break;
        case ROM_RET0:
            rom_put16(rom, off, 0x2000);
            rom_put16(rom, off + 2, 0x4770);
            break;
        case ROM_TIMER_GET:
            assert(!(off & 3));
            rom_put_ldr_lit(rom, off, 3, off + 8);
            rom_put16(rom, off + 2, 0x6818);    /* ldr r0, [r3] */
            rom_put16(rom, off + 4, 0x4770);
            rom_put16(rom, off + 6, 0xBF00);
            stl_le_p(rom + off + 8, AON_SYS_TIMER);
            break;
        }
    }
}

/* ---- guest memory ---- */

static uint32_t g_ld32(Best1700BthRomState *s, uint32_t a)
{
    return address_space_ldl_le(&s->as, a, MEMTXATTRS_UNSPECIFIED, NULL);
}

static uint8_t g_ld8(Best1700BthRomState *s, uint32_t a)
{
    return address_space_ldub(&s->as, a, MEMTXATTRS_UNSPECIFIED, NULL);
}

static void g_read(Best1700BthRomState *s, uint32_t a, void *buf, uint32_t n)
{
    address_space_read(&s->as, a, MEMTXATTRS_UNSPECIFIED, buf, n);
}

static void g_write(Best1700BthRomState *s, uint32_t a, const void *buf,
                    uint32_t n)
{
    address_space_write(&s->as, a, MEMTXATTRS_UNSPECIFIED, buf, n);
}

static uint32_t g_strlen(Best1700BthRomState *s, uint32_t a)
{
    uint32_t n = 0;

    while (n < 0x100000 && g_ld8(s, a + n)) {
        n++;
    }
    return n;
}

static char *g_strdup_n(Best1700BthRomState *s, uint32_t a, uint32_t max)
{
    uint32_t n = MIN(g_strlen(s, a), max);
    char *str = g_malloc(n + 1);

    g_read(s, a, str, n);
    str[n] = 0;
    return str;
}

/* ---- hal_trace_printf ---- */

typedef struct VaArgs {
    Best1700BthRomState *s;
    uint32_t args;      /* guest address of the argument words */
    unsigned idx;
} VaArgs;

static uint32_t va_u32(VaArgs *va)
{
    return g_ld32(va->s, va->args + 4 * va->idx++);
}

static uint64_t va_u64(VaArgs *va)
{
    uint64_t lo, hi;

    va->idx = (va->idx + 1) & ~1u;          /* AAPCS: 8-byte aligned */
    lo = va_u32(va);
    hi = va_u32(va);
    return lo | hi << 32;
}

static void bthrom_format(GString *out, Best1700BthRomState *s, uint32_t fmt,
                          VaArgs *va)
{
    g_autofree char *f = g_strdup_n(s, fmt, 1024);
    const char *p = f;

    while (*p) {
        char spec[32];
        unsigned sl = 0;
        int lng = 0;

        if (*p != '%') {
            g_string_append_c(out, *p++);
            continue;
        }
        spec[sl++] = *p++;
        while (*p && strchr("-+ #0", *p) && sl < 20) {
            spec[sl++] = *p++;
        }
        if (*p == '*') {
            sl += snprintf(spec + sl, sizeof(spec) - sl, "%d",
                           (int32_t)va_u32(va));
            p++;
        }
        while (g_ascii_isdigit(*p) && sl < 24) {
            spec[sl++] = *p++;
        }
        if (*p == '.') {
            spec[sl++] = *p++;
            if (*p == '*') {
                sl += snprintf(spec + sl, sizeof(spec) - sl, "%d",
                               (int32_t)va_u32(va));
                p++;
            }
            while (g_ascii_isdigit(*p) && sl < 28) {
                spec[sl++] = *p++;
            }
        }
        while (*p && strchr("hlzjtL", *p)) {
            if (*p == 'l') {
                lng++;
            }
            p++;
        }
        if (!*p) {
            break;
        }
        switch (*p) {
        case 'd': case 'i':
            spec[sl++] = 'l'; spec[sl++] = 'l'; spec[sl++] = 'd'; spec[sl] = 0;
            g_string_append_printf(out, spec, lng >= 2 ?
                                   (long long)(int64_t)va_u64(va) :
                                   (long long)(int32_t)va_u32(va));
            break;
        case 'u': case 'x': case 'X': case 'o':
            spec[sl++] = 'l'; spec[sl++] = 'l'; spec[sl++] = *p; spec[sl] = 0;
            g_string_append_printf(out, spec, lng >= 2 ?
                                   (unsigned long long)va_u64(va) :
                                   (unsigned long long)va_u32(va));
            break;
        case 'p':
            g_string_append_printf(out, "0x%08x", va_u32(va));
            break;
        case 'c':
            spec[sl++] = 'c'; spec[sl] = 0;
            g_string_append_printf(out, spec, (int)va_u32(va));
            break;
        case 's': {
            uint32_t a = va_u32(va);
            g_autofree char *str = a ? g_strdup_n(s, a, 512) : g_strdup("(null)");

            spec[sl++] = 's'; spec[sl] = 0;
            g_string_append_printf(out, spec, str);
            break;
        }
        case 'f': case 'g': case 'e':
            va_u64(va);
            g_string_append(out, "<float>");
            break;
        case '%':
            g_string_append_c(out, '%');
            break;
        default:
            g_string_append_c(out, *p);
            break;
        }
        p++;
    }
}

static void bthrom_trace(Best1700BthRomState *s, uint32_t args)
{
    VaArgs va = { s, args, 2 };
    char *nl;

    bthrom_format(s->line, s, g_ld32(s, args + 4), &va);
    while ((nl = strchr(s->line->str, '\n'))) {
        *nl = 0;
        trace_best1700_bth_log(s->line->str);
        g_string_erase(s->line, 0, nl - s->line->str + 1);
    }
    /* every call is a line of its own; the firmware's strings rarely end
     * in a newline */
    while (s->line->len && (s->line->str[s->line->len - 1] == '\r')) {
        g_string_truncate(s->line, s->line->len - 1);
    }
    if (s->line->len) {
        trace_best1700_bth_log(s->line->str);
        g_string_truncate(s->line, 0);
    }
}

/* ---- hypercall window ---- */

static void bthrom_call(Best1700BthRomState *s, unsigned idx)
{
    size_t n_entries;
    const RomEntry *entries = bthrom_entries(s, &n_entries);
    const RomEntry *e;
    uint32_t a = s->args, r0, r1, r2;
    uint32_t ret = 0;

    if (idx >= n_entries) {
        return;
    }
    e = &entries[idx];
    r0 = g_ld32(s, a);
    r1 = g_ld32(s, a + 4);
    r2 = g_ld32(s, a + 8);

    switch (e->fn) {
    case F_MEMSET: {
        uint8_t buf[256];
        uint32_t n = r2, off = 0;

        memset(buf, r1, sizeof(buf));
        while (off < n) {
            uint32_t chunk = MIN(n - off, sizeof(buf));

            g_write(s, r0 + off, buf, chunk);
            off += chunk;
        }
        ret = r0;
        break;
    }
    case F_MEMCPY:
    case F_MEMMOVE: {
        g_autofree uint8_t *buf = g_malloc(r2 ? r2 : 1);

        g_read(s, r1, buf, r2);
        g_write(s, r0, buf, r2);
        ret = r0;
        break;
    }
    case F_MEMCHR: {
        uint32_t i;

        for (i = 0; i < r2; i++) {
            if (g_ld8(s, r0 + i) == (uint8_t)r1) {
                ret = r0 + i;
                break;
            }
        }
        break;
    }
    case F_MEMCMP: {
        uint32_t i;

        for (i = 0; i < r2; i++) {
            uint8_t b0 = g_ld8(s, r0 + i), b1 = g_ld8(s, r1 + i);

            if (b0 != b1) {
                ret = (uint32_t)((int)b0 - (int)b1);
                break;
            }
        }
        break;
    }
    case F_STRCMP: {
        uint32_t i;

        for (i = 0;; i++) {
            uint8_t c0 = g_ld8(s, r0 + i), c1 = g_ld8(s, r1 + i);

            if (c0 != c1 || !c0) {
                ret = (uint32_t)((int)c0 - (int)c1);
                break;
            }
        }
        break;
    }
    case F_STRNCMP: {
        uint32_t i;

        for (i = 0; i < r2; i++) {
            uint8_t c0 = g_ld8(s, r0 + i), c1 = g_ld8(s, r1 + i);

            if (c0 != c1 || !c0) {
                ret = (uint32_t)((int)c0 - (int)c1);
                break;
            }
        }
        break;
    }
    case F_STRLEN:
        ret = g_strlen(s, r0);
        break;
    case F_STRNLEN: {
        uint32_t n = 0;

        while (n < r1 && g_ld8(s, r0 + n)) {
            n++;
        }
        ret = n;
        break;
    }
    case F_STRCPY: {
        uint32_t i = 0;
        uint8_t c;

        do {
            c = g_ld8(s, r1 + i);
            g_write(s, r0 + i, &c, 1);
            i++;
        } while (c);
        ret = r0;
        break;
    }
    case F_STRCHR: {
        uint32_t i = 0;
        uint8_t target = (uint8_t)r1;

        for (;; i++) {
            uint8_t c = g_ld8(s, r0 + i);

            if (c == target) {
                ret = r0 + i;
                break;
            }
            if (!c) {
                break;
            }
        }
        break;
    }
    case F_STRRCHR: {
        uint32_t i = 0;
        uint8_t target = (uint8_t)r1;

        for (;; i++) {
            uint8_t c = g_ld8(s, r0 + i);

            if (c == target) {
                ret = r0 + i;
            }
            if (!c) {
                break;
            }
        }
        break;
    }
    case F_STRCHRNUL: {
        uint32_t i = 0;
        uint8_t target = (uint8_t)r1;

        for (;; i++) {
            uint8_t c = g_ld8(s, r0 + i);

            if (c == target || !c) {
                ret = r0 + i;
                break;
            }
        }
        break;
    }
    case F_STRSTR: {
        size_t len = g_strlen(s, r0), keylen = g_strlen(s, r1);
        size_t i;

        for (i = 0; keylen <= len && i <= len - keylen; i++) {
            size_t j = 0;

            while (j < keylen && g_ld8(s, r0 + i + j) == g_ld8(s, r1 + j)) {
                j++;
            }
            if (j == keylen) {
                ret = r0 + i;
                break;
            }
        }
        break;
    }
    case F_TRACE:
        bthrom_trace(s, a);
        break;
    case F_MS_TO_TICKS:
        ret = r0 * (SYS_TIMER_HZ / 1000);
        break;
    case F_US_TO_TICKS:
        ret = DIV_ROUND_UP((uint64_t)r0 * SYS_TIMER_HZ, 1000000);
        break;
    case F_DELAY:
        break;
    case F_FLASH_SIZE:
        ret = s->flash_size;
        break;
    case F_FLASH_GEOMETRY: {
        /* (id, *total, *block, *sector, *page); bes_flash.c asserts a
         * 256-byte page and a 4 KB sector */
        uint32_t geo[4] = { s->flash_size, 0x10000, 0x1000, 0x100 };
        uint32_t page_ptr = g_ld32(s, a + 16);

        g_write(s, r1, &geo[0], 4);
        g_write(s, r2, &geo[1], 4);
        g_write(s, g_ld32(s, a + 12), &geo[2], 4);
        g_write(s, page_ptr, &geo[3], 4);
        break;
    }
    case F_XTAL_HZ:
        ret = XTAL_HZ;
        break;
    case F_SYSTICK_HZ:
        ret = SYS_TIMER_HZ;
        break;
    case F_SLOW_CALIB: {
        /* r0 crystal/4 cycles: report the slow ticks they take */
        uint32_t ticks = muldiv64(r0, SYS_TIMER_HZ, XTAL_HZ / 4);

        g_write(s, r1, &ticks, 4);
        break;
    }
    default:
        trace_best1700_bth_rom(e->addr, e->name, r0, r1, r2,
                               g_ld32(s, a + 12));
        break;
    }
    g_write(s, a, &ret, 4);
    g_write(s, a + 4, &(uint32_t){ 0 }, 4);
}

static uint64_t bthrom_hc_read(void *opaque, hwaddr offset, unsigned size)
{
    return 0;
}

static void bthrom_hc_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    Best1700BthRomState *s = opaque;

    switch (offset) {
    case HC_ARGS:
        s->args = value;
        break;
    case HC_CALL:
        bthrom_call(s, value);
        break;
    }
}

static const MemoryRegionOps bthrom_hc_ops = {
    .read = bthrom_hc_read,
    .write = bthrom_hc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void bthrom_realize(DeviceState *dev, Error **errp)
{
    Best1700BthRomState *s = BEST1700_BTHROM(dev);

    if (!s->memory) {
        error_setg(errp, "best1700.bthrom: 'memory' link not set");
        return;
    }
    address_space_init(&s->as, s->memory, "best1700.bthrom-as");
    memory_region_init_rom(&s->rom, OBJECT(dev), "best1700.bthrom", ROM_SIZE,
                           errp);
    if (*errp) {
        return;
    }
    bthrom_build(s, memory_region_get_ram_ptr(&s->rom));
    memory_region_init_io(&s->hc, OBJECT(dev), &bthrom_hc_ops, s,
                          "best1700.bthrom-hc", 0x10);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->rom);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->hc);
    s->line = g_string_new(NULL);
}

static const Property bthrom_props[] = {
    DEFINE_PROP_LINK("memory", Best1700BthRomState, memory,
                     TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_UINT32("rom-base", Best1700BthRomState, rom_base, 0x03000000),
    DEFINE_PROP_UINT32("hc-base", Best1700BthRomState, hc_base, 0x5FFFF000),
    DEFINE_PROP_UINT32("flash-size", Best1700BthRomState, flash_size,
                       0x800000),
    DEFINE_PROP_UINT32("rom-rev", Best1700BthRomState, rom_rev, 0),
    DEFINE_PROP_UINT32("unmapped-veneers", Best1700BthRomState,
                       unmapped_veneers, 0),
};

static void bthrom_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = bthrom_realize;
    device_class_set_props(dc, bthrom_props);
}

static const TypeInfo bthrom_info = {
    .name = TYPE_BEST1700_BTHROM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Best1700BthRomState),
    .class_init = bthrom_class_init,
};

static void bthrom_register_types(void)
{
    type_register_static(&bthrom_info);
}

type_init(bthrom_register_types)
