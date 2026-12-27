#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <verilated.h>

#include "Viifx_clocks.h"
#include "Viifx_oss.h"
#include "Viifx_biu30.h"

static int g_failures = 0;

#define CHECK(cond, fmt, ...) \
    do { \
        if (!(cond)) { \
            std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
            ++g_failures; \
        } \
    } while (0)

// -----------------------------------------------------------------------------
// 1. iifx_clocks: 4,000,000 clk_40 cycles (0.100000 s exact)
// -----------------------------------------------------------------------------
static void test_clocks() {
    Viifx_clocks dut;
    dut.clk_40 = 0;
    dut.reset  = 1;
    dut.eval();

    for (int i = 0; i < 4; ++i) {
        dut.clk_40 = 1; dut.eval();
        dut.clk_40 = 0; dut.eval();
    }
    dut.reset = 0;
    dut.eval();

    uint64_t cnt_20m      = 0;
    uint64_t cnt_10m      = 0;
    uint64_t cnt_15m6     = 0;
    uint64_t cnt_7m8336   = 0;
    uint64_t cnt_3m9168   = 0;
    uint64_t cnt_1m9584   = 0;
    uint64_t cnt_via_e    = 0;
    uint64_t cnt_3m6864   = 0;
    uint64_t cnt_16m9344  = 0;
    uint64_t cnt_60hz     = 0;
    uint64_t cnt_48k      = 0;

    for (uint64_t cyc = 0; cyc < 4000000ULL; ++cyc) {
        dut.clk_40 = 1;
        dut.eval();

        uint16_t ce = static_cast<uint16_t>(dut.ce);
        if ((ce >> 15) & 1) ++cnt_20m;
        if ((ce >> 14) & 1) ++cnt_10m;
        if ((ce >> 13) & 1) ++cnt_15m6;
        if ((ce >> 12) & 1) ++cnt_7m8336;
        if ((ce >> 11) & 1) ++cnt_3m9168;
        if ((ce >> 10) & 1) ++cnt_1m9584;
        if ((ce >>  9) & 1) ++cnt_via_e;
        if ((ce >>  8) & 1) ++cnt_3m6864;
        if ((ce >>  7) & 1) ++cnt_16m9344;
        if ((ce >>  3) & 1) ++cnt_60hz;
        if ((ce >>  0) & 1) ++cnt_48k;

        dut.clk_40 = 0;
        dut.eval();
    }

    CHECK(cnt_20m     == 2000000ULL, "ce_20m=%llu != 2000000", (unsigned long long)cnt_20m);
    CHECK(cnt_10m     == 1000000ULL, "ce_10m=%llu != 1000000", (unsigned long long)cnt_10m);
    CHECK(cnt_15m6    == 1566720ULL, "ce_15m6=%llu != 1566720", (unsigned long long)cnt_15m6);
    CHECK(cnt_7m8336  ==  783360ULL, "ce_7m8336=%llu != 783360", (unsigned long long)cnt_7m8336);
    CHECK(cnt_3m9168  ==  391680ULL, "ce_3m9168=%llu != 391680", (unsigned long long)cnt_3m9168);
    CHECK(cnt_1m9584  ==  195840ULL, "ce_1m9584=%llu != 195840", (unsigned long long)cnt_1m9584);
    CHECK(cnt_via_e   ==   78336ULL, "ce_via_e=%llu != 78336", (unsigned long long)cnt_via_e);
    CHECK(cnt_3m6864  ==  368640ULL, "ce_3m6864=%llu != 368640", (unsigned long long)cnt_3m6864);
    CHECK(cnt_16m9344 == 1693440ULL, "ce_16m9344=%llu != 1693440", (unsigned long long)cnt_16m9344);
    CHECK(cnt_60hz    ==       6ULL, "ce_60hz=%llu != 6", (unsigned long long)cnt_60hz);
    CHECK(cnt_48k     ==    4800ULL, "ce_audio_48k=%llu != 4800", (unsigned long long)cnt_48k);
}

// -----------------------------------------------------------------------------
// 2. iifx_oss: decode mirroring, priority IRQ, 60Hz ack, RomCntl, CntrCntl
// -----------------------------------------------------------------------------
static void oss_tick(Viifx_oss& dut, int ce20 = 1, int ce15 = 1, int ce60 = 0) {
    dut.ce_20m  = ce20;
    dut.ce_15m6 = ce15;
    dut.ce_60hz = ce60;
    dut.clk_40  = 1;
    dut.eval();
    dut.clk_40  = 0;
    dut.eval();
}

static void oss_write(Viifx_oss& dut, uint16_t addr, uint8_t val) {
    dut.oss_cs   = 1;
    dut.cpu_ds_n = 0;
    dut.oss_we   = 1;
    dut.oss_addr = addr & 0x1FFF;
    dut.oss_din  = val;
    for (int i = 0; i < 8 && dut.oss_dsack0_n; ++i) oss_tick(dut);
    oss_tick(dut);
    dut.oss_cs   = 0;
    dut.cpu_ds_n = 1;
    dut.oss_we   = 0;
    oss_tick(dut);
}

static uint8_t oss_read(Viifx_oss& dut, uint16_t addr) {
    dut.oss_cs   = 1;
    dut.cpu_ds_n = 0;
    dut.oss_we   = 0;
    dut.oss_addr = addr & 0x1FFF;
    for (int i = 0; i < 8 && dut.oss_dsack0_n; ++i) oss_tick(dut);
    uint8_t val = dut.oss_dout;
    oss_tick(dut);
    dut.oss_cs   = 0;
    dut.cpu_ds_n = 1;
    oss_tick(dut);
    return val;
}

static void test_oss() {
    Viifx_oss dut;
    dut.clk_40         = 0;
    dut.reset          = 1;
    dut.ce_20m         = 0;
    dut.ce_15m6        = 0;
    dut.ce_60hz        = 0;
    dut.cpu_addr       = 0;
    dut.cpu_fc         = 5;
    dut.cpu_as_n       = 1;
    dut.cpu_ds_n       = 1;
    dut.cpu_rw         = 1;
    dut.rpu_present    = 0;
    dut.oss_cs         = 0;
    dut.oss_we         = 0;
    dut.oss_addr       = 0;
    dut.oss_din        = 0;
    dut.irq_nubus_slots = 0;
    dut.irq_swim_iop   = 0;
    dut.irq_scc_iop    = 0;
    dut.irq_asc        = 0;
    dut.irq_scsi       = 0;
    dut.irq_via1       = 0;
    dut.irq_rtc_1hz    = 0;
    dut.irq_rpu        = 0;
    dut.irq_pds        = 0;
    dut.ext_audio_jack = 0;
    dut.scc_wr_req_pin = 0;
    dut.eval();

    for (int i = 0; i < 4; ++i) oss_tick(dut);
    dut.reset = 0;
    oss_tick(dut);

    // Reset state: OSSRomCntl MAP1=0 -> rom_overlay_map0=1
    CHECK(dut.rom_overlay_map0 == 1, "rom_overlay_map0 should be 1 on reset");
    CHECK(dut.power_off_req == 0, "power_off_req should be 0 on reset");
    CHECK(dut.cpu_ipl_n == 7, "cpu_ipl_n should be 7 (no IRQ) on reset");

    // $5000_0000..$53FF_FFFF $40000 mirroring
    // iifx_io_sel_t bits: [11]=sel_via1, [7]=sel_asc, [1]=sel_rpu, [0]=sel_io_berr
    dut.cpu_as_n = 0;
    dut.cpu_fc   = 5;

    dut.cpu_addr = 0x50F00000; dut.eval();
    CHECK((dut.io_sel >> 11) & 1, "$50F0_0000 should assert sel_via1");

    dut.cpu_addr = 0x50000000; dut.eval();
    CHECK((dut.io_sel >> 11) & 1, "$5000_0000 should mirror sel_via1");

    dut.cpu_addr = 0x50F20000; dut.eval();
    CHECK((dut.io_sel >> 0) & 1, "$50F2_0000 should assert sel_io_berr");

    dut.cpu_addr = 0x50F10000; dut.eval();
    CHECK((dut.io_sel >> 7) & 1, "$50F1_0000 should assert sel_asc");

    dut.cpu_addr = 0x50F14000; dut.eval();
    CHECK((dut.io_sel >> 0) & 1, "$50F1_4000 should assert sel_io_berr");

    dut.rpu_present = 0;
    dut.cpu_addr = 0x50F1E000; dut.eval();
    CHECK((dut.io_sel >> 0) & 1, "$50F1_E000 with rpu_present=0 should assert sel_io_berr");

    dut.rpu_present = 1;
    dut.cpu_addr = 0x50F1E000; dut.eval();
    CHECK((dut.io_sel >> 1) & 1, "$50F1_E000 with rpu_present=1 should assert sel_rpu");

    dut.cpu_addr = 0x58000000; dut.eval();
    CHECK(dut.undecoded_berr == 1, "$5800_0000 should assert undecoded_berr");

    dut.cpu_as_n = 1;
    dut.eval();

    // All 16 OSSMsk* ($000..$00F) 3-bit priority encoding & ties
    for (int src = 0; src < 16; ++src) {
        oss_write(dut, static_cast<uint16_t>(src), 0x00);
    }
    dut.irq_via1 = 1; // bit 11
    oss_tick(dut);
    // Unmasked raw visibility in OSSIntStat ($202/$203) even when masked to level 0
    uint8_t stat_hi = oss_read(dut, 0x202);
    uint8_t stat_lo = oss_read(dut, 0x203);
    uint16_t stat = (static_cast<uint16_t>(stat_hi) << 8) | stat_lo;
    CHECK((stat & (1U << 11)) != 0, "OSSIntStat should show raw irq_via1 even when masked");
    CHECK(dut.cpu_ipl_n == 7, "Masked irq_via1 (level 0) should yield cpu_ipl_n=7");

    // Set VIA1 (11) to level 4, ASC (8) to level 6 -> highest (6) wins -> cpu_ipl_n = ~6 = 1
    oss_write(dut, 11, 4);
    oss_write(dut, 8, 6);
    dut.irq_asc = 1;
    oss_tick(dut);
    CHECK(dut.cpu_ipl_n == 1, "Highest level 6 should yield cpu_ipl_n=1, got %u", dut.cpu_ipl_n);

    // Tie at level 5 between two sources -> still level 5 -> cpu_ipl_n = 2
    oss_write(dut, 8, 5);
    oss_write(dut, 11, 5);
    oss_tick(dut);
    CHECK(dut.cpu_ipl_n == 2, "Tie at level 5 should yield cpu_ipl_n=2, got %u", dut.cpu_ipl_n);

    dut.irq_via1 = 0;
    dut.irq_asc  = 0;
    for (int src = 0; src < 16; ++src) oss_write(dut, static_cast<uint16_t>(src), 0x00);

    // OSS60HzAck ($207) clearing on BOTH read and write
    oss_write(dut, 10, 6); // 60Hz IRQ level 6
    oss_tick(dut, 1, 1, 1); // pulse ce_60hz
    oss_tick(dut, 1, 1, 0);
    CHECK(dut.cpu_ipl_n == 1, "60Hz IRQ should assert level 6 (cpu_ipl_n=1)");
    (void)oss_read(dut, 0x207); // clear on read
    CHECK(dut.cpu_ipl_n == 7, "60Hz IRQ should clear on read of $207");

    oss_tick(dut, 1, 1, 1); // pulse ce_60hz again
    oss_tick(dut, 1, 1, 0);
    CHECK(dut.cpu_ipl_n == 1, "60Hz IRQ should assert level 6 again");
    oss_write(dut, 0x207, 0x00); // clear on write
    CHECK(dut.cpu_ipl_n == 7, "60Hz IRQ should clear on write of $207");

    // OSSRomCntl ($204): $00..$1F R/W retention, MAP1=1 -> rom_overlay_map0=0, write-only bit 7 power_off_req
    oss_write(dut, 0x204, 0x1A); // bit4=1 (MAP1), bits[2:0]=2
    CHECK(dut.rom_overlay_map0 == 0, "rom_overlay_map0 should be 0 when MAP1=1");
    uint8_t rom_cntl = oss_read(dut, 0x204);
    CHECK((rom_cntl & 0x1F) == 0x1A, "OSSRomCntl[4:0] should retain 0x1A, got 0x%02x", rom_cntl);
    oss_write(dut, 0x204, 0x80);
    CHECK(dut.power_off_req == 1, "Writing bit 7 of OSSRomCntl should latch power_off_req=1");

    // OSSCntrCntl ($205) bit 0 atomic hold of $208..$20F ($20F == 0x00)
    oss_write(dut, 0x205, 0x01); // hold
    uint8_t cntr_20f = oss_read(dut, 0x20F);
    CHECK(cntr_20f == 0x00, "OSSCntr $20F should be 0x00, got 0x%02x", cntr_20f);
    oss_write(dut, 0x205, 0x00); // release
}

// -----------------------------------------------------------------------------
// 3. iifx_biu30: $F0 BERR, empty slot timeout + TM1A/TM0A, posted Slot $9 & pacing
// -----------------------------------------------------------------------------
static uint64_t g_biu_clk = 0;

static void biu_tick(Viifx_biu30& dut) {
    dut.ce_10m = ((g_biu_clk & 3ULL) == 3ULL) ? 1 : 0;
    dut.clk_40 = 1;
    dut.eval();
    dut.clk_40 = 0;
    dut.eval();
    ++g_biu_clk;
}

static uint8_t biu_read_tm(Viifx_biu30& dut) {
    dut.reg_cs   = 1;
    dut.reg_as_n = 0;
    dut.reg_ds_n = 0;
    dut.reg_rw   = 1;
    dut.eval();
    uint8_t tm = 0;
    for (int i = 0; i < 80; ++i) {
        bool ready = (dut.reg_sterm_n == 0);
        tm         = dut.reg_dout_d25_24 & 0x3;
        biu_tick(dut);
        if (ready) break;
    }
    dut.reg_cs   = 0;
    dut.reg_as_n = 1;
    dut.reg_ds_n = 1;
    biu_tick(dut);
    return tm;
}

static void test_biu30() {
    Viifx_biu30 dut;
    dut.clk_40         = 0;
    dut.reset          = 1;
    dut.ce_10m         = 0;
    dut.cfg_nubus_fast = 0;
    dut.reg_cs         = 0;
    dut.reg_as_n       = 1;
    dut.reg_ds_n       = 1;
    dut.reg_rw         = 1;
    dut.reg_din_d25_24 = 0;
    dut.cpu_nubus_sel  = 0;
    dut.cpu_addr       = 0;
    dut.cpu_siz        = 0;
    dut.cpu_rw         = 1;
    dut.cpu_as_n       = 1;
    dut.cpu_ds_n       = 1;
    dut.cpu_wdata      = 0;
    dut.slot9_rdata    = 0;
    dut.slot9_ack      = 0;
    dut.slot9_berr     = 0;
    dut.eval();

    for (int i = 0; i < 4; ++i) biu_tick(dut);
    dut.reset = 0;
    biu_tick(dut);

    // $F000_0000..$F0FF_FFFF immediate /BERR
    dut.cpu_nubus_sel = 1;
    dut.cpu_addr      = 0xF0000000;
    dut.cpu_siz       = 0; // longword
    dut.cpu_rw        = 1;
    dut.cpu_as_n      = 0;
    dut.cpu_ds_n      = 0;
    bool got_berr = false;
    for (int i = 0; i < 8; ++i) {
        biu_tick(dut);
        if (dut.cpu_berr_n == 0) { got_berr = true; break; }
    }
    CHECK(got_berr, "$F000_0000 should assert immediate /BERR");
    dut.cpu_nubus_sel = 0;
    dut.cpu_as_n      = 1;
    dut.cpu_ds_n      = 1;
    biu_tick(dut);

    // Empty NuBus slot ($F1..$F8, $FA..$FF & Super-Slot $9000_0000..$EFFF_FFFF) timeout -> /BERR + TM1A:TM0A == 2'b10
    const uint32_t empty_addrs[] = { 0xF1000000, 0xFA000000, 0xA0000000 };
    for (uint32_t addr : empty_addrs) {
        dut.cpu_nubus_sel = 1;
        dut.cpu_addr      = addr;
        dut.cpu_siz       = 0;
        dut.cpu_rw        = 1;
        dut.cpu_as_n      = 0;
        dut.cpu_ds_n      = 0;
        bool timed_out = false;
        for (int i = 0; i < 4096; ++i) {
            biu_tick(dut);
            if (dut.cpu_berr_n == 0) { timed_out = true; break; }
        }
        CHECK(timed_out, "Empty NuBus addr 0x%08x should timeout to /BERR", addr);
        dut.cpu_nubus_sel = 0;
        dut.cpu_as_n      = 1;
        dut.cpu_ds_n      = 1;
        biu_tick(dut);
        uint8_t tm = biu_read_tm(dut);
        CHECK(tm == 2, "Timeout at 0x%08x should latch TM1A:TM0A=2'b10, got %u", addr, tm);
    }

    // Slot $9 ($F900_0000..$F9FF_FFFF) byte/word/longword/3-byte slot9_be & TM1A:TM0A == 2'b00 on slot9_ack
    struct BeCase { uint32_t addr; uint8_t siz; uint8_t exp_be; };
    const BeCase be_cases[] = {
        { 0xF9000000, 1, 0x8 }, // byte +0
        { 0xF9000003, 1, 0x1 }, // byte +3
        { 0xF9000000, 2, 0xC }, // word +0
        { 0xF9000002, 2, 0x3 }, // word +2
        { 0xF9000000, 0, 0xF }, // longword
        { 0xF9000000, 3, 0xE }, // 3-byte at +0
    };
    for (const auto& tc : be_cases) {
        dut.cpu_nubus_sel = 1;
        dut.cpu_addr      = tc.addr;
        dut.cpu_siz       = tc.siz;
        dut.cpu_rw        = 0;
        dut.cpu_wdata     = 0x12345678;
        dut.cpu_as_n      = 0;
        dut.cpu_ds_n      = 0;

        // Wait until posted write latch accepts the CPU write (/DSACK0_n & /DSACK1_n asserted)
        bool saw_dsack = false;
        for (int i = 0; i < 16; ++i) {
            biu_tick(dut);
            if (dut.cpu_dsack0_n == 0 && dut.cpu_dsack1_n == 0) {
                saw_dsack = true;
                break;
            }
        }
        CHECK(saw_dsack, "Slot $9 posted write addr=0x%08x siz=%u never asserted /DSACK", tc.addr, tc.siz);

        // Release CPU bus immediately (verifying posted latch holds addr/be/wdata in background)
        dut.cpu_nubus_sel = 0;
        dut.cpu_as_n      = 1;
        dut.cpu_ds_n      = 1;
        dut.cpu_addr      = 0;
        dut.cpu_wdata     = 0;
        dut.eval();

        CHECK(dut.slot9_req == 1 && dut.slot9_we == 1,
              "Slot $9 posted write did not drive slot9_req/slot9_we in background");
        CHECK(dut.slot9_addr == (tc.addr & 0x00FFFFFCu),
              "Posted slot9_addr=0x%06x exp=0x%06x", dut.slot9_addr, tc.addr & 0x00FFFFFCu);
        CHECK(dut.slot9_be == tc.exp_be,
              "slot9_be for addr=0x%08x siz=%u: expected 0x%x, got 0x%x",
              tc.addr, tc.siz, tc.exp_be, dut.slot9_be);
        CHECK(dut.slot9_wdata == 0x12345678u,
              "Posted slot9_wdata lost after CPU released bus: got 0x%08x", dut.slot9_wdata);

        dut.slot9_ack = 1;
        biu_tick(dut);
        dut.slot9_ack = 0;
        CHECK(dut.slot9_req == 0, "Posted slot9_req must deassert immediately after slot9_ack");

        // biu_read_tm waits for reg_sterm_n (which waits until 2x ce_10m posted-write pacing finishes)
        uint8_t tm = biu_read_tm(dut);
        CHECK(tm == 0, "Slot $9 ack should yield TM1A:TM0A=2'b00, got %u", tm);
    }

    // Slot $9 non-posted read + read-after-posted-write ordering check (both Authentic and Fast modes)
    for (int fast_mode = 0; fast_mode <= 1; ++fast_mode) {
        dut.cfg_nubus_fast = fast_mode;
        dut.cpu_nubus_sel  = 1;
        dut.cpu_addr       = 0xF9000100u;
        dut.cpu_siz        = 0;
        dut.cpu_rw         = 0;
        dut.cpu_wdata      = 0xCAFEBABEu;
        dut.cpu_as_n       = 0;
        dut.cpu_ds_n       = 0;
        biu_tick(dut);
        if (!fast_mode) {
            CHECK(dut.cpu_dsack0_n == 1, "Authentic 1st posted write must wait 1 BCLK");
            biu_tick(dut);
        }
        CHECK(dut.cpu_dsack0_n == 0, "1st posted write must assert /DSACK");
        dut.cpu_nubus_sel = 0;
        dut.cpu_as_n      = 1;
        dut.cpu_ds_n      = 1;
        biu_tick(dut);
        // Slave acks the posted write early, while 10 MHz NuBus pacing is still active
        dut.slot9_ack = 1;
        biu_tick(dut);
        dut.slot9_ack = 0;

        // Immediately launch CPU Slot $9 read while posted write is still finishing 10 MHz pacing
        dut.cpu_nubus_sel = 1;
        dut.cpu_addr      = 0xF9000100u;
        dut.cpu_rw        = 1;
        dut.cpu_as_n      = 0;
        dut.cpu_ds_n      = 0;
        dut.eval();
        CHECK(dut.slot9_req == 0, "Read arriving during posted-write 10 MHz pacing must wait");
        int wait_for_rd_req = 0;
        while (!dut.slot9_req && wait_for_rd_req < 80) {
            biu_tick(dut);
            ++wait_for_rd_req;
        }
        int min_wait = fast_mode ? 4 : 30;
        CHECK(dut.slot9_req == 1 && dut.slot9_we == 0 && wait_for_rd_req >= min_wait,
              "Slot $9 read did not wait for posted-write completion (fast=%d waited=%d)", fast_mode, wait_for_rd_req);
        dut.slot9_rdata = 0xCAFEBABEu;
        dut.slot9_ack   = 1;
        biu_tick(dut);
        dut.slot9_ack = 0;
        bool got_rd_dsack = false;
        for (int i = 0; i < 80; ++i) {
            if (dut.cpu_dsack0_n == 0 && dut.cpu_dsack1_n == 0) {
                got_rd_dsack = true;
                break;
            }
            biu_tick(dut);
        }
        CHECK(got_rd_dsack && dut.cpu_rdata == 0xCAFEBABEu, "Slot $9 paced read failed");
        dut.cpu_nubus_sel = 0;
        dut.cpu_as_n      = 1;
        dut.cpu_ds_n      = 1;
        biu_tick(dut);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    test_clocks();
    test_oss();
    test_biu30();

    if (g_failures == 0) {
        std::printf("ALL_TESTS_PASSED\n");
        return 0;
    }
    std::fprintf(stderr, "TOTAL_FAILURES: %d\n", g_failures);
    return 1;
}
