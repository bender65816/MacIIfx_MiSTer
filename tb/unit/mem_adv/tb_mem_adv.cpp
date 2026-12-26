// Adversarial black-box Verilator testbench for Mac IIfx memory subsystem:
//   - iifx_fmc (FMCConfig serial shift/latch, Bank A+B stitching, 32 KB L2 cache)
//   - iifx_rpu (WWP wrong-parity write, lane-accurate detection, heal on overwrite)
//   - iifx_ddram_arb (4-port priority + DDRAM_BUSY stalls + multi-beat bursts)

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <vector>

#include "Viifx_fmc.h"
#include "Viifx_rpu.h"
#include "Viifx_ddram_arb.h"
#include "verilated.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg, ...)                                                     \
    do {                                                                          \
        if (cond) {                                                               \
            ++g_pass;                                                             \
        } else {                                                                  \
            ++g_fail;                                                             \
            std::printf("FAIL [%s:%d]: " msg "\n", __FILE__, __LINE__,            \
                        ##__VA_ARGS__);                                           \
        }                                                                         \
    } while (0)

// ---------------------------------------------------------------------------
// FMC Harness (clk_80 = 2x clk_40, behavioural SDRAM + ROM backends)
// ---------------------------------------------------------------------------
struct FmcHarness {
    Viifx_fmc dut;
    std::unordered_map<uint32_t, uint32_t> sdram;
    std::unordered_map<uint32_t, uint64_t> rom;
    uint64_t sdram_rd_count = 0;
    uint64_t sdram_wr_count = 0;
    uint64_t rom_rd_count   = 0;

    // Pending SDRAM burst state
    bool     sdram_burst_active = false;
    uint32_t sdram_burst_base   = 0;
    int      sdram_burst_beat   = 0;

    // Pending ROM burst state
    bool     rom_burst_active = false;
    uint32_t rom_burst_line   = 0;
    int      rom_burst_beat   = 0;

    // Configurable multi-cycle SDRAM write latency (clk_80 cycles before sdram_ack)
    int      sdram_wr_delay_cfg = 0;
    int      sdram_wr_timer     = 0;

    FmcHarness() {
        reset();
    }

    void reset() {
        dut.clk_80           = 0;
        dut.clk_40           = 0;
        dut.reset            = 1;
        dut.cfg_ram_size_sel = 0;
        dut.rom_overlay_map0 = 0;
        dut.rom_wait_cfg     = 0;
        dut.fmc_io_cs        = 0;
        dut.fmc_io_we        = 0;
        dut.fmc_io_addr      = 0;
        dut.fmc_io_din_d24   = 0;
        dut.cpu_mem_sel      = 0;
        dut.cpu_addr         = 0;
        dut.cpu_siz          = 0;
        dut.cpu_rw           = 1;
        dut.cpu_as_n         = 1;
        dut.cpu_ds_n         = 1;
        dut.cpu_cbreq_n      = 1;
        dut.cpu_ciout_n      = 1;
        dut.cpu_wdata        = 0;
        dut.dma_req          = 0;
        dut.dma_we           = 0;
        dut.dma_addr         = 0;
        dut.dma_be           = 0;
        dut.dma_wdata        = 0;
        dut.sdram_ack        = 0;
        dut.sdram_rvalid     = 0;
        dut.sdram_rword_idx  = 0;
        dut.sdram_rdata      = 0;
        dut.rom_rd_valid     = 0;
        dut.rom_rd_beat      = 0;
        dut.rom_rd_data      = 0;

        for (int i = 0; i < 8; ++i) tick_40();
        dut.reset = 0;
        tick_40();
    }

    void step_backends() {
        dut.sdram_ack    = 0;
        dut.sdram_rvalid = 0;
        dut.rom_rd_valid = 0;

        if (sdram_burst_active) {
            dut.sdram_rvalid    = 1;
            dut.sdram_rword_idx = sdram_burst_beat & 3;
            uint32_t waddr      = (sdram_burst_base & ~3u) | (sdram_burst_beat & 3u);
            dut.sdram_rdata     = sdram.count(waddr) ? sdram[waddr] : 0u;
            ++sdram_burst_beat;
            if (sdram_burst_beat >= 4) sdram_burst_active = false;
        } else if (dut.sdram_rd_req) {
            dut.sdram_ack      = 1;
            sdram_burst_active = true;
            sdram_burst_base   = dut.sdram_addr;
            sdram_burst_beat   = 0;
            ++sdram_rd_count;
        } else if (dut.sdram_wr_req) {
            if (sdram_wr_timer < sdram_wr_delay_cfg) {
                ++sdram_wr_timer;
            } else {
                sdram_wr_timer = 0;
                dut.sdram_ack  = 1;
                uint32_t cur   = sdram.count(dut.sdram_addr) ? sdram[dut.sdram_addr] : 0u;
                uint32_t mask  = 0;
                if (dut.sdram_be & 0x8) mask |= 0xFF000000u;
                if (dut.sdram_be & 0x4) mask |= 0x00FF0000u;
                if (dut.sdram_be & 0x2) mask |= 0x0000FF00u;
                if (dut.sdram_be & 0x1) mask |= 0x000000FFu;
                sdram[dut.sdram_addr] = (cur & ~mask) | (dut.sdram_wdata & mask);
                ++sdram_wr_count;
            }
        } else {
            sdram_wr_timer = 0;
        }

        if (rom_burst_active) {
            dut.rom_rd_valid = 1;
            dut.rom_rd_beat  = rom_burst_beat & 1;
            uint32_t key     = (rom_burst_line << 1) | (rom_burst_beat & 1);
            dut.rom_rd_data  = rom.count(key) ? rom[key] : 0ULL;
            ++rom_burst_beat;
            if (rom_burst_beat >= 2) rom_burst_active = false;
        } else if (dut.rom_rd_req) {
            rom_burst_active = true;
            rom_burst_line   = dut.rom_line_addr;
            rom_burst_beat   = 0;
            ++rom_rd_count;
        }
    }

    void half_s0_s2() {
        dut.clk_80 = 1;
        dut.clk_40 = 1;
        dut.eval();
        step_backends();
        dut.clk_80 = 0;
        dut.eval();
    }

    void half_s1_s3() {
        dut.clk_80 = 1;
        dut.clk_40 = 0;
        dut.eval();
        step_backends();
        dut.clk_80 = 0;
        dut.eval();
    }

    void tick_40() {
        half_s0_s2();
        half_s1_s3();
    }

    // FMCConfig serial shift ($50F1_C000 +$00) / latch (+$10)
    uint8_t fmc_shift_read() {
        dut.fmc_io_cs   = 1;
        dut.fmc_io_we   = 0;
        dut.fmc_io_addr = 0x00;
        tick_40();
        uint8_t bit = dut.fmc_io_dout_d24 & 1;
        dut.fmc_io_cs = 0;
        tick_40();
        return bit;
    }

    void fmc_shift_write(uint8_t bit) {
        dut.fmc_io_cs      = 1;
        dut.fmc_io_we      = 1;
        dut.fmc_io_addr    = 0x00;
        dut.fmc_io_din_d24 = bit & 1;
        tick_40();
        dut.fmc_io_cs = 0;
        dut.fmc_io_we = 0;
        tick_40();
    }

    void fmc_latch() {
        dut.fmc_io_cs   = 1;
        dut.fmc_io_we   = 1;
        dut.fmc_io_addr = 0x10;
        tick_40();
        dut.fmc_io_cs = 0;
        dut.fmc_io_we = 0;
        tick_40();
    }

    struct CpuResult {
        bool     ok;
        bool     berr;
        bool     halt;
        bool     cback;
        uint32_t data[4];
        int      beats;
    };

    CpuResult cpu_read(uint32_t addr, uint8_t siz, bool burst, bool ciout_n = true) {
        CpuResult res{};
        dut.cpu_addr    = addr;
        dut.cpu_siz     = siz & 3;
        dut.cpu_rw      = 1;
        dut.cpu_cbreq_n = burst ? 0 : 1;
        dut.cpu_ciout_n = ciout_n ? 1 : 0;
        half_s0_s2();

        half_s1_s3();
        dut.cpu_mem_sel = 1;
        dut.cpu_as_n    = 0;
        dut.cpu_ds_n    = 0;
        dut.eval();

        for (int cyc = 0; cyc < 64; ++cyc) {
            bool pre_sterm = !dut.cpu_sterm_n;
            bool pre_cback = !dut.cpu_cback_n;
            uint32_t pre_d = dut.cpu_rdata;
            half_s0_s2();

            bool pre_berr = !dut.cpu_berr_n;
            bool pre_halt = !dut.cpu_halt_n;
            uint32_t s3_d = pre_sterm ? pre_d : dut.cpu_rdata;
            half_s1_s3();

            bool berr  = pre_berr  || !dut.cpu_berr_n;
            bool halt  = pre_halt  || !dut.cpu_halt_n;
            bool sterm = pre_sterm;
            bool cback = pre_cback;
            uint32_t d = s3_d;

            if (berr) {
                res.berr = true;
                res.halt = halt;
                break;
            }
            if (sterm) {
                res.ok = true;
                if (cback) res.cback = true;
                res.data[res.beats++] = d;
                if (!burst || !cback || res.beats >= 4) break;
            }
        }

        half_s0_s2();
        dut.cpu_mem_sel = 0;
        dut.cpu_as_n    = 1;
        dut.cpu_ds_n    = 1;
        dut.cpu_cbreq_n = 1;
        dut.cpu_ciout_n = 1;
        half_s1_s3();
        for (int w = 0; w < (res.berr && res.halt ? 4 : 1); ++w) tick_40();
        return res;
    }

    CpuResult cpu_read_with_retry(uint32_t addr, uint8_t siz, bool burst, bool ciout_n = true) {
        CpuResult r = cpu_read(addr, siz, burst, ciout_n);
        if (r.berr && r.halt) r = cpu_read(addr, siz, burst, ciout_n);
        return r;
    }

    CpuResult cpu_write(uint32_t addr, uint8_t siz, uint32_t wdata) {
        CpuResult res{};
        dut.cpu_addr  = addr;
        dut.cpu_siz   = siz & 3;
        dut.cpu_rw    = 0;
        dut.cpu_wdata = wdata;
        half_s0_s2();

        half_s1_s3();
        dut.cpu_mem_sel = 1;
        dut.cpu_as_n    = 0;
        dut.cpu_ds_n    = 0;
        dut.eval();

        for (int cyc = 0; cyc < 64; ++cyc) {
            bool pre_sterm = !dut.cpu_sterm_n;
            half_s0_s2();
            bool pre_berr  = !dut.cpu_berr_n;
            half_s1_s3();
            if (pre_berr || !dut.cpu_berr_n) {
                res.berr = true;
                break;
            }
            if (pre_sterm) {
                res.ok = true;
                break;
            }
        }

        half_s0_s2();
        dut.cpu_mem_sel = 0;
        dut.cpu_as_n    = 1;
        dut.cpu_ds_n    = 1;
        dut.cpu_rw      = 1;
        half_s1_s3();
        tick_40();
        return res;
    }

    bool dma_write(uint32_t addr, uint8_t be, uint32_t wdata) {
        dut.dma_req   = 1;
        dut.dma_we    = 1;
        dut.dma_addr  = addr;
        dut.dma_be    = be;
        dut.dma_wdata = wdata;
        bool acked    = false;
        for (int cyc = 0; cyc < 64; ++cyc) {
            tick_40();
            if (dut.dma_ack) {
                acked = true;
                break;
            }
        }
        dut.dma_req = 0;
        dut.dma_we  = 0;
        tick_40();
        return acked;
    }

    bool dma_read(uint32_t addr, uint32_t& rdata_out) {
        dut.dma_req  = 1;
        dut.dma_we   = 0;
        dut.dma_addr = addr;
        dut.dma_be   = 0xF;
        bool acked   = false;
        for (int cyc = 0; cyc < 128; ++cyc) {
            tick_40();
            if (dut.dma_ack) {
                rdata_out = dut.dma_rdata;
                acked     = true;
                break;
            }
        }
        dut.dma_req = 0;
        tick_40();
        return acked;
    }

    // Cycle-exact MC68030 synchronous bus write (S0->S1->S2->S3, zero idle gap for back-to-back stores)
    bool cpu_write_sync_b2b(uint32_t addr, uint8_t siz, uint32_t wdata, int& bclks_out) {
        // S0 (clk_40 high): drive address, size, direction, write data
        dut.cpu_addr    = addr;
        dut.cpu_siz     = siz & 3;
        dut.cpu_rw      = 0;
        dut.cpu_wdata   = wdata;
        dut.cpu_mem_sel = 1;
        dut.cpu_as_n    = 1;
        dut.cpu_ds_n    = 1;
        dut.eval();
        half_s0_s2();

        // S1 (clk_40 low): assert /AS on S0->S1 falling edge
        dut.cpu_as_n = 0;
        dut.eval();
        half_s1_s3();

        int bclks = 1;
        bool ok   = false;
        for (int wait_cyc = 0; wait_cyc < 64; ++wait_cyc) {
            bool pre_sterm = !dut.cpu_sterm_n;
            // Rising clk_40 edge (S1->S2 or Sw->S2): MC68030 samples /STERM
            half_s0_s2();
            ++bclks;
            if (pre_sterm) {
                // S2->S3 falling edge: assert /DS during S2/S3, then end cycle after S3
                dut.cpu_ds_n = 0;
                dut.eval();
                half_s1_s3();
                ok = true;
                break;
            }
            if (!dut.cpu_berr_n) {
                half_s1_s3();
                break;
            }
            // Wait state: /DS asserted at S2->S3 falling edge
            dut.cpu_ds_n = 0;
            dut.eval();
            half_s1_s3();
        }

        // End of S3: negate /AS and /DS ready for immediate next S0
        dut.cpu_as_n    = 1;
        dut.cpu_ds_n    = 1;
        dut.cpu_mem_sel = 0;
        dut.cpu_rw      = 1;
        dut.eval();
        bclks_out = bclks;
        return ok;
    }
};

// ---------------------------------------------------------------------------
// 1. FMCConfig 16-bit serial shift register & FMCLatch
// ---------------------------------------------------------------------------
static void test_fmc_config() {
    FmcHarness h;

    // Shift in 16-bit pattern 0xA55A (LSB first, matching real FMCConfig D24 shift) without latching
    uint16_t pattern = 0xA55A;
    for (int i = 0; i < 16; ++i) {
        h.fmc_shift_write((pattern >> i) & 1);
    }
    // Parity enable must NOT change before FMCLatch (+$10)
    CHECK(h.dut.fmc_parity_en == 0, "FMCConfig: parity_en changed before FMCLatch");

    // Non-destructive 16-read rotation (LSB first)
    uint16_t read1 = 0, read2 = 0;
    for (int i = 0; i < 16; ++i) read1 |= (uint16_t(h.fmc_shift_read()) << i);
    for (int i = 0; i < 16; ++i) read2 |= (uint16_t(h.fmc_shift_read()) << i);
    CHECK(read1 == pattern, "FMCConfig: 16-read rotation mismatch (got 0x%04X)", read1);
    CHECK(read2 == pattern, "FMCConfig: second 16-read rotation not non-destructive (got 0x%04X)", read2);

    // Latch pattern with bit 4 = 1 (parity enable)
    h.fmc_latch();
    CHECK(h.dut.fmc_parity_en == 1, "FMCConfig: fmc_parity_en not asserted after FMCLatch");
}

// ---------------------------------------------------------------------------
// 2. Unpopulated Bank B 'Tina' failure & Bank A+B contiguous stitching
// ---------------------------------------------------------------------------
static void test_bank_ab_stitching() {
    FmcHarness h;
    // RAM_CFG_4MB (0): Bank A = 4 MB, Bank B = empty
    h.dut.cfg_ram_size_sel = 0;
    h.tick_40();
    h.cpu_write(0x00400000u, 0, 0x54696E61u); // 'Tina' at 4 MB
    auto r = h.cpu_read(0x00400000u, 0, false);
    CHECK(r.berr || (r.ok && r.data[0] != 0x54696E61u),
          "Bank B unpopulated (4MB) unexpectedly returned 'Tina'");

    // RAM_CFG_128MB (5): Bank A = 64 MB, Bank B = 64 MB
    h.dut.cfg_ram_size_sel = 5;
    h.tick_40();
    h.cpu_write(0x04000000u, 0, 0x54696E61u); // 64 MB boundary
    auto r128 = h.cpu_read_with_retry(0x04000000u, 0, false);
    CHECK(r128.ok && r128.data[0] == 0x54696E61u,
          "Bank B populated (128MB) failed 'Tina' readback");
}

// ---------------------------------------------------------------------------
// 3. 32 KB Direct-Mapped L2 Cache adversarial cases
// ---------------------------------------------------------------------------
static void test_l2_cache() {
    FmcHarness h;
    h.dut.cfg_ram_size_sel = 1; // 8 MB
    h.sdram[0x00001000u >> 2] = 0x11223344u;
    h.sdram[0x00001004u >> 2] = 0x55667788u;
    h.sdram[0x00001008u >> 2] = 0x99AABBCCu;
    h.sdram[0x0000100Cu >> 2] = 0xDDEEFF00u;

    // 3a. Single non-burst read miss must NOT allocate in L2
    uint64_t rd_before = h.sdram_rd_count;
    auto r_single = h.cpu_read_with_retry(0x00001000u, 0, false);
    CHECK(r_single.ok && r_single.data[0] == 0x11223344u, "L2: single read miss failed");
    auto r_single2 = h.cpu_read_with_retry(0x00001000u, 0, false);
    CHECK(r_single2.ok && h.sdram_rd_count >= rd_before + 2,
          "L2: single non-burst read miss allocated in L2");

    // 3b. Burst read miss asserts /BERR+/HALT retry, then fills 4 wrapped longwords
    auto r_retry = h.cpu_read(0x00001004u, 0, true);
    CHECK(r_retry.berr && r_retry.halt, "L2: burst miss did not assert /BERR+/HALT retry");
    auto r_fill = h.cpu_read(0x00001004u, 0, true);
    CHECK(r_fill.ok && r_fill.cback && r_fill.beats == 4 &&
          r_fill.data[0] == 0x55667788u && r_fill.data[1] == 0x99AABBCCu &&
          r_fill.data[2] == 0xDDEEFF00u && r_fill.data[3] == 0x11223344u,
          "L2: burst fill wrapped order mismatch");

    // 3c. Subsequent read hit returns /STERM=0 with /CBACK=1 (no burst on hit)
    rd_before = h.sdram_rd_count;
    auto r_hit = h.cpu_read(0x00001008u, 0, true);
    CHECK(r_hit.ok && !r_hit.cback && r_hit.data[0] == 0x99AABBCCu &&
          h.sdram_rd_count == rd_before,
          "L2: read hit did not return /CBACK=1 without SDRAM access");

    // 3d. MAP1 (rom_overlay_map0) swap test (POST #90 FMCCacheTest)
    h.rom[(0x00008000u >> 3)] = 0xCAFEBABEDEADBEEFULL;
    h.dut.rom_overlay_map0    = 1;
    h.tick_40();
    (void)h.cpu_read(0x00008000u, 0, true); // retry
    auto r_rom = h.cpu_read(0x00008000u, 0, true);
    CHECK(r_rom.ok && r_rom.data[0] == 0xCAFEBABEu, "L2 MAP1: ROM burst fill failed");

    h.dut.rom_overlay_map0 = 0;
    h.tick_40();
    auto r_map0 = h.cpu_read(0x00008000u, 0, false);
    CHECK(r_map0.ok && r_map0.data[0] == 0xCAFEBABEu, "L2 MAP1: stale ROM hit failed");
    h.cpu_write(0x00008000u, 0, ~0xCAFEBABEu);
    h.dut.rom_overlay_map0 = 1;
    h.tick_40();
    auto r_map1 = h.cpu_read(0x00008000u, 0, false);
    CHECK(r_map1.ok && r_map1.data[0] == ~0xCAFEBABEu, "L2 MAP1: ~ROM hit failed");

    h.dut.rom_overlay_map0 = 0;

    // 3e. Sub-word CPU write-through & SCSI DMA write snoop
    h.cpu_write(0x00001001u, 1, 0xAA000000u); // byte lane
    CHECK(h.dma_write(0x00001008u, 0x4, 0x00550000u), "DMA write snoop ack failed");
    auto r_snoop = h.cpu_read(0x00001008u, 0, false);
    CHECK(r_snoop.ok && r_snoop.data[0] == 0x9955BBCCu,
          "L2: DMA write snoop corrupted neighboring lanes (got 0x%08X)", r_snoop.data[0]);

    // 3f. Cache-inhibited (cpu_ciout_n=0) read bypasses L2
    h.sdram[0x0000100Cu >> 2] = 0x12345678u;
    auto r_ci = h.cpu_read_with_retry(0x0000100Cu, 0, false, false);
    CHECK(r_ci.ok && r_ci.data[0] == 0x12345678u, "L2: CIOUT=0 did not bypass L2");
}

// ---------------------------------------------------------------------------
// 4. iifx_rpu WWP wrong-parity write & lane-accurate heal
// ---------------------------------------------------------------------------
static void test_rpu() {
    Viifx_rpu dut;
    dut.clk_40        = 0;
    dut.reset         = 1;
    dut.rpu_enable    = 1;
    dut.fmc_parity_en = 1;
    dut.io_cs         = 0;
    dut.io_we         = 0;
    dut.io_addr       = 0;
    dut.io_din_d24    = 0;
    dut.mem_rd_stb    = 0;
    dut.mem_wr_stb    = 0;
    dut.mem_word_addr = 0;
    dut.mem_be        = 0;

    auto tick = [&]() {
        dut.clk_40 = 1;
        dut.eval();
        dut.clk_40 = 0;
        dut.eval();
    };
    for (int i = 0; i < 4; ++i) tick();
    dut.reset = 0;
    tick();

    // Enable WWP (wrong-parity write)
    dut.io_cs      = 1;
    dut.io_we      = 1;
    dut.io_addr    = 0x00;
    dut.io_din_d24 = 1;
    tick();
    dut.io_cs = 0;
    dut.io_we = 0;
    tick();

    // Write byte lane 2 (be=0x4) at word 0x100
    dut.mem_wr_stb    = 1;
    dut.mem_word_addr = 0x100;
    dut.mem_be        = 0x4;
    tick();
    dut.mem_wr_stb = 0;
    tick();

    // Reset RPU pointer (+$10) then clear WWP (+$00 = 0)
    dut.io_cs = 1; dut.io_we = 1; dut.io_addr = 0x10; tick(); dut.io_cs = 0; dut.io_we = 0; tick();
    dut.io_cs = 1; dut.io_we = 1; dut.io_addr = 0x00; dut.io_din_d24 = 0; tick();
    dut.io_cs = 0; dut.io_we = 0; tick();

    // Read different lane (be=0x1) -> must NOT fire rpu_irq
    dut.mem_rd_stb    = 1;
    dut.mem_word_addr = 0x100;
    dut.mem_be        = 0x1;
    tick();
    dut.mem_rd_stb = 0;
    tick();
    CHECK(dut.rpu_irq == 0, "RPU: reading clean lane fired rpu_irq");

    // Read corrupted lane (be=0x4) -> MUST fire rpu_irq
    dut.mem_rd_stb    = 1;
    dut.mem_word_addr = 0x100;
    dut.mem_be        = 0x4;
    tick();
    dut.mem_rd_stb = 0;
    tick();
    CHECK(dut.rpu_irq == 1, "RPU: reading corrupted lane did not fire rpu_irq");

    // Overwrite corrupted lane with WWP=0 + clear error -> heals parity
    dut.mem_wr_stb    = 1;
    dut.mem_word_addr = 0x100;
    dut.mem_be        = 0x4;
    tick();
    dut.mem_wr_stb = 0;
    // Clear parity error latch per Apple RPU sequence: rpuReset (+$10), clr.b (+$00=0), st.b (+$00=1)
    dut.io_cs = 1; dut.io_we = 1; dut.io_addr = 0x10; tick(); dut.io_cs = 0; dut.io_we = 0; tick();
    dut.io_cs = 1; dut.io_we = 1; dut.io_addr = 0x00; dut.io_din_d24 = 0; tick(); dut.io_cs = 0; dut.io_we = 0; tick();
    dut.io_cs = 1; dut.io_we = 1; dut.io_addr = 0x00; dut.io_din_d24 = 1; tick(); dut.io_cs = 0; dut.io_we = 0; tick();

    dut.mem_rd_stb    = 1;
    dut.mem_word_addr = 0x100;
    dut.mem_be        = 0x4;
    tick();
    dut.mem_rd_stb = 0;
    tick();
    CHECK(dut.rpu_irq == 0, "RPU: overwriting with WWP=0 did not heal parity");
}

// ---------------------------------------------------------------------------
// 5. iifx_ddram_arb 4-port arbitration + DDRAM_BUSY stalls + multi-beat bursts
// ---------------------------------------------------------------------------
static void test_ddram_arb() {
    Viifx_ddram_arb dut;
    dut.clk_80           = 0;
    dut.reset            = 1;
    dut.DDRAM_BUSY       = 0;
    dut.DDRAM_DOUT       = 0;
    dut.DDRAM_DOUT_READY = 0;
    dut.vscan_rd_req     = 0;
    dut.vscan_word_addr  = 0;
    dut.vscan_burst_len  = 0;
    dut.rom_wr_req       = 0;
    dut.rom_wr_word_addr = 0;
    dut.rom_wr_be        = 0;
    dut.rom_wr_data      = 0;
    dut.rom_rd_req       = 0;
    dut.rom_line_addr    = 0;
    dut.vcpu_req         = 0;
    dut.vcpu_we          = 0;
    dut.vcpu_word_addr   = 0;
    dut.vcpu_be          = 0;
    dut.vcpu_wdata       = 0;
    dut.flp_req          = 0;
    dut.flp_we           = 0;
    dut.flp_word_addr    = 0;
    dut.flp_be           = 0;
    dut.flp_wdata        = 0;

    auto tick = [&]() {
        dut.clk_80 = 1;
        dut.eval();
        dut.clk_80 = 0;
        dut.eval();
    };
    for (int i = 0; i < 4; ++i) tick();
    dut.reset = 0;
    tick();

    // Simultaneous requests on all 4 ports with DDRAM_BUSY stalls
    dut.vscan_rd_req    = 1;
    dut.vscan_word_addr = 0x10;
    dut.vscan_burst_len = 4;
    dut.rom_rd_req      = 1;
    dut.rom_line_addr   = 0x20;
    dut.vcpu_req        = 1;
    dut.vcpu_we         = 1;
    dut.vcpu_word_addr  = 0x30;
    dut.vcpu_be         = 0xFF;
    dut.vcpu_wdata      = 0xDEADBEEFCAFEBABEULL;
    dut.flp_req         = 1;
    dut.flp_we          = 0;
    dut.flp_word_addr   = 0x40;

    int vscan_acks = 0, rom_beats = 0, vcpu_acks = 0, flp_acks = 0;
    int pending_beats = 0;
    for (int cyc = 0; cyc < 128; ++cyc) {
        dut.DDRAM_BUSY = (cyc % 3 == 0) ? 1 : 0;
        if (pending_beats > 0 && (cyc % 2 == 1)) {
            dut.DDRAM_DOUT_READY = 1;
            dut.DDRAM_DOUT       = 0x0102030405060708ULL + cyc;
            --pending_beats;
        } else {
            dut.DDRAM_DOUT_READY = 0;
        }
        bool cmd_rd = (!dut.DDRAM_BUSY && dut.DDRAM_RD);
        uint8_t cmd_cnt = dut.DDRAM_BURSTCNT;
        tick();
        if (cmd_rd) pending_beats += (cmd_cnt ? cmd_cnt : 1);
        if (dut.vscan_rd_ack) { ++vscan_acks; dut.vscan_rd_req = 0; }
        if (dut.rom_rd_valid) { ++rom_beats;  if (rom_beats >= 2) dut.rom_rd_req = 0; }
        if (dut.vcpu_ack)     { ++vcpu_acks;  dut.vcpu_req = 0; }
        if (dut.flp_ack)      { ++flp_acks;   dut.flp_req = 0; }
    }
    CHECK(vscan_acks > 0 && rom_beats >= 2 && vcpu_acks > 0 && flp_acks > 0,
          "DDRAM_ARB: starved port(s) vscan=%d rom=%d vcpu=%d flp=%d",
          vscan_acks, rom_beats, vcpu_acks, flp_acks);
}

// ---------------------------------------------------------------------------
// 6. Authentic 4-Longword Zero-Wait-State Write FIFO + L2/DMA Coherency
// ---------------------------------------------------------------------------
static void test_fmc_4lw_write_fifo() {
    FmcHarness h;
    h.dut.cfg_ram_size_sel = 1; // 8 MB
    h.sdram_wr_delay_cfg   = 16; // 17 clk_80 cycles per SDRAM write (refresh/row-miss stall > 8 BCLKs)
    h.tick_40();

    // 6a. 4 back-to-back CPU stores must ALL complete in 2 clk_40 cycles (0 wait states via /STERM)
    uint64_t wr_before = h.sdram_wr_count;
    int bclks[5]       = {0, 0, 0, 0, 0};
    const uint32_t base_a = 0x00010000u;
    const uint32_t vals[5] = {
        0xA0A00001u, 0xB1B10002u, 0xC2C20003u, 0xD3D30004u, 0xE4E40005u
    };

    for (int i = 0; i < 4; ++i) {
        bool ok = h.cpu_write_sync_b2b(base_a + i * 4u, 0, vals[i], bclks[i]);
        CHECK(ok && bclks[i] == 2,
              "FMC 4-LW FIFO: back-to-back write %d took %d BCLKs (expected 2 BCLKs / 0-WS)",
              i, bclks[i]);
    }
    // Verify all 4 writes are genuinely buffered in the 4-entry FIFO before any SDRAM write completes
    uint64_t drained_after_4 = h.sdram_wr_count - wr_before;
    CHECK(drained_after_4 == 0,
          "FMC 4-LW FIFO: expected all 4 writes buffered in-flight after 8 BCLKs (drained=%llu)",
          (unsigned long long)drained_after_4);

    // 5th immediate back-to-back write when FIFO is full must stall cleanly (>2 BCLKs) without data loss
    bool ok5 = h.cpu_write_sync_b2b(base_a + 16u, 0, vals[4], bclks[4]);
    CHECK(ok5 && bclks[4] > 2,
          "FMC 4-LW FIFO: 5th write into full FIFO should insert wait states (got %d BCLKs)",
          bclks[4]);

    // Immediate L2-miss burst read of the just-written line BEFORE FIFO has finished draining!
    // Must drain all pending FIFO writes to SDRAM first and return 100% coherent data.
    auto r_burst = h.cpu_read_with_retry(base_a, 0, true);
    CHECK(r_burst.ok && r_burst.beats == 4 &&
          r_burst.data[0] == vals[0] && r_burst.data[1] == vals[1] &&
          r_burst.data[2] == vals[2] && r_burst.data[3] == vals[3],
          "FMC 4-LW FIFO: immediate L2-miss burst read-after-write stale data "
          "(%08X %08X %08X %08X)",
          r_burst.data[0], r_burst.data[1], r_burst.data[2], r_burst.data[3]);

    auto r_fifth = h.cpu_read_with_retry(base_a + 16u, 0, false);
    CHECK(r_fifth.ok && r_fifth.data[0] == vals[4],
          "FMC 4-LW FIFO: 5th waited write readback mismatch (got 0x%08X)", r_fifth.data[0]);

    // 6b. L2 hit write-through + aliased L2 write-miss invalidation across 4 zero-WS writes
    // Line base_a ($0001_0000..0C) is now resident in L2. Alias at $0001_8000 maps to same L2 index.
    const uint32_t alias_a = base_a + 0x8000u;
    h.sdram[(alias_a + 0u) >> 2]  = 0x11112222u;
    h.sdram[(alias_a + 4u) >> 2]  = 0x33334444u;
    h.sdram[(alias_a + 8u) >> 2]  = 0x55556666u;
    h.sdram[(alias_a + 12u) >> 2] = 0x77778888u;

    int b0 = 0, b1 = 0, b2 = 0, b3 = 0;
    CHECK(h.cpu_write_sync_b2b(base_a + 0u,  0, 0xCAFE0000u, b0) && b0 == 2, "4-LW mix wr0");
    CHECK(h.cpu_write_sync_b2b(base_a + 4u,  0, 0xCAFE0004u, b1) && b1 == 2, "4-LW mix wr1");
    // Partial word write to aliased line invalidates L2 index while queuing byte-lane merge to SDRAM
    CHECK(h.cpu_write_sync_b2b(alias_a + 4u, 2, 0x99AA0000u, b2) && b2 == 2, "4-LW mix wr2");
    CHECK(h.cpu_write_sync_b2b(alias_a + 10u, 2, 0x0000BBCCu, b3) && b3 == 2, "4-LW mix wr3");

    auto r_alias = h.cpu_read_with_retry(alias_a + 4u, 0, true);
    CHECK(r_alias.ok && r_alias.beats == 4 &&
          r_alias.data[0] == 0x99AA4444u && r_alias.data[1] == 0x5555BBCCu &&
          r_alias.data[2] == 0x77778888u && r_alias.data[3] == 0x11112222u,
          "FMC 4-LW FIFO: aliased partial-write invalidation + refill mismatch "
          "(%08X %08X %08X %08X)",
          r_alias.data[0], r_alias.data[1], r_alias.data[2], r_alias.data[3]);

    // 6c. SCSI DMA read & DMA partial-write coherency while 4 CPU writes are still in flight in wbuf
    const uint32_t dma_base = 0x00024000u;
    for (int i = 0; i < 4; ++i) {
        int bc = 0;
        bool ok = h.cpu_write_sync_b2b(dma_base + i * 4u, 0, 0x44000010u + i, bc);
        CHECK(ok && bc == 2, "FMC 4-LW DMA-read setup write %d not 0-WS", i);
    }
    // Immediate DMA read of 4th word while wbuf is still draining
    uint32_t dma_rd_val = 0;
    CHECK(h.dma_read(dma_base + 12u, dma_rd_val) && dma_rd_val == 0x44000013u,
          "FMC 4-LW FIFO: DMA read saw stale SDRAM before wbuf drained (got 0x%08X)", dma_rd_val);

    // Now 4 back-to-back 0-WS CPU writes followed immediately by a DMA partial-byte write to the 4th word
    for (int i = 0; i < 4; ++i) {
        int bc = 0;
        bool ok = h.cpu_write_sync_b2b(dma_base + i * 4u, 0, 0x88112230u + i, bc);
        CHECK(ok && bc == 2, "FMC 4-LW DMA-write setup write %d not 0-WS", i);
    }
    CHECK(h.dma_write(dma_base + 12u, 0x6, 0x00EEFF00u),
          "FMC 4-LW FIFO: DMA partial write after 4 CPU stores failed to ack");
    auto r_after_dma = h.cpu_read_with_retry(dma_base + 12u, 0, false, false);
    CHECK(r_after_dma.ok && r_after_dma.data[0] == 0x88EEFF33u,
          "FMC 4-LW FIFO: buffered CPU write overwrote newer DMA write (got 0x%08X)",
          r_after_dma.data[0]);

    // 6d. Simultaneous push + pop stress: SDRAM drain rate == CPU 2-BCLK store rate (4 clk_80 cycles)
    h.sdram_wr_delay_cfg = 3; // 4 clk_80 cycles per SDRAM write
    for (int i = 0; i < 8; ++i) h.tick_40(); // Ensure FIFO starts empty
    const uint32_t stream_base = 0x00030000u;
    for (int i = 0; i < 16; ++i) {
        int bc = 0;
        bool ok = h.cpu_write_sync_b2b(stream_base + i * 4u, 0, 0xF00D0000u | i, bc);
        CHECK(ok && bc == 2,
              "FMC 4-LW simultaneous push/pop stream write %d stalled (%d BCLKs)", i, bc);
    }
    for (int i = 0; i < 8; ++i) h.tick_40();
    for (int i = 0; i < 16; ++i) {
        uint32_t waddr = (stream_base + i * 4u) >> 2;
        uint32_t got   = h.sdram.count(waddr) ? h.sdram[waddr] : 0u;
        CHECK(got == (0xF00D0000u | static_cast<uint32_t>(i)),
              "FMC 4-LW simultaneous push/pop word %d mismatch (got 0x%08X)", i, got);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    test_fmc_config();
    test_bank_ab_stitching();
    test_l2_cache();
    test_rpu();
    test_ddram_arb();
    test_fmc_4lw_write_fifo();

    std::printf("SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
