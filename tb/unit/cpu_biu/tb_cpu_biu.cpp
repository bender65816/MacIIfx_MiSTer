// Unit and FMC-integration Verilator testbench for Motorola MC68030
// mc68030_cache_biu (256B I$, 256B WT D$, 1-deep WPB, posedge clk_80 S0..S5 Pin BIU).
// Reference: MC68030UM/AD Sections 5, 6, 7, 8.2.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <vector>

#include "Vmc68030_cache_biu.h"
#include "Vtb_cpu_biu_fmc_wrap.h"
#include "verilated.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg, ...)                                                     \
    do {                                                                          \
        if (cond) {                                                               \
            ++g_pass;                                                             \
        } else {                                                                  \
            ++g_fail;                                                             \
            std::printf("FAIL [line %d]: " msg "\n", __LINE__, ##__VA_ARGS__);    \
        }                                                                         \
    } while (0)

// mc68030_pkg::mem_op_t encodings
enum MemOp : uint8_t {
    MEM_NOP          = 0,
    MEM_RD_DATA      = 1,
    MEM_WR_DATA      = 2,
    MEM_RD_PROG      = 3,
    MEM_RD_SUPV_DATA = 4,
    MEM_WR_SUPV_DATA = 5,
    MEM_RD_SFC       = 6,
    MEM_WR_DFC       = 7,
    MEM_RMW_RD       = 8,
    MEM_RMW_WR       = 9,
    MEM_RMW_REL      = 10,
    MEM_CIR_RD       = 11,
    MEM_CIR_WR       = 12,
    MEM_IACK         = 13,
    MEM_PMMU_RD      = 14,
    MEM_PMMU_RMW_WR  = 15
};

// mc68030_pkg::op_size_t encodings
enum OpSize : uint8_t {
    SZ_BYTE = 0,
    SZ_WORD = 1,
    SZ_LONG = 2
};

// CACR control bits (MC68030UM Figure 6-14)
static constexpr uint32_t CACR_EI  = (1u << 0);
static constexpr uint32_t CACR_FI  = (1u << 1);
static constexpr uint32_t CACR_CEI = (1u << 2);
static constexpr uint32_t CACR_CI  = (1u << 3);
static constexpr uint32_t CACR_IBE = (1u << 4);
static constexpr uint32_t CACR_ED  = (1u << 8);
static constexpr uint32_t CACR_FD  = (1u << 9);
static constexpr uint32_t CACR_CED = (1u << 10);
static constexpr uint32_t CACR_CD  = (1u << 11);
static constexpr uint32_t CACR_DBE = (1u << 12);
static constexpr uint32_t CACR_WA  = (1u << 13);

// ---------------------------------------------------------------------------
// Pin-Level MC68030 Bus Slave Model & Harness
// ---------------------------------------------------------------------------
enum SlaveMode {
    SLAVE_STERM_2CLK = 0,   // Immediate 2-BCLK STERM (no burst)
    SLAVE_STERM_BURST4,     // 5-BCLK 4-word wrap burst (CBACK=0 for beats 0..2, 1 on beat 3)
    SLAVE_STERM_BURST2,     // Early CBACK negation on beat 1 (only 2 words burst)
    SLAVE_STERM_BURST_BERR3,// Late /BERR on 3rd word (beat index 2) of burst
    SLAVE_STERM_BERR_BEAT0, // /BERR on beat 0 of burst request
    SLAVE_DSACK_32,         // Async 32-bit DSACK=11
    SLAVE_DSACK_16,         // Async 16-bit DSACK=10
    SLAVE_DSACK_8,          // Async 8-bit DSACK=01
    SLAVE_BERR,             // Async /BERR fault
    SLAVE_RETRY_N,          // Assert /BERR+/HALT retry for retry_count attempts, then STERM/DSACK
    SLAVE_LATE_RETRY_STERM, // Assert STERM at S2, then late /BERR+/HALT at S3
    SLAVE_IACK_VEC_8,       // Vectored IACK on 8-bit port (D31:24)
    SLAVE_IACK_VEC_16,      // Vectored IACK on 16-bit port (D23:16)
    SLAVE_IACK_VEC_32,      // Vectored IACK on 32-bit port (D7:0)
    SLAVE_IACK_AVEC,        // Autovectored IACK (/AVEC=0)
    SLAVE_IACK_SPURIOUS,    // Spurious IACK (/BERR=0)
    SLAVE_MANUAL            // Pins controlled manually by test
};

struct BiuBusLog {
    uint32_t addr;
    uint8_t  fc;
    uint8_t  siz;
    bool     rw;
    bool     ocs;
    bool     rmc;
    bool     cbreq;
    bool     ciout;
    uint32_t d_out;
};

struct BiuHarness {
    Vmc68030_cache_biu dut;
    std::unordered_map<uint32_t, uint8_t> mem;

    SlaveMode mode            = SLAVE_STERM_2CLK;
    SlaveMode post_retry_mode = SLAVE_STERM_2CLK;
    int       wait_bclks      = 0;
    int       retry_remaining = 0;
    int       halt_hold_bclks = 0;
    uint8_t   iack_vector     = 0x40;
    bool      drive_ciin      = false;
    bool      berr_on_fill_2nd_cyc = false;
    bool      relinquish_br_on_retry = false;

    // Slave internal tracking across clk_80 half-cycles
    bool     prev_as_n       = true;
    int      as_bclk_age     = 0;
    bool     in_sync_burst   = false;
    uint32_t burst_base_addr = 0;
    int      burst_beat_idx  = 0;
    int      halt_stretch    = 0;
    bool     cur_cyc_ocs     = false;
    int      bus_cycle_cnt   = 0;
    std::vector<BiuBusLog> logs;

    uint64_t half_ticks      = 0;

    BiuHarness() {
        reset();
    }

    uint8_t rd8(uint32_t a) const {
        auto it = mem.find(a);
        return (it != mem.end()) ? it->second : 0u;
    }

    uint16_t rd16(uint32_t a) const {
        return (uint16_t(rd8(a)) << 8) | uint16_t(rd8(a + 1));
    }

    uint32_t rd32(uint32_t a) const {
        return (uint32_t(rd8(a)) << 24) | (uint32_t(rd8(a + 1)) << 16) |
               (uint32_t(rd8(a + 2)) << 8) | uint32_t(rd8(a + 3));
    }

    void wr8(uint32_t a, uint8_t v) { mem[a] = v; }

    void wr32(uint32_t a, uint32_t v) {
        mem[a + 0] = (v >> 24) & 0xFFu;
        mem[a + 1] = (v >> 16) & 0xFFu;
        mem[a + 2] = (v >> 8) & 0xFFu;
        mem[a + 3] = v & 0xFFu;
    }

    static uint32_t siz_bytes(uint8_t siz) {
        switch (siz & 3u) {
            case 1:  return 1;
            case 2:  return 2;
            case 3:  return 3;
            default: return 4;
        }
    }

    void capture_bus_write(int port_bits, uint32_t addr, uint8_t siz, uint32_t d_o) {
        uint32_t want = siz_bytes(siz);
        uint32_t off  = addr & 3u;
        if (port_bits == 32) {
            uint32_t cap = 4u - off;
            uint32_t mv  = (want < cap) ? want : cap;
            for (uint32_t i = 0; i < mv; ++i) {
                uint32_t lane = off + i;
                uint8_t b = (d_o >> (8u * (3u - lane))) & 0xFFu;
                wr8((addr & ~3u) + lane, b);
            }
        } else if (port_bits == 16) {
            uint32_t cap = 2u - (off & 1u);
            uint32_t mv  = (want < cap) ? want : cap;
            if (off & 1u) {
                // Odd byte transferred on D23:16
                wr8(addr, (d_o >> 16) & 0xFFu);
            } else {
                wr8(addr, (d_o >> 24) & 0xFFu);
                if (mv == 2u) {
                    wr8(addr + 1u, (d_o >> 16) & 0xFFu);
                }
            }
        } else {
            // 8-bit port always wired to D31:24
            wr8(addr, (d_o >> 24) & 0xFFu);
        }
    }

    uint32_t build_port_rdata(int port_bits, uint32_t addr) const {
        if (port_bits == 32) {
            return rd32(addr & ~3u);
        } else if (port_bits == 16) {
            uint16_t w = rd16(addr & ~1u);
            return (uint32_t(w) << 16) | 0x0000DEADu;
        } else {
            uint8_t b = rd8(addr);
            return (uint32_t(b) << 24) | 0x00BEEF55u;
        }
    }

    void default_pins() {
        dut.dsack0_n = 1;
        dut.dsack1_n = 1;
        dut.sterm_n  = 1;
        dut.berr_n   = 1;
        dut.halt_n   = (halt_stretch > 0) ? 0 : 1;
        dut.avec_n   = 1;
        dut.ciin_n   = 1;
        dut.cback_n  = 1;
        dut.d_i      = 0;
    }

    // Update slave combinationally after a clk_80 edge
    void eval_slave(bool after_s0_s2_edge) {
        if (mode == SLAVE_MANUAL) return;

        // Track OCS assertion during S0 (when as_n == 1 && ecs_n == 0)
        if (dut.as_n && !dut.ecs_n) {
            cur_cyc_ocs = (dut.ocs_n == 0);
        }

        if (dut.as_n) {
            prev_as_n     = true;
            as_bclk_age   = 0;
            in_sync_burst = false;
            default_pins();
            if (after_s0_s2_edge && halt_stretch > 0) {
                --halt_stretch;
                dut.halt_n = (halt_stretch > 0) ? 0 : 1;
            }
            return;
        }

        // AS_n is asserted (low)
        if (prev_as_n) {
            prev_as_n   = false;
            as_bclk_age = 0;
            ++bus_cycle_cnt;
            logs.push_back(BiuBusLog{
                dut.a, uint8_t(dut.fc), uint8_t(dut.siz),
                dut.rw != 0, cur_cyc_ocs, dut.rmc_n == 0,
                dut.cbreq_n == 0, dut.ciout_n == 0, dut.d_o
            });
            cur_cyc_ocs = false;
        } else if (!after_s0_s2_edge) {
            // Beginning of S3, S5, S7, S9...
            ++as_bclk_age;
        }

        SlaveMode eff_mode = mode;
        if (mode == SLAVE_RETRY_N) {
            if (retry_remaining <= 0) {
                eff_mode = post_retry_mode;
            }
        }
        if (berr_on_fill_2nd_cyc && bus_cycle_cnt >= 2) {
            eff_mode = SLAVE_BERR;
        }

        default_pins();
        if (drive_ciin) {
            dut.ciin_n = 0;
        }

        // Synchronous burst follow-on beats
        if (in_sync_burst) {
            if (!after_s0_s2_edge) {
                // Just passed S3/S5/S7 falling edge: present next beat for upcoming even edge
                ++burst_beat_idx;
                uint32_t word_idx = ((burst_base_addr >> 2) + burst_beat_idx) & 3u;
                uint32_t baddr    = (burst_base_addr & ~0xFu) | (word_idx << 2);
                dut.d_i = rd32(baddr);
                if (eff_mode == SLAVE_STERM_BURST_BERR3 && burst_beat_idx == 2) {
                    // Drive STERM at S6, then assert late /BERR before S7 falling edge!
                    dut.sterm_n = 0;
                    dut.cback_n = 0;
                } else {
                    dut.sterm_n = 0;
                    if (eff_mode == SLAVE_STERM_BURST2) {
                        dut.cback_n = (burst_beat_idx >= 1) ? 1 : 0;
                    } else {
                        dut.cback_n = (burst_beat_idx >= 3) ? 1 : 0;
                    }
                }
            } else {
                // Just passed S4/S6/S8 rising edge (leading into S5/S7/S9 falling edge)
                uint32_t word_idx = ((burst_base_addr >> 2) + burst_beat_idx) & 3u;
                uint32_t baddr    = (burst_base_addr & ~0xFu) | (word_idx << 2);
                dut.d_i = rd32(baddr);
                if (eff_mode == SLAVE_STERM_BURST_BERR3 && burst_beat_idx == 2) {
                    dut.berr_n = 0;
                }
            }
            dut.eval();
            return;
        }

        switch (eff_mode) {
            case SLAVE_STERM_2CLK: {
                if (!after_s0_s2_edge && as_bclk_age == wait_bclks) {
                    // In S1 (or waited odd state): drive STERM_n=0 for upcoming S2/Sw_even edge
                    dut.sterm_n = 0;
                    if (dut.rw) dut.d_i = build_port_rdata(32, dut.a);
                } else if (after_s0_s2_edge && as_bclk_age == wait_bclks) {
                    // In S2 (leading into S3 latch/capture)
                    if (dut.rw) {
                        dut.d_i = build_port_rdata(32, dut.a);
                    } else {
                        capture_bus_write(32, dut.a, dut.siz, dut.d_o);
                    }
                }
                break;
            }

            case SLAVE_LATE_RETRY_STERM: {
                if (!after_s0_s2_edge && as_bclk_age == 0) {
                    dut.sterm_n = 0;
                    if (dut.rw) dut.d_i = 0xBAD0BAD0u;
                } else if (after_s0_s2_edge && as_bclk_age == 0) {
                    // Late /BERR + /HALT during S2 leading into S3 falling edge!
                    dut.berr_n   = 0;
                    dut.halt_n   = 0;
                    halt_stretch = halt_hold_bclks;
                    mode         = post_retry_mode;
                }
                break;
            }

            case SLAVE_STERM_BURST4:
            case SLAVE_STERM_BURST2:
            case SLAVE_STERM_BURST_BERR3: {
                if (!after_s0_s2_edge && as_bclk_age == wait_bclks) {
                    dut.sterm_n = 0;
                    dut.cback_n = (dut.cbreq_n == 0 && !drive_ciin) ? 0 : 1;
                    dut.d_i     = build_port_rdata(32, dut.a);
                } else if (after_s0_s2_edge && as_bclk_age == wait_bclks) {
                    dut.d_i = build_port_rdata(32, dut.a);
                    if (dut.rw && dut.cbreq_n == 0 && !drive_ciin) {
                        dut.cback_n     = 0;
                        in_sync_burst   = true;
                        burst_base_addr = dut.a;
                        burst_beat_idx  = 0;
                    }
                }
                break;
            }

            case SLAVE_STERM_BERR_BEAT0: {
                if (after_s0_s2_edge && as_bclk_age == 0) {
                    dut.berr_n = 0;
                }
                break;
            }

            case SLAVE_DSACK_32:
            case SLAVE_DSACK_16:
            case SLAVE_DSACK_8: {
                int pbits = (eff_mode == SLAVE_DSACK_32) ? 32 :
                            (eff_mode == SLAVE_DSACK_16) ? 16 : 8;
                // Async DSACK sampled at S3 falling edge (when after_s0_s2_edge==true and as_bclk_age==wait_bclks)
                // and held through S4->S5 falling edge (as_bclk_age == wait_bclks + 1).
                if ((after_s0_s2_edge && as_bclk_age == wait_bclks) ||
                    (!after_s0_s2_edge && as_bclk_age == wait_bclks + 1)) {
                    dut.dsack1_n = (pbits == 32 || pbits == 16) ? 0 : 1;
                    dut.dsack0_n = (pbits == 32 || pbits == 8)  ? 0 : 1;
                    if (dut.rw) dut.d_i = build_port_rdata(pbits, dut.a);
                } else if (after_s0_s2_edge && as_bclk_age == wait_bclks + 1) {
                    // In S4 leading into S5 falling edge: keep read data / capture write data
                    dut.dsack1_n = (pbits == 32 || pbits == 16) ? 0 : 1;
                    dut.dsack0_n = (pbits == 32 || pbits == 8)  ? 0 : 1;
                    if (dut.rw) {
                        dut.d_i = build_port_rdata(pbits, dut.a);
                    } else {
                        capture_bus_write(pbits, dut.a, dut.siz, dut.d_o);
                    }
                }
                break;
            }

            case SLAVE_BERR: {
                if ((after_s0_s2_edge && as_bclk_age == wait_bclks) ||
                    (!after_s0_s2_edge && as_bclk_age == wait_bclks + 1) ||
                    (after_s0_s2_edge && as_bclk_age == wait_bclks + 1)) {
                    dut.berr_n = 0;
                }
                break;
            }

            case SLAVE_RETRY_N: {
                if (after_s0_s2_edge && as_bclk_age == wait_bclks) {
                    dut.berr_n   = 0;
                    dut.halt_n   = 0;
                    halt_stretch = halt_hold_bclks;
                    --retry_remaining;
                    if (relinquish_br_on_retry) {
                        dut.br_n = 0;
                    }
                } else if (!after_s0_s2_edge && as_bclk_age == wait_bclks + 1) {
                    dut.berr_n = 0;
                    dut.halt_n = 0;
                }
                break;
            }

            case SLAVE_IACK_VEC_8:
            case SLAVE_IACK_VEC_16:
            case SLAVE_IACK_VEC_32: {
                int pbits = (eff_mode == SLAVE_IACK_VEC_32) ? 32 :
                            (eff_mode == SLAVE_IACK_VEC_16) ? 16 : 8;
                uint32_t vword = (pbits == 32) ? uint32_t(iack_vector) :
                                 (pbits == 16) ? (uint32_t(iack_vector) << 16) :
                                                 (uint32_t(iack_vector) << 24);
                if ((after_s0_s2_edge && as_bclk_age == 0) ||
                    (!after_s0_s2_edge && as_bclk_age == 1) ||
                    (after_s0_s2_edge && as_bclk_age == 1)) {
                    dut.dsack1_n = (pbits == 32 || pbits == 16) ? 0 : 1;
                    dut.dsack0_n = (pbits == 32 || pbits == 8)  ? 0 : 1;
                    dut.d_i      = vword;
                }
                break;
            }

            case SLAVE_IACK_AVEC: {
                if ((after_s0_s2_edge && as_bclk_age == 0) ||
                    (!after_s0_s2_edge && as_bclk_age == 1) ||
                    (after_s0_s2_edge && as_bclk_age == 1)) {
                    dut.avec_n = 0;
                }
                break;
            }

            case SLAVE_IACK_SPURIOUS: {
                if ((after_s0_s2_edge && as_bclk_age == 0) ||
                    (!after_s0_s2_edge && as_bclk_age == 1) ||
                    (after_s0_s2_edge && as_bclk_age == 1)) {
                    dut.berr_n = 0;
                }
                break;
            }

            default:
                break;
        }
        dut.eval();
    }

    // Even half-clock: posedge clk_80 coinciding with posedge clk_40 (S0, S2, S4)
    void half_s0_s2() {
        dut.clk_80 = 1;
        dut.clk_40 = 1;
        dut.eval();
        dut.clk_80 = 0;
        dut.eval();
        ++half_ticks;
        eval_slave(true);
    }

    // Odd half-clock: posedge clk_80 coinciding with negedge clk_40 (S1, S3, S5)
    void half_s1_s3() {
        dut.clk_80 = 1;
        dut.clk_40 = 0;
        dut.eval();
        dut.clk_80 = 0;
        dut.eval();
        ++half_ticks;
        eval_slave(false);
    }

    void tick_40() {
        half_s0_s2();
        half_s1_s3();
    }

    void reset() {
        dut.clk_80           = 0;
        dut.clk_40           = 0;
        dut.ce               = 1;
        dut.reset            = 1;
        dut.cacr             = 0;
        dut.caar             = 0;
        dut.cacr_clear_apply = 0;
        dut.cdis_n           = 1;
        dut.snoop_we         = 0;
        dut.snoop_addr       = 0;
        dut.ifetch_req       = 0;
        dut.ifetch_la        = 0;
        dut.ifetch_pa        = 0;
        dut.ifetch_fc        = 6;
        dut.ifetch_ci        = 0;
        dut.ifetch_mmu_ok    = 1;
        dut.dmem_req         = 0;
        dut.dmem_op          = MEM_NOP;
        dut.dmem_la          = 0;
        dut.dmem_pa          = 0;
        dut.dmem_fc          = 5;
        dut.dmem_size        = SZ_LONG;
        dut.dmem_ci          = 0;
        dut.dmem_mmu_ok      = 1;
        dut.dmem_wdata       = 0;
        dut.rmc_hold         = 0;
        dut.cpu_halted       = 0;
        dut.reset_pin_drive  = 0;
        dut.ipend_assert     = 0;
        dut.late_fault_ack   = 0;
        dut.wpb_restore_en   = 0;
        dut.wpb_restore_state[0] = 0;
        dut.wpb_restore_state[1] = 0;
        dut.wpb_restore_state[2] = 0;
        dut.nmi_ack          = 0;
        dut.br_n             = 1;
        dut.bgack_n          = 1;
        dut.ipl_n            = 7;

        mode                     = SLAVE_STERM_2CLK;
        post_retry_mode          = SLAVE_STERM_2CLK;
        wait_bclks               = 0;
        retry_remaining          = 0;
        halt_hold_bclks          = 0;
        drive_ciin               = false;
        berr_on_fill_2nd_cyc     = false;
        relinquish_br_on_retry   = false;
        prev_as_n                = true;
        as_bclk_age              = 0;
        in_sync_burst            = false;
        halt_stretch             = 0;
        bus_cycle_cnt            = 0;
        logs.clear();
        default_pins();

        for (int i = 0; i < 6; ++i) tick_40();
        dut.reset = 0;
        tick_40();
        bus_cycle_cnt = 0;
        logs.clear();
    }

    void apply_cacr_clear(uint32_t clear_bits, uint32_t caar_val = 0) {
        uint32_t saved_cacr = dut.cacr;
        dut.cacr             = saved_cacr | clear_bits;
        dut.caar             = caar_val;
        dut.cacr_clear_apply = 1;
        tick_40();
        dut.cacr             = saved_cacr;
        dut.cacr_clear_apply = 0;
    }

    int do_ifetch(uint32_t la, uint32_t pa, uint8_t fc, bool ci, uint32_t &rdata, bool &berr, int max_clks = 64) {
        dut.ifetch_req    = 1;
        dut.ifetch_la     = la;
        dut.ifetch_pa     = pa;
        dut.ifetch_fc     = fc;
        dut.ifetch_ci     = ci ? 1 : 0;
        dut.ifetch_mmu_ok = 1;

        int clks = 0;
        while (clks < max_clks) {
            tick_40();
            ++clks;
            if (dut.ifetch_ready) {
                rdata          = dut.ifetch_rdata;
                berr           = dut.ifetch_berr != 0;
                dut.ifetch_req = 0;
                return clks;
            }
        }
        dut.ifetch_req = 0;
        return -1;
    }

    int do_dmem(MemOp op, uint32_t la, uint32_t pa, uint8_t fc, OpSize sz, bool ci,
                uint32_t wdata, uint32_t &rdata, bool &berr, bool &avec, int max_clks = 64) {
        dut.dmem_req    = 1;
        dut.dmem_op     = op;
        dut.dmem_la     = la;
        dut.dmem_pa     = pa;
        dut.dmem_fc     = fc;
        dut.dmem_size   = sz;
        dut.dmem_ci     = ci ? 1 : 0;
        dut.dmem_mmu_ok = 1;
        dut.dmem_wdata  = wdata;

        int clks = 0;
        while (clks < max_clks) {
            tick_40();
            ++clks;
            if (dut.dmem_ready) {
                rdata        = dut.dmem_rdata;
                berr         = dut.dmem_berr != 0;
                avec         = dut.dmem_avec != 0;
                dut.dmem_req = 0;
                dut.dmem_op  = MEM_NOP;
                return clks;
            }
        }
        dut.dmem_req = 0;
        dut.dmem_op  = MEM_NOP;
        return -1;
    }

    void wait_bus_quiet(int max_clks = 64) {
        for (int i = 0; i < max_clks; ++i) {
            if (dut.wpb_empty && dut.as_n && dut.ecs_n) {
                tick_40();
                if (dut.wpb_empty && dut.as_n && dut.ecs_n) return;
            }
            tick_40();
        }
    }
};

// ---------------------------------------------------------------------------
// Live RTL-to-RTL BIU + iifx_fmc Integration Harness
// ---------------------------------------------------------------------------
struct BiuFmcHarness {
    Vtb_cpu_biu_fmc_wrap dut;
    std::unordered_map<uint32_t, uint32_t> sdram;
    std::unordered_map<uint32_t, uint64_t> rom;
    bool     sdram_burst_active = false;
    uint32_t sdram_burst_base   = 0;
    int      sdram_burst_beat   = 0;
    bool     rom_burst_active   = false;
    uint32_t rom_burst_line     = 0;
    int      rom_burst_beat     = 0;
    int      sterm_2bclk_hits   = 0;
    int      as_cur_half_cnt    = 0;

    BiuFmcHarness() { reset(); }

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
        } else if (dut.sdram_wr_req) {
            dut.sdram_ack = 1;
            uint32_t cur  = sdram.count(dut.sdram_addr) ? sdram[dut.sdram_addr] : 0u;
            uint32_t mask = 0;
            if (dut.sdram_be & 0x8) mask |= 0xFF000000u;
            if (dut.sdram_be & 0x4) mask |= 0x00FF0000u;
            if (dut.sdram_be & 0x2) mask |= 0x0000FF00u;
            if (dut.sdram_be & 0x1) mask |= 0x000000FFu;
            sdram[dut.sdram_addr] = (cur & ~mask) | (dut.sdram_wdata & mask);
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
        }
    }

    void observe_as() {
        if (!dut.obs_as_n) {
            ++as_cur_half_cnt;
        } else if (as_cur_half_cnt > 0) {
            // In a 2-BCLK fast STERM cycle, AS_n is low during S1 and S2 (2 clk_80 half-cycles)!
            if (as_cur_half_cnt == 2) {
                ++sterm_2bclk_hits;
            }
            as_cur_half_cnt = 0;
        }
    }

    void half_s0_s2() {
        dut.clk_80 = 1;
        dut.clk_40 = 1;
        dut.eval();
        step_backends();
        dut.clk_80 = 0;
        dut.eval();
        observe_as();
    }

    void half_s1_s3() {
        dut.clk_80 = 1;
        dut.clk_40 = 0;
        dut.eval();
        step_backends();
        dut.clk_80 = 0;
        dut.eval();
        observe_as();
    }

    void tick_40() {
        half_s0_s2();
        half_s1_s3();
    }

    void reset() {
        dut.clk_80           = 0;
        dut.clk_40           = 0;
        dut.ce               = 1;
        dut.reset            = 1;
        dut.cacr             = 0;
        dut.caar             = 0;
        dut.cacr_clear_apply = 0;
        dut.cdis_n           = 1;
        dut.snoop_we         = 0;
        dut.snoop_addr       = 0;
        dut.ifetch_req       = 0;
        dut.ifetch_la        = 0;
        dut.ifetch_pa        = 0;
        dut.ifetch_fc        = 6;
        dut.ifetch_ci        = 0;
        dut.ifetch_mmu_ok    = 1;
        dut.dmem_req         = 0;
        dut.dmem_op_raw      = MEM_NOP;
        dut.dmem_la          = 0;
        dut.dmem_pa          = 0;
        dut.dmem_fc          = 5;
        dut.dmem_size_raw    = SZ_LONG;
        dut.dmem_ci          = 0;
        dut.dmem_mmu_ok      = 1;
        dut.dmem_wdata       = 0;
        dut.late_fault_ack   = 0;
        dut.cfg_ram_size_sel = 2; // 16 MB Bank A
        dut.rom_overlay_map0 = 0;
        dut.sdram_ack        = 0;
        dut.sdram_rvalid     = 0;
        dut.sdram_rword_idx  = 0;
        dut.sdram_rdata      = 0;
        dut.rom_rd_valid     = 0;
        dut.rom_rd_beat      = 0;
        dut.rom_rd_data      = 0;
        sterm_2bclk_hits     = 0;
        as_cur_half_cnt      = 0;

        for (int i = 0; i < 8; ++i) tick_40();
        dut.reset = 0;
        tick_40();
    }

    int dmem_rw(MemOp op, uint32_t addr, OpSize sz, uint32_t wdata, uint32_t &rdata, bool &berr) {
        dut.dmem_req      = 1;
        dut.dmem_op_raw   = op;
        dut.dmem_la       = addr;
        dut.dmem_pa       = addr;
        dut.dmem_fc       = 5;
        dut.dmem_size_raw = sz;
        dut.dmem_ci       = 0;
        dut.dmem_mmu_ok   = 1;
        dut.dmem_wdata    = wdata;
        int clks = 0;
        while (clks < 128) {
            tick_40();
            ++clks;
            if (dut.dmem_ready) {
                rdata           = dut.dmem_rdata;
                berr            = dut.dmem_berr != 0;
                dut.dmem_req    = 0;
                dut.dmem_op_raw = MEM_NOP;
                return clks;
            }
        }
        dut.dmem_req    = 0;
        dut.dmem_op_raw = MEM_NOP;
        return -1;
    }
};

// ---------------------------------------------------------------------------
// Suite 1: Exact 2-BCLK (4 clk_80) STERM Read & Write Waveform Verification
// ---------------------------------------------------------------------------
static void test_suite1_sterm_2bclk_waveforms() {
    BiuHarness h;
    h.mode = SLAVE_MANUAL;
    h.dut.cacr = 0; // Caches disabled: every access goes straight to pins

    // Step-by-step clk_80 half-cycle inspection of a 2-BCLK STERM read
    h.dut.dmem_req    = 1;
    h.dut.dmem_op     = MEM_RD_DATA;
    h.dut.dmem_la     = 0x00123450u;
    h.dut.dmem_pa     = 0x00123450u;
    h.dut.dmem_fc     = 5;
    h.dut.dmem_size   = SZ_LONG;
    h.dut.dmem_ci     = 0;
    h.dut.dmem_mmu_ok = 1;

    // Lookup clock: T0 (even) -> T1 (odd: D-cache miss latches DU_BUS_REQ)
    h.half_s0_s2();
    h.half_s1_s3();
    CHECK(h.dut.dmem_ready == 0, "miss must not assert ready during lookup");

    // S0 starts at T2 (even, ph_posedge40)
    h.half_s0_s2();
    CHECK(h.dut.ecs_n == 0 && h.dut.ocs_n == 0, "S0 must assert ECS_n=0 and OCS_n=0");
    CHECK(h.dut.as_n == 1 && h.dut.ds_n == 1, "S0 must hold AS_n=1 and DS_n=1");
    CHECK(h.dut.a == 0x00123450u && h.dut.fc == 5 && h.dut.siz == 0 && h.dut.rw == 1,
          "S0 must drive address/FC/SIZ/RW");

    // S1 starts at T3 (odd, ph_negedge40)
    h.half_s1_s3();
    CHECK(h.dut.ecs_n == 1 && h.dut.ocs_n == 1, "S1 must negate ECS_n and OCS_n");
    CHECK(h.dut.as_n == 0 && h.dut.ds_n == 0, "S1 read must assert AS_n=0 and DS_n=0");
    CHECK(h.dut.dben_n == 1, "S1 read holds DBEN_n=1 until S2");

    // Slave drives STERM_n=0 and data during S1 before S2 rising edge
    h.dut.sterm_n = 0;
    h.dut.d_i     = 0xCAFEBABEu;
    h.dut.eval();

    // S2 starts at T4 (even, ph_posedge40): samples STERM_n=0
    h.half_s0_s2();
    CHECK(h.dut.dben_n == 0, "S2 read must assert DBEN_n=0");
    CHECK(h.dut.as_n == 0 && h.dut.ds_n == 0, "S2 holds AS_n=0 and DS_n=0");
    h.dut.sterm_n = 1; // Slave negates STERM_n in S2 while holding data through S3

    // S3 starts at T5 (odd, ph_negedge40): latches d_i and negates AS_n/DS_n/DBEN_n!
    h.half_s1_s3();
    CHECK(h.dut.as_n == 1 && h.dut.ds_n == 1 && h.dut.dben_n == 1,
          "S3 end of 2-BCLK STERM read must negate AS_n, DS_n, DBEN_n");
    CHECK(h.dut.dmem_ready == 1 && h.dut.dmem_rdata == 0xCAFEBABEu && h.dut.dmem_berr == 0,
          "S3 must deliver latched 32-bit STERM read data (got 0x%08X)", h.dut.dmem_rdata);

    h.dut.dmem_req = 0;
    h.dut.dmem_op  = MEM_NOP;

    // Next even edge T6 clears ready and leaves bus ready for immediate back-to-back S0
    h.half_s0_s2();
    CHECK(h.dut.dmem_ready == 0, "T6 ph_posedge40 clears dmem_ready");
    h.half_s1_s3();

    // Now verify 2-BCLK STERM posted write waveform (0-wait CPU post + 4-clk_80 bus cycle)
    h.dut.dmem_req   = 1;
    h.dut.dmem_op    = MEM_WR_DATA;
    h.dut.dmem_la    = 0x00123454u;
    h.dut.dmem_pa    = 0x00123454u;
    h.dut.dmem_size  = SZ_WORD;
    h.dut.dmem_wdata = 0x0000A55Au;

    h.half_s0_s2();
    h.half_s1_s3(); // Posts into WPB in 0 wait clocks!
    CHECK(h.dut.dmem_ready == 1 && h.dut.wpb_empty == 0,
          "Posted write must assert dmem_ready in 1 clk_40 cycle with wpb_empty=0");
    h.dut.dmem_req = 0;
    h.dut.dmem_op  = MEM_NOP;

    // S0 of background WPB drain starts immediately on T_even!
    h.half_s0_s2();
    CHECK(h.dut.ecs_n == 0 && h.dut.ocs_n == 0 && h.dut.rw == 0 && h.dut.siz == 2,
          "WPB drain S0 must drive RW=0, SIZ=10 (word), ECS_n=0, OCS_n=0");

    // S1: AS_n=0, D_OE=1, DBEN_n=0, DS_n still 1 (fast STERM terminates before S3 DS_n!)
    h.half_s1_s3();
    CHECK(h.dut.as_n == 0 && h.dut.d_oe == 1 && h.dut.dben_n == 0 && h.dut.ds_n == 1,
          "S1 write must assert AS_n=0, D_OE=1, DBEN_n=0, DS_n=1");
    CHECK(h.dut.d_o == 0xA55AA55Au, "Table 7-5 word replication mismatch: 0x%08X", h.dut.d_o);

    h.dut.sterm_n = 0;
    h.dut.eval();

    // S2: samples STERM_n=0
    h.half_s0_s2();
    h.dut.sterm_n = 1;

    // S3: negates AS_n while holding D_OE=1 through S3 for FMC capture, wpb_empty becomes 1 after drain
    h.half_s1_s3();
    CHECK(h.dut.as_n == 1 && h.dut.d_o == 0xA55AA55Au, "S3 write negates AS_n");
    h.half_s0_s2();
    CHECK(h.dut.d_oe == 0 && h.dut.dben_n == 1 && h.dut.wpb_empty == 1,
          "Post-S3 write releases D_OE=0, DBEN_n=1, wpb_empty=1");
    h.half_s1_s3();
}

// ---------------------------------------------------------------------------
// Suite 2: Live RTL-to-RTL Integration with iifx_fmc.sv
// ---------------------------------------------------------------------------
static void test_suite2_fmc_rtl_integration() {
    BiuFmcHarness f;

    // Populate SDRAM line at physical 0x0000_2000..0x0000_200F (word addr 0x800..0x803)
    f.sdram[0x800] = 0x10203040u;
    f.sdram[0x801] = 0x50607080u;
    f.sdram[0x802] = 0x90A0B0C0u;
    f.sdram[0x803] = 0xD0E0F001u;

    // Populate ROM line at 0x4000_0100..0x4000_010F (line 0x10 -> keys 0x20, 0x21)
    f.rom[0x20] = 0xCAFE0000CAFE0001ULL;
    f.rom[0x21] = 0xCAFE0002CAFE0003ULL;

    // Enable I-cache + D-cache + bursts (IBE + DBE + EI + ED)
    f.dut.cacr = CACR_EI | CACR_IBE | CACR_ED | CACR_DBE;

    // 1. Cold read at 0x2008 (critical word index 2): triggers FMC MISS_RETRY (/BERR+/HALT)
    //    followed by 4-word wrap-around burst fill (2 -> 3 -> 0 -> 1) into both L2 and L1 D$!
    uint32_t rdata = 0;
    bool berr = false;
    int clks = f.dmem_rw(MEM_RD_DATA, 0x00002008u, SZ_LONG, 0, rdata, berr);
    CHECK(clks > 0 && !berr && rdata == 0x90A0B0C0u,
          "FMC cold burst read at 0x2008 failed: clks=%d berr=%d rdata=0x%08X", clks, berr, rdata);
    for (int i = 0; i < 6; ++i) f.tick_40(); // allow trailing burst beats to settle

    // Verify all 4 wrapped entries hit in L1 D-cache in 1 clk_40 cycle!
    for (int w = 0; w < 4; ++w) {
        uint32_t exp = f.sdram[0x800 + w];
        clks = f.dmem_rw(MEM_RD_DATA, 0x00002000u + w * 4, SZ_LONG, 0, rdata, berr);
        CHECK(clks == 1 && !berr && rdata == exp,
              "L1 D$ burst-filled word %d expected 1-clk hit 0x%08X, got clks=%d 0x%08X",
              w, exp, clks, rdata);
    }

    // 2. Clear L1 D-cache (CD) while keeping FMC 32KB L2 warm: verify 2-BCLK fast_rd_hit STERM!
    f.dut.cacr = CACR_ED | CACR_CD; // DBE=0 so single 2-BCLK fast_rd_hit
    f.dut.cacr_clear_apply = 1;
    f.tick_40();
    f.dut.cacr = 0; // Disable L1 D-cache to measure raw FMC 2-BCLK STERM cycles directly
    f.dut.cacr_clear_apply = 0;

    int prev_fast = f.sterm_2bclk_hits;
    clks = f.dmem_rw(MEM_RD_DATA, 0x00002004u, SZ_LONG, 0, rdata, berr);
    CHECK(clks > 0 && !berr && rdata == 0x50607080u, "FMC L2 warm read mismatch: 0x%08X", rdata);
    CHECK(f.sterm_2bclk_hits == prev_fast + 1,
          "FMC L2 warm read must complete in exact 2-BCLK STERM (fast_hits=%d->%d)",
          prev_fast, f.sterm_2bclk_hits);

    // 3. Verify FMC 2-BCLK fast_wr_ok posted write + unaligned cross-longword readback!
    prev_fast = f.sterm_2bclk_hits;
    clks = f.dmem_rw(MEM_WR_DATA, 0x00002002u, SZ_LONG, 0xAABBCCDDu, rdata, berr);
    CHECK(clks == 2 && !berr, "Unaligned 2-part posted write expected 2 clks, got %d", clks);
    for (int i = 0; i < 12; ++i) f.tick_40();
    CHECK(f.sterm_2bclk_hits == prev_fast + 2,
          "Both portions of unaligned write must hit FMC fast_wr_ok 2-BCLK STERM");
    CHECK(f.sdram[0x800] == 0x1020AABBu && f.sdram[0x801] == 0xCCDD7080u,
          "SDRAM after unaligned write mismatch: 0x%08X 0x%08X", f.sdram[0x800], f.sdram[0x801]);

    clks = f.dmem_rw(MEM_RD_DATA, 0x00002001u, SZ_LONG, 0, rdata, berr);
    CHECK(clks > 0 && !berr && rdata == 0x20AABBCCu,
          "FMC unaligned cross-longword read mismatch: 0x%08X", rdata);

    // 4. Verify ROM I-fetch burst via iifx_fmc
    f.dut.cacr = CACR_EI | CACR_IBE;
    f.dut.ifetch_req    = 1;
    f.dut.ifetch_la     = 0x4000010Cu;
    f.dut.ifetch_pa     = 0x4000010Cu;
    f.dut.ifetch_fc     = 6;
    f.dut.ifetch_ci     = 0;
    f.dut.ifetch_mmu_ok = 1;
    int iclks = 0;
    while (iclks < 64 && !f.dut.ifetch_ready) {
        f.tick_40();
        ++iclks;
    }
    CHECK(f.dut.ifetch_ready && !f.dut.ifetch_berr && f.dut.ifetch_rdata == 0xCAFE0003u,
          "ROM critical-word-3 I-fetch failed: 0x%08X", f.dut.ifetch_rdata);
    f.dut.ifetch_req = 0;
    for (int i = 0; i < 6; ++i) f.tick_40();

    // Wrapped entry 0 (0x4000_0100) must now be a 1-clk I-cache hit!
    f.dut.ifetch_req = 1;
    f.dut.ifetch_la  = 0x40000100u;
    f.dut.ifetch_pa  = 0x40000100u;
    f.tick_40();
    CHECK(f.dut.ifetch_ready && f.dut.ifetch_rdata == 0xCAFE0000u,
          "ROM burst wrap entry 0 I-cache hit failed: ready=%d data=0x%08X",
          f.dut.ifetch_ready, f.dut.ifetch_rdata);
    f.dut.ifetch_req = 0;
    f.tick_40();

    // 5. Invalid FMC aperture ($8000_0000 when selected) -> FMC /BERR without /HALT
    clks = f.dmem_rw(MEM_RD_DATA, 0x80000000u, SZ_LONG, 0, rdata, berr);
    CHECK(clks > 0 && berr, "Invalid FMC aperture read must return synchronous dmem_berr=1");
}

// ---------------------------------------------------------------------------
// Suite 3: 5-BCLK Wrap-Around Burst Fills, Early CBACK & Beat-3 Silent /BERR
// ---------------------------------------------------------------------------
static void test_suite3_burst_wrap_and_aborts() {
    BiuHarness h;

    // Test all 4 starting offsets addr[3:2] = 0, 1, 2, 3 on I-cache and D-cache
    for (int start_w = 0; start_w < 4; ++start_w) {
        h.reset();
        h.mode = SLAVE_STERM_BURST4;
        h.dut.cacr = CACR_EI | CACR_IBE | CACR_ED | CACR_DBE;

        uint32_t base = 0x00010000u + start_w * 0x40u;
        for (int w = 0; w < 4; ++w) {
            h.wr32(base + w * 4, 0xA0000000u | (start_w << 8) | w);
            h.wr32(base + 0x100u + w * 4, 0xB0000000u | (start_w << 8) | w);
        }

        // I-cache burst starting at start_w
        uint32_t rdata = 0;
        bool berr = false, avec = false;
        uint64_t t0 = h.half_ticks;
        int clks = h.do_ifetch(base + start_w * 4, base + start_w * 4, 6, false, rdata, berr);
        CHECK(clks > 0 && !berr && rdata == (0xA0000000u | (start_w << 8) | start_w),
              "I$ burst start_w=%d critical word mismatch: 0x%08X", start_w, rdata);
        while (!h.dut.as_n || !h.dut.ecs_n) h.tick_40();
        uint64_t elapsed_halves = h.half_ticks - t0;
        // 2 half-ticks lookup + 10 half-ticks (5 BCLK) burst = 12 half-ticks!
        CHECK(elapsed_halves == 12 && h.bus_cycle_cnt == 1,
              "I$ 5-BCLK burst start_w=%d expected 12 half-ticks & 1 AS cycle, got %llu & %d",
              start_w, (unsigned long long)elapsed_halves, h.bus_cycle_cnt);

        // Verify all 4 wrapped entries hit I-cache in 1 clk_40 with 0 extra bus cycles!
        for (int w = 0; w < 4; ++w) {
            clks = h.do_ifetch(base + w * 4, base + w * 4, 6, false, rdata, berr);
            CHECK(clks == 1 && !berr && h.bus_cycle_cnt == 1 &&
                  rdata == (0xA0000000u | (start_w << 8) | w),
                  "I$ wrapped hit start_w=%d w=%d failed", start_w, w);
        }

        // D-cache burst starting at start_w
        h.bus_cycle_cnt = 0;
        clks = h.do_dmem(MEM_RD_DATA, base + 0x100u + start_w * 4, base + 0x100u + start_w * 4,
                         5, SZ_LONG, false, 0, rdata, berr, avec);
        CHECK(clks > 0 && !berr && rdata == (0xB0000000u | (start_w << 8) | start_w),
              "D$ burst start_w=%d critical word mismatch", start_w);
        h.wait_bus_quiet();
        CHECK(h.bus_cycle_cnt == 1, "D$ burst must run in 1 AS cycle");

        for (int w = 0; w < 4; ++w) {
            clks = h.do_dmem(MEM_RD_DATA, base + 0x100u + w * 4, base + 0x100u + w * 4,
                             5, SZ_LONG, false, 0, rdata, berr, avec);
            CHECK(clks == 1 && !berr && h.bus_cycle_cnt == 1 &&
                  rdata == (0xB0000000u | (start_w << 8) | w),
                  "D$ wrapped hit start_w=%d w=%d failed", start_w, w);
        }
    }

    // Early CBACK termination after 2 words (start at word 1 -> fills words 1 and 2 only)
    h.reset();
    h.mode = SLAVE_STERM_BURST2;
    h.dut.cacr = CACR_ED | CACR_DBE;
    for (int w = 0; w < 4; ++w) h.wr32(0x3000u + w * 4, 0x33000000u + w);

    uint32_t rdata = 0;
    bool berr = false, avec = false;
    h.do_dmem(MEM_RD_DATA, 0x3004u, 0x3004u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    h.wait_bus_quiet();
    CHECK(!berr && rdata == 0x33000001u && h.bus_cycle_cnt == 1, "Early CBACK critical word failed");

    // Word 1 & Word 2 must hit (1 clk); Word 3 & Word 0 must miss (>1 clk)!
    int c1 = h.do_dmem(MEM_RD_DATA, 0x3004u, 0x3004u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    int c2 = h.do_dmem(MEM_RD_DATA, 0x3008u, 0x3008u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(c1 == 1 && c2 == 1, "Early CBACK filled words 1 & 2 must hit (c1=%d c2=%d)", c1, c2);
    h.mode = SLAVE_STERM_2CLK;
    int c3 = h.do_dmem(MEM_RD_DATA, 0x300Cu, 0x300Cu, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(c3 > 1 && h.bus_cycle_cnt == 2, "Early CBACK word 3 must miss and fetch on bus");

    // Beat-3 (index 2) /BERR silent burst abort (MC68030UM 7.5.1): no exception, words 0 & 1 cached, 2 & 3 invalid!
    h.reset();
    h.mode = SLAVE_STERM_BURST_BERR3;
    h.dut.cacr = CACR_EI | CACR_IBE;
    for (int w = 0; w < 4; ++w) h.wr32(0x4000u + w * 4, 0x44000000u + w);

    int ic0 = h.do_ifetch(0x4000u, 0x4000u, 6, false, rdata, berr);
    h.wait_bus_quiet();
    CHECK(ic0 > 0 && !berr && rdata == 0x44000000u, "Beat-3 BERR must NOT raise ifetch_berr");

    h.mode = SLAVE_STERM_2CLK;
    int hit0 = h.do_ifetch(0x4000u, 0x4000u, 6, false, rdata, berr);
    int hit1 = h.do_ifetch(0x4004u, 0x4004u, 6, false, rdata, berr);
    CHECK(hit0 == 1 && hit1 == 1 && h.bus_cycle_cnt == 1, "Beats 0 & 1 before beat-3 BERR must be cached");
    int miss2 = h.do_ifetch(0x4008u, 0x4008u, 6, false, rdata, berr);
    CHECK(miss2 > 1 && !berr && rdata == 0x44000002u && h.bus_cycle_cnt == 2,
          "Errored beat 2 must NOT be cached");

    // Beat-0 /BERR on burst request must invalidate entire line (MC68030UM 6.1.3.2)!
    // First populate word 0 via single fill, clear word 1, then request burst on word 1 with Beat-0 BERR:
    h.reset();
    h.mode = SLAVE_STERM_2CLK;
    h.dut.cacr = CACR_ED;
    h.wr32(0x5000u, 0x55000000u);
    h.wr32(0x5004u, 0x55000001u);
    h.do_dmem(MEM_RD_DATA, 0x5000u, 0x5000u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(h.do_dmem(MEM_RD_DATA, 0x5000u, 0x5000u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1,
          "Word 0 initially cached");

    h.dut.cacr = CACR_ED | CACR_DBE;
    h.mode = SLAVE_STERM_BERR_BEAT0;
    h.do_dmem(MEM_RD_DATA, 0x5004u, 0x5004u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(berr, "Beat-0 BERR must report dmem_berr=1");

    h.mode = SLAVE_STERM_2CLK;
    int prev_cyc = h.bus_cycle_cnt;
    int after_berr = h.do_dmem(MEM_RD_DATA, 0x5000u, 0x5000u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(after_berr > 1 && h.bus_cycle_cnt == prev_cyc + 1,
          "Beat-0 burst BERR must invalidate previously valid sibling entries in that line");
}

// ---------------------------------------------------------------------------
// Suite 4: Dynamic Bus Sizing (8/16/32-bit DSACK x .B/.W/.L x Offsets 0..3)
//          + Unaligned Splits + Narrow-Port Cache Entry Completion
// ---------------------------------------------------------------------------
static void test_suite4_dynamic_sizing_and_narrow_cache_fill() {
    const SlaveMode port_modes[3] = { SLAVE_DSACK_8, SLAVE_DSACK_16, SLAVE_DSACK_32 };
    const OpSize    sizes[3]      = { SZ_BYTE, SZ_WORD, SZ_LONG };
    const int       sz_nbytes[3]  = { 1, 2, 4 };

    for (int pi = 0; pi < 3; ++pi) {
        for (int wait_ws = 0; wait_ws <= 1; ++wait_ws) {
            BiuHarness h;
            h.mode       = port_modes[pi];
            h.wait_bclks = wait_ws;
            h.dut.cacr   = 0; // Uncached raw dynamic bus sizing sweep first

            // Seed 64 bytes of deterministic big-endian test pattern
            for (uint32_t i = 0; i < 64; ++i) {
                h.wr8(0x8000u + i, uint8_t(0x11u + (i * 7u)));
            }

            // 1. All 12 (size x offset) READ combinations per port width
            for (int si = 0; si < 3; ++si) {
                for (uint32_t off = 0; off < 4; ++off) {
                    uint32_t addr = 0x8010u + off;
                    uint32_t exp  = 0;
                    for (int b = 0; b < sz_nbytes[si]; ++b) {
                        exp = (exp << 8) | h.rd8(addr + b);
                    }
                    uint32_t got = 0;
                    bool berr = false, avec = false;
                    int clks = h.do_dmem(MEM_RD_DATA, addr, addr, 5, sizes[si], false, 0, got, berr, avec, 128);
                    CHECK(clks > 0 && !berr && got == exp,
                          "Sized READ port=%d ws=%d sz=%d off=%u: exp=0x%08X got=0x%08X",
                          pi, wait_ws, sz_nbytes[si], off, exp, got);
                }
            }

            // 2. All 12 (size x offset) WRITE combinations per port width + golden byte check
            for (int si = 0; si < 3; ++si) {
                for (uint32_t off = 0; off < 4; ++off) {
                    uint32_t base = 0x9000u + (si * 0x40u) + (off * 0x10u);
                    for (uint32_t k = 0; k < 12; ++k) h.wr8(base + k, uint8_t(0xE0u + k));

                    uint32_t addr  = base + 4u + off;
                    uint32_t wval  = (si == 0) ? 0x0000007Au :
                                     (si == 1) ? 0x0000BEEFu : 0x13579BDFu;
                    uint32_t dummy = 0;
                    bool berr = false, avec = false;
                    int clks = h.do_dmem(MEM_WR_DATA, addr, addr, 5, sizes[si], false, wval, dummy, berr, avec, 128);
                    h.wait_bus_quiet();
                    CHECK(clks > 0 && !berr, "Sized WRITE port=%d sz=%d off=%u failed", pi, sz_nbytes[si], off);

                    for (uint32_t k = 0; k < 12; ++k) {
                        uint32_t cur_a = base + k;
                        uint8_t exp_b  = uint8_t(0xE0u + k);
                        if (cur_a >= addr && cur_a < addr + uint32_t(sz_nbytes[si])) {
                            int shift = 8 * (sz_nbytes[si] - 1 - int(cur_a - addr));
                            exp_b = uint8_t((wval >> shift) & 0xFFu);
                        }
                        CHECK(h.rd8(cur_a) == exp_b,
                              "Sized WRITE byte mismatch port=%d sz=%d off=%u @+%u: exp=0x%02X got=0x%02X",
                              pi, sz_nbytes[si], off, k, exp_b, h.rd8(cur_a));
                    }
                }
            }
        }
    }

    // 3. Narrow-Port Cache Entry Completion (MC68030UM Section 6.1.3.1):
    //    Read a single .B at offset +2 from an 8-bit port with D$ enabled:
    //    BIU must run 4 8-bit reads to complete the 32-bit cache entry, so a subsequent .L read hits D$!
    {
        BiuHarness h;
        h.mode     = SLAVE_DSACK_8;
        h.dut.cacr = CACR_ED;
        h.wr32(0xA000u, 0x12345678u);

        uint32_t rdata = 0;
        bool berr = false, avec = false;
        int clks = h.do_dmem(MEM_RD_DATA, 0xA002u, 0xA002u, 5, SZ_BYTE, false, 0, rdata, berr, avec, 128);
        h.wait_bus_quiet();
        CHECK(clks > 0 && !berr && rdata == 0x56u && h.bus_cycle_cnt == 4,
              "8-bit narrow-port .B cachable read must complete all 4 bytes (cycs=%d rdata=0x%02X)",
              h.bus_cycle_cnt, rdata);

        // Full .L read at 0xA000 must now HIT in D-cache in 1 clk_40 with 0 bus cycles!
        clks = h.do_dmem(MEM_RD_DATA, 0xA000u, 0xA000u, 5, SZ_LONG, false, 0, rdata, berr, avec);
        CHECK(clks == 1 && !berr && rdata == 0x12345678u && h.bus_cycle_cnt == 4,
              "Narrow-port completed entry must hit D$ as full longword (clks=%d data=0x%08X)", clks, rdata);
    }

    // 4. Narrow-Port Fill-Only Cycle /BERR (MC68030UM 6.1.3.1):
    //    16-bit port .B read at +3 succeeds on cycle 1 (+2,+3), then /BERR on fill-only cycle 2 (+0,+1):
    //    Operand 0x78 is returned WITHOUT bus error, and partial entry is NOT cached!
    {
        BiuHarness h;
        h.mode                 = SLAVE_DSACK_16;
        h.berr_on_fill_2nd_cyc = true;
        h.dut.cacr             = CACR_ED;
        h.wr32(0xA100u, 0x9ABCDEF0u);

        uint32_t rdata = 0;
        bool berr = false, avec = false;
        int clks = h.do_dmem(MEM_RD_DATA, 0xA103u, 0xA103u, 5, SZ_BYTE, false, 0, rdata, berr, avec, 128);
        h.wait_bus_quiet();
        CHECK(clks > 0 && !berr && rdata == 0xF0u && h.bus_cycle_cnt == 2,
              "Fill-only cycle /BERR must NOT fault completed operand (berr=%d rdata=0x%02X)", berr, rdata);

        h.berr_on_fill_2nd_cyc = false;
        int prev_cyc = h.bus_cycle_cnt;
        clks = h.do_dmem(MEM_RD_DATA, 0xA103u, 0xA103u, 5, SZ_BYTE, false, 0, rdata, berr, avec, 128);
        h.wait_bus_quiet();
        CHECK(clks > 1 && h.bus_cycle_cnt == prev_cyc + 2,
              "Aborted narrow-port fill must leave cache entry invalid");
    }

    // 5. Split-Longword Hit+Hit, Hit+Miss (OCS=1 on Part 2!), Miss+Hit, and Miss+Miss (OCS=0 on Part 2!)
    {
        BiuHarness h;
        h.mode     = SLAVE_STERM_2CLK;
        h.dut.cacr = CACR_ED;
        h.wr32(0xB000u, 0x11223344u);
        h.wr32(0xB004u, 0x55667788u);

        uint32_t rdata = 0;
        bool berr = false, avec = false;

        // Miss + Miss at 0xB001 (.L = 0x22334455): 2 bus cycles, OCS=1 on cycle 0, OCS=0 on cycle 1
        h.logs.clear();
        int clks = h.do_dmem(MEM_RD_DATA, 0xB001u, 0xB001u, 5, SZ_LONG, false, 0, rdata, berr, avec);
        CHECK(clks > 0 && !berr && rdata == 0x22334455u && h.logs.size() == 2,
              "Split Miss+Miss failed: rdata=0x%08X logs=%zu", rdata, h.logs.size());
        CHECK(h.logs[0].ocs && !h.logs[1].ocs, "Miss+Miss OCS must assert only on Part 1");

        // Hit + Hit at 0xB002 (.L = 0x33445566): 2 clk_40 cycles, 0 new bus cycles
        int prev_cyc = h.bus_cycle_cnt;
        clks = h.do_dmem(MEM_RD_DATA, 0xB002u, 0xB002u, 5, SZ_LONG, false, 0, rdata, berr, avec);
        CHECK(clks == 2 && !berr && rdata == 0x33445566u && h.bus_cycle_cnt == prev_cyc,
              "Split Hit+Hit expected 2 clks & 0 bus cycles, got clks=%d data=0x%08X", clks, rdata);

        // Clear only entry 0xB004 (CED), so 0xB003 (.W = 0x4455) is Hit on Part 1 + Miss on Part 2 (OCS=1!)
        h.apply_cacr_clear(CACR_CED, 0xB004u);
        h.logs.clear();
        clks = h.do_dmem(MEM_RD_DATA, 0xB003u, 0xB003u, 5, SZ_WORD, false, 0, rdata, berr, avec);
        CHECK(clks > 1 && !berr && rdata == 0x00004455u && h.logs.size() == 1 && h.logs[0].ocs,
              "Split Hit+Miss must run 1 bus cycle for Part 2 with OCS=1");
    }
}

// ---------------------------------------------------------------------------
// Suite 5: I$/D$ CACR Controls, Freeze, Write-Allocate Table 6-1, CDIS_n & Snoop
// ---------------------------------------------------------------------------
static void test_suite5_cache_controls_wa_and_snoop() {
    BiuHarness h;
    h.mode = SLAVE_STERM_2CLK;

    h.wr32(0xC000u, 0xAAAA1111u);
    h.wr32(0xC004u, 0xBBBB2222u);

    uint32_t rdata = 0;
    bool berr = false, avec = false;

    // 1. I-cache EI, FI, CEI, CI, FC2 isolation, CDIS_n
    h.dut.cacr = CACR_EI;
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 6, false, rdata, berr) > 1 && rdata == 0xAAAA1111u, "I$ fill 0xC000");
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 6, false, rdata, berr) == 1, "I$ hit FC=6");
    // FC=2 (User Prog) must MISS FC=6 (Supv Prog) tag!
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 2, false, rdata, berr) > 1, "I$ FC=2 must miss FC=6 tag");
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 2, false, rdata, berr) == 1, "I$ FC=2 now hits");

    // Freeze I-cache (FI=1): existing 0xC000 hits, new 0xC004 does NOT allocate
    h.dut.cacr = CACR_EI | CACR_FI;
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 2, false, rdata, berr) == 1, "Frozen I$ keeps existing hit");
    CHECK(h.do_ifetch(0xC004u, 0xC004u, 2, false, rdata, berr) > 1, "Frozen I$ miss 1");
    CHECK(h.do_ifetch(0xC004u, 0xC004u, 2, false, rdata, berr) > 1, "Frozen I$ must not allocate");

    // CDIS_n = 0 disables cache hits
    h.dut.cdis_n = 0;
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 2, false, rdata, berr) > 1, "CDIS_n=0 must bypass I$");
    h.dut.cdis_n = 1;
    h.dut.cacr   = CACR_EI;
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 2, false, rdata, berr) == 1, "CDIS_n=1 restores I$ hit");

    // CEI single-entry clear vs CI full clear
    h.do_ifetch(0xC004u, 0xC004u, 2, false, rdata, berr);
    h.apply_cacr_clear(CACR_CEI, 0xC000u);
    CHECK(h.do_ifetch(0xC004u, 0xC004u, 2, false, rdata, berr) == 1, "CEI on 0xC000 preserves 0xC004");
    CHECK(h.do_ifetch(0xC000u, 0xC000u, 2, false, rdata, berr) > 1, "CEI cleared 0xC000");
    h.apply_cacr_clear(CACR_CI);
    CHECK(h.do_ifetch(0xC004u, 0xC004u, 2, false, rdata, berr) > 1, "CI cleared entire I$");

    // 2. D-cache Write-Through, Freeze update-on-hit, and Write-Allocate (MC68030UM Table 6-1)
    h.dut.cacr = CACR_ED; // WA=0
    h.wr32(0xD000u, 0x11112222u);
    // Write miss with WA=0 must NOT allocate
    h.do_dmem(MEM_WR_DATA, 0xD000u, 0xD000u, 5, SZ_LONG, false, 0x33334444u, rdata, berr, avec);
    h.wait_bus_quiet();
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD000u, 0xD000u, 5, SZ_LONG, false, 0, rdata, berr, avec) > 1 &&
          rdata == 0x33334444u, "WA=0 write miss must not allocate in D$");

    // Freeze D$ (FD=1): write HIT must STILL update cached data (MC68030UM 6.1.2.1)!
    h.dut.cacr = CACR_ED | CACR_FD;
    h.do_dmem(MEM_WR_DATA, 0xD001u, 0xD001u, 5, SZ_WORD, false, 0x9988u, rdata, berr, avec);
    h.wait_bus_quiet();
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD000u, 0xD000u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1 &&
          rdata == 0x33998844u, "Frozen D$ write hit must update byte lanes: got 0x%08X", rdata);

    // WA=1, FD=0: aligned .L write miss allocates & replaces tag!
    h.dut.cacr = CACR_ED | CACR_WA;
    h.do_dmem(MEM_WR_DATA, 0xD100u, 0xD100u, 5, SZ_LONG, false, 0x55667788u, rdata, berr, avec);
    h.wait_bus_quiet();
    int prev_cyc = h.bus_cycle_cnt;
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD100u, 0xD100u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1 &&
          h.bus_cycle_cnt == prev_cyc && rdata == 0x55667788u,
          "WA=1 aligned .L write miss must allocate in D$");

    // WA=1, FD=0: sub-longword (.B/.W) write miss to an aliased address (0xE100 shares index [7:2] with 0xD100!)
    // MUST invalidate 0xD100's valid bit without replacing the line's 0xD1xx tag!
    h.do_dmem(MEM_WR_DATA, 0xD104u, 0xD104u, 5, SZ_LONG, false, 0xABCD0123u, rdata, berr, avec);
    h.wait_bus_quiet();
    // Both 0xD100 and 0xD104 are now valid under tag 0xD1. Write .B to 0xE100 (tag miss!):
    h.do_dmem(MEM_WR_DATA, 0xE100u, 0xE100u, 5, SZ_BYTE, false, 0xEEu, rdata, berr, avec);
    h.wait_bus_quiet();
    // 0xD104 must STILL hit (tag 0xD1 preserved!), while 0xD100 must now MISS (entry valid bit killed)!
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD104u, 0xD104u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1 &&
          rdata == 0xABCD0123u, "WA=1 sub-longword miss must preserve line tag & sibling entries");
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD100u, 0xD100u, 5, SZ_LONG, false, 0, rdata, berr, avec) > 1,
          "WA=1 sub-longword miss must invalidate indexed entry valid bit");

    // 3. External DMA snoop_we invalidation
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD100u, 0xD100u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1,
          "0xD100 cached before DMA snoop");
    h.wr32(0xD100u, 0xFEEDFACEu);
    h.dut.snoop_we   = 1;
    h.dut.snoop_addr = 0x0000D100u;
    h.half_s0_s2();
    h.dut.snoop_we   = 0;
    h.half_s1_s3();

    CHECK(h.do_dmem(MEM_RD_DATA, 0xD104u, 0xD104u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1,
          "DMA snoop on 0xD100 must not disturb 0xD104");
    CHECK(h.do_dmem(MEM_RD_DATA, 0xD100u, 0xD100u, 5, SZ_LONG, false, 0, rdata, berr, avec) > 1 &&
          rdata == 0xFEEDFACEu, "DMA snoop must invalidate 0xD100 so fresh RAM data is fetched");
}

// ---------------------------------------------------------------------------
// Suite 6: 1-Deep WPB Overlap, Late /BERR Fault, Trailing Suspension & Restore
// ---------------------------------------------------------------------------
static void test_suite6_wpb_late_fault_and_restore() {
    BiuHarness h;
    h.dut.cacr = CACR_EI | CACR_ED;

    // Seed I-cache and D-cache entries so hits can overlap a slow posted write!
    h.mode = SLAVE_STERM_2CLK;
    h.wr32(0x1000u, 0x60000010u);
    h.wr32(0x2000u, 0xDEADC0DEu);
    uint32_t rdata = 0;
    bool berr = false, avec = false;
    h.do_ifetch(0x1000u, 0x1000u, 6, false, rdata, berr);
    h.do_dmem(MEM_RD_DATA, 0x2000u, 0x2000u, 5, SZ_LONG, false, 0, rdata, berr, avec);

    // 1. Slow 4-wait-state DSACK write posts in 1 clk_40 and overlaps with 1-clk I$ & D$ hits!
    h.mode       = SLAVE_DSACK_32;
    h.wait_bclks = 4;
    int wr_clks = h.do_dmem(MEM_WR_DATA, 0x3000u, 0x3000u, 5, SZ_LONG, false, 0x12345678u, rdata, berr, avec);
    CHECK(wr_clks == 1 && !h.dut.wpb_empty, "WPB must accept write in 1 clk_40 while Pin BIU drains");

    // Run overlapped I-cache hit & D-cache hit while Pin BIU is in the middle of the slow write!
    int ic_clks = h.do_ifetch(0x1000u, 0x1000u, 6, false, rdata, berr);
    CHECK(ic_clks == 1 && rdata == 0x60000010u && !h.dut.wpb_empty,
          "I$ hit must complete in 1 clk_40 while WPB is draining");
    int dc_clks = h.do_dmem(MEM_RD_DATA, 0x2000u, 0x2000u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(dc_clks == 1 && rdata == 0xDEADC0DEu,
          "D$ hit to unrelated address must complete in 1 clk_40 while WPB is draining");

    h.wait_bus_quiet();
    CHECK(h.dut.wpb_empty && h.rd32(0x3000u) == 0x12345678u, "WPB background drain must commit to RAM");

    // 2. Late Posted-Write /BERR Fault + Trailing Read Suspension + Format $B Save/Restore!
    h.mode       = SLAVE_BERR;
    h.wait_bclks = 2;
    wr_clks = h.do_dmem(MEM_WR_SUPV_DATA, 0x7002u, 0x7002u, 5, SZ_WORD, true, 0xCAFEu, rdata, berr, avec);
    CHECK(wr_clks == 1 && !berr, "Faulting posted write returns 0-wait ready before bus fault occurs");

    // Immediately present a trailing read miss at 0x2010 while the posted write is running toward /BERR!
    h.wr32(0x2010u, 0x778899AAu);
    h.dut.dmem_req    = 1;
    h.dut.dmem_op     = MEM_RD_DATA;
    h.dut.dmem_la     = 0x2010u;
    h.dut.dmem_pa     = 0x2010u;
    h.dut.dmem_fc     = 5;
    h.dut.dmem_size   = SZ_LONG;
    h.dut.dmem_ci     = 0;
    h.dut.dmem_mmu_ok = 1;

    int waited = 0;
    while (waited < 16 && !h.dut.late_fault_valid) {
        h.tick_40();
        CHECK(h.dut.dmem_ready == 0, "Trailing read must NOT complete before WPB finishes");
        ++waited;
    }
    CHECK(h.dut.late_fault_valid == 1, "WPB /BERR must assert late_fault_valid");
    CHECK(h.dut.fault_addr_out == 0x00007002u && h.dut.fault_wdata_out == 0x0000CAFEu,
          "Late fault addr/wdata mismatch: addr=0x%08X wdata=0x%08X",
          h.dut.fault_addr_out, h.dut.fault_wdata_out);
    // SSW: DF=1 (bit 8), RM=0 (bit 7), RW=0 (bit 6), SIZE=10 word (bits 5:4), 0, FC=101 -> 0x0125
    CHECK(h.dut.fault_ssw_out == 0x0125u, "Late fault SSW expected 0x0125, got 0x%04X", h.dut.fault_ssw_out);

    // Save 72-bit Format $B WPB snapshot before acknowledging fault
    uint32_t saved_wpb[3] = {
        h.dut.wpb_save_state[0],
        h.dut.wpb_save_state[1],
        h.dut.wpb_save_state[2]
    };
    CHECK((saved_wpb[2] & 0x80u) != 0 && saved_wpb[1] == 0x00007002u && saved_wpb[0] == 0x0000CAFEu,
          "wpb_save_state snapshot mismatch: %02X_%08X_%08X", saved_wpb[2], saved_wpb[1], saved_wpb[0]);

    // Verify trailing read (and I-fetch) remain completely suspended for multiple clocks while late_fault_valid==1!
    h.mode       = SLAVE_STERM_2CLK;
    h.wait_bclks = 0;
    int cyc_at_fault = h.bus_cycle_cnt;
    for (int i = 0; i < 4; ++i) {
        h.tick_40();
        CHECK(h.dut.dmem_ready == 0 && h.bus_cycle_cnt == cyc_at_fault,
              "Trailing read must stay suspended until late_fault_ack");
    }

    // Drop suspended request (CPU enters Format $B exception handler) and pulse late_fault_ack
    h.dut.dmem_req       = 0;
    h.dut.dmem_op        = MEM_NOP;
    h.dut.late_fault_ack = 1;
    h.tick_40();
    h.dut.late_fault_ack = 0;
    CHECK(h.dut.late_fault_valid == 0, "late_fault_ack must clear late_fault_valid");

    // Now restore WPB via wpb_restore_en (simulating Format $B RTE) with working slave:
    // restored write must automatically drain to 0x7002!
    h.wr32(0x7000u, 0x00000000u);
    h.dut.wpb_restore_state[0] = saved_wpb[0];
    h.dut.wpb_restore_state[1] = saved_wpb[1];
    h.dut.wpb_restore_state[2] = saved_wpb[2];
    h.dut.wpb_restore_en       = 1;
    h.tick_40();
    h.dut.wpb_restore_en       = 0;
    h.wait_bus_quiet();
    CHECK(h.rd16(0x7002u) == 0xCAFEu,
          "Restored Format $B WPB state must re-run write to memory (got 0x%04X)", h.rd16(0x7002u));
}

// ---------------------------------------------------------------------------
// Suite 7: Retry, RMW + Relinquish-and-Retry, IACK, 3-Wire Arb, IPL/NMI & CE
// ---------------------------------------------------------------------------
static void test_suite7_retry_rmw_iack_arb_irq_ce() {
    BiuHarness h;

    // 1. Async /BERR+/HALT multi-attempt retry with stretched /HALT + late STERM retry
    h.wr32(0x5000u, 0x89ABCDEFu);
    h.mode            = SLAVE_RETRY_N;
    h.post_retry_mode = SLAVE_DSACK_32;
    h.retry_remaining = 2;
    h.halt_hold_bclks = 3;

    uint32_t rdata = 0;
    bool berr = false, avec = false;
    int clks = h.do_dmem(MEM_RD_DATA, 0x5000u, 0x5000u, 5, SZ_LONG, false, 0, rdata, berr, avec, 128);
    CHECK(clks > 0 && !berr && rdata == 0x89ABCDEFu && h.bus_cycle_cnt == 3,
          "2x /BERR+/HALT retry + 3rd success expected 3 bus cycles, got %d (rdata=0x%08X)",
          h.bus_cycle_cnt, rdata);

    // Late synchronous retry (/STERM at S2 + late /BERR+/HALT at S3)
    h.bus_cycle_cnt   = 0;
    h.mode            = SLAVE_LATE_RETRY_STERM;
    h.post_retry_mode = SLAVE_STERM_2CLK;
    h.halt_hold_bclks = 2;
    clks = h.do_dmem(MEM_RD_DATA, 0x5000u, 0x5000u, 5, SZ_LONG, false, 0, rdata, berr, avec, 128);
    CHECK(clks > 0 && !berr && rdata == 0x89ABCDEFu && h.bus_cycle_cnt == 2,
          "Late STERM retry must discard bad S3 data and re-run cleanly");

    // 2. Locked RMW (TAS/CAS), Relinquish-and-Retry (BR+BERR+HALT on first RMW read), and RMW_REL
    h.reset();
    h.wr32(0x6000u, 0x11111111u);
    h.mode                   = SLAVE_RETRY_N;
    h.post_retry_mode        = SLAVE_STERM_2CLK;
    h.retry_remaining        = 1;
    h.halt_hold_bclks        = 1;
    h.relinquish_br_on_retry = true;

    // Issue MEM_RMW_RD manually so we can observe BR+BERR+HALT relinquish-and-retry mid-flight!
    h.dut.dmem_req    = 1;
    h.dut.dmem_op     = MEM_RMW_RD;
    h.dut.dmem_la     = 0x6000u;
    h.dut.dmem_pa     = 0x6000u;
    h.dut.dmem_fc     = 5;
    h.dut.dmem_size   = SZ_LONG;
    h.dut.dmem_mmu_ok = 1;

    bool saw_bg_during_relinquish = false;
    for (int i = 0; i < 20 && !h.dut.dmem_ready; ++i) {
        h.tick_40();
        if (h.dut.bg_n == 0) {
            saw_bg_during_relinquish = true;
            CHECK(h.dut.rmc_n == 1 && h.dut.bus_oe == 0,
                  "Relinquish-and-retry must negate RMC_n and float bus_oe=0 when granting BG_n=0");
            // Alternate master takes BGACK_n=0 for 2 clocks, overwrites 0x6000, then releases bus!
            h.dut.bgack_n = 0;
            h.dut.br_n    = 1;
            h.relinquish_br_on_retry = false;
            h.tick_40();
            h.wr32(0x6000u, 0x22222222u);
            h.tick_40();
            h.dut.bgack_n = 1;
        }
    }
    CHECK(saw_bg_during_relinquish && h.dut.dmem_ready && h.dut.dmem_rdata == 0x22222222u,
          "Relinquish-and-retry must grant bus and re-read updated 0x22222222 (got 0x%08X)",
          h.dut.dmem_rdata);
    CHECK(h.dut.rmc_n == 0, "RMC_n must remain asserted low after RMW_RD completes");
    h.dut.dmem_req = 0;
    h.dut.dmem_op  = MEM_NOP;

    // Verify BR_n is NOT granted while RMW lock is open!
    h.dut.br_n = 0;
    for (int i = 0; i < 4; ++i) {
        h.tick_40();
        CHECK(h.dut.bg_n == 1 && h.dut.rmc_n == 0, "BG_n must stay negated during locked RMW");
    }
    h.dut.br_n = 1;

    // Complete locked RMW with MEM_RMW_WR -> RMC_n releases after write!
    clks = h.do_dmem(MEM_RMW_WR, 0x6000u, 0x6000u, 5, SZ_LONG, false, 0x33333333u, rdata, berr, avec);
    h.tick_40();
    CHECK(clks > 0 && !berr && h.rd32(0x6000u) == 0x33333333u && h.dut.rmc_n == 1,
          "RMW_WR must commit and release RMC_n=1 (clks=%d berr=%d mem=0x%08X rmc_n=%d)",
          clks, berr, h.rd32(0x6000u), h.dut.rmc_n);

    // Test CAS mismatch release (MEM_RMW_RD -> MEM_RMW_REL)
    h.do_dmem(MEM_RMW_RD, 0x6000u, 0x6000u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(h.dut.rmc_n == 0, "RMC_n held after CAS read");
    clks = h.do_dmem(MEM_RMW_REL, 0x6000u, 0x6000u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    h.tick_40();
    CHECK(clks == 1 && h.dut.rmc_n == 1, "MEM_RMW_REL must release RMC_n in 1 clk_40 without bus cycle");

    // 3. IACK: 8-bit, 16-bit, 32-bit vectored DSACK, AVEC_n autovector, and spurious /BERR
    const SlaveMode iack_modes[3] = { SLAVE_IACK_VEC_8, SLAVE_IACK_VEC_16, SLAVE_IACK_VEC_32 };
    for (int i = 0; i < 3; ++i) {
        h.mode        = iack_modes[i];
        h.iack_vector = uint8_t(0x44 + i);
        clks = h.do_dmem(MEM_IACK, 0xFFFFF008u, 0xFFFFF008u, 7, SZ_BYTE, true, 0, rdata, berr, avec);
        CHECK(clks > 0 && !berr && !avec && rdata == uint32_t(0x44 + i),
              "Vectored IACK mode %d expected vec 0x%02X, got 0x%08X", i, 0x44 + i, rdata);
    }

    h.mode = SLAVE_IACK_AVEC;
    clks = h.do_dmem(MEM_IACK, 0xFFFFF004u, 0xFFFFF004u, 7, SZ_BYTE, true, 0, rdata, berr, avec);
    CHECK(clks > 0 && !berr && avec, "AVEC_n IACK must return dmem_avec=1");

    h.mode = SLAVE_IACK_SPURIOUS;
    clks = h.do_dmem(MEM_IACK, 0xFFFFF00Cu, 0xFFFFF00Cu, 7, SZ_BYTE, true, 0, rdata, berr, avec);
    CHECK(clks > 0 && berr && !avec, "Spurious /BERR IACK must return dmem_berr=1");

    // 4. 3-Wire Bus Arbitration (BR_n -> BG_n -> BGACK_n -> bus_oe)
    h.mode = SLAVE_STERM_2CLK;
    CHECK(h.dut.bg_n == 1 && h.dut.bus_oe == 1, "Idle bus owned by CPU");
    h.dut.br_n = 0;
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.bg_n == 0 && h.dut.bus_oe == 0, "BR_n=0 must assert BG_n=0 and float bus_oe=0");
    h.dut.bgack_n = 0;
    h.dut.br_n    = 1;
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.bg_n == 1 && h.dut.bus_oe == 0, "BGACK_n=0 negates BG_n=1 while keeping bus_oe=0");
    h.dut.bgack_n = 1;
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.bg_n == 1 && h.dut.bus_oe == 1, "Releasing BGACK_n=1 restores CPU bus_oe=1");

    // 5. IPL_n 2-edge glitch filter + Level-7 NMI falling-edge detector
    CHECK(h.dut.ipl_level == 0 && h.dut.nmi_pend == 0, "Initial IPL=0, nmi_pend=0");
    // 1-clock glitch on IPL_n=010 (level 5) -> rejected!
    h.dut.ipl_n = 2; // ~2 = 5
    h.tick_40();
    h.dut.ipl_n = 7; // ~7 = 0
    h.tick_40();
    CHECK(h.dut.ipl_level == 0, "Single-edge IPL glitch must be filtered out");

    // Stable level 4 (ipl_n = 3) for 2 falling edges -> accepted!
    h.dut.ipl_n        = 3;
    h.dut.ipend_assert = 1;
    h.tick_40();
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.ipl_level == 4 && h.dut.nmi_pend == 0 && h.dut.ipend_n == 0,
          "Stable IPL level 4 & ipend_n assertion failed (lvl=%d ipend_n=%d)",
          h.dut.ipl_level, h.dut.ipend_n);

    // Level 7 NMI edge (ipl_n = 0): sets ipl_level=7 and nmi_pend=1; nmi_ack clears nmi_pend without retrigger!
    h.dut.ipl_n = 0;
    h.tick_40();
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.ipl_level == 7 && h.dut.nmi_pend == 1, "Transition to level 7 must set nmi_pend=1");

    h.dut.nmi_ack = 1;
    h.tick_40();
    h.dut.nmi_ack = 0;
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.ipl_level == 7 && h.dut.nmi_pend == 0,
          "Held level 7 after nmi_ack must NOT re-trigger edge-sensitive nmi_pend");

    // Drop to level 0 then fall back to level 7 -> re-triggers nmi_pend!
    h.dut.ipl_n        = 7;
    h.dut.ipend_assert = 0;
    h.tick_40();
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.ipl_level == 0, "IPL returned to 0");
    h.dut.ipl_n = 0;
    h.tick_40();
    h.tick_40();
    h.tick_40();
    CHECK(h.dut.ipl_level == 7 && h.dut.nmi_pend == 1, "Second falling edge to level 7 must re-trigger nmi_pend");
    h.dut.ipl_n   = 7;
    h.dut.nmi_ack = 1;
    h.tick_40();
    h.dut.nmi_ack = 0;

    // 6. Clock-enable (ce) throttling across cache miss & cache hit (ce=1 every 3rd clk_40)
    h.dut.cacr = CACR_ED;
    h.wr32(0x7800u, 0xA1B2C3D4u);
    for (int pass = 0; pass < 2; ++pass) {
        h.dut.dmem_req    = 1;
        h.dut.dmem_op     = MEM_RD_DATA;
        h.dut.dmem_la     = 0x7800u;
        h.dut.dmem_pa     = 0x7800u;
        h.dut.dmem_fc     = 5;
        h.dut.dmem_size   = SZ_LONG;
        h.dut.dmem_mmu_ok = 1;
        bool done = false;
        for (int cyc = 0; cyc < 30 && !done; ++cyc) {
            // Model posedge clk_40 core sampling dmem_ready when ce==1 at rising edge of clk_40
            if (h.dut.ce && h.dut.dmem_ready) {
                CHECK(h.dut.dmem_rdata == 0xA1B2C3D4u, "Throttled ce read data mismatch: 0x%08X", h.dut.dmem_rdata);
                done = true;
                h.dut.dmem_req = 0;
                h.dut.dmem_op  = MEM_NOP;
            }
            h.half_s0_s2();
            h.dut.ce = ((cyc % 3) == 1) ? 1 : 0;
            h.half_s1_s3();
        }
        CHECK(done, "Throttled ce pass %d failed to complete", pass);
        h.dut.dmem_req = 0;
        h.dut.dmem_op  = MEM_NOP;
        h.dut.ce       = 1;
        h.tick_40();
    }
}

// ---------------------------------------------------------------------------
// Suite 8: Adversarial Corner Cases (CAS2, PMMU Walk/RMW, CIR, In-Flight Snoop,
//          MOVES/PCREL FC Isolation, and Split-Longword Part-2 Late /BERR)
// ---------------------------------------------------------------------------
static void test_suite8_adversarial_edge_cases() {
    BiuHarness h;
    h.mode = SLAVE_STERM_2CLK;

    uint32_t rdata = 0;
    bool berr = false, avec = false;

    // 1. CAS2 dual-operand RMW lock: RMW_RD #1 -> RMW_RD #2 -> RMW_WR #1 (RMC_n stays 0!) -> RMW_WR #2 (RMC_n -> 1!)
    h.wr32(0x6100u, 0xAAAA0001u);
    h.wr32(0x6200u, 0xBBBB0002u);
    h.do_dmem(MEM_RMW_RD, 0x6100u, 0x6100u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(rdata == 0xAAAA0001u && h.dut.rmc_n == 0, "CAS2 RMW_RD #1 holds RMC_n=0");
    h.do_dmem(MEM_RMW_RD, 0x6200u, 0x6200u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(rdata == 0xBBBB0002u && h.dut.rmc_n == 0, "CAS2 RMW_RD #2 holds RMC_n=0");
    h.do_dmem(MEM_RMW_WR, 0x6100u, 0x6100u, 5, SZ_LONG, false, 0xAAAA0011u, rdata, berr, avec);
    h.tick_40();
    CHECK(h.dut.rmc_n == 0, "CAS2 RMW_WR #1 must KEEP RMC_n=0 for second operand write");
    h.do_dmem(MEM_RMW_WR, 0x6200u, 0x6200u, 5, SZ_LONG, false, 0xBBBB0022u, rdata, berr, avec);
    h.tick_40();
    CHECK(h.dut.rmc_n == 1 && h.rd32(0x6100u) == 0xAAAA0011u && h.rd32(0x6200u) == 0xBBBB0022u,
          "CAS2 RMW_WR #2 must commit and release RMC_n=1");

    // 2. PMMU physical table-walk read & descriptor U/M RMW write (dmem_mmu_ok=0, WPB drain barrier, D$ inv)
    h.dut.cacr = CACR_ED;
    h.wr32(0x6300u, 0x80000001u); // Page descriptor in RAM
    // OS caches descriptor via normal FC=5 read
    h.do_dmem(MEM_RD_SUPV_DATA, 0x6300u, 0x6300u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(h.do_dmem(MEM_RD_SUPV_DATA, 0x6300u, 0x6300u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1,
          "Descriptor cached in D$");

    // OS posts a new descriptor write to 0x6304, then immediately walks 0x6304 with dmem_mmu_ok=0!
    h.mode       = SLAVE_DSACK_32;
    h.wait_bclks = 2;
    h.do_dmem(MEM_WR_SUPV_DATA, 0x6304u, 0x6304u, 5, SZ_LONG, false, 0x90000001u, rdata, berr, avec);
    CHECK(!h.dut.wpb_empty, "Descriptor write pending in WPB");

    h.dut.dmem_req    = 1;
    h.dut.dmem_op     = MEM_PMMU_RD;
    h.dut.dmem_la     = 0x6304u;
    h.dut.dmem_pa     = 0x6304u;
    h.dut.dmem_fc     = 1; // Top might still drive user FC; BIU must override to FC=5!
    h.dut.dmem_size   = SZ_LONG;
    h.dut.dmem_mmu_ok = 0; // Untranslated physical walk!
    int pclks = 0;
    do {
        h.tick_40();
        ++pclks;
    } while (pclks < 64 && !h.dut.dmem_ready);
    CHECK(h.dut.dmem_ready && h.dut.dmem_rdata == 0x90000001u && h.logs.back().fc == 5,
          "MEM_PMMU_RD must drain WPB first, ignore mmu_ok=0, and drive FC=5 (rdata=0x%08X)",
          h.dut.dmem_rdata);
    h.dut.dmem_req = 0;
    h.dut.dmem_op  = MEM_NOP;
    h.tick_40();

    // PMMU descriptor U/M writeback (MEM_PMMU_RMW_WR) at 0x6300 must invalidate stale cached 0x6300 in D$!
    h.mode       = SLAVE_STERM_2CLK;
    h.wait_bclks = 0;
    h.do_dmem(MEM_PMMU_RMW_WR, 0x6300u, 0x6300u, 5, SZ_LONG, false, 0x80000019u, rdata, berr, avec);
    CHECK(h.dut.wpb_empty && h.rd32(0x6300u) == 0x80000019u, "MEM_PMMU_RMW_WR synchronous barrier");
    int dclks = h.do_dmem(MEM_RD_SUPV_DATA, 0x6300u, 0x6300u, 5, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(dclks > 1 && rdata == 0x80000019u,
          "MEM_PMMU_RMW_WR must invalidate stale D$ entry so OS reads updated U/M bits");

    // 3. Coprocessor Interface (MEM_CIR_WR / MEM_CIR_RD, FC=7): non-posted synchronous /BERR detection!
    h.mode = SLAVE_BERR;
    int cir_clks = h.do_dmem(MEM_CIR_WR, 0x00022000u, 0x99999999u, 7, SZ_WORD, true, 0xF200u, rdata, berr, avec);
    CHECK(cir_clks > 1 && berr && !h.dut.late_fault_valid && h.logs.back().addr == 0x00022000u && h.logs.back().fc == 7,
          "MEM_CIR_WR must be non-posted, use untranslated LA, FC=7, and report synchronous dmem_berr=1");

    // 4. MEM_RD_PROG (PC-relative FC=6) vs MEM_RD_SUPV_DATA (FC=5) D-cache tag isolation
    h.mode = SLAVE_STERM_2CLK;
    h.wr32(0x6400u, 0x1111AAAAu);
    h.do_dmem(MEM_RD_PROG, 0x6400u, 0x6400u, 6, SZ_LONG, false, 0, rdata, berr, avec);
    CHECK(h.do_dmem(MEM_RD_PROG, 0x6400u, 0x6400u, 6, SZ_LONG, false, 0, rdata, berr, avec) == 1,
          "MEM_RD_PROG FC=6 must cache in D$");
    h.wr32(0x6400u, 0x2222BBBBu);
    CHECK(h.do_dmem(MEM_RD_SUPV_DATA, 0x6400u, 0x6400u, 5, SZ_LONG, false, 0, rdata, berr, avec) > 1 &&
          rdata == 0x2222BBBBu, "FC=5 data read must miss FC=6 PC-relative D$ tag");

    // 5. Split-Longword Posted Write Late /BERR on Portion 2 (3+1 bytes: Part 1 ok, Part 2 faults!)
    h.reset();
    h.mode                 = SLAVE_STERM_2CLK;
    h.berr_on_fill_2nd_cyc = true; // 1st bus cycle (Part 1 @ 0x6501) STERM ok; 2nd bus cycle (Part 2 @ 0x6504) /BERR!
    h.wr32(0x6500u, 0x00000000u);
    h.wr32(0x6504u, 0x00000000u);
    int split_wr_clks = h.do_dmem(MEM_WR_DATA, 0x6501u, 0x6501u, 1, SZ_LONG, false, 0x11223344u, rdata, berr, avec);
    CHECK(split_wr_clks == 2 && !berr, "Split posted write accepted in 2 clks");
    for (int i = 0; i < 12 && !h.dut.late_fault_valid; ++i) h.tick_40();
    // Portion 1 committed 0x11,0x22,0x33 to 0x6501..0x6503; Portion 2 faulted at LA=0x6504, wdata=0x44, SIZ=01 (1B), FC=1!
    // SSW: DF=1 (0x100) | SIZE=01 (0x010) | FC=001 (0x001) = 0x0111!
    CHECK(h.dut.late_fault_valid == 1 &&
          h.rd32(0x6500u) == 0x00112233u &&
          h.dut.fault_addr_out == 0x00006504u &&
          h.dut.fault_wdata_out == 0x00000044u &&
          h.dut.fault_ssw_out == 0x0111u,
          "Split Part-2 late fault mismatch: valid=%d mem0=0x%08X fa=0x%08X dob=0x%08X ssw=0x%04X",
          h.dut.late_fault_valid, h.rd32(0x6500u), h.dut.fault_addr_out, h.dut.fault_wdata_out, h.dut.fault_ssw_out);

    // 6. External DMA snoop_we arriving mid-burst on target line entry +8!
    h.reset();
    h.mode = SLAVE_STERM_BURST4;
    h.dut.cacr = CACR_ED | CACR_DBE;
    for (int w = 0; w < 4; ++w) h.wr32(0xF000u + w * 4, 0xF0000000u + w);

    h.dut.dmem_req    = 1;
    h.dut.dmem_op     = MEM_RD_DATA;
    h.dut.dmem_la     = 0xF000u;
    h.dut.dmem_pa     = 0xF000u;
    h.dut.dmem_fc     = 5;
    h.dut.dmem_size   = SZ_LONG;
    h.dut.dmem_mmu_ok = 1;
    while (!h.dut.dmem_ready) h.tick_40();
    h.dut.dmem_req = 0;
    h.dut.dmem_op  = MEM_NOP;
    // Right as Beat 0 finished and Beats 1..3 are streaming in S4..S9, DMA snoops 0xF008!
    h.wr32(0xF008u, 0xDEAD8888u);
    h.dut.snoop_we   = 1;
    h.dut.snoop_addr = 0x0000F008u;
    h.half_s0_s2();
    h.dut.snoop_we   = 0;
    h.half_s1_s3();
    h.wait_bus_quiet();

    h.mode = SLAVE_STERM_2CLK;
    CHECK(h.do_dmem(MEM_RD_DATA, 0xF000u, 0xF000u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1 &&
          h.do_dmem(MEM_RD_DATA, 0xF004u, 0xF004u, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1 &&
          h.do_dmem(MEM_RD_DATA, 0xF00Cu, 0xF00Cu, 5, SZ_LONG, false, 0, rdata, berr, avec) == 1,
          "Unsnooped burst beats 0, 1, 3 must hit in D$");
    CHECK(h.do_dmem(MEM_RD_DATA, 0xF008u, 0xF008u, 5, SZ_LONG, false, 0, rdata, berr, avec) > 1 &&
          rdata == 0xDEAD8888u,
          "Mid-burst snooped beat 2 (0xF008) must be invalidated and fetch fresh DMA data");
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);

    test_suite1_sterm_2bclk_waveforms();
    test_suite2_fmc_rtl_integration();
    test_suite3_burst_wrap_and_aborts();
    test_suite4_dynamic_sizing_and_narrow_cache_fill();
    test_suite5_cache_controls_wa_and_snoop();
    test_suite6_wpb_late_fault_and_restore();
    test_suite7_retry_rmw_iack_arb_irq_ce();
    test_suite8_adversarial_edge_cases();

    std::printf("tb_cpu_biu: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
