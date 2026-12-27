#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "verilated.h"
#include "Viifx_via1_rtc.h"
#include "Viifx_scc_wrap.h"
#include "Vasc_344s0063.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const char* name, uint32_t got = 0, uint32_t exp = 0) {
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        std::printf("[FAIL] %s (got=0x%X, exp=0x%X)\n", name, got, exp);
    }
}

// ============================================================================
// 1. iifx_via1_rtc Harness
// ============================================================================
struct ViaHarness {
    Viifx_via1_rtc dut;

    ViaHarness() {
        dut.clk_40 = 0;
        dut.reset = 1;
        dut.cold_reset = 1;
        dut.ce_via_e = 0;
        dut.ce_32k768 = 0;
        dut.ce_1hz = 0;
        dut.host_timestamp = 0;
        dut.via_cs = 0;
        dut.cpu_as_n = 1;
        dut.cpu_ds_n = 1;
        dut.cpu_rw = 1;
        dut.via_rs = 0;
        dut.via_din = 0;
        dut.nvram_ext_addr = 0;
        dut.nvram_ext_we = 0;
        dut.nvram_ext_wipe = 0;
        dut.nvram_ext_wdata = 0;
        dut.nvram_dirty_clr = 0;
        for (int i = 0; i < 8; i++) tick();
        dut.reset = 0;
        dut.cold_reset = 0;
        for (int i = 0; i < 4; i++) tick();
    }

    void tick(bool e_ce = false, bool hz1_ce = false) {
        dut.ce_via_e = e_ce ? 1 : 0;
        dut.ce_1hz = hz1_ce ? 1 : 0;
        dut.clk_40 = 0;
        dut.eval();
        dut.clk_40 = 1;
        dut.eval();
        dut.ce_via_e = 0;
        dut.ce_1hz = 0;
    }

    void write_reg(uint8_t rs, uint8_t val) {
        dut.via_cs = 1;
        dut.cpu_as_n = 0;
        dut.cpu_ds_n = 0;
        dut.cpu_rw = 0;
        dut.via_rs = rs & 0xF;
        dut.via_din = val;
        for (int i = 0; i < 32; i++) {
            tick((i % 4) == 3, false);
            if (!dut.via_dsack0_n) break;
        }
        dut.via_cs = 0;
        dut.cpu_as_n = 1;
        dut.cpu_ds_n = 1;
        dut.cpu_rw = 1;
        tick();
    }

    uint8_t read_reg(uint8_t rs) {
        dut.via_cs = 1;
        dut.cpu_as_n = 0;
        dut.cpu_ds_n = 0;
        dut.cpu_rw = 1;
        dut.via_rs = rs & 0xF;
        for (int i = 0; i < 32; i++) {
            tick((i % 4) == 3, false);
            if (!dut.via_dsack0_n) break;
        }
        uint8_t val = dut.via_dout;
        dut.via_cs = 0;
        dut.cpu_as_n = 1;
        dut.cpu_ds_n = 1;
        tick();
        return val;
    }

    // 343-0042-B bit-bang helpers on VIA1 Port B:
    // PB2 = RTC_ENB (active-low), PB1 = RTC_CLK, PB0 = RTC_DATA
    void rtc_begin() {
        write_reg(2, 0x07); // vDIRB: PB2..0 outputs
        write_reg(0, 0x04); // ENB=1, CLK=0, DATA=0
        write_reg(0, 0x00); // ENB=0, CLK=0, DATA=0
    }

    void rtc_end() {
        write_reg(2, 0x07);
        write_reg(0, 0x04); // ENB=1
    }

    void rtc_tx_byte(uint8_t b) {
        write_reg(2, 0x07); // PB0 output
        for (int bit = 7; bit >= 0; bit--) {
            uint8_t d = (b >> bit) & 1;
            write_reg(0, d);        // CLK=0, DATA=d
            write_reg(0, 0x02 | d); // CLK=1, DATA=d
        }
        write_reg(0, 0x00); // CLK=0
    }

    uint8_t rtc_rx_byte() {
        write_reg(2, 0x06); // PB0 input, PB2..1 output
        uint8_t val = 0;
        for (int bit = 7; bit >= 0; bit--) {
            write_reg(0, 0x02); // CLK=1
            uint8_t pb = read_reg(0);
            val |= ((pb & 1) << bit);
            write_reg(0, 0x00); // CLK=0
        }
        return val;
    }

    void rtc_write_1byte(uint8_t cmd, uint8_t data) {
        rtc_begin();
        rtc_tx_byte(cmd);
        rtc_tx_byte(data);
        rtc_end();
    }

    uint8_t rtc_read_1byte(uint8_t cmd) {
        rtc_begin();
        rtc_tx_byte(cmd);
        uint8_t v = rtc_rx_byte();
        rtc_end();
        return v;
    }

    void xpram_write(uint8_t addr, uint8_t data) {
        uint8_t cmd = 0x38 | ((addr >> 5) & 0x07);
        uint8_t a2  = (addr & 0x1F) << 2;
        rtc_begin();
        rtc_tx_byte(cmd);
        rtc_tx_byte(a2);
        rtc_tx_byte(data);
        rtc_end();
    }

    uint8_t xpram_read(uint8_t addr) {
        uint8_t cmd = 0xB8 | ((addr >> 5) & 0x07);
        uint8_t a2  = (addr & 0x1F) << 2;
        rtc_begin();
        rtc_tx_byte(cmd);
        rtc_tx_byte(a2);
        uint8_t v = rtc_rx_byte();
        rtc_end();
        return v;
    }
};

static void test_via_rtc() {
    ViaHarness v;

    // 1a. GetVIAInputs machine ID probe (boxMacIIfx: (vBufA & 0x56) == 0x52)
    v.write_reg(3, 0x00); // vDIRA = 0
    uint8_t pa = v.read_reg(15); // vBufA (no handshake)
    check((pa & 0x56) == 0x52, "VIA1 GetVIAInputs boxMacIIfx ID", pa & 0x56, 0x52);

    v.write_reg(15, 0x01); // vBufA = 0x01
    v.write_reg(3, 0x07);  // vDIRA = 0x07
    v.write_reg(3, 0x00);  // re-zero vDIRA
    uint8_t pa_restored = v.read_reg(15);
    check((pa_restored & 0x56) == 0x52, "VIA1 strapped pins restore after vDIRA=0", pa_restored & 0x56, 0x52);

    // 1b. VIATest (#87): T1 continuous ($02FF) + T2 one-shot ($3FFF) over 130,560 ce_via_e ticks
    v.write_reg(11, 0x40); // vACR: T1 continuous, T2 one-shot
    v.write_reg(14, 0xE0); // vIER: Set + T1 + T2
    v.write_reg(4, 0xFF);  // vT1C-L
    v.write_reg(5, 0x02);  // vT1C-H -> starts T1 = $02FF
    v.write_reg(8, 0xFF);  // vT2C-L
    v.write_reg(9, 0x3F);  // vT2C-H -> starts T2 = $3FFF

    int t1_irqs = 0;
    int t2_irqs = 0;
    for (int t = 0; t < 130560; t++) {
        v.tick(true, false);
        if (v.dut.via1_irq) {
            uint8_t ifr = v.read_reg(13);
            if (ifr & 0x40) {
                t1_irqs++;
                v.read_reg(4); // clear T1 IF
            }
            if (ifr & 0x20) {
                t2_irqs++;
                v.read_reg(8); // clear T2 IF
            }
        }
    }
    check(t1_irqs >= 128 && t1_irqs < 207, "VIA1 VIATest(#87) T1 IRQ count in [128,207)", t1_irqs, 169);
    check(t2_irqs == 1, "VIA1 VIATest(#87) T2 one-shot IRQ count == 1", t2_irqs, 1);

    // 1c. 343-0042-B RTC/XPRAM protocol
    // Write-protect $35: $55 unlocks, $D5 blocks
    v.rtc_write_1byte(0x35, 0x55);
    v.xpram_write(0x10, 0xA5);
    check(v.xpram_read(0x10) == 0xA5, "RTC WP=$55 allows XPRAM write", v.xpram_read(0x10), 0xA5);

    v.rtc_write_1byte(0x35, 0xD5);
    v.xpram_write(0x10, 0x5A);
    check(v.xpram_read(0x10) == 0xA5, "RTC WP=$D5 blocks XPRAM write", v.xpram_read(0x10), 0xA5);

    v.rtc_write_1byte(0x35, 0x55); // unlock for remaining tests

    // Seconds commands: bit 4 = 0 ($81..$8D) vs bit 4 = 1 ($91..$9D) + ce_1hz + CA2
    v.rtc_write_1byte(0x01, 0x12);
    v.rtc_write_1byte(0x05, 0x34);
    v.rtc_write_1byte(0x09, 0x56);
    v.rtc_write_1byte(0x0D, 0x78);

    uint32_t sec0 = (uint32_t)v.rtc_read_1byte(0x81)
                  | ((uint32_t)v.rtc_read_1byte(0x85) << 8)
                  | ((uint32_t)v.rtc_read_1byte(0x89) << 16)
                  | ((uint32_t)v.rtc_read_1byte(0x8D) << 24);
    uint32_t sec1 = (uint32_t)v.rtc_read_1byte(0x91)
                  | ((uint32_t)v.rtc_read_1byte(0x95) << 8)
                  | ((uint32_t)v.rtc_read_1byte(0x99) << 16)
                  | ((uint32_t)v.rtc_read_1byte(0x9D) << 24);
    check(sec0 == 0x78563412u, "RTC seconds read bit4=0 ($81..$8D)", sec0, 0x78563412u);
    check(sec1 == sec0, "RTC seconds read bit4=1 ($91..$9D) matches bit4=0", sec1, sec0);

    // Enable CA2 interrupt (vIER bit 0 = 0x81) and pulse ce_1hz
    v.write_reg(14, 0x81);
    v.tick(false, true);
    uint8_t ifr_1hz = v.read_reg(13);
    check((ifr_1hz & 0x01) != 0, "RTC ce_1hz sets VIA1 ifCA2", ifr_1hz & 0x01, 0x01);
    uint32_t sec_after = (uint32_t)v.rtc_read_1byte(0x81)
                       | ((uint32_t)v.rtc_read_1byte(0x85) << 8)
                       | ((uint32_t)v.rtc_read_1byte(0x89) << 16)
                       | ((uint32_t)v.rtc_read_1byte(0x8D) << 24);
    check(sec_after == sec0 + 1, "RTC ce_1hz increments seconds", sec_after, sec0 + 1);

    // Sector 0 Unified Aliasing:
    // Legacy 1-byte PRAM: z1aaaa01 -> $10..$1F (cmd = 0x41 | ((addr & 0x0F) << 2))
    //                     z010aa01 -> $08..$0B (cmd = 0x21 | ((addr & 0x03) << 2))
    for (uint8_t a = 0x10; a <= 0x1F; a++) {
        uint8_t cmd_w = 0x41 | ((a & 0x0F) << 2);
        v.rtc_write_1byte(cmd_w, (uint8_t)(0xA0 + a));
        check(v.xpram_read(a) == (uint8_t)(0xA0 + a), "Sector0 alias legacy->XPRAM $10..$1F", v.xpram_read(a), (uint8_t)(0xA0 + a));
    }
    for (uint8_t a = 0x08; a <= 0x0B; a++) {
        uint8_t cmd_w = 0x21 | ((a & 0x03) << 2);
        v.rtc_write_1byte(cmd_w, (uint8_t)(0x50 + a));
        check(v.xpram_read(a) == (uint8_t)(0x50 + a), "Sector0 alias legacy->XPRAM $08..$0B", v.xpram_read(a), (uint8_t)(0x50 + a));
    }
    // Reverse: XPRAM write -> legacy 1-byte read (bit 7 = 1)
    v.xpram_write(0x15, 0x3C);
    check(v.rtc_read_1byte(0x80 | 0x41 | ((0x15 & 0x0F) << 2)) == 0x3C, "Sector0 alias XPRAM->legacy $15");
    v.xpram_write(0x0A, 0xC3);
    check(v.rtc_read_1byte(0x80 | 0x21 | ((0x0A & 0x03) << 2)) == 0xC3, "Sector0 alias XPRAM->legacy $0A");

    // Full 256-byte PramTest (#8A) walking $A5
    bool pram_ok = true;
    for (int i = 0; i < 256; i++) {
        v.xpram_write((uint8_t)i, (uint8_t)(0xA5 ^ i));
    }
    for (int i = 0; i < 256; i++) {
        if (v.xpram_read((uint8_t)i) != (uint8_t)(0xA5 ^ i)) {
            pram_ok = false;
            break;
        }
    }
    check(pram_ok, "XPRAM full 256-byte PramTest(#8A)");

    // External Wipe PRAM port: writes verbatim factory bytes & marks nvram_dirty
    v.dut.nvram_dirty_clr = 1;
    v.tick();
    v.dut.nvram_dirty_clr = 0;
    v.tick();
    check(v.dut.nvram_dirty == 0, "nvram_dirty_clr clears dirty flag");
    v.dut.nvram_ext_we = 1;
    v.dut.nvram_ext_wipe = 1;
    v.dut.nvram_ext_addr = 0x09;
    v.dut.nvram_ext_wdata = 0x88;
    v.tick();
    v.dut.nvram_ext_addr = 0x20;
    v.dut.nvram_ext_wdata = 0x00;
    v.tick();
    v.dut.nvram_ext_we = 0;
    v.dut.nvram_ext_wipe = 0;
    v.tick();
    check(v.dut.nvram_dirty == 1, "nvram_ext_wipe marks XPRAM dirty for SD flush");
    check(v.xpram_read(0x09) == 0x88 && v.xpram_read(0x20) == 0x00, "nvram_ext_wipe restores XPRAM bytes");
}

// ============================================================================
// 2. iifx_scc_wrap Harness
// ============================================================================
struct SccHarness {
    Viifx_scc_wrap dut;

    SccHarness() {
        dut.clk_40 = 0;
        dut.reset = 1;
        dut.ce_7m8336 = 0;
        dut.ce_3m9168 = 0;
        dut.ce_3m6864 = 0;
        dut.scc_ctl_in = 0;
        dut.periph_cs = 0;
        dut.periph_rd = 0;
        dut.periph_wr = 0;
        dut.periph_addr = 0;
        dut.periph_wdata = 0;
        dut.uart_rxd = 1;
        dut.uart_cts = 0;
        for (int i = 0; i < 8; i++) tick();
        dut.reset = 0;
        for (int i = 0; i < 4; i++) tick();
    }

    void tick(bool ce_pclk = true) {
        dut.ce_7m8336 = ce_pclk ? 1 : 0;
        dut.ce_3m9168 = ce_pclk ? 1 : 0;
        dut.ce_3m6864 = ce_pclk ? 1 : 0;
        dut.clk_40 = 0;
        dut.eval();
        dut.clk_40 = 1;
        dut.eval();
        dut.ce_7m8336 = 0;
        dut.ce_3m9168 = 0;
        dut.ce_3m6864 = 0;
    }

    void write_bus(uint8_t addr, uint8_t val) {
        dut.periph_cs = 1;
        dut.periph_wr = 1;
        dut.periph_addr = addr & 0xF;
        dut.periph_wdata = val;
        tick();
        dut.periph_cs = 0;
        dut.periph_wr = 0;
        tick();
    }

    uint8_t read_bus(uint8_t addr) {
        dut.periph_cs = 1;
        dut.periph_rd = 1;
        dut.periph_addr = addr & 0xF;
        tick();
        uint8_t v = dut.periph_rdata;
        dut.periph_cs = 0;
        dut.periph_rd = 0;
        tick();
        return v;
    }

    void write_wr(uint8_t ctl_addr, uint8_t reg, uint8_t val) {
        write_bus(ctl_addr, reg);
        write_bus(ctl_addr, val);
    }

    uint8_t read_rr(uint8_t ctl_addr, uint8_t reg) {
        write_bus(ctl_addr, reg);
        return read_bus(ctl_addr);
    }
};

static void test_scc() {
    SccHarness s;

    // SCCRegTest (#84): walking 0..255 on WR2/12/13/15 on Ch B (addr=0) & Ch A (addr=1)
    bool reg_ok = true;
    const uint8_t regs[] = {2, 12, 13, 15};
    for (uint8_t ctl = 0; ctl <= 1; ctl++) {
        for (uint8_t r : regs) {
            for (int v = 0; v < 256; v++) {
                uint8_t exp = (r == 15) ? (uint8_t)(v & 0xFA) : ((r == 2 && ctl == 0) ? (uint8_t)((v & 0xF1) | 0x06) : (uint8_t)v);
                s.write_wr(ctl, r, (uint8_t)v);
                if (s.read_rr(ctl, r) != exp) {
                    reg_ok = false;
                    break;
                }
            }
        }
    }
    check(reg_ok, "SCCRegTest(#84) WR2/12/13/15 walking 0..255 Ch A & B");

    // SCCLoopTest (#85): WR14[4] local loopback on Ch A (ctl=1, data=3)
    s.write_wr(1, 9, 0x80);  // Ch A reset
    for (int i = 0; i < 16; i++) s.tick();
    s.write_wr(1, 4, 0x44);  // x16 clock, 1 stop bit, no parity
    s.write_wr(1, 3, 0xC1);  // Rx 8-bit, Rx enable
    s.write_wr(1, 5, 0x68);  // Tx 8-bit, Tx enable
    s.write_wr(1, 11, 0x50); // Rx/Tx clock from BRG
    s.write_wr(1, 12, 0x02); // BRG low
    s.write_wr(1, 13, 0x00); // BRG high
    s.write_wr(1, 14, 0x13); // Local loopback (bit 4) + BRG enable (bit 0) + PCLK src (bit 1)
    s.write_bus(3, 0x5A);    // Tx 0x5A on Ch A Data (addr=3)

    bool rx_ready = false;
    for (int i = 0; i < 2000; i++) {
        s.tick();
        if (s.read_rr(1, 0) & 0x01) {
            rx_ready = true;
            break;
        }
    }
    uint8_t rx_byte = rx_ready ? s.read_bus(3) : 0x00;
    check(rx_ready && rx_byte == 0x5A, "SCCLoopTest(#85) Ch A WR14[4] loopback", rx_byte, 0x5A);

    // SCCTimerTest (#86): BRG ZC interrupt
    s.write_wr(1, 12, 0x04); // short BRG count
    s.write_wr(1, 13, 0x00);
    s.write_wr(1, 15, 0x02); // ZC IE
    s.write_wr(1, 1, 0x01);  // Ext/Status IE
    s.write_wr(1, 9, 0x08);  // MIE
    s.write_wr(1, 14, 0x03); // BRG enable
    bool zc_irq = false;
    for (int i = 0; i < 500; i++) {
        s.tick();
        if (s.dut.scc_irq) {
            zc_irq = true;
            break;
        }
    }
    check(zc_irq, "SCCTimerTest(#86) BRG ZC scc_irq");
}

// ============================================================================
// 3. asc_344s0063 Harness
// ============================================================================
struct AscHarness {
    Vasc_344s0063 dut;

    AscHarness() {
        dut.clk_40 = 0;
        dut.reset = 1;
        dut.ce_asc_22k25 = 0;
        dut.ce_asc_22k05 = 0;
        dut.ce_asc_44k1 = 0;
        dut.ce_audio_48k = 0;
        dut.snd_mute = 0;
        dut.asc_cs = 0;
        dut.asc_we = 0;
        dut.asc_addr = 0;
        dut.asc_din = 0;
        for (int i = 0; i < 8; i++) tick();
        dut.reset = 0;
        for (int i = 0; i < 4; i++) tick();
    }

    void tick(bool ce22k = false, bool ce48k = false) {
        dut.ce_asc_22k25 = ce22k ? 1 : 0;
        dut.ce_audio_48k = ce48k ? 1 : 0;
        dut.clk_40 = 0;
        dut.eval();
        dut.clk_40 = 1;
        dut.eval();
        dut.ce_asc_22k25 = 0;
        dut.ce_audio_48k = 0;
    }

    void write_reg(uint16_t addr, uint8_t val) {
        dut.asc_cs = 1;
        dut.asc_we = 1;
        dut.asc_addr = addr & 0xFFF;
        dut.asc_din = val;
        tick();
        dut.asc_cs = 0;
        dut.asc_we = 0;
        tick();
    }

    uint8_t read_reg(uint16_t addr) {
        dut.asc_cs = 1;
        dut.asc_we = 0;
        dut.asc_addr = addr & 0xFFF;
        tick();
        uint8_t v = dut.asc_dout;
        dut.asc_cs = 0;
        tick();
        return v;
    }
};

static void test_asc() {
    AscHarness a;

    // ascVersion (+$800) == 0x00
    check(a.read_reg(0x800) == 0x00, "ASC ascVersion (+$800) == 0x00", a.read_reg(0x800), 0x00);

    // TestASC (#89)
    a.write_reg(0x806, 0x1C);
    check((a.read_reg(0x806) & 0x1C) == 0, "ASC TestASC +$806 & 0x1C == 0");

    const uint8_t fifo_int_pats[] = {0, 1, 2, 4, 8, 0};
    for (uint8_t p : fifo_int_pats) {
        a.write_reg(0x804, p);
        check(a.read_reg(0x804) == p, "ASC TestASC +$804 ascFifoInt", p, p);
    }

    bool pr_ok = true;
    for (uint8_t v = 0; v <= 0x1F; v++) {
        a.write_reg(0x802, v);
        if (a.read_reg(0x802) != v) { pr_ok = false; break; }
    }
    check(pr_ok, "ASC TestASC +$802 0..0x1F");

    const uint8_t ctrl_pats[] = {0, 0x80, 0};
    for (uint8_t p : ctrl_pats) {
        a.write_reg(0x803, p);
        check(a.read_reg(0x803) == p, "ASC TestASC +$803");
    }

    const uint8_t test_pats[] = {0x00, 0x8F, 0x05, 0x8A, 0x00};
    for (uint8_t p : test_pats) {
        a.write_reg(0x805, p);
        check(a.read_reg(0x805) == p, "ASC TestASC +$805");
    }

    const uint8_t clk_pats[] = {0, 2, 3, 0};
    for (uint8_t p : clk_pats) {
        a.write_reg(0x807, p);
        check(a.read_reg(0x807) == p, "ASC TestASC +$807");
    }

    // Stereo FIFO half-full / full asc_irq
    a.write_reg(0x801, 0x01); // FIFO mode
    for (int i = 0; i < 1024; i++) {
        a.write_reg(0x000, (uint8_t)(i & 0xFF)); // Ch A FIFO
        a.write_reg(0x400, (uint8_t)(i & 0xFF)); // Ch B FIFO
    }
    for (int i = 0; i < 600; i++) {
        a.tick(true, false);
        if (a.dut.asc_irq) break;
    }
    check(a.dut.asc_irq != 0, "ASC Stereo FIFO half-full/full asc_irq");

    // 4-voice wavetable BootBeep non-zero 48 kHz output
    a.write_reg(0x806, 0xE0); // Volume = 7
    a.write_reg(0x801, 0x02); // Wavetable mode
    for (int i = 0; i < 512; i++) {
        a.write_reg((uint16_t)i, (uint8_t)((i & 0x20) ? 0xC0 : 0x40));
    }
    a.write_reg(0x815, 0x04); // Voice 0 integer increment (+4 samples/tick)
    bool nonzero_audio = false;
    for (int i = 0; i < 256; i++) {
        a.tick(true, true);
        if (a.dut.audio_l != 0 || a.dut.audio_r != 0) {
            nonzero_audio = true;
            break;
        }
    }
    check(nonzero_audio, "ASC BootBeep wavetable non-zero 48kHz audio_l/r");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    test_via_rtc();
    test_scc();
    test_asc();
    std::printf("SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
