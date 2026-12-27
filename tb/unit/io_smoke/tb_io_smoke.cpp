#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <memory>
#include "Vio_smoke_top.h"
#include "verilated.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const char* name) {
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        std::printf("FAIL: %s\n", name);
    }
}

struct Sim {
    std::unique_ptr<Vio_smoke_top> dut;
    uint64_t cyc = 0;
    uint32_t acc_15m6 = 0;
    uint32_t div_15m6_20 = 0;
    uint32_t div_15m6_2 = 0;
    uint32_t div_15m6_4 = 0;
    uint32_t acc_3m6864 = 0;
    bool auto_ce = true;

    Sim() : dut(std::make_unique<Vio_smoke_top>()) {
        dut->clk_40 = 0;
        dut->reset = 1;
        dut->cold_reset = 1;
        dut->ce_via_e = 0;
        dut->ce_32k768 = 0;
        dut->ce_1hz = 0;
        dut->ce_7m8336 = 0;
        dut->ce_3m9168 = 0;
        dut->ce_3m6864 = 0;
        dut->ce_asc_22k25 = 0;
        dut->ce_asc_22k05 = 0;
        dut->ce_asc_44k1 = 0;
        dut->ce_audio_48k = 0;
        dut->host_timestamp = 0x67000000ULL;
        dut->via_cs = 0;
        dut->cpu_as_n = 1;
        dut->cpu_ds_n = 1;
        dut->cpu_rw = 1;
        dut->via_rs = 0;
        dut->via_din = 0;
        dut->nvram_ext_addr = 0;
        dut->nvram_ext_we = 0;
        dut->nvram_ext_wdata = 0;
        dut->scc_ctl_in = 0;
        dut->scc_cs = 0;
        dut->scc_rd = 0;
        dut->scc_wr = 0;
        dut->scc_addr = 0;
        dut->scc_wdata = 0;
        dut->uart_rxd = 1;
        dut->uart_cts = 0;
        dut->asc_mute_override = 1;
        dut->asc_mute_val = 0;
        dut->asc_cs = 0;
        dut->asc_we = 0;
        dut->asc_addr = 0;
        dut->asc_din = 0;
    }

    void tick() {
        if (auto_ce) {
            bool ce_15m6 = false;
            acc_15m6 += 1224;
            if (acc_15m6 >= 3125) {
                acc_15m6 -= 3125;
                ce_15m6 = true;
            }
            bool ce_via = false;
            bool ce_7m8 = false;
            bool ce_3m9 = false;
            if (ce_15m6) {
                div_15m6_2 = (div_15m6_2 + 1) & 1;
                if (div_15m6_2 == 0) ce_7m8 = true;
                div_15m6_4 = (div_15m6_4 + 1) & 3;
                if (div_15m6_4 == 0) ce_3m9 = true;
                div_15m6_20++;
                if (div_15m6_20 == 20) {
                    div_15m6_20 = 0;
                    ce_via = true;
                }
            }
            bool ce_3m6 = false;
            acc_3m6864 += 288;
            if (acc_3m6864 >= 3125) {
                acc_3m6864 -= 3125;
                ce_3m6 = true;
            }
            dut->ce_via_e = ce_via;
            dut->ce_7m8336 = ce_7m8;
            dut->ce_3m9168 = ce_3m9;
            dut->ce_3m6864 = ce_3m6;
        }
        dut->clk_40 = 1;
        dut->eval();
        dut->clk_40 = 0;
        dut->eval();
        cyc++;
    }

    void reset_all(uint64_t ts = 0x67000000ULL) {
        dut->host_timestamp = ts;
        dut->reset = 1;
        dut->cold_reset = 1;
        for (int i = 0; i < 6; i++) tick();
        dut->cold_reset = 0;
        dut->reset = 0;
        for (int i = 0; i < 4; i++) tick();
    }

    // VIA1 68030 bus helpers (synchronized to ce_via_e -> via_dsack0_n == 0)
    uint8_t via_read(uint8_t rs) {
        dut->via_cs = 1;
        dut->cpu_as_n = 0;
        dut->cpu_ds_n = 0;
        dut->cpu_rw = 1;
        dut->via_rs = rs & 0xF;
        dut->eval();
        int guard = 0;
        while (dut->via_dsack0_n && guard < 200) {
            tick();
            guard++;
        }
        uint8_t val = dut->via_dout;
        dut->via_cs = 0;
        dut->cpu_as_n = 1;
        dut->cpu_ds_n = 1;
        tick();
        return val;
    }

    void via_write(uint8_t rs, uint8_t val) {
        dut->via_cs = 1;
        dut->cpu_as_n = 0;
        dut->cpu_ds_n = 0;
        dut->cpu_rw = 0;
        dut->via_rs = rs & 0xF;
        dut->via_din = val;
        dut->eval();
        int guard = 0;
        while (dut->via_dsack0_n && guard < 200) {
            tick();
            guard++;
        }
        dut->via_cs = 0;
        dut->cpu_as_n = 1;
        dut->cpu_ds_n = 1;
        dut->cpu_rw = 1;
        tick();
    }

    // RTC bit-bang via VIA1 Port B (PB2=/CE, PB1=SCK, PB0=DATA)
    void rtc_ce(bool active) {
        if (active) {
            via_write(0, 0x07); // Idle CE=1, SCK=1 before enabling outputs
            via_write(2, 0x87);
            via_write(0, 0x02); // Assert CE=0 while SCK stays 1
        } else {
            via_write(2, 0x87);
            via_write(0, 0x07); // Deassert CE=1, SCK=1
        }
    }

    void rtc_send_byte(uint8_t b) {
        via_write(2, 0x87); // PB2,PB1,PB0 outputs
        for (int i = 7; i >= 0; i--) {
            uint8_t bit = (b >> i) & 1;
            via_write(0, bit);        // CE=0, SCK=0, DATA=bit
            via_write(0, 0x02 | bit); // CE=0, SCK=1 (rising edge latches)
        }
    }

    uint8_t rtc_recv_byte() {
        via_write(2, 0x86); // PB2,PB1 outputs, PB0 input
        uint8_t val = 0;
        for (int i = 7; i >= 0; i--) {
            via_write(0, 0x00); // CE=0, SCK=0 (falling edge shifts bit out)
            via_write(0, 0x02); // CE=0, SCK=1 (ReadFrClk pulses 0->1 then samples PB0)
            uint8_t pb = via_read(0);
            val = (uint8_t)((val << 1) | (pb & 1));
        }
        return val;
    }

    uint8_t rtc_read_1byte(uint8_t cmd) {
        rtc_ce(true);
        rtc_send_byte(cmd);
        uint8_t v = rtc_recv_byte();
        rtc_ce(false);
        return v;
    }

    void rtc_write_1byte(uint8_t cmd, uint8_t data) {
        rtc_ce(true);
        rtc_send_byte(cmd);
        rtc_send_byte(data);
        rtc_ce(false);
    }

    uint8_t rtc_read_xpram(uint8_t addr) {
        uint8_t cmd = 0xB8 | ((addr >> 5) & 0x07);
        uint8_t b2  = (uint8_t)((addr & 0x1F) << 2);
        rtc_ce(true);
        rtc_send_byte(cmd);
        rtc_send_byte(b2);
        uint8_t v = rtc_recv_byte();
        rtc_ce(false);
        return v;
    }

    void rtc_write_xpram(uint8_t addr, uint8_t data) {
        uint8_t cmd = 0x38 | ((addr >> 5) & 0x07);
        uint8_t b2  = (uint8_t)((addr & 0x1F) << 2);
        rtc_ce(true);
        rtc_send_byte(cmd);
        rtc_send_byte(b2);
        rtc_send_byte(data);
        rtc_ce(false);
    }

    // SCC IOP peripheral bus helpers
    // addr: 0=B Ctl, 1=A Ctl, 2=B Data, 3=A Data
    void scc_write(uint8_t addr, uint8_t val) {
        dut->scc_cs = 1;
        dut->scc_wr = 1;
        dut->scc_rd = 0;
        dut->scc_addr = addr;
        dut->scc_wdata = val;
        tick();
        dut->scc_cs = 0;
        dut->scc_wr = 0;
        tick();
    }

    uint8_t scc_read(uint8_t addr) {
        dut->scc_cs = 1;
        dut->scc_rd = 1;
        dut->scc_wr = 0;
        dut->scc_addr = addr;
        dut->eval();
        uint8_t v = dut->scc_rdata;
        tick();
        dut->scc_cs = 0;
        dut->scc_rd = 0;
        tick();
        return v;
    }

    void scc_wr_reg(bool ch_a, uint8_t reg, uint8_t val) {
        uint8_t ctl = ch_a ? 1 : 0;
        if (reg == 0) {
            scc_write(ctl, val);
        } else {
            uint8_t ptr = (reg >= 8) ? (uint8_t)(0x08 | (reg & 7)) : (reg & 7);
            scc_write(ctl, ptr);
            scc_write(ctl, val);
        }
    }

    uint8_t scc_rd_reg(bool ch_a, uint8_t reg) {
        uint8_t ctl = ch_a ? 1 : 0;
        if (reg != 0) {
            uint8_t ptr = (reg >= 8) ? (uint8_t)(0x08 | (reg & 7)) : (reg & 7);
            scc_write(ctl, ptr);
        }
        return scc_read(ctl);
    }

    // ASC bus helpers
    void asc_write(uint16_t addr, uint8_t val) {
        dut->asc_cs = 1;
        dut->asc_we = 1;
        dut->asc_addr = addr & 0xFFF;
        dut->asc_din = val;
        tick();
        tick();
        dut->asc_cs = 0;
        dut->asc_we = 0;
        tick();
    }

    uint8_t asc_read(uint16_t addr) {
        dut->asc_cs = 1;
        dut->asc_we = 0;
        dut->asc_addr = addr & 0xFFF;
        tick(); // M10K sync read latches on first posedge
        dut->eval();
        uint8_t v = dut->asc_dout;
        tick();
        dut->asc_cs = 0;
        tick();
        return v;
    }
};

static void test_via1_and_rtc(Sim& sim) {
    std::printf("--- VIA1 & 343-0042-B RTC/XPRAM Tests ---\n");
    sim.reset_all(0x67000000ULL);

    // 1. boxMacIIfx VIA1 Port A ID probe
    uint8_t pa = sim.via_read(15); // ORA no-handshake
    check((pa & 0x56) == 0x52 && pa == 0xD3, "VIA1 boxMacIIfx PA strap == 0xD3 ((PA & 0x56) == 0x52)");

    // 2. PB7 snd_mute control
    check(sim.dut->snd_mute == 1, "VIA1 PB7 default input pulls snd_mute=1");
    sim.via_write(2, 0x80); // DDRB[7]=1
    sim.via_write(0, 0x00); // PB7=0 -> unmute
    check(sim.dut->snd_mute == 0, "VIA1 PB7=0 drives snd_mute=0");
    sim.via_write(0, 0x80); // PB7=1 -> mute
    check(sim.dut->snd_mute == 1, "VIA1 PB7=1 drives snd_mute=1");

    // 3. VIA1 CA2 1Hz IRQ & rtc_1hz_irq
    sim.via_write(14, 0x7F); // Clear all IER
    sim.via_write(13, 0x7F); // Clear all IFR
    sim.via_write(12, 0x00); // PCR=0 (CA2 negative edge)
    sim.via_write(14, 0x81); // Enable CA2 IRQ (bit 0)
    sim.dut->ce_1hz = 1;
    sim.tick();
    check(sim.dut->rtc_1hz_irq == 1, "RTC 1Hz asserts rtc_1hz_irq");
    sim.dut->ce_1hz = 0;
    sim.tick();
    check(sim.dut->via1_irq == 1, "RTC 1Hz CA2 negative edge asserts via1_irq");
    uint8_t ifr = sim.via_read(13);
    check((ifr & 0x81) == 0x81, "VIA1 IFR[0] (ifCA2) set");
    sim.via_write(13, 0x01); // Clear CA2 IFR
    sim.via_write(14, 0x7F);

    // 4. POST #87 VIATest: T1 $02FF continuous across 10 OSS 60.00 Hz ticks (6,666,670 clk_40 cycles)
    //    Expected T1 IRQs: 10 * (783360 / 60) / (0x02FF + 2) = 130560 / 769 = 169.78 -> 169 IRQs in [128..207)
    sim.via_write(11, 0x40); // ACR: T1 continuous
    sim.via_write(4, 0xFF);  // T1L-L = $FF
    sim.via_write(5, 0x02);  // T1C-H = $02 (loads $02FF)
    sim.via_write(13, 0x7F);
    sim.via_write(14, 0xC0); // Enable T1 IRQ
    int t1_irqs = 0;
    uint64_t t1_start = sim.cyc;
    const uint64_t ten_60hz_ticks = 10ULL * 666667ULL;
    while ((sim.cyc - t1_start) < ten_60hz_ticks) {
        if (sim.dut->via1_irq) {
            t1_irqs++;
            (void)sim.via_read(4); // Reading T1C-L clears T1 IFR
        } else {
            sim.tick();
        }
    }
    std::printf("  POST #87 VIATest T1 continuous IRQs in 10x60Hz = %d (expected ~169 in [128..207))\n", t1_irqs);
    check(t1_irqs >= 165 && t1_irqs <= 173, "POST #87 VIATest T1 continuous count == ~169");

    // 5. POST #87 VIATest: T2 $3FFF one-shot = 1 IRQ
    sim.via_write(14, 0x7F);
    sim.via_write(13, 0x7F);
    sim.via_write(11, 0x00); // ACR: T2 one-shot
    sim.via_write(8, 0xFF);  // T2L-L = $FF
    sim.via_write(9, 0x3F);  // T2C-H = $3F
    sim.via_write(14, 0xA0); // Enable T2 IRQ
    int t2_irqs = 0;
    // Wait 2.5x T2 period (~40,960 E-clocks * ~51 clk_40 = ~2.1M cycles)
    uint64_t t2_start = sim.cyc;
    while ((sim.cyc - t2_start) < 2200000ULL) {
        if (sim.dut->via1_irq) {
            t2_irqs++;
            (void)sim.via_read(8); // Clear T2 IFR
        } else {
            sim.tick();
        }
    }
    check(t2_irqs == 1, "POST #87 VIATest T2 one-shot fires exactly 1 IRQ");
    sim.via_write(14, 0x7F);
    sim.via_write(13, 0x7F);

    // 6. 343-0042-B RTC Seconds & Factory XPRAM Defaults
    // Expected seconds: 0x67000000 + 0x7C25B080 + 1 (from the 1 ce_1hz pulse above) = 0xE325B081
    uint32_t sec = 0;
    sec |= (uint32_t)sim.rtc_read_1byte(0x81) << 0;
    sec |= (uint32_t)sim.rtc_read_1byte(0x95) << 8;  // bit 4 = 1 don't-care check!
    sec |= (uint32_t)sim.rtc_read_1byte(0x89) << 16;
    sec |= (uint32_t)sim.rtc_read_1byte(0x9D) << 24; // bit 4 = 1 don't-care check!
    std::printf("  RTC seconds readback = 0x%08X (expected 0xE325B081)\n", sec);
    check(sec == 0xE325B081U, "RTC seconds init from host_timestamp + 0x7C25B080 + 1Hz tick (bit4 don't-care)");

    // Check factory defaults ("NuMc" at $0C..$0F, $A8 at $10, SysParam+$10..+$13 at $08..$0B, $00 at $89)
    check(sim.rtc_read_xpram(0x0C) == 'N' &&
          sim.rtc_read_xpram(0x0D) == 'u' &&
          sim.rtc_read_xpram(0x0E) == 'M' &&
          sim.rtc_read_xpram(0x0F) == 'c', "RTC factory XPRAM $0C..$0F == 'NuMc'");
    check(sim.rtc_read_xpram(0x10) == 0xA8, "RTC factory XPRAM $10 == $A8");
    check(sim.rtc_read_xpram(0x08) == 0x17 && sim.rtc_read_1byte(0xA1) == 0x17,
          "RTC factory SPVolCtl ($08 / legacy $10) == $17");
    check(sim.rtc_read_xpram(0x09) == 0x88 && sim.rtc_read_1byte(0xA5) == 0x88,
          "RTC factory SPClikCaret ($09 / legacy $11) == $88");
    check(sim.rtc_read_xpram(0x0A) == 0x00 && sim.rtc_read_1byte(0xA9) == 0x00,
          "RTC factory SPMisc1 ($0A / legacy $12) == $00");
    check(sim.rtc_read_xpram(0x0B) == 0x4C && sim.rtc_read_1byte(0xAD) == 0x4C,
          "RTC factory SPMisc2 ($0B / legacy $13) == $4C");
    check(sim.rtc_read_xpram(0x20) == 0x00 && sim.rtc_read_xpram(0x21) == 0x00 &&
          sim.rtc_read_xpram(0x23) == 0x00, "RTC factory XPRAM $20..$23 cleared to $00");
    check(sim.rtc_read_xpram(0x77) == 0x01, "RTC factory XPRAM $77 == $01 (osDefault Mac OS)");
    check(sim.rtc_read_xpram(0x89) == 0x00, "RTC factory XPRAM $89 == $00 (Enhanced IOP)");
    check(sim.dut->nvram_dirty == 0, "RTC nvram_dirty == 0 before writes");

    // 7. Write Protect ($35): default WP=1 blocks writes
    sim.rtc_write_xpram(0x08, 0x5A);
    check(sim.rtc_read_xpram(0x08) == 0x17, "RTC WP=1 blocks XPRAM write");
    sim.rtc_write_1byte(0x01, 0x11);
    check(sim.rtc_read_1byte(0x81) == 0x81, "RTC WP=1 blocks seconds write");

    // Disable WP ($35 <- $00), test seconds write + test_reg ($31) fast tick
    sim.rtc_write_1byte(0x35, 0x00);
    sim.rtc_write_1byte(0x11, 0x42); // bit 4 = 1 don't-care write to sec[0]
    check(sim.rtc_read_1byte(0x81) == 0x42, "RTC WP=0 allows seconds write (bit4 don't-care)");

    // Test register ($31) fast tick on ce_32k768
    sim.rtc_write_1byte(0x31, 0x40);
    sim.dut->ce_32k768 = 1;
    sim.tick();
    sim.tick();
    sim.dut->ce_32k768 = 0;
    sim.tick();
    check(sim.rtc_read_1byte(0x81) == 0x44, "RTC test_reg[7:6]!=0 increments seconds on ce_32k768");
    sim.rtc_write_1byte(0x31, 0x00);

    // 8. Legacy PRAM aliasing:
    //    z010_aa01 ($21/$25/$29/$2D W, $A1/$A5/$A9/$AD R) -> XPRAM $08..$0B
    //    z1aa_aa01 ($41..$7D W, $C1..$FD R)               -> XPRAM $10..$1F
    sim.rtc_write_1byte(0x25, 0xB7); // Legacy $11 -> XPRAM $09
    check(sim.rtc_read_xpram(0x09) == 0xB7, "RTC legacy $11 write aliases XPRAM $09");
    check(sim.rtc_read_1byte(0xA5) == 0xB7, "RTC legacy $11 readback matches");

    sim.rtc_write_1byte(0x49, 0x3C); // Legacy $02 -> XPRAM $12
    check(sim.rtc_read_xpram(0x12) == 0x3C, "RTC legacy $02 write aliases XPRAM $12");
    check(sim.rtc_read_1byte(0xC9) == 0x3C, "RTC legacy $02 readback matches");
    check(sim.dut->nvram_dirty == 1, "RTC nvram_dirty == 1 after PRAM write");

    // Verify nvram_dirty_clr handshake clears nvram_dirty and subsequent write re-arms it
    sim.dut->nvram_dirty_clr = 1;
    sim.tick();
    sim.dut->nvram_dirty_clr = 0;
    sim.tick();
    check(sim.dut->nvram_dirty == 0, "RTC nvram_dirty_clr clears nvram_dirty");
    sim.rtc_write_1byte(0x49, 0x3D);
    check(sim.dut->nvram_dirty == 1, "RTC nvram_dirty re-arms after clear");
    sim.rtc_write_1byte(0x49, 0x3C);

    // 9. POST #8A PramTest: all 256 XPRAM bytes via extended commands + nvram_ext readback
    bool xpram_ok = true;
    for (int a = 0; a < 256; a++) {
        uint8_t pat = (uint8_t)((a * 37) ^ 0xA5);
        sim.rtc_write_xpram((uint8_t)a, pat);
    }
    for (int a = 0; a < 256; a++) {
        uint8_t pat = (uint8_t)((a * 37) ^ 0xA5);
        uint8_t got = sim.rtc_read_xpram((uint8_t)a);
        sim.dut->nvram_ext_addr = (uint8_t)a;
        sim.tick();
        uint8_t ext = sim.dut->nvram_ext_rdata;
        if (got != pat || ext != pat) {
            xpram_ok = false;
            std::printf("  XPRAM mismatch @ 0x%02X: exp 0x%02X got 0x%02X ext 0x%02X\n", a, pat, got, ext);
            break;
        }
    }
    check(xpram_ok, "POST #8A PramTest: all 256 XPRAM bytes RTC + nvram_ext match");

    // Re-enable WP ($35 <- $80) and confirm writes blocked again
    sim.rtc_write_1byte(0x35, 0x80);
    sim.rtc_write_xpram(0x55, 0x00);
    check(sim.rtc_read_xpram(0x55) == (uint8_t)((0x55 * 37) ^ 0xA5), "RTC WP=1 re-enabled blocks write");

    // 10. Legacy NVRAM save self-heal on nvram_ext_we (zeroed $08/$09 + misplaced $20..$23)
    sim.dut->nvram_dirty_clr = 1;
    sim.tick();
    sim.dut->nvram_dirty_clr = 0;
    sim.tick();
    auto ext_load = [&](uint8_t addr, uint8_t val) {
        sim.dut->nvram_ext_addr  = addr;
        sim.dut->nvram_ext_wdata = val;
        sim.dut->nvram_ext_we    = 1;
        sim.tick();
        sim.dut->nvram_ext_we    = 0;
        sim.tick();
    };
    ext_load(0x00, 0x00);
    ext_load(0x08, 0x00);
    ext_load(0x09, 0x00);
    ext_load(0x0A, 0x00);
    ext_load(0x0B, 0x80);
    ext_load(0x20, 0x13);
    ext_load(0x21, 0x88);
    ext_load(0x22, 0x00);
    ext_load(0x23, 0x4C);
    check(sim.rtc_read_xpram(0x08) == 0x17 &&
          sim.rtc_read_xpram(0x09) == 0x88 &&
          sim.rtc_read_xpram(0x0B) == 0xCC &&
          sim.rtc_read_xpram(0x20) == 0x00 &&
          sim.rtc_read_xpram(0x21) == 0x00 &&
          sim.rtc_read_xpram(0x23) == 0x00 &&
          sim.dut->nvram_dirty == 1,
          "Legacy NVRAM load heals zeroed SPVolCtl/SPClikCaret/SPMisc2 and clears $20..$23");
    ext_load(0x00, 0x00);
    ext_load(0x08, 0x25);
    ext_load(0x09, 0xCC);
    ext_load(0x0B, 0x84);
    check(sim.rtc_read_xpram(0x08) == 0x25 &&
          sim.rtc_read_xpram(0x09) == 0xCC &&
          sim.rtc_read_xpram(0x0B) == 0x84,
          "Valid NVRAM load preserves customized SPVolCtl/SPClikCaret/SPMisc2");

    // 11. Live host_timestamp[32] toggle after cold_reset loads MiSTer wall-clock time
    sim.reset_all(0ULL);
    uint32_t sec_def = ((uint32_t)sim.rtc_read_1byte(0x81) << 0)  |
                       ((uint32_t)sim.rtc_read_1byte(0x85) << 8)  |
                       ((uint32_t)sim.rtc_read_1byte(0x89) << 16) |
                       ((uint32_t)sim.rtc_read_1byte(0x8D) << 24);
    check(sec_def == 0xA0000000U, "RTC cold_reset with host_timestamp==0 starts at 0xA0000000");
    sim.dut->host_timestamp = (1ULL << 32) | 0x67701234ULL;
    sim.tick();
    sim.tick();
    uint32_t sec_live = ((uint32_t)sim.rtc_read_1byte(0x81) << 0)  |
                        ((uint32_t)sim.rtc_read_1byte(0x85) << 8)  |
                        ((uint32_t)sim.rtc_read_1byte(0x89) << 16) |
                        ((uint32_t)sim.rtc_read_1byte(0x8D) << 24);
    check(sec_live == (0x67701234U + 0x7C25B080U),
          "RTC updates seconds when host_timestamp[32] toggles post-reset");
}

static void test_scc(Sim& sim) {
    std::printf("--- Z8530 SCC Wrapper Tests ---\n");
    sim.reset_all();

    // Force hardware reset via WR9 = $C0
    sim.scc_wr_reg(true, 9, 0xC0);
    for (int i = 0; i < 16; i++) sim.tick();

    // 1. POST #84 SCCRegTest: walking 0..255 on WR2, WR12, WR13, WR15
    bool reg_ok = true;
    for (int v = 0; v < 256; v++) {
        sim.scc_wr_reg(true, 2, (uint8_t)v);
        if (sim.scc_rd_reg(true, 2) != (uint8_t)v) { reg_ok = false; break; }

        sim.scc_wr_reg(true, 12, (uint8_t)v);
        if (sim.scc_rd_reg(true, 12) != (uint8_t)v) { reg_ok = false; break; }

        sim.scc_wr_reg(true, 13, (uint8_t)v);
        if (sim.scc_rd_reg(true, 13) != (uint8_t)v) { reg_ok = false; break; }

        sim.scc_wr_reg(true, 15, (uint8_t)v);
        if (sim.scc_rd_reg(true, 15) != (uint8_t)(v & 0xFA)) { reg_ok = false; break; }

        sim.scc_wr_reg(false, 12, (uint8_t)v);
        if (sim.scc_rd_reg(false, 12) != (uint8_t)v) { reg_ok = false; break; }

        sim.scc_wr_reg(false, 13, (uint8_t)v);
        if (sim.scc_rd_reg(false, 13) != (uint8_t)v) { reg_ok = false; break; }

        sim.scc_wr_reg(false, 15, (uint8_t)v);
        if (sim.scc_rd_reg(false, 15) != (uint8_t)(v & 0xFA)) { reg_ok = false; break; }
    }
    check(reg_ok, "POST #84 SCCRegTest: WR2/WR12/WR13/WR15 (RR15 & $FA) walking 0..255 Ch A & B");

    // 2. POST #85 SCCLoopTest: Local Loopback (WR14[4]=1) on both Channel A and Channel B
    for (int ch = 0; ch < 2; ch++) {
        bool ch_a = (ch == 0);
        uint8_t data_addr = ch_a ? 3 : 2;
        sim.scc_wr_reg(ch_a, 9, ch_a ? 0x80 : 0x40); // Channel Reset
        for (int i = 0; i < 16; i++) sim.tick();

        sim.scc_wr_reg(ch_a, 4, 0x44);  // x16 clock, 1 stop bit, no parity
        sim.scc_wr_reg(ch_a, 3, 0xC1);  // RX 8-bit, RX enable
        sim.scc_wr_reg(ch_a, 5, 0x68);  // TX 8-bit, TX enable
        sim.scc_wr_reg(ch_a, 11, 0x50); // RX/TX clock from BRG
        sim.scc_wr_reg(ch_a, 12, 0x02); // Fast BRG TC = 2
        sim.scc_wr_reg(ch_a, 13, 0x00);
        sim.scc_wr_reg(ch_a, 14, 0x13); // Local Loopback (bit4) + BRG=PCLK (bit1) + BRG En (bit0)

        const uint8_t pat[6] = {0x55, 0xAA, 0x12, 0x34, 0xFF, 0x00};
        bool loop_ok = true;
        for (int i = 0; i < 6; i++) {
            sim.scc_write(data_addr, pat[i]);
            int guard = 0;
            while ((sim.scc_rd_reg(ch_a, 0) & 0x01) == 0 && guard < 20000) {
                for (int k = 0; k < 16; k++) sim.tick();
                guard++;
            }
            uint8_t rx = sim.scc_read(data_addr);
            uint8_t rr1 = sim.scc_rd_reg(ch_a, 1);
            if (rx != pat[i] || (rr1 & 0x70) != 0) {
                loop_ok = false;
                std::printf("  SCC Ch %c loop mismatch[%d]: exp 0x%02X got 0x%02X RR1=0x%02X\n",
                            ch_a ? 'A' : 'B', i, pat[i], rx, rr1);
                break;
            }
        }
        check(loop_ok, ch_a ? "POST #85 SCCLoopTest Ch A local loopback" : "POST #85 SCCLoopTest Ch B local loopback");
    }

    // 3. POST #86 SCCTimerTest: BRG Zero-Count IE (WR15[1]) + Ext IE (WR1[0]) + MIE (WR9[3])
    for (int ch = 0; ch < 2; ch++) {
        bool ch_a = (ch == 0);
        sim.scc_wr_reg(true, 9, 0xC0); // Force HW reset
        for (int i = 0; i < 16; i++) sim.tick();

        sim.scc_wr_reg(ch_a, 12, 0x0A); // TC = 10
        sim.scc_wr_reg(ch_a, 13, 0x00);
        sim.scc_wr_reg(ch_a, 15, 0x02); // Zero-Count IE
        sim.scc_wr_reg(ch_a, 1, 0x01);  // Ext/Status IE
        sim.scc_wr_reg(ch_a, 0, 0x10);  // Reset Ext/Status
        sim.scc_wr_reg(true, 9, 0x08);  // MIE
        check(sim.dut->scc_irq == 0, ch_a ? "SCCTimerTest Ch A IRQ=0 before BRG enable" : "SCCTimerTest Ch B IRQ=0 before BRG enable");

        sim.scc_wr_reg(ch_a, 14, 0x03); // BRG=PCLK + BRG En
        int guard = 0;
        while (!sim.dut->scc_irq && guard < 2000) {
            sim.tick();
            guard++;
        }
        check(sim.dut->scc_irq == 1, ch_a ? "POST #86 SCCTimerTest Ch A BRG zero-count asserts scc_irq"
                                          : "POST #86 SCCTimerTest Ch B BRG zero-count asserts scc_irq");
        sim.scc_wr_reg(ch_a, 0, 0x10); // Reset Ext/Status
        sim.tick();
        check(sim.dut->scc_irq == 0, ch_a ? "SCCTimerTest Ch A WR0=$10 clears scc_irq"
                                          : "SCCTimerTest Ch B WR0=$10 clears scc_irq");
    }

    // 4. WREQ DMA request vs CPU Wait checks (WR1[7:5]) & SDLC Tx Underrun/EOM (RR0[6])
    sim.scc_wr_reg(true, 9, 0xC0);
    for (int i = 0; i < 16; i++) sim.tick();
    check(sim.dut->scc_wreq_a == 0 && sim.dut->scc_wreq_b == 0, "SCC WREQ idle=0 after reset");
    sim.scc_wr_reg(true, 1, 0x80);  // Ch A Wait mode (WR1[6]=0): idle when bus inactive
    sim.tick();
    check(sim.dut->scc_wreq_a == 0, "SCC WREQ Ch A stays 0 in Wait mode (WR1=$80) when CS inactive");
    sim.scc_wr_reg(true, 1, 0xC0);  // Ch A DMA Request mode on TX empty (WR1[7:6]=11, WR1[5]=0)
    sim.scc_wr_reg(false, 1, 0xE0); // Ch B DMA Request mode on RX avail (WR1[7:5]=111)
    sim.tick();
    check(sim.dut->scc_wreq_a == 1, "SCC WREQ Ch A asserts when WR1=$C0 (DMA req TX empty)");
    check(sim.dut->scc_wreq_b == 0, "SCC WREQ Ch B stays 0 when WR1=$E0 (DMA req RX empty)");

    // SDLC Tx Underrun/EOM latch (RR0[6]): set on reset, cleared by WR0=$C0, set on sync TX underrun
    sim.scc_wr_reg(false, 4, 0x20);  // Ch B x1 SDLC mode (WR4[3:2]=00)
    sim.scc_wr_reg(false, 12, 0x01); // fast BRG
    sim.scc_wr_reg(false, 13, 0x00);
    sim.scc_wr_reg(false, 11, 0x50); // TX/RX clock = BRG
    sim.scc_wr_reg(false, 14, 0x01); // enable BRG
    sim.scc_wr_reg(false, 5, 0x6B);  // TX 8-bit, TxEnable=1, RTS=1, TxCRC=1
    check((sim.scc_rd_reg(false, 0) & 0x40) != 0, "SDLC RR0[6] Tx Underrun/EOM set after reset");
    sim.scc_write(2, 0x81);
    sim.scc_wr_reg(false, 0, 0xC0);  // Reset Tx Underrun/EOM latch
    check((sim.scc_rd_reg(false, 0) & 0x40) == 0, "SDLC RR0[6] cleared by WR0=$C0 while TX active");
    for (int i = 0; i < 1200; i++) sim.tick();
    check((sim.scc_rd_reg(false, 0) & 0x40) != 0, "SDLC RR0[6] sets on TX underrun after last byte shifts out");
}

static void test_asc(Sim& sim) {
    std::printf("--- Apple ASC (344S0063) Tests ---\n");
    sim.reset_all();
    sim.dut->asc_mute_override = 1;
    sim.dut->asc_mute_val = 0;

    // 1. POST #89 TestASC register checks
    sim.asc_write(0x800, 0xFF);
    check(sim.asc_read(0x800) == 0x00, "POST #89 TestASC: $800 ascVersion == $00 (RO)");

    sim.asc_write(0x801, 0xFF);
    check(sim.asc_read(0x801) == 0x03, "POST #89 TestASC: $801 ascMode masks [1:0]");
    sim.asc_write(0x801, 0x00);

    sim.asc_write(0x802, 0x7F);
    check(sim.asc_read(0x802) == 0x1F, "POST #89 TestASC: $802 ascChipControl latches [4:0]");

    sim.asc_write(0x803, 0xFF);
    check(sim.asc_read(0x803) == 0x83, "POST #89 TestASC: $803 ascFifoControl latches [7] and [1:0]");
    sim.asc_write(0x803, 0x00);

    // $804 ascFifoInt: write 0,1,2,4,8,0 -> readback matches and clears to 0
    const uint8_t int_pats[6] = {0, 1, 2, 4, 8, 0};
    bool int_ok = true;
    for (int i = 0; i < 6; i++) {
        sim.asc_write(0x804, int_pats[i]);
        if ((sim.dut->asc_irq != 0) != (int_pats[i] != 0)) int_ok = false;
        uint8_t r1 = sim.asc_read(0x804);
        uint8_t r2 = sim.asc_read(0x804);
        if (r1 != int_pats[i] || r2 != 0x00 || sim.dut->asc_irq != 0) int_ok = false;
    }
    check(int_ok, "POST #89 TestASC: $804 ascFifoInt R/W 0,1,2,4,8,0 + read-clears + asc_irq");

    sim.asc_write(0x805, 0xFF);
    check(sim.asc_read(0x805) == 0x8F, "POST #89 TestASC: $805 ascWaveOneShot mask $8F");

    sim.asc_write(0x806, 0x1C);
    check((sim.asc_read(0x806) & 0x1C) == 0x00, "POST #89 TestASC: $806 ascVolControl bits [4:0] read 0");
    sim.asc_write(0x806, 0xE0);
    check(sim.asc_read(0x806) == 0xE0, "POST #89 TestASC: $806 ascVolControl bits [7:5] latch");

    sim.asc_write(0x807, 0xFF);
    check(sim.asc_read(0x807) == 0x03, "POST #89 TestASC: $807 ascClockRate masks [1:0]");
    sim.asc_write(0x807, 0x00);

    // Phase/Inc registers $810..$82F and scratch $80A..$80F, mask $830..$837
    bool aux_ok = true;
    for (uint16_t a = 0x80A; a <= 0x80F; a++) sim.asc_write(a, (uint8_t)(a ^ 0x5A));
    for (uint16_t a = 0x80A; a <= 0x80F; a++) if (sim.asc_read(a) != (uint8_t)(a ^ 0x5A)) aux_ok = false;
    for (uint16_t a = 0x810; a <= 0x82F; a++) sim.asc_write(a, (uint8_t)(a ^ 0x33));
    for (uint16_t a = 0x810; a <= 0x82F; a++) if (sim.asc_read(a) != (uint8_t)(a ^ 0x33)) aux_ok = false;
    for (uint16_t a = 0x830; a <= 0x837; a++) sim.asc_write(a, (uint8_t)(a ^ 0xC3));
    for (uint16_t a = 0x830; a <= 0x837; a++) if (sim.asc_read(a) != (uint8_t)(a ^ 0xC3)) aux_ok = false;
    check(aux_ok, "POST #89 TestASC: $80A..$80F, $810..$82F, $830..$837 R/W");

    // 2. 2 KB M10K SRAM test ($000..$7FF) in Mode 0
    bool ram_ok = true;
    for (uint16_t a = 0; a < 2048; a++) sim.asc_write(a, (uint8_t)((a * 13 + 7) & 0xFF));
    for (uint16_t a = 0; a < 2048; a++) {
        if (sim.asc_read(a) != (uint8_t)((a * 13 + 7) & 0xFF)) {
            ram_ok = false;
            break;
        }
    }
    check(ram_ok, "ASC 2 KB M10K buffer full R/W ($000..$7FF)");

    // 3. BootBeep 4-voice wavetable synthesis (Mode 2)
    sim.asc_write(0x801, 0x00); // Mode 0 while loading wavetables
    sim.asc_write(0x805, 0x00); // Continuous (no one-shot)
    for (int v = 0; v < 4; v++) {
        for (int s = 0; s < 512; s++) {
            uint8_t val = (s < 256) ? 0xE0 : 0x20; // Square wave centered on $80
            sim.asc_write((uint16_t)(v * 512 + s), val);
        }
        // Phase = 0, Inc = 0x0010_0000 (16.0 samples per tick -> 32 ticks/cycle)
        uint16_t base = (uint16_t)(0x810 + v * 8);
        sim.asc_write(base + 0, 0x00); sim.asc_write(base + 1, 0x00);
        sim.asc_write(base + 2, 0x00); sim.asc_write(base + 3, 0x00);
        sim.asc_write(base + 4, 0x00); sim.asc_write(base + 5, 0x10);
        sim.asc_write(base + 6, 0x00); sim.asc_write(base + 7, 0x00);
    }
    sim.asc_write(0x806, 0xE0); // Volume = 7
    sim.asc_write(0x807, 0x00); // 22.2545 kHz
    sim.asc_write(0x801, 0x02); // Mode 2 (Wavetable)

    int16_t min_l = 32767, max_l = -32768;
    for (int step = 0; step < 64; step++) {
        sim.dut->ce_asc_22k25 = 1;
        sim.tick();
        sim.dut->ce_asc_22k25 = 0;
        for (int k = 0; k < 8; k++) sim.tick();
        sim.dut->ce_audio_48k = 1;
        sim.tick();
        sim.dut->ce_audio_48k = 0;
        sim.tick();
        int16_t l = (int16_t)sim.dut->audio_l;
        if (l < min_l) min_l = l;
        if (l > max_l) max_l = l;
    }
    std::printf("  BootBeep Wavetable range: min=%d max=%d\n", min_l, max_l);
    check(max_l > 10000 && min_l < -10000, "ASC BootBeep 4-voice wavetable generates full-swing bipolar PCM");

    // Verify snd_mute silences output
    sim.dut->asc_mute_val = 1;
    for (int i = 0; i < 24; i++) {
        sim.dut->ce_audio_48k = 1;
        sim.tick();
        sim.dut->ce_audio_48k = 0;
        sim.tick();
    }
    check(std::abs((int16_t)sim.dut->audio_l) < 16, "ASC snd_mute=1 silences PCM output");
    sim.dut->asc_mute_val = 0;

    // 4. Stereo FIFO Mode (Mode 1) + Full & Half-Full IRQs
    sim.asc_write(0x801, 0x00);
    sim.asc_write(0x803, 0x80); // Hold FIFO reset
    sim.asc_write(0x803, 0x00); // Release FIFO reset
    (void)sim.asc_read(0x804);  // Clear any pending IRQ
    sim.asc_write(0x802, 0x02); // Stereo
    sim.asc_write(0x806, 0xE0); // Volume 7
    sim.asc_write(0x801, 0x01); // Mode 1 (FIFO)

    // Push 1024 bytes to Ch A ($000, +96 = 0xE0) and Ch B ($400, -96 = 0x20)
    for (int i = 0; i < 1024; i++) {
        sim.asc_write(0x000, 0xE0);
        sim.asc_write(0x400, 0x20);
    }
    check(sim.dut->asc_irq == 1, "ASC Stereo FIFO Full asserts asc_irq");
    uint8_t full_stat = sim.asc_read(0x804);
    check((full_stat & 0x0A) == 0x0A, "ASC Stereo FIFO Full sets $804 bits 1 & 3 (Ch A & B Full)");
    check(sim.dut->asc_irq == 0, "ASC reading $804 clears Full IRQ");

    // Drain 512 samples -> should cross 512 and assert Half-Full (bits 0 & 2) + stereo separation
    for (int i = 0; i < 512; i++) {
        sim.dut->ce_asc_22k25 = 1;
        sim.tick();
        sim.dut->ce_asc_22k25 = 0;
        for (int k = 0; k < 4; k++) sim.tick();
        if (i >= 500) {
            sim.dut->ce_audio_48k = 1;
            sim.tick();
            sim.dut->ce_audio_48k = 0;
            sim.tick();
        }
    }
    int16_t st_l = (int16_t)sim.dut->audio_l;
    int16_t st_r = (int16_t)sim.dut->audio_r;
    std::printf("  Stereo FIFO PCM: L=%d R=%d\n", st_l, st_r);
    check(st_l > 10000 && st_r < -10000, "ASC Stereo FIFO separates Left (+)/Right (-) channels");
    check(sim.dut->asc_irq == 1, "ASC Stereo FIFO Half-Full asserts asc_irq at 512");
    uint8_t half_stat = sim.asc_read(0x804);
    check((half_stat & 0x05) == 0x05, "ASC Stereo FIFO Half-Full sets $804 bits 0 & 2");

    // 5. 344S0063 ROM BootBeep unsigned $01..$3F wavetable ($20 center, vol_ctrl=2)
    sim.asc_write(0x801, 0x00);
    sim.asc_write(0x802, 0x00); // Mono
    sim.asc_write(0x805, 0x00);
    for (uint16_t a = 0x830; a <= 0x837; a++) sim.asc_write(a, 0xFE);
    for (int v = 0; v < 4; v++) {
        for (int s = 0; s < 512; s++) {
            uint8_t val = (s < 256) ? 0x3F : 0x01; // ROM BootBeep unsigned range [$01..$3F]
            sim.asc_write((uint16_t)(v * 512 + s), val);
        }
        uint16_t base = (uint16_t)(0x810 + v * 8);
        sim.asc_write(base + 0, 0x00); sim.asc_write(base + 1, 0x00);
        sim.asc_write(base + 2, 0x00); sim.asc_write(base + 3, 0x00);
        sim.asc_write(base + 4, 0x00); sim.asc_write(base + 5, 0x10);
        sim.asc_write(base + 6, 0x00); sim.asc_write(base + 7, 0x00);
    }
    sim.asc_write(0x806, 0x40); // vol_ctrl = 2 (ROM BootBeep chord table $0204)
    sim.asc_write(0x801, 0x02);

    int16_t bb_min = 32767, bb_max = -32768;
    for (int step = 0; step < 64; step++) {
        sim.dut->ce_asc_22k25 = 1;
        sim.tick();
        sim.dut->ce_asc_22k25 = 0;
        for (int k = 0; k < 8; k++) sim.tick();
        for (int r = 0; r < 3; r++) {
            sim.dut->ce_audio_48k = 1;
            sim.tick();
            sim.dut->ce_audio_48k = 0;
            sim.tick();
        }
        int16_t l = (int16_t)sim.dut->audio_l;
        if (l < bb_min) bb_min = l;
        if (l > bb_max) bb_max = l;
    }
    std::printf("  344S0063 ROM BootBeep ($01..$3F, vol=2) range: min=%d max=%d\n", bb_min, bb_max);
    check(bb_max > 11000 && bb_min < -11000, "ASC 344S0063 $01..$3F BootBeep at vol=2 drives strong bipolar AC swing");

    // 6. 344S0063 .Sound stereo wavetable ($802=2, $831/$833=0 mask out voices 1 & 3)
    sim.asc_write(0x801, 0x00);
    sim.asc_write(0x802, 0x02); // Stereo wavetable
    sim.asc_write(0x830, 0xFE); sim.asc_write(0x831, 0x00);
    sim.asc_write(0x832, 0xFE); sim.asc_write(0x833, 0x00);
    for (int s = 0; s < 512; s++) {
        sim.asc_write((uint16_t)(0 * 512 + s), (s < 256) ? 0x78 : 0x08); // Voice 0 ($40 +/- $38)
        sim.asc_write((uint16_t)(1 * 512 + s), 0x3F);                    // Stale Voice 1 (masked)
        sim.asc_write((uint16_t)(2 * 512 + s), (s < 256) ? 0x08 : 0x78); // Voice 2 inverted
        sim.asc_write((uint16_t)(3 * 512 + s), 0x3F);                    // Stale Voice 3 (masked)
    }
    for (int v = 0; v < 4; v++) {
        uint16_t base = (uint16_t)(0x810 + v * 8);
        sim.asc_write(base + 0, 0x00); sim.asc_write(base + 1, 0x00);
        sim.asc_write(base + 2, 0x00); sim.asc_write(base + 3, 0x00);
    }
    sim.asc_write(0x806, 0xE0); // vol_ctrl = 7
    sim.asc_write(0x801, 0x02);
    for (int step = 0; step < 8; step++) {
        sim.dut->ce_asc_22k25 = 1;
        sim.tick();
        sim.dut->ce_asc_22k25 = 0;
        for (int k = 0; k < 8; k++) sim.tick();
        for (int r = 0; r < 3; r++) {
            sim.dut->ce_audio_48k = 1;
            sim.tick();
            sim.dut->ce_audio_48k = 0;
            sim.tick();
        }
    }
    std::printf("  344S0063 .Sound stereo wavetable: L=%d R=%d\n",
                (int16_t)sim.dut->audio_l, (int16_t)sim.dut->audio_r);
    check((int16_t)sim.dut->audio_l > 10000 && (int16_t)sim.dut->audio_r < -10000,
          "ASC 344S0063 stereo wavetable masks $831/$833=0 and separates L/R");

    // 7. 9.15 fixed-point wavetable phase indexing (phase[23:15]) & one-shot stop at phase[24]
    sim.asc_write(0x801, 0x00);
    sim.asc_write(0x805, 0x01); // Voice 0 one-shot enabled
    // Phase = 0, Inc = 0x0000_8000 (1.0 sample/tick in 9.15 format -> 512 ticks to reach phase[24]=1)
    sim.asc_write(0x810, 0x00); sim.asc_write(0x811, 0x00);
    sim.asc_write(0x812, 0x00); sim.asc_write(0x813, 0x00);
    sim.asc_write(0x814, 0x00); sim.asc_write(0x815, 0x00);
    sim.asc_write(0x816, 0x80); sim.asc_write(0x817, 0x00);
    sim.asc_write(0x801, 0x02);
    for (int step = 0; step < 520; step++) {
        sim.dut->ce_asc_22k25 = 1;
        sim.tick();
        sim.dut->ce_asc_22k25 = 0;
        for (int k = 0; k < 8; k++) sim.tick();
    }
    uint32_t ph0 = ((uint32_t)sim.asc_read(0x810) << 24) |
                   ((uint32_t)sim.asc_read(0x811) << 16) |
                   ((uint32_t)sim.asc_read(0x812) << 8)  |
                   ((uint32_t)sim.asc_read(0x813) << 0);
    check(ph0 == 0x01000000U, "ASC 9.15 wavetable inc=0x8000 one-shot stops at phase=0x01000000 (512 samples)");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Sim sim;

    test_via1_and_rtc(sim);
    test_scc(sim);
    test_asc(sim);

    std::printf("\n=== IO SMOKE SUMMARY: %d passed, %d failed ===\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
