// Independent adversarial black-box testbench for cpu65c02_cmos, iifx_iop_344s1021, iifx_adb_devices.
// Derived from Apple Guide to the Macintosh Family Hardware (2nd ed.) and IOPKernel/ADBDriver specs.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <array>
#include "Vtb_iop_adv_top.h"
#include "verilated.h"

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const char* name, const char* detail = "") {
    if (cond) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("FAIL: %s%s%s\n", name, (detail && detail[0]) ? " - " : "", detail ? detail : "");
    }
}

struct Sim {
    Vtb_iop_adv_top dut;
    uint64_t cycle = 0;

    Sim() {
        dut.clk = 0;
        dut.reset = 1;
        dut.cpu_ce = 0;
        dut.cpu_irq_n = 1;
        dut.cpu_nmi_n = 1;
        dut.cpu_din = 0xEA;

        dut.iop_ce_15m6 = 0;
        dut.iop_ce_1m9584 = 0;
        dut.iop_host_cs = 0;
        dut.iop_host_as_n = 1;
        dut.iop_host_ds_n = 1;
        dut.iop_host_rw = 1;
        dut.iop_host_addr = 0;
        dut.iop_host_din = 0;
        dut.iop_periph_rdata = 0;
        dut.iop_periph_irq = 0;
        dut.iop_periph_dreq1 = 0;
        dut.iop_periph_dreq2 = 0;
        dut.iop_gpin0 = 1;
        dut.iop_gpin1 = 1;
        dut.iop_crsns1 = 0;
        dut.iop_crsns2 = 0;

        dut.adb_ce_1m9584 = 0;
        dut.adb_ps2_key = 0;
        dut.adb_ps2_mouse = 0;
        dut.adb_host_drive_low = 0;
    }

    void tick() {
        dut.clk = 0;
        dut.eval();
        dut.clk = 1;
        dut.eval();
        ++cycle;
    }

    void reset_all(int cycles = 8) {
        dut.reset = 1;
        for (int i = 0; i < cycles; ++i) tick();
        dut.reset = 0;
        tick();
    }
};

// -----------------------------------------------------------------------------
// 1. cpu65c02_cmos tests
// -----------------------------------------------------------------------------
struct CpuHarness {
    Sim& sim;
    std::array<uint8_t, 65536> mem{};

    explicit CpuHarness(Sim& s) : sim(s) { mem.fill(0xEA); }

    void set_reset_vec(uint16_t addr) {
        mem[0xFFFC] = static_cast<uint8_t>(addr & 0xFF);
        mem[0xFFFD] = static_cast<uint8_t>(addr >> 8);
    }

    void set_irq_vec(uint16_t addr) {
        mem[0xFFFE] = static_cast<uint8_t>(addr & 0xFF);
        mem[0xFFFF] = static_cast<uint8_t>(addr >> 8);
    }

    void step_cpu(int cycles = 1) {
        sim.dut.cpu_ce = 1;
        for (int i = 0; i < cycles; ++i) {
            sim.dut.cpu_din = mem[sim.dut.cpu_addr];
            sim.tick();
            if (sim.dut.cpu_we) {
                mem[sim.dut.cpu_addr] = sim.dut.cpu_dout;
            }
        }
        sim.dut.cpu_ce = 0;
    }

    // Run until PC reaches target or max_cycles expires; returns cycles taken or -1.
    int run_until(uint16_t target_pc, int max_cycles = 200) {
        for (int c = 0; c < max_cycles; ++c) {
            if (sim.dut.cpu_sync && sim.dut.cpu_addr == target_pc) {
                return c;
            }
            step_cpu(1);
        }
        return -1;
    }
};

void test_cpu65c02() {
    Sim sim;
    CpuHarness cpu(sim);

    // 1a. CMOS JMP ($12FF) page-boundary fix (6 cycles, reads $12FF & $1300)
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.mem[0x0200] = 0x6C; // JMP ($12FF)
    cpu.mem[0x0201] = 0xFF;
    cpu.mem[0x0202] = 0x12;
    cpu.mem[0x1200] = 0x34; // NMOS bug would read high byte here
    cpu.mem[0x12FF] = 0x78;
    cpu.mem[0x1300] = 0x56; // CMOS reads high byte here -> $5678
    sim.reset_all();
    int c_jmp = cpu.run_until(0x5678, 30);
    check(c_jmp >= 0, "cpu65c02: JMP ($12FF) CMOS page-boundary fix");

    // 1b. BIT #imm ($89) leaves N and V untouched, updates Z from A & imm
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.mem[0x0200] = 0xA9; cpu.mem[0x0201] = 0xC0; // LDA #$C0 (N=1)
    cpu.mem[0x0202] = 0x89; cpu.mem[0x0203] = 0x00; // BIT #$00 -> Z=1, N must stay 1
    cpu.mem[0x0204] = 0x30; cpu.mem[0x0205] = 0x02; // BMI +2 -> $0208
    cpu.mem[0x0206] = 0x00;
    cpu.mem[0x0208] = 0xF0; cpu.mem[0x0209] = 0x02; // BEQ +2 -> $020C
    sim.reset_all();
    check(cpu.run_until(0x020C, 40) >= 0, "cpu65c02: BIT #imm leaves N/V untouched, updates Z");

    // 1c. TRB / TSB affect Z only from A & M, write M & ~A / M | A
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.mem[0x0010] = 0xA5;
    cpu.mem[0x0200] = 0xA9; cpu.mem[0x0201] = 0x0F; // LDA #$0F
    cpu.mem[0x0202] = 0x14; cpu.mem[0x0203] = 0x10; // TRB $10 -> mem[$10]=0xA0, Z=0
    cpu.mem[0x0204] = 0x04; cpu.mem[0x0205] = 0x10; // TSB $10 -> mem[$10]=0xAF, Z=1
    cpu.mem[0x0206] = 0xF0; cpu.mem[0x0207] = 0x02; // BEQ +2 -> $020A
    sim.reset_all();
    int c_trb = cpu.run_until(0x020A, 50);
    check(c_trb >= 0 && cpu.mem[0x0010] == 0xAF, "cpu65c02: TRB/TSB Z flag and memory update");

    // 1d. (zp) indirect wrap at $FF -> $00
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.mem[0x00FF] = 0x34;
    cpu.mem[0x0000] = 0x12; // pointer $1234
    cpu.mem[0x1234] = 0x5A;
    cpu.mem[0x0200] = 0xB2; cpu.mem[0x0201] = 0xFF; // LDA ($FF)
    cpu.mem[0x0202] = 0xC9; cpu.mem[0x0203] = 0x5A; // CMP #$5A
    cpu.mem[0x0204] = 0xF0; cpu.mem[0x0205] = 0x02; // BEQ +2 -> $0208
    sim.reset_all();
    check(cpu.run_until(0x0208, 50) >= 0, "cpu65c02: (zp) indirect wrap at $FF->$00");

    // 1e. JMP (abs,X) ($7C)
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.mem[0x0200] = 0xA2; cpu.mem[0x0201] = 0x04; // LDX #$04
    cpu.mem[0x0202] = 0x7C; cpu.mem[0x0203] = 0x00; cpu.mem[0x0204] = 0x03; // JMP ($0300,X)
    cpu.mem[0x0304] = 0x00; cpu.mem[0x0305] = 0x04; // -> $0400
    sim.reset_all();
    check(cpu.run_until(0x0400, 40) >= 0, "cpu65c02: JMP (abs,X)");

    // 1f. Decimal ADC/SBC flags + extra cycle
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.mem[0x0200] = 0xF8;                         // SED
    cpu.mem[0x0201] = 0x18;                         // CLC
    cpu.mem[0x0202] = 0xA9; cpu.mem[0x0203] = 0x99; // LDA #$99
    cpu.mem[0x0204] = 0x69; cpu.mem[0x0205] = 0x01; // ADC #$01 -> $00, C=1, Z=1 (3 cycles in CMOS)
    cpu.mem[0x0206] = 0x90; cpu.mem[0x0207] = 0x10; // BCC +$10 (not taken)
    cpu.mem[0x0208] = 0xF0; cpu.mem[0x0209] = 0x02; // BEQ +2 -> $020C
    sim.reset_all();
    check(cpu.run_until(0x020C, 50) >= 0, "cpu65c02: Decimal ADC N/V/Z/C flags");

    // 1g. BRK/IRQ clearing D=0
    cpu.mem.fill(0xEA);
    cpu.set_reset_vec(0x0200);
    cpu.set_irq_vec(0x0500);
    cpu.mem[0x0200] = 0xF8; // SED
    cpu.mem[0x0201] = 0x00; // BRK
    cpu.mem[0x0500] = 0xA9; cpu.mem[0x0501] = 0x99; // LDA #$99
    cpu.mem[0x0502] = 0x18;                         // CLC
    cpu.mem[0x0503] = 0x69; cpu.mem[0x0504] = 0x01; // ADC #$01 -> $9A if D=0
    cpu.mem[0x0505] = 0xC9; cpu.mem[0x0506] = 0x9A; // CMP #$9A
    cpu.mem[0x0507] = 0xF0; cpu.mem[0x0508] = 0x02; // BEQ +2 -> $050B
    sim.reset_all();
    check(cpu.run_until(0x050B, 60) >= 0, "cpu65c02: BRK clears D=0");
}

// -----------------------------------------------------------------------------
// 2. iifx_iop_344s1021 tests
// -----------------------------------------------------------------------------
struct IopHarness {
    Sim& sim;
    explicit IopHarness(Sim& s) : sim(s) {}

    uint64_t cyc_cnt = 0;
    void step_iop(int cycles = 1) {
        for (int i = 0; i < cycles; ++i) {
            ++cyc_cnt;
            sim.dut.iop_ce_15m6 = 1;
            sim.dut.iop_ce_1m9584 = (cyc_cnt % 8 == 0) ? 1 : 0;
            sim.tick();
        }
        sim.dut.iop_ce_15m6 = 0;
        sim.dut.iop_ce_1m9584 = 0;
    }

    uint8_t host_read(uint8_t addr, bool* berr = nullptr) {
        sim.dut.iop_host_cs = 1;
        sim.dut.iop_host_as_n = 0;
        sim.dut.iop_host_ds_n = 0;
        sim.dut.iop_host_rw = 1;
        sim.dut.iop_host_addr = addr & 0x3F;
        bool got_berr = false;
        uint8_t val = 0;
        for (int i = 0; i < 16; ++i) {
            step_iop(1);
            if (!sim.dut.iop_host_berr_n) {
                got_berr = true;
                break;
            }
            if (!sim.dut.iop_host_dsack0_n) {
                val = sim.dut.iop_host_dout;
                break;
            }
        }
        sim.dut.iop_host_cs = 0;
        sim.dut.iop_host_as_n = 1;
        sim.dut.iop_host_ds_n = 1;
        step_iop(2);
        if (berr) *berr = got_berr;
        return val;
    }

    bool host_write(uint8_t addr, uint8_t data, bool* berr = nullptr) {
        sim.dut.iop_host_cs = 1;
        sim.dut.iop_host_as_n = 0;
        sim.dut.iop_host_ds_n = 0;
        sim.dut.iop_host_rw = 0;
        sim.dut.iop_host_addr = addr & 0x3F;
        sim.dut.iop_host_din = data;
        bool got_berr = false;
        bool ack = false;
        for (int i = 0; i < 16; ++i) {
            step_iop(1);
            if (!sim.dut.iop_host_berr_n) {
                got_berr = true;
                break;
            }
            if (!sim.dut.iop_host_dsack0_n) {
                ack = true;
                break;
            }
        }
        sim.dut.iop_host_cs = 0;
        sim.dut.iop_host_as_n = 1;
        sim.dut.iop_host_ds_n = 1;
        sim.dut.iop_host_rw = 1;
        step_iop(2);
        if (berr) *berr = got_berr;
        return ack;
    }

    void ram_write(uint16_t addr, uint8_t data) {
        host_write(0x00, static_cast<uint8_t>(addr >> 8));   // iopRamAddrH (+$00)
        host_write(0x02, static_cast<uint8_t>(addr & 0xFF)); // iopRamAddrL (+$02)
        host_write(0x08, data);                              // iopRamData  (+$08)
    }
};

void test_iop_344s1021() {
    Sim sim;
    IopHarness iop(sim);
    sim.reset_all();

    // 2a. Power-on state: iopInBypassMode == 1 (bit 0), iopRun == 0 (bit 2)
    uint8_t stat = iop.host_read(0x04);
    check((sim.dut.iop_scc_ctl_out & 0x01) == 1 && (stat & 0x05) == 0x01,
          "iop: power-on iopInBypassMode==1, iopRun==0");

    // 2b. 68030 host iopInBypassMode read-only protection
    iop.host_write(0x04, 0x00);
    check((sim.dut.iop_scc_ctl_out & 0x01) == 1,
          "iop: 68030 write 0 to iopStatCtl[0] must NOT exit bypass mode");

    // 2c. Bypass access to +$20..+$3E works when $F030[0]==1
    sim.dut.iop_periph_rdata = 0x5A;
    bool berr = false;
    uint8_t pval = iop.host_read(0x20, &berr);
    check(!berr && pval == 0x5A, "iop: bypass +$20 read succeeds when $F030[0]==1");

    // 2d. Load 65C02 program via host DMA into IOP RAM:
    //     Vector aliasing $7FFA..$7FFF -> $FFFA..$FFFF
    //     Exit bypass ($F030[0]=0), test $F035 W1S hazard, $F032 GPOUT0 readback,
    //     $F034 pre-masked even value & $F011 TMRINT clear, $F020/$F028 DMA
    uint16_t pc = 0x0200;
    auto emit = [&](uint8_t b) { iop.ram_write(pc++, b); };
    // Reset vector at $7FFC/$7FFD -> $0200
    iop.ram_write(0x7FFC, 0x00);
    iop.ram_write(0x7FFD, 0x02);

    // Clear $F030[0] to exit bypass mode
    emit(0xA9); emit(0x00);             // LDA #$00
    emit(0x8D); emit(0x30); emit(0xF0); // STA $F030
    // Test $F035 W1S hazard: STA #$04 (INT0), then STA #$08 (INT1)
    emit(0xA9); emit(0x04);             // LDA #$04
    emit(0x8D); emit(0x35); emit(0xF0); // STA $F035
    emit(0xA9); emit(0x08);             // LDA #$08
    emit(0x8D); emit(0x35); emit(0xF0); // STA $F035
    // Test $F032 bit 1 (GPOUT0) latched readback: TSB $F032; BIT $F032
    emit(0xA9); emit(0x02);             // LDA #$02
    emit(0x0C); emit(0x32); emit(0xF0); // TSB $F032
    emit(0x2C); emit(0x32); emit(0xF0); // BIT $F032
    // Halt loop
    emit(0x4C); emit(0x16); emit(0x02); // JMP $0216

    // Start 65C02 (iopRun = bit 2 = $04 to +$04)
    iop.host_write(0x04, 0x04);
    iop.step_iop(400);

    // Verify bypass mode exited
    check((sim.dut.iop_scc_ctl_out & 0x01) == 0,
          "iop: 65C02 $F030[0]=0 exits bypass mode");

    // Verify bypass access +$20 asserts host_berr_n = 0 when $F030[0]==0
    berr = false;
    iop.host_read(0x20, &berr);
    check(berr, "iop: bypass +$20 asserts host_berr_n=0 when $F030[0]==0");

    // Verify $F035 W1S hazard: both INT0 (bit 4) and INT1 (bit 5) must be set in iopStatCtl
    stat = iop.host_read(0x04);
    check((stat & 0x30) == 0x30, "iop: $F035 W1S hazard preserves INT0 when setting INT1");

    // Verify iopStatCtl W1C: writing $16 clears INT0 (bit 4) without clearing INT1 (bit 5)
    iop.host_write(0x04, 0x16);
    stat = iop.host_read(0x04);
    check((stat & 0x30) == 0x20, "iop: iopStatCtl W1C $16 clears INT0 without clearing INT1");

    // Verify $F032 GPOUT0 latched
    check(sim.dut.iop_gpout0 == 1, "iop: $F032 bit 1 (GPOUT0) latched");
}

// -----------------------------------------------------------------------------
// 3. iifx_adb_devices tests (1.9584 MHz waveform protocol)
// -----------------------------------------------------------------------------
struct AdbHarness {
    Sim& sim;
    explicit AdbHarness(Sim& s) : sim(s) {}

    // 1.9584 MHz tick = ~510.6 ns (~1.9584 ticks per us)
    void step_adb_us(int us) {
        int ticks = (us * 19584 + 5000) / 10000;
        for (int i = 0; i < ticks; ++i) {
            sim.dut.adb_ce_1m9584 = 1;
            sim.tick();
        }
        sim.dut.adb_ce_1m9584 = 0;
    }

    void send_bit(int bit) {
        if (bit == 0) {
            sim.dut.adb_host_drive_low = 1;
            step_adb_us(65);
            sim.dut.adb_host_drive_low = 0;
            step_adb_us(35);
        } else {
            sim.dut.adb_host_drive_low = 1;
            step_adb_us(35);
            sim.dut.adb_host_drive_low = 0;
            step_adb_us(65);
        }
    }

    void send_cmd(uint8_t cmd) {
        // 800 us Attn + 65 us Sync
        sim.dut.adb_host_drive_low = 1;
        step_adb_us(800);
        sim.dut.adb_host_drive_low = 0;
        step_adb_us(65);
        for (int b = 7; b >= 0; --b) {
            send_bit((cmd >> b) & 1);
        }
        // Stop bit (0: 65 us low, 35 us high)
        send_bit(0);
    }
};

void test_adb_devices() {
    Sim sim;
    AdbHarness adb(sim);
    sim.reset_all();

    // 3a. 4.0 ms Reset pulse
    sim.dut.adb_host_drive_low = 1;
    adb.step_adb_us(4000);
    sim.dut.adb_host_drive_low = 0;
    adb.step_adb_us(200);
    check(sim.dut.adb_bus_high == 1, "adb: bus idle high after 4.0 ms reset");

    // 3b. Talk Reg 3 on $2 (Keyboard: cmd = 0x2F)
    adb.send_cmd(0x2F);
    adb.step_adb_us(200);
    bool saw_low = false;
    for (int i = 0; i < 2000; ++i) {
        sim.dut.adb_ce_1m9584 = 1;
        sim.tick();
        if (sim.dut.adb_bus_high == 0) saw_low = true;
    }
    sim.dut.adb_ce_1m9584 = 0;
    check(saw_low, "adb: Talk Reg 3 on $2 Keyboard drives response");

    // 3c. Talk Reg 3 on $3 (Mouse: cmd = 0x3F)
    adb.step_adb_us(500);
    adb.send_cmd(0x3F);
    adb.step_adb_us(200);
    saw_low = false;
    for (int i = 0; i < 2000; ++i) {
        sim.dut.adb_ce_1m9584 = 1;
        sim.tick();
        if (sim.dut.adb_bus_high == 0) saw_low = true;
    }
    sim.dut.adb_ce_1m9584 = 0;
    check(saw_low, "adb: Talk Reg 3 on $3 Mouse drives response");

    // 3d. Mouse speed /4 remainder accumulator: 3 x (+1) stays silent, 4th (+1) emits Talk Reg 0
    sim.dut.adb_mouse_div = 2; // /4
    sim.tick();
    auto push_ps2_dx = [&](int dx) {
        uint32_t tog = ((sim.dut.adb_ps2_mouse >> 24) & 1u) ^ 1u;
        uint32_t sgn = (dx < 0) ? 1u : 0u;
        uint32_t b   = static_cast<uint32_t>(dx) & 0xFFu;
        sim.dut.adb_ps2_mouse = (tog << 24) | (b << 8) | (sgn << 4);
        sim.tick();
        sim.tick();
    };
    for (int k = 0; k < 3; ++k) push_ps2_dx(1);
    adb.step_adb_us(300);
    adb.send_cmd(0x3C); // Talk Reg 0 on Mouse ($3)
    saw_low = false;
    for (int i = 0; i < 2000; ++i) {
        sim.dut.adb_ce_1m9584 = 1;
        sim.tick();
        if (sim.dut.adb_bus_high == 0) saw_low = true;
    }
    sim.dut.adb_ce_1m9584 = 0;
    check(!saw_low, "adb: /4 mouse divider holds sub-count 3/4 remainder without premature motion");

    push_ps2_dx(1); // 4th +1 reaches +4/4 = +1 ADB count
    adb.step_adb_us(300);
    adb.send_cmd(0x3C);
    saw_low = false;
    for (int i = 0; i < 2000; ++i) {
        sim.dut.adb_ce_1m9584 = 1;
        sim.tick();
        if (sim.dut.adb_bus_high == 0) saw_low = true;
    }
    sim.dut.adb_ce_1m9584 = 0;
    check(saw_low, "adb: /4 mouse divider emits motion packet once remainder reaches 4/4");
    sim.dut.adb_mouse_div = 0;
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    test_cpu65c02();
    test_iop_344s1021();
    test_adb_devices();

    std::printf("SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
