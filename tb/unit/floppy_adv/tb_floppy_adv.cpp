#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <array>

#include "Viifx_floppy_subsys.h"
#include "verilated.h"

namespace {

// Apple SWIM 343S0061-A ISM register offsets (A3..A0)
constexpr uint8_t REG_WDATA      = 0x0;
constexpr uint8_t REG_WMARK      = 0x1;
constexpr uint8_t REG_WCRC       = 0x2;
constexpr uint8_t REG_WPARAMS    = 0x3;
constexpr uint8_t REG_WPHASE     = 0x4;
constexpr uint8_t REG_WSETUP     = 0x5;
constexpr uint8_t REG_WZEROES    = 0x6;
constexpr uint8_t REG_WONES      = 0x7;

constexpr uint8_t REG_RDATA      = 0x8;
constexpr uint8_t REG_RMARK      = 0x9;
constexpr uint8_t REG_RERROR     = 0xA;
constexpr uint8_t REG_RPARAMS    = 0xB;
constexpr uint8_t REG_RPHASE     = 0xC;
constexpr uint8_t REG_RSETUP     = 0xD;
constexpr uint8_t REG_RSTATUS    = 0xE;
constexpr uint8_t REG_RHANDSHAKE = 0xF;

// IWM mode-switch register ($F write in IWM mode)
constexpr uint8_t REG_IWM_MODE   = 0xF;

// ISM rStatus ($E) / wOnes ($7) / wZeroes ($6) bits
constexpr uint8_t ISM_BIT_ISM_MODE = (1u << 6); // rStatus[6]: 1=ISM, 0=IWM
constexpr uint8_t ISM_BIT_MOTOR    = (1u << 4);
constexpr uint8_t ISM_BIT_DRIVE0   = (1u << 3); // /ENBL1
constexpr uint8_t ISM_BIT_DRIVE1   = (1u << 2); // /ENBL2
constexpr uint8_t ISM_BIT_ACTION   = (1u << 1);
constexpr uint8_t ISM_BIT_WRITE    = (1u << 0);

// ISM rError ($A) bits
constexpr uint8_t ERR_UNDERRUN     = (1u << 0);
constexpr uint8_t ERR_MARK_IN_DATA = (1u << 1);
constexpr uint8_t ERR_OVERRUN      = (1u << 2);

// ISM rHandshake ($F) bits
constexpr uint8_t HS_CRC_NOT_ZERO  = (1u << 3);
constexpr uint8_t HS_DATA_AVAIL    = (1u << 4);
constexpr uint8_t HS_ERROR_VALID   = (1u << 5);
constexpr uint8_t HS_DAT1BYTE      = (1u << 6);

// Disk geometry constants
constexpr size_t DSK_1440K_SIZE    = 1474560;        // 80 tracks * 2 sides * 18 spt * 512
constexpr size_t DC42_HDR_SIZE     = 84;             // DiskCopy 4.2 header
constexpr size_t DC42_800K_DATA    = 819200;         // 1600 sectors * 512
constexpr size_t DC42_800K_SIZE    = DC42_HDR_SIZE + DC42_800K_DATA;

// 6-and-2 GCR decode table (0x96..0xFF -> 0..63, 0xFF = invalid)
constexpr uint8_t GCR_INVALID = 0xFF;
const std::array<uint8_t, 256> kGcr6And2Dec = []() {
    std::array<uint8_t, 256> t{};
    t.fill(GCR_INVALID);
    static const uint8_t enc[64] = {
        0x96, 0x97, 0x9A, 0x9B, 0x9D, 0x9E, 0x9F, 0xA6,
        0xA7, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0xB2, 0xB3,
        0xB4, 0xB5, 0xB6, 0xB7, 0xB9, 0xBA, 0xBB, 0xBC,
        0xBD, 0xBE, 0xBF, 0xCB, 0xCD, 0xCE, 0xCF, 0xD3,
        0xD6, 0xD7, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE,
        0xDF, 0xE5, 0xE6, 0xE7, 0xE9, 0xEA, 0xEB, 0xEC,
        0xED, 0xEE, 0xEF, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6,
        0xF7, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF
    };
    for (uint8_t i = 0; i < 64; ++i) {
        t[enc[i]] = i;
    }
    return t;
}();

class FloppyTb {
public:
    Viifx_floppy_subsys dut;
    std::vector<uint8_t> drive0_dsk;
    std::vector<uint8_t> drive1_dc42;
    std::vector<uint64_t> ddr_cache;

    uint64_t tick_count = 0;
    uint32_t ce_acc = 0;
    int fails = 0;

    FloppyTb()
        : drive0_dsk(DSK_1440K_SIZE, 0),
          drive1_dc42(DC42_800K_SIZE, 0),
          ddr_cache(512 * 1024, 0) // 4 MB (512K x 64-bit words)
    {
        init_images();
    }

    void init_images() {
        // Populate Drive 0 (1.44 MB MFM .dsk) with deterministic sector patterns
        for (size_t sec = 0; sec < 2880; ++sec) {
            for (size_t b = 0; b < 512; ++b) {
                drive0_dsk[sec * 512 + b] = static_cast<uint8_t>((sec * 7 + b) & 0xFF);
            }
        }
        // Populate Drive 1 (800K GCR .dc42) with 84-byte DiskCopy 4.2 header + deterministic sectors
        std::memset(drive1_dc42.data(), 0, DC42_HDR_SIZE);
        drive1_dc42[0] = 0x0B; // Pascal string length
        std::memcpy(&drive1_dc42[1], "QA800K_TEST", 11);
        // Data size = 819200 (0x000C8000) big-endian at offset 64
        drive1_dc42[64] = 0x00;
        drive1_dc42[65] = 0x0C;
        drive1_dc42[66] = 0x80;
        drive1_dc42[67] = 0x00;
        // Disk format = 0x02 (800K GCR), format byte = 0x22, magic = 0x0100
        drive1_dc42[80] = 0x02;
        drive1_dc42[81] = 0x22;
        drive1_dc42[82] = 0x01;
        drive1_dc42[83] = 0x00;

        for (size_t sec = 0; sec < 1600; ++sec) {
            for (size_t b = 0; b < 512; ++b) {
                drive1_dc42[DC42_HDR_SIZE + sec * 512 + b] =
                    static_cast<uint8_t>((sec * 13 + b + 0x5A) & 0xFF);
            }
        }
    }

    void step_clk80() {
        dut.clk_80 = 0;
        dut.eval();
        dut.clk_80 = 1;
        if ((tick_count & 1u) == 0) {
            dut.clk_40 = 1;
            // 15.6672 MHz fractional CE in 40 MHz domain (1224 / 3125)
            ce_acc += 1224;
            if (ce_acc >= 3125) {
                ce_acc -= 3125;
                dut.ce_15m6 = 1;
            } else {
                dut.ce_15m6 = 0;
            }
        } else {
            dut.clk_40 = 0;
        }
        service_ddr();
        service_sd();
        dut.eval();
        ++tick_count;
    }

    void step_clk40(int cycles = 1) {
        for (int i = 0; i < cycles; ++i) {
            step_clk80();
            step_clk80();
        }
    }

    void reset_dut() {
        dut.reset = 1;
        dut.periph_cs = 0;
        dut.periph_rd = 0;
        dut.periph_wr = 0;
        dut.periph_addr = 0;
        dut.periph_wdata = 0;
        dut.img_mounted = 0;
        dut.img_readonly = 0;
        dut.img_size = 0;
        dut.sd_ack = 0;
        dut.sd_buff_addr = 0;
        dut.sd_buff_dout = 0;
        dut.sd_buff_wr = 0;
        dut.flp_ddr_ack = 0;
        dut.flp_ddr_rvalid = 0;
        dut.flp_ddr_rdata = 0;
        step_clk40(16);
        dut.reset = 0;
        step_clk40(16);
    }

    void service_ddr() {
        dut.flp_ddr_ack = 0;
        dut.flp_ddr_rvalid = 0;
        if (dut.flp_ddr_req) {
            uint32_t addr = dut.flp_ddr_word_addr & 0x7FFFFu;
            dut.flp_ddr_ack = 1;
            if (dut.flp_ddr_we) {
                uint64_t cur = ddr_cache[addr];
                uint64_t mask = 0;
                for (int b = 0; b < 8; ++b) {
                    if (dut.flp_ddr_be & (1u << b)) {
                        mask |= (0xFFull << (b * 8));
                    }
                }
                ddr_cache[addr] = (cur & ~mask) | (dut.flp_ddr_wdata & mask);
            } else {
                dut.flp_ddr_rvalid = 1;
                dut.flp_ddr_rdata = ddr_cache[addr];
            }
        }
    }

    void service_sd() {
        dut.sd_ack = 0;
        dut.sd_buff_wr = 0;
        for (int drv = 0; drv < 2; ++drv) {
            if (dut.sd_rd & (1u << drv)) {
                uint32_t lba = (drv == 0) ? dut.sd_lba_0 : dut.sd_lba_1;
                uint32_t cnt = (drv == 0) ? dut.sd_blk_cnt_0 : dut.sd_blk_cnt_1;
                if (cnt == 0) cnt = 1;
                const auto& img = (drv == 0) ? drive0_dsk : drive1_dc42;
                dut.sd_ack = (1u << drv);
                for (uint32_t w = 0; w < cnt * 256; ++w) {
                    size_t off = static_cast<size_t>(lba) * 512 + w * 2;
                    uint16_t word = 0;
                    if (off + 1 < img.size()) {
                        word = static_cast<uint16_t>(img[off]) |
                               (static_cast<uint16_t>(img[off + 1]) << 8);
                    }
                    dut.sd_buff_addr = w;
                    dut.sd_buff_dout = word;
                    dut.sd_buff_wr = 1;
                    dut.eval();
                }
                dut.sd_buff_wr = 0;
            }
            if (dut.sd_wr & (1u << drv)) {
                uint32_t lba = (drv == 0) ? dut.sd_lba_0 : dut.sd_lba_1;
                uint32_t cnt = (drv == 0) ? dut.sd_blk_cnt_0 : dut.sd_blk_cnt_1;
                if (cnt == 0) cnt = 1;
                auto& img = (drv == 0) ? drive0_dsk : drive1_dc42;
                dut.sd_ack = (1u << drv);
                for (uint32_t w = 0; w < cnt * 256; ++w) {
                    dut.sd_buff_addr = w;
                    dut.eval();
                    uint16_t word = (drv == 0) ? dut.sd_buff_din_0 : dut.sd_buff_din_1;
                    size_t off = static_cast<size_t>(lba) * 512 + w * 2;
                    if (off + 1 < img.size()) {
                        img[off] = static_cast<uint8_t>(word & 0xFF);
                        img[off + 1] = static_cast<uint8_t>((word >> 8) & 0xFF);
                    }
                }
            }
        }
    }

    void reg_write(uint8_t addr, uint8_t data) {
        dut.periph_cs = 1;
        dut.periph_wr = 1;
        dut.periph_rd = 0;
        dut.periph_addr = addr & 0xF;
        dut.periph_wdata = data;
        step_clk40(1);
        dut.periph_cs = 0;
        dut.periph_wr = 0;
        step_clk40(1);
    }

    uint8_t reg_read(uint8_t addr) {
        dut.periph_cs = 1;
        dut.periph_rd = 1;
        dut.periph_wr = 0;
        dut.periph_addr = addr & 0xF;
        step_clk40(1);
        uint8_t val = dut.periph_rdata;
        dut.periph_cs = 0;
        dut.periph_rd = 0;
        step_clk40(1);
        return val;
    }

    void mount_drives() {
        dut.img_readonly = 0;
        dut.img_size = DSK_1440K_SIZE;
        dut.img_mounted = 0b01;
        step_clk40(4);
        dut.img_mounted = 0;
        step_clk40(8);

        dut.img_size = DC42_800K_SIZE;
        dut.img_mounted = 0b10;
        step_clk40(4);
        dut.img_mounted = 0;
        step_clk40(8);
    }

    void enter_ism_mode() {
        reg_write(REG_IWM_MODE, 0x57);
        reg_write(REG_IWM_MODE, 0x17);
        reg_write(REG_IWM_MODE, 0x57);
        reg_write(REG_IWM_MODE, 0x57);
    }

    void check(bool cond, const char* msg) {
        if (!cond) {
            std::printf("FAIL: %s\n", msg);
            ++fails;
        }
    }

    void test_mode_switching_and_params() {
        std::printf("[TEST 1] SWIM Mode Switching & wZeroes Parameter Pointer Reset\n");
        enter_ism_mode();
        uint8_t st = reg_read(REG_RSTATUS);
        check((st & ISM_BIT_ISM_MODE) != 0, "ISM mode entered (rStatus[6] == 1)");

        // Return to IWM via wZeroes bit 6
        reg_write(REG_WZEROES, ISM_BIT_ISM_MODE);
        // Re-enter ISM via $57,$17,$57,$57 to $F
        enter_ism_mode();
        st = reg_read(REG_RSTATUS);
        check((st & ISM_BIT_ISM_MODE) != 0, "ISM mode re-entered after wZeroes bit 6");

        // Verify wZeroes resets 16-byte wParams/rParams pointer to 0
        reg_write(REG_WZEROES, 0x00);
        reg_write(REG_WPARAMS, 0xA5);
        reg_write(REG_WPARAMS, 0x5A);
        reg_write(REG_WZEROES, 0x00);
        uint8_t p0 = reg_read(REG_RPARAMS);
        check(p0 == 0xA5, "wZeroes resets rParams pointer to index 0");
    }

    void test_ism_mark_data_crc_fifo() {
        std::printf("[TEST 2] ISM Mark/Data/CRC FIFO Rules\n");
        enter_ism_mode();
        // Configure Drive 0 MFM read to observe Mark ($A1) in FIFO
        reg_write(REG_WZEROES, 0xFF);
        reg_write(REG_WONES, ISM_BIT_DRIVE0 | ISM_BIT_MOTOR | ISM_BIT_ACTION);

        // Wait for dat1byte
        int timeout = 50000;
        while (!dut.swim_dat1byte && timeout-- > 0) {
            step_clk40(1);
        }
        check(dut.swim_dat1byte != 0, "swim_dat1byte asserted on Drive 0 read");

        // Reading a Mark byte ($A1) via rData ($8) sets rError[1] (MarkInData) & rHandshake[5]
        uint8_t d = reg_read(REG_RDATA);
        (void)d;
        uint8_t hs = reg_read(REG_RHANDSHAKE);
        check((hs & HS_ERROR_VALID) != 0, "rHandshake[5] (rErrorValid) set on Mark via rData");
        uint8_t err = reg_read(REG_RERROR);
        check((err & ERR_MARK_IN_DATA) != 0, "rError[1] (MarkInData) set on Mark via rData");
        uint8_t err2 = reg_read(REG_RERROR);
        check((err2 & ERR_MARK_IN_DATA) == 0, "rError[1] cleared after reading rError");

        // Reading a Mark byte via rMark ($9) does NOT set MarkInData
        uint8_t m = reg_read(REG_RMARK);
        (void)m;
        uint8_t err3 = reg_read(REG_RERROR);
        check((err3 & ERR_MARK_IN_DATA) == 0, "rMark ($9) does not set MarkInData");
    }

    void test_dual_fdhd_drives() {
        std::printf("[TEST 3] Dual Sony FDHD SuperDrive (1.44MB MFM .dsk & 800K GCR .dc42)\n");
        mount_drives();
        enter_ism_mode();

        // Check Drive 0 (1.44MB HD) sense via wPhase ($4)
        reg_write(REG_WZEROES, 0xFF);
        reg_write(REG_WONES, ISM_BIT_DRIVE0);
        uint8_t ph0 = reg_read(REG_RPHASE);
        check((ph0 & 0x0F) != 0x0F, "Drive 0 Sony sense lines active");

        // Check Drive 1 (800K DD .dc42) sense
        reg_write(REG_WZEROES, 0xFF);
        reg_write(REG_WONES, ISM_BIT_DRIVE1);
        uint8_t ph1 = reg_read(REG_RPHASE);
        check((ph1 & 0x0F) != 0x0F, "Drive 1 Sony sense lines active");

        // MFM Drive 0 sector read + write-back persistence check
        reg_write(REG_WZEROES, 0xFF);
        reg_write(REG_WONES, ISM_BIT_DRIVE0 | ISM_BIT_MOTOR | ISM_BIT_ACTION);

        // Read 512 bytes from sector 0
        std::array<uint8_t, 512> sec0{};
        for (size_t i = 0; i < 512; ++i) {
            int to = 10000;
            while (!dut.swim_dat1byte && to-- > 0) step_clk40(1);
            sec0[i] = reg_read(REG_RDATA);
        }
        uint8_t hs = reg_read(REG_RHANDSHAKE);
        check((hs & HS_CRC_NOT_ZERO) == 0, "MFM sector 0 CRCNotZero == 0");

        // Write modified 512 bytes + wCRC back to Drive 0
        reg_write(REG_WZEROES, 0xFF);
        reg_write(REG_WONES, ISM_BIT_DRIVE0 | ISM_BIT_MOTOR | ISM_BIT_WRITE | ISM_BIT_ACTION);
        for (size_t i = 0; i < 512; ++i) {
            reg_write(REG_WDATA, static_cast<uint8_t>(sec0[i] ^ 0xFF));
        }
        reg_write(REG_WCRC, 0x00);
        step_clk40(200);
        check(drive0_dsk[0] == static_cast<uint8_t>(sec0[0] ^ 0xFF),
              "Drive 0 sd_wr[0] persisted modified sector");

        // GCR Drive 1 (.dc42 84-byte header skipped) sector read check
        reg_write(REG_WZEROES, 0xFF);
        reg_write(REG_WONES, ISM_BIT_DRIVE1 | ISM_BIT_MOTOR | ISM_BIT_ACTION);
        std::array<uint8_t, 512> gcr_sec{};
        for (size_t i = 0; i < 512; ++i) {
            int to = 10000;
            while (!dut.swim_dat1byte && to-- > 0) step_clk40(1);
            gcr_sec[i] = reg_read(REG_RDATA);
        }
        check(gcr_sec[0] == drive1_dc42[DC42_HDR_SIZE],
              "Drive 1 GCR sector 0 matches .dc42 payload (84-byte header skipped)");
    }
};

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    FloppyTb tb;
    tb.reset_dut();
    tb.test_mode_switching_and_params();
    tb.test_ism_mark_data_crc_fifo();
    tb.test_dual_fdhd_drives();

    if (tb.fails == 0) {
        std::printf("ALL_TESTS_PASSED\n");
        return 0;
    }
    std::printf("TESTS_FAILED: %d\n", tb.fails);
    return 1;
}
