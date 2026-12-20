#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <array>

#include "Viifx_floppy_subsys.h"
#include "verilated.h"

namespace {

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

// Apple SWIM 343S0061-A ISM Mode bits
constexpr uint8_t ISM_BIT_CLEAR    = (1u << 0);
constexpr uint8_t ISM_BIT_DRIVE0   = (1u << 1); // /ENBL1
constexpr uint8_t ISM_BIT_DRIVE1   = (1u << 2); // /ENBL2
constexpr uint8_t ISM_BIT_ACTION   = (1u << 3);
constexpr uint8_t ISM_BIT_WRITE    = (1u << 4);
constexpr uint8_t ISM_BIT_HDSEL    = (1u << 5);
constexpr uint8_t ISM_BIT_ISM_MODE = (1u << 6);
constexpr uint8_t ISM_BIT_MOTOR    = (1u << 7);

// ISM rError ($A) & rHandshake ($F) bits
constexpr uint8_t ERR_MARK_IN_DATA = (1u << 1);
constexpr uint8_t HS_MARK_IN_FIFO  = (1u << 0);
constexpr uint8_t HS_CRC_NOT_ZERO  = (1u << 1);
constexpr uint8_t HS_DRIVE_SENSE   = (1u << 3);
constexpr uint8_t HS_ERROR_VALID   = (1u << 5);
constexpr uint8_t HS_DAT1BYTE      = (1u << 7);

constexpr size_t DSK_1440K_SIZE    = 1474560;
constexpr size_t DC42_HDR_SIZE     = 84;
constexpr size_t DC42_800K_DATA    = 819200;
constexpr size_t DC42_800K_SIZE    = DC42_HDR_SIZE + DC42_800K_DATA;

static const uint8_t kGcrEnc[64] = {
    0x96, 0x97, 0x9A, 0x9B, 0x9D, 0x9E, 0x9F, 0xA6,
    0xA7, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0xB2, 0xB3,
    0xB4, 0xB5, 0xB6, 0xB7, 0xB9, 0xBA, 0xBB, 0xBC,
    0xBD, 0xBE, 0xBF, 0xCB, 0xCD, 0xCE, 0xCF, 0xD3,
    0xD6, 0xD7, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE,
    0xDF, 0xE5, 0xE6, 0xE7, 0xE9, 0xEA, 0xEB, 0xEC,
    0xED, 0xEE, 0xEF, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6,
    0xF7, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF
};

static int gcr_dec(uint8_t b) {
    for (int i = 0; i < 64; ++i) if (kGcrEnc[i] == b) return i;
    return -1;
}

class FloppyTb {
public:
    Viifx_floppy_subsys dut;
    std::vector<uint8_t> sd_img[2];
    std::vector<uint64_t> ddr_cache;
    uint32_t ce_acc = 0;
    bool ddr_rd_pend = false;
    uint64_t ddr_rd_val = 0;
    bool sd_active = false;
    bool sd_is_wr = false;
    int sd_drv = 0;
    uint32_t sd_base_lba = 0;
    uint32_t sd_blks = 0;
    uint32_t sd_word_pos = 0;
    int fails = 0;

    FloppyTb() : ddr_cache(524288, 0) {
        sd_img[0].resize(DSK_1440K_SIZE, 0);
        sd_img[1].resize(DC42_800K_SIZE, 0);
        for (size_t sec = 0; sec < 2880; ++sec)
            for (size_t b = 0; b < 512; ++b)
                sd_img[0][sec * 512 + b] = static_cast<uint8_t>((sec * 7 + b) & 0xFF);

        sd_img[1][0] = 0x0B;
        std::memcpy(&sd_img[1][1], "QA800K_TEST", 11);
        sd_img[1][64] = 0x00; sd_img[1][65] = 0x0C; sd_img[1][66] = 0x80; sd_img[1][67] = 0x00;
        sd_img[1][80] = 0x02; sd_img[1][81] = 0x22; sd_img[1][82] = 0x01; sd_img[1][83] = 0x00;
        for (size_t sec = 0; sec < 1600; ++sec)
            for (size_t b = 0; b < 512; ++b)
                sd_img[1][DC42_HDR_SIZE + sec * 512 + b] = static_cast<uint8_t>((sec * 13 + b + 0x5A) & 0xFF);
    }

    void service_ddr() {
        dut.flp_ddr_ack = 0;
        dut.flp_ddr_rvalid = 0;
        if (ddr_rd_pend) {
            dut.flp_ddr_rvalid = 1;
            dut.flp_ddr_rdata = ddr_rd_val;
            ddr_rd_pend = false;
        } else if (dut.flp_ddr_req) {
            uint32_t addr = dut.flp_ddr_word_addr & 0x7FFFFu;
            dut.flp_ddr_ack = 1;
            if (dut.flp_ddr_we) {
                uint64_t cur = ddr_cache[addr];
                uint64_t mask = 0;
                for (int b = 0; b < 8; ++b)
                    if (dut.flp_ddr_be & (1u << b)) mask |= (0xFFull << (b * 8));
                ddr_cache[addr] = (cur & ~mask) | (dut.flp_ddr_wdata & mask);
            } else {
                ddr_rd_val = ddr_cache[addr];
                ddr_rd_pend = true;
            }
        }
    }

    void service_sd() {
        dut.sd_buff_wr = 0;
        if (!sd_active) {
            dut.sd_ack = 0;
            for (int d = 0; d < 2; ++d) {
                bool rd = (dut.sd_rd >> d) & 1;
                bool wr = (dut.sd_wr >> d) & 1;
                if (rd || wr) {
                    uint32_t cnt = (d == 0) ? dut.sd_blk_cnt_0 : dut.sd_blk_cnt_1;
                    sd_active = true;
                    sd_is_wr = wr;
                    sd_drv = d;
                    sd_base_lba = (d == 0) ? dut.sd_lba_0 : dut.sd_lba_1;
                    sd_blks = cnt + 1;
                    sd_word_pos = 0;
                    dut.sd_ack = uint8_t(1u << d);
                    break;
                }
            }
        } else {
            uint32_t total_words = sd_blks * 256;
            if (!sd_is_wr) {
                if (sd_word_pos < total_words) {
                    size_t off = size_t(sd_base_lba) * 512 + sd_word_pos * 2;
                    uint8_t lo = (off < sd_img[sd_drv].size()) ? sd_img[sd_drv][off] : 0;
                    uint8_t hi = (off + 1 < sd_img[sd_drv].size()) ? sd_img[sd_drv][off + 1] : 0;
                    dut.sd_buff_addr = uint16_t(sd_word_pos++);
                    dut.sd_buff_dout = uint16_t(lo) | (uint16_t(hi) << 8);
                    dut.sd_buff_wr = 1;
                } else {
                    dut.sd_ack = 0;
                    sd_active = false;
                }
            } else {
                if (sd_word_pos == 0) {
                    dut.sd_buff_addr = 0;
                    sd_word_pos = 1;
                } else if (sd_word_pos <= total_words) {
                    uint16_t w = (sd_drv == 0) ? dut.sd_buff_din_0 : dut.sd_buff_din_1;
                    size_t off = size_t(sd_base_lba) * 512 + (sd_word_pos - 1) * 2;
                    if (off < sd_img[sd_drv].size()) sd_img[sd_drv][off] = uint8_t(w & 0xFF);
                    if (off + 1 < sd_img[sd_drv].size()) sd_img[sd_drv][off + 1] = uint8_t(w >> 8);
                    if (sd_word_pos < total_words) {
                        dut.sd_buff_addr = uint16_t(sd_word_pos++);
                    } else {
                        dut.sd_ack = 0;
                        sd_active = false;
                    }
                }
            }
        }
    }

    void step_clk40(int cycles = 1) {
        for (int i = 0; i < cycles; ++i) {
            ce_acc += 1224;
            if (ce_acc >= 3125) { ce_acc -= 3125; dut.ce_15m6 = 1; }
            else { dut.ce_15m6 = 0; }

            dut.clk_40 = 1; dut.clk_80 = 1; dut.eval();
            service_ddr(); service_sd();
            dut.clk_80 = 0; dut.eval();
            dut.clk_40 = 0; dut.clk_80 = 1; dut.eval();
            service_ddr();
            dut.clk_80 = 0; dut.eval();
        }
    }

    void reset_dut() {
        dut.reset = 1;
        dut.cold_reset = 1;
        dut.periph_cs = 0; dut.periph_rd = 0; dut.periph_wr = 0;
        dut.periph_addr = 0; dut.periph_wdata = 0;
        dut.img_mounted = 0; dut.img_readonly = 0; dut.img_size = 0;
        dut.sd_ack = 0; dut.sd_buff_addr = 0; dut.sd_buff_dout = 0; dut.sd_buff_wr = 0;
        dut.flp_ddr_ack = 0; dut.flp_ddr_rvalid = 0; dut.flp_ddr_rdata = 0;
        step_clk40(12);
        dut.reset = 0;
        dut.cold_reset = 0;
        step_clk40(8);
    }

    void reg_write(uint8_t addr, uint8_t data) {
        dut.periph_cs = 1; dut.periph_wr = 1; dut.periph_rd = 0;
        dut.periph_addr = addr & 0xF; dut.periph_wdata = data;
        step_clk40(1);
        dut.periph_cs = 0; dut.periph_wr = 0; dut.eval();
    }

    uint8_t reg_read(uint8_t addr) {
        dut.periph_cs = 1; dut.periph_rd = 1; dut.periph_wr = 0;
        dut.periph_addr = addr & 0xF;
        dut.eval();
        uint8_t val = dut.periph_rdata;
        step_clk40(1);
        dut.periph_cs = 0; dut.periph_rd = 0; dut.eval();
        return val;
    }

    // Exact SWIMDriver.aii sequence: read q7L ($E), mtrOff ($8), q6H ($D), then 4x write q7H ($F) WITHOUT pre-reading $F!
    void enter_ism_mode() {
        (void)reg_read(0xE);
        (void)reg_read(0x8);
        (void)reg_read(0xD);
        reg_write(0xF, 0x57);
        reg_write(0xF, 0x17);
        reg_write(0xF, 0x57);
        reg_write(0xF, 0x57);
    }

    bool read_sense(uint8_t sel4) {
        if (sel4 & 8) reg_write(REG_WONES, ISM_BIT_HDSEL);
        else          reg_write(REG_WZEROES, ISM_BIT_HDSEL);
        reg_write(REG_WPHASE, uint8_t(0xF0 | (sel4 & 0x7)));
        return (reg_read(REG_RHANDSHAKE) & HS_DRIVE_SENSE) != 0;
    }

    void lstrb_cmd(uint8_t sel4) {
        if (sel4 & 8) reg_write(REG_WONES, ISM_BIT_HDSEL);
        else          reg_write(REG_WZEROES, ISM_BIT_HDSEL);
        reg_write(REG_WPHASE, uint8_t(0xF0 | (sel4 & 0x7)));
        reg_write(REG_WPHASE, uint8_t(0xF8 | (sel4 & 0x7)));
        reg_write(REG_WPHASE, uint8_t(0xF0 | (sel4 & 0x7)));
    }

    bool wait_ism_byte(uint8_t& b, bool& is_mark, bool& crc_nz, bool use_rdata_on_mark = false) {
        for (int i = 0; i < 200000; ++i) {
            if (dut.swim_dat1byte) {
                uint8_t hs = reg_read(REG_RHANDSHAKE);
                is_mark = (hs & HS_MARK_IN_FIFO) != 0;
                crc_nz  = (hs & HS_CRC_NOT_ZERO) != 0;
                b = (is_mark && !use_rdata_on_mark) ? reg_read(REG_RMARK) : reg_read(REG_RDATA);
                return true;
            }
            step_clk40(1);
        }
        return false;
    }

    void wait_write_slot(uint8_t reg, uint8_t val) {
        for (int i = 0; i < 200000; ++i) {
            if (dut.swim_dat1byte) { reg_write(reg, val); return; }
            step_clk40(1);
        }
    }

    void check(bool cond, const char* msg) {
        if (!cond) { std::printf("FAIL: %s\n", msg); ++fails; }
    }

    void test_mode_switching_and_params() {
        std::printf("[TEST 1] SWIM Mode Switching & wZeroes Parameter Pointer Reset\n");
        enter_ism_mode();
        check((reg_read(REG_RSTATUS) & ISM_BIT_ISM_MODE) != 0, "ISM mode entered via SWIMDriver.aii sequence");
        reg_write(REG_WZEROES, ISM_BIT_ISM_MODE);
        enter_ism_mode();
        check((reg_read(REG_RSTATUS) & ISM_BIT_ISM_MODE) != 0, "ISM mode re-entered after wZeroes bit 6");

        reg_write(REG_WZEROES, 0x00);
        reg_write(REG_WPARAMS, 0xA5);
        reg_write(REG_WPARAMS, 0x5A);
        reg_write(REG_WZEROES, 0x00);
        check(reg_read(REG_RPARAMS) == 0xA5 && reg_read(REG_RPARAMS) == 0x5A, "wZeroes resets rParams pointer to index 0");
    }

    void test_dual_fdhd_and_mark_fifo() {
        std::printf("[TEST 2 & 3] Dual Sony FDHD SuperDrive + ISM Mark/CRC/Data + MFM R/W + .dc42 GCR Read\n");
        dut.img_readonly = 0;
        dut.img_size = DSK_1440K_SIZE; dut.img_mounted = 0x01; step_clk40(2); dut.img_mounted = 0;
        reg_write(REG_WZEROES, 0xBF); reg_write(REG_WONES, ISM_BIT_DRIVE0);
        for (int i = 0; i < 40000 && read_sense(0x8); ++i) step_clk40(64);

        dut.img_size = DC42_800K_SIZE; dut.img_mounted = 0x02; step_clk40(2); dut.img_mounted = 0;
        reg_write(REG_WZEROES, 0xBF); reg_write(REG_WONES, ISM_BIT_DRIVE1);
        for (int i = 0; i < 40000 && read_sense(0x8); ++i) step_clk40(64);

        // Drive 0 (1.44 MB HD) sense checks
        reg_write(REG_WZEROES, 0xBF);
        reg_write(REG_WONES, ISM_BIT_DRIVE0);
        check(read_sense(0x5) == true,  "Drive 0 MFMDrive == 1 (FDHD SuperDrive)");
        check(read_sense(0x8) == false, "Drive 0 /DiskInPlace == 0");
        check(read_sense(0xF) == false, "Drive 0 1MegMedia == 0 (1.44MB HD media)");

        // Drive 1 (800K DD .dc42) sense checks
        reg_write(REG_WZEROES, 0xBF);
        reg_write(REG_WONES, ISM_BIT_DRIVE1);
        check(read_sense(0x5) == true,  "Drive 1 MFMDrive == 1 (FDHD SuperDrive)");
        check(read_sense(0x8) == false, "Drive 1 /DiskInPlace == 0");
        check(read_sense(0xF) == true,  "Drive 1 1MegMedia == 1 (800K DD media)");

        // Switch Drive 0 to MFM mode, turn motor on, test MarkInData & read Sector 1 (index 0)
        reg_write(REG_WZEROES, 0xBF);
        reg_write(REG_WONES, ISM_BIT_DRIVE0 | ISM_BIT_MOTOR);
        lstrb_cmd(0x9); // MFM mode ON (HDSEL=1, CA1:0=01, CA2=0)
        lstrb_cmd(0x2); // Spindle motor ON (HDSEL=0, CA1:0=10, CA2=0)
        reg_write(REG_WSETUP, 0x20); // IBMDrive MFM
        reg_write(REG_WONES, ISM_BIT_CLEAR);
        reg_write(REG_WZEROES, ISM_BIT_CLEAR | ISM_BIT_HDSEL);
        (void)reg_read(REG_RERROR);
        reg_write(REG_WONES, ISM_BIT_ACTION);

        // Pop until first Mark byte ($A1), deliberately using rData ($8) first to verify MarkInData error!
        uint8_t b = 0; bool is_m = false, crc_nz = true;
        bool saw_mark = false;
        for (int k = 0; k < 512; ++k) {
            if (!wait_ism_byte(b, is_m, crc_nz, true)) break;
            if (is_m) {
                saw_mark = true;
                check((reg_read(REG_RHANDSHAKE) & HS_ERROR_VALID) != 0, "rErrorValid set on Mark via rData");
                check((reg_read(REG_RERROR) & ERR_MARK_IN_DATA) != 0, "MarkInData set on Mark via rData");
                check((reg_read(REG_RERROR) & ERR_MARK_IN_DATA) == 0, "rError cleared on read");
                // Next Mark byte via rMark ($9) MUST NOT set MarkInData
                wait_ism_byte(b, is_m, crc_nz, false);
                check(is_m && b == 0xA1 && (reg_read(REG_RERROR) & ERR_MARK_IN_DATA) == 0, "rMark does not set MarkInData");
                break;
            }
        }
        check(saw_mark, "Observed MFM Mark ($A1) on Drive 0");

        // Now find IDAM ($FE) for R=1 (sector 0) + DAM ($FB) + 512 bytes + CRCNotZero == 0
        std::array<uint8_t, 512> sec0{};
        bool got_sec0 = false;
        for (int tries = 0; tries < 20000 && !got_sec0; ++tries) {
            if (!wait_ism_byte(b, is_m, crc_nz)) break;
            if (is_m && b == 0xA1) {
                int mcnt = 1;
                while (wait_ism_byte(b, is_m, crc_nz) && is_m && b == 0xA1) ++mcnt;
                if (mcnt >= 3 && b == 0xFE) {
                    uint8_t c, h, r, n, crc1, crc2;
                    wait_ism_byte(c, is_m, crc_nz);
                    wait_ism_byte(h, is_m, crc_nz);
                    wait_ism_byte(r, is_m, crc_nz);
                    wait_ism_byte(n, is_m, crc_nz);
                    wait_ism_byte(crc1, is_m, crc_nz);
                    bool id_crc_nz = true;
                    wait_ism_byte(crc2, is_m, id_crc_nz);
                    check(!id_crc_nz, "MFM IDAM CCITT-16 CRCNotZero == 0");
                    if (r == 1) {
                        for (int k = 0; k < 128; ++k) {
                            wait_ism_byte(b, is_m, crc_nz);
                            if (is_m && b == 0xA1) {
                                while (wait_ism_byte(b, is_m, crc_nz) && is_m && b == 0xA1) {}
                                if (b == 0xFB) {
                                    for (int j = 0; j < 512; ++j) wait_ism_byte(sec0[j], is_m, crc_nz);
                                    wait_ism_byte(crc1, is_m, crc_nz);
                                    bool dam_crc_nz = true;
                                    wait_ism_byte(crc2, is_m, dam_crc_nz);
                                    check(!dam_crc_nz, "MFM DAM CCITT-16 CRCNotZero == 0");
                                    got_sec0 = true;
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }
        check(got_sec0 && sec0[0] == 0x00 && sec0[1] == 0x01, "Drive 0 MFM sector 0 payload matches");

        // Write modified Sector 1 back to Drive 0 in MFM write mode and verify sd_wr[0] persistence
        reg_write(REG_WZEROES, ISM_BIT_ACTION);
        reg_write(REG_WONES, ISM_BIT_WRITE | ISM_BIT_CLEAR);
        reg_write(REG_WZEROES, ISM_BIT_CLEAR);
        reg_write(REG_WMARK, 0xA1);
        reg_write(REG_WONES, ISM_BIT_ACTION);
        wait_write_slot(REG_WMARK, 0xA1);
        wait_write_slot(REG_WMARK, 0xA1);
        wait_write_slot(REG_WDATA, 0xFE);
        wait_write_slot(REG_WDATA, 0x00); // C=0
        wait_write_slot(REG_WDATA, 0x00); // H=0
        wait_write_slot(REG_WDATA, 0x01); // R=1
        wait_write_slot(REG_WDATA, 0x02); // N=2
        wait_write_slot(REG_WCRC,  0x00);
        for (int g = 0; g < 16; ++g) wait_write_slot(REG_WDATA, 0x00);
        wait_write_slot(REG_WMARK, 0xA1);
        wait_write_slot(REG_WMARK, 0xA1);
        wait_write_slot(REG_WMARK, 0xA1);
        wait_write_slot(REG_WDATA, 0xFB);
        for (int j = 0; j < 512; ++j) wait_write_slot(REG_WDATA, uint8_t(sec0[j] ^ 0xFF));
        wait_write_slot(REG_WCRC, 0x00);
        for (int g = 0; g < 8; ++g) wait_write_slot(REG_WDATA, 0x4E);
        reg_write(REG_WZEROES, ISM_BIT_ACTION | ISM_BIT_WRITE);
        for (int i = 0; i < 60000; ++i) step_clk40(1);
        check(sd_img[0][0] == uint8_t(sec0[0] ^ 0xFF) && sd_img[0][511] == uint8_t(sec0[511] ^ 0xFF),
              "Drive 0 sd_wr[0] persisted modified MFM sector");

        // Switch to Drive 1 (800K GCR .dc42 with 84-byte header) and verify decoded sector 0 matches .dc42 payload!
        reg_write(REG_WZEROES, 0xBF);
        reg_write(REG_WONES, ISM_BIT_DRIVE1 | ISM_BIT_MOTOR);
        lstrb_cmd(0xD); // GCR mode ON (HDSEL=1, CA1:0=01, CA2=1)
        lstrb_cmd(0x2); // Motor ON
        reg_write(REG_WSETUP, 0x44); // GCRMode | TransSpaceDis
        reg_write(REG_WONES, ISM_BIT_CLEAR);
        reg_write(REG_WZEROES, ISM_BIT_CLEAR | ISM_BIT_HDSEL);
        reg_write(REG_WONES, ISM_BIT_ACTION);

        bool got_gcr0 = false;
        for (int tries = 0; tries < 20000 && !got_gcr0; ++tries) {
            if (!wait_ism_byte(b, is_m, crc_nz)) break;
            if (b == 0xD5) {
                wait_ism_byte(b, is_m, crc_nz);
                if (b != 0xAA) continue;
                wait_ism_byte(b, is_m, crc_nz);
                if (b == 0xAD) {
                    uint8_t enc_sec;
                    wait_ism_byte(enc_sec, is_m, crc_nz);
                    int sec_num = gcr_dec(enc_sec);
                    std::vector<uint8_t> gbytes(703);
                    for (int j = 0; j < 703; ++j) wait_ism_byte(gbytes[j], is_m, crc_nz);
                    if (sec_num == 0) {
                        uint8_t raw[524]{};
                        uint8_t c1 = 0, c2 = 0, c3 = 0;
                        int pos = 0;
                        for (int g = 0; g < 175; ++g) {
                            uint8_t c3_msb = (c3 >> 7) & 1;
                            c3 = uint8_t((c3 << 1) | c3_msb);
                            int top = gcr_dec(gbytes[pos++]);
                            int la  = gcr_dec(gbytes[pos++]);
                            int lb  = gcr_dec(gbytes[pos++]);
                            uint8_t ea = uint8_t(((top & 0x30) << 2) | (la & 0x3F));
                            uint8_t a  = ea ^ c3;
                            uint16_t s1 = uint16_t(c1) + a + c3_msb; c1 = uint8_t(s1 & 0xFF);
                            uint8_t eb = uint8_t(((top & 0x0C) << 4) | (lb & 0x3F));
                            uint8_t bb = eb ^ c1;
                            uint16_t s2 = uint16_t(c2) + bb + uint8_t(s1 >> 8); c2 = uint8_t(s2 & 0xFF);
                            raw[g * 3 + 0] = a;
                            raw[g * 3 + 1] = bb;
                            if (g < 174) {
                                int lc = gcr_dec(gbytes[pos++]);
                                uint8_t ec = uint8_t(((top & 0x03) << 6) | (lc & 0x3F));
                                uint8_t cc = ec ^ c2;
                                c3 = uint8_t((uint16_t(c3) + cc + uint8_t(s2 >> 8)) & 0xFF);
                                raw[g * 3 + 2] = cc;
                            }
                        }
                        check(std::memcmp(raw + 12, &sd_img[1][DC42_HDR_SIZE], 512) == 0,
                              "Drive 1 GCR sector 0 matches .dc42 payload (84-byte header skipped)");
                        got_gcr0 = true;
                    }
                }
            }
        }
        check(got_gcr0, "Decoded Drive 1 800K GCR sector 0 from .dc42");
    }
};

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    FloppyTb tb;
    tb.reset_dut();
    tb.test_mode_switching_and_params();
    tb.test_dual_fdhd_and_mark_fifo();
    if (tb.fails == 0) {
        std::printf("ALL_TESTS_PASSED\n");
        return 0;
    }
    std::printf("TESTS_FAILED: %d\n", tb.fails);
    return 1;
}
