#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include "Vtb_bus_smoke.h"
#include "verilated.h"

namespace {

int g_checks = 0;
int g_failures = 0;

#define CHECK(cond, fmt, ...)                                                   \
	do {                                                                        \
		g_checks++;                                                             \
		if (!(cond)) {                                                          \
			g_failures++;                                                       \
			std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__, __LINE__, \
			             ##__VA_ARGS__);                                        \
		}                                                                       \
	} while (0)

enum IoSelBit : uint32_t {
	SEL_VIA1      = 1u << 0,
	SEL_CLOCKSEL  = 1u << 1,
	SEL_IOP0_SCC  = 1u << 2,
	SEL_SCSI_DMA  = 1u << 3,
	SEL_ASC       = 1u << 4,
	SEL_IOP1_SWIM = 1u << 5,
	SEL_ADBSEL    = 1u << 6,
	SEL_BIU30     = 1u << 7,
	SEL_OSS       = 1u << 8,
	SEL_FMC       = 1u << 9,
	SEL_RPU       = 1u << 10,
	SEL_IO_BERR   = 1u << 11
};

void tick(Vtb_bus_smoke *dut) {
	dut->clk_40 = 0;
	dut->eval();
	dut->clk_40 = 1;
	dut->eval();
}

void reset_dut(Vtb_bus_smoke *dut) {
	dut->reset           = 1;
	dut->oss_use_ext_ce  = 1;
	dut->oss_ext_ce_15m6 = 0;
	dut->oss_ext_ce_60hz = 0;
	dut->cpu_addr        = 0;
	dut->cpu_fc          = 5; // Supervisor data
	dut->cpu_as_n        = 1;
	dut->cpu_ds_n        = 1;
	dut->cpu_rw          = 1;
	dut->cpu_siz         = 1;
	dut->cpu_wdata       = 0;
	dut->rpu_present     = 0;
	dut->irq_nubus_slots = 0;
	dut->irq_swim_iop    = 0;
	dut->irq_scc_iop     = 0;
	dut->irq_asc         = 0;
	dut->irq_scsi        = 0;
	dut->irq_via1        = 0;
	dut->irq_rtc_1hz     = 0;
	dut->irq_rpu         = 0;
	dut->irq_pds         = 0;
	dut->ext_audio_jack  = 1;
	dut->scc_wr_req_pin  = 0;
	dut->cpu_nubus_sel   = 0;
	dut->slot9_rdata     = 0;
	dut->slot9_ack       = 0;
	dut->slot9_berr      = 0;
	for (int i = 0; i < 4; ++i) tick(dut);
	dut->reset = 0;
	dut->eval();
}

void oss_write(Vtb_bus_smoke *dut, uint32_t offset, uint8_t val) {
	dut->cpu_fc    = 5;
	dut->cpu_addr  = 0x50F1A000u | (offset & 0x1FFFu);
	dut->cpu_rw    = 0;
	dut->cpu_wdata = static_cast<uint32_t>(val) << 24;
	dut->cpu_as_n  = 0;
	dut->cpu_ds_n  = 0;
	dut->eval();
	int wait_c = 0;
	while (dut->oss_dsack0_n && wait_c < 20) {
		tick(dut);
		++wait_c;
	}
	CHECK(dut->oss_dsack0_n == 0, "OSS write dsack0_n should assert at off=0x%03X", offset);
	tick(dut);
	dut->cpu_as_n  = 1;
	dut->cpu_ds_n  = 1;
	dut->cpu_rw    = 1;
	dut->eval();
	CHECK(dut->oss_dsack0_n == 1, "OSS write dsack0_n should deassert");
	tick(dut);
}

uint8_t oss_read(Vtb_bus_smoke *dut, uint32_t offset) {
	dut->cpu_fc   = 5;
	dut->cpu_addr = 0x50F1A000u | (offset & 0x1FFFu);
	dut->cpu_rw   = 1;
	dut->cpu_as_n = 0;
	dut->cpu_ds_n = 0;
	dut->eval();
	int wait_c = 0;
	while (dut->oss_dsack0_n && wait_c < 20) {
		tick(dut);
		++wait_c;
	}
	CHECK(dut->oss_dsack0_n == 0, "OSS read dsack0_n should assert at off=0x%03X", offset);
	uint8_t val = dut->oss_dout;
	tick(dut);
	dut->cpu_as_n = 1;
	dut->cpu_ds_n = 1;
	dut->eval();
	tick(dut);
	return val;
}

void test_clocks(Vtb_bus_smoke *dut) {
	reset_dut(dut);

	uint64_t cnt_20m = 0, cnt_10m = 0, cnt_15m6 = 0, cnt_7m8336 = 0;
	uint64_t cnt_3m9168 = 0, cnt_1m9584 = 0, cnt_via_e = 0, cnt_3m6864 = 0;
	uint64_t cnt_16m9344 = 0, cnt_asc_22k25 = 0, cnt_asc_22k05 = 0, cnt_asc_44k1 = 0;
	uint64_t cnt_60hz = 0, cnt_32k768 = 0, cnt_1hz = 0, cnt_audio_48k = 0;

	uint32_t prev_mask = 0;
	uint64_t back_to_back_violations = 0;
	uint64_t last_60hz_cyc = 0;
	uint64_t periods_60hz[3] = {0, 0, 0};
	int p60_idx = 0;

	constexpr uint64_t TOTAL_CYCLES = 40000000ULL;
	for (uint64_t cyc = 1; cyc <= TOTAL_CYCLES; ++cyc) {
		tick(dut);

		uint32_t mask =
			(dut->ce_20m       << 0)  | (dut->ce_10m       << 1)  |
			(dut->ce_15m6      << 2)  | (dut->ce_7m8336    << 3)  |
			(dut->ce_3m9168    << 4)  | (dut->ce_1m9584    << 5)  |
			(dut->ce_via_e     << 6)  | (dut->ce_3m6864    << 7)  |
			(dut->ce_16m9344   << 8)  | (dut->ce_asc_22k25 << 9)  |
			(dut->ce_asc_22k05 << 10) | (dut->ce_asc_44k1  << 11) |
			(dut->ce_60hz      << 12) | (dut->ce_32k768    << 13) |
			(dut->ce_1hz       << 14) | (dut->ce_audio_48k << 15);
		if (mask & prev_mask) back_to_back_violations++;
		prev_mask = mask;

		cnt_20m       += dut->ce_20m;
		cnt_10m       += dut->ce_10m;
		cnt_15m6      += dut->ce_15m6;
		cnt_7m8336    += dut->ce_7m8336;
		cnt_3m9168    += dut->ce_3m9168;
		cnt_1m9584    += dut->ce_1m9584;
		cnt_via_e     += dut->ce_via_e;
		cnt_3m6864    += dut->ce_3m6864;
		cnt_16m9344   += dut->ce_16m9344;
		cnt_asc_22k25 += dut->ce_asc_22k25;
		cnt_asc_22k05 += dut->ce_asc_22k05;
		cnt_asc_44k1  += dut->ce_asc_44k1;
		cnt_60hz      += dut->ce_60hz;
		cnt_32k768    += dut->ce_32k768;
		cnt_1hz       += dut->ce_1hz;
		cnt_audio_48k += dut->ce_audio_48k;

		if (dut->ce_60hz) {
			if (p60_idx < 3) periods_60hz[p60_idx++] = cyc - last_60hz_cyc;
			last_60hz_cyc = cyc;
		}
	}

	CHECK(back_to_back_violations == 0, "1-clk pulse violation count=%llu",
	      static_cast<unsigned long long>(back_to_back_violations));
	CHECK(cnt_20m == 20000000ULL,       "ce_20m=%llu",       static_cast<unsigned long long>(cnt_20m));
	CHECK(cnt_10m == 10000000ULL,       "ce_10m=%llu",       static_cast<unsigned long long>(cnt_10m));
	CHECK(cnt_15m6 == 15667200ULL,      "ce_15m6=%llu",      static_cast<unsigned long long>(cnt_15m6));
	CHECK(cnt_7m8336 == 7833600ULL,     "ce_7m8336=%llu",    static_cast<unsigned long long>(cnt_7m8336));
	CHECK(cnt_3m9168 == 3916800ULL,     "ce_3m9168=%llu",    static_cast<unsigned long long>(cnt_3m9168));
	CHECK(cnt_1m9584 == 1958400ULL,     "ce_1m9584=%llu",    static_cast<unsigned long long>(cnt_1m9584));
	CHECK(cnt_via_e == 783360ULL,       "ce_via_e=%llu",     static_cast<unsigned long long>(cnt_via_e));
	CHECK(cnt_3m6864 == 3686400ULL,     "ce_3m6864=%llu",    static_cast<unsigned long long>(cnt_3m6864));
	CHECK(cnt_16m9344 == 16934400ULL,   "ce_16m9344=%llu",   static_cast<unsigned long long>(cnt_16m9344));
	CHECK(cnt_asc_22k25 == 22254ULL,    "ce_asc_22k25=%llu", static_cast<unsigned long long>(cnt_asc_22k25));
	CHECK(cnt_asc_44k1 == 44100ULL,     "ce_asc_44k1=%llu",  static_cast<unsigned long long>(cnt_asc_44k1));
	CHECK(cnt_asc_22k05 == 22050ULL,    "ce_asc_22k05=%llu", static_cast<unsigned long long>(cnt_asc_22k05));
	CHECK(cnt_60hz == 60ULL,            "ce_60hz=%llu",      static_cast<unsigned long long>(cnt_60hz));
	CHECK(periods_60hz[0] == 666667ULL && periods_60hz[1] == 666667ULL && periods_60hz[2] == 666666ULL,
	      "ce_60hz pattern=%llu,%llu,%llu",
	      static_cast<unsigned long long>(periods_60hz[0]),
	      static_cast<unsigned long long>(periods_60hz[1]),
	      static_cast<unsigned long long>(periods_60hz[2]));
	CHECK(cnt_32k768 == 32768ULL,       "ce_32k768=%llu",    static_cast<unsigned long long>(cnt_32k768));
	CHECK(cnt_1hz == 1ULL,              "ce_1hz=%llu",       static_cast<unsigned long long>(cnt_1hz));
	CHECK(cnt_audio_48k == 48000ULL,    "ce_audio_48k=%llu", static_cast<unsigned long long>(cnt_audio_48k));
}

void test_oss_decode(Vtb_bus_smoke *dut) {
	reset_dut(dut);

	auto probe = [&](uint32_t addr, uint8_t fc, bool rpu, uint32_t exp_sel, bool exp_berr) {
		dut->cpu_addr    = addr;
		dut->cpu_fc      = fc;
		dut->cpu_as_n    = 0;
		dut->rpu_present = rpu ? 1 : 0;
		dut->eval();
		CHECK(dut->io_sel_bits == exp_sel,
		      "addr=0x%08X fc=%u rpu=%d io_sel=0x%03X exp=0x%03X",
		      addr, fc, rpu ? 1 : 0, dut->io_sel_bits, exp_sel);
		CHECK(dut->undecoded_berr == (exp_berr ? 1 : 0),
		      "addr=0x%08X fc=%u rpu=%d berr=%d exp=%d",
		      addr, fc, rpu ? 1 : 0, dut->undecoded_berr, exp_berr ? 1 : 0);
		dut->cpu_as_n = 1;
		dut->eval();
	};

	// CheckForOSSFMC: $50F0_0000 mirrors at $40000 ($50F4_0000), NOT at $20000 ($50F2_0000)
	probe(0x50F00000u, 5, false, SEL_VIA1, false);
	probe(0x50F40000u, 5, false, SEL_VIA1, false);
	probe(0x50000000u, 5, false, SEL_VIA1, false);
	probe(0x53FC0000u, 5, false, SEL_VIA1, false);
	probe(0x50F20000u, 5, false, SEL_IO_BERR, true);
	probe(0x50F3FFFCu, 5, false, SEL_IO_BERR, true);

	// All decoded I/O slots
	probe(0x50F02000u, 5, false, SEL_CLOCKSEL,  false);
	probe(0x50F04000u, 5, false, SEL_IOP0_SCC,  false);
	probe(0x50F06000u, 5, false, SEL_IO_BERR,   true);
	probe(0x50F08000u, 5, false, SEL_SCSI_DMA,  false);
	probe(0x50F0A000u, 5, false, SEL_SCSI_DMA,  false);
	probe(0x50F0C000u, 5, false, SEL_SCSI_DMA,  false);
	probe(0x50F0E000u, 5, false, SEL_SCSI_DMA,  false);
	probe(0x50F10000u, 5, false, SEL_ASC,       false);
	probe(0x50F12000u, 5, false, SEL_IOP1_SWIM, false);
	probe(0x50F14000u, 5, false, SEL_IO_BERR,   true);
	probe(0x50F16000u, 5, false, SEL_ADBSEL,    false);
	probe(0x50F18000u, 5, false, SEL_BIU30,     false);
	probe(0x50F1A000u, 5, false, SEL_OSS,       false);
	probe(0x50F1C000u, 5, false, SEL_FMC,       false);

	// TestForRPU: $50F1_E000 -> BERR when absent, sel_rpu when present
	probe(0x50F1E000u, 5, false, SEL_IO_BERR, true);
	probe(0x50F1E000u, 5, true,  SEL_RPU,     false);

	// Undecoded $5400_0000..$8FFF_FFFF (including $5800_0000 DiagROM probe)
	probe(0x54000000u, 5, false, 0, true);
	probe(0x58000000u, 5, false, 0, true);
	probe(0x8FFFFFFCu, 5, false, 0, true);

	// Outside undecoded range (ROM / NuBus)
	probe(0x40000000u, 5, false, 0, false);
	probe(0x90000000u, 5, false, 0, false);
	probe(0xF9000000u, 5, false, 0, false);

	// CPU space (FC = 7) suppresses all selects and BERR
	probe(0x50F00000u, 7, false, 0, false);
	probe(0x58000000u, 7, false, 0, false);
}

void test_oss_regs_and_irqs(Vtb_bus_smoke *dut) {
	reset_dut(dut);

	// Reset defaults: MAP1=0 -> rom_overlay_map0=1, power_off_req=0, IPL=7
	CHECK(dut->rom_overlay_map0 == 1, "MAP0 overlay must be active on reset");
	CHECK(dut->rom_wait_cfg == 0,     "rom_wait_cfg must reset to 0");
	CHECK(dut->power_off_req == 0,    "power_off_req must reset to 0");
	CHECK(dut->cpu_ipl_n == 7,        "cpu_ipl_n must reset to 7");
	CHECK(oss_read(dut, 0x204) == 0,  "OSSRomCntl must reset to 0x00");

	// POST #91 OSSRegTest: test 0x00..0x1F on $204
	for (uint8_t v = 0; v <= 0x1F; ++v) {
		oss_write(dut, 0x204, static_cast<uint8_t>(v | 0x60u)); // bits 6:5 must read 0
		uint8_t r = oss_read(dut, 0x204);
		CHECK(r == v, "OSSRomCntl write 0x%02X read 0x%02X", v, r);
		CHECK(dut->rom_overlay_map0 == ((v & 0x08u) ? 0 : 1),
		      "MAP1 bit3 mismatch for v=0x%02X", v);
		CHECK(dut->rom_wait_cfg == (v & 0x07u),
		      "rom_wait_cfg mismatch for v=0x%02X", v);
	}
	CHECK(dut->power_off_req == 0, "power_off_req should still be 0 before bit7 write");

	// /POWEROFF write-only bit 7
	oss_write(dut, 0x204, 0x88u);
	CHECK(dut->power_off_req == 1,       "power_off_req must latch on bit7 write");
	CHECK(oss_read(dut, 0x204) == 0x08u, "bit7 must read back 0");

	// All 16 mask registers ($000..$00F)
	for (uint32_t i = 0; i < 16; ++i) {
		uint8_t lvl = static_cast<uint8_t>((i * 3u + 1u) & 7u);
		oss_write(dut, i, static_cast<uint8_t>(0xF8u | lvl));
	}
	for (uint32_t i = 0; i < 16; ++i) {
		uint8_t exp = static_cast<uint8_t>((i * 3u + 1u) & 7u);
		uint8_t got = oss_read(dut, i);
		CHECK(got == exp, "msk[%u] got=0x%02X exp=0x%02X", i, got, exp);
		oss_write(dut, i, 0);
	}

	// OSSIntStat ($200..$203) reflects raw unmasked pending even with masks=0
	dut->irq_nubus_slots = 0x21; // bits 0 and 5
	dut->irq_scsi        = 1;    // bit 9
	dut->irq_pds         = 1;    // bit 15
	dut->eval();
	CHECK(oss_read(dut, 0x200) == 0x00, "OSSIntStat $200 must be 0");
	CHECK(oss_read(dut, 0x201) == 0x00, "OSSIntStat $201 must be 0");
	CHECK(oss_read(dut, 0x202) == 0x82, "OSSIntStat $202 raw_pend[15:8]=0x%02X", oss_read(dut, 0x202));
	CHECK(oss_read(dut, 0x203) == 0x21, "OSSIntStat $203 raw_pend[7:0]=0x%02X",  oss_read(dut, 0x203));
	CHECK(dut->cpu_ipl_n == 7, "Masked IRQs must keep cpu_ipl_n == 7");

	// Priority arbitration across multiple active sources
	oss_write(dut, 0, 2);  // Slot 9 -> IPL 2
	CHECK(dut->cpu_ipl_n == (~2u & 7u), "Expected IPL 2");
	oss_write(dut, 9, 5);  // SCSI -> IPL 5
	CHECK(dut->cpu_ipl_n == (~5u & 7u), "Expected IPL 5");
	oss_write(dut, 15, 6); // PDS -> IPL 6
	CHECK(dut->cpu_ipl_n == (~6u & 7u), "Expected IPL 6");
	dut->irq_pds = 0;
	dut->eval();
	CHECK(dut->cpu_ipl_n == (~5u & 7u), "Expected fallback to IPL 5");
	dut->irq_scsi = 0;
	dut->irq_nubus_slots = 0;
	oss_write(dut, 0, 0);
	oss_write(dut, 9, 0);
	oss_write(dut, 15, 0);
	dut->eval();
	CHECK(dut->cpu_ipl_n == 7, "All IRQs cleared -> IPL 0 (ipl_n=7)");

	// POST #92 OSSIntTest: 60 Hz latch, IPL 6..1, and read/write $207 ack
	dut->oss_ext_ce_60hz = 1;
	tick(dut);
	dut->oss_ext_ce_60hz = 0;
	CHECK((oss_read(dut, 0x202) & 0x04u) == 0x04u, "60Hz latch must set raw_pend[10]");
	for (uint8_t lvl = 6; lvl >= 1; --lvl) {
		oss_write(dut, 10, lvl);
		dut->eval();
		CHECK(dut->cpu_ipl_n == (~lvl & 7u), "60Hz IPL %u mismatch, got ipl_n=%u", lvl, dut->cpu_ipl_n);
	}
	// Acknowledge via READ of $207
	uint8_t ack_val = oss_read(dut, 0x207);
	CHECK(ack_val == 0x00, "$207 read must return 0x00");
	CHECK((oss_read(dut, 0x202) & 0x04u) == 0x00u, "Read of $207 must clear 60Hz latch");
	CHECK(dut->cpu_ipl_n == 7, "IPL must clear after $207 read ack");

	// Trigger again and acknowledge via WRITE of $207
	dut->oss_ext_ce_60hz = 1;
	tick(dut);
	dut->oss_ext_ce_60hz = 0;
	CHECK((oss_read(dut, 0x202) & 0x04u) == 0x04u, "60Hz latch must re-set");
	oss_write(dut, 0x207, 0x00);
	CHECK((oss_read(dut, 0x202) & 0x04u) == 0x00u, "Write of $207 must clear 60Hz latch");

	// OSSInpStat ($206)
	dut->ext_audio_jack = 1;
	dut->scc_wr_req_pin = 0;
	CHECK(oss_read(dut, 0x206) == 0x01, "OSSInpStat ext_audio=1, scc=0");
	dut->ext_audio_jack = 0;
	dut->scc_wr_req_pin = 1;
	CHECK(oss_read(dut, 0x206) == 0x02, "OSSInpStat ext_audio=0, scc=1");

	// OSSCounter ($208..$20F) and Hold ($205 bit 0)
	auto read_counter = [&]() -> uint64_t {
		uint64_t v = 0;
		for (uint32_t off = 0x208; off <= 0x20F; ++off)
			v = (v << 8) | oss_read(dut, off);
		return v;
	};
	for (int i = 0; i < 300; ++i) {
		dut->oss_ext_ce_15m6 = 1;
		tick(dut);
		dut->oss_ext_ce_15m6 = 0;
	}
	uint64_t c0 = read_counter();
	CHECK((c0 & 0xFFu) == 0,   "OSSCounter low byte $20F must always be 0");
	CHECK((c0 >> 8) == 300ULL, "OSSCounter upper 56 bits=%llu exp=300",
	      static_cast<unsigned long long>(c0 >> 8));

	// Assert Hold ($205 = 0x01) -> latches 300 while internal counter keeps ticking
	oss_write(dut, 0x205, 0x01);
	for (int i = 0; i < 50; ++i) {
		dut->oss_ext_ce_15m6 = 1;
		tick(dut);
		dut->oss_ext_ce_15m6 = 0;
	}
	uint64_t c_held = read_counter();
	CHECK((c_held >> 8) == 300ULL, "Held OSSCounter=%llu exp=300",
	      static_cast<unsigned long long>(c_held >> 8));

	// Release Hold -> live counter should now be 350
	oss_write(dut, 0x205, 0x00);
	uint64_t c_live = read_counter();
	CHECK((c_live >> 8) == 350ULL, "Live OSSCounter after unhold=%llu exp=350",
	      static_cast<unsigned long long>(c_live >> 8));
}

void test_biu30(Vtb_bus_smoke *dut) {
	reset_dut(dut);

	// Local register ($50F1_8000): STERM asserts synchronously, reset TM == 00
	dut->cpu_fc    = 5;
	dut->cpu_addr  = 0x50F18000u;
	dut->cpu_rw    = 1;
	dut->cpu_as_n  = 0;
	dut->cpu_ds_n  = 0;
	dut->eval();
	CHECK(dut->biu_reg_sterm_n == 0, "BIU30 reg_sterm_n must assert");
	CHECK(dut->biu_reg_dout == 0,    "BIU30 reset last_tm must be 00");
	tick(dut);
	dut->cpu_rw    = 0;
	dut->cpu_wdata = 0x00000000u; // clear bus_lock
	tick(dut);
	dut->cpu_as_n = 1;
	dut->cpu_ds_n = 1;
	dut->cpu_rw   = 1;
	dut->eval();
	CHECK(dut->biu_reg_sterm_n == 1, "BIU30 reg_sterm_n must deassert");

	// Slot $0 ($F000_0000): immediate /BERR, zero slot9_req, last_tm == 2'b01
	dut->cpu_nubus_sel = 1;
	dut->cpu_addr      = 0xF0000000u;
	dut->cpu_rw        = 1;
	dut->cpu_as_n      = 0;
	dut->cpu_ds_n      = 0;
	dut->eval();
	CHECK(dut->biu_cpu_berr_n == 0, "Slot $0 must immediately assert cpu_berr_n");
	CHECK(dut->slot9_req == 0,      "Slot $0 must never issue slot9_req");
	tick(dut);
	CHECK(dut->biu_reg_dout == 1,   "Slot $0 must latch last_tm == 2'b01 (Error)");
	dut->cpu_nubus_sel = 0;
	dut->cpu_as_n      = 1;
	dut->cpu_ds_n      = 1;
	tick(dut);

	// Empty slots / Super-slot timeout ($9000_0000, $FA00_0000, $FF00_0000)
	const uint32_t empty_addrs[3] = {0x90000000u, 0xFA000000u, 0xFF000000u};
	for (uint32_t addr : empty_addrs) {
		dut->cpu_nubus_sel = 1;
		dut->cpu_addr      = addr;
		dut->cpu_rw        = 1;
		dut->cpu_as_n      = 0;
		dut->cpu_ds_n      = 0;
		dut->eval();
		CHECK(dut->biu_cpu_berr_n == 1, "Empty slot 0x%08X should not BERR immediately", addr);
		int cycles = 0;
		while (dut->biu_cpu_berr_n == 1 && cycles < 40) {
			tick(dut);
			cycles++;
		}
		CHECK(dut->biu_cpu_berr_n == 0, "Empty slot 0x%08X must BERR on timeout", addr);
		CHECK(cycles >= 12 && cycles <= 24, "Empty slot 0x%08X timeout cycles=%d", addr, cycles);
		CHECK(dut->biu_reg_dout == 2, "Empty slot 0x%08X must latch last_tm == 2'b10", addr);
		CHECK(dut->slot9_req == 0,    "Empty slot must not assert slot9_req");
		dut->cpu_nubus_sel = 0;
		dut->cpu_as_n      = 1;
		dut->cpu_ds_n      = 1;
		tick(dut);
	}

	// Slot $9 ($F900_0000..$F9FF_FFFF): verify all 16 (SIZ, A[1:0]) combinations
	struct BeCase {
		uint8_t siz;
		uint8_t a10;
		uint8_t exp_be;
	};
	const BeCase be_cases[16] = {
		{1, 0, 0x8}, {1, 1, 0x4}, {1, 2, 0x2}, {1, 3, 0x1}, // Byte
		{2, 0, 0xC}, {2, 1, 0x6}, {2, 2, 0x3}, {2, 3, 0x1}, // Word
		{3, 0, 0xE}, {3, 1, 0x7}, {3, 2, 0x3}, {3, 3, 0x1}, // 3-Byte
		{0, 0, 0xF}, {0, 1, 0x7}, {0, 2, 0x3}, {0, 3, 0x1}  // Long
	};

	for (const auto &tc : be_cases) {
		uint32_t addr  = 0xF9123450u | tc.a10;
		uint32_t wdata = 0xA1B2C3D4u;
		uint32_t rdata = 0x11223344u ^ (static_cast<uint32_t>(tc.siz) << 8) ^ tc.a10;

		// 1. Posted Slot $9 write: /DSACK0_n & /DSACK1_n release + background ce_10m pacing
		dut->cfg_nubus_fast = (tc.a10 & 1);
		dut->cpu_nubus_sel  = 1;
		dut->cpu_addr       = addr;
		dut->cpu_siz        = tc.siz;
		dut->cpu_rw         = 0; // Write
		dut->cpu_wdata      = wdata;
		dut->cpu_as_n       = 0;
		dut->cpu_ds_n       = 0;
		dut->slot9_rdata    = 0;
		dut->slot9_ack      = 0;
		dut->slot9_berr     = 0;

		tick(dut);
		if (!dut->cfg_nubus_fast) {
			CHECK(dut->biu_cpu_dsack0_n == 1, "Authentic posted Slot9 write waits 1 BCLK before dsack");
			tick(dut);
		}
		CHECK(dut->biu_cpu_dsack0_n == 0, "Posted Slot9 write must assert dsack0_n");
		CHECK(dut->biu_cpu_dsack1_n == 0, "Posted Slot9 write must assert dsack1_n immediately");
		CHECK(dut->biu_cpu_berr_n == 1,   "Posted Slot9 write must not assert berr_n");
		CHECK(dut->slot9_req == 1, "Slot9 req must assert (siz=%u a10=%u)", tc.siz, tc.a10);
		CHECK(dut->slot9_we == 1,  "Slot9 we must be 1 on write");
		CHECK(dut->slot9_addr == (addr & 0x00FFFFFCu),
		      "Slot9 addr=0x%06X exp=0x%06X", dut->slot9_addr, addr & 0x00FFFFFCu);
		CHECK(dut->slot9_be == tc.exp_be,
		      "Slot9 be=0x%X exp=0x%X (siz=%u a10=%u)", dut->slot9_be, tc.exp_be, tc.siz, tc.a10);
		CHECK(dut->slot9_wdata == wdata, "Slot9 wdata mismatch");

		// Release CPU bus while background posted write stays active
		dut->cpu_nubus_sel = 0;
		dut->cpu_as_n      = 1;
		dut->cpu_ds_n      = 1;
		dut->cpu_rw        = 1;
		dut->cpu_addr      = 0;
		dut->cpu_wdata     = 0;
		dut->eval();
		CHECK(dut->slot9_req == 1 && dut->slot9_be == tc.exp_be && dut->slot9_wdata == wdata,
		      "Posted Slot9 latch must hold req/be/wdata after CPU releases bus");

		// Slave responds with slot9_ack; slot9_req drops immediately while 2x ce_10m pacing finishes
		dut->slot9_ack = 1;
		tick(dut);
		dut->slot9_ack = 0;
		CHECK(dut->slot9_req == 0, "Slot9 req must deassert after ack");

		// 2. Immediately issue a Slot $9 read: must wait for posted write's 2x ce_10m pacing,
		//    then execute a 2x ce_10m paced NuBus read and return rdata.
		dut->cpu_nubus_sel = 1;
		dut->cpu_addr      = addr;
		dut->cpu_siz       = tc.siz;
		dut->cpu_rw        = 1; // Read
		dut->cpu_as_n      = 0;
		dut->cpu_ds_n      = 0;
		dut->slot9_rdata   = rdata;
		dut->eval();
		CHECK(dut->slot9_req == 0, "Read arriving during in-flight posted write pacing must wait");

		int wait_rd = 0;
		while (!dut->slot9_req && wait_rd < 80) {
			tick(dut);
			wait_rd++;
		}
		CHECK(dut->slot9_req == 1 && dut->slot9_we == 0, "Slot9 read req must assert after posted write finishes");
		CHECK(dut->slot9_be == tc.exp_be, "Slot9 read be mismatch");

		dut->slot9_ack = 1;
		tick(dut);
		dut->slot9_ack = 0;
		CHECK(dut->slot9_req == 0, "Slot9 read req must deassert after ack");

		int rd_pace = 0;
		while (dut->biu_cpu_dsack0_n == 1 && rd_pace < 80) {
			tick(dut);
			rd_pace++;
		}
		CHECK(dut->biu_cpu_dsack0_n == 0,  "Slot9 read must assert dsack0_n after 2x ce_10m pacing");
		CHECK(dut->biu_cpu_dsack1_n == 0,  "Slot9 read must assert dsack1_n after 2x ce_10m pacing");
		CHECK(dut->biu_cpu_berr_n == 1,    "Slot9 ack must not assert berr_n");
		CHECK(dut->biu_cpu_rdata == rdata, "Slot9 rdata mismatch");
		CHECK(dut->biu_reg_dout == 0,      "Slot9 ack must latch last_tm == 2'b00");

		// Hold bus active 1 more cycle to verify slot9_req does NOT re-fire
		tick(dut);
		CHECK(dut->slot9_req == 0, "Slot9 req must fire only once per CPU cycle");

		dut->cpu_nubus_sel = 0;
		dut->cpu_as_n      = 1;
		dut->cpu_ds_n      = 1;
		tick(dut);
	}

	// Slot $9 slave BERR (paced to ce_10m)
	dut->cfg_nubus_fast = 0;
	dut->cpu_nubus_sel  = 1;
	dut->cpu_addr       = 0xF9000100u;
	dut->cpu_siz        = 0;
	dut->cpu_rw         = 1;
	dut->cpu_as_n       = 0;
	dut->cpu_ds_n       = 0;
	tick(dut);
	CHECK(dut->slot9_req == 1, "Slot9 req must assert before slave BERR");
	dut->slot9_berr = 1;
	tick(dut);
	dut->slot9_berr = 0;
	CHECK(dut->slot9_req == 0, "Slot9 req must deassert immediately after slave BERR");
	int berr_pace = 0;
	while (dut->biu_cpu_berr_n == 1 && berr_pace < 80) {
		tick(dut);
		berr_pace++;
	}
	CHECK(dut->biu_cpu_berr_n == 0, "Slot9 slave BERR must assert cpu_berr_n after Authentic NuBus pacing");
	CHECK(dut->biu_reg_dout == 2,   "Slot9 slave BERR must latch last_tm == 2'b10");
	dut->cpu_nubus_sel = 0;
	dut->cpu_as_n      = 1;
	dut->cpu_ds_n      = 1;
	tick(dut);

	// Fast NuBus mode (cfg_nubus_fast = 1 -> 2x ce_10m pacing <= 12 clk_40 cycles)
	dut->cfg_nubus_fast = 1;
	dut->cpu_nubus_sel  = 1;
	dut->cpu_addr       = 0xF9000104u;
	dut->cpu_siz        = 0;
	dut->cpu_rw         = 1;
	dut->cpu_as_n       = 0;
	dut->cpu_ds_n       = 0;
	dut->slot9_rdata    = 0xCAFEBABEu;
	tick(dut);
	CHECK(dut->slot9_req == 1, "Fast Slot9 read req must assert");
	dut->slot9_ack = 1;
	tick(dut);
	dut->slot9_ack = 0;
	int fast_pace = 0;
	while (dut->biu_cpu_dsack0_n == 1 && fast_pace < 16) {
		tick(dut);
		fast_pace++;
	}
	CHECK(dut->biu_cpu_dsack0_n == 0 && fast_pace <= 12, "Fast Slot9 read must assert dsack0_n after 2x ce_10m");
	CHECK(dut->biu_cpu_rdata == 0xCAFEBABEu, "Fast Slot9 read rdata mismatch");
	dut->cpu_nubus_sel  = 0;
	dut->cpu_as_n       = 1;
	dut->cpu_ds_n       = 1;
	dut->cfg_nubus_fast = 0;
	tick(dut);
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	auto dut = std::make_unique<Vtb_bus_smoke>();

	test_clocks(dut.get());
	test_oss_decode(dut.get());
	test_oss_regs_and_irqs(dut.get());
	test_biu30(dut.get());

	std::printf("bus_smoke: %d checks, %d failures\n", g_checks, g_failures);
	return g_failures ? 1 : 0;
}
