// Full-system Verilator testbench for Macintosh IIfx (820-0318-A).
// Boots unmodified Mac IIfx 512 KB ROM + Apple Display Card 8-24 DeclROM,
// services 128 MB dual-rank SDRAM, HPS DDR3, SCSI HDDs/CD-ROM, FDHD floppies,
// and writes PNG framebuffer screenshots + 48 kHz stereo WAV audio captures.

#include "Vsim_iifx_top.h"
#include "Vsim_iifx_top___024root.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <vector>
#include <zlib.h>

namespace {

constexpr uint32_t DDR3_WORD_BASE = 0x04800000u; // byte 0x2400_0000 >> 3
constexpr uint32_t DDR3_WORD_SPAN = 0x00200000u; // 16 MB window (2M x 64b words: 0x2400_0000..0x24FF_FFFF)

struct DdrBeat {
	uint64_t ready_tick80;
	uint64_t data;
};

static void write_be32(std::vector<uint8_t>& out, uint32_t v) {
	out.push_back(uint8_t((v >> 24) & 0xFF));
	out.push_back(uint8_t((v >> 16) & 0xFF));
	out.push_back(uint8_t((v >> 8)  & 0xFF));
	out.push_back(uint8_t( v        & 0xFF));
}

static void write_png_chunk(std::vector<uint8_t>& out, const char type[4], const uint8_t* data, size_t len) {
	write_be32(out, uint32_t(len));
	size_t crc_start = out.size();
	out.insert(out.end(), type, type + 4);
	if (len > 0) out.insert(out.end(), data, data + len);
	uLong crc = crc32(0L, Z_NULL, 0);
	crc = crc32(crc, out.data() + crc_start, uInt(4 + len));
	write_be32(out, uint32_t(crc));
}

static bool save_png_rgb24(const std::string& path, int w, int h, const std::vector<uint8_t>& rgb) {
	if (w <= 0 || h <= 0 || rgb.size() < size_t(w) * size_t(h) * 3) return false;
	std::vector<uint8_t> raw;
	raw.reserve(size_t(h) * (size_t(w) * 3 + 1));
	for (int y = 0; y < h; ++y) {
		raw.push_back(0); // filter type None
		const uint8_t* row = rgb.data() + size_t(y) * size_t(w) * 3;
		raw.insert(raw.end(), row, row + size_t(w) * 3);
	}
	uLongf comp_bound = compressBound(uLong(raw.size()));
	std::vector<uint8_t> comp(comp_bound);
	if (compress2(comp.data(), &comp_bound, raw.data(), uLong(raw.size()), 6) != Z_OK) return false;

	std::vector<uint8_t> png = {137, 80, 78, 71, 13, 10, 26, 10};
	uint8_t ihdr[13] = {
		uint8_t(w >> 24), uint8_t(w >> 16), uint8_t(w >> 8), uint8_t(w),
		uint8_t(h >> 24), uint8_t(h >> 16), uint8_t(h >> 8), uint8_t(h),
		8, 2, 0, 0, 0 // 8-bit truecolor RGB
	};
	write_png_chunk(png, "IHDR", ihdr, 13);
	write_png_chunk(png, "IDAT", comp.data(), comp_bound);
	write_png_chunk(png, "IEND", nullptr, 0);

	std::ofstream f(path, std::ios::binary);
	if (!f) return false;
	f.write(reinterpret_cast<const char*>(png.data()), std::streamsize(png.size()));
	return bool(f);
}

static bool save_wav_48k(const std::string& path, const std::vector<int16_t>& stereo_samples) {
	std::ofstream f(path, std::ios::binary);
	if (!f) return false;
	uint32_t data_bytes = uint32_t(stereo_samples.size() * sizeof(int16_t));
	uint32_t riff_size  = 36 + data_bytes;
	uint32_t rate = 48000, byte_rate = 48000 * 4;
	uint16_t fmt = 1, chans = 2, align = 4, bits = 16;
	f.write("RIFF", 4); f.write(reinterpret_cast<const char*>(&riff_size), 4);
	f.write("WAVEfmt ", 8);
	uint32_t fmt_sz = 16;
	f.write(reinterpret_cast<const char*>(&fmt_sz), 4);
	f.write(reinterpret_cast<const char*>(&fmt), 2);
	f.write(reinterpret_cast<const char*>(&chans), 2);
	f.write(reinterpret_cast<const char*>(&rate), 4);
	f.write(reinterpret_cast<const char*>(&byte_rate), 4);
	f.write(reinterpret_cast<const char*>(&align), 2);
	f.write(reinterpret_cast<const char*>(&bits), 2);
	f.write("data", 4);
	f.write(reinterpret_cast<const char*>(&data_bytes), 4);
	if (data_bytes) f.write(reinterpret_cast<const char*>(stereo_samples.data()), data_bytes);
	return bool(f);
}

static std::vector<uint8_t> load_file(const std::string& path) {
	std::ifstream f(path, std::ios::binary | std::ios::ate);
	if (!f) {
		std::fprintf(stderr, "ERROR: cannot open file: %s\n", path.c_str());
		std::exit(1);
	}
	std::streamsize sz = f.tellg();
	f.seekg(0);
	std::vector<uint8_t> buf(size_t(sz > 0 ? sz : 0));
	if (sz > 0) f.read(reinterpret_cast<char*>(buf.data()), sz);
	return buf;
}

struct SystemSim {
	Vsim_iifx_top dut;
	std::vector<uint64_t> ddr3;
	std::deque<DdrBeat> ddr3_q;

	std::vector<uint8_t> slot_imgs[7];
	bool slot_ro[7]{};
	int  sd_active = -1;
	bool sd_is_wr  = false;
	uint32_t sd_base_lba = 0;
	uint32_t sd_blks     = 0;
	uint32_t sd_word_pos = 0;
	bool sd_addr_set     = false;

	uint64_t tick80 = 0;
	uint64_t tick40 = 0;
	uint32_t audio_acc = 0;
	std::vector<int16_t> audio_pcm;

	// Video frame capture
	std::vector<uint8_t> cur_frame;
	int cur_x = 0, cur_y = 0, max_x = 0, frame_w = 0, frame_h = 0;
	bool prev_vs = false, prev_de = false;
	uint32_t frame_count = 0;
	uint64_t last_frame_hash = 0;
	std::string png_prefix;

	SystemSim() : ddr3(DDR3_WORD_SPAN, 0ULL) {
		cur_frame.resize(1280 * 1024 * 3, 0);
		dut.clk_80            = 0;
		dut.clk_40            = 0;
		dut.clk_ram_ph        = 0;
		dut.clk_vid_100       = 0;
		dut.reset             = 1;
		dut.cold_reset        = 1;
		dut.cfg_ram_size_sel  = 5; // 128 MB default
		dut.cfg_monitor_sense = 0; // 13" 640x480 default
		dut.cfg_rpu_enable    = 0;
		dut.host_timestamp    = 0x67640000ULL;
		dut.ioctl_download    = 0;
		dut.ioctl_index       = 0;
		dut.ioctl_wr          = 0;
		dut.ioctl_addr        = 0;
		dut.ioctl_dout        = 0;
		dut.ps2_key           = 0;
		dut.ps2_mouse         = 0;
		dut.uart_rxd          = 1;
		dut.uart_cts          = 0;
		dut.img_mounted       = 0;
		dut.img_readonly      = 0;
		dut.img_size          = 0;
		dut.sd_ack            = 0;
		dut.sd_buff_addr      = 0;
		dut.sd_buff_dout      = 0;
		dut.sd_buff_wr        = 0;
		dut.DDRAM_BUSY        = 0;
		dut.DDRAM_DOUT        = 0;
		dut.DDRAM_DOUT_READY  = 0;
		dut.eval();
	}

	uint32_t get_sd_lba(int s) const {
		switch (s) {
			case 0: return dut.sd_lba_0; case 1: return dut.sd_lba_1;
			case 2: return dut.sd_lba_2; case 3: return dut.sd_lba_3;
			case 4: return dut.sd_lba_4; case 5: return dut.sd_lba_5;
			default: return dut.sd_lba_6;
		}
	}
	uint8_t get_sd_cnt(int s) const {
		switch (s) {
			case 0: return dut.sd_blk_cnt_0; case 1: return dut.sd_blk_cnt_1;
			case 2: return dut.sd_blk_cnt_2; case 3: return dut.sd_blk_cnt_3;
			case 4: return dut.sd_blk_cnt_4; case 5: return dut.sd_blk_cnt_5;
			default: return dut.sd_blk_cnt_6;
		}
	}
	uint16_t get_sd_din(int s) const {
		switch (s) {
			case 0: return dut.sd_buff_din_0; case 1: return dut.sd_buff_din_1;
			case 2: return dut.sd_buff_din_2; case 3: return dut.sd_buff_din_3;
			case 4: return dut.sd_buff_din_4; case 5: return dut.sd_buff_din_5;
			default: return dut.sd_buff_din_6;
		}
	}

	void service_sd_clk40() {
		dut.sd_buff_wr = 0;
		if (sd_active < 0) {
			dut.sd_ack = 0;
			for (int s = 0; s < 7; ++s) {
				bool rd = (dut.sd_rd >> s) & 1;
				bool wr = (dut.sd_wr >> s) & 1;
				if (rd || wr) {
					sd_active   = s;
					sd_is_wr    = wr;
					sd_base_lba = get_sd_lba(s);
					sd_blks     = uint32_t(get_sd_cnt(s)) + 1u;
					sd_word_pos = 0;
					sd_addr_set = false;
					dut.sd_ack  = uint8_t(1u << s);
					break;
				}
			}
		} else {
			uint32_t total_words = sd_blks * 256u;
			auto& img = slot_imgs[sd_active];
			if (!sd_is_wr) {
				if (sd_word_pos < total_words) {
					size_t off = size_t(sd_base_lba) * 512u + sd_word_pos * 2u;
					uint8_t lo = (off < img.size()) ? img[off] : 0;
					uint8_t hi = (off + 1 < img.size()) ? img[off + 1] : 0;
					dut.sd_buff_addr = uint16_t(sd_word_pos++);
					dut.sd_buff_dout = uint16_t(lo) | (uint16_t(hi) << 8);
					dut.sd_buff_wr   = 1;
				} else {
					dut.sd_ack = 0;
					sd_active  = -1;
				}
			} else {
				if (!sd_addr_set) {
					dut.sd_buff_addr = uint16_t(sd_word_pos);
					sd_addr_set      = true;
				} else if (sd_word_pos < total_words) {
					uint16_t w = get_sd_din(sd_active);
					size_t off = size_t(sd_base_lba) * 512u + sd_word_pos * 2u;
					if (off < img.size())     img[off]     = uint8_t(w & 0xFF);
					if (off + 1 < img.size()) img[off + 1] = uint8_t(w >> 8);
					++sd_word_pos;
					if (sd_word_pos < total_words) {
						dut.sd_buff_addr = uint16_t(sd_word_pos);
					} else {
						dut.sd_ack = 0;
						sd_active  = -1;
					}
				}
			}
		}
	}

	void capture_video_pixel() {
		if (!dut.ce_pixel) return;
		bool vs = dut.vga_vs != 0;
		bool de = dut.vga_de != 0;

		if (vs && !prev_vs) {
			if (cur_y >= 64 && max_x >= 64) {
				frame_w = max_x;
				frame_h = cur_y;
				++frame_count;
				if (!png_prefix.empty()) {
					uint64_t h = 1469598103934665603ULL;
					size_t bytes = size_t(frame_w) * size_t(frame_h) * 3;
					for (size_t i = 0; i < bytes; i += 13) {
						h = (h ^ cur_frame[i]) * 1099511628211ULL;
					}
					if (h != last_frame_hash) {
						last_frame_hash = h;
						char fn[512];
						std::snprintf(fn, sizeof(fn), "%s_frame_%04u_%dx%d.png",
						              png_prefix.c_str(), frame_count, frame_w, frame_h);
						if (save_current_packed_png(fn)) {
							std::printf("[VIDEO] Saved %s (tick40=%llu, PC=0x%08X)\n",
							            fn, (unsigned long long)tick40, dut.dbg_pc);
						}
					}
				}
			}
			cur_x = 0;
			cur_y = 0;
			max_x = 0;
		}

		if (de) {
			if (cur_x < 1280 && cur_y < 1024) {
				size_t idx = (size_t(cur_y) * size_t(max_x > cur_x ? max_x : (cur_x + 1))) * 3;
				(void)idx;
			}
			// Store with dynamic stride up to 1280
			if (cur_x < 1280 && cur_y < 1024) {
				size_t p = (size_t(cur_y) * 1280u + size_t(cur_x)) * 3u;
				cur_frame[p + 0] = dut.vga_r;
				cur_frame[p + 1] = dut.vga_g;
				cur_frame[p + 2] = dut.vga_b;
			}
			++cur_x;
			if (cur_x > max_x) max_x = cur_x;
		} else if (prev_de) {
			cur_x = 0;
			++cur_y;
		}

		prev_vs = vs;
		prev_de = de;
	}

	bool save_current_packed_png(const std::string& path) const {
		if (frame_w <= 0 || frame_h <= 0) return false;
		std::vector<uint8_t> packed(size_t(frame_w) * size_t(frame_h) * 3);
		for (int y = 0; y < frame_h; ++y) {
			std::memcpy(packed.data() + size_t(y) * size_t(frame_w) * 3,
			            cur_frame.data() + size_t(y) * 1280u * 3u,
			            size_t(frame_w) * 3u);
		}
		return save_png_rgb24(path, frame_w, frame_h, packed);
	}

	void step_clk80(bool clk40_level) {
		const bool     pre_rd    = dut.DDRAM_RD != 0;
		const bool     pre_we    = dut.DDRAM_WE != 0;
		const bool     pre_busy  = dut.DDRAM_BUSY != 0;
		const uint32_t pre_addr  = dut.DDRAM_ADDR;
		const uint8_t  pre_burst = dut.DDRAM_BURSTCNT;
		const uint64_t pre_din   = dut.DDRAM_DIN;
		const uint8_t  pre_be    = dut.DDRAM_BE;

		dut.clk_80      = 1;
		dut.clk_40      = clk40_level ? 1 : 0;
		dut.clk_ram_ph  = 0;
		dut.clk_vid_100 = 1;
		dut.eval();

		capture_video_pixel();

		if ((pre_rd || pre_we) && !pre_busy) {
			if (pre_addr >= DDR3_WORD_BASE && (pre_addr + 8u) < (DDR3_WORD_BASE + DDR3_WORD_SPAN)) {
				uint32_t off = pre_addr - DDR3_WORD_BASE;
				if (pre_we) {
					uint64_t cur = ddr3[off];
					for (int b = 0; b < 8; ++b) {
						if ((pre_be >> b) & 1u) {
							uint64_t mask = 0xFFULL << (8 * b);
							cur = (cur & ~mask) | (pre_din & mask);
						}
					}
					ddr3[off] = cur;
				} else {
					uint32_t len = (pre_burst == 0) ? 1u : pre_burst;
					uint64_t rdy = tick80 + 2ULL;
					if (!ddr3_q.empty() && ddr3_q.back().ready_tick80 >= rdy)
						rdy = ddr3_q.back().ready_tick80 + 1ULL;
					for (uint32_t i = 0; i < len; ++i)
						ddr3_q.push_back(DdrBeat{rdy + i, ddr3[off + i]});
				}
			}
		}

		if (!ddr3_q.empty() && ddr3_q.front().ready_tick80 <= tick80) {
			dut.DDRAM_DOUT_READY = 1;
			dut.DDRAM_DOUT       = ddr3_q.front().data;
			ddr3_q.pop_front();
		} else {
			dut.DDRAM_DOUT_READY = 0;
			dut.DDRAM_DOUT       = 0;
		}

		if (clk40_level) {
			service_sd_clk40();
			audio_acc += 3;
			if (audio_acc >= 2500) {
				audio_acc -= 2500;
				audio_pcm.push_back(int16_t(dut.audio_l));
				audio_pcm.push_back(int16_t(dut.audio_r));
			}
		}

		dut.clk_80      = 0;
		dut.clk_ram_ph  = 1;
		dut.clk_vid_100 = 0;
		dut.eval();

		++tick80;
	}

	void step_clk40() {
		step_clk80(true);
		step_clk80(false);
		++tick40;
	}

	void download_ioctl(uint16_t index, const std::vector<uint8_t>& bytes) {
		dut.ioctl_download = 1;
		dut.ioctl_index    = index;
		dut.ioctl_wr       = 0;
		step_clk40();

		for (size_t i = 0; i < bytes.size(); i += 2) {
			uint8_t lo = bytes[i];
			uint8_t hi = (i + 1 < bytes.size()) ? bytes[i + 1] : 0;
			while (dut.ioctl_wait) step_clk40();
			dut.ioctl_addr = uint32_t(i);
			dut.ioctl_dout = uint16_t(lo) | (uint16_t(hi) << 8);
			dut.ioctl_wr   = 1;
			step_clk40();
			dut.ioctl_wr   = 0;
			step_clk40();
		}
		while (dut.ioctl_wait) step_clk40();
		dut.ioctl_download = 0;
		for (int i = 0; i < 8; ++i) step_clk40();
	}

	void mount_slot(int slot, const std::string& path, bool readonly_flag = false) {
		slot_imgs[slot]  = load_file(path);
		slot_ro[slot]    = readonly_flag;
		dut.img_readonly = readonly_flag ? 1 : 0;
		dut.img_size     = slot_imgs[slot].size();
		dut.img_mounted  = uint8_t(1u << slot);
		for (int i = 0; i < 4; ++i) step_clk40();
		dut.img_mounted  = 0;
		for (int i = 0; i < 8; ++i) step_clk40();
	}
};

} // namespace

int main(int argc, char** argv) {
	std::setvbuf(stdout, nullptr, _IONBF, 0);
	Verilated::commandArgs(argc, argv);

	std::string rom_path, vrom_path, hdd0_path, cdrom_path, flp0_path, wav_path, final_png, png_prefix;
	uint64_t max_cycles = 40000000ULL; // 1.0s @ 40 MHz default
	uint64_t warm_reset_at = 0;
	int ram_cfg = 0; // 0 = 4 MB fast cold-boot Mod3Test default in sim, override with --ram-cfg 5 for 128 MB
	int mon_cfg = 0;
	int rpu_en  = 0;
	bool fast_post  = false;
	bool trace_swim = false;
	bool test_poff  = false;

	for (int i = 1; i < argc; ++i) {
		std::string a = argv[i];
		if (a == "--rom"        && i + 1 < argc) rom_path   = argv[++i];
		else if (a == "--vrom"  && i + 1 < argc) vrom_path  = argv[++i];
		else if (a == "--hdd0"  && i + 1 < argc) hdd0_path  = argv[++i];
		else if (a == "--cdrom" && i + 1 < argc) cdrom_path = argv[++i];
		else if (a == "--flp0"  && i + 1 < argc) flp0_path  = argv[++i];
		else if (a == "--wav"   && i + 1 < argc) wav_path   = argv[++i];
		else if (a == "--png"   && i + 1 < argc) final_png  = argv[++i];
		else if (a == "--png-prefix" && i + 1 < argc) png_prefix = argv[++i];
		else if (a == "--cycles" && i + 1 < argc) max_cycles = std::strtoull(argv[++i], nullptr, 0);
		else if (a == "--warm-reset-at" && i + 1 < argc) warm_reset_at = std::strtoull(argv[++i], nullptr, 0);
		else if (a == "--ram-cfg" && i + 1 < argc) ram_cfg = std::atoi(argv[++i]);
		else if (a == "--mon"   && i + 1 < argc) mon_cfg = std::atoi(argv[++i]);
		else if (a == "--rpu"   && i + 1 < argc) rpu_en  = std::atoi(argv[++i]);
		else if (a == "--fast-post") fast_post = true;
		else if (a == "--trace-swim") trace_swim = true;
		else if (a == "--test-power-off") test_poff = true;
	}

	if (test_poff) {
		std::printf("[POFF-TEST] Verifying OSSRomCntl[7] soft power-off reset hold, black video sync & OSD reset wake...\n");
		std::vector<uint8_t> mini_rom(256, 0x4E); // fill with 0x4E71 NOPs
		for (size_t i = 0; i < mini_rom.size(); i += 2) {
			mini_rom[i]     = 0x4E;
			mini_rom[i + 1] = 0x71;
		}
		auto put32 = [&](size_t off, uint32_t v) {
			mini_rom[off + 0] = uint8_t((v >> 24) & 0xFF);
			mini_rom[off + 1] = uint8_t((v >> 16) & 0xFF);
			mini_rom[off + 2] = uint8_t((v >> 8)  & 0xFF);
			mini_rom[off + 3] = uint8_t( v        & 0xFF);
		};
		auto put16 = [&](size_t off, uint16_t v) {
			mini_rom[off + 0] = uint8_t((v >> 8) & 0xFF);
			mini_rom[off + 1] = uint8_t( v       & 0xFF);
		};
		put32(0x00, 0x00010000u); // Initial SSP
		put32(0x04, 0x40800020u); // Initial PC
		// 0x20: MOVE.B #$80, ($50F1A204).L -> soft power-off request
		put16(0x20, 0x13FC); put16(0x22, 0x0080); put32(0x24, 0x50F1A204u);
		// 0x28..0x3F: NOP sled + canary PC at 0x40800040 that must never be reached
		put16(0x40, 0x60FE); // BRA.S *

		SystemSim psim;
		psim.dut.cfg_ram_size_sel  = 0;
		psim.dut.cfg_monitor_sense = 0;
		psim.dut.cfg_rpu_enable    = 0;
		for (int i = 0; i < 16; ++i) psim.step_clk40();
		psim.dut.cold_reset = 0;
		psim.download_ioctl(0, mini_rom);
		for (int i = 0; i < 8000; ++i) psim.step_clk40();
		psim.dut.reset = 0;

		bool saw_poff = false;
		bool hit_canary = false;
		for (int c = 0; c < 4000; ++c) {
			psim.step_clk40();
			if (psim.dut.dbg_pc >= 0x40800038u && psim.dut.dbg_pc <= 0x40800050u)
				hit_canary = true;
			if (psim.dut.power_off_req) {
				saw_poff = true;
				break;
			}
		}
		if (!saw_poff || hit_canary) {
			std::fprintf(stderr, "FAIL: power_off_req not latched (%d) or CPU ran past shutdown (%d, PC=0x%08X)\n",
			             int(saw_poff), int(hit_canary), psim.dut.dbg_pc);
			return 1;
		}

		// Settle 16 clk_40 cycles, reset frame counter, then run >2 full 640x480@60Hz frames (1,500,000 clk_40)
		for (int c = 0; c < 16; ++c) psim.step_clk40();
		uint32_t frames_before = psim.frame_count;
		uint32_t frozen_pc     = psim.dut.dbg_pc;
		bool poff_dropped   = false;
		bool cpu_bus_active = false;
		bool video_nonzero  = false;
		bool audio_nonzero  = false;
		for (int c = 0; c < 2000000; ++c) {
			psim.step_clk40();
			if (!psim.dut.power_off_req) poff_dropped = true;
			if (psim.dut.dbg_pc != frozen_pc || psim.dut.DDRAM_RD || psim.dut.DDRAM_WE) cpu_bus_active = true;
			if (psim.dut.vga_r != 0 || psim.dut.vga_g != 0 || psim.dut.vga_b != 0) video_nonzero = true;
			if (psim.dut.audio_l != 0 || psim.dut.audio_r != 0) audio_nonzero = true;
		}
		uint32_t black_frames = psim.frame_count - frames_before;
		if (poff_dropped || cpu_bus_active || video_nonzero || audio_nonzero ||
		    black_frames < 2 || psim.frame_w != 640 || psim.frame_h != 480) {
			std::fprintf(stderr,
			             "FAIL: power-off hold check failed (dropped=%d bus=%d rgb=%d aud=%d frames=%u %dx%d)\n",
			             int(poff_dropped), int(cpu_bus_active), int(video_nonzero), int(audio_nonzero),
			             black_frames, psim.frame_w, psim.frame_h);
			return 1;
		}

		// Simulate OSD 'Apply and reset': pulse dut.reset=1 for 64 clk_40 cycles, then release
		psim.dut.reset = 1;
		for (int c = 0; c < 64; ++c) psim.step_clk40();
		if (psim.dut.power_off_req) {
			std::fprintf(stderr, "FAIL: OSD reset did not clear power_off_req\n");
			return 1;
		}
		psim.dut.reset = 0;
		bool rebooted_and_poff_again = false;
		for (int c = 0; c < 4000; ++c) {
			psim.step_clk40();
			if (psim.dut.power_off_req) {
				rebooted_and_poff_again = true;
				break;
			}
		}
		if (!rebooted_and_poff_again || psim.dut.sdram_proto_errors != 0) {
			std::fprintf(stderr, "FAIL: CPU did not reboot cleanly after OSD reset (reboot=%d sdram_err=%u)\n",
			             int(rebooted_and_poff_again), psim.dut.sdram_proto_errors);
			return 1;
		}
		std::printf("PASS: soft power-off latched reset, scanned %u pure-black 640x480 frames, and rebooted on OSD reset!\n",
		            black_frames);
		return 0;
	}

	if (rom_path.empty()) {
		std::fprintf(stderr, "Usage: Vsim_iifx_top --rom <Mac-IIfx.rom> [--vrom <8-24.rom>] [--hdd0 <hd.dsk>] [--cycles N]\n");
		return 1;
	}

	SystemSim sim;
	sim.dut.cfg_ram_size_sel  = ram_cfg & 7;
	sim.dut.cfg_monitor_sense = mon_cfg & 7;
	sim.dut.cfg_rpu_enable    = rpu_en ? 1 : 0;
	sim.png_prefix            = png_prefix;

	// Fix stride in live capture_video_pixel so frame PNGs use 1280 row stride cleanly
	for (int i = 0; i < 16; ++i) sim.step_clk40();
	sim.dut.cold_reset = 0;
	// Keep reset=1 during ROM download, just like MacIIfx.sv!
	std::printf("[SIM] Downloading System ROM (%s)...\n", rom_path.c_str());
	sim.download_ioctl(0, load_file(rom_path));
	if (!vrom_path.empty()) {
		std::printf("[SIM] Downloading 8-24 Video DeclROM (%s)...\n", vrom_path.c_str());
		sim.download_ioctl(1, load_file(vrom_path));
	}

	// Wait for 128 MB dual-rank SDRAM controller startup (~12,500 clk_80 cycles)
	for (int i = 0; i < 8000; ++i) sim.step_clk40();
	sim.dut.reset = 0;

	if (!hdd0_path.empty()) {
		std::printf("[SIM] Mounting SCSI ID 0 HDD (%s)...\n", hdd0_path.c_str());
		sim.mount_slot(2, hdd0_path, false); // in-RAM vector copy; disk file is never modified
	}
	if (!cdrom_path.empty()) {
		std::printf("[SIM] Mounting SCSI ID 3 CD-ROM (%s)...\n", cdrom_path.c_str());
		sim.mount_slot(5, cdrom_path, true);
	}
	if (!flp0_path.empty()) {
		std::printf("[SIM] Mounting FDHD Floppy 1 (%s)...\n", flp0_path.c_str());
		sim.mount_slot(0, flp0_path, true);
	}

	std::printf("[SIM] Running for %llu clk_40 cycles (ram_cfg=%d, mon=%d, rpu=%d)...\n",
	            (unsigned long long)max_cycles, ram_cfg, mon_cfg, rpu_en);

	// Track key Mac-IIfx.rom ($067C / $4147DD77) milestone PCs!
	bool seen_start_test1 = false;
	bool seen_rom_test    = false;
	bool seen_boot_beep   = false;
	bool seen_size_mem    = false;
	bool seen_size_done   = false;
	uint32_t mod3_chunks  = 0;
	bool in_mod3_call     = false;
	bool seen_dyn_bus     = false;
	bool seen_copy_vecs   = false;
	uint32_t seen_nc_mask = 0;
	bool seen_sad_mac     = false;
	uint32_t nc_fail_cnt  = 0;
	uint32_t exc_cnt      = 0;
	uint32_t last_nc_id   = 0;
	bool seen_init_iop    = false;
	bool seen_init_slots  = false;
	bool seen_ram_code    = false;
	bool seen_scsi_drv    = false;
	bool seen_boot_drv    = false;
	bool seen_sony_pre    = false;
	bool seen_sony_post   = false;
	bool fast_patched     = false;
	uint64_t orig_ddr_m = 0, orig_ddr_b = 0, orig_ddr_s = 0, orig_ddr_r = 0;

	struct NcEntry { uint32_t off; uint16_t id; const char* name; };
	static const NcEntry nc_tests[] = {
		{0x41B9Au, 0x84, "SCCRegTest"},
		{0x41C7Eu, 0x86, "SCCTimerTest"},
		{0x41B08u, 0x85, "SCCLoopTest"},
		{0x41D7Eu, 0x87, "VIATest (10x60Hz vs VIA1 T1)"},
		{0x41F32u, 0x88, "TestSCSI"},
		{0x4201Au, 0x89, "TestASC"},
		{0x42160u, 0x8A, "PramTest"},
		{0x421EAu, 0x8B, "TestRBV"},
		{0x42344u, 0x8C, "TestSWIM"},
		{0x42632u, 0x8D, "Float_Test (MC68882)"},
		{0x42DC8u, 0x8E, "TestPGC"},
		{0x42E34u, 0x8F, "FMCRegTest"},
		{0x42EB2u, 0x90, "FMCCacheTest (32KB L2 + OSS MAP1)"},
		{0x42FC4u, 0x91, "OSSRegTest"},
		{0x4306Eu, 0x92, "OSSIntTest (60Hz IPL 6..1)"},
		{0x430DCu, 0x93, "RPUTest"}
	};

	uint32_t prev_rom_off = 0xFFFFFFFFu;
	uint64_t prev_swim_sig = 0xFFFFFFFFFFFFFFFFULL;
	uint32_t swim_log_cnt  = 0;
	uint8_t  prev_m202     = 0;
	uint8_t  prev_m302     = 0;
	for (uint64_t c = 0; c < max_cycles; ++c) {
		if (warm_reset_at > 0 && c == warm_reset_at) {
			std::printf("[WARM-RESET @ %8llu] Asserting 1024-cycle warm reset (PC=0x%08X)...\n",
			            (unsigned long long)c, sim.dut.dbg_pc);
			if (fast_patched) {
				sim.ddr3[0x00100000u + (0x414F0u >> 3)] = orig_ddr_m;
				sim.ddr3[0x00100000u + (0x070F0u >> 3)] = orig_ddr_b;
				sim.ddr3[0x00100000u + (0x07860u >> 3)] = orig_ddr_s;
				sim.ddr3[0x00100000u + (0x07A50u >> 3)] = orig_ddr_r;
				fast_patched = false;
			}
			sim.dut.reset = 1;
			seen_start_test1 = false;
			seen_rom_test    = false;
			seen_boot_beep   = false;
			seen_size_mem    = false;
			seen_size_done   = false;
			seen_dyn_bus     = false;
			seen_copy_vecs   = false;
			seen_init_iop    = false;
			seen_init_slots  = false;
			seen_ram_code    = false;
		} else if (warm_reset_at > 0 && c == warm_reset_at + 1024ULL) {
			std::printf("[WARM-RESET @ %8llu] Releasing warm reset!\n", (unsigned long long)c);
			sim.dut.reset = 0;
		}
		sim.step_clk40();
		if (trace_swim && ((c & 15ULL) == 0)) {
			auto* r = sim.dut.rootp;
			uint8_t m202 = r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0202];
			uint8_t m302 = r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0302];
			if (m202 != prev_m202) {
				std::printf("[SWIM-CMD @ %9llu] $0202 %02X->%02X msg:", (unsigned long long)c, prev_m202, m202);
				for (int k = 0; k < 20; ++k)
					std::printf(" %02X", unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0240 + k]));
				std::printf("\n");
				prev_m202 = m202;
			}
			if (m302 != prev_m302) {
				std::printf("[SWIM-EVT @ %9llu] $0302 %02X->%02X evt:", (unsigned long long)c, prev_m302, m302);
				for (int k = 0; k < 20; ++k)
					std::printf(" %02X", unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0340 + k]));
				std::printf("\n");
				prev_m302 = m302;
			}
		}
		if (rpu_en) {
			auto* r = sim.dut.rootp;
			static uint8_t prev_rpu_irq = 0;
			uint8_t cur_rpu_irq = r->sim_iifx_top__DOT__u_machine__DOT__rpu__DOT__rpu_irq;
			if (cur_rpu_irq != prev_rpu_irq) {
				std::printf("[RPU-IRQ @ %9llu] rpu_irq %u->%u PC=0x%08X fmc_cfg=0x%04X wwp=%u cam_valid=0x%02X\n",
				            (unsigned long long)c, prev_rpu_irq, cur_rpu_irq, sim.dut.dbg_pc,
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__fmc__DOT__active_cfg),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__rpu__DOT__wwp_mode),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__rpu__DOT__cam_valid));
				prev_rpu_irq = cur_rpu_irq;
			}
		}
		if (trace_swim && c >= 116480000ULL && prev_m202 == 0x02 && swim_log_cnt < 800) {
			auto* r = sim.dut.rootp;
			uint8_t str_st  = r->sim_iifx_top__DOT__u_machine__DOT__floppy__DOT__str_st;
			uint8_t p_pulse = r->sim_iifx_top__DOT__u_machine__DOT__swim_p_cs_pulse;
			uint8_t dma_en  = r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__dma1_en;
			uint8_t d1_pend = r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__dma1_int_pend;
			uint8_t is_wr   = r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__pb_is_wr;
			uint8_t p_addr  = r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__pb_addr_r;
			uint8_t p_val   = is_wr ? r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__pb_wdata_r
			                        : r->sim_iifx_top__DOT__u_machine__DOT__floppy__DOT__periph_rdata_c;
			static uint8_t prev_d1_pend = 0;
			bool interesting_bus = p_pulse && !( !is_wr && p_addr == 0xFu && ((p_val & 0x80u) == 0) );
			if (interesting_bus || (d1_pend != prev_d1_pend)) {
				prev_d1_pend = d1_pend;
				++swim_log_cnt;
				std::printf("[SWIM-BUS @ %9llu] IOP1=%04X %s $F04%X=%02X str=%u/%u cnt=%u fifo=%u err=%02X ioctl=%02X imsk=%02X d1=%u(cnt=%04X,pend=%u)\n",
				            (unsigned long long)c,
				            unsigned(sim.dut.dbg_iop1_pc),
				            is_wr ? "WR" : "RD",
				            unsigned(p_addr),
				            unsigned(p_val),
				            unsigned(str_st),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__floppy__DOT__str_sec),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__floppy__DOT__str_cnt),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__floppy__DOT__fifo_count),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__floppy__DOT__r_error),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__io_ctrl_reg),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__int_mask),
				            unsigned(dma_en),
				            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__dma1_cnt),
				            unsigned(d1_pend));
			}
		}
		uint32_t pc = sim.dut.dbg_pc;
		uint32_t rom_off = pc & 0x0007FFFFu;
		bool in_rom = ((pc >> 28) == 0x4);

		if (in_rom) {
			if (!seen_start_test1 && rom_off == 0x4114Au) {
				seen_start_test1 = true;
				std::printf("[POST @ %8llu] Reached StartTest1 (Phase A Discovery PASSED!)\n", (unsigned long long)c);
			} else if (!seen_rom_test && rom_off == 0x41778u) {
				seen_rom_test = true;
				std::printf("[POST @ %8llu] Reached StartUpROMTest (SCC IOP Bypass Boot PASSED!)\n", (unsigned long long)c);
			} else if (!seen_boot_beep && rom_off == 0x07052u) {
				seen_boot_beep = true;
				std::printf("[POST @ %8llu] Reached BootBeep (512 KB ROM Checksum $4147DD77 PASSED!)\n", (unsigned long long)c);
				if (fast_post && !fast_patched) {
					uint32_t midx = 0x00100000u + (0x414F0u >> 3);
					uint32_t bidx = 0x00100000u + (0x070F0u >> 3);
					uint32_t sidx = 0x00100000u + (0x07860u >> 3);
					uint32_t ridx = 0x00100000u + (0x07A50u >> 3);
					orig_ddr_m = sim.ddr3[midx];
					orig_ddr_b = sim.ddr3[bidx];
					orig_ddr_s = sim.ddr3[sidx];
					orig_ddr_r = sim.ddr3[ridx];
					// Short-circuit Mod3Test at 0x408414F0 (4286 4ED6 = clr.l d6; jmp (fp)) across all RAM sizes
					sim.ddr3[midx] = (sim.ddr3[midx] & 0x00000000FFFFFFFFULL) | (0x42864ED6ULL << 32);
					// After BootBeep initializes ASC regs, return early at 0x408070F0 (4ED6 = jmp (fp))
					sim.ddr3[bidx] = (sim.ddr3[bidx] & 0x0000FFFFFFFFFFFFULL) | (0x4ED6ULL << 48);
					// Shorten empty-ID SCSISelect 250ms loop at 0x40807860 (7240 4E71 = moveq #64,d1; nop)
					sim.ddr3[sidx] = (sim.ddr3[sidx] & 0x00000000FFFFFFFFULL) | (0x72404E71ULL << 32);
					// Shorten 500ms SCSI reset delay at 0x40807A52 (muluw #500,d0 -> muluw #1,d0)
					sim.ddr3[ridx] = (sim.ddr3[ridx] & 0xFFFFFFFF0000FFFFULL) | (0x0001ULL << 16);
					fast_patched = true;
					std::printf("[FAST-POST] Shortened Mod3Test, BootBeep wait, SCSI reset wait, and empty-SCSI timeout!\n");
				}
			} else if (!seen_size_mem && rom_off == 0x44180u) {
				seen_size_mem = true;
				std::printf("[POST @ %8llu] Reached SizeMemory (ASC BootBeep Chord PASSED!)\n", (unsigned long long)c);
			} else if (!seen_size_done && rom_off == 0x41286u) {
				seen_size_done = true;
				std::printf("[POST @ %8llu] Returned from SizeMemory -> 0x40841286!\n", (unsigned long long)c);
			} else if (!in_mod3_call && rom_off == 0x414F0u) {
				in_mod3_call = true;
				++mod3_chunks;
				std::printf("[POST @ %8llu] Entering Mod3Test chunk #%u...\n", (unsigned long long)c, mod3_chunks);
			} else if (in_mod3_call && rom_off == 0x412E4u) {
				in_mod3_call = false;
				std::printf("[POST @ %8llu] Completed Mod3Test chunk #%u!\n", (unsigned long long)c, mod3_chunks);
			} else if (!seen_dyn_bus && rom_off == 0x4192Au) {
				seen_dyn_bus = true;
				std::printf("[POST @ %8llu] Reached DynamicBusSizingTest (All Mod3Test Chunks PASSED!)\n", (unsigned long long)c);
			} else if (!seen_copy_vecs && rom_off == 0x41470u) {
				seen_copy_vecs = true;
				std::printf("[POST @ %8llu] Reached CopyVectorsToRAM (DynamicBusSizingTest PASSED!)\n", (unsigned long long)c);
			} else if (!seen_sad_mac && (rom_off == 0x43150u || rom_off == 0x4315Au)) {
				seen_sad_mac = true;
				std::printf("[POST ERROR @ %8llu] *** ENTERED SAD MAC / CRITICAL ERROR HANDLER (PC=0x%08X)! ***\n",
				            (unsigned long long)c, pc);
			} else if (rom_off == 0x42BBCu && prev_rom_off != 0x42BBCu && prev_rom_off != 0x42BBAu) {
				std::printf("[TRACE #8D  @ %8llu] Float_Test early exit at PC=0x%08X (from 0x408%05X)\n", (unsigned long long)c, pc, prev_rom_off);
			} else if (rom_off == 0x430AEu && prev_rom_off != 0x430AEu) {
				std::printf("[TRACE #92  @ %8llu] OSSIntTest timeout at PC=0x%08X\n", (unsigned long long)c, pc);
			} else if (rom_off == 0x43132u && prev_rom_off != 0x43132u) {
				std::printf("[TRACE #93  @ %8llu] RPUTest failure at PC=0x%08X\n", (unsigned long long)c, pc);
			} else if (rom_off == 0x4324Cu && prev_rom_off != 0x4324Cu && nc_fail_cnt < 16) {
				++nc_fail_cnt;
				std::printf("[POST WARN  @ %8llu] *** Non-Critical POST Test #%02X FAILED (logged to PRAM at 0x4084324C)! ***\n",
				            (unsigned long long)c, last_nc_id);
			} else if (rom_off >= 0x40FF0u && rom_off <= 0x41148u && prev_rom_off != rom_off && exc_cnt < 12) {
				++exc_cnt;
				std::printf("[POST EXC   @ %8llu] POST ROM Exception Stub hit at PC=0x%08X!\n",
				            (unsigned long long)c, pc);
			}

			for (size_t ti = 0; ti < sizeof(nc_tests)/sizeof(nc_tests[0]); ++ti) {
				if (!(seen_nc_mask & (1u << ti)) && rom_off == nc_tests[ti].off) {
					seen_nc_mask |= (1u << ti);
					last_nc_id = nc_tests[ti].id;
					std::printf("[POST @ %8llu] Running NCTest #%02X: %s\n",
					            (unsigned long long)c, nc_tests[ti].id, nc_tests[ti].name);
				}
			}
			if (seen_copy_vecs && rom_off == 0x41354u && !(seen_nc_mask & (1u << 31))) {
				seen_nc_mask |= (1u << 31);
				std::printf("[POST @ %8llu] *** ALL NON-CRITICAL POST TESTS COMPLETED (fail_cnt=%u)! ***\n",
				            (unsigned long long)c, nc_fail_cnt);
			}
		} else if (!seen_ram_code && pc >= 0x00002000u && pc < 0x08000000u) {
			seen_ram_code = true;
			std::printf("[BOOT @ %8llu] Executing RAM/NuBus code at PC=0x%08X!\n", (unsigned long long)c, pc);
		}
		if (!seen_init_iop && in_rom && (rom_off >= 0x0B000u && rom_off <= 0x0D000u)) {
			seen_init_iop = true;
			std::printf("[BOOT @ %8llu] Entered StartInit OS Hardware Bring-Up (PC=0x%08X)!\n", (unsigned long long)c, pc);
		}
		if (!seen_scsi_drv && in_rom && rom_off == 0x072CCu) {
			seen_scsi_drv = true;
			std::printf("[BOOT @ %8llu] Loaded & Checksum-Verified SCSI Driver -> jsr (a3) (PC=0x%08X)!\n", (unsigned long long)c, pc);
		}
		if (!seen_boot_drv && in_rom && rom_off == 0x015DCu) {
			seen_boot_drv = true;
			std::printf("[BOOT @ %8llu] Mounted SCSI BootDrive -> loading HFS Boot Blocks (PC=0x%08X)!\n", (unsigned long long)c, pc);
		}
		if (!seen_init_slots && ((pc >> 24) == 0xF9)) {
			seen_init_slots = true;
			std::printf("[BOOT @ %8llu] Executing Slot $9 8-24 Video Card PrimaryInit/Driver at PC=0x%08X!\n", (unsigned long long)c, pc);
		}

		if (trace_swim && in_rom && !seen_sony_pre && rom_off == 0x010F4u) {
			seen_sony_pre = true;
			auto* r = sim.dut.rootp;
			std::printf("[SONY-PRE @ %9llu] Entering InitSony (0x408010F4)! IOP1 $4ED7=%02X $4EF4=%02X %02X %02X %02X\n",
			            (unsigned long long)c,
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4ED7]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF4]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF5]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF6]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF7]));
		}
		if (trace_swim && in_rom && !seen_sony_post && rom_off == 0x01138u) {
			seen_sony_post = true;
			auto* r = sim.dut.rootp;
			std::printf("[SONY-POST @ %9llu] Returned from _Open(.Sony)! IOP1 $4ED7=%02X $4EF4=%02X %02X %02X %02X $0202=%02X $0302=%02X\n",
			            (unsigned long long)c,
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4ED7]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF4]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF5]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF6]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x4EF7]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0202]),
			            unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0302]));
			std::printf("  IOP1 $0240..$024F:");
			for (int k = 0; k < 16; ++k)
				std::printf(" %02X", unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0240 + k]));
			std::printf("\n  IOP1 $0340..$034F:");
			for (int k = 0; k < 16; ++k)
				std::printf(" %02X", unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x0340 + k]));
			std::printf("\n  IOP1 $7CC0..$7CE3:");
			for (int k = 0; k < 0x24; ++k)
				std::printf(" %02X", unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x7CC0 + k]));
			std::printf("\n  IOP1 $7D00..$7D3F:");
			for (int k = 0; k < 0x40; k += 2)
				std::printf(" %04X", unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x7D00 + k]) |
				                     (unsigned(r->sim_iifx_top__DOT__u_machine__DOT__iop1_swim__DOT__sram[0x7D01 + k]) << 8));
			std::printf("\n");
		}
		if ((c > 0) && (c % 5000000ULL == 0)) {
			std::printf("[PROGRESS %8llu clks] PC=0x%08X IOP0=0x%04X IOP1=0x%04X frames=%u sdram_errs=%u audio_samples=%zu\n",
			            (unsigned long long)c, pc, sim.dut.dbg_iop0_pc, sim.dut.dbg_iop1_pc,
			            sim.frame_count, sim.dut.sdram_proto_errors, sim.audio_pcm.size() / 2);
		}
		prev_rom_off = in_rom ? rom_off : 0xFFFFFFFFu;
	}

	if (!final_png.empty() && sim.frame_w > 0 && sim.frame_h > 0) {
		if (sim.save_current_packed_png(final_png)) {
			std::printf("[VIDEO] Saved final frame %dx%d to %s\n", sim.frame_w, sim.frame_h, final_png.c_str());
		}
	}
	if (!wav_path.empty() && !sim.audio_pcm.empty()) {
		int16_t peak = 0;
		int64_t sum = 0;
		for (int16_t s : sim.audio_pcm) {
			int16_t a = (s < 0) ? int16_t(-s) : s;
			if (a > peak) peak = a;
			sum += s;
		}
		double dc_mean = double(sum) / double(sim.audio_pcm.size());
		if (save_wav_48k(wav_path, sim.audio_pcm)) {
			std::printf("[AUDIO] Saved %zu stereo 48kHz samples to %s (peak=%d, dc_mean=%.1f)\n",
			            sim.audio_pcm.size() / 2, wav_path.c_str(), int(peak), dc_mean);
		}
	}

	std::printf("[DONE] Final PC=0x%08X frames=%u sdram_proto_errors=%u\n",
	            sim.dut.dbg_pc, sim.frame_count, sim.dut.sdram_proto_errors);
	return (sim.dut.sdram_proto_errors == 0) ? 0 : 1;
}
