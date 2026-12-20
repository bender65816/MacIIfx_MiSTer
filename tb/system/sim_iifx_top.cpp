// Full-system Verilator testbench for Macintosh IIfx (820-0318-A).
// Boots unmodified Mac IIfx 512 KB ROM + Apple Display Card 8-24 DeclROM,
// services 128 MB dual-rank SDRAM, HPS DDR3, SCSI HDDs/CD-ROM, FDHD floppies,
// and writes PNG framebuffer screenshots + 48 kHz stereo WAV audio captures.

#include "Vsim_iifx_top.h"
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
	Verilated::commandArgs(argc, argv);

	std::string rom_path, vrom_path, hdd0_path, cdrom_path, flp0_path, wav_path, final_png, png_prefix;
	uint64_t max_cycles = 40000000ULL; // 1.0s @ 40 MHz default
	int ram_cfg = 0; // 0 = 4 MB fast cold-boot Mod3Test default in sim, override with --ram-cfg 5 for 128 MB
	int mon_cfg = 0;
	int rpu_en  = 0;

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
		else if (a == "--ram-cfg" && i + 1 < argc) ram_cfg = std::atoi(argv[++i]);
		else if (a == "--mon"   && i + 1 < argc) mon_cfg = std::atoi(argv[++i]);
		else if (a == "--rpu"   && i + 1 < argc) rpu_en  = std::atoi(argv[++i]);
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
		sim.mount_slot(2, hdd0_path, true); // mount read-only in sim so test images are never mutated!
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
	bool seen_mod3_test   = false;
	bool seen_fmc_cache   = false;
	bool seen_oss_int     = false;
	bool seen_init_iop    = false;
	bool seen_init_slots  = false;
	bool seen_ram_code    = false;

	for (uint64_t c = 0; c < max_cycles; ++c) {
		sim.step_clk40();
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
			} else if (!seen_size_mem && rom_off == 0x44180u) {
				seen_size_mem = true;
				std::printf("[POST @ %8llu] Reached SizeMemory (ASC BootBeep Chord PASSED!)\n", (unsigned long long)c);
			} else if (!seen_mod3_test && rom_off == 0x414F0u) {
				seen_mod3_test = true;
				std::printf("[POST @ %8llu] Reached Mod3Test (SizeMemory & FMC Stitching PASSED!)\n", (unsigned long long)c);
			} else if (!seen_fmc_cache && rom_off == 0x42EB2u) {
				seen_fmc_cache = true;
				std::printf("[POST @ %8llu] Reached #90 FMCCacheTest (Mod3, DynBus, SCC, VIA, ASC, PRAM, FPU, #8F FMCReg PASSED!)\n", (unsigned long long)c);
			} else if (!seen_oss_int && rom_off == 0x4306Eu) {
				seen_oss_int = true;
				std::printf("[POST @ %8llu] Reached #92 OSSIntTest (#90 FMCCacheTest 32 KB L2 & #91 OSSRegTest PASSED!)\n", (unsigned long long)c);
			}
		} else if (!seen_ram_code && pc >= 0x00002000u && pc < 0x08000000u) {
			seen_ram_code = true;
			std::printf("[BOOT @ %8llu] Executing RAM/NuBus code at PC=0x%08X!\n", (unsigned long long)c, pc);
		}
		if (!seen_init_iop && in_rom && (rom_off >= 0x0B000u && rom_off <= 0x0D000u)) {
			seen_init_iop = true;
			std::printf("[BOOT @ %8llu] Entered StartInit OS Hardware Bring-Up (PC=0x%08X)!\n", (unsigned long long)c, pc);
		}
		if (!seen_init_slots && ((pc >> 24) == 0xF9)) {
			seen_init_slots = true;
			std::printf("[BOOT @ %8llu] Executing Slot $9 8-24 Video Card PrimaryInit/Driver at PC=0x%08X!\n", (unsigned long long)c, pc);
		}

		if ((c > 0) && (c % 5000000ULL == 0)) {
			std::printf("[PROGRESS %8llu clks] PC=0x%08X frames=%u sdram_errs=%u audio_samples=%zu\n",
			            (unsigned long long)c, pc, sim.frame_count,
			            sim.dut.sdram_proto_errors, sim.audio_pcm.size() / 2);
		}
	}

	if (!final_png.empty() && sim.frame_w > 0 && sim.frame_h > 0) {
		if (sim.save_current_packed_png(final_png)) {
			std::printf("[VIDEO] Saved final frame %dx%d to %s\n", sim.frame_w, sim.frame_h, final_png.c_str());
		}
	}
	if (!wav_path.empty() && !sim.audio_pcm.empty()) {
		int16_t peak = 0;
		for (int16_t s : sim.audio_pcm) {
			int16_t a = (s < 0) ? int16_t(-s) : s;
			if (a > peak) peak = a;
		}
		if (save_wav_48k(wav_path, sim.audio_pcm)) {
			std::printf("[AUDIO] Saved %zu stereo 48kHz samples to %s (peak=%d)\n",
			            sim.audio_pcm.size() / 2, wav_path.c_str(), int(peak));
		}
	}

	std::printf("[DONE] Final PC=0x%08X frames=%u sdram_proto_errors=%u\n",
	            sim.dut.dbg_pc, sim.frame_count, sim.dut.sdram_proto_errors);
	return (sim.dut.sdram_proto_errors == 0) ? 0 : 1;
}
