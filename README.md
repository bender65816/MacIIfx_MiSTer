# MacIIfx_MiSTer

Apple Macintosh IIfx (820-0318-A, March 1990) and Macintosh Display Card 8•24 (820-0396, NuBus Slot 9) core for MiSTer FPGA (DE10-Nano, Cyclone V SE 5CSEBA6U23I7).

Built from original Apple and Motorola hardware documentation, schematics, ASIC specifications, and IC datasheets. Runs unmodified Macintosh IIfx system firmware (ROM version 067C, checksum 4147DD77), passes all critical and non-critical Power-On Self-Tests (POST), and boots Classic Mac OS (System 6.0.7, System 7.1, System 7.5.5) and Apple A/UX 3.0.1 (SVR2 mc68030).

## Quick Start

1. Copy `MacIIfx_YYYYMMDD.rbf` from `releases/` to `/media/fat/_Computer/`.
2. Create `/media/fat/games/MacIIfx/` and place the firmware at `/media/fat/games/MacIIfx/boot.rom`:
   - Combined image (recommended): concatenate the unmodified 512 KB Macintosh IIfx System ROM (524,288 bytes, ROM 067C, checksum 4147DD77) followed immediately by the Macintosh Display Card 8•24 Declaration ROM (341-0868, 16,384 or 32,768 bytes):
     ```sh
     cat Mac-IIfx.rom mac-ii-display-card-8-24.rom > boot.rom
     ```
   - Separate ROMs: place the 512 KB Macintosh IIfx ROM at `/media/fat/games/MacIIfx/boot.rom` and load the 8•24 Declaration ROM from the OSD (Load 8-24 Video ROM).
3. Launch MacIIfx from the Computer menu, open the OSD (F12), mount floppy, SCSI hard disk, or CD-ROM images, and reset if media were mounted after ROM boot started.

## OSD Options

| Option | Values | Notes |
| --- | --- | --- |
| Floppy 1 / Floppy 2 | .dsk, .img, .dc42 | Dual internal FDHD drives (400 KB / 800 KB GCR, 720 KB / 1.44 MB MFM) |
| SCSI ID 0 / 1 / 2 HDD | .img, .vhd, .dav, .hd | Raw SCSI hard disk images |
| SCSI ID 3 CD-ROM | .iso, .toast | AppleCD 300 2048-byte sector CD-ROM |
| Memory Size | 128 MB, 64 MB, 32 MB, 16 MB, 8 MB, 4 MB | 128 MB requires a dual-rank 128 MB SDRAM module; match or stay below installed SDRAM |
| Monitor (8-24) | 640x480 to 1152x870, Portrait, NTSC, PAL | Apple monitor sense strap on JMFB; cold-reset after changing |
| RAM Parity (RPU) | Off, On | Optional parity ASIC at 0x50F1E000; cold-reset after changing |
| 32-Bit Addressing | Off, On | Sets XPRAM 0x8A; enable for System 7.1/7.5.5 with RPU On and >= 16 MB RAM, disable for System 6.0.7 |
| XPRAM NVRAM | .nvr, .sav | Auto-mounts `/media/fat/saves/MacIIfx/MacIIfx.nvr` and auto-saves XPRAM writes after 0.5 s |
| Save XPRAM NVRAM | Trigger | Immediately flushes the 256-byte XPRAM to the mounted save file |

## Hardware Architecture

- CPU and PMMU (40.0000 MHz, `rtl/cpu/mc68030/`): Clean-sheet M10K-microcoded Motorola MC68030 (2048x36 entry decode table and 2048x80 horizontal microROM in M10Ks, 3-stage pipeline with address unit, zero DSPs), on-die PMMU (TC, SRP, CRP, TT0, TT1, MMUSR, 22-entry fully associative CAM ATC with pseudo-LRU replacement, hardware table-walk engine), 256-byte instruction and data caches with 4-longword burst fill, dynamic bus sizing, and Format B bus-error continuation and retry.
- Floating-Point Coprocessor (40.0000 MHz, `rtl/fpu/mc68882/`): Clean-sheet M10K-microcoded Motorola MC68882 on the 68030 FC=7 (CpID=001) coprocessor interface (76/88-bit mantissa ALU, 86-bit bidirectional barrel shifter and LZC, 18-bit exponent ALU, IEEE-754 rounder, zero DSPs). Implements integer, single, double, extended-real, and Packed-Decimal formats, 22 FMOVECR ROM constants, 19 CORDIC transcendentals, and Null, 56-byte Idle (0x1F38), and 212-byte Busy (0x1FD4) FSAVE/FRESTORE state frames.
- Fast Memory Controller (FMC, 344S1028-A at 0x50F1C000): 16-bit serial configuration shift register and active configuration latch, dynamic Bank A / Bank B DRAM stitching across 4 MB to 128 MB, and a 32 KB direct-mapped write-through L2 SRAM cache in M10Ks (0-wait-state 2-clock /STERM hits, 4-clock /BERR + /HALT miss retry overlapped with 4-longword burst linefill, 1-deep posted write buffer, MAP1 ROM overlay decoding, and Bus-Master SCSI-DMA write snoop invalidation).
- RAM Parity Unit (RPU at 0x50F1E000): Optional parity ASIC supporting WWP fault-injection writes, parity error address latching, /RPUIRQ reporting to OSS bit 14, and /BERR response when disabled.
- Operating System Support (OSS, 344S0076-A at 0x50F1A000): I/O decoder across 0x50000000-0x53FFFFFF, undecoded /BERR generation across 0x54000000-0x8FFFFFFF, 16 programmable 3-bit interrupt priority masks, 16-bit pending status, MAP1 ROM overlay and soft power-off control, 60.00 Hz system timer, and 56-bit 15.6672 MHz counter with parallel test mode.
- Bus Interface Unit (BIU30, 344S0074-A at 0x50F18000): MC68030-to-NuBus bridge with byte-lane invariance steering, transfer status reporting, and empty-slot /BERR timeout.
- Dual I/O Processors (IOP 0 at 0x50F04000 and IOP 1 at 0x50F12000, 344S1021-A): Two independent 1.9584 MHz CMOS 65C02 processors, each with 32 KB dual-port M10K SRAM, auto-increment host RAM data/address ports, 16-bit timer, and dual chained DMA channels. IOP 0 supports both Bypass mode and Enhanced IOP mode driving the Z8530 SCC. IOP 1 runs the unmodified Apple SWIMIOP and ADBDriver 65C02 downloaded firmware, bit-banging ADB to virtual Extended Keyboard and Mouse devices and driving SWIM floppy DMA.
- SCSI-DMA (344S0064-C at 0x50F08000) and SCSI-2 Targets: Embedded NCR 53C80 with loopback, initiator arbitration, hardware auto-arbitration, and 1-byte TX ODR prefetch, paired with the 32-bit GDU DMA engine (PIO, unhandshaked pDMA, DRQ-handshaked slave pDMA with 10 MHz watchdog, and 32-bit Bus-Master DMA to FMC RAM). Provides three virtual hard drives (IDs 0-2) and one AppleCD 300 CD-ROM (ID 3).
- SWIM (343S0061-A) and Dual FDHD SuperDrives: IWM and ISM modes, 2-entry data/mark/CRC FIFO, CCITT-16 CRC generator/checker, 16-byte parameter RAM, Sony FDHD sense mux, and 400 KB / 800 KB Apple 6-and-2 GCR plus 720 KB / 1.44 MB IBM MFM read and writeback.
- VIA1 (6522 at 0x50F00000), RTC/XPRAM (343-0042-B), and ASC (344S0063 at 0x50F10000): 783.36 kHz E-clock VIA1 with IIfx CPU ID strapping, 32-bit real-time clock initialized from MiSTer's host timestamp with 256-byte XPRAM, and Apple Sound Chip supporting stereo/mono FIFO PCM and 4-voice wavetable synthesis resampled to 48 kHz HDMI and I2S audio.
- NuBus Slot 9 Macintosh Display Card 8•24 (JMFB + Stopwatch + AC842 at 0xF9000000): Runs the unmodified 341-0868 v1.2 Declaration ROM across 1 MB VRAM, supporting 1, 2, 4, and 8-bpp indexed CLUT modes and 24-bpp Direct Color (4:3 Chunky-Planar VRAM packing per US Patent 5,162,788) from 512x384 up to 1152x870.

## Accuracy, Tradeoffs, and Limitations

- Memory hierarchy: Main RAM (4-128 MB) uses MiSTer's external 16-bit 80 MHz SDRAM module while the 32 KB FMC L2 write-through cache resides in on-chip M10Ks for 0-wait-state 2-clock /STERM hits at 40 MHz. Uncached burst linefills take more 40 MHz clocks than the original 64-bit fast-page SIMM array, while L2 hit timing matches original hardware. The 512 KB System ROM, 1 MB JMFB VRAM, and floppy track buffers share HPS DDR3 (0x24000000-0x24FFFFFF, isolated from the HDMI scaler buffer) through a 4-port arbiter.
- RPU parity storage: Because MiSTer SDRAM lacks 9th parity DRAM pins, `rtl/mem/iifx_rpu.sv` tracks WWP wrong-parity writes and read-fault /RPUIRQ traps in an 8-entry address CAM rather than storing per-byte physical parity across 128 MB.
- Floppy media: Sector-backed 512-byte disk images (.dsk, .img, .dc42) are encoded and decoded on the fly into GCR nibbles or MFM frames with sector writeback. Flux/bitstream copy-protected formats (.woz, .scp) are not supported.
- SCSI features: Virtual SCSI-2 targets execute asynchronous transfers without disconnect/reselect; CD-DA Redbook audio streaming is not implemented (HFS/ISO data tracks and TOC queries are supported).
- NuBus and networking: NuBus Slot 9 provides the non-accelerated Macintosh Display Card 8•24 (JMFB). The Am29C890-based 8•24 GC accelerator, NuBus Ethernet cards, PDS cards, and LocalTalk/SDLC networking are not implemented (Z8530 Channel A asynchronous serial connects to MiSTer UART lines in both IOP and Bypass modes).

## Cyclone V Fit and 4-Corner Timing

Synthesized and fitted with Quartus Prime 17.0.2 Lite Edition for Cyclone V SE 5CSEBA6U23I7 (SEED 1, placement effort 2.5, multicorner TimeQuest analysis enabled).

### Resource Utilization

| Resource | Used | Available | Utilization |
| --- | ---: | ---: | ---: |
| Logic Utilization (ALMs) | 25,829 | 41,910 | 61.63% |
| Total Registers | 25,489 | — | — |
| M10K RAM Blocks | 311 | 553 | 56.24% |
| Block Memory Bits | 2,460,468 | 5,662,720 | 43.45% |
| DSP Blocks | 24 | 112 | 21.43% |
| PLLs | 3 | 6 | 50.00% |

Processor subsystem breakdown:
- `mc68030_top` (`rtl/cpu/mc68030/`): 6,640.1 ALMs, 27 M10Ks (225,280 bits), 0 DSPs.
- `mc68882_top` (`rtl/fpu/mc68882/`): 3,171.0 ALMs, 81 M10Ks (717,400 bits), 0 DSPs.

### 4-Corner TimeQuest Timing Summary (0.000 ns TNS)

Closed across all four industrial voltage-temperature corners (Slow 1100mV 100C, Slow 1100mV -40C, Fast 1100mV 100C, Fast 1100mV -40C):

| Clock Domain | Frequency | Worst Setup Slack | Worst Hold Slack | Setup TNS | Hold TNS |
| --- | ---: | ---: | ---: | ---: | ---: |
| clk_40 (CPU, FPU, FMC, NuBus, I/O) | 40.000 MHz | +0.233 ns | +0.123 ns | 0.000 ns | 0.000 ns |
| clk_80 (SDRAM, L2, DDR3 Arb, RPU) | 80.000 MHz | +0.580 ns | +0.117 ns | 0.000 ns | 0.000 ns |
| clk_vid_100 (Video Pixel Mux) | 100.000 MHz | +0.178 ns | +0.078 ns | 0.000 ns | 0.000 ns |
| pll_hdmi (1080p60 HDMI Scaler) | 148.500 MHz | +0.027 ns | +0.114 ns | 0.000 ns | 0.000 ns |
| h2f_user0_clk (HPS sysmem) | 100.000 MHz | +4.318 ns | +0.138 ns | 0.000 ns | 0.000 ns |
| pll_audio (Audio Out) | 24.576 MHz | +13.980 ns | +0.123 ns | 0.000 ns | 0.000 ns |
| FPGA_CLK1_50 / FPGA_CLK2_50 | 50.000 MHz | +6.628 ns | +0.062 ns | 0.000 ns | 0.000 ns |
| Design-Wide Worst-Case | — | +0.027 ns | +0.062 ns | 0.000 ns | 0.000 ns |

## Verification

Verified across Verilator unit and full-system testbenches and real Cyclone V MiSTer hardware:

- Unit and adversarial Verilator suites (`tb/unit/`) covering MC68030 microcode, EU, BIU, PMMU, and Format A/B bus-error exception frames; MC68882 IEEE-754 arithmetic, Packed-Decimal, CORDIC transcendentals, and FSAVE/FRESTORE frames; FMC/L2/RPU/SDRAM/DDR3; OSS/BIU30; dual 65C02 IOPs and ADB; VIA1/RTC/SCC/ASC; 344S0064-C SCSI-DMA and SCSI-2 targets; SWIM and dual FDHD GCR/MFM; and NuBus 8•24 JMFB video.
- Real-silicon MC68030 test corpus verification (721/721 CPU instruction and exception tests with unmasked CCR and 40/40 on-die PMMU hardware tests, passing in both Verilator and bootable disk runs on Cyclone V hardware).
- Full Macintosh IIfx ROM POST (#84-#93) and 48 kHz 4-voice ASC BootBeep chord.
- System 6.0.7, System 7.1, and System 7.5.5 across 1, 2, 4, 8, and 24 bpp (640x480 to 1152x870), up to 128 MB dual-rank SDRAM, RPU parity On/Off, 24-bit and 32-bit addressing, dual 800 KB GCR and 1.44 MB MFM floppies, AppleCD 300 CD-ROM, and IIfx Serial Switch modes.
- Apple A/UX 3.0.1bc (SVR2 mc68030) via 32-bit Bus-Master SCSI-DMA and 68030 PMMU demand paging into multi-user CommandShell and 32-bit Finder, including C libm/libc floating-point tests and preemptive fork() FSAVE/FRESTORE context switching.

## License and Attribution

Licensed under the GNU General Public License v3.0 or later (GPL-3.0-or-later); see [LICENSE](LICENSE).

- MC68030 CPU and PMMU (`rtl/cpu/mc68030/`) and MC68882 FPU (`rtl/fpu/mc68882/`): Clean-sheet SystemVerilog (GPL-3.0-or-later) written from Motorola MC68030UM/AD, M68000PM/AD, MC68881UM/AD, and IEEE-754 hardware documentation.
- VIA 6522 (`rtl/io/via6522.sv`) and Z8530 SCC (`rtl/io/z8530_scc.sv`): Adapted from Gideon Zweijtzer's GPL-2.0-or-later 6522 VIA implementation and open-source GPL-2.0-or-later Z8530 SCC RTL.
- MiSTer framework (`sys/`): Verbatim [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer) framework by Alexey Melnikov (Sorgelig) and contributors.
- Firmware and media: This repository contains no Apple ROMs or operating system media; users must supply their own legally obtained firmware and disk images.
