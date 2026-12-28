# MacIIfx_MiSTer

Apple Macintosh IIfx and Macintosh Display Card 8•24 (NuBus Slot 9) core for MiSTer FPGA on the DE10-Nano Cyclone V SE board.

Built from original Apple and Motorola hardware documentation, schematics, custom chip specifications, and datasheets. The core runs the unmodified 512 KB Macintosh IIfx system ROM (version 067C, checksum 4147DD77), passes all critical and non-critical Power-On Self-Tests, and boots Classic Mac OS (System 6.0.7, System 7.1, System 7.5.5) as well as Apple A/UX 3.0.1 (SVR2 UNIX).

## Quick Start

1. Copy `MacIIfx_YYYYMMDD.rbf` from `releases/` to `/media/fat/_Computer/`.
2. Create `/media/fat/games/MacIIfx/` and place the unmodified 512 KB Macintosh IIfx System ROM (524,288 bytes, version 067C, checksum 4147DD77) at `/media/fat/games/MacIIfx/boot.rom`.
3. Launch MacIIfx from the Computer menu, open the OSD (F12), mount floppy, SCSI hard disk, or CD-ROM images, and reset if media were mounted after ROM boot started.

## OSD Options

| Option | Values | Notes |
| --- | --- | --- |
| HDD (SCSI ID 0 / 1 / 2) | .img, .vhd, .hda | Persistent raw SCSI hard disk mounts |
| CD-ROM (SCSI ID 3) | .iso, .toast | Persistent 2048-byte sector AppleCD 300 CD-ROM mount |
| Floppy 1 / Floppy 2 | .dsk, .img, .dc42 | Dual internal high-density drives (400 KB / 800 KB GCR, 720 KB / 1.44 MB MFM) |
| Memory | 128 MB, 64 MB, 32 MB, 16 MB, 8 MB, 4 MB | Automatically gated by installed SDRAM capacity (32, 64, or dual-rank 128 MB); applied on reset |
| Audio & Video: Monitor | 640x480 to 1152x870, Portrait, NTSC, PAL | Monitor sense strap on the Slot 9 video card; applied on reset |
| Audio & Video: Aspect ratio | Original, Full Screen, [ARC1], [ARC2] | Uses 64:87 for the 15-inch 640x870 portrait display and 4:3 for all other modes |
| Audio & Video: Scale | Normal, V-Integer, Narrower HV-Integer, Wider HV-Integer | Live HDMI integer scaling |
| Advanced: Mouse speed | Normal, /2, /4, /8 | ADB relative pointer divider with sub-count remainder accumulation |
| Advanced: NuBus video | Authentic, Fast | Authentic 10 MHz Slot 9 NuBus pacing (~4.4 MB/s VRAM writes) or Fast 2-clock posted writes (20 MB/s) |
| Advanced: RAM parity (RPU) | Off, On | Optional RAM parity controller at 0x50F1E000; applied on reset |
| Advanced: 32-bit addressing | Off, On | Sets XPRAM 0x8A; enable for System 7.1/7.5.5 with >= 16 MB RAM, disable for System 6.0.7 |
| Advanced: PRAM image | .nvr | Auto-mounts `/media/fat/saves/MacIIfx/MacIIfx.nvr`, reads saved XPRAM after ROM load, and flushes dirty XPRAM after 0.5 s, on OSD open, or on soft power-off |
| Advanced: Wipe PRAM | Trigger | Arms a factory 256-byte XPRAM reset that wipes and saves clean defaults on Apply and reset |
| Interrupt (NMI / MacsBug) | Trigger | Asserts a Level 7 programmer's switch NMI to enter MacsBug or ROM MicroBug |
| Apply and reset | Trigger | Resets the machine (or powers it back on after Shut Down) and applies pending configuration or PRAM wipe changes |

## Hardware Architecture

The Macintosh IIfx was Apple's fastest 68030 machine and had a fairly exotic system architecture compared to other Mac II models. Instead of hanging peripherals directly off the CPU bus with standard VIAs, it introduced a custom memory controller with a 32 KB write-through L2 SRAM cache, a dedicated operating system support interrupt and timer controller, a 68030-to-NuBus bridge with posted writes, a custom Bus-Master SCSI DMA chip, and two dedicated 65C02 I/O processors running downloaded firmware to offload serial, floppy, and ADB traffic.

In `rtl/`, the chipset is broken down along those same functional boundaries. The Fast Memory Controller (`rtl/mem/iifx_fmc.sv`) stitches Bank A and Bank B RAM from 4 MB up to 128 MB, holds the 32 KB direct-mapped write-through L2 cache in M10K blocks for zero-wait 2-clock /STERM read hits and 4-longword burst linefills, retains a 4-longword streaming Fast-Page DRAM read latch for sequential uncached block moves, absorbs bursts of up to four back-to-back CPU writes at zero wait states in a 4-longword write FIFO, and invalidates stale L2 lines on Bus-Master SCSI DMA writes. Next to it, the optional RAM Parity Unit (`rtl/mem/iifx_rpu.sv`) supports wrong-parity fault injection, error address latching, and parity interrupt reporting.

The Operating System Support block (`rtl/bus/iifx_oss.sv`) decodes the I/O space across 0x50000000-0x53FFFFFF, generates /BERR across undecoded regions, manages 16 programmable 3-bit interrupt priority masks alongside the 60 Hz system timer and 56-bit 15.6672 MHz free-running counter, and handles ROM overlay and soft power-off control (holding the machine in reset, muting audio, flushing dirty XPRAM, and blanking video to black while keeping sync active until reset from the OSD). NuBus traffic goes through the Bus Interface Unit (`rtl/bus/iifx_biu30.sv`), which handles byte-lane steering, empty-slot /BERR timeouts, and a 10 MHz-paced posted write latch into NuBus Slot 9 with authentic multi-clock NuBus VRAM and control transaction timing by default (plus an optional Fast 2-clock posted-write mode in the OSD). Slot 9 houses the Macintosh Display Card 8•24 (`rtl/nubus/nubus_jmfb_824.sv`), driving 1 MB of VRAM across 1, 2, 4, and 8-bpp indexed modes plus 24-bpp Chunky-Planar direct color from 512x384 up to 100 MHz 75 Hz 1152x870 (matching original raster and Slot 9 VBL rates across `vsync_adjust` 0, 1, and 2), with its declaration ROM initialized directly in on-chip M10K memory.

Peripheral I/O runs through two independent 1.9584 MHz CMOS 65C02 I/O processors (`rtl/iop/iifx_iop_344s1021.sv`), each backed by 32 KB of dual-port M10K SRAM and dual chained DMA channels. IOP 0 drives the dual-channel serial controller (`rtl/io/z8530_scc.sv`) in both Bypass mode (for early ROM boot and A/UX) and Enhanced IOP mode. IOP 1 executes Apple's unmodified downloaded 65C02 firmware to bit-bang ADB (`rtl/iop/iifx_adb_devices.sv`) for virtual Extended Keyboard and Mouse devices while driving the dual high-density floppy subsystem (`rtl/floppy/iifx_floppy_subsys.sv`) across 400 KB / 800 KB GCR and 720 KB / 1.44 MB MFM disks. Storage runs through the custom SCSI-DMA engine (`rtl/scsi/scsi_dma_344s0064.sv`) and virtual target layer (`rtl/scsi/scsi_targets.sv`), supporting PIO, handshaked and unhandshaked pseudo-DMA with a 10 MHz watchdog timer, and 32-bit Bus-Master DMA across three hard disk targets (IDs 0-2) and an AppleCD 300 CD-ROM (ID 3). Rounding out the board are VIA1 and the real-time clock with 256-byte XPRAM (`rtl/io/iifx_via1_rtc.sv`, synchronized live whenever MiSTer updates the host timestamp) plus the four-voice 9.15 fixed-point wavetable and stereo FIFO sound chip (`rtl/io/asc_344s0063.sv`) resampled cleanly to 48 kHz HDMI and I2S audio.

## Clean-Sheet MC68030 and MC68882 Cores

Both the 40 MHz MC68030 CPU (`rtl/cpu/mc68030/`) and the 40 MHz MC68882 floating-point coprocessor (`rtl/fpu/mc68882/`) are clean-sheet SystemVerilog designs written specifically for Cyclone V FPGAs, aiming for cycle-accurate 40 MHz hardware speed and full silicon edge-case fidelity while still fitting comfortably alongside the rest of the IIfx chipset.

The MC68030 core (`tools/ucode/mc68030.uasm` and `tools/ucode/mc68030_uasm.py`) comes in at 6,604 ALMs, 27 M10K blocks, and zero DSPs, and can be parameterized down to an MC68020 or MC68EC030. Rather than burning dozens of block RAMs on a raw 64K opcode table, a compact combinational equivalence encoder (`rtl/cpu/mc68030/mc68030_ucode_rom.sv`) folds the 16-bit M68000 opcode space into 163 instruction classes crossed with 12 effective-address shapes (2,038 active classes), feeding a 2048x36 M10K decode table and a 2048x80 horizontal microROM (1,512 words used) with a two-level hardware return stack. Hardware multi-way dispatch tables resolve FC=7 coprocessor response primitives, 16 coprocessor effective-address paths, 1-to-5-byte memory bitfield spans, and 68020/030 scaled full-extension addressing modes in a single clock. Memory operands forward directly from the Memory Data Register into the Execution Unit without extra scratch-register bounce cycles, register and postincrement/predecrement stores overlap address writebacks with memory writes, memory bitfield instructions touch only the exact 1 to 5 bytes covered by the field, PMOVE preserves already-prefetched pipeline words across MMU enable transitions, and cached short/word branches and all 15 DBcc loop conditions match the 4-clock not-taken and 6-clock taken timings of original 40 MHz 68030 silicon.

Under the hood, a three-stage B/C/D instruction pipe and autonomous Address Unit (`rtl/cpu/mc68030/mc68030_pipe_au.sv`) carry prefetch bus and MMU faults lazily with each word so speculative fetches across unmapped guard pages never trip false exceptions. A 32x32 dual-read, single-write MLAB register file (`rtl/cpu/mc68030/mc68030_regfile.sv`) banks USP, ISP, and MSP in hardware and reserves dedicated PMMU table-walk registers so transparent ATC misses never clobber in-flight temporaries. The zero-DSP Execution Unit (`rtl/cpu/mc68030/mc68030_eu.sv`) shares one 32/64-bit barrel shifter across shifts, rotates, bitfields, and PMMU table-index extraction, paired with an iterative radix-4 Booth multiplier and non-restoring 64/32-bit divider matching undocumented 68030 overflow and divide-by-zero flags. The on-die PMMU (`rtl/cpu/mc68030/mc68030_pmmu.sv`) provides zero-wait translation through a 22-entry fully associative CAM ATC and 1-to-4-level hardware-assisted page table walks. An 80 MHz pure-posedge S0-S5 bus unit (`rtl/cpu/mc68030/mc68030_cache_biu.sv`) drives the 256-byte instruction and data caches, 4-longword burst fills, dynamic bus sizing, and /BERR + /HALT retries, while full 16-word Format A and 46-word Format B stack frames (`rtl/cpu/mc68030/mc68030_top.sv`) let demand-paged UNIX resume mid-instruction page faults on RTE.

The companion 40 MHz MC68882 FPU (`rtl/fpu/mc68882/`) sits on the 68030 FC=7 coprocessor interface at 7,291 ALMs, 76 M10K blocks, and 3 DSP blocks. It runs a single-cycle 88-bit parallel mantissa ALU, 86-bit bidirectional barrel shifter with sticky-bit generation, 86-bit leading-zero counter, and 18-bit exponent unit (`rtl/fpu/mc68882/mc68882_apu.sv`), backed by a pipelined 3-DSP 76x76 hardware multiplier, a dedicated 80 MHz 77-bit non-restoring division and square-root stepper, and a 2-cycle-per-iteration CORDIC engine for all 19 transcendental functions. It supports integer, single, double, 80-bit extended-real, and Packed-Decimal formats, 22 ROM constants, and hardware pacer matching against Motorola's 40 MHz MC68882 cycle counts across register-to-register, memory-to-register, and register-to-memory transfers (21-clock FMOVE, 33-to-55-clock memory stores, 56-clock FADD/FSUB/FSGLMUL, 76-clock FMUL, 108-clock FDIV, 110-clock FSQRT, and 394-to-500-clock FSIN/FCOS/FATAN/FETOX). Just like a real 68882 rather than a 68881, its Conversion Unit and FP0-FP7 hazard scoreboard (`rtl/fpu/mc68882/mc68882_cir_biu.sv`) stage incoming register and memory operands concurrently while the arithmetic unit is busy (including partial concurrency on back-to-back memory-to-register loops targeting the same destination FP register) and preserve in-flight state across Null, 56-byte Idle (0x1F38), and 212-byte Busy (0x1FD4) FSAVE and FRESTORE context switches.

## Accuracy, Tradeoffs, and Limitations

Main RAM (4-128 MB) uses MiSTer's external 16-bit 80 MHz SDRAM module while the 32 KB write-through L2 cache and 4-longword write FIFO live in on-chip M10K memory. L2 read hits and posted write bursts run at authentic zero-wait 2-clock /STERM speed at 40 MHz, whereas uncached L2 read misses over 16-bit SDRAM take more 40 MHz clocks than the original 64-bit fast-page SIMM banks. The 512 KB System ROM, 1 MB Slot 9 VRAM, and floppy track buffers share HPS DDR3 (0x24000000-0x24FFFFFF, isolated from the HDMI scaler buffer) through a 4-port arbiter.

Because MiSTer SDRAM lacks 9th physical parity pins, `rtl/mem/iifx_rpu.sv` tracks deliberate wrong-parity test writes and parity-fault interrupts in an 8-entry address CAM rather than storing per-byte parity across 128 MB. Floppy drives encode and decode standard 512-byte sector images (.dsk, .img, .dc42) into GCR nibbles or MFM frames on the fly with sector writeback, so raw flux copy-protected images (.woz, .scp) are not supported. Virtual SCSI-2 targets run asynchronous transfers without disconnect/reselect or CD-DA Redbook audio streaming (HFS and ISO data tracks and TOC queries work normally). NuBus Slot 9 provides the unaccelerated Macintosh Display Card 8•24; the optional RISC QuickDraw accelerator card, NuBus Ethernet cards, PDS cards, and LocalTalk/SDLC networking are not implemented, though Channel A asynchronous serial connects to MiSTer UART lines in both IOP and Bypass modes.

## Cyclone V Fit and 4-Corner Timing

Synthesized and fitted with Quartus Prime 17.0.2 Lite Edition for the DE10-Nano Cyclone V SE (SEED 5, placement effort 2.5, multicorner TimeQuest analysis enabled).

### Resource Utilization

| Resource | Used | Available | Utilization |
| --- | ---: | ---: | ---: |
| Logic Utilization (ALMs) | 30,761 | 41,910 | 73.40% |
| Total Registers | 28,161 | — | — |
| M10K RAM Blocks | 305 | 553 | 55.15% |
| Block Memory Bits | 2,443,700 | 5,662,720 | 43.15% |
| DSP Blocks | 27 | 112 | 24.11% |
| PLLs | 3 | 6 | 50.00% |

Processor subsystem breakdown:
- MC68030 CPU and PMMU (`rtl/cpu/mc68030/`): 6,604.1 ALMs, 27 M10Ks (225,280 bits), 0 DSPs.
- MC68882 FPU (`rtl/fpu/mc68882/`): 7,291.0 ALMs, 76 M10Ks (700,760 bits), 3 DSPs.

### 4-Corner TimeQuest Timing Summary (0.000 ns TNS)

Closed across all four industrial voltage-temperature corners (Slow 1100mV 100C, Slow 1100mV -40C, Fast 1100mV 100C, Fast 1100mV -40C):

| Clock Domain | Frequency | Worst Setup Slack | Worst Hold Slack | Setup TNS | Hold TNS |
| --- | ---: | ---: | ---: | ---: | ---: |
| clk_40 (CPU, FPU, FMC, NuBus, I/O) | 40.000 MHz | +0.452 ns | +0.120 ns | 0.000 ns | 0.000 ns |
| clk_80 (SDRAM, L2, FPU Div/Sqrt, DDR3 Arb) | 80.000 MHz | +0.639 ns | +0.147 ns | 0.000 ns | 0.000 ns |
| clk_vid_100 (Video Pixel Mux & Scaling) | 100.000 MHz | +0.579 ns | +0.078 ns | 0.000 ns | 0.000 ns |
| pll_hdmi (1080p60 HDMI Scaler) | 148.500 MHz | +0.126 ns | +0.107 ns | 0.000 ns | 0.000 ns |
| h2f_user0_clk (HPS sysmem) | 100.000 MHz | +4.129 ns | +0.164 ns | 0.000 ns | 0.000 ns |
| pll_audio (Audio Out) | 24.576 MHz | +14.039 ns | +0.119 ns | 0.000 ns | 0.000 ns |
| FPGA_CLK1_50 / FPGA_CLK2_50 | 50.000 MHz | +6.936 ns | +0.133 ns | 0.000 ns | 0.000 ns |
| Design-Wide Worst-Case | — | +0.126 ns | +0.078 ns | 0.000 ns | 0.000 ns |

## Verification

Verified across 23 Verilator unit, cycle-accuracy, and full-system testbenches plus real Cyclone V MiSTer hardware:

- Unit, adversarial, and cycle-accuracy Verilator suites (`tb/unit/`) covering MC68030 microcode, EU, BIU, PMMU, Format A/B bus-error exception frames, exact 1-to-5-byte bitfield guard-page sizing, PMOVE pipeline preservation, and Chapter 11 instruction/bus cycle timings (22/22 checks); MC68882 IEEE-754 arithmetic, Packed-Decimal, CORDIC transcendentals, FSAVE/FRESTORE frames, and 40 MHz instruction and Conversion Unit overlap cycle timings (41/41 checks); FMC/L2/write-FIFO/RPU/SDRAM/DDR3; OSS/BIU30; dual 65C02 IOPs and ADB; VIA1/RTC/SCC/ASC; SCSI-DMA and SCSI-2 targets; SWIM and dual high-density GCR/MFM floppies; and NuBus 8•24 video.
- Real-silicon MC68030 test corpus verification (721/721 CPU instruction and exception tests with unmasked CCR, 40/40 on-die PMMU hardware tests, and Format B continue-past bus-error RTE recovery, passing in both Verilator and bootable disk runs on Cyclone V hardware).
- Full Macintosh IIfx ROM POST (#84-#93) and 48 kHz 4-voice boot chord.
- System 6.0.7, System 7.1, and System 7.5.5 across 1, 2, 4, 8, and 24 bpp (640x480 to 75 Hz 1152x870 Color and B&W), up to 128 MB dual-rank SDRAM, RPU parity On/Off, 24-bit and 32-bit addressing, dual 800 KB GCR and 1.44 MB MFM floppies, AppleCD 300 CD-ROM, and IIfx Serial Switch modes.
- Hardware speed verification in Norton System Info 3.5 under System 7.5.5 (128 MB RAM, 32-bit addressing, RPU parity On or Off, 640x480 8-bit video): detects Motorola 68030 at 40 MHz and scores 19.0 vs 19.3 stock Mac IIfx on CPU (98.4%), 4.49 vs 4.46 on MC68882 FPU (100.7%), and 18.5 vs 18.5 on Video in Authentic NuBus mode (100.0%, or 41.0 / 221.6% in Fast NuBus mode).
- Apple A/UX 3.0.1bc (SVR2 mc68030) via 32-bit Bus-Master SCSI-DMA and 68030 PMMU demand paging into multi-user CommandShell and 32-bit Finder, including native C `cc -O -lm` floating-point compilation and concurrent fork FSAVE/FRESTORE context switching.

## Credits and Thanks

- Daniel Baum for extensive hardware benchmarking, testing, and architectural feedback on CPU, FPU, NuBus video, and overall accuracy.
- Meauxdal for pioneering Classic Macintosh core development on MiSTer and contributing 68030 bitfield, PMOVE, and hardware accuracy findings.
- Alanswx for early Macintosh and classic computer core development across the MiSTer FPGA platform.
- Danifunker for the real-hardware 68030 CPU, PMMU, and bus-error test suites.
- Alexey Melnikov (Sorgelig) and the MiSTer FPGA contributors for the MiSTer platform and framework.

## License and Attribution

Licensed under the GNU General Public License v3.0 or later (GPL-3.0-or-later); see [LICENSE](LICENSE).

- MC68030 CPU and PMMU (`rtl/cpu/mc68030/`) and MC68882 FPU (`rtl/fpu/mc68882/`): Clean-sheet SystemVerilog (GPL-3.0-or-later) written from Motorola MC68030UM/AD, M68000PM/AD, MC68881UM/AD, and IEEE-754 hardware documentation.
- VIA (`rtl/io/via6522.sv`) and SCC (`rtl/io/z8530_scc.sv`): Adapted from Gideon Zweijtzer's GPL-2.0-or-later VIA implementation and open-source GPL-2.0-or-later SCC RTL.
- MiSTer framework (`sys/`): Verbatim [MiSTer-devel/Template_MiSTer](https://github.com/MiSTer-devel/Template_MiSTer) framework by Alexey Melnikov (Sorgelig) and contributors.
- Firmware and media: Users must supply their own legally obtained 512 KB Macintosh IIfx System ROM and operating system disk images.
