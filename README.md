# Macintosh IIfx for MiSTer FPGA

Hardware-accurate FPGA implementation of the **Apple Macintosh IIfx (`820-0318-A`, March 1990)** and **Macintosh Display Card 8•24 (`820-0396`, NuBus Slot `$9`)** for the MiSTer Cyclone V SE (`5CSEBA6U23I7`) platform.

I built this core from original Apple hardware documentation, schematics, ASIC behavioral specifications, IC datasheets, and ROM/firmware interfaces to run unmodified Macintosh IIfx system firmware (`ROM $067C`, checksum `$4147DD77`), pass 100% of Critical and Non-Critical Power-On Self-Tests (`POST`), and run **Classic Mac OS (System 6.0.7, System 7.1, System 7.5.5)** and **Apple A/UX 3.0.1 (`SVR2 mc68030`)**.

---

## Implemented Hardware Architecture

- **CPU & PMMU (`40.0000 MHz`, `rtl/cpu/mc68030/`)**: Clean-sheet M10K-microcoded Motorola **MC68030** (`2048×36b` entry decode table + `2048×80b` horizontal microROM in Cyclone V M10Ks, 3-stage pipeline with address unit, zero DSPs) with on-die Paged Memory Management Unit (`PMMU`: architectural `TC`/`SRP`/`CRP`/`TT0`/`TT1`/`MMUSR`, 22-entry fully-associative CAM ATC with pseudo-LRU replacement, and hardware table-walk assist), 256-byte instruction and data caches (4-longword burst fill), dynamic bus sizing, and Format `$B` bus-error continuation / retry (`/BERR` + `/HALT`).
- **Floating-Point Coprocessor (`40.0000 MHz`, `rtl/fpu/mc68882/`)**: Clean-sheet M10K-microcoded Motorola **MC68882** on the 68030 `FC=7` (`CpID=001`) coprocessor bus, built around a shared 76-bit/88-bit mantissa ALU, single 86-bit bidirectional barrel shifter & LZC, 18-bit exponent ALU, IEEE-754 rounder, and M10K microcode/constant tables (zero DSPs), implementing all `.B/.W/.L/.S/.D/.X` and Packed-Decimal `.P` formats, 22 `FMOVECR` ROM constants, 19 CORDIC transcendental functions, and Null / `$1F38` Idle (`56B`) / `$1FD4` Busy (`212B`) `FSAVE`/`FRESTORE` state frames for A/UX preemptive FPU context switching and `POST #8D Float_Test`.
- **Fast Memory Controller (`FMC`, `344S1028-A` @ `$50F1_C000`)**:
  - 16-bit `D24` LSB-first serial configuration shift register (`+$00`) and active configuration latch (`+$10`, `POST #8F`).
  - Dynamic Bank A / Bank B DRAM stitching supporting **4 MB, 8 MB, 16 MB, 32 MB, 64 MB, and 128 MB** configurations (`SizeMemory` + `Mod3Test`).
  - **32 KB direct-mapped write-through L2 SRAM cache** (`2048 × 16-byte` lines in Cyclone V M10Ks): 0-wait-state 2-clock `/STERM` hits, 4-clock `/BERR` + `/HALT` miss retry overlapped with 4-longword burst linefill, 1-deep posted write buffer, `MAP1` ROM-overlay awareness (`POST #90`), and Bus-Master SCSI-DMA write snoop invalidation.
- **RAM Parity Unit (`RPU` @ `$50F1_E000`, OSD-selectable)**: Optional IIfx parity ASIC (`WWP` fault-injection mode, parity error latch, and `/RPUIRQ` to OSS bit 14; asserts `/BERR` when disabled so `TestForRPU` sets `RPUExists = 0`; passes `POST #93`).
- **Operating System Support (`OSS`, `344S0076-A` @ `$50F1_A000`)**:
  - `$5000_0000..$53FF_FFFF` I/O address decoder (`256 KB` mirror) and `$5400_0000..$8FFF_FFFF` undecoded `/BERR` generator.
  - 16 programmable 3-bit interrupt priority level masks (`+$000..+$00F`), 16-bit pending status (`+$200`), `OSSRomCntl` (`MAP1` overlay & soft power-off at `+$204`), `60.00 Hz` system interrupt + `OSS60HzAck` (`+$207`), and 56-bit `15.6672 MHz` counter with hold latch and 4-bit parallel test mode (`POST #91`, `#92`).
- **Bus Interface Unit (`BIU30`, `344S0074-A` @ `$50F1_8000`)**: MC68030-to-NuBus bridge with big-endian/little-endian NuBus byte-lane invariance steering, `/TM1A:/TM0A` transfer status, and empty-slot `/BERR` termination.
- **Dual I/O Processors (`IOP 0` @ `$50F0_4000` & `IOP 1` @ `$50F1_2000`, `344S1021-A`)**:
  - Two independent `1.9584 MHz` (`15.6672 MHz / 8`) CMOS **65C02** processors, each with **32 KB dual-port M10K SRAM** (`$0000..$7FFF`, `$FFFA..$FFFF -> $7FFA..$7FFF` vector alias), odd-word `+$01` dynamic-bus-sized host RAM address pointer, auto-increment `RamData` (`+$08`), 16-bit timer (`$F010..$F013`), and dual chained peripheral DMA channels (`$F020..$F02F`).
  - **IOP 0 (SCC IOP)**: Supports both Bypass mode (compatible direct 68030 access at `$50F0_4020`, verified by *IIfx Serial Switch*) and Enhanced 65C02 IOP mode driving the Z8530 SCC (`3.9168 / 7.8336 MHz PCLK`, `3.6864 MHz RTxC`).
  - **IOP 1 (SWIM/ADB IOP)**: Runs unmodified Apple `SWIMIOP` and `ADBDriver` 65C02 firmware downloaded by the System ROM, bit-banging the **Apple Desktop Bus (ADB)** directly via `$F032` (`GPOUT0`/`GPIN0`) to virtual ADB Extended Keyboard (Handler `$02`) and Mouse (Handler `$01`/`$02`) devices, and driving the **SWIM** floppy controller via IOP DMA.
- **SCSI-DMA (`344S0064-C` "GDU" @ `$50F0_8000`) & Multi-Target SCSI-2 Bus**:
  - Embedded **NCR 53C80** (`+$00..+$70`, including loopback test mode `POST #88`, initiator arbitration, hardware auto-arbitration `bARBIDEN`/`bWONARB`, and 1-byte TX `ODR` prefetch pipeline) plus 32-bit GDU DMA engine (`+$80 sDCTRL`, `+$C0 sDCNT`, `+$100 sDADDR`, `+$140 sDTIME` 10 MHz watchdog, `+$180 sTEST`).
  - Supports PIO, unhandshaked `/DACK` pDMA (`$50F0_C000`), `bHSKEN` DRQ-handshaked blind slave pDMA (`$50F0_8000` / `$50F0_E000` with `sDTIME` `/BERR` abort), and unaligned/aligned **32-bit Bus-Master DMA** directly to FMC RAM (used by System 7 and A/UX 3.0.1).
  - Four internal virtual SCSI-2 targets: **3× Hard Drives (SCSI IDs `0, 1, 2`)** and **1× AppleCD 300 / Sony CDU-8003A CD-ROM (SCSI ID `3`, 2048-byte sectors)**.
- **SWIM (`343S0061-A`) & Dual Sony FDHD SuperDrives**:
  - Full IWM mode and `$57/$17/$57/$57` ISM mode switch, 2-entry `{CRC, Mark, Data}` FIFO (`DAT1BYTE -> IOP 1 REQA`), CCITT-16 auto-preset CRC generator/checker, 16-byte parameter RAM, and 16-state Sony FDHD drive sense multiplexer.
  - Supports **400 KB / 800 KB Apple 6-and-2 GCR** and **720 KB / 1.44 MB IBM System/34 MFM** disk images (`.dsk`, `.img`, `.dc42`) across two internal drives with read and writeback support.
- **VIA1 (`6522` @ `$50F0_0000`), RTC/XPRAM (`343-0042-B`), and ASC (`344S0063` @ `$50F1_0000`)**:
  - VIA1 @ `783.36 kHz` E-clock with `boxMacIIfx` `PA` CPU ID strapping (`POST #87`), serial 32-bit real-time clock synced to MiSTer's host `TIMESTAMP` + 256-byte unified XPRAM (`POST #8A`), and Apple Sound Chip (`344S0063` at IIfx-specific `$50F1_0000`, `POST #89`) supporting stereo/mono FIFO PCM and 4-voice wavetable synthesis resampled to 48 kHz HDMI/I2S audio.
- **NuBus Slot `$9` Macintosh Display Card 8•24 (`JMFB` + `Stopwatch` + `AC842` @ `$F900_0000`)**:
  - Runs the unmodified `341-0868` v1.2 Declaration ROM (`16 KB` on Byte Lane 3), supporting **1, 2, 4, 8-bpp** indexed CLUT modes and **24-bpp Direct Color** (`JMFBCSR[2]` 4:3 Chunky-Planar VRAM packing per US Patent 5,162,788) across `1 MB` VRAM.
  - Supports OSD Monitor Sense selection for **13" `640×480`**, **16" `832×624`**, **21" `1152×870`**, **15" `640×870` Portrait B&W**, **12" `512×384`**, **21" `1152×870` Two-Page B&W**, **NTSC**, and **PAL**.

---

## Installation, ROM & Disk Setup

Copy `MacIIfx_YYYYMMDD.rbf` from `releases/` into `/media/fat/_Computer/`, and place the firmware in `/media/fat/games/MacIIfx/boot.rom`:

1. **Combined `boot.rom` (Recommended)**: Concatenate the unmodified **512 KB Macintosh IIfx System ROM** (`524,288` bytes, ROM Version `$067C`, checksum `$4147DD77`) followed immediately by the **Macintosh Display Card 8•24 Declaration ROM** (`341-0868`, `16,384` or `32,768` bytes, yielding a `540,672` or `557,056`-byte `boot.rom`):
   ```sh
   cat Mac-IIfx.rom mac-ii-display-card-8-24.rom > boot.rom
   ```
2. **Separate ROMs**: Place the `512 KB` Macintosh IIfx ROM at `/media/fat/games/MacIIfx/boot.rom` and load the `8•24` Declaration ROM via the OSD (**`Load 8-24 Video ROM`**).

### OSD Controls
- **Floppy 1 / Floppy 2 (Internal)**: Mount `400K / 800K` GCR or `720K / 1.44 MB` MFM floppy images (`.dsk`, `.img`, `.dc42`).
- **SCSI ID 0 / 1 / 2 HDD**: Mount raw SCSI hard disk images (`.img`, `.vhd`, `.dav`, `.hd`).
- **SCSI ID 3 CD-ROM**: Mount ISO-9660 / HFS CD-ROM images (`.iso`, `.toast`).
- **Memory Size**: `128 MB`, `64 MB`, `32 MB`, `16 MB`, `8 MB`, or `4 MB`.
  - *Note*: `128 MB` requires a **dual-rank 128 MB MiSTer SDRAM module**; on standard single-rank `32 MB` or `64 MB` SDRAM modules, select a Memory Size at or below your physical SDRAM capacity and reset.
- **Monitor (8-24)**: Selects the Apple monitor sense code strapped onto `JMFB` (`640×480` through `1152×870`); trigger a cold reset after changing monitor sense or RAM parity so the System ROM and video driver re-probe hardware cleanly.
- **RAM Parity (RPU)**: Enables or disables the optional `$50F1_E000` parity ASIC.
- **32-Bit Addressing**: `Off` or `On` (sets XPRAM `$8A` to `$00` or `$05`). Set **`32-Bit Addressing: On`** when booting System 7.1 or System 7.5.5 with **`RAM Parity (RPU): On`** and **`>= 16 MB`** RAM, and set **`Off`** for System 6.0.7.
- **XPRAM NVRAM**: Load/save the 256-byte persistent parameter RAM (`.nvr`).

---

## Cyclone V (`5CSEBA6U23I7`) Resource Utilization & 4-Corner STA

I synthesized and fitted the design with Quartus Prime 17.0.2 Lite Edition (`SEED = 2`, `PLACEMENT_EFFORT_MULTIPLIER = 2.5`, `TIMEQUEST_MULTICORNER_ANALYSIS = ON`):

### Device Utilization (`MacIIfx.fit.summary` / `MacIIfx.fit.rpt`)

| Resource | Used | Available | Utilization |
|---|---:|---:|---:|
| **Logic Utilization (ALMs)** | **26,014** | **41,910** | **62.07%** |
| **Total Registers** | **25,502** | — | — |
| **M10K RAM Blocks** | **311** | **553** | **56.24%** |
| **Total Block Memory Bits** | **2,460,468** | **5,662,720** | **43.45%** |
| **DSP Blocks** | **24** | **112** | **21.43%** |
| **PLLs** | **3** | **6** | **50.00%** |

Clean-sheet processor breakdown (`MacIIfx.fit.rpt`):
- **`mc68030_top`** (`rtl/cpu/mc68030/`): **6,722.2 ALMs**, **27 M10Ks** (`225,280` bits), **0 DSPs**.
- **`mc68882_top`** (`rtl/fpu/mc68882/`): **3,143.0 ALMs**, **81 M10Ks** (`717,400` bits), **0 DSPs**.

### 4-Corner TimeQuest Timing Closure (`MacIIfx.sta.summary` Multicorner Summary)

Closed across all 4 Slow/Fast voltage-temperature corners (`Slow 1100mV 100C`, `Slow 1100mV -40C`, `Fast 1100mV 100C`, `Fast 1100mV -40C`) with **`0.000 ns` Total Negative Slack (`TNS`)**:

| Clock Domain | Frequency | Worst Setup Slack | Worst Hold Slack | Setup TNS | Hold TNS |
|---|---:|---:|---:|---:|---:|
| **`clk_40`** (`emu\|pll[0]`, CPU/FPU/FMC/NuBus/IO) | `40.000 MHz` | **`+0.557 ns`** | **`+0.122 ns`** | `0.000 ns` | `0.000 ns` |
| **`clk_80`** (`emu\|pll[1]`, SDRAM/L2/DDR3 Arb/RPU) | `80.000 MHz` | **`+0.746 ns`** | **`+0.164 ns`** | `0.000 ns` | `0.000 ns` |
| **`clk_vid_100`** (`emu\|pll[3]`, Video Pixel Mux) | `100.000 MHz` | **`+0.498 ns`** | **`+0.108 ns`** | `0.000 ns` | `0.000 ns` |
| **`pll_hdmi`** (`1080p60` `ascal` HDMI Scaler) | `148.500 MHz` | **`+0.043 ns`** | **`+0.091 ns`** | `0.000 ns` | `0.000 ns` |
| **`h2f_user0_clk`** (`sysmem` HPS Interface) | `100.000 MHz` | **`+3.034 ns`** | **`+0.153 ns`** | `0.000 ns` | `0.000 ns` |
| **`pll_audio`** (`24.576 MHz` Audio Out) | `24.576 MHz` | **`+14.599 ns`** | **`+0.121 ns`** | `0.000 ns` | `0.000 ns` |
| **`FPGA_CLK1_50` / `FPGA_CLK2_50`** | `50.000 MHz` | **`+7.524 ns`** | **`+0.133 ns`** | `0.000 ns` | `0.000 ns` |
| **Design-Wide Worst-Case / Total TNS** | — | **`+0.043 ns`** | **`+0.091 ns`** | **`0.000 ns`** | **`0.000 ns`** |

---

## Accuracy Notes, Cyclone V Tradeoffs & Known Gaps

- **Memory Hierarchy Tradeoffs**: Main RAM (`4–128 MB`) is backed by MiSTer's external 16-bit `80 MHz` SDRAM module while the 32 KB FMC L2 write-through cache resides in on-chip M10Ks to sustain 0-wait-state 2-clock `/STERM` hits at `40 MHz`. Because MiSTer's SDRAM is 16-bit rather than the physical board's 64-bit fast-page SIMM array, uncached burst linefills take slightly more `clk_40` cycles than native 80 ns SIMMs, though L2 cache hit timing matches real silicon. The 512 KB System ROM, 1 MB `JMFB` VRAM, and dual FDHD floppy buffers share HPS DDR3 (`0x2400_0000..0x24FF_FFFF`, isolated from `ascal`'s `0x2000_0000..0x207F_FFFF` scaler buffer) behind a deterministic 4-port arbiter.
- **RPU Parity Storage**: Because MiSTer SDRAM lacks dedicated 9th parity DRAM pins, `iifx_rpu.sv` models `WWP` wrong-parity write tracking and read-fault `/RPUIRQ` trapping with an 8-entry address CAM rather than per-byte physical parity bits across all 128 MB.
- **Floppy Media Format**: Floppy images are sector-backed (`512` bytes/sector) in DDR3 and encoded/decoded on the fly into Apple 6-and-2 GCR nibbles or IBM MFM `$A1`-marked frames with CCITT-16 CRCs and sector writeback. Copy-protected flux/bitstream images (`.woz`, `.scp`) and non-standard low-level track formats are not supported.
- **SCSI Bus Features**: The four internal virtual SCSI-2 targets (3 HDDs + 1 AppleCD 300 CD-ROM) execute asynchronous transfers without disconnecting/reselecting; CD-DA redbook audio streaming is not implemented (data/HFS/ISO tracks and TOC queries are supported).
- **NuBus & Networking**: NuBus Slot `$9` is populated with the non-accelerated `Macintosh Display Card 8•24` (`JMFB`); the `Am29C890`-based `8•24 GC` accelerator, NuBus Ethernet cards, PDS expansion cards, and LocalTalk/SDLC networking on the Z8530 SCC are not implemented (Z8530 Channel A asynchronous serial routes to MiSTer's `UART_*` lines in both IOP and Bypass modes).

---

## Verification

I verified the core across clean-sheet Verilator unit/adversarial testbenches, full-system Verilator simulation, and real Cyclone V MiSTer hardware:

- **Clean-Sheet Verilator Unit & Adversarial Test Suites** (`tb/unit/*_smoke`, `tb/unit/*_adv`, `tb/unit/cpu_*`, `tb/unit/fpu_*`) covering MC68030 microcode/EU/BIU/PMMU/faults, MC68882 FPU IEEE-754/CORDIC/BCD/`FSAVE`/`FRESTORE`, FMC/L2/RPU/SDRAM/DDR3, OSS/BIU30/Clocks, Dual 65C02 IOPs + ADB, VIA1/RTC/SCC/ASC, `344S0064-C` SCSI-DMA + SCSI-2 Targets, SWIM + Dual FDHD GCR/MFM, and NuBus `8•24` `JMFB` Video.
- **Full-System Verilator & Real-Hardware MiSTer Verification**:
  - 100% pass across all Critical and Non-Critical `Mac-IIfx.rom` POST diagnostics (`#84..#93`) and 48 kHz 4-voice ASC `BootBeep` chord.
  - **System 6.0.7**, **System 7.1**, and **System 7.5.5** (`1, 2, 4, 8, 24 bpp`, `640×480` through `1152×870`, up to `128 MB` dual-rank SDRAM, RPU parity On/Off, 24-bit/32-bit addressing, dual 800 KB GCR + 1.44 MB MFM floppy boot & read/write, AppleCD 300 CD-ROM mount, *IIfx Serial Switch* Faster/Compatible toggle).
  - **Apple A/UX 3.0.1bc (`SVR2 mc68030`)** booted via `344S0064-C` 32-bit Bus-Master SCSI-DMA and 68030 PMMU demand paging into multi-user root `CommandShell` and 32-bit Mac OS Finder environment, verified with C `libm`/`libc` floating-point tests and `fork()` `FSAVE`/`FRESTORE` context switching alongside PMMU page faults.

---

## License & Attribution

This core is licensed under the **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)**; see [`LICENSE`](LICENSE).

- **MC68030 CPU & PMMU (`rtl/cpu/mc68030/`) & MC68882 FPU (`rtl/fpu/mc68882/`)**: Original clean-sheet SystemVerilog (`GPL-3.0-or-later`) written from Motorola `MC68030UM/AD`, `M68000PM/AD`, `MC68881UM/AD`, and IEEE-754 hardware documentation.
- **VIA 6522 (`rtl/io/via6522.sv`) & Z8530 SCC (`rtl/io/z8530_scc.sv`)**: Adapted from Gideon Zweijtzer's `GPL-2.0-or-later` 6522 VIA implementation and open-source `GPL-2.0-or-later` Z8530 SCC RTL.
- **MiSTer Framework (`sys/*`)**: Verbatim [`Template_MiSTer`](https://github.com/MiSTer-devel/Template_MiSTer) framework by Alexey Melnikov (Sorgelig) and MiSTer contributors.
