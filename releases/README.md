# Macintosh IIfx MiSTer Releases

## `MacIIfx_20261224.rbf`

- **Date**: `2026-12-24` (`v2026.12.24`)
- **Source Commit**: `25a690d20c1b65846e30a6c22c04990a5ecd9396`
- **Size**: `3,762,028` bytes
- **MD5**: `f7e7488764d62b21e5d8597d0d124cab`
- **SHA-256**: `4307b07ab1291d081f4ab43e13ad55125a1e4fcafddd8f9eb09bbd184541f34b`
- **Install Path**: `/media/fat/_Computer/MacIIfx_20261224.rbf`
- **Target Device**: Intel / Altera Cyclone V SE `5CSEBA6U23I7` (Quartus Prime 17.0.2 Lite, `SEED = 2`)
- **License**: `GPL-3.0-or-later`

### FPGA Fit & 4-Corner STA Summary

- **ALMs**: `26,014 / 41,910` (`62.07%`)
- **Registers**: `25,502`
- **M10K RAM Blocks**: `311 / 553` (`56.24%`, `2,460,468` bits)
- **DSP Blocks**: `24 / 112` (`21.43%`)
- **Clean-Sheet Processor Breakdown**:
  - `mc68030_top`: `6,722.2` ALMs, `27` M10Ks (`225,280` bits), `0` DSPs
  - `mc68882_top`: `3,143.0` ALMs, `81` M10Ks (`717,400` bits), `0` DSPs
- **4-Corner Setup Slack**: `+0.043 ns` worst-case (`0.000 ns` TNS across all 4 Slow/Fast corners; `clk_40` `+0.557 ns`, `clk_80` `+0.746 ns`, `clk_vid_100` `+0.498 ns`, `pll_hdmi` `+0.043 ns`)
- **4-Corner Hold Slack**: `+0.091 ns` worst-case (`0.000 ns` TNS across all 4 Slow/Fast corners)

### Release Highlights

- Complete Apple Macintosh IIfx (`820-0318-A`) architecture at `40.0000 MHz` under `GPL-3.0-or-later`: 100% clean-sheet M10K-microcoded `MC68030 + PMMU` (`rtl/cpu/mc68030/`) and `MC68882` FPU (`rtl/fpu/mc68882/`, zero DSPs), FMC (`344S1028-A`) with 32 KB write-through L2 SRAM cache and `4–128 MB` Bank A/B DRAM stitching, optional RPU parity ASIC, OSS (`344S0076-A`), BIU30 (`344S0074-A`), dual `1.9584 MHz` 65C02 IOPs (`344S1021-A`) with 32 KB SRAM each and bit-banged ADB, `344S0064-C` SCSI-DMA with embedded NCR 53C80 (3× HDDs + AppleCD 300 CD-ROM), SWIM (`343S0061-A`) with dual FDHD `400K/800K` GCR and `720K/1.44 MB` MFM read/write, VIA1 + 256B RTC/XPRAM (`343-0042-B`), Z8530 SCC, ASC (`344S0063` @ `$50F1_0000`), and NuBus Slot `$9` Macintosh Display Card 8•24 (`JMFB` `1–24 bpp`, `512×384` through `1152×870`).
- Matches real MC68030 silicon captures across `721 / 721` CPU instruction/exception tests (with unmasked `CCR`) and `40 / 40` on-die PMMU tests (including `PTEST #1..7` table-walk `MMUSR.T` handling per *MC68030UM/AD* Section 9.7 and unified 32-bit `DIVU.W`/`DIVS.W` overflow `CCR` flags) in both Verilator and real Cyclone V hardware.
- Verified on real `32 MB` single-rank and `128 MB` dual-rank MiSTer hardware across 100% of `Mac-IIfx.rom` (`$067C`, `$4147DD77`) POST diagnostics, 48 kHz ASC `BootBeep`, Classic Mac OS (**System 6.0.7**, **System 7.1**, **System 7.5.5** `1–24 bpp` at `1152×870`), and **Apple A/UX 3.0.1bc (`SVR2 mc68030`)** including preemptive `FSAVE`/`FRESTORE` context switching and C `libm`/`libc` floating-point tests.
