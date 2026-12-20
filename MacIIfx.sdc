derive_pll_clocks
derive_clock_uncertainty

# Decouple core PLL clocks (40/80 MHz core/SDRAM and 100 MHz video output)
# from 100 MHz spi_sck, HDMI, audio, HPS, and 50 MHz input oscillators.
set iifx_ram_ph_pin [get_pins {emu|pll|altera_pll_i|general[2].gpll~PLL_OUTPUT_COUNTER|divclk}]
if {[get_collection_size $iifx_ram_ph_pin] > 0} {
	create_generated_clock -name SDRAM_CLK -source $iifx_ram_ph_pin [get_ports {SDRAM_CLK}]
	set_clock_groups -exclusive \
		-group [get_clocks {SDRAM_CLK emu|pll|altera_pll_i|general[0].*|divclk emu|pll|altera_pll_i|general[1].*|divclk emu|pll|altera_pll_i|general[2].*|divclk}] \
		-group [get_clocks {emu|pll|altera_pll_i|general[3].*|divclk}] \
		-group [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}] \
		-group [get_clocks {pll_audio|pll_audio_inst|altera_pll_i|*[0].*|divclk}] \
		-group [get_clocks {spi_sck}] \
		-group [get_clocks {hdmi_sck}] \
		-group [get_clocks {*|h2f_user0_clk}] \
		-group [get_clocks {FPGA_CLK1_50}] \
		-group [get_clocks {FPGA_CLK2_50}] \
		-group [get_clocks {FPGA_CLK3_50}]
} else {
	set_clock_groups -asynchronous -group [get_clocks {emu|pll|altera_pll_i|general[0].*|divclk emu|pll|altera_pll_i|general[1].*|divclk emu|pll|altera_pll_i|general[2].*|divclk}]
	set_clock_groups -asynchronous -group [get_clocks {emu|pll|altera_pll_i|general[3].*|divclk}]
}

# Synchronizer 2-FF stages
set_false_path -to [get_keepers {*_meta*}]

# External SDRAM pins are locked in dedicated FAST_INPUT/OUTPUT pad silicon via sys/sys.tcl
set_false_path -from [get_ports {SDRAM_DQ[*]}] -to *
set_false_path -from * -to [get_ports {SDRAM_A[*] SDRAM_BA[*] SDRAM_DQ[*] SDRAM_DQML SDRAM_DQMH SDRAM_nCS SDRAM_nRAS SDRAM_nCAS SDRAM_nWE SDRAM_CKE}]

# MC68882 FPU datapath runs on clk_80 gated by a 1-of-2 ce_40m strobe (40 MHz microcycle)
set iifx_fpu_regs [get_keepers {*|mc68882_top:fpu|ap040_fpu:fpu_core|*}]
if {[get_collection_size $iifx_fpu_regs] > 0} {
	set iifx_fpu_ram [get_keepers {*|mc68882_top:fpu|ap040_fpu:fpu_core|altsyncram*}]
	if {[get_collection_size $iifx_fpu_ram] > 0} {
		set iifx_fpu_mc [remove_from_collection $iifx_fpu_regs $iifx_fpu_ram]
	} else {
		set iifx_fpu_mc $iifx_fpu_regs
	}
	set_multicycle_path -setup -end 2 -from $iifx_fpu_mc -to $iifx_fpu_mc
	set_multicycle_path -hold  -end 1 -from $iifx_fpu_mc -to $iifx_fpu_mc
}
