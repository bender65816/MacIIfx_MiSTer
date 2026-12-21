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

# Tighten Fitter setup targets so 148.5 MHz ascal and 40/80 MHz core clocks cover -40C temperature inversion across all 4 corners
if {[info exists ::TimeQuestInfo(nameofexecutable)] && $::TimeQuestInfo(nameofexecutable) eq "quartus_fit"} {
	set_clock_uncertainty -add -setup 0.950 -from [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}] -to [get_clocks {pll_hdmi|pll_hdmi_inst|altera_pll_i|*[0].*|divclk}]
	set_clock_uncertainty -add -setup 0.350 -from [get_clocks {emu|pll|altera_pll_i|general[0].*|divclk}] -to [get_clocks {emu|pll|altera_pll_i|general[0].*|divclk}]
	set_clock_uncertainty -add -setup 0.200 -from [get_clocks {emu|pll|altera_pll_i|general[0].*|divclk emu|pll|altera_pll_i|general[1].*|divclk}] -to [get_clocks {emu|pll|altera_pll_i|general[1].*|divclk}]
}
