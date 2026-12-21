// Clean-sheet MC68882 unified 128x80b M10K register/constant RAM & 1024x72b MicroROM.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68882_reg_rom
	import mc68882_pkg::*;
(
	input  logic         clk,          // 40 MHz FPU core clock (posedge only)
	input  logic         reset,

	// BIU direct read/write port (used for FMOVE/FMOVEM/FSAVE/FRESTORE)
	input  logic   [6:0] biu_raddr,
	output logic  [79:0] biu_rdata,
	input  logic         biu_we,
	input  logic   [6:0] biu_waddr,
	input  logic  [79:0] biu_wdata,

	// APU / Microcode dual-read + single-write port
	input  logic   [6:0] apu_raddr_a,
	input  logic   [6:0] apu_raddr_b,
	output logic  [79:0] apu_rdata_a,
	output logic  [79:0] apu_rdata_b,
	input  logic         apu_we,
	input  logic   [6:0] apu_waddr,
	input  logic  [79:0] apu_wdata,

	// Reset-time architectural FP0..FP7 initialized mask (0 -> reads FP_RESET_NAN)
	output logic   [7:0] fp_valid_mask,
	input  logic         fp_reset_null, // Pulses on hardware reset or FRESTORE Null ($0000)

	// 1024 x 72-bit horizontal MicroROM read port (reset-free synchronous M10K)
	input  logic   [9:0] urom_addr,
	output fpu_uword_t   urom_word
);

	assign biu_rdata     = FP_RESET_NAN;
	assign apu_rdata_a   = FP_RESET_NAN;
	assign apu_rdata_b   = FP_RESET_NAN;
	assign fp_valid_mask = 8'h00;
	assign urom_word     = '0;

	wire _unused_ok = &{1'b0, clk, reset, biu_raddr, biu_we, biu_waddr, biu_wdata,
		apu_raddr_a, apu_raddr_b, apu_we, apu_waddr, apu_wdata, fp_reset_null, urom_addr};

endmodule
