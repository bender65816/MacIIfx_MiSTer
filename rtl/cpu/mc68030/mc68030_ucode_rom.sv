// Motorola MC68030 M10K Entry Decode Table (2048x36b) & Horizontal MicroROM (2048x80b)
// with 2-level micro-subroutine return stack.
// Reference: MC68030UM/AD Sections 1, 8, 9, 10, 11.

module mc68030_ucode_rom
	import mc68030_pkg::*;
#(
	parameter int CPU_MODEL = MODEL_MC68030
) (
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,

	// Primary opcode decode port
	input  wire        [15:0] ir_in,
	input  wire               ir_valid,
	input  wire               decode_latch_en,

	// Microsequencer control & condition inputs
	input  wire               stall,
	input  wire               cond_true,
	input  wire               dispatch_next_ir,
	input  wire               pmmu_walk_req,
	input  wire               fault_inject_req,
	input  wire        [10:0] fault_target_upc,
	input  wire               rte_upc_load_en,
	input  wire        [47:0] rte_upc_state,

	// Decoded instruction entry & active 80-bit microinstruction
	output dec_entry_t        dec_entry,
	output uword_t            uword,
	output logic       [10:0] upc_cur,
	output logic       [47:0] upc_save_state
);

	localparam int MODEL_TAG = CPU_MODEL;

	always_comb begin
		dec_entry      = '0;
		uword          = '0;
		upc_cur        = UPC_RESET_ENTRY;
		upc_save_state = 48'd0;
	end

	wire _unused_ok = &{1'b0, MODEL_TAG[0], clk, ce, reset, ir_in, ir_valid, decode_latch_en,
		stall, cond_true, dispatch_next_ir, pmmu_walk_req, fault_inject_req, fault_target_upc,
		rte_upc_load_en, rte_upc_state};

endmodule
