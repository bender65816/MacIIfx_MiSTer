// Motorola MC68882 hardware extension unit (MC68881/MC68882 User's Manual Sections 3, 4, 6):
//   - FMOVECR 80-bit constant ROM with FPCR precision/mode rounding
//   - FINT, FINTRZ, FGETEXP, FGETMAN, FSCALE, FMOD, FREM (with FPSR quotient byte)
//   - 76-bit Q4.72 iterative CORDIC + 144-bit range reduction for all 19 transcendentals
//   - 96-bit Packed-Decimal Real (.P) <-> 80-bit extended binary converter
//   - Denormal and unnormal S/D/X normalization and subnormal arithmetic fallback

`ifndef MC68882_EXT_SVH
`define MC68882_EXT_SVH

module mc68882_ref_ext (
	input  wire               clk,
	input  wire               reset,
	input  wire               abort,

	input  wire               req,
	input  wire         [2:0] req_mode,
	input  wire         [6:0] opmode,
	input  wire               is_fmovecr,
	input  wire         [2:0] fmt_sel,
	input  wire signed  [6:0] k_factor,
	input  wire        [79:0] src_a,
	input  wire        [79:0] dst_b,
	input  wire        [95:0] din_raw,
	input  wire         [3:0] fpcr_mode,

	output reg                done,
	output reg         [79:0] res_a,
	output reg                res_a_we,
	output reg         [79:0] res_b,
	output reg                res_b_we,
	output reg         [95:0] dout_raw,
	output reg          [3:0] res_cc,
	output reg                res_cc_we,
	output reg          [7:0] res_quot,
	output reg                res_quot_we,
	output reg          [7:0] res_exc,
	output reg          [4:0] res_aexc
);

	// Request modes
	localparam [2:0] MODE_OP        = 3'd0;
	localparam [2:0] MODE_UNPACK_P  = 3'd1;
	localparam [2:0] MODE_PACK_P    = 3'd2;
	localparam [2:0] MODE_NORM_MEM  = 3'd3;
	localparam [2:0] MODE_STORE_SUB = 3'd4;

	// Unpacked float tags
	localparam [1:0] FT_NUM  = 2'd0;
	localparam [1:0] FT_ZERO = 2'd1;
	localparam [1:0] FT_INF  = 2'd2;
	localparam [1:0] FT_NAN  = 2'd3;

	// Default positive nonsignaling NaN (MC68881/MC68882 UM 3.2.4)
	localparam [79:0] DEF_QNAN = 80'h7FFF_FFFF_FFFF_FFFF_FFFF;

	// Q4.72 and 144-bit range-reduction constants
	localparam signed [75:0] K_CIRC_Q72 = 76'sh09B74EDA8435E5A67F6;
	localparam signed [75:0] K_HYP_Q72  = 76'sh1351E87200EEC232965;
	localparam signed [75:0] PI2_Q72    = 76'sh1921FB54442D184698A;
	localparam signed [75:0] PI_Q72     = 76'sh3243F6A8885A308D313;
	localparam signed [75:0] LN2_Q72    = 76'sh0B17217F7D1CF79ABCA;
	localparam signed [75:0] ONE_Q72    = 76'sh1000000000000000000;
	localparam signed [75:0] TWO_Q72    = 76'sh2000000000000000000;

	localparam [71:0] INV_PI2_HI = 72'hA2F9836E4E441529FC; // 2/pi Q0.144 high
	localparam [71:0] INV_PI2_LO = 72'h2757D1F534DDC0DB63; // 2/pi Q0.144 low
	localparam [71:0] INV_LN2_HI = 72'hB8AA3B295C17F0BBBE; // log2(e) Q1.143 high
	localparam [71:0] INV_LN2_LO = 72'h87FED0691D3E88EB57; // log2(e) Q1.143 low
	localparam [71:0] LOG2_10_HI = 72'hD49A784BCD1B8AFE49; // log2(10) Q2.142 high
	localparam [71:0] LOG2_10_LO = 72'h2BF6FF4DAFDB4CD96C; // log2(10) Q2.142 low

	localparam [71:0] F72_PI     = 72'hC90FDAA22168C234C5; // exp = +1
	localparam [71:0] F72_PI2    = 72'hC90FDAA22168C234C5; // exp =  0
	localparam [71:0] F72_LN2    = 72'hB17217F7D1CF79ABCA; // exp = -1
	localparam [71:0] F72_LOG2E  = 72'hB8AA3B295C17F0BBBF; // exp =  0
	localparam [71:0] F72_LOG10E = 72'hDE5BD8A93728719535; // exp = -2
	localparam [71:0] F72_SQRT2  = 72'hB504F333F9DE648459; // exp =  0

	// 128 x 80 M10K constant ROM:
	//   [0..24]   : atan(2^-i) in Q4.72
	//   [33..56]  : atanh(2^-i) in Q4.72 (i = 1..24)
	//   [64..85]  : 22 documented FMOVECR constants {1'b0, exp[14:0], man_unrnd[63:0]}
	//   [96..108] : 10^(2^k) (k = 0..12) {8'd0, man72[71:0]}
	(* ramstyle = "M10K" *) reg [79:0] const_rom [0:127];
	reg  [6:0] rom_addr;
	reg [79:0] rom_q;

	integer ri;
	initial begin
		for (ri = 0; ri < 128; ri = ri + 1)
			const_rom[ri] = 80'd0;

		const_rom[  0] = 80'h0_0C90FDAA22168C234C5;
		const_rom[  1] = 80'h0_076B19C1586ED3DA2B8;
		const_rom[  2] = 80'h0_03EB6EBF25901BAC55B;
		const_rom[  3] = 80'h0_01FD5BA9AAC2F6DC659;
		const_rom[  4] = 80'h0_00FFAADDB967EF4E36D;
		const_rom[  5] = 80'h0_007FF556EEA5D892A14;
		const_rom[  6] = 80'h0_003FFEAAB776E5356F0;
		const_rom[  7] = 80'h0_001FFFD555BBBA972D0;
		const_rom[  8] = 80'h0_000FFFFAAAADDDDB94C;
		const_rom[  9] = 80'h0_0007FFFF55556EEEEA6;
		const_rom[ 10] = 80'h0_0003FFFFEAAAAB77777;
		const_rom[ 11] = 80'h0_0001FFFFFD55555BBBC;
		const_rom[ 12] = 80'h0_0000FFFFFFAAAAAADDE;
		const_rom[ 13] = 80'h0_00007FFFFFF5555556F;
		const_rom[ 14] = 80'h0_00003FFFFFFEAAAAAAB;
		const_rom[ 15] = 80'h0_00001FFFFFFFD555555;
		const_rom[ 16] = 80'h0_00000FFFFFFFFAAAAAB;
		const_rom[ 17] = 80'h0_000007FFFFFFFF55555;
		const_rom[ 18] = 80'h0_000003FFFFFFFFEAAAB;
		const_rom[ 19] = 80'h0_000001FFFFFFFFFD555;
		const_rom[ 20] = 80'h0_000000FFFFFFFFFFAAB;
		const_rom[ 21] = 80'h0_0000007FFFFFFFFFF55;
		const_rom[ 22] = 80'h0_0000003FFFFFFFFFFEB;
		const_rom[ 23] = 80'h0_0000001FFFFFFFFFFFD;
		const_rom[ 24] = 80'h0_0000001000000000000;

		const_rom[ 33] = 80'h0_08C9F53D5681854BB52;
		const_rom[ 34] = 80'h0_04162BBEA0451469C9E;
		const_rom[ 35] = 80'h0_0202B12393D5DEED329;
		const_rom[ 36] = 80'h0_01005588AD375ACDCB1;
		const_rom[ 37] = 80'h0_00800AAC448D77125A5;
		const_rom[ 38] = 80'h0_004001556222B472638;
		const_rom[ 39] = 80'h0_0020002AAB111235A6F;
		const_rom[ 40] = 80'h0_001000055558888AD1B;
		const_rom[ 41] = 80'h0_00080000AAAAC44448D;
		const_rom[ 42] = 80'h0_0004000015555622223;
		const_rom[ 43] = 80'h0_0002000002AAAAB1111;
		const_rom[ 44] = 80'h0_0001000000555555889;
		const_rom[ 45] = 80'h0_00008000000AAAAAAC4;
		const_rom[ 46] = 80'h0_0000400000015555556;
		const_rom[ 47] = 80'h0_0000200000002AAAAAB;
		const_rom[ 48] = 80'h0_0000100000000555555;
		const_rom[ 49] = 80'h0_00000800000000AAAAB;
		const_rom[ 50] = 80'h0_0000040000000015555;
		const_rom[ 51] = 80'h0_0000020000000002AAB;
		const_rom[ 52] = 80'h0_0000010000000000555;
		const_rom[ 53] = 80'h0_00000080000000000AB;
		const_rom[ 54] = 80'h0_0000004000000000015;
		const_rom[ 55] = 80'h0_0000002000000000003;
		const_rom[ 56] = 80'h0_0000001000000000000;

		const_rom[ 64] = 80'h4000_C90FDAA22168C234; // $00 pi
		const_rom[ 65] = 80'h3FFD_9A209A84FBCFF798; // $0B log10(2)
		const_rom[ 66] = 80'h4000_ADF85458A2BB4A9A; // $0C e
		const_rom[ 67] = 80'h3FFF_B8AA3B295C17F0BB; // $0D log2(e)
		const_rom[ 68] = 80'h3FFD_DE5BD8A937287195; // $0E log10(e)
		const_rom[ 69] = 80'h0000_0000000000000000; // $0F 0.0
		const_rom[ 70] = 80'h3FFE_B17217F7D1CF79AB; // $30 ln(2)
		const_rom[ 71] = 80'h4000_935D8DDDAAA8AC16; // $31 ln(10)
		const_rom[ 72] = 80'h3FFF_8000000000000000; // $32 10^0
		const_rom[ 73] = 80'h4002_A000000000000000; // $33 10^1
		const_rom[ 74] = 80'h4005_C800000000000000; // $34 10^2
		const_rom[ 75] = 80'h400C_9C40000000000000; // $35 10^4
		const_rom[ 76] = 80'h4019_BEBC200000000000; // $36 10^8
		const_rom[ 77] = 80'h4034_8E1BC9BF04000000; // $37 10^16
		const_rom[ 78] = 80'h4069_9DC5ADA82B70B59D; // $38 10^32
		const_rom[ 79] = 80'h40D3_C2781F49FFCFA6D5; // $39 10^64
		const_rom[ 80] = 80'h41A8_93BA47C980E98CDF; // $3A 10^128
		const_rom[ 81] = 80'h4351_AA7EEBFB9DF9DE8D; // $3B 10^256
		const_rom[ 82] = 80'h46A3_E319A0AEA60E91C6; // $3C 10^512
		const_rom[ 83] = 80'h4D48_C976758681750C17; // $3D 10^1024
		const_rom[ 84] = 80'h5A92_9E8B3B5DC53D5DE4; // $3E 10^2048
		const_rom[ 85] = 80'h7525_C46052028A20979A; // $3F 10^4096

		const_rom[ 96] = 80'h00_A00000000000000000; // 10^1
		const_rom[ 97] = 80'h00_C80000000000000000; // 10^2
		const_rom[ 98] = 80'h00_9C4000000000000000; // 10^4
		const_rom[ 99] = 80'h00_BEBC20000000000000; // 10^8
		const_rom[100] = 80'h00_8E1BC9BF0400000000; // 10^16
		const_rom[101] = 80'h00_9DC5ADA82B70B59DF0; // 10^32
		const_rom[102] = 80'h00_C2781F49FFCFA6D53D; // 10^64
		const_rom[103] = 80'h00_93BA47C980E98CDFC6; // 10^128
		const_rom[104] = 80'h00_AA7EEBFB9DF9DE8DDE; // 10^256
		const_rom[105] = 80'h00_E319A0AEA60E91C6CC; // 10^512
		const_rom[106] = 80'h00_C976758681750C1765; // 10^1024
		const_rom[107] = 80'h00_9E8B3B5DC53D5DE4A7; // 10^2048
		const_rom[108] = 80'h00_C46052028A20979AC9; // 10^4096
	end

	// Reset-free M10K synchronous ROM read
	always @(posedge clk) begin
		rom_q <= const_rom[rom_addr];
	end

	function [6:0] fmovecr_rom_idx;
		input [6:0] off;
		begin
			case (off)
				7'h00: fmovecr_rom_idx = 7'd64;
				7'h0B: fmovecr_rom_idx = 7'd65;
				7'h0C: fmovecr_rom_idx = 7'd66;
				7'h0D: fmovecr_rom_idx = 7'd67;
				7'h0E: fmovecr_rom_idx = 7'd68;
				7'h0F: fmovecr_rom_idx = 7'd69;
				7'h30: fmovecr_rom_idx = 7'd70;
				7'h31: fmovecr_rom_idx = 7'd71;
				7'h32: fmovecr_rom_idx = 7'd72;
				7'h33: fmovecr_rom_idx = 7'd73;
				7'h34: fmovecr_rom_idx = 7'd74;
				7'h35: fmovecr_rom_idx = 7'd75;
				7'h36: fmovecr_rom_idx = 7'd76;
				7'h37: fmovecr_rom_idx = 7'd77;
				7'h38: fmovecr_rom_idx = 7'd78;
				7'h39: fmovecr_rom_idx = 7'd79;
				7'h3A: fmovecr_rom_idx = 7'd80;
				7'h3B: fmovecr_rom_idx = 7'd81;
				7'h3C: fmovecr_rom_idx = 7'd82;
				7'h3D: fmovecr_rom_idx = 7'd83;
				7'h3E: fmovecr_rom_idx = 7'd84;
				7'h3F: fmovecr_rom_idx = 7'd85;
				default: fmovecr_rom_idx = 7'd69;
			endcase
		end
	endfunction

	function [2:0] fmovecr_grs;
		input [6:0] off;
		begin
			case (off)
				7'h00: fmovecr_grs = 3'd7;
				7'h0B: fmovecr_grs = 3'd5;
				7'h0C: fmovecr_grs = 3'd5;
				7'h0D: fmovecr_grs = 3'd5;
				7'h0E: fmovecr_grs = 3'd1;
				7'h30: fmovecr_grs = 3'd7;
				7'h31: fmovecr_grs = 3'd7;
				7'h38: fmovecr_grs = 3'd7;
				7'h39: fmovecr_grs = 3'd1;
				7'h3A: fmovecr_grs = 3'd7;
				7'h3B: fmovecr_grs = 3'd7;
				7'h3C: fmovecr_grs = 3'd7;
				7'h3D: fmovecr_grs = 3'd3;
				7'h3E: fmovecr_grs = 3'd5;
				7'h3F: fmovecr_grs = 3'd7;
				default: fmovecr_grs = 3'd0;
			endcase
		end
	endfunction

	function signed [18:0] pow10_exp2;
		input [3:0] k;
		begin
			case (k)
				4'd0:  pow10_exp2 = 19'sd3;
				4'd1:  pow10_exp2 = 19'sd6;
				4'd2:  pow10_exp2 = 19'sd13;
				4'd3:  pow10_exp2 = 19'sd26;
				4'd4:  pow10_exp2 = 19'sd53;
				4'd5:  pow10_exp2 = 19'sd106;
				4'd6:  pow10_exp2 = 19'sd212;
				4'd7:  pow10_exp2 = 19'sd425;
				4'd8:  pow10_exp2 = 19'sd850;
				4'd9:  pow10_exp2 = 19'sd1700;
				4'd10: pow10_exp2 = 19'sd3401;
				4'd11: pow10_exp2 = 19'sd6803;
				default: pow10_exp2 = 19'sd13606;
			endcase
		end
	endfunction

	function [63:0] pow10_int;
		input [4:0] d;
		begin
			case (d)
				5'd0:  pow10_int = 64'd1;
				5'd1:  pow10_int = 64'd10;
				5'd2:  pow10_int = 64'd100;
				5'd3:  pow10_int = 64'd1000;
				5'd4:  pow10_int = 64'd10000;
				5'd5:  pow10_int = 64'd100000;
				5'd6:  pow10_int = 64'd1000000;
				5'd7:  pow10_int = 64'd10000000;
				5'd8:  pow10_int = 64'd100000000;
				5'd9:  pow10_int = 64'd1000000000;
				5'd10: pow10_int = 64'd10000000000;
				5'd11: pow10_int = 64'd100000000000;
				5'd12: pow10_int = 64'd1000000000000;
				5'd13: pow10_int = 64'd10000000000000;
				5'd14: pow10_int = 64'd100000000000000;
				5'd15: pow10_int = 64'd1000000000000000;
				5'd16: pow10_int = 64'd10000000000000000;
				default: pow10_int = 64'd100000000000000000;
			endcase
		end
	endfunction

	function [6:0] clz64;
		input [63:0] v;
		reg        val [0:63];
		reg  [5:0] cnt [0:63];
		integer    k, i;
		begin
			for (i = 0; i < 64; i = i + 1) begin
				val[i] = v[i];
				cnt[i] = 6'd0;
			end
			for (k = 1; k <= 6; k = k + 1)
				for (i = 0; i < (64 >> k); i = i + 1) begin
					cnt[i] = val[2*i+1] ? cnt[2*i+1] : (cnt[2*i] | (6'd1 << (k - 1)));
					val[i] = val[2*i+1] | val[2*i];
				end
			clz64 = val[0] ? {1'b0, cnt[0]} : 7'd64;
		end
	endfunction

	function [6:0] clz76;
		input [75:0] v;
		reg [6:0] hi_lz;
		reg [6:0] lo_lz;
		begin
			if (v[75:64] != 12'd0) begin
				if      (v[75]) hi_lz = 7'd0;
				else if (v[74]) hi_lz = 7'd1;
				else if (v[73]) hi_lz = 7'd2;
				else if (v[72]) hi_lz = 7'd3;
				else if (v[71]) hi_lz = 7'd4;
				else if (v[70]) hi_lz = 7'd5;
				else if (v[69]) hi_lz = 7'd6;
				else if (v[68]) hi_lz = 7'd7;
				else if (v[67]) hi_lz = 7'd8;
				else if (v[66]) hi_lz = 7'd9;
				else if (v[65]) hi_lz = 7'd10;
				else            hi_lz = 7'd11;
				clz76 = hi_lz;
			end else begin
				lo_lz = clz64(v[63:0]);
				clz76 = (lo_lz == 7'd64) ? 7'd76 : (7'd12 + lo_lz);
			end
		end
	endfunction

	function [76:0] shr76_core;
		input [75:0] v;
		input [6:0]  n;
		reg   [75:0] x;
		reg          s;
		integer      k;
		begin
			x = v;
			s = 1'b0;
			if (n >= 7'd76) begin
				x = 76'd0;
				s = (v != 76'd0);
			end else begin
				for (k = 0; k < 7; k = k + 1)
					if (n[k]) begin
						s = s | (|(x & ((76'd1 << (1 << k)) - 76'd1)));
						x = x >> (1 << k);
					end
			end
			shr76_core = {x, s};
		end
	endfunction

	function ieee_round_up;
		input [1:0] rmode;
		input       lsb;
		input       g;
		input       rs;
		input       sgn;
		begin
			case (rmode)
				2'b00:   ieee_round_up = g && (rs || lsb);
				2'b01:   ieee_round_up = 1'b0;
				2'b10:   ieee_round_up = sgn && (g || rs);
				default: ieee_round_up = !sgn && (g || rs);
			endcase
		end
	endfunction

	function is_dyadic_op;
		input [6:0] op;
		begin
			case (op)
				7'h20, 7'h21, 7'h22, 7'h23, 7'h24, 7'h25, 7'h26, 7'h27, 7'h28, 7'h38:
					is_dyadic_op = 1'b1;
				default:
					is_dyadic_op = 1'b0;
			endcase
		end
	endfunction

	function signed [15:0] calc_bcd_p10;
		input [18:0] hdr; // din_raw[94:76]
		reg [3:0]  e3_n, e2_n, e1_n, e0_n;
		reg [13:0] e10_u;
		begin
			e3_n  = (hdr[17:16] == 2'b10 || hdr[3:0] <= 4'd9) ? hdr[3:0] : 4'd0;
			e2_n  = (hdr[15:12] <= 4'd9) ? hdr[15:12] : 4'd0;
			e1_n  = (hdr[11:8]  <= 4'd9) ? hdr[11:8]  : 4'd0;
			e0_n  = (hdr[7:4]   <= 4'd9) ? hdr[7:4]   : 4'd0;
			e10_u = {10'd0, e3_n} * 14'd1000 + {10'd0, e2_n} * 14'd100 +
			        {10'd0, e1_n} * 14'd10   + {10'd0, e0_n};
			calc_bcd_p10 = (hdr[18] ? -$signed({2'b00, e10_u}) : $signed({2'b00, e10_u})) - 16'sd16;
		end
	endfunction

	// Micro-sequencer states
	localparam [6:0]
		ST_IDLE              = 7'd0,
		ST_UNP_A1            = 7'd1,
		ST_UNP_A2            = 7'd2,
		ST_UNP_B1            = 7'd3,
		ST_UNP_B2            = 7'd4,
		ST_DISPATCH          = 7'd5,
		ST_FMOVECR_RD        = 7'd6,
		ST_FMOVECR_GO        = 7'd7,
		ST_FINT              = 7'd8,
		ST_FGETEXP           = 7'd9,
		ST_REM_INIT          = 7'd10,
		ST_REM_LOOP          = 7'd11,
		ST_REM_POST          = 7'd12,
		ST_REM_NORM1         = 7'd13,
		ST_REM_NORM2         = 7'd14,
		ST_NMEM_1            = 7'd15,
		ST_NMEM_2            = 7'd16,
		ST_STSUB_GO          = 7'd17,
		ST_UPK_DIG           = 7'd18,
		ST_UPK_NORM1         = 7'd19,
		ST_UPK_NORM2         = 7'd20,
		ST_UPK_SCALE_RD      = 7'd21,
		ST_UPK_SCALE_W       = 7'd22,
		ST_UPK_SCALE_GO      = 7'd23,
		ST_UPK_DONE          = 7'd24,
		ST_PK_EST            = 7'd25,
		ST_PK_SC1_RD         = 7'd26,
		ST_PK_SC1_W          = 7'd27,
		ST_PK_SC1_GO         = 7'd28,
		ST_PK_ADJ            = 7'd29,
		ST_PK_ADJ_POST       = 7'd30,
		ST_PK_SC2_RD         = 7'd31,
		ST_PK_SC2_W          = 7'd32,
		ST_PK_SC2_GO         = 7'd33,
		ST_PK_RND            = 7'd34,
		ST_PK_DD_M           = 7'd35,
		ST_PK_DD_E           = 7'd36,
		ST_PK_PACK           = 7'd37,
		ST_TRIG_RR1          = 7'd38,
		ST_TRIG_RR2          = 7'd39,
		ST_TRIG_RR3          = 7'd40,
		ST_TRIG_RR4          = 7'd41,
		ST_TRIG_POST         = 7'd42,
		ST_TRIG_POST2        = 7'd43,
		ST_TRIG_SCOS         = 7'd44,
		ST_TRIG_TAN          = 7'd45,
		ST_ATAN_PREP         = 7'd46,
		ST_ATAN_INV          = 7'd47,
		ST_ATAN_POST         = 7'd48,
		ST_ASIN_1            = 7'd49,
		ST_ASIN_2            = 7'd50,
		ST_ASIN_3            = 7'd51,
		ST_ASIN_4            = 7'd52,
		ST_ACOS_FIX          = 7'd53,
		ST_EXP_RR1           = 7'd54,
		ST_EXP_RR2           = 7'd55,
		ST_EXP_RR3           = 7'd56,
		ST_EXP_RR4           = 7'd57,
		ST_EXP_POST          = 7'd58,
		ST_HYP_TAIL1         = 7'd59,
		ST_HYP_TAIL2         = 7'd60,
		ST_HYP_TAIL3         = 7'd61,
		ST_LOG_PREP          = 7'd62,
		ST_LOG_POST1         = 7'd63,
		ST_LOG_POST2         = 7'd64,
		ST_LOG_SCALE         = 7'd65,
		ST_ATANH_1           = 7'd66,
		ST_ATANH_2           = 7'd67,
		ST_SUB_CMP           = 7'd68,
		ST_UADD_1            = 7'd70,
		ST_UADD_2            = 7'd71,
		ST_UADD_3            = 7'd72,
		ST_UADD_4            = 7'd73,
		ST_UMUL_LOOP         = 7'd74,
		ST_UDIV_0            = 7'd75,
		ST_UDIV_LOOP         = 7'd76,
		ST_USQRT_LOOP        = 7'd77,
		ST_CORDIC_RD         = 7'd78,
		ST_CORDIC_W          = 7'd79,
		ST_CORDIC_STEP       = 7'd80,
		ST_Q2F_1             = 7'd81,
		ST_Q2F_2             = 7'd82,
		ST_RND_1             = 7'd83,
		ST_RND_UNF           = 7'd84,
		ST_FINISH            = 7'd85,
		ST_ATAN_FIX_GO       = 7'd86,
		ST_HYP_TANH_DIV      = 7'd87,
		ST_LOG_K_MUL         = 7'd88,
		ST_LOG_K_ADD         = 7'd89,
		ST_ATANH_DIRECT_POST = 7'd90,
		ST_ATANH_3           = 7'd91,
		ST_RR_INIT           = 7'd92,
		ST_RR_SHIFT          = 7'd93,
		ST_STSUB_PACK        = 7'd94,
		ST_PK_RND2           = 7'd95,
		ST_UADD_3B           = 7'd96,
		ST_Q2F_1B            = 7'd97;

	(* syn_encoding = "user" *) reg [6:0] st;
	reg [6:0] uop_ret;
	reg [6:0] q2f_ret;
	reg [6:0] rr_ret;

	// Latched request inputs
	reg        [2:0] r_mode;
	reg        [6:0] r_op;
	reg        [2:0] r_fmt;
	reg signed [6:0] r_k;
	reg       [79:0] r_src_a;
	reg       [79:0] r_dst_b;
	reg       [95:0] r_din;
	reg        [1:0] r_prec;
	reg        [1:0] r_rnd;
	reg              r_force_ext;
	reg              r_sgl_ext;
	reg              r_inex_is_1;

	// Working float registers: fa, fb, fc, fd
	reg               fa_s, fb_s, fc_s, fd_s;
	reg         [1:0] fa_t, fb_t, fc_t, fd_t;
	reg signed [18:0] fa_e, fb_e, fc_e, fd_e;
	reg        [71:0] fa_m, fb_m, fc_m, fd_m;

	// Unpack / normalizer latch
	reg        [6:0] lz_q;
	reg       [75:0] q2f_in;
	reg              q2f_sgn;
	reg              q2f_take_abs;
	reg              q2f_use_sgn;

	// U_ADD scratch
	reg              add_eff_sub;
	reg       [72:0] add_big_m;
	reg       [72:0] add_sh_m;
	reg        [6:0] add_sh_cnt;

	// U_MUL / U_DIV / U_SQRT / Range-Reduction scratch
	reg       [74:0] mul_acc;
	reg       [71:0] mul_mcand;
	reg       [71:0] mul_mplier;
	reg              mul_sticky;
	reg              mul_raw_mode;
	reg       [71:0] mul_raw_lo;
	reg      [143:0] rr_prod_lo;
	reg      [215:0] rr_sh;
	reg        [7:0] rr_cnt;
	reg              rr_left;
	reg       [71:0] saved_denom_m;
	reg signed [18:0] saved_denom_e;

	reg       [72:0] div_rem;
	reg       [72:0] div_div;
	reg       [71:0] div_q;
	reg       [74:0] sq_rem;
	reg       [73:0] sq_rad;
	reg        [6:0] iter_cnt;

	// FMOD / FREM scratch
	reg       [18:0] rem_steps;
	reg        [6:0] rem_qbyte;
	reg              rem_qsign;

	// CORDIC registers (Q4.72 signed)
	reg signed [75:0] cx, cy, cz;
	reg signed [75:0] cordic_xsh_q;
	reg        [6:0]  c_idx;
	reg               c_hyp;
	reg               c_vec;
	reg               c_rep_done;
	reg        [1:0]  trig_quad;
	reg               trig_xsgn;
	reg signed [18:0] exp_k;
	reg               exp_k_zero;
	reg               acos_neg;
	reg               atan_inv_flag;

	// BCD unpack / pack scratch
	reg       [63:0] bcd_mint;
	reg       [67:0] bcd_sh;
	reg       [71:0] dd_bcd;
	reg       [15:0] dd_ebcd;
	reg       [15:0] dd_ebin;
	reg signed [15:0] bcd_p10;
	reg       [15:0] bcd_p10_abs;
	reg        [3:0] bcd_k_idx;
	reg signed [15:0] pk_e10;
	reg signed [15:0] pk_ndig;
	reg        [4:0] pk_sc2_rem;

	// Rounder scratch
	reg       [66:0] rnd_unf_v;
	reg        [6:0] rnd_unf_cnt;
	reg signed [18:0] rnd_emin_q;
	reg        [1:0] rnd_pr_q;

	//----------------------------------------------------------------------
	// Pure combinational datapath cones (keeps sequential block 100% `<=`)
	//----------------------------------------------------------------------
	reg [71:0] dd_bcd_add3;
	reg [15:0] dd_ebcd_add3;
	integer ddi;
	always @* begin
		for (ddi = 0; ddi < 18; ddi = ddi + 1) begin
			if (dd_bcd[ddi*4 +: 4] >= 4'd5)
				dd_bcd_add3[ddi*4 +: 4] = dd_bcd[ddi*4 +: 4] + 4'd3;
			else
				dd_bcd_add3[ddi*4 +: 4] = dd_bcd[ddi*4 +: 4];
		end
		for (ddi = 0; ddi < 4; ddi = ddi + 1) begin
			if (dd_ebcd[ddi*4 +: 4] >= 4'd5)
				dd_ebcd_add3[ddi*4 +: 4] = dd_ebcd[ddi*4 +: 4] + 4'd3;
			else
				dd_ebcd_add3[ddi*4 +: 4] = dd_ebcd[ddi*4 +: 4];
		end
	end

	wire signed [75:0] cordic_angle = (c_idx <= 7'd24) ? $signed(rom_q[75:0]) :
	                                  $signed(76'd1 << (7'd72 - c_idx));

	wire signed [47:0] est_log10_prod = $signed(fa_e) * 48'sd1262611;
	wire signed [15:0] est_log10_val  = $signed(est_log10_prod[37:22]);

	// Combinational NaN propagation word
	wire use_dst_nan = is_dyadic_op(r_op) && (fb_t == FT_NAN);
	wire [79:0] prop_qnan = use_dst_nan ? {r_dst_b[79], 15'h7FFF, r_dst_b[63], 1'b1, r_dst_b[61:0]} :
	                                      {r_src_a[79], 15'h7FFF, r_src_a[63], 1'b1, r_src_a[61:0]};

	// Combinational FSCALE integer extract (for 0 <= fa_e <= 14)
	wire [15:0] fscale_u = fa_m[71:56] >> (4'd15 - fa_e[3:0]);
	wire signed [18:0] fscale_s = fa_s ? -$signed({3'd0, fscale_u}) : $signed({3'd0, fscale_u});

	// Combinational FCMP compare
	reg scmp_eq, scmp_gt;
	always @* begin : scmp_comb
		reg dbig;
		scmp_eq = (fb_t == FT_ZERO && fa_t == FT_ZERO) ||
		          (fb_t == fa_t && fb_s == fa_s && fb_t != FT_ZERO &&
		           (fb_t == FT_INF || (fb_e == fa_e && fb_m == fa_m)));
		if (fb_t == FT_ZERO)      scmp_gt = fa_s;
		else if (fa_t == FT_ZERO) scmp_gt = !fb_s;
		else if (fb_s != fa_s)    scmp_gt = !fb_s;
		else begin
			if (fb_t == FT_INF)      dbig = 1'b1;
			else if (fa_t == FT_INF) dbig = 1'b0;
			else dbig = (fb_e > fa_e) || (fb_e == fa_e && fb_m > fa_m);
			scmp_gt = fb_s ? !dbig : dbig;
		end
	end

	// Combinational FINT helper
	reg        fint_lt1_up, fint_mid_inx, fint_mid_carry;
	reg [63:0] fint_mid_man;
	always @* begin : fint_comb
		reg        g_b, rs_b;
		reg  [5:0] fpos;
		reg [63:0] m64, fmask, imask;
		reg        lsb_i, g_i, rs_i, up_i;
		reg [64:0] m_inc;
		g_b         = (fa_e == -19'sd1);
		rs_b        = (fa_e == -19'sd1) ? (fa_m[70:8] != 63'd0) : 1'b1;
		fint_lt1_up = ieee_round_up(r_rnd, 1'b0, g_b, rs_b, fa_s);

		m64   = fa_m[71:8];
		fpos  = (fa_e >= 19'sd0 && fa_e < 19'sd63) ? (6'd63 - fa_e[5:0]) : 6'd1;
		fmask = (64'd1 << fpos) - 64'd1;
		imask = ~fmask;
		lsb_i = m64[fpos];
		g_i   = m64[fpos - 6'd1];
		rs_i  = (fpos >= 6'd2) ? ((m64 & ((64'd1 << (fpos - 6'd1)) - 64'd1)) != 64'd0) : 1'b0;
		up_i  = ieee_round_up(r_rnd, lsb_i, g_i, rs_i, fa_s);
		m_inc = {1'b0, m64 & imask} + (up_i ? (65'd1 << fpos) : 65'd0);

		fint_mid_inx   = g_i || rs_i;
		fint_mid_carry = m_inc[64];
		fint_mid_man   = m_inc[63:0];
	end

	//----------------------------------------------------------------------
	// Shared 75-bit Subtractor/Comparator, CLZ76, Left Shifter & Right Shifter
	//----------------------------------------------------------------------
	wire [74:0] usqrt_rsh = {sq_rem[72:0], sq_rad[73:72]};
	wire [74:0] usqrt_tr  = {1'b0, div_q, 2'b01};

	wire [73:0] frem_two_rem = (fb_e == (fa_e - 19'sd1)) ? {1'b0, div_rem} : {div_rem, 1'b0};
	wire [73:0] frem_one_div = {1'b0, div_div};
	wire        frem_inc_q   = (frem_two_rem > frem_one_div) ||
	                           ((frem_two_rem == frem_one_div) && rem_qbyte[0]);

	reg [74:0] shared_sub_a;
	reg [74:0] shared_sub_b;
	always @* begin
		case (st)
			ST_UADD_3: begin
				shared_sub_a = {2'b00, add_big_m};
				shared_sub_b = {2'b00, add_sh_m};
			end
			ST_UDIV_0: begin
				shared_sub_a = {3'b000, fa_m};
				shared_sub_b = {3'b000, fb_m};
			end
			ST_USQRT_LOOP: begin
				shared_sub_a = usqrt_rsh;
				shared_sub_b = usqrt_tr;
			end
			ST_REM_POST: begin
				if (fb_e == (fa_e - 19'sd1)) begin
					shared_sub_a = {1'b0, div_div, 1'b0};
					shared_sub_b = {2'b00, div_rem};
				end else begin
					shared_sub_a = {2'b00, div_div};
					shared_sub_b = {2'b00, div_rem};
				end
			end
			default: begin
				shared_sub_a = {2'b00, div_rem};
				shared_sub_b = {2'b00, div_div};
			end
		endcase
	end
	wire [75:0] shared_sub_diff = {1'b0, shared_sub_a} - {1'b0, shared_sub_b};
	wire        shared_sub_ge   = !shared_sub_diff[75];

	wire        rem_step_qbit = shared_sub_ge;
	wire [72:0] rem_step_rsub = shared_sub_ge ? shared_sub_diff[72:0] : div_rem;
	wire [73:0] frem_dsub_m1  = shared_sub_diff[73:0];
	wire [72:0] frem_dsub_0   = shared_sub_diff[72:0];

	wire        uadd_swap  = (fb_e > fa_e) || (fb_e == fa_e && fb_m > fa_m);
	wire [18:0] uadd_de    = uadd_swap ? $unsigned(fb_e - fa_e) : $unsigned(fa_e - fb_e);
	wire [73:0] uadd_sum74 = {1'b0, add_big_m} + {1'b0, add_sh_m};
	wire [72:0] uadd_dif73 = shared_sub_diff[72:0];

	wire               nmem_is_int = (r_fmt == 3'd0) || (r_fmt == 3'd4) || (r_fmt == 3'd6);
	wire signed [31:0] nmem_ival   = (r_fmt == 3'd0) ? $signed(r_din[95:64]) :
	                                 (r_fmt == 3'd4) ? $signed({{16{r_din[95]}}, r_din[95:80]}) :
	                                                   $signed({{24{r_din[95]}}, r_din[95:88]});
	wire               nmem_sgn    = nmem_is_int ? nmem_ival[31] : r_din[95];
	wire        [31:0] nmem_imag   = nmem_ival[31] ? (32'd0 - $unsigned(nmem_ival)) : $unsigned(nmem_ival);

	wire [63:0] nmem_man64 = nmem_is_int     ? {nmem_imag, 32'd0} :
	                         (r_fmt == 3'd1) ? {(r_din[94:87] != 8'd0),  r_din[86:64], 40'd0} :
	                         (r_fmt == 3'd5) ? {(r_din[94:84] != 11'd0), r_din[83:32], 11'd0} :
	                                           r_din[63:0];

	wire [75:0] q2f_abs_mag = (q2f_take_abs && q2f_in[75]) ? (76'd0 - q2f_in) : q2f_in;

	reg [75:0] shared_clz_in;
	always @* begin
		case (st)
			ST_UNP_A1:    shared_clz_in = {r_src_a[63:0], 12'd0};
			ST_UNP_B1:    shared_clz_in = {r_dst_b[63:0], 12'd0};
			ST_NMEM_1:    shared_clz_in = {nmem_man64, 12'd0};
			ST_UPK_NORM1: shared_clz_in = {bcd_mint, 12'd0};
			default:      shared_clz_in = q2f_in;
		endcase
	end
	wire [6:0] shared_clz_out = clz76(shared_clz_in);

	wire        nmem_sub_shift = (st == ST_NMEM_2) && (r_fmt == 3'd2) &&
	                             ({1'b0, r_din[94:80]} < {9'd0, lz_q});
	wire  [6:0] norm_sh_amt    = nmem_sub_shift ? {1'b0, r_din[85:80]} : lz_q;
	wire [75:0] uadd_normsh    = q2f_in << norm_sh_amt;

	wire [6:0] pk_scnt      = (fa_e >= 19'sd70) ? 7'd0 : (7'd70 - fa_e[6:0]);
	wire [6:0] fa_neg_e_amt = (fa_e <= -19'sd76) ? 7'd76 : $unsigned(-fa_e[6:0]);

	wire signed [75:0] cordic_shr_src = (st == ST_CORDIC_W) ? cx : cy;
	wire               cordic_shr_neg = cordic_shr_src[75];

	reg [75:0] shared_shr_in;
	reg  [6:0] shared_shr_amt;
	always @* begin
		case (st)
			ST_CORDIC_W, ST_CORDIC_STEP: begin
				shared_shr_in  = cordic_shr_neg ? ~$unsigned(cordic_shr_src) : $unsigned(cordic_shr_src);
				shared_shr_amt = c_idx;
			end
			ST_PK_RND: begin
				shared_shr_in  = {3'd0, fa_m, 1'b0};
				shared_shr_amt = pk_scnt;
			end
			ST_UADD_2: begin
				shared_shr_in  = {3'd0, add_sh_m};
				shared_shr_amt = add_sh_cnt;
			end
			ST_RND_UNF: begin
				shared_shr_in  = {9'd0, rnd_unf_v};
				shared_shr_amt = rnd_unf_cnt;
			end
			default: begin
				shared_shr_in  = {3'd0, fa_m, 1'b0};
				shared_shr_amt = fa_neg_e_amt;
			end
		endcase
	end
	wire [76:0]        shared_shr_res = shr76_core(shared_shr_in, shared_shr_amt);
	wire [72:0]        shared_shr73_s = {shared_shr_res[73:2], shared_shr_res[1] | shared_shr_res[0]};
	wire [66:0]        shared_shr67_s = {shared_shr_res[67:2], shared_shr_res[1] | shared_shr_res[0]};
	wire signed [75:0] fa_q72_shr     = $signed(shared_shr_res[76:1]);

	// Combinational Packed-Decimal rounding & packing
	reg        pk_rnd_inx;
	reg [63:0] pk_rnd_vint, pk_rnd_lim;
	reg  [6:0] pk_sh_unused;
	always @* begin : pk_rnd_comb
		reg [72:0] sh_p;
		reg        up_p;
		sh_p         = shared_shr73_s;
		pk_sh_unused = sh_p[72:66];
		up_p         = ieee_round_up(r_rnd, sh_p[2], sh_p[1], sh_p[0], fc_s);
		pk_rnd_vint  = sh_p[65:2] + {63'd0, up_p};
		pk_rnd_inx   = (sh_p[1:0] != 2'd0);
		pk_rnd_lim   = pow10_int(pk_ndig[4:0]);
	end

	wire  [4:0] pk_pad_nibs  = 5'd17 - pk_ndig[4:0];
	wire [67:0] pk_aligned_m = uadd_normsh[75:8];

	// Combinational Range-Reduction extractors (from shifted rr_sh[88:0])
	wire [144:0] rr_hi_sum = {73'd0, rr_prod_lo[143:72]} + {1'b0, mul_acc[71:0], mul_raw_lo};
	wire signed [18:0] rr_bp_init = (rr_ret == ST_TRIG_RR3) ? (19'sd215 - fa_e) :
	                                (r_op == 7'h12)         ? (19'sd213 - fa_e) :
	                                                          (19'sd214 - fa_e);
	wire signed [18:0] rr_rsh_amt = rr_bp_init - 19'sd72;
	wire signed [18:0] rr_lsh_amt = 19'sd72 - rr_bp_init;

	reg  [1:0] rr_trig_quad;
	reg        rr_f_neg;
	reg [71:0] rr_f_abs72;
	reg [16:0] rr_exp_kmag;
	reg        rr_unused_fold;
	always @* begin : rr_comb
		reg signed [75:0] fmag, fq;
		reg               use_abs;
		reg        [75:0] fabs76;

		rr_trig_quad   = rr_sh[73:72] + {1'b0, rr_sh[71]};
		rr_exp_kmag    = rr_sh[88:72] + {16'd0, rr_sh[71]};
		fmag           = $signed({{5{rr_sh[71]}}, rr_sh[70:0]});
		use_abs        = (st == ST_TRIG_RR3) || (r_op == 7'h02) || (r_op == 7'h19) || (r_op == 7'h09);
		fq             = (!use_abs && trig_xsgn) ? -fmag : fmag;
		rr_f_neg       = (fq < 76'sd0);
		fabs76         = rr_f_neg ? $unsigned(-fq) : $unsigned(fq);
		rr_f_abs72     = fabs76[71:0];
		rr_unused_fold = (|rr_sh[215:89]) ^ (|fabs76[75:72]) ^ rr_hi_sum[144] ^ (|rr_rsh_amt[18:8]) ^ (|rr_lsh_amt[18:8]);
	end

	// Combinational Trig quadrant resolver
	reg signed [75:0] trig_sv, trig_cv;
	always @* begin
		case (trig_quad)
			2'd0: begin trig_sv =  cy; trig_cv =  cx; end
			2'd1: begin trig_sv =  cx; trig_cv = -cy; end
			2'd2: begin trig_sv = -cy; trig_cv = -cx; end
			default: begin trig_sv = -cx; trig_cv =  cy; end
		endcase
		if (trig_xsgn) trig_sv = -trig_sv;
	end

	// Combinational ATAN / ACOS angle resolver
	reg signed [75:0] atan_final_ang;
	always @* begin
		atan_final_ang = atan_inv_flag ? (PI2_Q72 - cz) : cz;
		if (acos_neg)
			atan_final_ang = PI_Q72 - atan_final_ang;
	end

	// Combinational U_MUL / U_DIV / U_SQRT / CORDIC step helpers
	reg [74:0] umul_s75;
	always @* begin : umul_comb
		reg [73:0] aterm;
		case (mul_mplier[1:0])
			2'd1: aterm = {2'b00, mul_mcand};
			2'd2: aterm = {1'b0, mul_mcand, 1'b0};
			2'd3: aterm = {2'b00, mul_mcand} + {1'b0, mul_mcand, 1'b0};
			default: aterm = 74'd0;
		endcase
		umul_s75 = mul_acc + {1'b0, aterm};
	end

	wire        udiv_qb   = shared_sub_ge;
	wire [72:0] udiv_rs   = shared_sub_ge ? shared_sub_diff[72:0] : div_rem;
	wire        usqrt_qb  = shared_sub_ge;
	wire [74:0] usqrt_rem = shared_sub_ge ? shared_sub_diff[74:0] : usqrt_rsh;

	wire               cordic_dneg   = c_vec ? (cy >= 76'sd0) : (cz < 76'sd0);
	wire signed [75:0] cordic_sh_mux = $signed(cordic_shr_neg ? ~shared_shr_res[76:1] : shared_shr_res[76:1]);
	wire signed [75:0] cordic_xsh    = cordic_xsh_q;
	wire signed [75:0] cordic_ysh    = cordic_sh_mux;
	wire               cordic_cx_sub = c_hyp ? cordic_dneg : !cordic_dneg;

	// Combinational integer store helper (for 0 <= fa_e <= 31 in MODE_STORE_SUB)
	wire [32:0] st_int_mag = fint_mid_carry ? (33'd1 << (fa_e[4:0] + 5'd1)) :
	                         ({1'b0, fint_mid_man[63:32]} >> (5'd31 - fa_e[4:0]));
	wire [32:0] st_int_max = (r_fmt == 3'd0) ? (fa_s ? 33'h0_8000_0000 : 33'h0_7FFF_FFFF) :
	                         (r_fmt == 3'd4) ? (fa_s ? 33'h0_0000_8000 : 33'h0_0000_7FFF) :
	                                           (fa_s ? 33'h0_0000_0080 : 33'h0_0000_007F);
	wire        st_int_ovf = (st_int_mag > st_int_max);
	wire [31:0] st_int_2c  = fa_s ? (32'd0 - st_int_mag[31:0]) : st_int_mag[31:0];
	wire [31:0] st_nan_qm  = r_src_a[63:32] | 32'h4000_0000;
	wire signed [18:0] st_sd_eunb = $signed({4'd0, res_a[78:64]}) - 19'sd16383;

	// Combinational IEEE rounder cones (ST_RND_1 and ST_RND_UNF)
	reg  [1:0]        rnd_pr_c;
	reg signed [18:0] rnd_emin_c, rnd_emax_c;
	reg               rnd_is_unf, rnd_is_ovf, rnd_inx_c;
	reg [79:0]        rnd_res_c;
	reg  [3:0]        rnd_cc_c;
	reg  [3:0]        rnd_eb_unused;
	wire [18:0]       rnd_unf_diff = $unsigned(rnd_emin_c - fa_e);
	always @* begin : rnd1_comb
		reg [63:0] m64, rmask, rinc;
		reg  [2:0] grs;
		reg        up, tomax;
		reg [64:0] m_sum;
		reg signed [18:0] er;
		reg [18:0] eb;

		rnd_pr_c = r_force_ext ? 2'd0 :
		           (r_sgl_ext || r_prec == 2'b01) ? 2'd1 :
		           (r_prec == 2'b00) ? 2'd0 : 2'd2;
		rnd_emin_c = (!r_sgl_ext && rnd_pr_c == 2'd1) ? -19'sd126 :
		             (!r_sgl_ext && rnd_pr_c == 2'd2) ? -19'sd1022 : -19'sd16383;
		rnd_emax_c = (!r_sgl_ext && rnd_pr_c == 2'd1) ? 19'sd127 :
		             (!r_sgl_ext && rnd_pr_c == 2'd2) ? 19'sd1023 : 19'sd16383;

		rnd_is_unf = (fa_t == FT_NUM) && (fa_e < rnd_emin_c);
		m64 = fa_m[71:8];
		grs = {fa_m[7], fa_m[6], (fa_m[5:0] != 6'd0)};
		case (rnd_pr_c)
			2'd1: begin
				up        = ieee_round_up(r_rnd, m64[40], m64[39], (m64[38:0] != 39'd0) || (grs != 3'd0), fa_s);
				rnd_inx_c = (m64[39:0] != 40'd0) || (grs != 3'd0);
				rmask     = 64'hFFFF_FF00_0000_0000;
				rinc      = 64'h0000_0100_0000_0000;
			end
			2'd2: begin
				up        = ieee_round_up(r_rnd, m64[11], m64[10], (m64[9:0] != 10'd0) || (grs != 3'd0), fa_s);
				rnd_inx_c = (m64[10:0] != 11'd0) || (grs != 3'd0);
				rmask     = 64'hFFFF_FFFF_FFFF_F800;
				rinc      = 64'h0000_0000_0000_0800;
			end
			default: begin
				up        = ieee_round_up(r_rnd, m64[0], grs[2], (grs[1:0] != 2'd0), fa_s);
				rnd_inx_c = (grs != 3'd0);
				rmask     = 64'hFFFF_FFFF_FFFF_FFFF;
				rinc      = 64'h0000_0000_0000_0001;
			end
		endcase
		m_sum = {1'b0, m64 & rmask} + (up ? {1'b0, rinc} : 65'd0);
		er    = m_sum[64] ? (fa_e + 19'sd1) : fa_e;
		if (m_sum[64]) m_sum = {2'b01, 63'd0};
		rnd_is_ovf = (fa_t == FT_NUM) && (er > rnd_emax_c);

		if (fa_t == FT_NAN) begin
			eb        = 19'd0;
			rnd_res_c = DEF_QNAN;
			rnd_cc_c  = 4'b0001;
		end else if (fa_t == FT_ZERO) begin
			eb        = 19'd0;
			rnd_res_c = {fa_s, 79'd0};
			rnd_cc_c  = {fa_s, 1'b1, 1'b0, 1'b0};
		end else if (fa_t == FT_INF) begin
			eb        = 19'd0;
			rnd_res_c = {fa_s, 15'h7FFF, 64'd0};
			rnd_cc_c  = {fa_s, 1'b0, 1'b1, 1'b0};
		end else if (rnd_is_ovf) begin
			tomax = (r_rnd == 2'b01) || (r_rnd == 2'b10 && !fa_s) || (r_rnd == 2'b11 && fa_s);
			if (tomax) begin
				eb        = $unsigned(rnd_emax_c + 19'sd16383);
				rnd_res_c = {fa_s, eb[14:0], r_sgl_ext ? 64'hFFFF_FFFF_FFFF_FFFF : rmask};
				rnd_cc_c  = {fa_s, 1'b0, 1'b0, 1'b0};
			end else begin
				eb        = 19'd0;
				rnd_res_c = {fa_s, 15'h7FFF, 64'd0};
				rnd_cc_c  = {fa_s, 1'b0, 1'b1, 1'b0};
			end
		end else begin
			eb        = $unsigned(er + 19'sd16383);
			rnd_res_c = {fa_s, eb[14:0], m_sum[63:0]};
			rnd_cc_c  = {fa_s, 1'b0, 1'b0, 1'b0};
		end
		rnd_eb_unused = eb[18:15];
	end

	reg        unf_inx_c;
	reg [79:0] unf_res_c;
	reg  [3:0] unf_cc_c;
	reg  [3:0] unf_eb_unused;
	always @* begin : rnd_unf_comb
		reg [66:0] shv;
		reg [63:0] rmask, rinc;
		reg        up;
		reg [64:0] m_sum;
		reg [18:0] emin_b;
		shv = shared_shr67_s;
		case (rnd_pr_q)
			2'd1: begin
				up        = ieee_round_up(r_rnd, shv[43], shv[42], (shv[41:0] != 42'd0), fa_s);
				unf_inx_c = (shv[42:0] != 43'd0);
				rmask     = 64'hFFFF_FF00_0000_0000;
				rinc      = 64'h0000_0100_0000_0000;
			end
			2'd2: begin
				up        = ieee_round_up(r_rnd, shv[14], shv[13], (shv[12:0] != 13'd0), fa_s);
				unf_inx_c = (shv[13:0] != 14'd0);
				rmask     = 64'hFFFF_FFFF_FFFF_F800;
				rinc      = 64'h0000_0000_0000_0800;
			end
			default: begin
				up        = ieee_round_up(r_rnd, shv[3], shv[2], (shv[1:0] != 2'd0), fa_s);
				unf_inx_c = (shv[2:0] != 3'd0);
				rmask     = 64'hFFFF_FFFF_FFFF_FFFF;
				rinc      = 64'h0000_0000_0000_0001;
			end
		endcase
		m_sum  = {1'b0, shv[66:3] & rmask} + (up ? {1'b0, rinc} : 65'd0);
		emin_b = $unsigned(rnd_emin_q + 19'sd16383);
		if (m_sum[64]) begin
			unf_res_c = {fa_s, emin_b[14:0] + 15'd1, 64'h8000_0000_0000_0000};
			unf_cc_c  = {fa_s, 1'b0, 1'b0, 1'b0};
		end else if (m_sum[63:0] == 64'd0) begin
			unf_res_c = {fa_s, 79'd0};
			unf_cc_c  = {fa_s, 1'b1, 1'b0, 1'b0};
		end else begin
			// For extended precision gradual underflow without integer-bit carry, biased exp is 0
			unf_res_c = {fa_s, (rnd_pr_q == 2'd0 && !m_sum[63]) ? 15'd0 : emin_b[14:0], m_sum[63:0]};
			unf_cc_c  = {fa_s, 1'b0, 1'b0, 1'b0};
		end
		unf_eb_unused = emin_b[18:15];
	end

	//----------------------------------------------------------------------
	// Pure Non-Blocking Sequential FSM
	//----------------------------------------------------------------------
	always @(posedge clk) begin
		if (reset) begin
			st            <= ST_IDLE;
			uop_ret       <= ST_IDLE;
			q2f_ret       <= ST_IDLE;
			rr_ret        <= ST_IDLE;
			rom_addr      <= 7'd0;
			done          <= 1'b0;
			res_a         <= 80'd0;
			res_a_we      <= 1'b0;
			res_b         <= 80'd0;
			res_b_we      <= 1'b0;
			dout_raw      <= 96'd0;
			res_cc        <= 4'd0;
			res_cc_we     <= 1'b0;
			res_quot      <= 8'd0;
			res_quot_we   <= 1'b0;
			res_exc       <= 8'd0;
			res_aexc      <= 5'd0;
			r_mode        <= 3'd0;
			r_op          <= 7'd0;
			r_fmt         <= 3'd0;
			r_k           <= 7'sd0;
			r_src_a       <= 80'd0;
			r_dst_b       <= 80'd0;
			r_din         <= 96'd0;
			r_prec        <= 2'd0;
			r_rnd         <= 2'd0;
			r_force_ext   <= 1'b0;
			r_sgl_ext     <= 1'b0;
			r_inex_is_1   <= 1'b0;
			fa_s          <= 1'b0; fa_t <= FT_ZERO; fa_e <= 19'sd0; fa_m <= 72'd0;
			fb_s          <= 1'b0; fb_t <= FT_ZERO; fb_e <= 19'sd0; fb_m <= 72'd0;
			fc_s          <= 1'b0; fc_t <= FT_ZERO; fc_e <= 19'sd0; fc_m <= 72'd0;
			fd_s          <= 1'b0; fd_t <= FT_ZERO; fd_e <= 19'sd0; fd_m <= 72'd0;
			lz_q          <= 7'd0;
			q2f_in        <= 76'd0;
			q2f_sgn       <= 1'b0;
			q2f_take_abs  <= 1'b0;
			q2f_use_sgn   <= 1'b0;
			add_eff_sub   <= 1'b0;
			add_big_m     <= 73'd0;
			add_sh_m      <= 73'd0;
			add_sh_cnt    <= 7'd0;
			mul_acc       <= 75'd0;
			mul_mcand     <= 72'd0;
			mul_mplier    <= 72'd0;
			mul_sticky    <= 1'b0;
			mul_raw_mode  <= 1'b0;
			mul_raw_lo    <= 72'd0;
			rr_prod_lo    <= 144'd0;
			rr_sh         <= 216'd0;
			rr_cnt        <= 8'd0;
			rr_left       <= 1'b0;
			saved_denom_m <= 72'd0;
			saved_denom_e <= 19'sd0;
			div_rem       <= 73'd0;
			div_div       <= 73'd0;
			div_q         <= 72'd0;
			sq_rem        <= 75'd0;
			sq_rad        <= 74'd0;
			iter_cnt      <= 7'd0;
			rem_steps     <= 19'd0;
			rem_qbyte     <= 7'd0;
			rem_qsign     <= 1'b0;
			cx            <= 76'sd0;
			cy            <= 76'sd0;
			cz            <= 76'sd0;
			cordic_xsh_q  <= 76'sd0;
			c_idx         <= 7'd0;
			c_hyp         <= 1'b0;
			c_vec         <= 1'b0;
			c_rep_done    <= 1'b0;
			trig_quad     <= 2'd0;
			trig_xsgn     <= 1'b0;
			exp_k         <= 19'sd0;
			exp_k_zero    <= 1'b0;
			acos_neg      <= 1'b0;
			atan_inv_flag <= 1'b0;
			bcd_mint      <= 64'd0;
			bcd_sh        <= 68'd0;
			dd_bcd        <= 72'd0;
			dd_ebcd       <= 16'd0;
			dd_ebin       <= 16'd0;
			bcd_p10       <= 16'sd0;
			bcd_p10_abs   <= 16'd0;
			bcd_k_idx     <= 4'd0;
			pk_e10        <= 16'sd0;
			pk_ndig       <= 16'sd0;
			pk_sc2_rem    <= 5'd0;
			rnd_unf_v     <= 67'd0;
			rnd_unf_cnt   <= 7'd0;
			rnd_emin_q    <= 19'sd0;
			rnd_pr_q      <= 2'd0;
		end else if (abort) begin
			st   <= ST_IDLE;
			done <= 1'b0;
		end else begin
			done <= 1'b0;

			case (st)
				ST_IDLE: begin
					if (req) begin
						r_mode      <= req_mode;
						r_op        <= opmode;
						r_fmt       <= fmt_sel;
						r_k         <= k_factor;
						r_src_a     <= src_a;
						r_dst_b     <= dst_b;
						r_din       <= din_raw;
						r_prec      <= fpcr_mode[3:2];
						r_rnd       <= fpcr_mode[1:0];
						r_force_ext <= 1'b0;
						r_sgl_ext   <= 1'b0;
						r_inex_is_1 <= 1'b0;
						q2f_take_abs<= 1'b0;
						q2f_use_sgn <= 1'b0;
						uop_ret     <= ST_IDLE;

						res_a_we    <= 1'b0;
						res_b_we    <= 1'b0;
						res_cc_we   <= 1'b0;
						res_quot_we <= 1'b0;
						res_exc     <= 8'd0;
						res_aexc    <= 5'd0;

						if (req_mode == MODE_NORM_MEM) begin
							st <= ST_NMEM_1;
						end else if (req_mode == MODE_UNPACK_P) begin
							r_force_ext <= 1'b1;
							r_inex_is_1 <= 1'b1;
							if (din_raw[93:92] == 2'b11) begin
								if ({din_raw[67:64], din_raw[63:0]} == 68'd0) begin
									res_a <= {din_raw[95], 15'h7FFF, 64'd0};
								end else begin
									res_a <= {din_raw[95], 15'h7FFF, 2'b11, din_raw[61:0]};
									if (!din_raw[62]) begin
										res_exc[6]  <= 1'b1;
										res_aexc[4] <= 1'b1;
									end
								end
								st <= ST_FINISH;
							end else begin
								bcd_p10  <= calc_bcd_p10(din_raw[94:76]);
								bcd_mint <= 64'd0;
								bcd_sh   <= {din_raw[67:64], din_raw[63:0]};
								iter_cnt <= 7'd0;
								st       <= ST_UPK_DIG;
							end
						end else if (req_mode == MODE_OP && is_fmovecr) begin
							rom_addr <= fmovecr_rom_idx(opmode);
							st       <= ST_FMOVECR_RD;
						end else begin
							st <= ST_UNP_A1;
						end
					end
				end

				ST_UNP_A1: begin
					fa_s <= r_src_a[79];
					if (r_src_a[78:64] == 15'h7FFF) begin
						fa_t <= (r_src_a[62:0] != 63'd0) ? FT_NAN : FT_INF;
						fa_e <= 19'sd16384;
						fa_m <= (r_src_a[62:0] != 63'd0) ? {1'b1, r_src_a[62:0], 8'd0} : 72'h80_0000_0000_0000_0000;
						st   <= (r_mode == MODE_OP && is_dyadic_op(r_op)) ? ST_UNP_B1 : ST_DISPATCH;
					end else if (r_src_a[63:0] == 64'd0) begin
						fa_t <= FT_ZERO;
						fa_e <= 19'sd0;
						fa_m <= 72'd0;
						st   <= (r_mode == MODE_OP && is_dyadic_op(r_op)) ? ST_UNP_B1 : ST_DISPATCH;
					end else begin
						fa_t   <= FT_NUM;
						q2f_in <= {r_src_a[63:0], 12'd0};
						lz_q   <= shared_clz_out;
						st     <= ST_UNP_A2;
					end
				end

				ST_UNP_A2: begin
					fa_m <= {uadd_normsh[75:12], 8'd0};
					fa_e <= $signed({4'd0, r_src_a[78:64]}) - 19'sd16383 - $signed({12'd0, lz_q});
					st   <= (r_mode == MODE_OP && is_dyadic_op(r_op)) ? ST_UNP_B1 : ST_DISPATCH;
				end

				ST_UNP_B1: begin
					fb_s <= r_dst_b[79];
					if (r_dst_b[78:64] == 15'h7FFF) begin
						fb_t <= (r_dst_b[62:0] != 63'd0) ? FT_NAN : FT_INF;
						fb_e <= 19'sd16384;
						fb_m <= (r_dst_b[62:0] != 63'd0) ? {1'b1, r_dst_b[62:0], 8'd0} : 72'h80_0000_0000_0000_0000;
						st   <= ST_DISPATCH;
					end else if (r_dst_b[63:0] == 64'd0) begin
						fb_t <= FT_ZERO;
						fb_e <= 19'sd0;
						fb_m <= 72'd0;
						st   <= ST_DISPATCH;
					end else begin
						fb_t   <= FT_NUM;
						q2f_in <= {r_dst_b[63:0], 12'd0};
						lz_q   <= shared_clz_out;
						st     <= ST_UNP_B2;
					end
				end

				ST_UNP_B2: begin
					fb_m <= {uadd_normsh[75:12], 8'd0};
					fb_e <= $signed({4'd0, r_dst_b[78:64]}) - 19'sd16383 - $signed({12'd0, lz_q});
					st   <= ST_DISPATCH;
				end

				ST_NMEM_1: begin
					if (r_fmt == 3'd1 && r_din[94:87] == 8'hFF) begin
						res_a    <= {r_din[95], 15'h7FFF, (r_din[86:64] != 23'd0), r_din[86:64], 40'd0};
						res_b_we <= 1'b0;
						st       <= ST_FINISH;
					end else if (r_fmt == 3'd5 && r_din[94:84] == 11'h7FF) begin
						res_a    <= {r_din[95], 15'h7FFF, (r_din[83:32] != 52'd0), r_din[83:32], 11'd0};
						res_b_we <= 1'b0;
						st       <= ST_FINISH;
					end else if (r_fmt == 3'd2 && r_din[94:80] == 15'h7FFF) begin
						res_a    <= {r_din[95], 15'h7FFF, r_din[63:0]};
						res_b_we <= 1'b0;
						st       <= ST_FINISH;
					end else if (nmem_man64 == 64'd0) begin
						res_a    <= {nmem_sgn, 15'd0, 64'd0};
						res_b_we <= 1'b0;
						st       <= ST_FINISH;
					end else begin
						q2f_in <= {nmem_man64, 12'd0};
						lz_q   <= shared_clz_out;
						st     <= ST_NMEM_2;
					end
				end

				ST_NMEM_2: begin
					if (nmem_is_int) begin
						res_a    <= {nmem_sgn, 15'd16414 - {8'd0, lz_q}, uadd_normsh[75:12]};
						res_b_we <= 1'b0;
					end else if (r_fmt == 3'd1) begin
						res_a    <= {r_din[95],
						             (r_din[94:87] == 8'd0) ? (15'd16257 - {8'd0, lz_q}) : (15'd16256 + {7'd0, r_din[94:87]}),
						             uadd_normsh[75:12]};
						res_b_we <= 1'b0;
					end else if (r_fmt == 3'd5) begin
						res_a    <= {r_din[95],
						             (r_din[94:84] == 11'd0) ? (15'd15361 - {8'd0, lz_q}) : (15'd15360 + {4'd0, r_din[94:84]}),
						             uadd_normsh[75:12]};
						res_b_we <= 1'b0;
					end else if ({1'b0, r_din[94:80]} >= {9'd0, lz_q}) begin
						res_a    <= {r_din[95], r_din[94:80] - {8'd0, lz_q}, uadd_normsh[75:12]};
						res_b_we <= 1'b0;
					end else begin
						res_a    <= {r_din[95], 15'd0, uadd_normsh[75:12]};
						res_b_we <= 1'b1;
					end
					st <= ST_FINISH;
				end

				ST_FMOVECR_RD: st <= ST_FMOVECR_GO;

				ST_FMOVECR_GO: begin
					res_a_we  <= 1'b1;
					res_cc_we <= 1'b1;
					fa_s      <= 1'b0;
					if (rom_q[63:0] == 64'd0) begin
						fa_t <= FT_ZERO;
						fa_e <= 19'sd0;
						fa_m <= 72'd0;
					end else begin
						fa_t <= FT_NUM;
						fa_e <= $signed({4'd0, rom_q[78:64]}) - 19'sd16383;
						fa_m <= {rom_q[63:0], fmovecr_grs(r_op), 5'd0};
					end
					st <= ST_RND_1;
				end

				ST_UPK_DIG: begin
					bcd_mint <= ({bcd_mint[60:0], 3'b000} + {bcd_mint[62:0], 1'b0}) +
					            {60'd0, (bcd_sh[67:64] <= 4'd9) ? bcd_sh[67:64] : 4'd0};
					bcd_sh   <= {bcd_sh[63:0], 4'd0};
					if (iter_cnt == 7'd16)
						st <= ST_UPK_NORM1;
					else
						iter_cnt <= iter_cnt + 7'd1;
				end

				ST_UPK_NORM1: begin
					if (bcd_mint == 64'd0) begin
						fa_s <= r_din[95];
						fa_t <= FT_ZERO;
						st   <= ST_RND_1;
					end else begin
						q2f_in <= {bcd_mint, 12'd0};
						lz_q   <= shared_clz_out;
						st     <= ST_UPK_NORM2;
					end
				end

				ST_UPK_NORM2: begin
					fa_s <= r_din[95];
					fa_t <= FT_NUM;
					fa_m <= {uadd_normsh[75:12], 8'd0};
					fa_e <= 19'sd63 - $signed({12'd0, lz_q});
					if (bcd_p10 > 16'sd4950) begin
						fa_e    <= 19'sd20000;
						uop_ret <= ST_UPK_DONE;
						st      <= ST_RND_1;
					end else if (bcd_p10 < -16'sd4970) begin
						fa_e    <= -19'sd20000;
						uop_ret <= ST_UPK_DONE;
						st      <= ST_RND_1;
					end else begin
						bcd_p10_abs <= (bcd_p10 < 16'sd0) ? $unsigned(-bcd_p10) : $unsigned(bcd_p10);
						bcd_k_idx   <= 4'd0;
						st          <= ST_UPK_SCALE_RD;
					end
				end

				ST_UPK_SCALE_RD: begin
					if (bcd_k_idx == 4'd13) begin
						uop_ret <= ST_IDLE;
						st      <= ST_RND_1;
					end else if (bcd_p10_abs[bcd_k_idx]) begin
						rom_addr <= 7'd96 + {3'd0, bcd_k_idx};
						st       <= ST_UPK_SCALE_W;
					end else begin
						bcd_k_idx <= bcd_k_idx + 4'd1;
					end
				end

				ST_UPK_SCALE_W: st <= ST_UPK_SCALE_GO;

				ST_UPK_SCALE_GO: begin
					fb_s      <= 1'b0;
					fb_t      <= FT_NUM;
					fb_e      <= pow10_exp2(bcd_k_idx);
					fb_m <= rom_q[71:0];
					bcd_k_idx <= bcd_k_idx + 4'd1;
					uop_ret   <= ST_UPK_SCALE_RD;
					if (bcd_p10 < 16'sd0) begin
						st <= ST_UDIV_0;
					end else begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= rom_q[71:0];
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b0;
						fa_e         <= fa_e + pow10_exp2(bcd_k_idx);
						iter_cnt     <= 7'd0;
						st           <= ST_UMUL_LOOP;
					end
				end

				ST_UPK_DONE: st <= ST_FINISH;

				ST_DISPATCH: begin
					if (r_mode == MODE_PACK_P) begin
						if (fa_t == FT_NAN) begin
							if (!r_src_a[62]) begin
								res_exc[6]  <= 1'b1;
								res_aexc[4] <= 1'b1;
							end
							dout_raw <= {fa_s, 3'b111, 12'hFFF, 16'h0000, 2'b01, r_src_a[61:0]};
							st       <= ST_FINISH;
						end else if (r_k > 7'sd17) begin
							res_exc[5]  <= 1'b1;
							res_aexc[4] <= 1'b1;
							dout_raw    <= 96'h7FFF0000_FFFF_FFFF_FFFF_FFFF;
							st          <= ST_FINISH;
						end else if (fa_t == FT_INF) begin
							dout_raw <= {fa_s, 3'b111, 12'hFFF, 16'h0000, 64'd0};
							st       <= ST_FINISH;
						end else if (fa_t == FT_ZERO) begin
							dout_raw <= {fa_s, 95'd0};
							st       <= ST_FINISH;
						end else begin
							st <= ST_PK_EST;
						end
					end else if (r_mode == MODE_STORE_SUB) begin
						st <= ST_STSUB_GO;
					end else if (fa_t == FT_NAN || (is_dyadic_op(r_op) && fb_t == FT_NAN)) begin
						if (fa_t == FT_NAN && !r_src_a[62]) begin
							res_exc[6]  <= 1'b1;
							res_aexc[4] <= 1'b1;
						end
						if (is_dyadic_op(r_op) && fb_t == FT_NAN && !r_dst_b[62]) begin
							res_exc[6]  <= 1'b1;
							res_aexc[4] <= 1'b1;
						end
						res_a     <= prop_qnan;
						res_a_we  <= (r_op != 7'h38) && (r_op != 7'h3A);
						if ((r_op & 7'h78) == 7'h30) begin
							res_b    <= prop_qnan;
							res_b_we <= 1'b1;
						end
						res_cc    <= {prop_qnan[79], 1'b0, 1'b0, 1'b1};
						res_cc_we <= 1'b1;
						st        <= ST_FINISH;
					end else begin
						res_a_we  <= (r_op != 7'h38) && (r_op != 7'h3A);
						res_cc_we <= 1'b1;

						case (r_op)
							7'h01, 7'h03: begin
								r_force_ext <= 1'b1;
								if (r_op == 7'h03) r_rnd <= 2'b01;
								st <= ST_FINT;
							end
							7'h1E, 7'h1F: st <= ST_FGETEXP;
							7'h26: begin
								if (fa_t == FT_INF) begin
									res_exc[5]  <= 1'b1;
									res_aexc[4] <= 1'b1;
									fa_t        <= FT_NAN;
									st          <= ST_RND_1;
								end else if (fb_t == FT_INF || fb_t == FT_ZERO) begin
									fa_s <= fb_s;
									fa_t <= fb_t;
									st   <= ST_RND_1;
								end else if (fa_t == FT_ZERO || fa_e < 19'sd0) begin
									fa_s <= fb_s; fa_t <= fb_t; fa_e <= fb_e; fa_m <= fb_m;
									st   <= ST_RND_1;
								end else if (fa_e >= 19'sd15) begin
									fa_s <= fb_s;
									fa_t <= FT_NUM;
									fa_e <= fa_s ? -19'sd40000 : 19'sd40000;
									fa_m <= fb_m;
									st   <= ST_RND_1;
								end else begin
									fa_s <= fb_s;
									fa_t <= FT_NUM;
									fa_e <= fb_e + fscale_s;
									fa_m <= fb_m;
									st   <= ST_RND_1;
								end
							end
							7'h21, 7'h25: st <= ST_REM_INIT;
							7'h0E, 7'h1D, 7'h0F,
							7'h30, 7'h31, 7'h32, 7'h33, 7'h34, 7'h35, 7'h36, 7'h37: begin
								if (fa_t == FT_INF) begin
									res_exc[5]  <= 1'b1;
									res_aexc[4] <= 1'b1;
									if ((r_op & 7'h78) == 7'h30) begin
										res_b    <= DEF_QNAN;
										res_b_we <= 1'b1;
									end
									fa_t <= FT_NAN;
									st   <= ST_RND_1;
								end else if (fa_t == FT_ZERO) begin
									if (r_op == 7'h1D) begin
										fa_s <= 1'b0;
										fa_t <= FT_NUM;
										fa_e <= 19'sd0;
										fa_m <= 72'h80_0000_0000_0000_0000;
									end else begin
										if ((r_op & 7'h78) == 7'h30) begin
											res_b    <= 80'h3FFF_8000_0000_0000_0000;
											res_b_we <= 1'b1;
										end
										fa_t <= FT_ZERO;
									end
									st <= ST_RND_1;
								end else begin
									st <= ST_TRIG_RR1;
								end
							end
							7'h0A:        st <= ST_ATAN_PREP;
							7'h0C, 7'h1C: st <= ST_ASIN_1;
							7'h10, 7'h08, 7'h11, 7'h12, 7'h02, 7'h19, 7'h09: st <= ST_EXP_RR1;
							7'h14, 7'h06, 7'h15, 7'h16: st <= ST_LOG_PREP;
							7'h0D:        st <= ST_ATANH_1;
							7'h00, 7'h18, 7'h1A: begin
								if (r_op == 7'h18) fa_s <= 1'b0;
								if (r_op == 7'h1A) fa_s <= ~fa_s;
								st <= ST_RND_1;
							end
							7'h38, 7'h3A: st <= ST_SUB_CMP;
							7'h22, 7'h28: begin
								fc_s <= (r_op == 7'h28) ? ~fa_s : fa_s;
								fc_t <= fa_t; fc_e <= fa_e; fc_m <= fa_m;
								fa_s <= fb_s; fa_t <= fb_t; fa_e <= fb_e; fa_m <= fb_m;
								fb_s <= (r_op == 7'h28) ? ~fa_s : fa_s;
								fb_t <= fa_t; fb_e <= fa_e; fb_m <= fa_m;
								uop_ret <= ST_RND_1;
								st      <= ST_UADD_1;
							end
							7'h23, 7'h27: begin
								if (r_op == 7'h27) begin
									r_prec    <= 2'b01;
									r_sgl_ext <= 1'b1;
								end
								if ((fa_t == FT_INF && fb_t == FT_ZERO) || (fa_t == FT_ZERO && fb_t == FT_INF)) begin
									res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
									fa_t <= FT_NAN; st <= ST_RND_1;
								end else if (fa_t == FT_INF || fb_t == FT_INF) begin
									fa_s <= fa_s ^ fb_s; fa_t <= FT_INF; st <= ST_RND_1;
								end else if (fa_t == FT_ZERO || fb_t == FT_ZERO) begin
									fa_s <= fa_s ^ fb_s; fa_t <= FT_ZERO; st <= ST_RND_1;
								end else begin
									fa_s         <= fa_s ^ fb_s;
									fa_e         <= fa_e + fb_e;
									mul_acc <= 75'd0;
									mul_mcand <= (r_op == 7'h27) ? (fa_m & 72'hFFFF_FF00_0000_0000_00) : fa_m;
									mul_mplier <= (r_op == 7'h27) ? (fb_m & 72'hFFFF_FF00_0000_0000_00) : fb_m;
									mul_sticky   <= 1'b0;
									mul_raw_mode <= 1'b0;
									iter_cnt     <= 7'd0;
									uop_ret      <= ST_RND_1;
									st           <= ST_UMUL_LOOP;
								end
							end
							7'h20, 7'h24: begin
								if (r_op == 7'h24) begin
									r_prec    <= 2'b01;
									r_sgl_ext <= 1'b1;
								end
								if ((fa_t == FT_INF && fb_t == FT_INF) || (fa_t == FT_ZERO && fb_t == FT_ZERO)) begin
									res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
									fa_t <= FT_NAN; st <= ST_RND_1;
								end else if (fb_t == FT_INF) begin
									fa_s <= fa_s ^ fb_s; fa_t <= FT_INF; st <= ST_RND_1;
								end else if (fa_t == FT_ZERO) begin
									res_exc[2] <= 1'b1; res_aexc[1] <= 1'b1;
									fa_s <= fa_s ^ fb_s; fa_t <= FT_INF; st <= ST_RND_1;
								end else if (fb_t == FT_ZERO || fa_t == FT_INF) begin
									fa_s <= fa_s ^ fb_s; fa_t <= FT_ZERO; st <= ST_RND_1;
								end else begin
									fc_s <= fa_s; fc_t <= fa_t; fc_e <= fa_e; fc_m <= fa_m;
									fa_s <= fb_s; fa_t <= fb_t; fa_e <= fb_e; fa_m <= fb_m;
									fb_s <= fa_s; fb_t <= fa_t; fb_e <= fa_e; fb_m <= fa_m;
									uop_ret <= ST_RND_1;
									st      <= ST_UDIV_0;
								end
							end
							7'h04: begin
								if (fa_t == FT_ZERO) begin
									st <= ST_RND_1;
								end else if (fa_s) begin
									res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
									fa_t <= FT_NAN; st <= ST_RND_1;
								end else if (fa_t == FT_INF) begin
									fa_s <= 1'b0; st <= ST_RND_1;
								end else begin
									sq_rem   <= 75'd0;
									sq_rad   <= fa_e[0] ? {fa_m, 2'b00} : {1'b0, fa_m, 1'b0};
									div_q    <= 72'd0;
									fa_e     <= (fa_e >>> 1);
									iter_cnt <= 7'd0;
									uop_ret  <= ST_RND_1;
									st       <= ST_USQRT_LOOP;
								end
							end
							default: begin
								fa_t <= FT_NAN;
								st   <= ST_RND_1;
							end
						endcase
					end
				end

				ST_SUB_CMP: begin
					if (r_op == 7'h3A) begin
						res_cc <= {fa_s, (fa_t == FT_ZERO), (fa_t == FT_INF), 1'b0};
					end else if (scmp_eq) begin
						res_cc <= {(fb_t == FT_ZERO || fb_t == FT_INF) ? fb_s : 1'b0, 1'b1, 1'b0, 1'b0};
					end else begin
						res_cc <= {!scmp_gt, 1'b0, 1'b0, 1'b0};
					end
					st <= ST_FINISH;
				end

				ST_STSUB_GO: begin
					if (r_fmt == 3'd2) begin
						dout_raw <= {r_src_a[79], r_src_a[78:64], 16'd0, r_src_a[63:0]};
						st       <= ST_FINISH;
					end else if (fa_t == FT_ZERO) begin
						dout_raw <= {fa_s && (r_fmt == 3'd1 || r_fmt == 3'd5), 95'd0};
						st       <= ST_FINISH;
					end else if (r_fmt == 3'd1 || r_fmt == 3'd5) begin
						if (fa_t == FT_NAN) begin
							if (!r_src_a[62]) begin
								res_exc[6]  <= 1'b1;
								res_aexc[4] <= 1'b1;
							end
							dout_raw <= (r_fmt == 3'd1) ? {fa_s, 8'hFF, 1'b1, r_src_a[61:40], 64'd0} :
							                              {fa_s, 11'h7FF, 1'b1, r_src_a[61:11], 32'd0};
							st <= ST_FINISH;
						end else if (fa_t == FT_INF) begin
							dout_raw <= (r_fmt == 3'd1) ? {fa_s, 8'hFF, 23'd0, 64'd0} :
							                              {fa_s, 11'h7FF, 52'd0, 32'd0};
							st <= ST_FINISH;
						end else begin
							r_prec      <= (r_fmt == 3'd1) ? 2'b01 : 2'b10;
							r_force_ext <= 1'b0;
							r_sgl_ext   <= 1'b0;
							uop_ret     <= ST_STSUB_PACK;
							st          <= ST_RND_1;
						end
					end else if (fa_t == FT_NAN) begin
						if (!r_src_a[62]) begin
							res_exc[6]  <= 1'b1;
							res_aexc[4] <= 1'b1;
						end else begin
							res_exc[5]  <= 1'b1;
							res_aexc[4] <= 1'b1;
						end
						dout_raw <= (r_fmt == 3'd0) ? {st_nan_qm, 64'd0} :
						            (r_fmt == 3'd4) ? {st_nan_qm[31:16], 80'd0} :
						                              {st_nan_qm[31:24], 88'd0};
						st <= ST_FINISH;
					end else if (fa_t != FT_INF && fa_e < 19'sd0) begin
						res_exc[1]  <= 1'b1;
						res_aexc[0] <= 1'b1;
						if (!fint_lt1_up) dout_raw <= 96'd0;
						else if (r_fmt == 3'd0) dout_raw <= {fa_s ? 32'hFFFF_FFFF : 32'd1, 64'd0};
						else if (r_fmt == 3'd4) dout_raw <= {fa_s ? 16'hFFFF : 16'd1, 80'd0};
						else                    dout_raw <= {fa_s ? 8'hFF : 8'd1, 88'd0};
						st <= ST_FINISH;
					end else if (fa_t == FT_INF || fa_e >= 19'sd32 || st_int_ovf) begin
						res_exc[5]  <= 1'b1;
						res_aexc[4] <= 1'b1;
						dout_raw    <= (r_fmt == 3'd0) ? {fa_s ? 32'h8000_0000 : 32'h7FFF_FFFF, 64'd0} :
						               (r_fmt == 3'd4) ? {fa_s ? 16'h8000 : 16'h7FFF, 80'd0} :
						                                 {fa_s ? 8'h80 : 8'h7F, 88'd0};
						st <= ST_FINISH;
					end else begin
						if (fint_mid_inx) begin
							res_exc[1]  <= 1'b1;
							res_aexc[0] <= 1'b1;
						end
						dout_raw <= (r_fmt == 3'd0) ? {st_int_2c, 64'd0} :
						            (r_fmt == 3'd4) ? {st_int_2c[15:0], 80'd0} :
						                              {st_int_2c[7:0], 88'd0};
						st <= ST_FINISH;
					end
				end

				ST_STSUB_PACK: begin
					if (res_a[78:64] == 15'h7FFF) begin
						dout_raw <= (r_fmt == 3'd1) ? {res_a[79], 8'hFF, 23'd0, 64'd0} :
						                              {res_a[79], 11'h7FF, 52'd0, 32'd0};
					end else if (res_a[63:0] == 64'd0) begin
						dout_raw <= {res_a[79], 95'd0};
					end else if (!res_a[63]) begin
						dout_raw <= (r_fmt == 3'd1) ? {res_a[79], 8'd0, res_a[62:40], 64'd0} :
						                              {res_a[79], 11'd0, res_a[62:11], 32'd0};
					end else begin
						dout_raw <= (r_fmt == 3'd1) ? {res_a[79], 8'd127 + st_sd_eunb[7:0], res_a[62:40], 64'd0} :
						                              {res_a[79], 11'd1023 + st_sd_eunb[10:0], res_a[62:11], 32'd0};
					end
					st <= ST_FINISH;
				end

				ST_FINT: begin
					if (fa_t == FT_INF || fa_t == FT_ZERO) begin
						st <= ST_RND_1;
					end else if (fa_e >= 19'sd63) begin
						st <= ST_RND_1;
					end else if (fa_e < 19'sd0) begin
						res_exc[1]  <= 1'b1;
						res_aexc[0] <= 1'b1;
						if (fint_lt1_up) begin
							fa_t <= FT_NUM;
							fa_e <= 19'sd0;
							fa_m <= 72'h80_0000_0000_0000_0000;
						end else begin
							fa_t <= FT_ZERO;
						end
						st <= ST_RND_1;
					end else begin
						if (fint_mid_inx) begin
							res_exc[1]  <= 1'b1;
							res_aexc[0] <= 1'b1;
						end
						if (fint_mid_carry) begin
							fa_e <= fa_e + 19'sd1;
							fa_m <= 72'h80_0000_0000_0000_0000;
						end else begin
							fa_m <= {fint_mid_man, 8'd0};
						end
						st <= ST_RND_1;
					end
				end

				ST_FGETEXP: begin
					if (fa_t == FT_INF) begin
						res_exc[5]  <= 1'b1;
						res_aexc[4] <= 1'b1;
						fa_t        <= FT_NAN;
						st          <= ST_RND_1;
					end else if (fa_t == FT_ZERO) begin
						st <= ST_RND_1;
					end else if (r_op == 7'h1F) begin
						fa_e <= 19'sd0;
						st   <= ST_RND_1;
					end else if (fa_e == 19'sd0) begin
						fa_s <= 1'b0;
						fa_t <= FT_ZERO;
						st   <= ST_RND_1;
					end else begin
						q2f_take_abs <= 1'b1;
						q2f_in <= {{4{fa_e[18]}}, $unsigned(fa_e), 53'd0};
						fa_e         <= 19'sd19;
						r_force_ext  <= 1'b1;
						q2f_ret      <= ST_RND_1;
						st           <= ST_Q2F_1;
					end
				end

				ST_REM_INIT: begin
					rem_qsign <= fb_s ^ fa_s;
					if (fb_t == FT_INF || fa_t == FT_ZERO) begin
						res_exc[5]  <= 1'b1;
						res_aexc[4] <= 1'b1;
						fa_t        <= FT_NAN;
						st          <= ST_RND_1;
					end else if (fb_t == FT_ZERO) begin
						res_quot    <= {fb_s ^ fa_s, 7'd0};
						res_quot_we <= 1'b1;
						fa_s        <= fb_s;
						fa_t        <= FT_ZERO;
						st          <= ST_RND_1;
					end else if (fa_t == FT_INF || (fb_e < fa_e - 19'sd1)) begin
						res_quot    <= {fb_s ^ fa_s, 7'd0};
						res_quot_we <= 1'b1;
						fa_s        <= fb_s;
						fa_t        <= fb_t;
						fa_e        <= fb_e;
						fa_m <= fb_m;
						st          <= ST_RND_1;
					end else if (fb_e == (fa_e - 19'sd1)) begin
						rem_qbyte <= 7'd0;
						div_rem   <= {1'b0, fb_m};
						div_div   <= {1'b0, fa_m};
						st        <= ST_REM_POST;
					end else begin
						rem_qbyte <= 7'd0;
						div_rem   <= {1'b0, fb_m};
						div_div   <= {1'b0, fa_m};
						rem_steps <= $unsigned(fb_e - fa_e);
						st        <= ST_REM_LOOP;
					end
				end

				ST_REM_LOOP: begin
					rem_qbyte <= {rem_qbyte[5:0], rem_step_qbit};
					if (rem_steps == 19'd0) begin
						div_rem <= rem_step_rsub;
						st      <= ST_REM_POST;
					end else begin
						div_rem   <= {rem_step_rsub[71:0], 1'b0};
						rem_steps <= rem_steps - 19'd1;
					end
				end

				ST_REM_POST: begin
					res_quot_we <= 1'b1;
					if (r_op == 7'h21 || !frem_inc_q) begin
						res_quot <= {rem_qsign, rem_qbyte[6:0]};
						fa_s     <= fb_s;
						if (fb_e == (fa_e - 19'sd1)) begin
							fa_e <= fb_e;
							fa_m <= fb_m;
							st   <= ST_RND_1;
						end else if (div_rem == 73'd0) begin
							fa_t <= FT_ZERO;
							st   <= ST_RND_1;
						end else begin
							q2f_in <= {4'd0, div_rem[71:0]};
							st     <= ST_REM_NORM1;
						end
					end else begin
						res_quot <= {rem_qsign, rem_qbyte[6:0] + 7'd1};
						fa_s     <= ~fb_s;
						if (fb_e == (fa_e - 19'sd1)) begin
							fa_e   <= fa_e - 19'sd1;
							q2f_in <= {2'd0, frem_dsub_m1};
						end else begin
							q2f_in <= {3'd0, frem_dsub_0};
						end
						st <= ST_REM_NORM1;
					end
				end

				ST_REM_NORM1: begin
					lz_q <= shared_clz_out;
					st   <= ST_REM_NORM2;
				end

				ST_REM_NORM2: begin
					fa_t <= FT_NUM;
					fa_m <= uadd_normsh[75:4];
					fa_e <= fa_e + 19'sd4 - $signed({12'd0, lz_q});
					st   <= ST_RND_1;
				end

				ST_PK_EST: begin
					fc_s        <= fa_s;
					fa_s        <= 1'b0;
					pk_e10      <= est_log10_val;
					bcd_p10     <= -est_log10_val;
					bcd_p10_abs <= (est_log10_val > 16'sd0) ? $unsigned(est_log10_val) : $unsigned(-est_log10_val);
					bcd_k_idx   <= 4'd0;
					st          <= ST_PK_SC1_RD;
				end

				ST_PK_SC1_RD: begin
					if (bcd_k_idx == 4'd13) begin
						st <= ST_PK_ADJ;
					end else if (bcd_p10_abs[bcd_k_idx]) begin
						rom_addr <= 7'd96 + {3'd0, bcd_k_idx};
						st       <= ST_PK_SC1_W;
					end else begin
						bcd_k_idx <= bcd_k_idx + 4'd1;
					end
				end

				ST_PK_SC1_W: st <= ST_PK_SC1_GO;

				ST_PK_SC1_GO: begin
					fb_s      <= 1'b0;
					fb_t      <= FT_NUM;
					fb_e      <= pow10_exp2(bcd_k_idx);
					fb_m <= rom_q[71:0];
					bcd_k_idx <= bcd_k_idx + 4'd1;
					uop_ret   <= ST_PK_SC1_RD;
					if (bcd_p10 < 16'sd0) begin
						st <= ST_UDIV_0;
					end else begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= rom_q[71:0];
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b0;
						fa_e         <= fa_e + pow10_exp2(bcd_k_idx);
						iter_cnt     <= 7'd0;
						st           <= ST_UMUL_LOOP;
					end
				end

				ST_PK_ADJ: begin
					if (fa_e > 19'sd3 || (fa_e == 19'sd3 && fa_m >= 72'hA0_0000_0000_0000_0000)) begin
						fb_s    <= 1'b0; fb_t <= FT_NUM; fb_e <= 19'sd3; fb_m <= 72'hA0_0000_0000_0000_0000;
						pk_e10  <= pk_e10 + 16'sd1;
						uop_ret <= ST_PK_ADJ_POST;
						st      <= ST_UDIV_0;
					end else if (fa_e < 19'sd0) begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= 72'hA0_0000_0000_0000_0000;
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b0;
						fa_e         <= fa_e + 19'sd3;
						pk_e10       <= pk_e10 - 16'sd1;
						iter_cnt     <= 7'd0;
						uop_ret      <= ST_PK_ADJ_POST;
						st           <= ST_UMUL_LOOP;
					end else begin
						st <= ST_PK_ADJ_POST;
					end
				end

				ST_PK_ADJ_POST: begin
					if (r_k > 7'sd0) begin
						pk_ndig    <= $signed({9'd0, r_k[6:0]});
						pk_sc2_rem <= $unsigned(r_k[4:0] - 5'd1);
						bcd_k_idx  <= 4'd0;
						st         <= ST_PK_SC2_RD;
					end else if ((pk_e10 + 16'sd1 - $signed({{9{r_k[6]}}, r_k})) > 16'sd17) begin
						res_exc[5]  <= 1'b1;
						res_aexc[4] <= 1'b1;
						dout_raw    <= 96'h7FFF0000_FFFF_FFFF_FFFF_FFFF;
						st          <= ST_FINISH;
					end else if ((pk_e10 + 16'sd1 - $signed({{9{r_k[6]}}, r_k})) <= 16'sd0) begin
						res_exc[0]  <= 1'b1;
						res_aexc[0] <= 1'b1;
						dout_raw    <= {fc_s, 95'd0};
						st          <= ST_FINISH;
					end else begin
						pk_ndig    <= pk_e10 + 16'sd1 - $signed({{9{r_k[6]}}, r_k});
						pk_sc2_rem <= $unsigned(pk_e10[4:0] - r_k[4:0]);
						bcd_k_idx  <= 4'd0;
						st         <= ST_PK_SC2_RD;
					end
				end

				ST_PK_SC2_RD: begin
					if (bcd_k_idx == 4'd5) begin
						st <= ST_PK_RND;
					end else if (pk_sc2_rem[bcd_k_idx[2:0]]) begin
						rom_addr <= 7'd96 + {3'd0, bcd_k_idx};
						st       <= ST_PK_SC2_W;
					end else begin
						bcd_k_idx <= bcd_k_idx + 4'd1;
					end
				end

				ST_PK_SC2_W: st <= ST_PK_SC2_GO;

				ST_PK_SC2_GO: begin
					mul_acc <= 75'd0;
					mul_mcand <= fa_m;
					mul_mplier <= rom_q[71:0];
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b0;
					fa_e         <= fa_e + pow10_exp2(bcd_k_idx);
					bcd_k_idx    <= bcd_k_idx + 4'd1;
					iter_cnt     <= 7'd0;
					uop_ret      <= ST_PK_SC2_RD;
					st           <= ST_UMUL_LOOP;
				end

				ST_PK_RND: begin
					if (pk_rnd_inx) begin
						res_exc[0]  <= 1'b1;
						res_aexc[0] <= 1'b1;
					end
					bcd_mint <= pk_rnd_vint;
					st       <= ST_PK_RND2;
				end

				ST_PK_RND2: begin
					if (bcd_mint >= pk_rnd_lim) begin
						if (r_k <= 7'sd0 && pk_ndig == 16'sd17) begin
							res_exc[5]  <= 1'b1;
							res_aexc[4] <= 1'b1;
							dout_raw    <= 96'h7FFF0000_FFFF_FFFF_FFFF_FFFF;
							st          <= ST_FINISH;
						end else if (r_k <= 7'sd0) begin
							pk_e10   <= pk_e10 + 16'sd1;
							pk_ndig  <= pk_ndig + 16'sd1;
							dd_bcd   <= 72'd0;
							iter_cnt <= 7'd0;
							st       <= ST_PK_DD_M;
						end else begin
							bcd_mint <= pow10_int(pk_ndig[4:0] - 5'd1);
							pk_e10   <= pk_e10 + 16'sd1;
							dd_bcd   <= 72'd0;
							iter_cnt <= 7'd0;
							st       <= ST_PK_DD_M;
						end
					end else begin
						dd_bcd   <= 72'd0;
						iter_cnt <= 7'd0;
						st       <= ST_PK_DD_M;
					end
				end

				ST_PK_DD_M: begin
					dd_bcd   <= {dd_bcd_add3[70:0], bcd_mint[63]};
					bcd_mint <= {bcd_mint[62:0], 1'b0};
					if (iter_cnt == 7'd63) begin
						dd_ebcd  <= 16'd0;
						dd_ebin  <= (pk_e10 < 16'sd0) ? $unsigned(-pk_e10) : $unsigned(pk_e10);
						iter_cnt <= 7'd0;
						st       <= ST_PK_DD_E;
					end else begin
						iter_cnt <= iter_cnt + 7'd1;
					end
				end

				ST_PK_DD_E: begin
					dd_ebcd <= {dd_ebcd_add3[14:0], dd_ebin[15]};
					dd_ebin <= {dd_ebin[14:0], 1'b0};
					if (iter_cnt == 7'd15) begin
						q2f_in <= {dd_bcd[67:0], 8'd0};
						lz_q   <= {pk_pad_nibs, 2'b00};
						st     <= ST_PK_PACK;
					end else
						iter_cnt <= iter_cnt + 7'd1;
				end

				ST_PK_PACK: begin
					dout_raw <= {fc_s, (pk_e10 < 16'sd0), 2'b00,
					             dd_ebcd[11:8], dd_ebcd[7:4], dd_ebcd[3:0],
					             dd_ebcd[15:12], 8'd0,
					             pk_aligned_m[67:64], pk_aligned_m[63:0]};
					st       <= ST_FINISH;
				end

				ST_TRIG_RR1: begin
					trig_xsgn <= fa_s;
					if (fa_e < -19'sd35) begin
						if (r_op == 7'h1D) begin
							fa_s <= 1'b0;
							fa_e <= -19'sd1;
							fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
							st   <= ST_RND_1;
						end else if (r_op == 7'h0F) begin
							fa_m <= fa_m | 72'h00_0000_0000_0000_0020;
							st   <= ST_RND_1;
						end else begin
							if ((r_op & 7'h78) == 7'h30) begin
								res_b    <= ((r_rnd == 2'b01) || (r_rnd == 2'b10)) ?
								            ((r_prec == 2'b01) ? 80'h3FFE_FFFF_FE00_0000_0000 :
								             (r_prec == 2'b00) ? 80'h3FFE_FFFF_FFFF_FFFF_FFFF :
								                                 80'h3FFE_FFFF_FFFF_FFFF_F000) :
								            80'h3FFF_8000_0000_0000_0000;
								res_b_we <= 1'b1;
							end
							if (fa_m[71:8] == 64'h8000_0000_0000_0000) begin
								fa_e <= fa_e - 19'sd1;
								fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
							end else begin
								fa_m <= {fa_m[71:8] - 64'd1, 8'hE0};
							end
							st <= ST_RND_1;
						end
					end else if (fa_e < -19'sd1 || (fa_e == -19'sd1 && fa_m < F72_PI2)) begin
						trig_quad  <= 2'd0;
						cx <= K_CIRC_Q72;
						cy <= 76'sd0;
						cz <= fa_q72_shr;
						c_idx      <= 7'd0;
						c_hyp      <= 1'b0;
						c_vec      <= 1'b0;
						c_rep_done <= 1'b0;
						uop_ret    <= ST_TRIG_POST;
						st         <= ST_CORDIC_RD;
					end else begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= INV_PI2_LO;
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b1;
						mul_raw_lo   <= 72'd0;
						iter_cnt     <= 7'd0;
						uop_ret      <= ST_TRIG_RR2;
						st           <= ST_UMUL_LOOP;
					end
				end

				ST_TRIG_RR2: begin
					rr_prod_lo   <= {mul_acc[71:0], mul_raw_lo};
					mul_acc <= 75'd0;
					mul_mcand <= fa_m;
					mul_mplier <= INV_PI2_HI;
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b1;
					mul_raw_lo   <= 72'd0;
					iter_cnt     <= 7'd0;
					rr_ret       <= ST_TRIG_RR3;
					uop_ret      <= ST_RR_INIT;
					st           <= ST_UMUL_LOOP;
				end

				ST_TRIG_RR3: begin
					trig_quad    <= rr_trig_quad;
					fc_s         <= rr_f_neg;
					mul_acc <= 75'd0;
					mul_mcand <= rr_f_abs72;
					mul_mplier <= PI2_Q72[72:1];
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b1;
					mul_raw_lo   <= 72'd0;
					iter_cnt     <= 7'd0;
					uop_ret      <= ST_TRIG_RR4;
					st           <= ST_UMUL_LOOP;
				end

				ST_TRIG_RR4: begin
					cx <= K_CIRC_Q72;
					cy <= 76'sd0;
					cz         <= fc_s ? -$signed({3'd0, mul_acc[71:0], mul_raw_lo[71]}) :
					                      $signed({3'd0, mul_acc[71:0], mul_raw_lo[71]});
					c_idx      <= 7'd0;
					c_hyp      <= 1'b0;
					c_vec      <= 1'b0;
					c_rep_done <= 1'b0;
					uop_ret    <= ST_TRIG_POST;
					st         <= ST_CORDIC_RD;
				end

				ST_TRIG_POST: begin
					cx <= trig_cv;
					cy <= trig_sv;
					uop_ret      <= ST_IDLE;
					q2f_take_abs <= 1'b1;
					fa_e         <= 19'sd0;
					if (r_op == 7'h0E) begin
						q2f_in <= $unsigned(trig_sv);
						q2f_ret <= ST_RND_1;
						st      <= ST_Q2F_1;
					end else begin
						q2f_in <= $unsigned(trig_cv);
						q2f_ret <= (r_op == 7'h1D) ? ST_RND_1 : ST_TRIG_POST2;
						st      <= ST_Q2F_1;
					end
				end

				ST_TRIG_POST2: begin
					if ((r_op & 7'h78) == 7'h30) begin
						uop_ret <= ST_TRIG_SCOS;
						st      <= ST_RND_1;
					end else begin
						fb_s         <= fa_s; fb_t <= fa_t; fb_e <= fa_e; fb_m <= fa_m;
						q2f_take_abs <= 1'b1;
						q2f_in <= $unsigned(cy);
						fa_e         <= 19'sd0;
						q2f_ret      <= ST_TRIG_TAN;
						st           <= ST_Q2F_1;
					end
				end

				ST_TRIG_SCOS: begin
					res_b        <= res_a;
					res_b_we     <= 1'b1;
					uop_ret      <= ST_IDLE;
					q2f_take_abs <= 1'b1;
					q2f_in <= $unsigned(cy);
					fa_e         <= 19'sd0;
					q2f_ret      <= ST_RND_1;
					st           <= ST_Q2F_1;
				end

				ST_TRIG_TAN: begin
					if (fb_t == FT_ZERO) begin
						fa_s    <= fa_s ^ fb_s;
						fa_t    <= FT_INF;
						uop_ret <= ST_IDLE;
						st      <= ST_RND_1;
					end else begin
						uop_ret <= ST_RND_1;
						st      <= ST_UDIV_0;
					end
				end

				ST_ATAN_PREP: begin
					acos_neg <= 1'b0;
					if (fa_t == FT_ZERO) begin
						uop_ret <= ST_IDLE;
						st      <= ST_RND_1;
					end else if (fa_t == FT_INF || fa_e > 19'sd70) begin
						fa_t <= FT_NUM;
						fa_e <= 19'sd0;
						fa_m <= F72_PI2;
						st   <= ST_RND_1;
					end else if (fa_e < -19'sd35) begin
						if (fa_m[71:8] == 64'h8000_0000_0000_0000) begin
							fa_e <= fa_e - 19'sd1;
							fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
						end else begin
							fa_m <= {fa_m[71:8] - 64'd1, 8'hE0};
						end
						st <= ST_RND_1;
					end else if (fa_e > 19'sd0 || (fa_e == 19'sd0 && fa_m > 72'h80_0000_0000_0000_0000)) begin
						trig_xsgn     <= fa_s;
						atan_inv_flag <= 1'b1;
						fb_s <= 1'b0; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000;
						uop_ret <= ST_ATAN_INV;
						st      <= ST_UDIV_0;
					end else begin
						trig_xsgn     <= fa_s;
						atan_inv_flag <= 1'b0;
						cx <= ONE_Q72;
						cy <= fa_q72_shr;
						cz <= 76'sd0;
						c_idx      <= 7'd0;
						c_hyp      <= 1'b0;
						c_vec      <= 1'b1;
						c_rep_done <= 1'b0;
						uop_ret    <= ST_ATAN_POST;
						st         <= ST_CORDIC_RD;
					end
				end

				ST_ATAN_INV: begin
					if (fa_e < -19'sd72) begin
						cz <= 76'sd0;
						st <= ST_ATAN_POST;
					end else begin
						cx <= ONE_Q72;
						cy <= fa_q72_shr;
						cz <= 76'sd0;
						c_idx      <= 7'd0;
						c_hyp      <= 1'b0;
						c_vec      <= 1'b1;
						c_rep_done <= 1'b0;
						uop_ret    <= ST_ATAN_POST;
						st         <= ST_CORDIC_RD;
					end
				end

				ST_ATAN_POST: begin
					q2f_take_abs <= 1'b1;
					q2f_use_sgn  <= 1'b1;
					q2f_sgn      <= acos_neg ? 1'b0 : trig_xsgn;
					q2f_in <= $unsigned(atan_final_ang);
					fa_e         <= 19'sd0;
					uop_ret      <= ST_IDLE;
					q2f_ret      <= ST_RND_1;
					st           <= ST_Q2F_1;
				end

				ST_ASIN_1: begin
					if (fa_t == FT_INF || fa_e > 19'sd0 ||
					    (fa_e == 19'sd0 && fa_m > 72'h80_0000_0000_0000_0000)) begin
						res_exc[5]  <= 1'b1;
						res_aexc[4] <= 1'b1;
						fa_t        <= FT_NAN;
						st          <= ST_RND_1;
					end else if (fa_t == FT_ZERO) begin
						if (r_op == 7'h0C) begin
							st <= ST_RND_1;
						end else begin
							fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= F72_PI2;
							st   <= ST_RND_1;
						end
					end else if (fa_e == 19'sd0 && fa_m == 72'h80_0000_0000_0000_0000) begin
						if (r_op == 7'h0C) begin
							fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= F72_PI2;
							st   <= ST_RND_1;
						end else if (!fa_s) begin
							fa_s <= 1'b0; fa_t <= FT_ZERO;
							st   <= ST_RND_1;
						end else begin
							fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd1; fa_m <= F72_PI;
							st   <= ST_RND_1;
						end
					end else if (r_op == 7'h0C && fa_e < -19'sd35) begin
						fa_m <= fa_m | 72'h00_0000_0000_0000_0020;
						st   <= ST_RND_1;
					end else begin
						fd_s <= fa_s; fd_t <= FT_NUM; fd_e <= fa_e; fd_m <= fa_m;
						fb_s <= 1'b1; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000;
						uop_ret <= ST_ASIN_2;
						st      <= ST_UADD_1;
					end
				end

				ST_ASIN_2: begin
					fc_s <= 1'b0; fc_t <= fa_t; fc_e <= fa_e; fc_m <= fa_m;
					fb_s <= 1'b0; fb_t <= FT_NUM; fb_e <= fd_e; fb_m <= fd_m;
					fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000;
					uop_ret <= ST_ASIN_3;
					st      <= ST_UADD_1;
				end

				ST_ASIN_3: begin
					mul_acc <= 75'd0;
					mul_mcand <= fa_m;
					mul_mplier <= fc_m;
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b0;
					fa_e         <= fa_e + fc_e;
					iter_cnt     <= 7'd0;
					uop_ret      <= ST_ASIN_4;
					st           <= ST_UMUL_LOOP;
				end

				ST_ASIN_4: begin
					sq_rem   <= 75'd0;
					sq_rad   <= fa_e[0] ? {fa_m, 2'b00} : {1'b0, fa_m, 1'b0};
					div_q    <= 72'd0;
					fa_e     <= (fa_e >>> 1);
					iter_cnt <= 7'd0;
					uop_ret  <= ST_ACOS_FIX;
					st       <= ST_USQRT_LOOP;
				end

				ST_ACOS_FIX: begin
					if (r_op == 7'h0C) begin
						fb_s <= 1'b0; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						fa_s <= fd_s; fa_t <= FT_NUM; fa_e <= fd_e; fa_m <= fd_m;
						acos_neg <= 1'b0;
						uop_ret  <= ST_ATAN_PREP;
						st       <= ST_UDIV_0;
					end else begin
						fb_s    <= 1'b0; fb_t <= FT_NUM; fb_e <= fd_e; fb_m <= fd_m;
						fa_s    <= 1'b0;
						uop_ret <= ST_ATAN_FIX_GO;
						st      <= ST_UDIV_0;
					end
				end

				ST_ATAN_FIX_GO: begin
					acos_neg  <= fd_s;
					trig_xsgn <= 1'b0;
					if (fa_e > 19'sd70) begin
						cz <= 76'sd0;
						atan_inv_flag <= 1'b1;
						st            <= ST_ATAN_POST;
					end else if (fa_e > 19'sd0 || (fa_e == 19'sd0 && fa_m > 72'h80_0000_0000_0000_0000)) begin
						atan_inv_flag <= 1'b1;
						fb_s <= 1'b0; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000;
						uop_ret <= ST_ATAN_INV;
						st      <= ST_UDIV_0;
					end else begin
						atan_inv_flag <= 1'b0;
						cx <= ONE_Q72;
						cy <= (fa_e < -19'sd72) ? 76'sd0 : fa_q72_shr;
						cz <= 76'sd0;
						c_idx      <= 7'd0;
						c_hyp      <= 1'b0;
						c_vec      <= 1'b1;
						c_rep_done <= 1'b0;
						uop_ret    <= ST_ATAN_POST;
						st         <= ST_CORDIC_RD;
					end
				end

				ST_EXP_RR1: begin
					trig_xsgn <= fa_s;
					if (fa_t == FT_ZERO) begin
						if (!(r_op == 7'h08 || r_op == 7'h02 || r_op == 7'h09)) begin
							fa_s <= 1'b0;
							fa_t <= FT_NUM;
							fa_e <= 19'sd0;
							fa_m <= 72'h80_0000_0000_0000_0000;
						end
						st <= ST_RND_1;
					end else if (fa_t == FT_INF) begin
						case (r_op)
							7'h02: begin fa_t <= FT_INF; end
							7'h19: begin fa_s <= 1'b0; fa_t <= FT_INF; end
							7'h09: begin fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000; end
							7'h08: begin
								if (fa_s) begin fa_s <= 1'b1; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000; end
								else      begin fa_s <= 1'b0; fa_t <= FT_INF; end
							end
							default: begin
								if (fa_s) begin fa_s <= 1'b0; fa_t <= FT_ZERO; end
								else      begin fa_s <= 1'b0; fa_t <= FT_INF; end
							end
						endcase
						st <= ST_RND_1;
					end else if (r_op == 7'h09 && fa_e >= 19'sd6) begin
						fa_e <= -19'sd1;
						fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
						st   <= ST_RND_1;
					end else if ((r_op == 7'h11 && fa_e >= 19'sd15) ||
					             (r_op == 7'h12 && fa_e >= 19'sd13) ||
					             (fa_e >= 19'sd14)) begin
						if (r_op == 7'h08 && fa_s) begin
							fa_s <= 1'b1;
							fa_e <= -19'sd1;
							fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
							st   <= ST_RND_1;
						end else if (r_op == 7'h02 || r_op == 7'h19) begin
							fa_s <= (r_op == 7'h19) ? 1'b0 : fa_s;
							fa_e <= 19'sd20000;
							st   <= ST_RND_1;
						end else begin
							fa_s <= 1'b0;
							fa_e <= fa_s ? -19'sd20000 : 19'sd20000;
							st   <= ST_RND_1;
						end
					end else if (fa_e < -19'sd36) begin
						case (r_op)
							7'h08, 7'h02: begin
								fa_m <= fa_m | 72'h00_0000_0000_0000_0020;
								st   <= ST_RND_1;
							end
							7'h09: begin
								if (fa_m[71:8] == 64'h8000_0000_0000_0000) begin
									fa_e <= fa_e - 19'sd1;
									fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
								end else begin
									fa_m <= {fa_m[71:8] - 64'd1, 8'hE0};
								end
								st <= ST_RND_1;
							end
							7'h19: begin
								fa_s <= 1'b0;
								fa_e <= 19'sd0;
								fa_m <= 72'h80_0000_0000_0000_0020;
								st   <= ST_RND_1;
							end
							default: begin
								if (fa_s) begin
									fa_s <= 1'b0;
									fa_e <= -19'sd1;
									fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
								end else begin
									fa_s <= 1'b0;
									fa_e <= 19'sd0;
									fa_m <= 72'h80_0000_0000_0000_0020;
								end
								st <= ST_RND_1;
							end
						endcase
					end else if ((r_op == 7'h10 || r_op == 7'h08 || r_op == 7'h02 || r_op == 7'h19 || r_op == 7'h09) &&
					             (fa_e < -19'sd2 || (fa_e == -19'sd2 && fa_m < F72_LN2))) begin
						exp_k      <= 19'sd0;
						exp_k_zero <= 1'b1;
						cx <= K_HYP_Q72;
						cy <= 76'sd0;
						if (r_op == 7'h02 || r_op == 7'h19 || r_op == 7'h09)
							cz <= fa_q72_shr;
						else
							cz <= fa_s ? -fa_q72_shr : fa_q72_shr;
						c_idx      <= 7'd1;
						c_hyp      <= 1'b1;
						c_vec      <= 1'b0;
						c_rep_done <= 1'b0;
						uop_ret    <= ST_EXP_POST;
						st         <= ST_CORDIC_RD;
					end else if (r_op == 7'h11) begin
						rr_sh   <= {127'd0, 16'd0, fa_m, 1'b0};
						rr_left <= (fa_e >= 19'sd0);
						rr_cnt  <= (fa_e >= 19'sd0) ? {3'd0, fa_e[4:0]} : $unsigned(-fa_e[7:0]);
						rr_ret  <= ST_EXP_RR3;
						st      <= ST_RR_SHIFT;
					end else begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= (r_op == 7'h12) ? LOG2_10_LO : INV_LN2_LO;
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b1;
						mul_raw_lo   <= 72'd0;
						iter_cnt     <= 7'd0;
						uop_ret      <= ST_EXP_RR2;
						st           <= ST_UMUL_LOOP;
					end
				end

				ST_EXP_RR2: begin
					rr_prod_lo   <= {mul_acc[71:0], mul_raw_lo};
					mul_acc <= 75'd0;
					mul_mcand <= fa_m;
					mul_mplier <= (r_op == 7'h12) ? LOG2_10_HI : INV_LN2_HI;
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b1;
					mul_raw_lo   <= 72'd0;
					iter_cnt     <= 7'd0;
					rr_ret       <= ST_EXP_RR3;
					uop_ret      <= ST_RR_INIT;
					st           <= ST_UMUL_LOOP;
				end

				ST_RR_INIT: begin
					rr_sh <= {rr_hi_sum[143:0], rr_prod_lo[71:0]};
					if (rr_bp_init >= 19'sd72) begin
						rr_left <= 1'b0;
						rr_cnt  <= (rr_bp_init > 19'sd215) ? 8'd144 : rr_rsh_amt[7:0];
					end else if (rr_lsh_amt < 19'sd215) begin
						rr_left <= 1'b1;
						rr_cnt  <= rr_lsh_amt[7:0];
					end else begin
						rr_sh   <= 216'd0;
						rr_left <= 1'b0;
						rr_cnt  <= 8'd0;
					end
					st <= ST_RR_SHIFT;
				end

				ST_RR_SHIFT: begin
					if (rr_cnt != 8'd0) begin
						rr_sh  <= rr_left ? {rr_sh[214:0], 1'b0} : {1'b0, rr_sh[215:1]};
						rr_cnt <= rr_cnt - 8'd1;
					end else begin
						st <= rr_ret;
					end
				end

				ST_EXP_RR3: begin
					exp_k        <= (!(r_op == 7'h02 || r_op == 7'h19 || r_op == 7'h09) && trig_xsgn) ?
					                -$signed({2'b00, rr_exp_kmag}) : $signed({2'b00, rr_exp_kmag});
					exp_k_zero   <= (rr_exp_kmag == 17'd0);
					fc_s         <= rr_f_neg;
					mul_acc <= 75'd0;
					mul_mcand <= rr_f_abs72;
					mul_mplier <= LN2_Q72[71:0];
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b1;
					mul_raw_lo   <= 72'd0;
					iter_cnt     <= 7'd0;
					uop_ret      <= ST_EXP_RR4;
					st           <= ST_UMUL_LOOP;
				end

				ST_EXP_RR4: begin
					cx <= K_HYP_Q72;
					cy <= 76'sd0;
					cz <= fc_s ? -$signed({4'd0, mul_acc[71:0]}) : $signed({4'd0, mul_acc[71:0]});
					c_idx      <= 7'd1;
					c_hyp      <= 1'b1;
					c_vec      <= 1'b0;
					c_rep_done <= 1'b0;
					uop_ret    <= ST_EXP_POST;
					st         <= ST_CORDIC_RD;
				end

				ST_EXP_POST: begin
					uop_ret <= ST_IDLE;
					if (r_op == 7'h08 && exp_k_zero) begin
						q2f_take_abs <= 1'b1;
						q2f_in <= $unsigned((cx - ONE_Q72) + cy);
						fa_e         <= 19'sd0;
						q2f_ret      <= ST_RND_1;
						st           <= ST_Q2F_1;
					end else if ((r_op == 7'h02 || r_op == 7'h19 || r_op == 7'h09) && exp_k_zero) begin
						if (r_op == 7'h02) begin
							q2f_take_abs <= 1'b1;
							q2f_use_sgn  <= 1'b1;
							q2f_sgn      <= trig_xsgn;
							q2f_in <= $unsigned(cy);
							fa_e         <= 19'sd0;
							q2f_ret      <= ST_RND_1;
							st           <= ST_Q2F_1;
						end else begin
							q2f_take_abs <= 1'b0;
							q2f_sgn      <= 1'b0;
							q2f_in <= $unsigned(cx);
							fa_e         <= 19'sd0;
							q2f_ret      <= (r_op == 7'h19) ? ST_RND_1 : ST_HYP_TAIL1;
							st           <= ST_Q2F_1;
						end
					end else begin
						q2f_take_abs <= 1'b0;
						q2f_sgn      <= 1'b0;
						q2f_in <= $unsigned(cx + cy);
						if (r_op == 7'h02 || r_op == 7'h19 || r_op == 7'h09) begin
							fa_e    <= exp_k - 19'sd1;
							q2f_ret <= ST_HYP_TAIL1;
						end else if (r_op == 7'h08) begin
							fa_e    <= exp_k;
							q2f_ret <= ST_HYP_TAIL1;
						end else begin
							fa_e    <= exp_k;
							q2f_ret <= ST_RND_1;
						end
						st <= ST_Q2F_1;
					end
				end

				ST_HYP_TAIL1: begin
					if (r_op == 7'h08) begin
						fb_s    <= 1'b1; fb_t <= FT_NUM; fb_e <= 19'sd0; fb_m <= 72'h80_0000_0000_0000_0000;
						uop_ret <= ST_RND_1;
						st      <= ST_UADD_1;
					end else if (r_op == 7'h09 && exp_k_zero) begin
						fb_s         <= 1'b0; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						q2f_take_abs <= 1'b1;
						q2f_use_sgn  <= 1'b1;
						q2f_sgn      <= trig_xsgn;
						q2f_in <= $unsigned(cy);
						fa_e         <= 19'sd0;
						q2f_ret      <= ST_TRIG_TAN;
						st           <= ST_Q2F_1;
					end else begin
						fc_s <= 1'b0; fc_t <= FT_NUM; fc_e <= fa_e; fc_m <= fa_m;
						fb_s <= 1'b0; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= -19'sd2; fa_m <= 72'h80_0000_0000_0000_0000;
						uop_ret <= ST_HYP_TAIL2;
						st      <= ST_UDIV_0;
					end
				end

				ST_HYP_TAIL2: begin
					fd_s <= 1'b0; fd_t <= fa_t; fd_e <= fa_e; fd_m <= fa_m;
					if (r_op == 7'h19) begin
						fb_s    <= 1'b0; fb_t <= FT_NUM; fb_e <= fc_e; fb_m <= fc_m;
						uop_ret <= ST_RND_1;
						st      <= ST_UADD_1;
					end else if (r_op == 7'h02) begin
						fb_s    <= ~trig_xsgn; fb_t <= fa_t; fb_e <= fa_e; fb_m <= fa_m;
						fa_s    <= trig_xsgn;  fa_t <= FT_NUM; fa_e <= fc_e; fa_m <= fc_m;
						uop_ret <= ST_RND_1;
						st      <= ST_UADD_1;
					end else begin
						fb_s    <= 1'b0; fb_t <= FT_NUM; fb_e <= fc_e; fb_m <= fc_m;
						uop_ret <= ST_HYP_TAIL3;
						st      <= ST_UADD_1;
					end
				end

				ST_HYP_TAIL3: begin
					saved_denom_m <= fa_m;
					saved_denom_e <= fa_e;
					fb_s    <= ~trig_xsgn; fb_t <= fd_t; fb_e <= fd_e; fb_m <= fd_m;
					fa_s    <= trig_xsgn;  fa_t <= FT_NUM; fa_e <= fc_e; fa_m <= fc_m;
					uop_ret <= ST_HYP_TANH_DIV;
					st      <= ST_UADD_1;
				end

				ST_HYP_TANH_DIV: begin
					fb_s    <= 1'b0;
					fb_t    <= FT_NUM;
					fb_e    <= saved_denom_e;
					fb_m <= saved_denom_m;
					uop_ret <= ST_RND_1;
					st      <= ST_UDIV_0;
				end

				ST_LOG_PREP: begin
					uop_ret <= ST_IDLE;
					if (r_op == 7'h06) begin
						if (fa_t == FT_ZERO) begin
							st <= ST_RND_1;
						end else if (fa_t == FT_INF) begin
							if (fa_s) begin
								res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
								fa_t <= FT_NAN;
							end else begin
								fa_s <= 1'b0; fa_t <= FT_INF;
							end
							st <= ST_RND_1;
						end else if (fa_s && (fa_e > 19'sd0 || (fa_e == 19'sd0 && fa_m > 72'h80_0000_0000_0000_0000))) begin
							res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
							fa_t <= FT_NAN; st <= ST_RND_1;
						end else if (fa_s && fa_e == 19'sd0 && fa_m == 72'h80_0000_0000_0000_0000) begin
							res_exc[2] <= 1'b1; res_aexc[1] <= 1'b1;
							fa_s <= 1'b1; fa_t <= FT_INF; st <= ST_RND_1;
						end else if (fa_e < -19'sd36) begin
							if (!fa_s) begin
								if (fa_m[71:8] == 64'h8000_0000_0000_0000) begin
									fa_e <= fa_e - 19'sd1; fa_m <= 72'hFF_FFFF_FFFF_FFFF_FFF0;
								end else begin
									fa_m <= {fa_m[71:8] - 64'd1, 8'hE0};
								end
							end else begin
								fa_m <= fa_m | 72'h00_0000_0000_0000_0020;
							end
							st <= ST_RND_1;
						end else if (fa_e <= -19'sd2) begin
							exp_k      <= 19'sd0;
							exp_k_zero <= 1'b1;
							cx <= fa_s ? (TWO_Q72 - fa_q72_shr) : (TWO_Q72 + fa_q72_shr);
							cy <= fa_s ? -fa_q72_shr : fa_q72_shr;
							cz <= 76'sd0;
							c_idx      <= 7'd1;
							c_hyp      <= 1'b1;
							c_vec      <= 1'b1;
							c_rep_done <= 1'b0;
							uop_ret    <= ST_LOG_POST1;
							st         <= ST_CORDIC_RD;
						end else begin
							fb_s    <= 1'b0; fb_t <= FT_NUM; fb_e <= 19'sd0; fb_m <= 72'h80_0000_0000_0000_0000;
							r_op    <= 7'h14;
							uop_ret <= ST_LOG_PREP;
							st      <= ST_UADD_1;
						end
					end else begin
						if (fa_t == FT_ZERO) begin
							res_exc[2] <= 1'b1; res_aexc[1] <= 1'b1;
							fa_s <= 1'b1; fa_t <= FT_INF; st <= ST_RND_1;
						end else if (fa_s) begin
							res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
							fa_t <= FT_NAN; st <= ST_RND_1;
						end else if (fa_t == FT_INF) begin
							fa_s <= 1'b0; fa_t <= FT_INF; st <= ST_RND_1;
						end else if (fa_e == 19'sd0 && fa_m == 72'h80_0000_0000_0000_0000) begin
							fa_s <= 1'b0; fa_t <= FT_ZERO; st <= ST_RND_1;
						end else if (fa_m == 72'h80_0000_0000_0000_0000) begin
							// Exact power of 2 (x = 2^E, E != 0): ln(m') == 0 exact!
							if (r_op == 7'h16) begin
								q2f_take_abs <= 1'b1;
								q2f_in <= {{4{fa_e[18]}}, $unsigned(fa_e), 53'd0};
								fa_e         <= 19'sd19;
								q2f_ret      <= ST_RND_1;
								st           <= ST_Q2F_1;
							end else begin
								exp_k      <= fa_e;
								exp_k_zero <= 1'b0;
								fa_s       <= 1'b0;
								fa_t       <= FT_ZERO;
								fa_e       <= 19'sd0;
								fa_m <= 72'd0;
								st         <= ST_LOG_POST2;
							end
						end else begin
							exp_k      <= (fa_m >= F72_SQRT2) ? (fa_e + 19'sd1) : fa_e;
							exp_k_zero <= (((fa_m >= F72_SQRT2) ? (fa_e + 19'sd1) : fa_e) == 19'sd0);
							cx <= ((fa_m >= F72_SQRT2) ? $signed({4'd0, fa_m}) : $signed({3'd0, fa_m, 1'b0})) + ONE_Q72;
							cy <= ((fa_m >= F72_SQRT2) ? $signed({4'd0, fa_m}) : $signed({3'd0, fa_m, 1'b0})) - ONE_Q72;
							cz <= 76'sd0;
							c_idx      <= 7'd1;
							c_hyp      <= 1'b1;
							c_vec      <= 1'b1;
							c_rep_done <= 1'b0;
							uop_ret    <= ST_LOG_POST1;
							st         <= ST_CORDIC_RD;
						end
					end
				end

				ST_LOG_POST1: begin
					q2f_take_abs <= 1'b1;
					q2f_in <= $unsigned(cz);
					fa_e         <= 19'sd1;
					q2f_ret      <= ST_LOG_POST2;
					st           <= ST_Q2F_1;
				end

				ST_LOG_POST2: begin
					if (exp_k_zero) begin
						st <= ST_LOG_SCALE;
					end else begin
						fc_s         <= fa_s; fc_t <= fa_t; fc_e <= fa_e; fc_m <= fa_m;
						q2f_take_abs <= 1'b1;
						q2f_in <= {{4{exp_k[18]}}, $unsigned(exp_k), 53'd0};
						fa_e         <= 19'sd19;
						q2f_ret      <= ST_LOG_K_MUL;
						st           <= ST_Q2F_1;
					end
				end

				ST_LOG_K_MUL: begin
					mul_acc <= 75'd0;
					mul_mcand <= fa_m;
					mul_mplier <= F72_LN2;
					mul_sticky   <= 1'b0;
					mul_raw_mode <= 1'b0;
					fa_e         <= fa_e - 19'sd1;
					iter_cnt     <= 7'd0;
					uop_ret      <= ST_LOG_K_ADD;
					st           <= ST_UMUL_LOOP;
				end

				ST_LOG_K_ADD: begin
					fb_s    <= fc_s; fb_t <= fc_t; fb_e <= fc_e; fb_m <= fc_m;
					uop_ret <= ST_LOG_SCALE;
					st      <= ST_UADD_1;
				end

				ST_LOG_SCALE: begin
					uop_ret <= ST_IDLE;
					if (r_op == 7'h16) begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= F72_LOG2E;
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b0;
						iter_cnt     <= 7'd0;
						uop_ret      <= ST_RND_1;
						st           <= ST_UMUL_LOOP;
					end else if (r_op == 7'h15) begin
						mul_acc <= 75'd0;
						mul_mcand <= fa_m;
						mul_mplier <= F72_LOG10E;
						mul_sticky   <= 1'b0;
						mul_raw_mode <= 1'b0;
						fa_e         <= fa_e - 19'sd2;
						iter_cnt     <= 7'd0;
						uop_ret      <= ST_RND_1;
						st           <= ST_UMUL_LOOP;
					end else if (r_op == 7'h0D) begin
						fa_s <= trig_xsgn;
						fa_e <= fa_e - 19'sd1;
						st   <= ST_RND_1;
					end else begin
						st <= ST_RND_1;
					end
				end

				ST_ATANH_1: begin
					trig_xsgn <= fa_s;
					if (fa_t == FT_INF || fa_e > 19'sd0 ||
					    (fa_e == 19'sd0 && fa_m > 72'h80_0000_0000_0000_0000)) begin
						res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
						fa_t <= FT_NAN; st <= ST_RND_1;
					end else if (fa_e == 19'sd0 && fa_m == 72'h80_0000_0000_0000_0000) begin
						res_exc[2] <= 1'b1; res_aexc[1] <= 1'b1;
						fa_t <= FT_INF; st <= ST_RND_1;
					end else if (fa_t == FT_ZERO) begin
						st <= ST_RND_1;
					end else if (fa_e < -19'sd35) begin
						fa_m <= fa_m | 72'h00_0000_0000_0000_0020;
						st   <= ST_RND_1;
					end else if (fa_e <= -19'sd1 && !(fa_e == -19'sd1 && fa_m > 72'h80_0000_0000_0000_0000)) begin
						cx <= ONE_Q72;
						cy <= fa_q72_shr;
						cz <= 76'sd0;
						c_idx      <= 7'd1;
						c_hyp      <= 1'b1;
						c_vec      <= 1'b1;
						c_rep_done <= 1'b0;
						uop_ret    <= ST_ATANH_DIRECT_POST;
						st         <= ST_CORDIC_RD;
					end else begin
						fd_s <= 1'b0; fd_t <= FT_NUM; fd_e <= fa_e; fd_m <= fa_m;
						fb_s <= 1'b1; fb_t <= FT_NUM; fb_e <= fa_e; fb_m <= fa_m;
						fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000;
						uop_ret <= ST_ATANH_2;
						st      <= ST_UADD_1;
					end
				end

				ST_ATANH_DIRECT_POST: begin
					q2f_take_abs <= 1'b1;
					q2f_use_sgn  <= 1'b1;
					q2f_sgn      <= trig_xsgn;
					q2f_in <= $unsigned(cz);
					fa_e         <= 19'sd0;
					uop_ret      <= ST_IDLE;
					q2f_ret      <= ST_RND_1;
					st           <= ST_Q2F_1;
				end

				ST_ATANH_2: begin
					fc_s <= 1'b0; fc_t <= fa_t; fc_e <= fa_e; fc_m <= fa_m;
					fb_s <= 1'b0; fb_t <= FT_NUM; fb_e <= fd_e; fb_m <= fd_m;
					fa_s <= 1'b0; fa_t <= FT_NUM; fa_e <= 19'sd0; fa_m <= 72'h80_0000_0000_0000_0000;
					uop_ret <= ST_ATANH_3;
					st      <= ST_UADD_1;
				end

				ST_ATANH_3: begin
					fb_s    <= 1'b0; fb_t <= fc_t; fb_e <= fc_e; fb_m <= fc_m;
					uop_ret <= ST_LOG_PREP;
					st      <= ST_UDIV_0;
				end

				//------------------------------------------------------------------
				// Shared Micro-Subroutines
				//------------------------------------------------------------------
				ST_UADD_1: begin
					if (fa_t == FT_INF || fb_t == FT_INF) begin
						if (fa_t == FT_INF && fb_t == FT_INF && fa_s != fb_s) begin
							res_exc[5] <= 1'b1; res_aexc[4] <= 1'b1;
							fa_t <= FT_NAN; uop_ret <= ST_IDLE; st <= ST_RND_1;
						end else begin
							fa_s <= (fa_t == FT_INF) ? fa_s : fb_s;
							fa_t <= FT_INF;
							st   <= uop_ret;
						end
					end else if (fa_t == FT_ZERO && fb_t == FT_ZERO) begin
						fa_s <= (fa_s == fb_s) ? fa_s : (r_rnd == 2'b10);
						fa_t <= FT_ZERO;
						st   <= uop_ret;
					end else if (fb_t == FT_ZERO) begin
						st <= uop_ret;
					end else if (fa_t == FT_ZERO) begin
						fa_s <= fb_s; fa_t <= fb_t; fa_e <= fb_e; fa_m <= fb_m;
						st   <= uop_ret;
					end else begin
						add_eff_sub <= (fa_s != fb_s);
						if (uadd_swap) begin
							fa_s      <= fb_s;
							fa_e      <= fb_e;
							add_big_m <= {fb_m, 1'b0};
							add_sh_m  <= {fa_m, 1'b0};
						end else begin
							add_big_m <= {fa_m, 1'b0};
							add_sh_m  <= {fb_m, 1'b0};
						end
						add_sh_cnt <= (uadd_de > 19'd74) ? 7'd75 : uadd_de[6:0];
						st         <= ST_UADD_2;
					end
				end

				ST_UADD_2: begin
					add_sh_m <= shared_shr73_s;
					st       <= ST_UADD_3;
				end

				ST_UADD_3: begin
					if (!add_eff_sub) begin
						if (uadd_sum74[73]) begin
							fa_m <= {uadd_sum74[73:3], uadd_sum74[2] | uadd_sum74[1] | uadd_sum74[0]};
							fa_e <= fa_e + 19'sd1;
						end else begin
							fa_m <= {uadd_sum74[72:2], uadd_sum74[1] | uadd_sum74[0]};
						end
						fa_t <= FT_NUM;
						st   <= uop_ret;
					end else begin
						q2f_in <= {uadd_dif73, 3'd0};
						st     <= ST_UADD_3B;
					end
				end

				ST_UADD_3B: begin
					if (q2f_in[75:3] == 73'd0) begin
						fa_t <= FT_ZERO;
						fa_s <= (r_rnd == 2'b10);
						fa_e <= 19'sd0;
						fa_m <= 72'd0;
						st   <= uop_ret;
					end else begin
						lz_q <= shared_clz_out;
						st   <= ST_UADD_4;
					end
				end

				ST_UADD_4: begin
					fa_t <= FT_NUM;
					fa_m <= {uadd_normsh[75:5], uadd_normsh[4] | (uadd_normsh[3:0] != 4'd0)};
					fa_e <= fa_e - $signed({12'd0, lz_q});
					st   <= uop_ret;
				end

				ST_UMUL_LOOP: begin
					if (iter_cnt == 7'd35) begin
						if (mul_raw_mode) begin
							mul_acc <= {2'b00, umul_s75[74:2]};
							mul_raw_lo <= {umul_s75[1:0], mul_raw_lo[71:2]};
						end else if (umul_s75[73]) begin
							fa_m <= {umul_s75[73:3], umul_s75[2] | umul_s75[1] | umul_s75[0] | mul_sticky};
							fa_e <= fa_e + 19'sd1;
						end else begin
							fa_m <= {umul_s75[72:2], umul_s75[1] | umul_s75[0] | mul_sticky};
						end
						st <= uop_ret;
					end else begin
						mul_acc <= {2'b00, umul_s75[74:2]};
						mul_raw_lo <= {umul_s75[1:0], mul_raw_lo[71:2]};
						mul_mplier <= {2'b00, mul_mplier[71:2]};
						mul_sticky <= mul_sticky | (umul_s75[1:0] != 2'd0);
						iter_cnt   <= iter_cnt + 7'd1;
					end
				end

				ST_UDIV_0: begin
					fa_s    <= fa_s ^ fb_s;
					div_div <= {1'b0, fb_m};
					if (shared_sub_ge) begin
						fa_e     <= fa_e - fb_e;
						div_rem  <= {shared_sub_diff[71:0], 1'b0};
						div_q    <= 72'd1;
						iter_cnt <= 7'd1;
					end else begin
						fa_e     <= fa_e - fb_e - 19'sd1;
						div_rem  <= {fa_m, 1'b0};
						div_q    <= 72'd0;
						iter_cnt <= 7'd0;
					end
					st <= ST_UDIV_LOOP;
				end

				ST_UDIV_LOOP: begin
					if (iter_cnt == 7'd71) begin
						fa_t <= FT_NUM;
						fa_m <= {div_q[70:0], udiv_qb | (udiv_rs != 73'd0)};
						st   <= uop_ret;
					end else begin
						div_rem  <= {udiv_rs[71:0], 1'b0};
						div_q    <= {div_q[70:0], udiv_qb};
						iter_cnt <= iter_cnt + 7'd1;
					end
				end

				ST_USQRT_LOOP: begin
					sq_rem <= usqrt_rem;
					sq_rad <= {sq_rad[71:0], 2'b00};
					if (iter_cnt == 7'd71) begin
						fa_t <= FT_NUM;
						fa_m <= {div_q[70:0], usqrt_qb | (usqrt_rem != 75'd0)};
						st   <= uop_ret;
					end else begin
						div_q    <= {div_q[70:0], usqrt_qb};
						iter_cnt <= iter_cnt + 7'd1;
					end
				end

				ST_CORDIC_RD: begin
					if (c_idx <= 7'd24)
						rom_addr <= c_hyp ? (7'd32 + c_idx) : c_idx;
					st <= ST_CORDIC_W;
				end

				ST_CORDIC_W: begin
					cordic_xsh_q <= cordic_sh_mux;
					st           <= ST_CORDIC_STEP;
				end

				ST_CORDIC_STEP: begin
					cx <= cordic_cx_sub ? (cx - cordic_ysh) : (cx + cordic_ysh);
					cy <= cordic_dneg   ? (cy - cordic_xsh) : (cy + cordic_xsh);
					cz <= cordic_dneg   ? (cz + cordic_angle) : (cz - cordic_angle);

					if (c_idx == 7'd69) begin
						st <= uop_ret;
					end else if (c_hyp && !c_rep_done &&
					             (c_idx == 7'd4 || c_idx == 7'd13 || c_idx == 7'd40)) begin
						c_rep_done <= 1'b1;
						st         <= ST_CORDIC_RD;
					end else begin
						c_rep_done <= 1'b0;
						c_idx      <= c_idx + 7'd1;
						st         <= ST_CORDIC_RD;
					end
				end

				ST_Q2F_1: begin
					q2f_take_abs <= 1'b0;
					q2f_use_sgn  <= 1'b0;
					fa_s         <= (q2f_take_abs && !q2f_use_sgn) ? q2f_in[75] : q2f_sgn;
					q2f_in       <= q2f_abs_mag;
					st           <= ST_Q2F_1B;
				end

				ST_Q2F_1B: begin
					if (q2f_in == 76'd0) begin
						fa_t <= FT_ZERO;
						fa_e <= 19'sd0;
						fa_m <= 72'd0;
						st   <= q2f_ret;
					end else begin
						fa_t <= FT_NUM;
						lz_q <= shared_clz_out;
						st   <= ST_Q2F_2;
					end
				end

				ST_Q2F_2: begin
					fa_m <= {uadd_normsh[75:5], uadd_normsh[4] | (uadd_normsh[3:0] != 4'd0)};
					fa_e <= fa_e + 19'sd3 - $signed({12'd0, lz_q});
					st   <= q2f_ret;
				end

				ST_RND_1: begin
					if (rnd_is_unf) begin
						res_exc[3]  <= 1'b1;
						rnd_unf_v   <= {fa_m[71:8], fa_m[7], fa_m[6], (fa_m[5:0] != 6'd0)};
						rnd_unf_cnt <= (rnd_unf_diff > 19'd67) ? 7'd68 : rnd_unf_diff[6:0];
						rnd_emin_q  <= rnd_emin_c;
						rnd_pr_q    <= rnd_pr_c;
						st          <= ST_RND_UNF;
					end else begin
						if (fa_t == FT_NUM && rnd_is_ovf) begin
							res_exc[4]  <= 1'b1;
							res_aexc[3] <= 1'b1;
							res_aexc[0] <= 1'b1;
						end
						if (fa_t == FT_NUM && rnd_inx_c) begin
							if (r_inex_is_1) res_exc[0] <= 1'b1;
							else             res_exc[1] <= 1'b1;
							res_aexc[0] <= 1'b1;
						end
						res_a  <= rnd_res_c;
						res_cc <= rnd_cc_c;
						st     <= (uop_ret == ST_TRIG_SCOS || uop_ret == ST_STSUB_PACK || uop_ret == ST_UPK_DONE) ? uop_ret : ST_FINISH;
					end
				end

				ST_RND_UNF: begin
					if (unf_inx_c) begin
						if (r_inex_is_1) res_exc[0] <= 1'b1;
						else             res_exc[1] <= 1'b1;
						res_aexc[0] <= 1'b1;
						res_aexc[2] <= 1'b1;
					end
					if (r_mode != MODE_STORE_SUB && !r_sgl_ext && rnd_pr_q != 2'd0 &&
					    unf_res_c[63:0] != 64'd0 && !unf_res_c[63]) begin
						q2f_take_abs <= 1'b0;
						q2f_sgn      <= fa_s;
						q2f_in <= {unf_res_c[63:0], 12'd0};
						fa_e         <= rnd_emin_q - 19'sd3;
						r_force_ext  <= 1'b1;
						q2f_ret      <= ST_RND_1;
						st           <= ST_Q2F_1;
					end else begin
						res_a  <= unf_res_c;
						res_cc <= unf_cc_c;
						st     <= (uop_ret == ST_TRIG_SCOS || uop_ret == ST_STSUB_PACK || uop_ret == ST_UPK_DONE) ? uop_ret : ST_FINISH;
					end
				end

				ST_FINISH: begin
					done <= 1'b1;
					st   <= ST_IDLE;
				end

				default: st <= ST_IDLE;
			endcase
		end
	end

	wire _unused_ext_ok = &{1'b0, rom_q[79], fd_s, LN2_Q72[75:72], PI2_Q72[75:73], PI2_Q72[0],
		mul_acc[74:72], mul_raw_lo[70:0], sq_rem[74:73], dd_bcd_add3[71], dd_ebcd_add3[15],
		est_log10_prod[47:38], est_log10_prod[21:0], pk_sh_unused, rr_unused_fold,
		shared_shr_res[76:74], rnd_eb_unused, unf_eb_unused, st_sd_eunb[18:11]};

endmodule

`endif // MC68882_EXT_SVH
