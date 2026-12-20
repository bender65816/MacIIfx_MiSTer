// Behavioural 64 MB SDR SDRAM rank (4 banks x 8192 rows x 1024 cols x 16-bit)
// with JEDEC tRCD/tRP/tRAS/tRC/tRFC protocol verification.
module sdram_rank_model (
	input  wire        clk,
	input  wire        cke,
	input  wire        nCS,
	input  wire        nRAS,
	input  wire        nCAS,
	input  wire        nWE,
	input  wire  [1:0] ba,
	input  wire [12:0] a,
	input  wire        dqmh,
	input  wire        dqml,
	input  wire [15:0] dq_in,
	output wire [15:0] dq_out,
	output wire        dq_oe,
	output wire [31:0] proto_errors
);
	localparam logic [2:0] CMD_LOAD_MODE = 3'b000;
	localparam logic [2:0] CMD_REFRESH   = 3'b001;
	localparam logic [2:0] CMD_PRECHARGE = 3'b010;
	localparam logic [2:0] CMD_ACTIVE    = 3'b011;
	localparam logic [2:0] CMD_WRITE     = 3'b100;
	localparam logic [2:0] CMD_READ      = 3'b101;
	localparam logic [2:0] CMD_NOP       = 3'b111;

	localparam int T_RCD = 2;
	localparam int T_RP  = 3;
	localparam int T_RAS = 5;
	localparam int T_RC  = 7;
	localparam int T_RFC = 7;

	logic [15:0] mem [0:33554431];

	int          cyc_now;
	int          err_cnt;
	logic        mode_set;
	int          cas_lat;
	int          burst_len;

	logic        row_open [0:3];
	logic [12:0] open_row [0:3];
	int          t_act    [0:3];
	int          t_pre    [0:3];
	int          t_rfsh;

	logic        pipe_v [0:15];
	logic [15:0] pipe_d [0:15];
	logic        dq_oe_r;
	logic [15:0] dq_out_r;

	initial begin
		cyc_now   = 0;
		err_cnt   = 0;
		mode_set  = 1'b0;
		cas_lat   = 2;
		burst_len = 1;
		t_rfsh    = -9999;
		dq_oe_r   = 1'b0;
		dq_out_r  = 16'h0;
		for (int i = 0; i < 4; i++) begin
			row_open[i] = 1'b0;
			open_row[i] = 13'h0;
			t_act[i]    = -9999;
			t_pre[i]    = -9999;
		end
		for (int i = 0; i < 16; i++) begin
			pipe_v[i] = 1'b0;
			pipe_d[i] = 16'h0;
		end
	end

	assign dq_oe        = dq_oe_r;
	assign dq_out       = dq_out_r;
	assign proto_errors = err_cnt;

	wire [2:0] cmd = nCS ? CMD_NOP : {nRAS, nCAS, nWE};

	function automatic logic [24:0] cell_key(input logic [1:0] b, input logic [12:0] r, input logic [9:0] c);
		cell_key = {b, r, c};
	endfunction

	wire  [9:0] col_base    = a[9:0];
	wire  [9:0] bl_mask     = burst_len[9:0] - 10'd1;
	wire [15:0] wr_key_prev = mem[cell_key(ba, open_row[ba], col_base)];
	wire [15:0] wr_merged   = {(!dqmh) ? dq_in[15:8] : wr_key_prev[15:8],
	                           (!dqml) ? dq_in[7:0]  : wr_key_prev[7:0]};

	always @(posedge clk) begin
		if (cke) begin
			cyc_now  <= cyc_now + 1;
			dq_oe_r  <= pipe_v[0];
			dq_out_r <= pipe_d[0];
			for (int j = 0; j < 15; j++) begin
				pipe_v[j] <= pipe_v[j + 1];
				pipe_d[j] <= pipe_d[j + 1];
			end
			pipe_v[15] <= 1'b0;
			pipe_d[15] <= 16'h0;

			case (cmd)
				CMD_LOAD_MODE: begin
					mode_set  <= 1'b1;
					cas_lat   <= {29'd0, a[6:4]};
					burst_len <= (1 << a[2:0]);
					if (row_open[0] || row_open[1] || row_open[2] || row_open[3]) begin
						err_cnt <= err_cnt + 1;
					end
				end

				CMD_REFRESH: begin
					if (row_open[0] || row_open[1] || row_open[2] || row_open[3]) begin
						err_cnt <= err_cnt + 1;
					end
					t_rfsh <= cyc_now;
				end

				CMD_PRECHARGE: begin
					if ((a[10] || (ba == 2'd0)) && row_open[0] && ((cyc_now - t_act[0]) < T_RAS)) err_cnt <= err_cnt + 1;
					if ((a[10] || (ba == 2'd1)) && row_open[1] && ((cyc_now - t_act[1]) < T_RAS)) err_cnt <= err_cnt + 1;
					if ((a[10] || (ba == 2'd2)) && row_open[2] && ((cyc_now - t_act[2]) < T_RAS)) err_cnt <= err_cnt + 1;
					if ((a[10] || (ba == 2'd3)) && row_open[3] && ((cyc_now - t_act[3]) < T_RAS)) err_cnt <= err_cnt + 1;
					for (int i = 0; i < 4; i++) begin
						if (a[10] || (i[1:0] == ba)) begin
							row_open[i] <= 1'b0;
							t_pre[i]    <= cyc_now;
						end
					end
				end

				CMD_ACTIVE: begin
					if (!mode_set || row_open[ba] ||
					    ((cyc_now - t_pre[ba]) < T_RP) ||
					    ((cyc_now - t_act[ba]) < T_RC) ||
					    ((t_rfsh > 0) && ((cyc_now - t_rfsh) < T_RFC))) begin
						err_cnt <= err_cnt + 1;
					end
					row_open[ba] <= 1'b1;
					open_row[ba] <= a;
					t_act[ba]    <= cyc_now;
				end

				CMD_READ: begin
					if (!row_open[ba] || ((cyc_now - t_act[ba]) < T_RCD) || dq_oe_r) begin
						err_cnt <= err_cnt + 1;
					end else begin
						for (int j = 0; j < 8; j++) begin
							if (j < burst_len) begin
								pipe_v[cas_lat - 1 + j] <= 1'b1;
								pipe_d[cas_lat - 1 + j] <=
									mem[cell_key(ba, open_row[ba], (col_base & ~bl_mask) | ((col_base + j[9:0]) & bl_mask))];
							end
						end
					end
				end

				CMD_WRITE: begin
					if (!row_open[ba] || ((cyc_now - t_act[ba]) < T_RCD) || dq_oe_r) begin
						err_cnt <= err_cnt + 1;
					end else if (!(dqmh && dqml)) begin
						mem[cell_key(ba, open_row[ba], col_base)] <= wr_merged;
					end
				end

				default: ;
			endcase
		end
	end

	wire _unused_ok = &{1'b0, a[12:11]};
endmodule
