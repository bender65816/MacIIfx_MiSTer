// 128 KB behavioral RAM + 8/16/32-bit DSACK + 2-clock STERM/CBACK burst bus responder
// for MC68030 lockstep verification (MC68030UM/AD Section 7).

module cpu_lockstep_bus (
	input  wire        clk_40,
	input  wire        reset,

	// Backdoor loader / checksum port (32-bit word address over 128 KB)
	input  wire        ext_we,
	input  wire [14:0] ext_addr,
	input  wire [31:0] ext_wdata,
	output wire [31:0] ext_rdata,

	// CPU bus pins
	input  wire [31:0] cpu_a,
	input  wire  [2:0] cpu_fc,
	input  wire  [1:0] cpu_siz,
	input  wire        cpu_rw,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_ecs_n,
	input  wire        cpu_cbreq_n,
	input  wire [31:0] cpu_do,
	output wire [31:0] cpu_di,
	output wire        cpu_dsack0_n,
	output wire        cpu_dsack1_n,
	output wire        cpu_sterm_n,
	output wire        cpu_berr_n,
	output wire        cpu_avec_n,
	output wire        cpu_cback_n,
	output reg   [2:0] cpu_ipl_n,

	// Observation mailboxes
	output reg         done_flag,
	output reg  [31:0] done_code,
	output reg         chkpt_flag,
	output reg  [31:0] chkpt_code
);

	// 128 KB physical RAM (32,768 x 32-bit words)
	reg [31:0] ram [0:32767];
	assign ext_rdata = ram[ext_addr];

	wire is_cpu_space = (cpu_fc == 3'b111);
	wire is_iack      = is_cpu_space && (cpu_a[19:16] == 4'hF);
	wire is_bad_cpu   = is_cpu_space && !is_iack;

	wire is_ram32 = !is_cpu_space && (cpu_a[31:17] == 15'h0000);
	wire is_ram16 = !is_cpu_space && (cpu_a[31:17] == 15'h0008); // $0010_0000
	wire is_ram8  = !is_cpu_space && (cpu_a[31:17] == 15'h0010); // $0020_0000
	wire is_sterm = !is_cpu_space && (cpu_a[31:17] == 15'h0018); // $0030_0000
	wire is_done  = !is_cpu_space && (cpu_a == 32'h00FF_FFF0);
	wire is_chkpt = !is_cpu_space && (cpu_a == 32'h00FF_FFF4);
	wire is_irq   = !is_cpu_space && (cpu_a == 32'h00FF_FFF8);
	wire is_dsack_cs = is_ram32 || is_ram16 || is_ram8 || is_done || is_chkpt || is_irq;
	wire is_ram_any  = is_ram32 || is_ram16 || is_ram8 || is_sterm;
	wire is_unmapped = !is_cpu_space && !is_dsack_cs && !is_sterm;

	wire [2:0] req_bytes = (cpu_siz == 2'b00) ? 3'd4 : {1'b0, cpu_siz};
	wire [1:0] addr_off  = cpu_a[1:0];
	wire [3:0] be32 = {
		(addr_off == 2'd0),
		(addr_off <= 2'd1) && (({1'b0, addr_off} + req_bytes) >= 3'd2),
		(addr_off <= 2'd2) && (({1'b0, addr_off} + req_bytes) >= 3'd3),
		(({1'b0, addr_off} + req_bytes) >= 3'd4)
	};

	reg        dsack_ack;
	reg [31:0] dsack_rdata;
	reg        sterm_wr_done;
	reg  [1:0] burst_off;
	reg        burst_active;

	wire [14:0] ram_idx = {cpu_a[16:4], is_sterm ? (cpu_a[3:2] + burst_off) : cpu_a[3:2]};
	wire [31:0] cur_word = ram[ram_idx];

	reg [31:0] rdata_mux;
	always @* begin
		if (is_ram8) begin
			case (cpu_a[1:0])
				2'd0: rdata_mux = {cur_word[31:24], 24'd0};
				2'd1: rdata_mux = {cur_word[23:16], 24'd0};
				2'd2: rdata_mux = {cur_word[15:8],  24'd0};
				2'd3: rdata_mux = {cur_word[7:0],   24'd0};
			endcase
		end else if (is_ram16) begin
			rdata_mux = cpu_a[1] ? {cur_word[15:0], 16'd0} : {cur_word[31:16], 16'd0};
		end else begin
			rdata_mux = cur_word;
		end
	end

	always @(negedge clk_40) begin
		if (reset) begin
			burst_off    <= 2'd0;
			burst_active <= 1'b0;
		end else if (cpu_as_n || !is_sterm || !cpu_rw) begin
			burst_off    <= 2'd0;
			burst_active <= 1'b0;
		end else if (!cpu_cbreq_n) begin
			burst_off    <= burst_off + 2'd1;
			burst_active <= 1'b1;
		end else if (burst_active) begin
			burst_off    <= burst_off + 2'd1;
		end
	end

	task automatic do_ram_write(input [14:0] idx);
		begin
			if (is_ram8) begin
				case (cpu_a[1:0])
					2'd0: ram[idx][31:24] <= cpu_do[31:24];
					2'd1: ram[idx][23:16] <= cpu_do[31:24];
					2'd2: ram[idx][15:8]  <= cpu_do[31:24];
					2'd3: ram[idx][7:0]   <= cpu_do[31:24];
				endcase
			end else if (is_ram16) begin
				if (!cpu_a[1]) begin
					if (!cpu_a[0]) begin
						ram[idx][31:24] <= cpu_do[31:24];
						if (req_bytes >= 3'd2) ram[idx][23:16] <= cpu_do[23:16];
					end else begin
						ram[idx][23:16] <= cpu_do[23:16];
					end
				end else begin
					if (!cpu_a[0]) begin
						ram[idx][15:8] <= cpu_do[31:24];
						if (req_bytes >= 3'd2) ram[idx][7:0] <= cpu_do[23:16];
					end else begin
						ram[idx][7:0] <= cpu_do[23:16];
					end
				end
			end else begin
				if (be32[3]) ram[idx][31:24] <= cpu_do[31:24];
				if (be32[2]) ram[idx][23:16] <= cpu_do[23:16];
				if (be32[1]) ram[idx][15:8]  <= cpu_do[15:8];
				if (be32[0]) ram[idx][7:0]   <= cpu_do[7:0];
			end
		end
	endtask

	always @(posedge clk_40) begin
		if (ext_we) begin
			ram[ext_addr] <= ext_wdata;
		end

		if (reset) begin
			dsack_ack     <= 1'b0;
			dsack_rdata   <= 32'd0;
			sterm_wr_done <= 1'b0;
			cpu_ipl_n     <= 3'b111;
			done_flag     <= 1'b0;
			done_code     <= 32'd0;
			chkpt_flag    <= 1'b0;
			chkpt_code    <= 32'd0;
		end else begin
			chkpt_flag <= 1'b0;

			if (cpu_as_n) begin
				dsack_ack     <= 1'b0;
				sterm_wr_done <= 1'b0;
			end else begin
				if (is_sterm && !cpu_rw && !sterm_wr_done) begin
					sterm_wr_done <= 1'b1;
					do_ram_write(cpu_a[16:2]);
				end

				if (is_dsack_cs && !cpu_ds_n && !dsack_ack) begin
					dsack_ack <= 1'b1;
					if (cpu_rw) begin
						if (is_ram_any) dsack_rdata <= rdata_mux;
						else if (is_irq) dsack_rdata <= {29'd0, ~cpu_ipl_n};
						else dsack_rdata <= 32'd0;
					end else begin
						if (is_done) begin
							done_flag <= 1'b1;
							done_code <= cpu_do;
						end else if (is_chkpt) begin
							chkpt_flag <= 1'b1;
							chkpt_code <= cpu_do;
						end else if (is_irq) begin
							cpu_ipl_n <= ~cpu_do[2:0];
						end else if (is_ram_any) begin
							do_ram_write(cpu_a[16:2]);
						end
					end
				end
			end
		end
	end

	wire dsack_fire = is_dsack_cs && !cpu_as_n && dsack_ack;
	assign cpu_dsack1_n = !(dsack_fire && (is_ram32 || is_ram16 || is_done || is_chkpt || is_irq));
	assign cpu_dsack0_n = !(dsack_fire && (is_ram32 || is_ram8  || is_done || is_chkpt || is_irq));
	assign cpu_sterm_n  = !(is_sterm && !cpu_as_n);
	assign cpu_cback_n  = !(is_sterm && !cpu_as_n && cpu_rw && !cpu_cbreq_n);
	assign cpu_di       = is_sterm ? rdata_mux : dsack_rdata;
	assign cpu_berr_n   = !((is_bad_cpu || is_unmapped) && !cpu_as_n);
	assign cpu_avec_n   = !(is_iack && !cpu_as_n);

	wire _unused_bus_ok = &{1'b0, cpu_ecs_n};

endmodule
