// Optional Apple RPU (RAM Parity Unit, $50F1_E000) for Macintosh IIfx.
module iifx_rpu (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        rpu_enable,       // OSD enable for parity ASIC
	input  wire        fmc_parity_en,    // FMCConfig bit 4

	// Host I/O ($50F1_E000: +$00 D24 WWP / clear error, +$10 rpuReset)
	input  wire        io_cs,
	input  wire        io_we,
	input  wire  [4:0] io_addr,
	input  wire        io_din_d24,
	output wire        io_dout_d24,

	// Memory read/write snoops from FMC
	input  wire        mem_rd_stb,
	input  wire        mem_wr_stb,
	input  wire [26:2] mem_word_addr,
	input  wire  [3:0] mem_be,

	// OSS IRQ bit 14 (active-high parity error pending)
	output wire        rpu_irq
);
	(* ramstyle = "logic" *) logic [24:0] cam_addr   [0:31];
	(* ramstyle = "logic" *) logic  [3:0] cam_bad_be [0:31];
	logic [31:0] cam_valid;
	logic  [4:0] repl_ptr;

	logic        io_cs_d;
	logic  [1:0] bit_ptr;
	logic        wwp_mode;
	logic        rpu_irq_r;

	initial begin
		cam_valid = 32'h0;
		repl_ptr  = 5'd0;
		io_cs_d   = 1'b0;
		bit_ptr   = 2'd0;
		wwp_mode  = 1'b0;
		rpu_irq_r = 1'b0;
		for (int i = 0; i < 32; i++) begin
			cam_addr[i]   = 25'h0;
			cam_bad_be[i] = 4'h0;
		end
	end

	logic       cam_hit;
	logic [4:0] cam_hit_idx;
	logic       free_found;
	logic [4:0] free_idx;

	always_comb begin
		cam_hit     = 1'b0;
		cam_hit_idx = 5'd0;
		free_found  = 1'b0;
		free_idx    = 5'd0;
		for (int i = 0; i < 32; i++) begin
			if (!cam_hit && cam_valid[i] && (cam_addr[i] == mem_word_addr)) begin
				cam_hit     = 1'b1;
				cam_hit_idx = i[4:0];
			end
			if (!free_found && !cam_valid[i]) begin
				free_found = 1'b1;
				free_idx   = i[4:0];
			end
		end
	end

	wire        io_cs_rise = io_cs && !io_cs_d;
	wire  [4:0] alloc_idx  = free_found ? free_idx : repl_ptr;
	wire  [3:0] healed_be  = cam_bad_be[cam_hit_idx] & ~mem_be;

	assign io_dout_d24 = (rpu_enable && !io_addr[4]) ? wwp_mode : 1'b0;
	assign rpu_irq     = rpu_enable ? rpu_irq_r : 1'b0;

	always @(posedge clk_40) begin
		if (reset || !rpu_enable) begin
			cam_valid <= 32'h0;
			repl_ptr  <= 5'd0;
			io_cs_d   <= 1'b0;
			bit_ptr   <= 2'd0;
			wwp_mode  <= 1'b0;
			rpu_irq_r <= 1'b0;
		end else begin
			io_cs_d <= io_cs;

			if (!fmc_parity_en) begin
				rpu_irq_r <= 1'b0;
			end

			if (io_cs_rise) begin
				if (io_addr[4]) begin
					bit_ptr <= 2'd0;
				end else if (io_we) begin
					case (bit_ptr)
						2'd0: begin
							wwp_mode <= io_din_d24;
							bit_ptr  <= 2'd1;
						end
						2'd1: begin
							if (io_din_d24) begin
								rpu_irq_r <= 1'b0;
							end
							bit_ptr <= 2'd2;
						end
						default: ;
					endcase
				end
			end

			if (fmc_parity_en && mem_wr_stb && (mem_be != 4'h0)) begin
				if (wwp_mode) begin
					if (cam_hit) begin
						cam_bad_be[cam_hit_idx] <= cam_bad_be[cam_hit_idx] | mem_be;
					end else begin
						cam_valid[alloc_idx]  <= 1'b1;
						cam_addr[alloc_idx]   <= mem_word_addr;
						cam_bad_be[alloc_idx] <= mem_be;
						if (!free_found) begin
							repl_ptr <= repl_ptr + 5'd1;
						end
					end
				end else if (cam_hit) begin
					cam_bad_be[cam_hit_idx] <= healed_be;
					if (healed_be == 4'h0) begin
						cam_valid[cam_hit_idx] <= 1'b0;
					end
				end
			end

			if (fmc_parity_en && mem_rd_stb && (mem_be != 4'h0)) begin
				if (cam_hit && ((cam_bad_be[cam_hit_idx] & mem_be) != 4'h0)) begin
					rpu_irq_r <= 1'b1;
				end
			end
		end
	end

	wire _unused_ok = &{1'b0, io_addr[3:0]};
endmodule
