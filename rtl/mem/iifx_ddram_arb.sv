// 4-port HPS DDR3 arbiter (clk_80 domain, addresses >= 0x2400_0000 clear of ascal):
//   Port 0 (highest): NuBus 8-24 video scanline burst reader
//   Port 1          : System ROM ioctl writer / FMC 16-byte ROM burst reader
//   Port 2          : NuBus 8-24 CPU VRAM 64-bit byte-enabled read/write
//   Port 3 (lowest) : Dual FDHD floppy DDR3 track buffer read/write
module iifx_ddram_arb
	import iifx_pkg::*;
(
	input  wire        clk_80,
	input  wire        reset,
	input  wire        soft_reset
`ifdef VERILATOR
	                              = 1'b0
`endif
	,

	// MiSTer HPS DDR3 Avalon-MM master
	output wire        DDRAM_CLK,
	input  wire        DDRAM_BUSY,
	output wire  [7:0] DDRAM_BURSTCNT,
	output wire [28:0] DDRAM_ADDR,
	input  wire [63:0] DDRAM_DOUT,
	input  wire        DDRAM_DOUT_READY,
	output wire        DDRAM_RD,
	output wire [63:0] DDRAM_DIN,
	output wire  [7:0] DDRAM_BE,
	output wire        DDRAM_WE,

	// Port 0: Video scanout burst read (1..8 x 64-bit words from DDR3_VRAM_WORD_BASE)
	input  wire        vscan_rd_req,
	input  wire [16:0] vscan_word_addr,  // 64-bit word offset inside 1 MB VRAM
	input  wire  [3:0] vscan_burst_len,  // 1..8 words
	output wire        vscan_rd_ack,
	output wire        vscan_rd_valid,
	output wire [63:0] vscan_rd_data,

	// Port 1A: System ROM ioctl loader (512 KB @ DDR3_ROM_WORD_BASE)
	input  wire        rom_wr_req,
	input  wire [15:0] rom_wr_word_addr, // 64-bit word offset inside 512 KB ROM
	input  wire  [7:0] rom_wr_be,
	input  wire [63:0] rom_wr_data,
	output wire        rom_wr_ack,

	// Port 1B: FMC 16-byte (2x64b) ROM cache-line burst read
	input  wire        rom_rd_req,
	input  wire [18:4] rom_line_addr,
	output wire        rom_rd_valid,
	output wire        rom_rd_beat,
	output wire [63:0] rom_rd_data,

	// Port 2: NuBus 8-24 CPU VRAM read/write (1 MB @ DDR3_VRAM_WORD_BASE)
	input  wire        vcpu_req,
	input  wire        vcpu_we,
	input  wire [16:0] vcpu_word_addr,
	input  wire  [7:0] vcpu_be,
	input  wire [63:0] vcpu_wdata,
	output wire        vcpu_ack,
	output wire        vcpu_rvalid,
	output wire [63:0] vcpu_rdata,

	// Port 3: Floppy DDR3 track cache (4 MB @ DDR3_FLP0_WORD_BASE)
	input  wire        flp_req,
	input  wire        flp_we,
	input  wire [18:0] flp_word_addr,    // 64-bit word offset inside 4 MB floppy region
	input  wire  [7:0] flp_be,
	input  wire [63:0] flp_wdata,
	output wire        flp_ack,
	output wire        flp_rvalid,
	output wire [63:0] flp_rdata
);
	typedef enum logic [1:0] {
		ST_IDLE = 2'd0,
		ST_CMD  = 2'd1,
		ST_READ = 2'd2
	} arb_state_t;

	typedef enum logic [2:0] {
		PORT_VSCAN  = 3'd0,
		PORT_ROM_WR = 3'd1,
		PORT_ROM_RD = 3'd2,
		PORT_VCPU   = 3'd3,
		PORT_FLP    = 3'd4
	} arb_port_t;

	arb_state_t        state;
	arb_port_t         active_port;
	logic        [7:0] ddram_burst_r;
	logic       [28:0] ddram_addr_r;
	logic              ddram_rd_r;
	logic       [63:0] ddram_din_r;
	logic        [7:0] ddram_be_r;
	logic              ddram_we_r;

	logic        [3:0] rd_rem;
	logic       [63:0] rd_data_r;
	logic              vscan_rd_valid_r;
	logic              rom_rd_valid_r;
	logic              rom_rd_beat_r;
	logic              rom_beat_idx;
	logic              vcpu_rvalid_r;
	logic              flp_rvalid_r;

	logic              rom_rd_pend;
	logic       [18:4] rom_rd_pend_addr;
	logic              rom_rd_active;

	initial begin
		state            = ST_IDLE;
		active_port      = PORT_VSCAN;
		ddram_burst_r    = 8'd1;
		ddram_addr_r     = 29'h0;
		ddram_rd_r       = 1'b0;
		ddram_din_r      = 64'h0;
		ddram_be_r       = 8'h0;
		ddram_we_r       = 1'b0;
		rd_rem           = 4'd0;
		rd_data_r        = 64'h0;
		vscan_rd_valid_r = 1'b0;
		rom_rd_valid_r   = 1'b0;
		rom_rd_beat_r    = 1'b0;
		rom_beat_idx     = 1'b0;
		vcpu_rvalid_r    = 1'b0;
		flp_rvalid_r     = 1'b0;
		rom_rd_pend      = 1'b0;
		rom_rd_pend_addr = 15'h0;
		rom_rd_active    = 1'b0;
	end

	wire  [3:0] vscan_len_safe = (vscan_burst_len == 4'd0) ? 4'd1 : vscan_burst_len;
	wire        rom_rd_want    = (rom_rd_req || rom_rd_pend) && !rom_rd_active;
	wire [18:4] rom_line_sel   = rom_rd_pend ? rom_rd_pend_addr : rom_line_addr;

	wire arb_idle    = !reset && (state == ST_IDLE);
	wire arb_ready   = arb_idle && !soft_reset;
	wire grant_vscan = arb_ready && vscan_rd_req;
	wire grant_romwr = arb_idle && (!vscan_rd_req || soft_reset) && rom_wr_req;
	wire grant_romrd = arb_ready && !vscan_rd_req && !rom_wr_req && rom_rd_want;
	wire grant_vcpu  = arb_ready && !vscan_rd_req && !rom_wr_req && !rom_rd_want && vcpu_req;
	wire grant_flp   = arb_ready && !vscan_rd_req && !rom_wr_req && !rom_rd_want && !vcpu_req && flp_req;

	assign DDRAM_CLK      = clk_80;
	assign DDRAM_BURSTCNT = ddram_burst_r;
	assign DDRAM_ADDR     = ddram_addr_r;
	assign DDRAM_RD       = ddram_rd_r;
	assign DDRAM_DIN      = ddram_din_r;
	assign DDRAM_BE       = ddram_be_r;
	assign DDRAM_WE       = ddram_we_r;

	assign vscan_rd_ack   = grant_vscan;
	assign vscan_rd_valid = vscan_rd_valid_r;
	assign vscan_rd_data  = rd_data_r;

	assign rom_wr_ack     = grant_romwr;

	assign rom_rd_valid   = rom_rd_valid_r;
	assign rom_rd_beat    = rom_rd_beat_r;
	assign rom_rd_data    = rd_data_r;

	assign vcpu_ack       = grant_vcpu;
	assign vcpu_rvalid    = vcpu_rvalid_r;
	assign vcpu_rdata     = rd_data_r;

	assign flp_ack        = grant_flp;
	assign flp_rvalid     = flp_rvalid_r;
	assign flp_rdata      = rd_data_r;

	always @(posedge clk_80) begin
		if (reset) begin
			state            <= ST_IDLE;
			active_port      <= PORT_VSCAN;
			ddram_burst_r    <= 8'd1;
			ddram_addr_r     <= 29'h0;
			ddram_rd_r       <= 1'b0;
			ddram_din_r      <= 64'h0;
			ddram_be_r       <= 8'h0;
			ddram_we_r       <= 1'b0;
			rd_rem           <= 4'd0;
			rd_data_r        <= 64'h0;
			vscan_rd_valid_r <= 1'b0;
			rom_rd_valid_r   <= 1'b0;
			rom_rd_beat_r    <= 1'b0;
			rom_beat_idx     <= 1'b0;
			vcpu_rvalid_r    <= 1'b0;
			flp_rvalid_r     <= 1'b0;
			rom_rd_pend      <= 1'b0;
			rom_rd_pend_addr <= 15'h0;
			rom_rd_active    <= 1'b0;
		end else begin
			vscan_rd_valid_r <= 1'b0;
			rom_rd_valid_r   <= 1'b0;
			vcpu_rvalid_r    <= 1'b0;
			flp_rvalid_r     <= 1'b0;

			if (soft_reset) begin
				rom_rd_pend <= 1'b0;
				if (state == ST_IDLE)
					rom_rd_active <= 1'b0;
			end else begin
				if (rom_rd_valid_r && rom_rd_beat_r) begin
					rom_rd_active <= 1'b0;
				end

				if (rom_rd_req && !rom_rd_active && !rom_rd_pend && !grant_romrd) begin
					rom_rd_pend      <= 1'b1;
					rom_rd_pend_addr <= rom_line_addr;
				end
			end

			case (state)
				ST_IDLE: begin
					if (grant_vscan) begin
						ddram_addr_r  <= DDR3_VRAM_WORD_BASE + {12'd0, vscan_word_addr};
						ddram_burst_r <= {4'd0, vscan_len_safe};
						ddram_rd_r    <= 1'b1;
						ddram_we_r    <= 1'b0;
						ddram_be_r    <= 8'hFF;
						active_port   <= PORT_VSCAN;
						rd_rem        <= vscan_len_safe;
						state         <= ST_CMD;
					end else if (grant_romwr) begin
						ddram_addr_r  <= DDR3_ROM_WORD_BASE + {13'd0, rom_wr_word_addr};
						ddram_burst_r <= 8'd1;
						ddram_rd_r    <= 1'b0;
						ddram_we_r    <= 1'b1;
						ddram_be_r    <= rom_wr_be;
						ddram_din_r   <= rom_wr_data;
						active_port   <= PORT_ROM_WR;
						rd_rem        <= 4'd0;
						state         <= ST_CMD;
					end else if (grant_romrd) begin
						ddram_addr_r  <= DDR3_ROM_WORD_BASE + {13'd0, rom_line_sel, 1'b0};
						ddram_burst_r <= 8'd2;
						ddram_rd_r    <= 1'b1;
						ddram_we_r    <= 1'b0;
						ddram_be_r    <= 8'hFF;
						rom_rd_pend   <= 1'b0;
						rom_rd_active <= 1'b1;
						rom_beat_idx  <= 1'b0;
						active_port   <= PORT_ROM_RD;
						rd_rem        <= 4'd2;
						state         <= ST_CMD;
					end else if (grant_vcpu) begin
						ddram_addr_r  <= DDR3_VRAM_WORD_BASE + {12'd0, vcpu_word_addr};
						ddram_burst_r <= 8'd1;
						ddram_rd_r    <= ~vcpu_we;
						ddram_we_r    <= vcpu_we;
						ddram_be_r    <= vcpu_we ? vcpu_be : 8'hFF;
						ddram_din_r   <= vcpu_wdata;
						active_port   <= PORT_VCPU;
						rd_rem        <= vcpu_we ? 4'd0 : 4'd1;
						state         <= ST_CMD;
					end else if (grant_flp) begin
						ddram_addr_r  <= DDR3_FLP0_WORD_BASE + {10'd0, flp_word_addr};
						ddram_burst_r <= 8'd1;
						ddram_rd_r    <= ~flp_we;
						ddram_we_r    <= flp_we;
						ddram_be_r    <= flp_we ? flp_be : 8'hFF;
						ddram_din_r   <= flp_wdata;
						active_port   <= PORT_FLP;
						rd_rem        <= flp_we ? 4'd0 : 4'd1;
						state         <= ST_CMD;
					end
				end

				ST_CMD: begin
					if (!DDRAM_BUSY) begin
						ddram_rd_r <= 1'b0;
						ddram_we_r <= 1'b0;
						if (ddram_we_r) begin
							state <= ST_IDLE;
						end else begin
							state <= ST_READ;
						end
					end
				end

				ST_READ: begin
					if (DDRAM_DOUT_READY) begin
						rd_data_r <= DDRAM_DOUT;
						if (!soft_reset) begin
							case (active_port)
								PORT_VSCAN:  vscan_rd_valid_r <= 1'b1;
								PORT_ROM_RD: begin
									rom_rd_valid_r <= 1'b1;
									rom_rd_beat_r  <= rom_beat_idx;
									rom_beat_idx   <= 1'b1;
								end
								PORT_VCPU:   vcpu_rvalid_r <= 1'b1;
								PORT_FLP:    flp_rvalid_r  <= 1'b1;
								default:     ;
							endcase
						end
						rd_rem <= rd_rem - 4'd1;
						if (rd_rem == 4'd1) begin
							if (soft_reset)
								rom_rd_active <= 1'b0;
							state <= ST_IDLE;
						end
					end
				end

				default: state <= ST_IDLE;
			endcase
		end
	end
endmodule
