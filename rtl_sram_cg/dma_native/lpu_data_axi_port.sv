// One hemisphere owns this AXI master. The native channel uses one vector per
// transfer. Externally both geometries use aligned 32-byte INCR bursts.
module lpu_data_axi_port #(
	parameter integer VECTOR_BITS = 256,
	parameter logic [7:0] PORT_ID = 8'd0
) (
	input logic clk_i, rst_ni,
	output logic isolated_o,
	input logic rd_valid_i, output logic rd_ready_o,
	input logic [63:0] rd_addr_i, input logic [7:0] rd_len_i,
	output logic rsp_valid_o, input logic rsp_ready_i,
	output logic [VECTOR_BITS-1:0] rsp_data_o,
	output logic [1:0] rsp_resp_o, output logic rsp_last_o,
	input logic wr_valid_i, output logic wr_ready_o,
	input logic [63:0] wr_addr_i, input logic [7:0] wr_len_i,
	input logic payload_valid_i, output logic payload_ready_o,
	input logic [VECTOR_BITS-1:0] payload_data_i, input logic payload_last_i,
	input logic b_expected_i, output logic completion_o, output logic [1:0] completion_resp_o,

	output logic [63:0] axi_araddr_o,
	output logic [7:0] axi_arid_o,
	output logic [7:0] axi_arlen_o,
	output logic [2:0] axi_arsize_o,
	output logic [1:0] axi_arburst_o,
	output logic axi_arvalid_o,
	input logic axi_arready_i,
	input logic [255:0] axi_rdata_i,
	input logic [7:0] axi_rid_i,
	input logic [1:0] axi_rresp_i,
	input logic axi_rlast_i,
	input logic axi_rvalid_i,
	output logic axi_rready_o,
	output logic [63:0] axi_awaddr_o,
	output logic [7:0] axi_awid_o,
	output logic [7:0] axi_awlen_o,
	output logic [2:0] axi_awsize_o,
	output logic [1:0] axi_awburst_o,
	output logic axi_awvalid_o,
	input logic axi_awready_i,
	output logic [255:0] axi_wdata_o,
	output logic [31:0] axi_wstrb_o,
	output logic axi_wlast_o,
	output logic axi_wvalid_o,
	input logic axi_wready_i,
	input logic [7:0] axi_bid_i,
	input logic [1:0] axi_bresp_i,
	input logic axi_bvalid_i,
	output logic axi_bready_o
);
	localparam bit NARROW = VECTOR_BITS == 128;
	function automatic logic [7:0] physical_len(input logic [7:0] vector_len, input logic upper);
		return NARROW ? 8'(({1'b0,vector_len} + 9'(upper)) >> 1) : vector_len;
	endfunction

	// One read burst per master. Only consume an AXI beat once, even when it
	// contains two 128-bit vectors or the native consumer stalls between them.
	logic read_live_q, beat_valid_q, read_upper_q;
	logic [7:0] physical_left_q, vector_left_q;
	logic [255:0] beat_q;
	logic [1:0] read_resp_q;
	assign axi_araddr_o = {rd_addr_i[63:5],5'd0};
	assign axi_arlen_o = physical_len(rd_len_i,rd_addr_i[4]);
	assign axi_arid_o = PORT_ID;
	assign axi_arsize_o = 3'd5;
	assign axi_arburst_o = 2'b01;
	assign axi_arvalid_o = rd_valid_i && !read_live_q && !isolated_o;
	assign rd_ready_o = axi_arready_i && !read_live_q && !isolated_o;
	wire pop_vector = rsp_valid_o && rsp_ready_i;
	wire release_beat = !NARROW || read_upper_q || vector_left_q == 0;
	assign axi_rready_o = read_live_q && (!beat_valid_q ||
		(pop_vector && release_beat && vector_left_q != 0)) && !isolated_o;
	assign rsp_valid_o = beat_valid_q && !isolated_o;
	assign rsp_last_o = vector_left_q == 0;
	assign rsp_data_o = (NARROW && read_upper_q) ? VECTOR_BITS'(beat_q >> 128) : VECTOR_BITS'(beat_q);
	assign rsp_resp_o = read_resp_q;

	always_ff @(posedge clk_i or negedge rst_ni) begin
		if (!rst_ni) begin
			read_live_q <= 0;
			beat_valid_q <= 0;
			read_upper_q <= 0;
			physical_left_q <= 0;
			vector_left_q <= 0;
		end else begin
			if (axi_arvalid_o && axi_arready_i) begin
				read_live_q <= 1;
				vector_left_q <= rd_len_i;
				physical_left_q <= axi_arlen_o;
				read_upper_q <= NARROW && rd_addr_i[4];
			end
			if (pop_vector) begin
				vector_left_q <= vector_left_q - 1'b1;
				read_upper_q <= !read_upper_q;
				if (release_beat) beat_valid_q <= 0;
				if (vector_left_q == 0) read_live_q <= 0;
			end
			if (axi_rvalid_i && axi_rready_o) begin
				beat_valid_q <= 1;
				beat_q <= axi_rdata_i;
				read_resp_q <= axi_rresp_i;
				physical_left_q <= physical_left_q - 1'b1;
			end
		end
	end

	// AW and W can be accepted in either order. Adjacent narrow vectors share
	// a beat. Leading/trailing 16-byte writes enable only their own byte lanes.
	logic write_live_q, write_upper_q, lower_saved_q, last_vector_q, await_b_q;
	logic [127:0] lower_q;
	assign wr_ready_o = !write_live_q && !isolated_o;
	assign payload_ready_o = write_live_q && !last_vector_q &&
		(!axi_wvalid_o || axi_wready_i) && !isolated_o;
	assign axi_awid_o = PORT_ID;
	assign axi_awsize_o = 3'd5;
	assign axi_awburst_o = 2'b01;
	wire aw_fire = axi_awvalid_o && axi_awready_i;
	wire w_fire = axi_wvalid_o && axi_wready_i;
	assign axi_bready_o = await_b_q && b_expected_i && !isolated_o &&
		(!axi_bvalid_i || axi_bid_i == PORT_ID);
	assign completion_o = axi_bvalid_i && axi_bready_o;
	assign completion_resp_o = axi_bresp_i;
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if (!rst_ni) begin
			write_live_q <= 0;
			write_upper_q <= 0;
			lower_saved_q <= 0;
			last_vector_q <= 0;
			await_b_q <= 0;
			axi_awvalid_o <= 0;
			axi_wvalid_o <= 0;
			axi_wlast_o <= 0;
		end else begin
			if (wr_valid_i && wr_ready_o) begin
				write_live_q <= 1;
				axi_awvalid_o <= 1;
				axi_awaddr_o <= {wr_addr_i[63:5],5'd0};
				axi_awlen_o <= physical_len(wr_len_i,wr_addr_i[4]);
				write_upper_q <= NARROW && wr_addr_i[4];
				lower_saved_q <= 0;
				last_vector_q <= 0;
			end
			if (aw_fire) axi_awvalid_o <= 0;
			if (w_fire) axi_wvalid_o <= 0;
			if (payload_valid_i && payload_ready_o) begin
				write_upper_q <= !write_upper_q;
				last_vector_q <= payload_last_i;
				if (!NARROW || write_upper_q || payload_last_i) begin
					axi_wvalid_o <= 1;
					axi_wlast_o <= payload_last_i;
					axi_wdata_o <= (NARROW && write_upper_q) ?
						{128'(payload_data_i),lower_q} : 256'(payload_data_i);
					axi_wstrb_o <= !NARROW ? '1 : write_upper_q ?
						{16'hffff,{16{lower_saved_q}}} : 32'h0000ffff;
					lower_saved_q <= 0;
				end else begin
					lower_q <= 128'(payload_data_i);
					lower_saved_q <= 1;
				end
			end
			if (write_live_q && last_vector_q && (!axi_awvalid_o || aw_fire) &&
				(!axi_wvalid_o || w_fire)) await_b_q <= 1;
			if (completion_o) begin
				await_b_q <= 0;
				write_live_q <= 0;
			end
		end
	end

	// A wrong ID or burst boundary has no unambiguous descriptor owner.
	// Keep the failing port isolated until reset. Ordinary RRESP/BRESP errors
	// instead reach the descriptor and allow its accepted work to drain.
	wire read_protocol_fault = axi_rvalid_i &&
		(!read_live_q || axi_rid_i != PORT_ID ||
		 (axi_rready_o && (axi_rlast_i != (physical_left_q == 0))));
	wire write_protocol_fault = axi_bvalid_i &&
		(!write_live_q || axi_bid_i != PORT_ID ||
		 !last_vector_q || axi_awvalid_o || axi_wvalid_o);
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if (!rst_ni) isolated_o <= 0;
		else if (read_protocol_fault || write_protocol_fault) isolated_o <= 1;
	end
endmodule
