// Descriptor engine and physical bus master for one fixed MEM hemisphere.
module lpu_data_dma #(
	parameter int W = 256, RT = 128, Q = 384, ROWS = 8192, BANKS = 104,
	parameter bit HEMISPHERE = 0
) (
	input logic clk_i, rst_ni,
	input logic enable_i, cancel_i, valid_i, store_i, indexed_i,
	output logic ready_o, busy_o, isolated_o,
	input logic [63:0] addr_i, index_addr_i,
	input logic [31:0] count_i, stride_i, tag_i, row_limit_i,
	input logic [6:0] bank_i,
	input logic [2:0] lane_i,
	input logic [4:0] stream_i,
	input logic [14:0] row_i, row_stride_i,
	output logic result_valid_o, result_error_o,
	input logic result_ready_i,
	output logic [31:0] result_tag_o,
	output logic mem_req_o, mem_write_o,
	output logic [6:0] mem_bank_o,
	output logic [2:0] mem_lane_o,
	output logic [4:0] mem_stream_o,
	output logic [14:0] mem_row_o,
	output logic [W-1:0] mem_data_o,
	input logic mem_ready_i, mem_ret_i, mem_error_i,
	input logic [W-1:0] mem_data_i,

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
	wire rd_valid, rd_ready, rsp_valid, rsp_ready, rsp_last;
	wire wr_valid, wr_ready, payload_valid, payload_ready, payload_last;
	wire b_expected, completion;
	wire [63:0] rd_addr, wr_addr;
	wire [7:0] rd_len, wr_len;
	wire [W-1:0] rsp_data, payload;
	wire [1:0] rsp_resp, completion_resp;

	lpu_dma_data_channel #(
		.W(W), .RT(RT), .Q(Q), .ROWS(ROWS), .BANKS(BANKS),
		.EXPLICIT_MEM_LAYOUT(1), .WIRE_BEAT_BYTES(32)
	) u_channel (
		.clk_i, .rst_ni, .enable_i, .cancel_i, .isolated_i(isolated_o),
		.desc_valid_i(valid_i), .desc_ready_o(ready_o), .store_i, .hem_i(HEMISPHERE),
		.indexed_i, .index_addr_i, .row_limit_i, .bank_i, .lane_i, .row_i,
		.addr_i, .count_i, .stride_i, .tag_i, .row_stride_i, .fabric_stream_i(stream_i),
		.busy_o, .result_valid_o, .result_ready_i, .result_error_o, .result_tag_o,
		.mem_req(mem_req_o), .mem_ready(mem_ready_i), .mem_write(mem_write_o),
		.mem_hem(), .mem_bank(mem_bank_o), .mem_lane(mem_lane_o), .mem_stream(mem_stream_o),
		.mem_row(mem_row_o), .mem_data(mem_data_o), .mem_q(mem_data_i),
		.mem_ret(mem_ret_i), .mem_err(mem_error_i),
		.arvalid(rd_valid), .arready(rd_ready), .araddr(rd_addr), .arlen(rd_len),
		.rvalid(rsp_valid), .rready(rsp_ready), .rdata(rsp_data), .rresp(rsp_resp),
		.rlast(rsp_last), .r_expected(), .last_expected(), .b_expected,
		.awvalid(wr_valid), .awready(wr_ready), .awaddr(wr_addr), .awlen(wr_len),
		.wvalid(payload_valid), .wready(payload_ready), .wdata(payload), .wlast(payload_last),
		.bvalid(completion), .bresp(completion_resp)
	);

	lpu_data_axi_port #(
		.VECTOR_BITS(W),
		.PORT_ID(8'(HEMISPHERE))
	) u_master (
		.clk_i, .rst_ni, .isolated_o,
		.rd_valid_i(rd_valid), .rd_ready_o(rd_ready), .rd_addr_i(rd_addr), .rd_len_i(rd_len),
		.rsp_valid_o(rsp_valid), .rsp_ready_i(rsp_ready), .rsp_data_o(rsp_data),
		.rsp_resp_o(rsp_resp), .rsp_last_o(rsp_last),
		.wr_valid_i(wr_valid), .wr_ready_o(wr_ready), .wr_addr_i(wr_addr), .wr_len_i(wr_len),
		.payload_valid_i(payload_valid), .payload_ready_o(payload_ready),
		.payload_data_i(payload), .payload_last_i(payload_last),
		.b_expected_i(b_expected), .completion_o(completion), .completion_resp_o(completion_resp),
		.axi_araddr_o,
		.axi_arid_o,
		.axi_arlen_o,
		.axi_arsize_o,
		.axi_arburst_o,
		.axi_arvalid_o,
		.axi_arready_i,
		.axi_rdata_i,
		.axi_rid_i,
		.axi_rresp_i,
		.axi_rlast_i,
		.axi_rvalid_i,
		.axi_rready_o,
		.axi_awaddr_o,
		.axi_awid_o,
		.axi_awlen_o,
		.axi_awsize_o,
		.axi_awburst_o,
		.axi_awvalid_o,
		.axi_awready_i,
		.axi_wdata_o,
		.axi_wstrb_o,
		.axi_wlast_o,
		.axi_wvalid_o,
		.axi_wready_i,
		.axi_bid_i,
		.axi_bresp_i,
		.axi_bvalid_i,
		.axi_bready_o
	);
endmodule
