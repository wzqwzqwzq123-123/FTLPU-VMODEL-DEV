// Data-only use of the authoritative VMODEL burst engine and AXI return
// reorder path. Instruction/program DMA retains its existing external port.
module lpu_data_dma_subsystem #(
	parameter integer ROWS = 8192,
	parameter integer BANKS = 104,
	parameter integer DESCRIPTOR_DEPTH = 4
) (
	input logic clk_i,
	input logic rst_ni,

	// Accept descriptors independently of the exclusive launch window.
	input logic dma_window_i,
	input logic dma_desc_valid_i,
	output logic dma_desc_ready_o,
	input logic dma_desc_store_i,
	input logic dma_desc_hemisphere_i,
	input logic [6:0] dma_desc_bank_i,
	input logic [2:0] dma_desc_lane_i,
	input logic [14:0] dma_desc_row_i,
	input logic [63:0] dma_desc_address_i,
	input logic [31:0] dma_desc_count_i,
	input logic [31:0] dma_desc_stride_i,
	input logic [31:0] dma_desc_tag_i,
	input logic dma_desc_indexed_i,
	input logic [63:0] dma_desc_index_address_i,
	input logic [31:0] dma_desc_index_limit_i,
	output logic dma_busy_o,
	output logic dma_isolated_o,
	output logic dma_result_valid_o,
	input logic dma_result_ready_i,
	output logic dma_result_error_o,
	output logic [31:0] dma_result_tag_o,

	// Dedicated 256-bit DDR AXI manager. ID 0 remains unused.
	output logic [63:0] data_axi_araddr_o,
	output logic [7:0] data_axi_arid_o,
	output logic [7:0] data_axi_arlen_o,
	output logic [2:0] data_axi_arsize_o,
	output logic [1:0] data_axi_arburst_o,
	output logic data_axi_arvalid_o,
	input logic data_axi_arready_i,
	input logic [255:0] data_axi_rdata_i,
	input logic [7:0] data_axi_rid_i,
	input logic [1:0] data_axi_rresp_i,
	input logic data_axi_rlast_i,
	input logic data_axi_rvalid_i,
	output logic data_axi_rready_o,
	output logic [63:0] data_axi_awaddr_o,
	output logic [7:0] data_axi_awid_o,
	output logic [7:0] data_axi_awlen_o,
	output logic [2:0] data_axi_awsize_o,
	output logic [1:0] data_axi_awburst_o,
	output logic data_axi_awvalid_o,
	input logic data_axi_awready_i,
	output logic [255:0] data_axi_wdata_o,
	output logic [31:0] data_axi_wstrb_o,
	output logic data_axi_wvalid_o,
	output logic data_axi_wlast_o,
	input logic data_axi_wready_i,
	input logic [7:0] data_axi_bid_i,
	input logic [1:0] data_axi_bresp_i,
	input logic data_axi_bvalid_i,
	output logic data_axi_bready_o,

	// MEM attachment queues complete vector requests after the DDR fetch.
	output logic dma_reservation_o,
	output logic dma_mem_valid_o,
	input logic dma_mem_ready_i,
	output logic dma_mem_write_o,
	output logic dma_mem_hemisphere_o,
	output logic [6:0] dma_mem_bank_o,
	output logic [4:0] dma_mem_stream_o,
	output logic [14:0] dma_mem_row_o,
	output logic [255:0] dma_mem_data_o,
	input logic dma_mem_response_valid_i,
	input logic dma_mem_response_error_i,
	input logic [255:0] dma_mem_response_data_i
);
	typedef struct packed {
		logic store;
		logic hemisphere;
		logic [6:0] bank;
		logic [2:0] lane;
		logic [14:0] row;
		logic [63:0] address;
		logic [31:0] count;
		logic [31:0] stride;
		logic [31:0] tag;
		logic indexed;
		logic [63:0] index_address;
		logic [31:0] index_limit;
	} descriptor_t;

	localparam integer VECTOR_WIDTH = 256;
	localparam integer RETURN_DEPTH = 128;
	localparam integer REQUEST_CAPACITY = 384;
	descriptor_t descriptor_in, descriptor_head;
	logic fifo_ready, descriptor_valid, descriptor_ready, engine_busy;
	logic arvalid, arready, rvalid, rready, rlast;
	logic awvalid, awready, wvalid, wready, wlast, bvalid;
	logic r_expected, last_expected, b_expected;
	logic [63:0] araddr, awaddr;
	logic [7:0] arlen, awlen;
	logic [255:0] rdata, wdata;
	logic [1:0] rresp, bresp;

	assign descriptor_in = {dma_desc_store_i, dma_desc_hemisphere_i, dma_desc_bank_i,
		dma_desc_lane_i, dma_desc_row_i, dma_desc_address_i, dma_desc_count_i,
		dma_desc_stride_i, dma_desc_tag_i, dma_desc_indexed_i,
		dma_desc_index_address_i, dma_desc_index_limit_i};
	assign dma_desc_ready_o = rst_ni && !dma_isolated_o && fifo_ready;
	assign dma_busy_o = descriptor_valid || engine_busy || dma_result_valid_o;
	// The external window is admission only. Once accepted, complete
	// the descriptor even if the requester withdraws its window.
	assign dma_reservation_o = engine_busy && !dma_isolated_o;

	lpu_fifo #(
		.DATA_WIDTH($bits(descriptor_t)),
		.DEPTH(DESCRIPTOR_DEPTH)
	) u_descriptor_fifo (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(dma_desc_valid_i && !dma_isolated_o),
		.enqueue_ready_o(fifo_ready),
		.enqueue_data_i(descriptor_in),
		.dequeue_valid_o(descriptor_valid),
		.dequeue_ready_i(descriptor_ready),
		.dequeue_data_o(descriptor_head),
		.level_o()
	);

	lpu_dma_data_channel #(
		.W(VECTOR_WIDTH),
		.RT(RETURN_DEPTH),
		.Q(REQUEST_CAPACITY),
		.ROWS(ROWS),
		.BANKS(BANKS)
	) u_data (
		.clk_i,
		.rst_ni,
		.enable_i(dma_window_i),
		.isolated_i(dma_isolated_o),
		.cancel_i(1'b0),
		.desc_valid_i(descriptor_valid),
		.desc_ready_o(descriptor_ready),
		.store_i(descriptor_head.store),
		.hem_i(descriptor_head.hemisphere),
		.bank_i(descriptor_head.bank),
		.lane_i(descriptor_head.lane),
		.row_i(descriptor_head.row),
		.addr_i(descriptor_head.address),
		.count_i(descriptor_head.count),
		.stride_i(descriptor_head.stride),
		.tag_i(descriptor_head.tag),
		.busy_o(engine_busy),
		.result_valid_o(dma_result_valid_o),
		.result_error_o(dma_result_error_o),
		.result_ready_i(dma_result_ready_i),
		.result_tag_o(dma_result_tag_o),
		.mem_req(dma_mem_valid_o),
		.mem_ready(dma_mem_ready_i),
		.mem_write(dma_mem_write_o),
		.mem_hem(dma_mem_hemisphere_o),
		.mem_bank(dma_mem_bank_o),
		.mem_lane(),
		.mem_row(dma_mem_row_o),
		.mem_data(dma_mem_data_o),
		.mem_ret(dma_mem_response_valid_i),
		.mem_err(dma_mem_response_error_i),
		.mem_q(dma_mem_response_data_i),
		.arvalid,
		.arready,
		.araddr,
		.arlen,
		.rvalid,
		.rready,
		.rdata,
		.rresp,
		.rlast,
		.r_expected,
		.last_expected,
		.b_expected,
		.awvalid,
		.awready,
		.awaddr,
		.awlen,
		.wvalid,
		.wready,
		.wdata,
		.wlast,
		.bvalid,
		.bresp,
		.row_stride_i(15'd1),
		.fabric_stream_i(5'd0),
		.mem_stream(dma_mem_stream_o),
		.indexed_i(descriptor_head.indexed),
		.index_addr_i(descriptor_head.index_address),
		.row_limit_i(descriptor_head.index_limit)
	);

	// The instruction side of this upstream bridge is deliberately unused.
	// It remains the sole owner of the AXI response IDs for Data DMA.
	lpu_dma_shared_axi #(
		.W(VECTOR_WIDTH),
		.PW(VECTOR_WIDTH),
		.RT(RETURN_DEPTH),
		.Q(REQUEST_CAPACITY)
	) u_data_axi (
		.clk_i,
		.rst_ni,
		.pv(1'b0),
		.pa(64'd0),
		.pr(),
		.prv(),
		.prr(1'b0),
		.pd(),
		.pe(),
		.dv(arvalid),
		.da(araddr),
		.dl(arlen),
		.dr(arready),
		.drv(rvalid),
		.drr(rready),
		.dd(rdata),
		.de(rresp),
		.dlast(rlast),
		.data_r_expected(r_expected),
		.data_last_expected(last_expected),
		.data_b_expected(b_expected),
		.d_awvalid(awvalid),
		.d_awready(awready),
		.d_awaddr(awaddr),
		.d_awlen(awlen),
		.d_wvalid(wvalid),
		.d_wready(wready),
		.d_wdata(wdata),
		.d_wlast(wlast),
		.d_bvalid(bvalid),
		.d_bresp(bresp),
		.isolated_o(dma_isolated_o),
		.m_axi_araddr_o(data_axi_araddr_o),
		.m_axi_arid_o(data_axi_arid_o),
		.m_axi_arlen_o(data_axi_arlen_o),
		.m_axi_arsize_o(data_axi_arsize_o),
		.m_axi_arburst_o(data_axi_arburst_o),
		.m_axi_arvalid_o(data_axi_arvalid_o),
		.m_axi_arready_i(data_axi_arready_i),
		.m_axi_rdata_i(data_axi_rdata_i),
		.m_axi_rid_i(data_axi_rid_i),
		.m_axi_rresp_i(data_axi_rresp_i),
		.m_axi_rlast_i(data_axi_rlast_i),
		.m_axi_rvalid_i(data_axi_rvalid_i),
		.m_axi_rready_o(data_axi_rready_o),
		.m_axi_awaddr_o(data_axi_awaddr_o),
		.m_axi_awid_o(data_axi_awid_o),
		.m_axi_awlen_o(data_axi_awlen_o),
		.m_axi_awsize_o(data_axi_awsize_o),
		.m_axi_awburst_o(data_axi_awburst_o),
		.m_axi_awvalid_o(data_axi_awvalid_o),
		.m_axi_awready_i(data_axi_awready_i),
		.m_axi_wdata_o(data_axi_wdata_o),
		.m_axi_wstrb_o(data_axi_wstrb_o),
		.m_axi_wvalid_o(data_axi_wvalid_o),
		.m_axi_wlast_o(data_axi_wlast_o),
		.m_axi_wready_i(data_axi_wready_i),
		.m_axi_bid_i(data_axi_bid_i),
		.m_axi_bresp_i(data_axi_bresp_i),
		.m_axi_bvalid_i(data_axi_bvalid_i),
		.m_axi_bready_o(data_axi_bready_o)
	);
endmodule
