module lpu_top #(
	parameter integer MEM_DEPTH_ROWS = lpu_pkg::SRAM_DEPTH_ROWS,
	parameter integer ACTIVE_MEM_COLUMNS = 52,
	parameter integer MXM_ACCUMULATOR_BLOCK_COUNT = lpu_pkg::MXM_ACCUMULATOR_BLOCK_COUNT,
	parameter bit USE_SRAM_MACRO = 1'b0,
	parameter bit USE_NATIVE_MEM = 1'b1,
	parameter logic [lpu_pkg::MEM_BANK_COUNT-1:0] SXM_MEM_BANK_MASK = '0,
	parameter integer PROGRAM_COMMAND_DEPTH = 32,
	parameter integer PROGRAM_DMA_DATA_WIDTH = 256,
	parameter integer PROGRAM_MEM_IMEM_DEPTH = 131072,
	parameter integer PROGRAM_MXM_IMEM_DEPTH = 65536,
	parameter integer PROGRAM_VXM_IMEM_DEPTH = 256,
	parameter integer PROGRAM_SXM_IMEM_DEPTH = 2048,
	parameter integer PROGRAM_ACTIVE_CONTEXTS = 4,
	parameter bit ENABLE_QCTL = 1'b0,
	parameter integer QCTL_QUEUE_COUNT = 228,
	parameter integer PROGRAM_COMMAND_ADDRESS_WIDTH = PROGRAM_COMMAND_DEPTH <= 1 ? 1 : $clog2(PROGRAM_COMMAND_DEPTH),
	parameter bit ENABLE_DATA_DMA = 1'b0,
	parameter integer DATA_DMA_DESCRIPTOR_DEPTH = 4,
	parameter integer DATA_DMA_MEM_QUEUE_DEPTH = 2
) (
	input logic clk_i,
	input logic rst_ni,

	// Program Loader owns image descriptors and response reassembly after the external DMA.
	input logic program_reset_i,
	input logic program_cmd_write_valid_i,
	output logic program_cmd_write_ready_o,
	input logic [PROGRAM_COMMAND_ADDRESS_WIDTH-1:0] program_cmd_write_address_i,
	input logic [2:0] program_cmd_write_opcode_i,
	input logic [63:0] program_cmd_write_source_address_i,
	input logic [31:0] program_cmd_write_byte_count_i,
	input logic [lpu_program_load_pkg::PROGRAM_DESTINATION_WIDTH-1:0]
		program_cmd_write_destination_i,
	input logic [1:0] program_cmd_write_format_i,
	input logic [1:0] program_cmd_write_encoding_mode_i,
	input logic [16:0] program_cmd_write_imem_base_address_i,
	input logic program_cmd_write_image_first_i,
	input logic program_cmd_write_image_last_i,
	input logic [15:0] program_cmd_write_expected_word_count_i,
	input logic [PROGRAM_COMMAND_ADDRESS_WIDTH-1:0] program_cmd_write_jump_address_i,

	// Host request to execute the load command sequence.
	input logic program_load_start_valid_i,
	output logic program_load_start_ready_o,
	input logic [PROGRAM_COMMAND_ADDRESS_WIDTH:0] program_load_start_command_count_i,

	// External instruction byte read requests.
	output logic program_ddr_read_req_valid_o,
	input logic program_ddr_read_req_ready_i,
	output logic [63:0] program_ddr_read_req_address_o,
	output logic [31:0] program_ddr_read_req_length_o,
	output logic [7:0] program_ddr_read_req_id_o,

	// External instruction byte responses.
	input logic program_ddr_read_rsp_valid_i,
	output logic program_ddr_read_rsp_ready_o,
	input logic [PROGRAM_DMA_DATA_WIDTH-1:0] program_ddr_read_rsp_data_i,
	input logic [PROGRAM_DMA_DATA_WIDTH/8-1:0] program_ddr_read_rsp_keep_i,
	input logic program_ddr_read_rsp_last_i,
	input logic [7:0] program_ddr_read_rsp_id_i,
	input logic program_ddr_read_rsp_error_i,

	// Program execution start and readiness dependencies.
	input logic program_start_request_i,
	input logic program_dependencies_ready_i,
	output logic program_start_ack_o,

	// Program load and execution lifecycle, faults and Schedule Cycle.
	output logic program_load_complete_o,
	output logic program_ready_o,
	output logic program_running_o,
	output logic program_done_o,
	output logic program_fault_o,
	output logic [5:0] program_fault_code_o,
	output logic [31:0] program_schedule_cycle_o,

	// Shared QCTL storage serves one Queue-local Controller per supported MEM/MXM stream.
	input logic qctl_load_mode_i,

	// QCTL partition configuration: queue, logical base, count and program generation.
	input logic qctl_partition_valid_i,
	output logic qctl_partition_ready_o,
	input logic [$clog2(QCTL_QUEUE_COUNT)-1:0] qctl_partition_queue_i,
	input logic [8:0] qctl_partition_base_i,
	input logic [4:0] qctl_partition_count_i,
	input logic [63:0] qctl_partition_generation_i,

	// QCTL records written by logical pool address.
	input logic qctl_load_valid_i,
	output logic qctl_load_ready_o,
	input logic [8:0] qctl_load_address_i,
	input logic [95:0] qctl_load_data_i,

	// QCTL barrier participant mask.
	input logic [QCTL_QUEUE_COUNT-1:0] qctl_sync_participant_mask_i,

	// QCTL event input with a shared tag and target queue mask.
	input logic qctl_event_valid_i,
	output logic qctl_event_ready_o,
	input logic [31:0] qctl_event_tag_i,
	input logic [QCTL_QUEUE_COUNT-1:0] qctl_event_target_mask_i,
	output logic qctl_event_backpressure_o,

	// QCTL MEM packet retirement request and acknowledgement.
	output logic [QCTL_QUEUE_COUNT-1:0] qctl_mem_packet_valid_o,
	output logic [QCTL_QUEUE_COUNT*32-1:0] qctl_mem_packet_ordinal_o,
	input logic [QCTL_QUEUE_COUNT-1:0] qctl_mem_packet_retired_i,

	// QCTL active queues, wait state and aggregate completion/fault status.
	output logic [QCTL_QUEUE_COUNT-1:0] qctl_queue_active_o,
	output logic [QCTL_QUEUE_COUNT-1:0] qctl_wait_event_blocked_o,
	output logic [QCTL_QUEUE_COUNT-1:0] qctl_primed_o,
	output logic [QCTL_QUEUE_COUNT-1:0] qctl_done_o,
	output logic qctl_fault_o,
	output logic [7:0] qctl_fault_code_o,

	// Eastbound MEM-boundary Streams, grouped by Hemisphere.
	input logic [2*4*32-1:0] mem_east_edge_valid_i,
	input logic [2*4*32*64-1:0] mem_east_edge_data_i,
	output logic [2*4*32-1:0] mem_east_edge_valid_o,
	output logic [2*4*32*64-1:0] mem_east_edge_data_o,

	// Westbound MEM-boundary Streams, grouped by Hemisphere.
	input logic [2*4*32-1:0] mem_west_edge_valid_i,
	input logic [2*4*32*64-1:0] mem_west_edge_data_i,
	output logic [2*4*32-1:0] mem_west_edge_valid_o,
	output logic [2*4*32*64-1:0] mem_west_edge_data_o,

	// FU faults, Stream conflict and physical cycle status.
	output logic [lpu_pkg::MEM_BANK_COUNT-1:0] mem_fault_o,
	output logic [1:0] mxm_fault_o,
	// Dedicated MEM issue vectors use global Bank Queue ID as the index.
	output logic [lpu_pkg::MEM_BANK_COUNT-1:0] sxm_mem_issue_valid_o,
	output logic [lpu_pkg::MEM_BANK_COUNT*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] sxm_mem_issue_instruction_o,
	output logic [lpu_pkg::MEM_BANK_COUNT*32-1:0] sxm_mem_issue_cycle_o,
	input logic [lpu_pkg::MEM_BANK_COUNT-1:0] sxm_mem_issue_ready_i,
	input logic [1:0] sxm_mem_execution_busy_i,

	// CModel SXM execution boundary. For each Hemisphere, bit 0 is T and bit 1 is P.
	output logic [3:0] sxm_tp_issue_valid_o,
	// Reserved compatibility input. Native T/P now returns Ready inside the FU cluster.
	input logic [3:0] sxm_tp_issue_ready_i,
	output logic [59:0] sxm_tp_issue_operand_o,
	output logic [3:0] sxm_tp_issue_fifo_transpose_o,
	output logic [127:0] sxm_tp_issue_cycle_o,
	// Reserved compatibility input. The native executor owns the internal drain status.
	input logic [1:0] sxm_tp_execution_busy_i,
	output logic [1:0] sxm_fault_o,
	output logic vxm_fault_o,
	output logic [1:0] stream_conflict_o,
	output logic [63:0] cycle_o,

	// Data DMA descriptors and exclusive launch window, independent of Program Load.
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

	// Dedicated 256-bit data DDR AXI manager.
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
	output logic data_axi_bready_o
);
	localparam integer MEM_BANK_COUNT = lpu_pkg::MEM_BANK_COUNT;
	localparam integer PROGRAM_RELAY_PORT_COUNT = lpu_program_load_pkg::PROGRAM_RELAY_PORT_COUNT;
	localparam integer PROGRAM_LOAD_CONTROL_WIDTH = lpu_program_load_pkg::PROGRAM_LOAD_CONTROL_WIDTH;
	localparam integer PROGRAM_DESTINATION_WIDTH = lpu_program_load_pkg::PROGRAM_DESTINATION_WIDTH;

	logic [MEM_BANK_COUNT-1:0] local_mem_issue_valid;
	logic [MEM_BANK_COUNT*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] local_mem_issue_instruction;
	logic [MEM_BANK_COUNT*32-1:0] local_mem_issue_cycle;
	logic [3:0] local_mxm_load_issue_valid;
	logic [4*lpu_mxm_isa_pkg::LOAD_INSTRUCTION_BITS-1:0] local_mxm_load_issue_instruction;
	logic [4*32-1:0] local_mxm_load_issue_cycle;
	logic [3:0] local_mxm_dequant_issue_valid;
	logic [4*lpu_mxm_isa_pkg::DEQUANT_INSTRUCTION_BITS-1:0] local_mxm_dequant_issue_instruction;
	logic [4*32-1:0] local_mxm_dequant_issue_cycle;
	logic [3:0] local_mxm_compute_issue_valid;
	logic [4*lpu_mxm_isa_pkg::COMPUTE_INSTRUCTION_BITS-1:0] local_mxm_compute_issue_instruction;
	logic [4*32-1:0] local_mxm_compute_issue_cycle;
	logic [3:0] local_mxm_param_load_issue_valid;
	logic [4*lpu_mxm_isa_pkg::PARAM_LOAD_INSTRUCTION_BITS-1:0] local_mxm_param_load_issue_instruction;
	logic [4*32-1:0] local_mxm_param_load_issue_cycle;
	logic [3:0] local_mxm_backend_issue_valid;
	logic [4*lpu_mxm_backend_isa_pkg::BACKEND_INSTRUCTION_BITS-1:0] local_mxm_backend_issue_instruction;
	logic [4*32-1:0] local_mxm_backend_issue_cycle;
	logic load_distribute_valid;
	logic load_distribute_ready;
	logic [lpu_program_load_pkg::PROGRAM_LOAD_CONTROL_WIDTH-1:0] load_distribute_control;
	logic [127:0] load_distribute_data;
	logic [3:0] load_distribute_strb;
	logic [1:0] load_distribute_scope;
	logic [PROGRAM_DESTINATION_WIDTH-1:0] load_distribute_destination;
	logic [16:0] load_distribute_imem_address;
	logic load_distribute_last;
	logic load_distribute_idle;
	logic load_distribute_fault;
	logic [5:0] load_distribute_fault_code;
	logic [PROGRAM_RELAY_PORT_COUNT-1:0] mem_program_valid;
	logic [PROGRAM_RELAY_PORT_COUNT-1:0] mem_program_ready;
	logic [PROGRAM_RELAY_PORT_COUNT*PROGRAM_LOAD_CONTROL_WIDTH-1:0] mem_program_control;
	logic [PROGRAM_RELAY_PORT_COUNT*PROGRAM_DESTINATION_WIDTH-1:0] mem_program_destination;
	logic [PROGRAM_RELAY_PORT_COUNT*17-1:0] mem_program_imem_address;
	logic [PROGRAM_RELAY_PORT_COUNT*128-1:0] mem_program_data;
	logic [PROGRAM_RELAY_PORT_COUNT*4-1:0] mem_program_strb;
	logic [PROGRAM_RELAY_PORT_COUNT-1:0] mem_program_last;
	logic [PROGRAM_RELAY_PORT_COUNT-1:0] mem_program_error;
	logic [3:0] mxm_program_valid;
	logic [3:0] mxm_program_ready;
	logic [3:0] mxm_program_error;
	logic [1:0] sxm_program_valid;
	logic [1:0] sxm_program_ready;
	logic [1:0] sxm_program_error;
	logic [2*PROGRAM_LOAD_CONTROL_WIDTH-1:0] outer_program_control;
	logic [2*PROGRAM_DESTINATION_WIDTH-1:0] outer_program_destination;
	logic [33:0] outer_program_address;
	logic [255:0] outer_program_data;
	logic [7:0] outer_program_strb;
	logic [1:0] outer_program_last;
	logic vxm_program_valid;
	logic vxm_program_ready;
	logic vxm_program_error;
	logic [PROGRAM_LOAD_CONTROL_WIDTH-1:0] vxm_program_control;
	logic [PROGRAM_DESTINATION_WIDTH-1:0] vxm_program_destination;
	logic [16:0] vxm_program_address;
	logic [127:0] vxm_program_data;
	logic [3:0] vxm_program_strb;
	logic vxm_program_last;
	logic fu_cluster_program_start;
	logic fu_cluster_program_start_ready;
	logic fu_cluster_started;
	logic fu_cluster_frontends_ready;
	logic fu_cluster_frontends_idle;
	logic fu_cluster_fault;
	logic [5:0] fu_cluster_fault_code;
	logic [31:0] fu_cluster_schedule_cycle;

	assign cycle_o = {32'd0, fu_cluster_schedule_cycle};
	assign sxm_mem_issue_valid_o = local_mem_issue_valid & SXM_MEM_BANK_MASK;
	assign sxm_mem_issue_instruction_o = local_mem_issue_instruction;
	assign sxm_mem_issue_cycle_o = local_mem_issue_cycle;

	// Program Load owns DMA response buffering, Word reassembly and Program records.
	lpu_program_load_system #(
		.COMMAND_DEPTH(PROGRAM_COMMAND_DEPTH), .DMA_DATA_WIDTH(PROGRAM_DMA_DATA_WIDTH),
		.MEM_IMEM_DEPTH(PROGRAM_MEM_IMEM_DEPTH), .MXM_IMEM_DEPTH(PROGRAM_MXM_IMEM_DEPTH),
		.VXM_IMEM_DEPTH(PROGRAM_VXM_IMEM_DEPTH), .SXM_IMEM_DEPTH(PROGRAM_SXM_IMEM_DEPTH),
		.SXM_MEM_BANK_MASK(SXM_MEM_BANK_MASK),
		.COMMAND_ADDRESS_WIDTH(PROGRAM_COMMAND_ADDRESS_WIDTH)
	) u_program_load_system (
		.clk_i, .rst_ni, .program_reset_i,
		.program_cmd_write_valid_i(program_cmd_write_valid_i), .program_cmd_write_ready_o(program_cmd_write_ready_o),
		.program_cmd_write_address_i(program_cmd_write_address_i), .program_cmd_write_opcode_i(program_cmd_write_opcode_i),
		.program_cmd_write_source_address_i(program_cmd_write_source_address_i), .program_cmd_write_byte_count_i(program_cmd_write_byte_count_i),
		.program_cmd_write_destination_i(program_cmd_write_destination_i),
		.program_cmd_write_format_i(program_cmd_write_format_i), .program_cmd_write_encoding_mode_i(program_cmd_write_encoding_mode_i),
		.program_cmd_write_imem_base_address_i(program_cmd_write_imem_base_address_i), .program_cmd_write_image_first_i(program_cmd_write_image_first_i),
		.program_cmd_write_image_last_i(program_cmd_write_image_last_i), .program_cmd_write_expected_word_count_i(program_cmd_write_expected_word_count_i),
		.program_cmd_write_jump_address_i(program_cmd_write_jump_address_i),
		.program_load_start_valid_i(program_load_start_valid_i), .program_load_start_ready_o(program_load_start_ready_o),
		.program_load_start_command_count_i(program_load_start_command_count_i), .ddr_read_req_valid_o(program_ddr_read_req_valid_o),
		.ddr_read_req_ready_i(program_ddr_read_req_ready_i), .ddr_read_req_address_o(program_ddr_read_req_address_o),
		.ddr_read_req_length_o(program_ddr_read_req_length_o), .ddr_read_req_id_o(program_ddr_read_req_id_o),
		.ddr_read_rsp_valid_i(program_ddr_read_rsp_valid_i), .ddr_read_rsp_ready_o(program_ddr_read_rsp_ready_o),
		.ddr_read_rsp_data_i(program_ddr_read_rsp_data_i), .ddr_read_rsp_keep_i(program_ddr_read_rsp_keep_i),
		.ddr_read_rsp_last_i(program_ddr_read_rsp_last_i), .ddr_read_rsp_id_i(program_ddr_read_rsp_id_i), .ddr_read_rsp_error_i(program_ddr_read_rsp_error_i),
		.program_start_request_i, .dependencies_ready_i(program_dependencies_ready_i), .program_start_ack_o,
		.program_load_complete_o, .program_ready_o, .program_running_o, .program_done_o,
		.program_fault_o, .program_fault_code_o, .schedule_cycle_o(program_schedule_cycle_o),
		.load_distribute_valid_o(load_distribute_valid), .load_distribute_ready_i(load_distribute_ready),
		.load_distribute_control_o(load_distribute_control), .load_distribute_data_o(load_distribute_data),
		.load_distribute_strb_o(load_distribute_strb), .load_distribute_scope_o(load_distribute_scope),
		.load_distribute_destination_o(load_distribute_destination),
		.load_distribute_imem_address_o(load_distribute_imem_address),
		.load_distribute_last_o(load_distribute_last), .load_distribute_idle_i(load_distribute_idle),
		.load_distribute_fault_i(load_distribute_fault),
		.load_distribute_fault_code_i(load_distribute_fault_code),
		.fu_cluster_program_start_o(fu_cluster_program_start), .fu_cluster_program_start_ready_i(fu_cluster_program_start_ready),
		.fu_cluster_started_i(fu_cluster_started), .fu_cluster_frontends_ready_i(fu_cluster_frontends_ready),
		.fu_cluster_frontends_idle_i(fu_cluster_frontends_idle), .fu_cluster_fault_i(fu_cluster_fault),
		.fu_cluster_fault_code_i(fu_cluster_fault_code), .fu_cluster_schedule_cycle_i(fu_cluster_schedule_cycle)
	);

	// Program Distribution owns destination decode, both Relay chains and FU-local routing.
	lpu_program_distribute_system u_program_distribute_system (
		.clk_i,
		.rst_ni,
		.program_reset_i,
		.load_distribute_valid_i(load_distribute_valid),
		.load_distribute_ready_o(load_distribute_ready),
		.load_distribute_control_i(load_distribute_control),
		.load_distribute_data_i(load_distribute_data),
		.load_distribute_strb_i(load_distribute_strb),
		.load_distribute_scope_i(load_distribute_scope),
		.load_distribute_destination_i(load_distribute_destination),
		.load_distribute_imem_address_i(load_distribute_imem_address),
		.load_distribute_last_i(load_distribute_last),
		.mem_program_valid_o(mem_program_valid),
		.mem_program_ready_i(mem_program_ready),
		.mem_program_control_o(mem_program_control),
		.mem_program_destination_o(mem_program_destination),
		.mem_program_imem_address_o(mem_program_imem_address),
		.mem_program_data_o(mem_program_data),
		.mem_program_strb_o(mem_program_strb),
		.mem_program_last_o(mem_program_last),
		.mem_program_error_i(mem_program_error),
		.mxm_program_valid_o(mxm_program_valid),
		.mxm_program_ready_i(mxm_program_ready),
		.mxm_program_error_i(mxm_program_error),
		.sxm_program_valid_o(sxm_program_valid),
		.sxm_program_ready_i(sxm_program_ready),
		.sxm_program_error_i(sxm_program_error),
		.outer_program_control_o(outer_program_control),
		.outer_program_destination_o(outer_program_destination),
		.outer_program_address_o(outer_program_address),
		.outer_program_data_o(outer_program_data),
		.outer_program_strb_o(outer_program_strb),
		.outer_program_last_o(outer_program_last),
		.vxm_program_valid_o(vxm_program_valid),
		.vxm_program_ready_i(vxm_program_ready),
		.vxm_program_error_i(vxm_program_error),
		.vxm_program_control_o(vxm_program_control),
		.vxm_program_destination_o(vxm_program_destination),
		.vxm_program_address_o(vxm_program_address),
		.vxm_program_data_o(vxm_program_data),
		.vxm_program_strb_o(vxm_program_strb),
		.vxm_program_last_o(vxm_program_last),
		.idle_o(load_distribute_idle),
		.fault_o(load_distribute_fault),
		.fault_code_o(load_distribute_fault_code)
	);

	logic dma_mem_valid;
	logic dma_mem_ready;
	logic dma_mem_write;
	logic dma_mem_hemisphere;
	logic [6:0] dma_mem_bank;
	logic [4:0] dma_mem_stream;
	logic [14:0] dma_mem_row;
	logic [255:0] dma_mem_data;
	logic dma_mem_response_valid;
	logic dma_mem_response_error;
	logic [255:0] dma_mem_response_data;
	logic dma_reservation;

	// DMA may queue work during a program, but descriptors launch only in
	// an exclusive window. An active descriptor holds off a new START.
	generate
		if(ENABLE_DATA_DMA && USE_NATIVE_MEM)begin : gen_data_dma
			lpu_data_dma_subsystem #(
				.ROWS(MEM_DEPTH_ROWS),
				.BANKS(2*ACTIVE_MEM_COLUMNS),
				.DESCRIPTOR_DEPTH(DATA_DMA_DESCRIPTOR_DEPTH)
			) u_data_dma (
				.clk_i,
				.rst_ni,
				.dma_window_i(dma_window_i && !fu_cluster_started && !fu_cluster_program_start && !program_reset_i),
				.dma_desc_valid_i,
				.dma_desc_ready_o,
				.dma_desc_store_i,
				.dma_desc_hemisphere_i,
				.dma_desc_bank_i,
				.dma_desc_lane_i,
				.dma_desc_row_i,
				.dma_desc_address_i,
				.dma_desc_count_i,
				.dma_desc_stride_i,
				.dma_desc_tag_i,
				.dma_desc_indexed_i,
				.dma_desc_index_address_i,
				.dma_desc_index_limit_i,
				.dma_busy_o,
				.dma_isolated_o,
				.dma_result_valid_o,
				.dma_result_ready_i,
				.dma_result_error_o,
				.dma_result_tag_o,
				.data_axi_araddr_o,
				.data_axi_arid_o,
				.data_axi_arlen_o,
				.data_axi_arsize_o,
				.data_axi_arburst_o,
				.data_axi_arvalid_o,
				.data_axi_arready_i,
				.data_axi_rdata_i,
				.data_axi_rid_i,
				.data_axi_rresp_i,
				.data_axi_rlast_i,
				.data_axi_rvalid_i,
				.data_axi_rready_o,
				.data_axi_awaddr_o,
				.data_axi_awid_o,
				.data_axi_awlen_o,
				.data_axi_awsize_o,
				.data_axi_awburst_o,
				.data_axi_awvalid_o,
				.data_axi_awready_i,
				.data_axi_wdata_o,
				.data_axi_wstrb_o,
				.data_axi_wvalid_o,
				.data_axi_wlast_o,
				.data_axi_wready_i,
				.data_axi_bid_i,
				.data_axi_bresp_i,
				.data_axi_bvalid_i,
				.data_axi_bready_o,
				.dma_reservation_o(dma_reservation),
				.dma_mem_valid_o(dma_mem_valid),
				.dma_mem_ready_i(dma_mem_ready),
				.dma_mem_write_o(dma_mem_write),
				.dma_mem_hemisphere_o(dma_mem_hemisphere),
				.dma_mem_bank_o(dma_mem_bank),
				.dma_mem_stream_o(dma_mem_stream),
				.dma_mem_row_o(dma_mem_row),
				.dma_mem_data_o(dma_mem_data),
				.dma_mem_response_valid_i(dma_mem_response_valid),
				.dma_mem_response_error_i(dma_mem_response_error),
				.dma_mem_response_data_i(dma_mem_response_data)
			);
		end
		else begin : gen_no_data_dma
			assign dma_desc_ready_o = '0;
			assign dma_busy_o = '0;
			assign dma_isolated_o = '0;
			assign dma_result_valid_o = '0;
			assign dma_result_error_o = '0;
			assign dma_result_tag_o = '0;
			assign data_axi_araddr_o = '0;
			assign data_axi_arid_o = '0;
			assign data_axi_arlen_o = '0;
			assign data_axi_arsize_o = '0;
			assign data_axi_arburst_o = '0;
			assign data_axi_arvalid_o = '0;
			assign data_axi_rready_o = '0;
			assign data_axi_awaddr_o = '0;
			assign data_axi_awid_o = '0;
			assign data_axi_awlen_o = '0;
			assign data_axi_awsize_o = '0;
			assign data_axi_awburst_o = '0;
			assign data_axi_awvalid_o = '0;
			assign data_axi_wdata_o = '0;
			assign data_axi_wstrb_o = '0;
			assign data_axi_wvalid_o = '0;
			assign data_axi_wlast_o = '0;
			assign data_axi_bready_o = '0;
			assign dma_reservation = 1'b0;
			assign dma_mem_valid = '0;
			assign dma_mem_write = '0;
			assign dma_mem_hemisphere = '0;
			assign dma_mem_bank = '0;
			assign dma_mem_stream = '0;
			assign dma_mem_row = '0;
			assign dma_mem_data = '0;
		end
	endgenerate

	// FU Cluster owns QCTL, Schedule Cycle and all FU-local instruction Frontends.
	lpu_fu_subsystem_cluster #(
		.MEM_IMEM_DEPTH(PROGRAM_MEM_IMEM_DEPTH), .MXM_IMEM_DEPTH(PROGRAM_MXM_IMEM_DEPTH),
		.VXM_IMEM_DEPTH(PROGRAM_VXM_IMEM_DEPTH), .SXM_IMEM_DEPTH(PROGRAM_SXM_IMEM_DEPTH),
		.ACTIVE_CONTEXTS(PROGRAM_ACTIVE_CONTEXTS), .MEM_DEPTH_ROWS(MEM_DEPTH_ROWS),
		.ACTIVE_MEM_COLUMNS(ACTIVE_MEM_COLUMNS), .MXM_ACCUMULATOR_BLOCK_COUNT(MXM_ACCUMULATOR_BLOCK_COUNT),
		.USE_SRAM_MACRO(USE_SRAM_MACRO), .USE_NATIVE_MEM(USE_NATIVE_MEM),
		.ENABLE_QCTL(ENABLE_QCTL),
		.SXM_MEM_BANK_MASK(SXM_MEM_BANK_MASK),
		.QCTL_QUEUE_COUNT(QCTL_QUEUE_COUNT),
		.ENABLE_DATA_DMA(ENABLE_DATA_DMA),
		.DATA_DMA_MEM_QUEUE_DEPTH(DATA_DMA_MEM_QUEUE_DEPTH)
	) u_fu_subsystems (
		.clk_i, .rst_ni, .program_reset_i,
		.mem_program_valid_i(mem_program_valid), .mem_program_ready_o(mem_program_ready),
		.mem_program_control_i(mem_program_control),
		.mem_program_destination_i(mem_program_destination),
		.mem_program_imem_address_i(mem_program_imem_address), .mem_program_data_i(mem_program_data),
		.mem_program_strb_i(mem_program_strb), .mem_program_last_i(mem_program_last),
		.mem_program_error_o(mem_program_error),
		.mxm_program_valid_i(mxm_program_valid), .mxm_program_ready_o(mxm_program_ready),
		.mxm_program_error_o(mxm_program_error),
		.sxm_program_valid_i(sxm_program_valid), .sxm_program_ready_o(sxm_program_ready),
		.sxm_program_error_o(sxm_program_error),
		.outer_program_control_i(outer_program_control),
		.outer_program_destination_i(outer_program_destination),
		.outer_program_address_i(outer_program_address), .outer_program_data_i(outer_program_data),
		.outer_program_strb_i(outer_program_strb), .outer_program_last_i(outer_program_last),
		.vxm_program_valid_i(vxm_program_valid), .vxm_program_ready_o(vxm_program_ready),
		.vxm_program_error_o(vxm_program_error), .vxm_program_control_i(vxm_program_control),
		.vxm_program_destination_i(vxm_program_destination),
		.vxm_program_address_i(vxm_program_address), .vxm_program_data_i(vxm_program_data),
		.vxm_program_strb_i(vxm_program_strb), .vxm_program_last_i(vxm_program_last),
		.program_start_i(fu_cluster_program_start), .program_start_ready_o(fu_cluster_program_start_ready),
		.started_o(fu_cluster_started), .all_frontends_ready_o(fu_cluster_frontends_ready),
		.all_frontends_idle_o(fu_cluster_frontends_idle), .schedule_cycle_o(fu_cluster_schedule_cycle),
		.frontend_fault_o(fu_cluster_fault), .frontend_fault_code_o(fu_cluster_fault_code),
		.qctl_load_mode_i, .qctl_partition_valid_i, .qctl_partition_ready_o, .qctl_partition_queue_i,
		.qctl_partition_base_i, .qctl_partition_count_i, .qctl_partition_generation_i,
		.qctl_load_valid_i, .qctl_load_ready_o, .qctl_load_address_i, .qctl_load_data_i,
		.qctl_sync_participant_mask_i, .qctl_event_valid_i, .qctl_event_ready_o, .qctl_event_tag_i,
		.qctl_event_target_mask_i, .qctl_event_backpressure_o,
		.qctl_mem_packet_valid_o, .qctl_mem_packet_ordinal_o,
		.qctl_mem_packet_retired_i, .qctl_queue_active_o, .qctl_wait_event_blocked_o,
		.qctl_primed_o, .qctl_done_o, .qctl_fault_o, .qctl_fault_code_o,
		.local_mem_issue_valid_o(local_mem_issue_valid), .local_mem_issue_instruction_o(local_mem_issue_instruction),
		.local_mem_issue_cycle_o(local_mem_issue_cycle), .local_mxm_load_issue_valid_o(local_mxm_load_issue_valid),
		.local_mxm_load_issue_instruction_o(local_mxm_load_issue_instruction), .local_mxm_load_issue_cycle_o(local_mxm_load_issue_cycle),
		.local_mxm_dequant_issue_valid_o(local_mxm_dequant_issue_valid), .local_mxm_dequant_issue_instruction_o(local_mxm_dequant_issue_instruction),
		.local_mxm_dequant_issue_cycle_o(local_mxm_dequant_issue_cycle), .local_mxm_compute_issue_valid_o(local_mxm_compute_issue_valid),
		.local_mxm_compute_issue_instruction_o(local_mxm_compute_issue_instruction), .local_mxm_compute_issue_cycle_o(local_mxm_compute_issue_cycle),
		.local_mxm_param_load_issue_valid_o(local_mxm_param_load_issue_valid),
		.local_mxm_param_load_issue_instruction_o(local_mxm_param_load_issue_instruction),
		.local_mxm_param_load_issue_cycle_o(local_mxm_param_load_issue_cycle),
		.local_mxm_backend_issue_valid_o(local_mxm_backend_issue_valid),
		.local_mxm_backend_issue_instruction_o(local_mxm_backend_issue_instruction),
		.local_mxm_backend_issue_cycle_o(local_mxm_backend_issue_cycle),
		.mem_east_edge_valid_i, .mem_east_edge_data_i,
		.mem_east_edge_valid_o, .mem_east_edge_data_o, .mem_west_edge_valid_i, .mem_west_edge_data_i,
		.mem_west_edge_valid_o, .mem_west_edge_data_o, .mem_fault_o, .mxm_fault_o, .sxm_fault_o,
		.sxm_tp_issue_valid_o, .sxm_tp_issue_ready_i, .sxm_tp_issue_operand_o, .sxm_tp_issue_fifo_transpose_o,
		.sxm_tp_issue_cycle_o, .sxm_tp_execution_busy_i,
		.sxm_mem_issue_ready_i, .sxm_mem_execution_busy_i,
		.dma_reservation_i(dma_reservation),
		.dma_mem_valid_i(dma_mem_valid),
		.dma_mem_ready_o(dma_mem_ready),
		.dma_mem_write_i(dma_mem_write),
		.dma_mem_hemisphere_i(dma_mem_hemisphere),
		.dma_mem_bank_i(dma_mem_bank),
		.dma_mem_stream_i(dma_mem_stream),
		.dma_mem_row_i(dma_mem_row),
		.dma_mem_data_i(dma_mem_data),
		.dma_mem_response_valid_o(dma_mem_response_valid),
		.dma_mem_response_error_o(dma_mem_response_error),
		.dma_mem_response_data_o(dma_mem_response_data),
		.vxm_fault_o, .stream_conflict_o
	);
endmodule
