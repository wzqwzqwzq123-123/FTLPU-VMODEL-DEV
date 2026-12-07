// Queue-local QCTL endpoint. It owns its Record Cache, retire offset and Controller.
module lpu_qctl_endpoint #(
	parameter integer QUEUE_ENTRY_LIMIT = 16,
	parameter integer GENERATION_WIDTH = 64,
	parameter integer ENTRY_INDEX_WIDTH = QUEUE_ENTRY_LIMIT <= 1 ? 1 : $clog2(QUEUE_ENTRY_LIMIT),
	parameter integer ENTRY_COUNT_WIDTH = $clog2(QUEUE_ENTRY_LIMIT + 1)
) (
	input logic clk_i,
	input logic rst_ni,
	input logic clear_i,
	input logic run_i,

	// One ordered load port. Partition and Record valid are mutually exclusive.
	input logic configure_valid_i,
	input logic [ENTRY_COUNT_WIDTH-1:0] configure_count_i,
	input logic [GENERATION_WIDTH-1:0] load_generation_i,
	input logic load_record_valid_i,
	input logic [ENTRY_INDEX_WIDTH-1:0] load_offset_i,
	input logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] load_record_i,
	output logic load_ready_o,

	// Local scheduler time and its counter enable.
	input logic [lpu_qctl_pkg::QCTL_CYCLE_WIDTH-1:0] scheduler_cycle_i,
	output logic scheduler_counter_ce_o,

	// Event wait/consume interface for a matching tag.
	input logic event_valid_i,
	input logic [lpu_qctl_pkg::QCTL_OPERAND_WIDTH-1:0] event_tag_i,
	output logic event_wait_o,
	output logic event_consume_o,

	// Barrier arrival and release, plus notification handshake.
	output logic sync_arrive_valid_o,
	input logic sync_release_valid_i,
	output logic notify_valid_o,
	input logic notify_ready_i,

	// MEM packet wait at a selected ordinal; retirement releases the control operation.
	output logic mem_packet_valid_o,
	output logic [lpu_qctl_pkg::QCTL_OPERAND_WIDTH-1:0] mem_packet_ordinal_o,
	input logic mem_packet_retired_i,

	// Queue-reader lifecycle and fault status.
	output logic configured_o,
	output logic loaded_o,
	output logic primed_o,
	output logic done_o,
	output logic fault_o,
	output logic [3:0] fault_code_o
);
	localparam logic [3:0] FAULT_NONE = 4'd0;
	localparam logic [3:0] FAULT_CONFIGURATION = 4'd1;
	localparam logic [3:0] FAULT_RETIRE = 4'd3;
	localparam logic [3:0] FAULT_RECORD_GENERATION = 4'd4;
	localparam logic [3:0] FAULT_RECORD_OFFSET = 4'd5;
	localparam logic [3:0] FAULT_RECORD_DUPLICATE = 4'd6;
	localparam logic [3:0] FAULT_RECORD_UNCONFIGURED = 4'd7;

	logic configured_q;
	logic [ENTRY_COUNT_WIDTH-1:0] control_count_q, retire_offset_q;
	logic [GENERATION_WIDTH-1:0] generation_q;
	logic configure_fire_w, configure_accept_w, record_fire_w, record_write_w;
	logic cache_complete, write_offset_valid, cache_head_valid;
	logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] head_record;
	logic head_valid, head_retire, controller_ce;
	logic endpoint_fault_q, controller_fault;
	logic [3:0] endpoint_fault_code_q, controller_fault_code;
	logic [3:0] load_fault_code_w, endpoint_fault_next_w;

	// Records may fill the declared generation while its controller is running.
	assign load_ready_o = rst_ni && !clear_i && !(run_i && configure_valid_i);
	assign configure_fire_w = configure_valid_i && load_ready_o;
	assign record_fire_w = load_record_valid_i && load_ready_o;
	assign configure_accept_w = configure_fire_w && (load_fault_code_w == FAULT_NONE);
	assign record_write_w = record_fire_w && !endpoint_fault_q && (load_fault_code_w == FAULT_NONE);

	assign configured_o = configured_q;
	assign loaded_o = configured_q && cache_complete && !endpoint_fault_q;
	// Once offset zero is available, the queue can start. Later holes stall only this scheduler.
	assign primed_o = configured_q && !endpoint_fault_q &&
		((control_count_q == 0) || (retire_offset_q != 0) || cache_head_valid);
	assign done_o = configured_q && (retire_offset_q == control_count_q);
	assign head_valid = primed_o && !done_o && cache_head_valid;
	assign scheduler_counter_ce_o = controller_ce && !endpoint_fault_q;
	assign fault_o = endpoint_fault_q || controller_fault;
	assign fault_code_o = endpoint_fault_q ? endpoint_fault_code_q : controller_fault_code;

	// Generation, offset and duplicate errors never change the cache or reader state.
	always_comb begin
		load_fault_code_w = FAULT_NONE;
		if(configure_fire_w)begin
			if(record_fire_w || (load_generation_i == 0) || (configure_count_i > QUEUE_ENTRY_LIMIT))begin
				load_fault_code_w = FAULT_CONFIGURATION;
			end
		end
		else if(record_fire_w)begin
			if(!configured_q)begin
				load_fault_code_w = FAULT_RECORD_UNCONFIGURED;
			end
			else if(load_generation_i != generation_q)begin
				load_fault_code_w = FAULT_RECORD_GENERATION;
			end
			else if((load_offset_i >= control_count_q) || (load_offset_i >= QUEUE_ENTRY_LIMIT))begin
				load_fault_code_w = FAULT_RECORD_OFFSET;
			end
			else if(write_offset_valid)begin
				load_fault_code_w = FAULT_RECORD_DUPLICATE;
			end
		end
	end

	// The controller holds CE low while the current offset is unavailable.
	always_comb begin
		endpoint_fault_next_w = load_fault_code_w;
		if(head_retire && !head_valid)begin
			endpoint_fault_next_w = FAULT_RETIRE;
		end
	end

	// No offset changes while an operation waits. A new partition invalidates the old generation.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			configured_q <= 1'b0;
			control_count_q <= '0;
			generation_q <= '0;
			retire_offset_q <= '0;
		end
		else if(clear_i)begin
			configured_q <= 1'b0;
			control_count_q <= '0;
			generation_q <= '0;
			retire_offset_q <= '0;
		end
		else if(configure_accept_w)begin
			configured_q <= 1'b1;
			control_count_q <= configure_count_i;
			generation_q <= load_generation_i;
			retire_offset_q <= '0;
		end
		else if(head_retire && head_valid)begin
			retire_offset_q <= retire_offset_q + 1'b1;
		end
	end

	// Retain the first endpoint error until Clear or a newly accepted partition.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			endpoint_fault_q <= 1'b0;
			endpoint_fault_code_q <= FAULT_NONE;
		end
		else if(clear_i || configure_accept_w)begin
			endpoint_fault_q <= 1'b0;
			endpoint_fault_code_q <= FAULT_NONE;
		end
		else if(!endpoint_fault_q && (endpoint_fault_next_w != FAULT_NONE))begin
			endpoint_fault_q <= 1'b1;
			endpoint_fault_code_q <= endpoint_fault_next_w;
		end
	end

	lpu_qctl_local_cache #(
		.DEPTH(QUEUE_ENTRY_LIMIT),
		.INDEX_WIDTH(ENTRY_INDEX_WIDTH),
		.COUNT_WIDTH(ENTRY_COUNT_WIDTH)
	) u_cache (
		.clk_i,
		.rst_ni,
		.clear_i(clear_i || configure_accept_w),
		.write_enable_i(record_write_w),
		.write_offset_i(load_offset_i),
		.write_record_i(load_record_i),
		.write_offset_valid_o(write_offset_valid),
		.expected_count_i(control_count_q),
		.complete_o(cache_complete),
		.head_enable_i(configured_q && !done_o),
		.head_offset_i(retire_offset_q),
		.head_valid_o(cache_head_valid),
		.head_record_o(head_record)
	);

	lpu_qctl_controller u_controller (
		.clk_i, .rst_ni, .clear_i, .configure_valid_i(configure_accept_w), .run_i,
		.configured_i(configured_o), .primed_i(primed_o), .done_i(done_o),
		.scheduler_cycle_i, .scheduler_counter_ce_o(controller_ce),
		.head_valid_i(head_valid), .head_record_i(head_record),
		.head_retire_o(head_retire),
		.sync_arrive_valid_o, .sync_release_valid_i,
		.notify_valid_o, .notify_ready_i,
		.event_valid_i, .event_tag_i, .event_wait_o, .event_consume_o,
		.mem_packet_valid_o, .mem_packet_ordinal_o, .mem_packet_retired_i,
		.fault_o(controller_fault), .fault_code_o(controller_fault_code)
	);
endmodule
