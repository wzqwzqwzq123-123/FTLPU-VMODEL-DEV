module lpu_sxm_macro_frontend #(
	parameter integer ACTIVE_CONTEXTS = 4,
	parameter integer WORD_FIFO_DEPTH = 4,
	parameter integer CONTEXT_FIFO_DEPTH = 12,
	parameter integer QUEUE_KIND = lpu_sxm_isa_pkg::SXM_QUEUE_T
) (
	// Clock, reset and execution control.
	input logic clk_i,
	input logic rst_ni,
	input logic run_i,
	input logic prime_i,
	input logic [31:0] schedule_cycle_i,

	// The descriptor mode belongs to the whole image, not to an instruction word.
	input logic native_image_i,

	// Fetched packed words entering the decoder's Word FIFO.
	input  logic        fetch_word_valid_i,
	output logic        fetch_word_ready_o,
	input  logic [95:0] fetch_word_i,
	input  logic        fetch_word_last_i,

	// Scheduled native instructions; ready is returned by the execution side.
	output logic        issue_valid_o,
	input  logic        issue_ready_i,
	output logic [lpu_sxm_isa_pkg::SXM_ISSUE_BITS-1:0] issue_operand_o,
	output logic [31:0] issue_cycle_o,

	// Decoder completion, FIFO occupancy, active schedules and frontend status.
	output logic        decoder_done_o,
	output logic [$clog2(WORD_FIFO_DEPTH+1)-1:0] word_fifo_level_o,
	output logic [$clog2(CONTEXT_FIFO_DEPTH+1)-1:0] context_fifo_level_o,
	output logic [$clog2(ACTIVE_CONTEXTS+1)-1:0] active_count_o,
	output logic        idle_o,
	output logic        prime_ready_o,
	output logic        fault_o,
	output logic [4:0]  fault_code_o
);
	localparam integer CONTEXT_WIDTH = lpu_sxm_isa_pkg::SXM_ISSUE_BITS + 5*32;

	logic word_fifo_valid;
	logic word_fifo_ready;
	logic [96:0] word_fifo_data;
	logic word_fifo_enqueue_valid;
	logic word_fifo_enqueue_ready;

	logic decoder_context_valid;
	logic decoder_context_ready;
	logic [lpu_sxm_isa_pkg::SXM_ISSUE_BITS-1:0] decoder_instruction;
	logic [31:0] decoder_start_cycle;
	logic [31:0] decoder_inner_count;
	logic [31:0] decoder_inner_interval;
	logic [31:0] decoder_outer_count;
	logic [31:0] decoder_outer_interval;
	logic decoder_fault;
	logic macro_word_ready, macro_context_valid, macro_done, macro_fault;
	logic native_word_ready, native_context_valid, native_done, native_fault;
	logic [lpu_sxm_isa_pkg::SXM_ISSUE_BITS-1:0] macro_instruction;
	logic [31:0] macro_start_cycle, macro_inner_count, macro_inner_interval;
	logic [lpu_sxm_isa_pkg::SXM_ISSUE_BITS-1:0] native_instruction;
	logic [31:0] native_start_cycle, native_inner_count, native_inner_interval;
	logic [31:0] macro_outer_count, macro_outer_interval;
	logic [3:0] macro_fault_code;
	logic use_native_w;
	logic [3:0] decoder_fault_code;

	logic [CONTEXT_WIDTH-1:0] context_fifo_input_data;
	logic [CONTEXT_WIDTH-1:0] context_fifo_output_data;
	logic context_fifo_valid;
	logic context_fifo_ready;

	logic [lpu_sxm_isa_pkg::SXM_ISSUE_BITS-1:0] scheduler_instruction;
	logic [31:0] scheduler_start_cycle;
	logic [31:0] scheduler_inner_count;
	logic [31:0] scheduler_inner_interval;
	logic [31:0] scheduler_outer_count;
	logic [31:0] scheduler_outer_interval;
	logic scheduler_idle, scheduler_prime_ready;
	logic scheduler_conflict;
	logic scheduler_fault;
	logic [3:0] scheduler_fault_code;

	// PRIME can start a filled lookahead window, or a decoded image with
	// all active slots occupied and the remaining Contexts already buffered.
	assign prime_ready_o = (scheduler_prime_ready && decoder_done_o) ||
		(prime_i && !run_i && !fault_o &&
		 ((context_fifo_level_o == CONTEXT_FIFO_DEPTH) ||
		  (decoder_done_o && (active_count_o == ACTIVE_CONTEXTS))));

	assign fault_o = decoder_fault || scheduler_fault;
	assign fault_code_o = decoder_fault ? {1'b0, decoder_fault_code} : {1'b1, scheduler_fault_code};
	assign word_fifo_enqueue_valid = fetch_word_valid_i && !fault_o;
	assign fetch_word_ready_o = word_fifo_enqueue_ready && !fault_o;
	assign idle_o = (word_fifo_level_o == '0) && (context_fifo_level_o == '0) && scheduler_idle && decoder_done_o;

	// Word FIFO absorbs iMEM latency and allows fetch to run ahead of the variable-rate Decoder.
	lpu_fifo #(
		.DATA_WIDTH(97),
		.DEPTH(WORD_FIFO_DEPTH)
	) u_word_fifo (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(word_fifo_enqueue_valid),
		.enqueue_ready_o(word_fifo_enqueue_ready),
		.enqueue_data_i({fetch_word_last_i, fetch_word_i}),
		.dequeue_valid_o(word_fifo_valid),
		.dequeue_ready_i(word_fifo_ready),
		.dequeue_data_o(word_fifo_data),
		.level_o(word_fifo_level_o)
	);

	assign use_native_w = native_image_i;
	assign word_fifo_ready = decoder_done_o ||
		(use_native_w ? native_word_ready : macro_word_ready);
	assign decoder_context_valid = use_native_w ? native_context_valid : macro_context_valid;
	assign decoder_instruction = use_native_w ? native_instruction : macro_instruction;
	assign decoder_start_cycle = use_native_w ? native_start_cycle : macro_start_cycle;
	assign decoder_inner_count = use_native_w ? native_inner_count : macro_inner_count;
	assign decoder_inner_interval = use_native_w ? native_inner_interval : macro_inner_interval;
	assign decoder_outer_count = use_native_w ? 32'd1 : macro_outer_count;
	assign decoder_outer_interval = use_native_w ? 32'd1 : macro_outer_interval;
	assign decoder_done_o = use_native_w ? native_done : macro_done;
	assign decoder_fault = use_native_w ? native_fault : macro_fault;
	assign decoder_fault_code = use_native_w ? 4'd6 : macro_fault_code;

	lpu_sxm_native_instruction_decoder #(
		.QUEUE_KIND(QUEUE_KIND)
	) u_native_decoder (
		.clk_i,
		.rst_ni,
		.word_valid_i(word_fifo_valid && use_native_w),
		.word_ready_o(native_word_ready),
		.word_i(word_fifo_data[95:0]),
		.word_last_i(word_fifo_data[96]),
		.context_valid_o(native_context_valid),
		.context_ready_i(decoder_context_ready && use_native_w),
		.context_instruction_o(native_instruction),
		.context_start_cycle_o(native_start_cycle),
		.context_inner_count_o(native_inner_count),
		.context_inner_interval_o(native_inner_interval),
		.done_o(native_done),
		.fault_o(native_fault)
	);

	lpu_sxm_macro_decoder_core #(
		.QUEUE_KIND(QUEUE_KIND)
	) u_decoder (
		.clk_i,
		.rst_ni,
		.word_valid_i(word_fifo_valid && !use_native_w),
		.word_ready_o(macro_word_ready),
		.word_i(word_fifo_data[95:0]),
		.word_last_i(word_fifo_data[96]),
		.context_valid_o(macro_context_valid),
		.context_ready_i(decoder_context_ready && !use_native_w),
		.context_instruction_o(macro_instruction),
		.context_start_cycle_o(macro_start_cycle),
		.context_inner_count_o(macro_inner_count),
		.context_inner_interval_o(macro_inner_interval),
		.context_outer_count_o(macro_outer_count),
		.context_outer_interval_o(macro_outer_interval),
		.done_o(macro_done),
		.fault_o(macro_fault),
		.fault_code_o(macro_fault_code)
	);

	// One Context contains a fixed T/P operand and two dimensions of timing.
	assign context_fifo_input_data = {decoder_outer_interval, decoder_outer_count,
		decoder_inner_interval, decoder_inner_count, decoder_start_cycle, decoder_instruction};
	assign {scheduler_outer_interval, scheduler_outer_count,
		scheduler_inner_interval, scheduler_inner_count, scheduler_start_cycle, scheduler_instruction} = context_fifo_output_data;

	// Context FIFO decouples variable-length parsing from Active Context admission.
	lpu_fifo #(
		.DATA_WIDTH(CONTEXT_WIDTH),
		.DEPTH(CONTEXT_FIFO_DEPTH)
	) u_context_fifo (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(decoder_context_valid && !fault_o),
		.enqueue_ready_o(decoder_context_ready),
		.enqueue_data_i(context_fifo_input_data),
		.dequeue_valid_o(context_fifo_valid),
		.dequeue_ready_i(context_fifo_ready),
		.dequeue_data_o(context_fifo_output_data),
		.level_o(context_fifo_level_o)
	);

	// The Scheduler owns the absolute Issue Cycle and drives one T/P execution port directly.
	lpu_sxm_macro_scheduler_core #(
		.ACTIVE_CONTEXTS(ACTIVE_CONTEXTS),
		.QUEUE_KIND(QUEUE_KIND)
	) u_scheduler (
		.clk_i,
		.rst_ni,
		.run_i,
		.prime_i,
		.schedule_cycle_i,
		.context_valid_i(context_fifo_valid),
		.context_ready_o(context_fifo_ready),
		.context_instruction_i(scheduler_instruction),
		.context_start_cycle_i(scheduler_start_cycle),
		.context_inner_count_i(scheduler_inner_count),
		.context_inner_interval_i(scheduler_inner_interval),
		.context_outer_count_i(scheduler_outer_count),
		.context_outer_interval_i(scheduler_outer_interval),
		.issue_valid_o,
		.issue_ready_i,
		.issue_operand_o,
		.issue_cycle_o,
		.active_count_o,
		.idle_o(scheduler_idle),
		.prime_ready_o(scheduler_prime_ready),
		.conflict_o(scheduler_conflict),
		.fault_o(scheduler_fault),
		.fault_code_o(scheduler_fault_code)
	);
endmodule
