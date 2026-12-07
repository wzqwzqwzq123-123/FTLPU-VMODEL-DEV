// One Hemisphere owns independent T (index 0) and P (index 1) iMEMs.
// Operands retain CModel stream numbering at the FU-facing issue boundary.
module lpu_sxm_tp_program_frontend #(
	parameter integer IMEM_DEPTH = 2048
) (
	input logic clk_i,
	input logic rst_ni,
	input logic program_reset_i,

	// Tail Relay Program Port. The 96-bit instruction is in the low three segments.
	input logic program_valid_i,
	output logic program_ready_o,
	output logic program_error_o,
	input logic program_control_i,
	input logic [lpu_program_load_pkg::PROGRAM_DESTINATION_WIDTH-1:0] program_destination_i,
	input logic [16:0] program_address_i,
	input logic [127:0] program_data_i,
	input logic [3:0] program_strb_i,
	input logic program_last_i,

	// Queue-local issue. Each 15-bit operand is {shift[1:0], planes_minus_one, dst[5:0], src[5:0]}.
	input logic run_i,
	input logic [31:0] schedule_cycle_i,
	output logic [1:0] issue_valid_o,
	input logic [1:0] issue_ready_i,
	output logic [29:0] issue_operand_o,
	output logic [1:0] issue_fifo_transpose_o,
	output logic [63:0] issue_cycle_o,
	input logic execution_busy_i,

	// Both frontends must be prepared for START, and execution must drain before Done.
	output logic frontend_ready_o,
	output logic frontend_idle_o,
	output logic fault_o
);
	import lpu_program_load_pkg::*;
	import lpu_sxm_isa_pkg::*;
	logic [3:0] kind_w;
	logic queue_index_w, target_legal_w, program_fire;
	logic [1:0] write_ready, prime_ready, queue_ready, queue_idle, queue_fault;
	logic queue_rst_ni;
	logic target_fault_q;
	logic [1:0] queue_issue_valid;

	assign queue_rst_ni = rst_ni && !program_reset_i;
	assign kind_w = program_destination_i[11:8];
	assign queue_index_w = kind_w == PROGRAM_TARGET_SXM_PERMUTE;
	assign target_legal_w = ((kind_w == PROGRAM_TARGET_SXM_TRANSPOSE) || queue_index_w) &&
		(program_destination_i[7:0] == 0);
	assign program_ready_o = !run_i && !fault_o && (!target_legal_w ||
		((program_control_i == PROGRAM_LOAD_WRITE) ? write_ready[queue_index_w] : prime_ready[queue_index_w]));
	assign program_fire = program_valid_i && program_ready_o;
	assign program_error_o = fault_o || (program_valid_i && !target_legal_w);
	assign frontend_ready_o = (&queue_ready) && !fault_o;
	assign frontend_idle_o = (&queue_idle) && !execution_busy_i;
	assign fault_o = target_fault_q || (|queue_fault);
	assign issue_valid_o = queue_issue_valid & {2{!target_fault_q}};

	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			target_fault_q <= 1'b0;
		end
		else if(program_reset_i)begin
			target_fault_q <= 1'b0;
		end
		else if(program_fire && !target_legal_w)begin
			target_fault_q <= 1'b1;
		end
	end

	// Each queue owns a local iMEM and a sibling sequential RUN_2D decoder/launcher.
	for(genvar queue_index = 0; queue_index < 2; queue_index++)begin : gen_tp
		assign issue_fifo_transpose_o[queue_index] = 1'b0;

		// Each handoff is local to this Queue; no stage is inserted between the siblings.
		logic fetch_word_valid, fetch_word_ready, fetch_word_last;
		logic [95:0] fetch_word;
		logic queue_configured, queue_prime_started, queue_fetch_complete;
		logic imem_fault, decoder_fault, decoder_idle;
		logic [5:0] imem_fault_code;
		logic [5:0] queue_fault_code;
		logic scheduler_prime_ready;

		assign queue_fault[queue_index] = imem_fault || decoder_fault;
		assign queue_fault_code = imem_fault ? imem_fault_code : (decoder_fault ? 6'd5 : 6'd0);
		// T/P may start once the descriptor window is primed.
		assign queue_ready[queue_index] = !queue_configured ||
			(queue_prime_started && !queue_fault[queue_index] && scheduler_prime_ready);
		assign queue_idle[queue_index] = !queue_configured || (decoder_idle && queue_fetch_complete);

		lpu_sxm_local_imem_frontend #(
			.IMEM_DEPTH(IMEM_DEPTH)
		) u_imem_frontend (
			.clk_i,
			.rst_ni(queue_rst_ni),
			.load_valid_i(program_fire && target_legal_w && (queue_index_w == queue_index) &&
				(program_control_i == PROGRAM_LOAD_WRITE)),
			.load_ready_o(write_ready[queue_index]),
			.load_imem_address_i(program_address_i),
			.load_data_i(program_data_i),
			.load_strb_i(program_strb_i),
			.load_last_i(program_last_i),
			.prime_valid_i(program_fire && target_legal_w && (queue_index_w == queue_index) &&
				(program_control_i == PROGRAM_LOAD_PRIME)),
			.prime_ready_o(prime_ready[queue_index]),
			.fetch_word_valid_o(fetch_word_valid),
			.fetch_word_ready_i(fetch_word_ready),
			.fetch_word_o(fetch_word),
			.fetch_word_last_o(fetch_word_last),
			.configured_o(queue_configured),
			.prime_started_o(queue_prime_started),
			.fetch_complete_o(queue_fetch_complete),
			.native_image_o(),
			.fault_o(imem_fault),
			.fault_code_o(imem_fault_code)
		);

		lpu_sxm_run_2d_frontend #(
			.IS_PERMUTE(queue_index == 1)
		) u_run_frontend (
			.clk_i,
			.rst_ni(queue_rst_ni),
			.run_i,
			.schedule_cycle_i,
			.word_valid_i(fetch_word_valid),
			.word_ready_o(fetch_word_ready),
			.word_i(fetch_word),
			.word_last_i(fetch_word_last),
			.issue_valid_o(queue_issue_valid[queue_index]),
			.issue_ready_i(issue_ready_i[queue_index]),
			.operand_o(issue_operand_o[queue_index*15+:15]),
			.issue_cycle_o(issue_cycle_o[queue_index*32+:32]),
			.primed_o(scheduler_prime_ready),
			.idle_o(decoder_idle),
			.fault_o(decoder_fault)
		);
	end
endmodule
