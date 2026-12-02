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
	logic [3:0] kind_w;
	logic queue_index_w, target_legal_w, program_fire;
	logic [1:0] write_ready, prime_ready, queue_ready, queue_idle, queue_fault;
	logic target_fault_q;
	logic [1:0] queue_issue_valid;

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

	// Selection is by destination only. T and P can issue on the same cycle.
	for(genvar queue_index = 0; queue_index < 2; queue_index++)begin : gen_tp
		logic [lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] instruction_w;

		assign issue_operand_o[queue_index*15+:15] = instruction_w[14:0];
		assign issue_fifo_transpose_o[queue_index] = instruction_w[15];

		lpu_mem_local_imem_frontend #(
			.IMEM_DEPTH(IMEM_DEPTH),
			.ACTIVE_CONTEXTS(4),
			.CONTEXT_FIFO_DEPTH(12),
			.SXM_STREAM(1'b1),
			.SXM_ROTATE(queue_index == 1)
		) u_frontend (
			.clk_i,
			.rst_ni,
			.program_reset_i,
			.clear_i(1'b0),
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
			.run_i,
			.schedule_cycle_i,
			.mem_issue_valid_o(queue_issue_valid[queue_index]),
			.mem_issue_ready_i(issue_ready_i[queue_index]),
			.mem_issue_instruction_o(instruction_w),
			.mem_issue_cycle_o(issue_cycle_o[queue_index*32+:32]),
			.configured_o(),
			.frontend_ready_o(queue_ready[queue_index]),
			.frontend_idle_o(queue_idle[queue_index]),
			.fault_o(queue_fault[queue_index]),
			.fault_code_o()
		);
	end
endmodule
