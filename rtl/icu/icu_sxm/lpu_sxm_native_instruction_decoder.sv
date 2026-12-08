// Decode an SXM native image into constant-operand, absolute-cycle Contexts.
module lpu_sxm_native_instruction_decoder #(
	parameter integer QUEUE_KIND = lpu_sxm_isa_pkg::SXM_QUEUE_T
) (
	input logic clk_i,
	input logic rst_ni,

	// Local iMEM word and end-of-image marker.
	input logic word_valid_i,
	output logic word_ready_o,
	input logic [95:0] word_i,
	input logic word_last_i,

	// A functional word creates one Context; Repeat creates a loop Context.
	output logic context_valid_o,
	input logic context_ready_i,
	output logic [lpu_sxm_isa_pkg::SXM_ISSUE_BITS-1:0] context_instruction_o,
	output logic [31:0] context_start_cycle_o,
	output logic [31:0] context_inner_count_o,
	output logic [31:0] context_inner_interval_o,
	output logic done_o,
	output logic fault_o
);
	import lpu_sxm_isa_pkg::*;
	localparam bit IS_P_QUEUE = QUEUE_KIND == SXM_QUEUE_P;

	logic [31:0] cursor_q;
	logic [15:0] previous_instruction_q;
	logic previous_valid_q;
	logic [14:0] operand_w;
	logic [15:0] native_word_w;
	logic [31:0] nop_count_w, repeat_count_w, repeat_interval_w;
	logic [32:0] cursor_next_w, start_cycle_w;
	logic instruction_w, nop_w, repeat_w, legal_w, emits_context_w, word_fire;

	// Program bits [1:0] select the ICU packet; the native payload starts at bit 2.
	assign instruction_w = word_i[1:0] == SXM_NATIVE_INSTRUCTION;
	assign nop_w = word_i[1:0] == SXM_NATIVE_NOP;
	assign repeat_w = word_i[1:0] == SXM_NATIVE_REPEAT;
	assign operand_w = word_i[16:2];
	assign native_word_w = {1'b0, operand_w};

	assign nop_count_w = {2'b0, word_i[31:2]};
	assign repeat_count_w = {22'b0, word_i[11:2]};
	assign repeat_interval_w = {24'b0, word_i[19:12]};

	// Reject reserved bits and out-of-range T/P fields. Native Repeat ignores the inherited stride bits.
	always_comb begin
		legal_w = 1'b0;
		if(instruction_w)begin
			legal_w = (word_i[95:17] == 0) && !sxm_stream_operand_illegal(operand_w, IS_P_QUEUE);
		end
		else if(nop_w)begin
			legal_w = word_i[95:32] == 0;
		end
		else if(repeat_w)begin
			legal_w = (word_i[95:32] == 0) && previous_valid_q && (repeat_interval_w != 0);
		end
	end

	// NOP 0 and Repeat 0 still occupy their dispatch cycle in the reference.
	always_comb begin
		start_cycle_w = {1'b0, cursor_q};
		cursor_next_w = {1'b0, cursor_q} + 33'd1;
		if(nop_w && (nop_count_w != 0))begin
			cursor_next_w = {1'b0, cursor_q} + {1'b0, nop_count_w};
		end
		else if(repeat_w && (repeat_count_w != 0))begin
			start_cycle_w = {1'b0, cursor_q} + {1'b0, repeat_interval_w} - 33'd1;
			cursor_next_w = {1'b0, cursor_q} + (33'(repeat_count_w) * 33'(repeat_interval_w));
		end
	end

	assign emits_context_w = instruction_w || (repeat_w && (repeat_count_w != 0));
	assign context_valid_o = word_valid_i && legal_w && !cursor_next_w[32] &&
		emits_context_w && !done_o && !fault_o;
	assign word_ready_o = !done_o && !fault_o && (!context_valid_o || context_ready_i);
	assign word_fire = word_valid_i && word_ready_o;
	assign context_instruction_o = repeat_w ? previous_instruction_q : native_word_w;
	assign context_start_cycle_o = start_cycle_w[31:0];
	assign context_inner_count_o = repeat_w ? repeat_count_w : 32'd1;
	assign context_inner_interval_o = repeat_w ? repeat_interval_w : 32'd1;

	// A fetched word advances state only when its Context was accepted or none was emitted.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			cursor_q <= '0;
			previous_instruction_q <= '0;
			previous_valid_q <= 1'b0;
			done_o <= 1'b0;
			fault_o <= 1'b0;
		end
		else if(word_fire)begin
			if(!legal_w || cursor_next_w[32])begin
				fault_o <= 1'b1;
			end
			else begin
				cursor_q <= cursor_next_w[31:0];
				done_o <= word_last_i;
				if(instruction_w)begin
					previous_instruction_q <= native_word_w;
					previous_valid_q <= 1'b1;
				end
			end
		end
	end
endmodule
