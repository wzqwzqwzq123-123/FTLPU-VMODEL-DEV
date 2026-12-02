// Decode CModel 96-bit native program words into absolute-cycle Contexts.
// The native Repeat packet replays the preceding operation starting at
// cursor + interval - 1. It never changes SXM's source/destination/shift fields.
module lpu_icu_native_instruction_decoder #(
	parameter bit ROTATE = 1'b0,
	parameter bit MEM_DIAGONAL = 1'b0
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
	output logic [31:0] context_instruction_o,
	output logic [31:0] context_start_cycle_o,
	output logic [31:0] context_inner_count_o,
	output logic [31:0] context_inner_interval_o,
	output logic signed [31:0] context_inner_stride_o,
	output logic [12:0] context_address_o,
	output logic done_o,
	output logic fault_o
);
	logic [31:0] cursor_q;
	logic [31:0] previous_instruction_q;
	logic previous_valid_q;
	logic [14:0] operand_w;
	logic [31:0] native_word_w;
	logic [31:0] repeated_instruction_w;
	logic signed [31:0] stride_w, previous_row_w, first_repeat_row_w, final_repeat_row_w;
	logic repeat_rows_legal_w;
	logic [31:0] nop_count_w, repeat_count_w, repeat_interval_w;
	logic [32:0] cursor_next_w, start_cycle_w;
	logic instruction_w, nop_w, repeat_w, legal_w, emits_context_w, word_fire;

	// Program bits [1:0] select the ICU packet; the native payload starts at bit 2.
	assign instruction_w = word_i[1:0] == 2'd0;
	assign nop_w = word_i[1:0] == 2'd1;
	assign repeat_w = word_i[1:0] == 2'd2;
	assign operand_w = word_i[16:2];
	assign native_word_w = MEM_DIAGONAL ? word_i[33:2] : {17'd0, operand_w};

	// MEM Repeat k addresses row[k] = previous row + k * signed stride, for k=1..count.
	assign stride_w = MEM_DIAGONAL ? {{20{word_i[31]}}, word_i[31:20]} : 32'sd0;
	assign previous_row_w = $signed({19'd0, previous_instruction_q[27:15]});
	assign first_repeat_row_w = previous_row_w + stride_w;
	assign final_repeat_row_w = previous_row_w + stride_w * $signed(repeat_count_w);
	assign repeat_rows_legal_w = !MEM_DIAGONAL || (repeat_count_w == 0) ||
		((first_repeat_row_w >= 0) && (first_repeat_row_w <= 8191) &&
		 (final_repeat_row_w >= 0) && (final_repeat_row_w <= 8191));
	assign repeated_instruction_w = MEM_DIAGONAL ?
		{previous_instruction_q[31:28], first_repeat_row_w[12:0], previous_instruction_q[14:0]} :
		previous_instruction_q;
	assign nop_count_w = {2'b0, word_i[31:2]};
	assign repeat_count_w = {22'b0, word_i[11:2]};
	assign repeat_interval_w = {24'b0, word_i[19:12]};

	// SXM has no address induction. CModel ignores the inherited Repeat stride.
	always_comb begin
		legal_w = 1'b0;
		if(instruction_w)begin
			if(MEM_DIAGONAL)begin
				// This dedicated boundary accepts ordinary or diagonal read/write operations.
				legal_w = (word_i[95:34] == 0) && (native_word_w[30:28] == 0) &&
					((native_word_w[2:0] == 0) || (native_word_w[2:0] == 1) ||
					 (native_word_w[2:0] == 5) || (native_word_w[2:0] == 6)) &&
					(!native_word_w[31] || (native_word_w[2:0] == 1));
			end
			else begin
				legal_w = (word_i[95:17] == 0) && (ROTATE || (operand_w[14:13] == 0)) &&
					(!operand_w[12] || ((operand_w[4:0] != 5'd31) && (operand_w[10:6] != 5'd31)));
			end
		end
		else if(nop_w)begin
			legal_w = word_i[95:32] == 0;
		end
		else if(repeat_w)begin
			legal_w = (word_i[95:32] == 0) && previous_valid_q && (repeat_interval_w != 0) && repeat_rows_legal_w;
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
	assign context_instruction_o = repeat_w ? repeated_instruction_w : native_word_w;
	assign context_address_o = MEM_DIAGONAL ? context_instruction_o[27:15] : '0;
	assign context_inner_stride_o = repeat_w ? stride_w : '0;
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
				else if(MEM_DIAGONAL && repeat_w && (repeat_count_w != 0))begin
					previous_instruction_q[27:15] <= final_repeat_row_w[12:0];
				end
			end
		end
	end
endmodule
