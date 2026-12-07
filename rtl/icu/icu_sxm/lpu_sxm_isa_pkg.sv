package lpu_sxm_isa_pkg;
	// Static frontend ownership. Each Hemisphere has one T queue and one P queue.
	localparam integer SXM_QUEUE_T = 0;
	localparam integer SXM_QUEUE_P = 1;
	localparam integer SXM_WORD_BITS = 96;
	localparam integer SXM_STREAM_OPERAND_BITS = 15;
	localparam integer SXM_FIFO_OPERAND_BITS = 16;
	localparam integer SXM_ISSUE_BITS = SXM_STREAM_OPERAND_BITS + 1;

	// Full FIFO T is a separate Macro image form; the issue tag is not a native operand bit.
	localparam logic [3:0] SXM_FIFO_T_SELECTOR = 4'd13;
	localparam logic [1:0] SXM_NATIVE_INSTRUCTION = 2'd0;
	localparam logic [1:0] SXM_NATIVE_NOP = 2'd1;
	localparam logic [1:0] SXM_NATIVE_REPEAT = 2'd2;

	// A two-plane operand uses adjacent byte streams in the same direction.
	// Operand layout is {shift[1:0], planes_minus_one, destination[5:0], source[5:0]}.
	function automatic logic sxm_stream_operand_illegal(
		input logic [SXM_STREAM_OPERAND_BITS-1:0] operand,
		input logic is_p_queue
	);
		return (!is_p_queue && (operand[14:13] != 0)) ||
			(operand[12] && ((operand[4:0] == 5'd31) || (operand[10:6] == 5'd31)));
	endfunction
endpackage
