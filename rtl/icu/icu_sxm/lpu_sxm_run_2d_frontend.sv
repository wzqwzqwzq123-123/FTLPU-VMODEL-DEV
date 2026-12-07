// Decode one sequential T or P image. Each descriptor carries absolute first issue
// and two relative strides; only the accepted head advances its launch coordinates.
module lpu_sxm_run_2d_frontend #(
	parameter bit IS_PERMUTE = 1'b0,
	parameter integer DEPTH = 4
) (
	input logic clk_i,
	input logic rst_ni,
	input logic run_i,
	input logic [31:0] schedule_cycle_i,

	input logic word_valid_i,
	output logic word_ready_o,
	input logic [95:0] word_i,
	input logic word_last_i,

	output logic issue_valid_o,
	input logic issue_ready_i,
	output logic [14:0] operand_o,
	output logic [31:0] issue_cycle_o,
	output logic primed_o,
	output logic idle_o,
	output logic fault_o
);
	typedef struct packed {
		logic [31:0] first_cycle;
		logic [15:0] last_inner, last_outer;
		logic [23:0] inner_interval, outer_interval;
		logic [14:0] operand;
		logic rotate_next;
	} descriptor_t;
	descriptor_t decoded, head;
	logic second_q, sealed_q, previous_valid_q;
	logic [95:0] first_q;
	logic [31:0] cursor_q;
	logic [14:0] previous_operand_q;
	logic fifo_ready, head_valid, retire, word_fire;
	logic [$clog2(DEPTH+1)-1:0] level;
	logic decode_fault, issue_fault;
	logic emits, continuation, legal;
	logic [63:0] cursor_next, first_cycle, inner_span, outer_span;
	logic [95:0] header;
	logic [171:0] payload;
	logic [3:0] subtype;
	logic [15:0] inner_q, outer_q;
	logic [31:0] relative_q, outer_offset_q;

	assign header = second_q ? first_q : word_i;
	assign subtype = header[91:88];
	// Payload[83:0] skips the word-zero subtype. Continuations omit their 8-bit header.
	assign payload = {second_q ? word_i[95:8] : 88'b0, header[95:92], header[87:8]};
	assign continuation = !second_q && word_i[1:0] == 3 && subtype == 10;

	// Native NOP and Repeat share the sequential queue cursor with short RUN packets.
	always_comb begin
		decoded = '0;
		first_cycle = {32'b0,cursor_q};
		decoded.inner_interval = 1;
		decoded.outer_interval = 1;
		legal = 1'b1;
		emits = 1'b1;
		case(header[1:0])
			2'd0: begin
				decoded.operand = header[16:2];
				legal = header[95:17] == 0;
			end
			2'd1: begin
				emits = 1'b0;
				legal = header[95:32] == 0;
			end
			2'd2: begin
				decoded.operand = previous_operand_q;
				decoded.inner_interval = {16'b0,header[19:12]};
				emits = header[11:2] != 0;
				legal = previous_valid_q && header[95:32] == 0 && decoded.inner_interval != 0;
				if(emits)begin
					decoded.last_inner = {6'b0,header[11:2]} - 1'b1;
					first_cycle += decoded.inner_interval - 1'b1;
				end
			end
			default: begin
				first_cycle += payload[23:0];
				decoded.rotate_next = header[4];
				legal = (header[7:0] == 8'h43 || (IS_PERMUTE && header[7:0] == 8'h53));
				case(subtype)
					4'd8: begin
						decoded.operand = payload[24+:15];
						legal &= payload[171:39] == 0;
					end
					4'd9: begin
						decoded.operand = payload[66+:15];
						legal &= payload[171:81] == 0 && payload[25:24] < 2;
						if(payload[24])begin
							decoded.last_outer = payload[26+:16];
							decoded.outer_interval = payload[42+:24];
						end
						else begin
							decoded.last_inner = payload[26+:16];
							decoded.inner_interval = payload[42+:24];
						end
					end
					4'd10: begin
						decoded.last_inner = payload[26+:16];
						decoded.last_outer = payload[42+:16];
						decoded.inner_interval = payload[58+:24];
						decoded.outer_interval = payload[82+:24];
						decoded.operand = payload[106+:15];
						if(second_q)begin
							legal &= payload[25:24] == 2 && payload[171:121] == 0 &&
								word_i[7:0] == (header[7:0] | 8'h04);
						end
					end
					default: begin
						legal = 1'b0;
					end
				endcase
			end
		endcase
		inner_span = 64'(decoded.last_inner) * decoded.inner_interval;
		outer_span = 64'(decoded.last_outer) * decoded.outer_interval;
		cursor_next = first_cycle + inner_span + outer_span + 1;
		if(header[1:0] == 1 && header[31:2] != 0)begin
			cursor_next = first_cycle + header[31:2];
		end
		decoded.first_cycle = first_cycle[31:0];
		if(continuation)begin
			legal &= !word_last_i;
		end
		else begin
			legal &= decoded.inner_interval != 0 && decoded.outer_interval != 0 &&
				(decoded.last_outer == 0 || decoded.outer_interval > inner_span) &&
				(header[1:0] != 3 || (inner_span+outer_span < 64'h1000000)) &&
				cursor_next[63:32] == 0 &&
				!lpu_sxm_isa_pkg::sxm_stream_operand_illegal(decoded.operand, IS_PERMUTE);
		end
	end

	assign word_ready_o = !sealed_q && !fault_o && (continuation || !legal || !emits || fifo_ready);
	assign word_fire = word_valid_i && word_ready_o;
	assign primed_o = !fault_o && (sealed_q || level == DEPTH);
	assign idle_o = sealed_q && !head_valid && (!run_i || schedule_cycle_i >= cursor_q);
	assign fault_o = decode_fault || issue_fault;

	lpu_fifo #(
		.DATA_WIDTH($bits(descriptor_t)),
		.DEPTH(DEPTH)
	) u_descriptors (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(word_valid_i && !fault_o && !sealed_q && legal && emits && !continuation),
		.enqueue_ready_o(fifo_ready),
		.enqueue_data_i(decoded),
		.dequeue_valid_o(head_valid),
		.dequeue_ready_i(retire),
		.dequeue_data_o(head),
		.level_o(level)
	);

	// Only a complete decoded packet advances the cursor or changes the operand for a later Repeat.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			second_q <= 1'b0;
			sealed_q <= 1'b0;
			cursor_q <= '0;
			previous_valid_q <= 1'b0;
			previous_operand_q <= '0;
			decode_fault <= 1'b0;
		end
		else if(word_fire)begin
			if(!legal)begin
				decode_fault <= 1'b1;
			end
			else if(continuation)begin
				second_q <= 1'b1;
				first_q <= word_i;
			end
			else begin
				second_q <= 1'b0;
				sealed_q <= word_last_i;
				cursor_q <= cursor_next[31:0];
				if(emits)begin
					previous_valid_q <= 1'b1;
					previous_operand_q <= {decoded.operand[14:13] -
						(decoded.rotate_next ? decoded.last_outer[1:0] : 2'd0), decoded.operand[12:0]};
				end
			end
		end
	end

	assign issue_cycle_o = head.first_cycle + relative_q;
	assign issue_valid_o = run_i && head_valid && !fault_o && schedule_cycle_i == issue_cycle_o;
	assign operand_o = {head.operand[14:13] - (head.rotate_next ? outer_q[1:0] : 2'd0), head.operand[12:0]};
	assign retire = issue_valid_o && issue_ready_i && inner_q == head.last_inner && outer_q == head.last_outer;

	// Advance the inner launch every inner stride. At a row boundary the next
	// deadline is based on the outer launch origin; an unaccepted deadline faults.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			inner_q <= '0;
			outer_q <= '0;
			relative_q <= '0;
			outer_offset_q <= '0;
			issue_fault <= 1'b0;
		end
		else if(run_i && head_valid && !fault_o)begin
			if(schedule_cycle_i > issue_cycle_o || (issue_valid_o && !issue_ready_i))begin
				issue_fault <= 1'b1;
			end
			else if(retire)begin
				inner_q <= '0;
				outer_q <= '0;
				relative_q <= '0;
				outer_offset_q <= '0;
			end
			else if(issue_valid_o && issue_ready_i)begin
				if(inner_q == head.last_inner)begin
					inner_q <= '0;
					outer_q <= outer_q + 1'b1;
					outer_offset_q <= outer_offset_q + head.outer_interval;
					relative_q <= outer_offset_q + head.outer_interval;
				end
				else begin
					inner_q <= inner_q + 1'b1;
					relative_q <= relative_q + head.inner_interval;
				end
			end
		end
	end
endmodule
