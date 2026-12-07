// MEM-buffered SXM: one local transpose matrix per superlane and one fixed-delay vector switch.
module lpu_sxm_stream_execution #(
	parameter integer TILES = 4,
	parameter integer LANES = 8
) (
	input logic clk_i,
	input logic rst_ni,
	input logic run_i,

	// T/P operands use native CModel packed stream IDs. Bit 5 is West.
	input logic [1:0] issue_valid_i,
	output logic [1:0] issue_ready_o,
	input logic [29:0] issue_operand_i,
	input logic [1:0] issue_fifo_transpose_i,

	// tile*4 + {T low, T high, P low, P high}. Selectors at this port use bit 5 = East.
	output logic [TILES*4*6-1:0] read_selector_o,
	input logic [TILES*4-1:0] read_valid_i,
	input logic [TILES*4*64-1:0] read_data_i,
	output logic [TILES*4-1:0] consume_o,
	output logic [TILES*4*6-1:0] write_selector_o,
	output logic [TILES*4-1:0] write_valid_o,
	output logic [TILES*4*64-1:0] write_data_o,
	output logic busy_o,
	output logic fault_o
);
	// Command age zero is the current issue edge. Later taps hold metadata only.
	localparam integer T_LAST = TILES + 2*LANES - 2;
	typedef struct packed {
		logic valid;
		logic columns;
		logic [14:0] operand;
	} command_t;
	typedef struct packed {
		logic valid;
		logic [5:0] destination;
		logic dual;
		logic [1:0] shift;
		logic [127:0] data;
	} beat_t;

	command_t transpose_age [0:T_LAST];
	command_t rotate_age [0:TILES-1];
	beat_t aligned [TILES], outgoing [TILES];
	logic [2*TILES-2:0] rotate_inflight_q;
	logic next_columns_q, advance, transpose_gap;
	logic [1:0] illegal_issue;
	logic [TILES-1:0] capture_fault, write_collision;
	logic [TILES*4-1:0] emit_valid;
	logic [TILES*4*64-1:0] emit_data;
	logic [TILES*4*6-1:0] emit_selector;

	// Convert the packed ISA direction (West=1) to the SR boundary direction (East=1).
	function automatic logic [5:0] selector(input logic [5:0] base, input integer plane);
		return {~base[5], base[4:0] + 5'(plane)};
	endfunction

	always_comb begin
		transpose_gap = 1'b1;
		busy_o = 1'b0;
		for(integer age = 1; age <= T_LAST; age++)begin
			busy_o |= transpose_age[age].valid;
			if(age < LANES)begin
				transpose_gap &= !transpose_age[age].valid;
			end
		end
		for(integer sl = 0; sl < TILES; sl++)begin
			if(sl > 0)begin
				busy_o |= rotate_age[sl].valid;
			end
			busy_o |= outgoing[sl].valid;
		end
		// A vector remains in flight between its last capture and its last destination.
		busy_o |= |rotate_inflight_q;
	end

	for(genvar port = 0; port < 2; port++)begin : gen_issue
		wire [14:0] op = issue_operand_i[port*15+:15];
		assign illegal_issue[port] = issue_fifo_transpose_i[port] ||
			(op[12] && ((op[4:0] == 31) || (op[10:6] == 31))) ||
			((port == 0) ? (op[14:13] != 0) : (int'(op[14:13]) >= TILES));
	end
	assign issue_ready_o = {2{run_i && !fault_o}} & {1'b1, transpose_gap} & ~illegal_issue;
	assign transpose_age[0] = {issue_ready_o[0] && issue_valid_i[0], next_columns_q, issue_operand_i[0+:15]};
	assign rotate_age[0] = {issue_ready_o[1] && issue_valid_i[1], 1'b0, issue_operand_i[15+:15]};
	assign advance = run_i && !fault_o;

	// A bubble moves through the same fixed-delay registers as a command.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			next_columns_q <= 1'b0;
			rotate_inflight_q <= '0;
			fault_o <= 1'b0;
		end
		else if(advance)begin
			rotate_inflight_q <= (rotate_inflight_q << 1) | rotate_age[0].valid;
			if(transpose_age[0].valid)begin
				next_columns_q <= !next_columns_q;
			end
			if((|(illegal_issue & issue_valid_i)) || (|capture_fault) || (|write_collision))begin
				fault_o <= 1'b1;
			end
		end
	end
	for(genvar age = 1; age <= T_LAST; age++)begin : gen_t_age
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				transpose_age[age] <= '0;
			end
			else if(advance)begin
				transpose_age[age] <= transpose_age[age-1];
			end
		end
	end
	for(genvar age = 1; age < TILES; age++)begin : gen_p_age
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				rotate_age[age] <= '0;
			end
			else if(advance)begin
				rotate_age[age] <= rotate_age[age-1];
			end
		end
	end

	for(genvar sl = 0; sl < TILES; sl++)begin : gen_superlane
		localparam integer PORT = 4*sl;
		logic [15:0] matrix_q [LANES][LANES];
		command_t t_in, t_out;
		integer row, column_index;
		beat_t captured, switched;
		wire [3:0] available = read_valid_i[PORT+:4];
		wire p_capture = rotate_age[sl].valid && advance;
		wire t_capture = t_in.valid && advance;


		// At t+sl+r capture input row r. At t+sl+K+c emit old input column c.
		always_comb begin
			t_in = '0;
			t_out = '0;
			row = 0;
			column_index = 0;
			for(integer position = 0; position < LANES; position++)begin
				if(transpose_age[sl+position].valid)begin
					row = position;
					t_in = transpose_age[sl+position];
				end
				if(transpose_age[sl+LANES+position].valid)begin
					column_index = position;
					t_out = transpose_age[sl+LANES+position];
				end
			end
		end

		// SRF permits multiple readers of the same valid segment on one edge.
		assign capture_fault[sl] = (t_capture && (!available[0] || (t_in.operand[12] && !available[1]))) ||
			(p_capture && (!available[2] || (rotate_age[sl].operand[12] && !available[3])));

		for(genvar plane = 0; plane < 2; plane++)begin : gen_plane
			assign read_selector_o[(PORT+plane)*6+:6] = selector(t_in.operand[5:0],plane);
			assign read_selector_o[(PORT+2+plane)*6+:6] = selector(rotate_age[sl].operand[5:0],plane);
			assign consume_o[PORT+plane] = t_capture && !capture_fault[sl] && (plane == 0 || t_in.operand[12]);
			assign consume_o[PORT+2+plane] = p_capture && !capture_fault[sl] && (plane == 0 || rotate_age[sl].operand[12]);
			assign emit_valid[PORT+plane] = t_out.valid && (plane == 0 || t_out.operand[12]);
			assign emit_selector[(PORT+plane)*6+:6] = selector(t_out.operand[11:6],plane);
			assign emit_valid[PORT+2+plane] = outgoing[sl].valid && (plane == 0 || outgoing[sl].dual);
			assign emit_selector[(PORT+2+plane)*6+:6] = selector(outgoing[sl].destination,plane);
			assign emit_data[(PORT+2+plane)*64+:64] = outgoing[sl].data[plane*64+:64];

			// Element[physical row][physical column][byte plane]. The next block
			// overwrites the row/column whose old elements the output register samples on this edge.
			for(genvar lane = 0; lane < LANES; lane++)begin : gen_lane
				assign emit_data[(PORT+plane)*64+lane*8+:8] = t_out.columns ?
					matrix_q[column_index][lane][plane*8+:8] : matrix_q[lane][column_index][plane*8+:8];
			end
		end
		// One writer per 16-bit element. Both byte planes share its row/column address.
		always_ff @(posedge clk_i) begin
			if(consume_o[PORT])begin
				for(integer lane = 0; lane < LANES; lane++)begin
					for(integer plane = 0; plane < 2; plane++)begin
						if(consume_o[PORT+plane])begin
							if(t_in.columns)begin
								matrix_q[lane][row][plane*8+:8] <= read_data_i[(PORT+plane)*64+lane*8+:8];
							end
							else begin
								matrix_q[row][lane][plane*8+:8] <= read_data_i[(PORT+plane)*64+lane*8+:8];
							end
						end
					end
				end
			end
		end

		assign captured = {consume_o[PORT+2],rotate_age[sl].operand[11:6],
			rotate_age[sl].operand[12],rotate_age[sl].operand[14:13],read_data_i[(PORT+2)*64+:128]};
		beat_t ingress [0:TILES-1-sl];
		assign ingress[0] = captured;
		for(genvar d = 1; d <= TILES-1-sl; d++)begin : gen_input_delay
			always_ff @(posedge clk_i or negedge rst_ni) begin
				if(!rst_ni)begin
					ingress[d] <= '0;
				end
				else if(advance)begin
					ingress[d] <= ingress[d-1];
				end
			end
		end
		assign aligned[sl] = ingress[TILES-1-sl];

		// All sources now represent the same issue. Destination d takes source (d-shift) mod S.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				switched <= '0;
			end
			else if(advance && !aligned[0].valid)begin
				switched <= '0;
			end
			else if(advance)begin
				switched <= aligned[(sl + TILES - int'(aligned[0].shift)) % TILES];
			end
		end
		beat_t egress [0:sl];
		assign egress[0] = switched;
		for(genvar d = 1; d <= sl; d++)begin : gen_output_delay
			always_ff @(posedge clk_i or negedge rst_ni) begin
				if(!rst_ni)begin
					egress[d] <= '0;
				end
				else if(advance)begin
					egress[d] <= egress[d-1];
				end
			end
		end
		assign outgoing[sl] = egress[sl];

		// Independent T/P outputs may coexist on distinct physical byte streams.
		always_comb begin
			write_collision[sl] = 1'b0;
			for(integer tp = 0; tp < 2; tp++)begin
				for(integer pp = 0; pp < 2; pp++)begin
					if(emit_valid[PORT+tp] && emit_valid[PORT+2+pp])begin
						write_collision[sl] |= emit_selector[(PORT+tp)*6+:6] == emit_selector[(PORT+2+pp)*6+:6];
					end
				end
			end
		end
	end

	// SR injection is observable after the same edge that sampled the old T array and P egress.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			write_valid_o <= '0;
		end
		else begin
			write_valid_o <= (advance && !(|capture_fault) && !(|write_collision)) ? emit_valid : '0;
		end
	end
	always_ff @(posedge clk_i) begin
		if(advance)begin
			write_selector_o <= emit_selector;
			write_data_o <= emit_data;
		end
	end
endmodule
