// Shared ROW frontend, reduced product profile (2026-11-11).
// Historical build_shared_frontend.py must not overwrite this maintained file.
`timescale 1ns / 1ps
// Version 1 module-level interface, NOT an ICU instruction encoding.
// All inputs are sampled at the active edge. No ready, retry or hidden queue.
// A capture and a P access may occur together to different slots.
module sxm_triangle_row_frontend #(
	parameter integer T = 4,
	parameter integer TIMER_BITS = 16,
	parameter integer COMPAT_STORAGE = 0,
	parameter integer PORT_STREAMS = 16,  // 32 enables FP32 Block8 output
	localparam integer TW = $clog2(T),
	localparam integer SLOTS = T * (T + 1) / 2
) (
	input wire clk_i,
	rst_ni,
	// op 1: context, 2: private tile config, 3: reserve input stripe.
	// op3 data[7:0] is a source-slot mask (0 means all T for C814).
	// Explicit partial reservation lets a single vector finish independently.
	input wire ctrl_valid_i,
	input wire [1:0] ctrl_op_i,
	input wire ctrl_ctx_i,
	input wire [2:0] ctrl_index_i,
	input wire [127:0] ctrl_data_i,

	// Capture consumes byte streams for one input row in a reserved source slot.
	input wire cap_valid_i,
	cap_ctx_i,
	input wire [2:0] cap_tile_i,
	cap_group_i,
	input wire [3:0] cap_row_i,  // 0..7 row; complete-block input is rejected

	// P reads a full block or stages a row for the tagged output program.
	input wire p_valid_i,
	p_ctx_i,
	input wire [2:0] p_dest_i,
	p_source_i,
	input wire [3:0] p_row_i,  // 8 = block; 9..15 = consume row 0..6
	input wire p_paired_i,
	p_branch_i,
	input wire [5:0] p_sequence_i,
	// Finite per-tile output program. First send = launch + delay + 1.
	input wire [T-1:0] run_valid_i,
	input wire run_ctx_i,
	input wire [TIMER_BITS-1:0] run_delay_i,
	run_interval_i,
	input wire [5:0] run_count_i,
	run_sequence_i,

	// Per-Tile SR selectors and byte-lane data. A valid consume bit removes the selected input stream.
	output reg [T*PORT_STREAMS*6-1:0] sr_read_req_o,
	input wire [T*PORT_STREAMS-1:0] sr_read_valid_i,
	input wire [T*PORT_STREAMS*64-1:0] sr_read_data_i,
	output reg [T*PORT_STREAMS-1:0] sr_consume_o,
	output reg [T*PORT_STREAMS-1:0] sr_write_valid_o,
	output reg [T*PORT_STREAMS*6-1:0] sr_write_sel_o,
	output reg [T*PORT_STREAMS*64-1:0] sr_write_data_o,
	output reg [3:0] fault_o,  // ctrl, capture, P, output program
	output wire busy_o,
	// Exclusive legacy view of the first T slots. No extra payload registers.
	// The enclosing SXM shell arbitrates ownership before enabling these writes.
	input wire [T*8-1:0] compat_write_rows_i,
	input wire [T*1024-1:0] compat_write_data_i,
	output wire [T*1024-1:0] compat_read_data_o,

	// Shared pool carries 8 rows of 8 padded 32-bit elements per physical slot.
	input wire [SLOTS*2048-1:0] pool_read_i,
	output reg [SLOTS*8-1:0] pool_write_rows_o,
	output reg [SLOTS*2048-1:0] pool_write_data_o
);
	// context: selectors[95:0], epoch[111:96], mode[113:112]
	// (0 matrix,1 vector; 2/3 rejected), fp32[114], layout[115],
	// mirror[116], unused-RHS alias[117]; [127:118] reserved zero.
	// tile: output selectors[95:0], 8x3 lane map[119:96], group[122:120].
	reg [127:0] context_q[0:1];
	reg [127:0] tile_q[0:1][0:T-1];
	reg [1:0] context_valid_q;
	reg [T-1:0] tile_valid_q[0:1];
	// The pool is a combinational [column][slot][row] view, not a second payload array.
	wire [31:0] data_q[0:7][0:SLOTS-1][0:7];

	// Pool[slot][row][column] = data_q[column][slot][row].
	for (genvar slot_view = 0; slot_view < SLOTS; slot_view++)
		for (genvar q_view = 0; q_view < 8; q_view++)
			for (genvar r_view = 0; r_view < 8; r_view++)
				assign data_q[q_view][slot_view][r_view] = pool_read_i[slot_view*2048+(r_view*8+q_view)*32+:32];
	for (genvar ct = 0; ct < T; ct = ct + 1) begin : g_compat_view
		for (genvar cq = 0; cq < 8; cq = cq + 1) begin : g_q
			for (genvar cl = 0; cl < 8; cl = cl + 1) begin : g_lane
				for (genvar cb = 0; cb < 2; cb = cb + 1) begin : g_byte
					assign compat_read_data_o[ct*1024+(cq*2+cb)*64+cl*8+:8] =
			(COMPAT_STORAGE!=0) ? data_q[cq][ct][cl][cb*8+:8] : 8'b0;
				end
			end
		end
	end

	// Reservation tracks slot owner, written rows, consumed rows and the claimed output Tile.
	reg [SLOTS-1:0] slot_valid_q, slot_owner_q, slot_claimed_q;
	reg [7:0] written_q[0:SLOTS-1], read_q[0:SLOTS-1];
	reg [TW-1:0] slot_dest_q[0:SLOTS-1];

	// The P row latch precedes the per-destination pair buffer and its sequence tag.
	reg [511:0] pipe_data_q;
	reg pipe_valid_q, pipe_ctx_q;
	reg [TW-1:0] pipe_dest_q;
	reg [1:0] pipe_branches_q;
	reg [511:0] pair_data_q[0:T-1];
	reg [1:0] pair_fill_q[0:T-1], pair_ready_q[0:T-1];
	reg [T-1:0] pair_ctx_q;
	reg [5:0] pair_sequence_q[0:T-1];

	// Each destination runs an independent launch timer, interval and remaining-row count.
	reg [T-1:0] run_active_q, run_ctx_q, high_q;
	reg [TIMER_BITS-1:0] timer_q[0:T-1], interval_q[0:T-1];
	reg [5:0] remaining_q[0:T-1], sequence_q[0:T-1];

	function automatic integer sid(input bit cx, input integer a, s);
		integer ss, aa;
		begin
			// Both operands are bounded Tile IDs. Elaborate a constant truth table,
			// not a general 32-bit variable divider/modulo datapath.
			sid = 0;
			for (ss = 0; ss < T; ss = ss + 1)
				for (aa = 0; aa < T; aa = aa + 1)
					if(s == ss && a == aa)begin
						sid = ss * (ss + 1) / 2 + aa % (ss + 1);
					end
		end
	endfunction

	// Matrix output uses [input column=q][input row=lane_map[lane]]; vector output uses input row zero.
	function automatic [31:0] value_at(input integer sl, cx, d, q, lane);
		integer g;
		begin
			g = int'(tile_q[cx][d][96+3*lane+:3]);
			case (context_q[cx][113:112])
				0: value_at = data_q[q][sl][g];
				1: value_at = data_q[g][sl][0];
				default: value_at = 0;
			endcase
		end
	endfunction

	// Full FP32 blocks occupy physical streams 0..31. The upper selectors
	// are wires, not another private register file. Lower 16 remain general.
	function automatic [5:0] selector_at(input [127:0] cfg, input integer n);
		selector_at = n < 16 ? cfg[n*6+:6] : {cfg[5], 5'(n)};
	endfunction
	function automatic bit full_block_selectors(input [127:0] cfg);
		full_block_selectors = 1;
		for (integer n = 0; n < 16; n = n + 1)
			if(cfg[n*6+:6] != {cfg[5], 5'(n)})begin
				full_block_selectors = 0;
			end

	endfunction
	for (genvar rt = 0; rt < T; rt = rt + 1) begin : g_read_selector
		for (genvar rs = 0; rs < PORT_STREAMS; rs = rs + 1) begin : g_stream
			always @* sr_read_req_o[(rt*PORT_STREAMS+rs)*6+:6] = selector_at(context_q[cap_ctx_i], rs);
		end
	end
	reg [1:0] refs;
	reg ctrl_ok, cap_ok, p_ok, p_block, p_release;
	reg [T-1:0] start_ok, send_ok;
	reg [511:0] p_data;
	reg [7:0] p_mask;
	reg [1:0] p_branches;
	integer cs, ps, qrow, planes, needed, c, d, s, i, j, r, q, l, b, st;
	reg [31:0] word_value;
	integer ref_s, ref_d;

	// Hold context references until reservations, the P pipe, buffered pairs and RUN all release them.
	always @* begin
		refs = 0;
		for (ref_s = 0; ref_s < SLOTS; ref_s = ref_s + 1)
			if(slot_valid_q[ref_s])begin
				refs[slot_owner_q[ref_s]] = 1;
			end

		if(pipe_valid_q)begin
			refs[pipe_ctx_q] = 1;
		end

		for (ref_d = 0; ref_d < T; ref_d = ref_d + 1) begin
			if(pair_fill_q[ref_d] != 0)begin
				refs[pair_ctx_q[ref_d]] = 1;
			end

			if(run_active_q[ref_d])begin
				refs[run_ctx_q[ref_d]] = 1;
			end
		end
	end

	// Check control, capture and P together so same-cycle slot conflicts cannot consume input.
	// Build SR outputs from the due RUN pair or direct full-block P, and report a fault on the issuing cycle.
	always @* begin
		ctrl_ok = 1;
		if(ctrl_valid_i)begin
			case (ctrl_op_i)
				1: begin
					ctrl_ok=!refs[ctrl_ctx_i] && ctrl_data_i[127:118]==0 &&
			ctrl_data_i[113:112]<=1 && (!ctrl_data_i[117] || ctrl_data_i[116]);
					for (i = 0; i < 16; i = i + 1)
						for (j = 0; j < i; j = j + 1)
							if(ctrl_data_i[6*i+:6] == ctrl_data_i[6*j+:6])begin
								ctrl_ok = 0;
							end
				end
				2: begin
					ctrl_ok=context_valid_q[ctrl_ctx_i] && !refs[ctrl_ctx_i] &&
			int'(ctrl_index_i)<T && ctrl_data_i[127:123]==0 && int'(ctrl_data_i[122:120])<T;
					for (i = 0; i < 16; i = i + 1)
						for (j = 0; j < i; j = j + 1)
							if(ctrl_data_i[6*i+:6] == ctrl_data_i[6*j+:6])begin
								ctrl_ok = 0;
							end

					// Group map is checked when reserving, after all tiles are configured.
				end
				3: begin
					ctrl_ok=context_valid_q[ctrl_ctx_i] && (&tile_valid_q[ctrl_ctx_i]) && int'(ctrl_index_i)<T &&
			ctrl_data_i[127:8]==0 && (int'(ctrl_data_i[7:0])>>T)==0;
					for (i = 0; i < T; i = i + 1) begin
						if((ctrl_data_i[7:0] == 0 || ctrl_data_i[i]) && slot_valid_q[sid(
								ctrl_ctx_i, int'(ctrl_index_i), i
							)]) begin
							ctrl_ok = 0;
						end

						for (j = 0; j < i; j = j + 1)
							if(tile_q[ctrl_ctx_i][i][122:120] == tile_q[ctrl_ctx_i][j][122:120])begin
								ctrl_ok = 0;
							end
					end
				end
				default: ctrl_ok = 0;
			endcase
			if(ctrl_op_i!=3 && ((cap_valid_i && cap_ctx_i==ctrl_ctx_i) ||
		 (p_valid_i && p_ctx_i==ctrl_ctx_i) || (|run_valid_i && run_ctx_i==ctrl_ctx_i)))  begin
				ctrl_ok = 0;
			end
		end

		// A legal CAP requires every requested byte stream. Invalid or conflicting CAP never consumes a partial row.
		sr_consume_o = 0;
		cs = sid(cap_ctx_i, int'(cap_group_i), int'(cap_tile_i));
		planes = context_q[cap_ctx_i][114] ? 4 : 2;
		needed = planes;
		cap_ok = context_valid_q[cap_ctx_i] && int'(cap_tile_i) < T && int'(cap_group_i) < T && cap_row_i < 8;
		if(cap_ok)begin
			cap_ok = slot_valid_q[cs] && slot_owner_q[cs] == cap_ctx_i && !slot_claimed_q[cs];
			if(context_q[cap_ctx_i][113:112] != 0 && cap_row_i != 0)begin
				cap_ok = 0;
			end

			for (i = 0; i < PORT_STREAMS; i = i + 1)
				if(i < needed && !sr_read_valid_i[cap_tile_i*PORT_STREAMS+i])begin
					cap_ok = 0;
				end
		end
		if(cap_valid_i && cap_ok)begin
			for (i = 0; i < PORT_STREAMS; i = i + 1)
				if(i < needed)begin
					sr_consume_o[cap_tile_i*PORT_STREAMS+i] = 1;
				end
		end


		// P cannot read a slot being captured on the same cycle; a row P also reserves the pair-buffer branch.
		ps = 0;
		qrow = (p_row_i >= 9) ? int'(p_row_i) - 9 : int'(p_row_i);
		p_block = (p_row_i == 8);
		p_mask = 0;
		p_data = 0;
		p_branches = p_paired_i ? 2'b11 : (p_branch_i ? 2'b10 : 2'b01);
		p_ok = context_valid_q[p_ctx_i] && int'(p_dest_i) < T && int'(p_source_i) < T;
		if(p_ok)begin
			ps = sid(p_ctx_i, int'(tile_q[p_ctx_i][p_dest_i[TW-1:0]][122:120]), int'(p_source_i));
			p_ok=slot_valid_q[ps] && slot_owner_q[ps]==p_ctx_i &&
		(context_q[p_ctx_i][113:112]==0 ? written_q[ps]==255 : written_q[ps][0]);
			if(slot_claimed_q[ps] && slot_dest_q[ps] != p_dest_i[TW-1:0])begin
				p_ok = 0;
			end

			if(cap_valid_i && cap_ok && cs == ps)begin
				p_ok = 0;
			end

			if(p_block)begin
				if((context_q[p_ctx_i][114] && (PORT_STREAMS < 32 || !full_block_selectors(
						tile_q[p_ctx_i][p_dest_i[TW-1:0]]
					))) || context_q[p_ctx_i][113:112] == 1 || context_q[p_ctx_i][116] || p_paired_i ||
						pair_fill_q[p_dest_i[TW-1:0]] != 0 || run_active_q[p_dest_i[TW-1:0]]) begin
					p_ok = 0;
				end

				p_mask = 255;
			end
			else begin
				if(qrow > 7 || (context_q[p_ctx_i][113:112] == 1 && qrow != 0))begin
					p_ok = 0;
				end

				if(p_paired_i && (p_row_i>6 || p_row_i[0] || context_q[p_ctx_i][113:112]!=0 || !context_q[p_ctx_i][116]))begin
					p_ok = 0;
				end

				if(!context_q[p_ctx_i][116] && (p_branch_i || p_paired_i))begin
					p_ok = 0;
				end

				p_mask = p_paired_i ? (8'd3 << qrow) : (8'd1 << qrow);
				if(p_paired_i && (read_q[ps] & p_mask) != 0)begin
					p_ok = 0;
				end

				if((pair_fill_q[p_dest_i[TW-1:0]] & p_branches) != 0)begin
					p_ok = 0;
				end

				if(pair_fill_q[p_dest_i[TW-1:0]]!=0 &&
		   (pair_ctx_q[p_dest_i[TW-1:0]]!=p_ctx_i || pair_sequence_q[p_dest_i[TW-1:0]]!=p_sequence_i))  begin
					p_ok = 0;
				end

				for (b = 0; b < 2; b = b + 1)
					for (l = 0; l < 8; l = l + 1)
						if(p_branches[b])begin
							p_data[b*256+l*32+:32] =
								value_at(ps, int'(p_ctx_i), int'(p_dest_i), qrow + (p_paired_i ? b : 0), l);
						end
			end
		end
		p_release=p_block || (p_paired_i ? ((read_q[ps]|p_mask)==255) :
	  (p_row_i==7 || p_row_i>=9 || context_q[p_ctx_i][113:112]==1));

		// A scheduled RUN must find the expected sequence at its deadline. Mirrored FP32 sends low then high half.
		sr_write_valid_o = 0;
		sr_write_sel_o = 0;
		sr_write_data_o = 0;
		start_ok = 0;
		send_ok = 0;
		word_value = 0;
		st = 0;
		fault_o = 0;
		fault_o[0] = ctrl_valid_i && !ctrl_ok;
		fault_o[1] = cap_valid_i && !cap_ok;
		fault_o[2] = p_valid_i && !p_ok;
		for (d = 0; d < T; d = d + 1) begin
			c = int'(run_ctx_q[d]);
			start_ok[d]=!run_active_q[d] && context_valid_q[run_ctx_i] && tile_valid_q[run_ctx_i][d] &&
		run_count_i!=0 && run_interval_i>=2 && ({1'b0,run_sequence_i}+{1'b0,run_count_i})<=64;
			if(run_valid_i[d] && !start_ok[d])begin
				fault_o[3] = 1;
			end

			for (i = 0; i < PORT_STREAMS; i = i + 1)
				sr_write_sel_o[(d*PORT_STREAMS+i)*6+:6] = selector_at(tile_q[c][d], i);
			if(run_active_q[d] && (timer_q[d] == 0 || high_q[d]))begin
				send_ok[d]=pair_ctx_q[d]==run_ctx_q[d] && pair_sequence_q[d]==sequence_q[d] &&
		  (context_q[c][116] ? pair_ready_q[d]==3 : pair_ready_q[d][0]);
				if(!send_ok[d])begin
					fault_o[3] = 1;
				end

				if(send_ok[d])begin
					for (b = 0; b < 2; b = b + 1)
						for (q = 0; q < 4; q = q + 1) begin
							if(context_q[c][116])begin
								st = b * 2 + (q % 2);
								if(q < 2)begin
									sr_write_valid_o[d*PORT_STREAMS+st] = 1;
									for (l = 0; l < 8; l = l + 1)
										sr_write_data_o[(d*PORT_STREAMS+st)*64+l*8+:8]=pair_data_q[d][b*256+l*32+16*high_q[d]+q*8+:8];
									if(context_q[c][117])begin
										sr_write_valid_o[d*PORT_STREAMS+st+4] = 1;
										sr_write_data_o[(d*PORT_STREAMS+st+4)*64+:64]=sr_write_data_o[(d*PORT_STREAMS+st)*64+:64];
									end
								end
							end
							else if(b == 0 && q < (context_q[c][114] ? 4 : 2))begin
								sr_write_valid_o[d*PORT_STREAMS+q] = 1;
								for (l = 0; l < 8; l = l + 1)
									sr_write_data_o[(d*PORT_STREAMS+q)*64+l*8+:8] = pair_data_q[d][l*32+q*8+:8];
							end
						end
				end
			end
		end

		// Full-block P bypasses the row pair buffer. Stream index is row*bytes_per_element + byte_plane.
		if(p_valid_i && p_ok && p_block)begin
			for (d = 0; d < T; d = d + 1)
				if(int'(p_dest_i) == d)begin
					for (i = 0; i < PORT_STREAMS; i = i + 1) begin
						sr_write_sel_o[(d*PORT_STREAMS+i)*6+:6] = selector_at(tile_q[p_ctx_i][p_dest_i[TW-1:0]], i);
						if(i < (context_q[p_ctx_i][114] ? 32 : 16))begin
							sr_write_valid_o[d*PORT_STREAMS+i] = 1;
						end
					end
				end
			for (r = 0; r < 8; r = r + 1)
				for (l = 0; l < 8; l = l + 1) begin
					word_value = value_at(ps, int'(p_ctx_i), int'(p_dest_i), r, l);
					for (d = 0; d < T; d = d + 1)
						if(int'(p_dest_i) == d)begin
							for (q = 0; q < 4; q = q + 1) begin
								if(context_q[p_ctx_i][114])begin
									if(r * 4 + q < PORT_STREAMS)begin
										sr_write_data_o[(d*PORT_STREAMS+r*4+q)*64+l*8+:8] = word_value[q*8+:8];
									end
								end
								else if(q < 2)begin
									sr_write_data_o[(d*PORT_STREAMS+r*2+q)*64+l*8+:8] = word_value[q*8+:8];
								end
							end
						end
				end
		end
	end
	assign busy_o = (|slot_valid_q) || pipe_valid_q || (|run_active_q) || (|refs);


	integer wr_slot, wr_row, wr_lane, wr_plane;
	reg [31:0] wr_word;

	// A legal CAP scatters one row to the selected physical slot.
	// Pool[slot][row][lane].byte[plane] = Read[cap_tile][plane][lane].
	always @* begin
		pool_write_rows_o = 0;
		pool_write_data_o = 0;
		wr_word = 0;
		for (wr_slot = 0; wr_slot < SLOTS; wr_slot = wr_slot + 1)
			if(cap_valid_i && cap_ok && cs == wr_slot)begin
				for (wr_row = 0; wr_row < 8; wr_row = wr_row + 1)
					if(wr_row == int'(cap_row_i))begin
						pool_write_rows_o[wr_slot*8+wr_row] = 1;
						for (wr_lane = 0; wr_lane < 8; wr_lane = wr_lane + 1) begin
							wr_word = 0;
							for (wr_plane = 0; wr_plane < 4; wr_plane = wr_plane + 1)
								if(wr_plane < planes)begin
									wr_word[wr_plane*8+:8] = sr_read_data_i[(cap_tile_i*PORT_STREAMS+wr_plane)*64+wr_lane*8+:8];
								end

							pool_write_data_o[wr_slot*2048+(wr_row*8+wr_lane)*32+:32] = wr_word;
						end
					end
			end
	end

	integer x, y, z, branch, pl, rr, slot;
	reg [31:0] incoming;

	// Commit context/slot ownership, move the P row to its pair buffer, then advance each finite RUN.
	// A missing due pair stops RUN with the combinational fault above; no late retry is generated.
	always @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			context_valid_q <= 0;
			slot_valid_q <= 0;
			slot_owner_q <= 0;
			slot_claimed_q <= 0;
			pipe_valid_q <= 0;
			pipe_ctx_q <= 0;
			pipe_dest_q <= 0;
			pipe_branches_q <= 0;
			pair_ctx_q <= 0;
			run_active_q <= 0;
			run_ctx_q <= 0;
			high_q <= 0;
			for (x = 0; x < 2; x = x + 1) begin
				context_q[x] <= 0;
				tile_valid_q[x] <= 0;
				for (y = 0; y < T; y = y + 1) tile_q[x][y] <= 0;
			end
			for (x = 0; x < SLOTS; x = x + 1) begin
				written_q[x] <= 0;
				read_q[x] <= 0;
				slot_dest_q[x] <= 0;
			end
			for (x = 0; x < T; x = x + 1) begin
				pair_fill_q[x] <= 0;
				pair_ready_q[x] <= 0;
				pair_sequence_q[x] <= 0;
				timer_q[x] <= 0;
				interval_q[x] <= 0;
				remaining_q[x] <= 0;
				sequence_q[x] <= 0;
			end
		end
		else begin
			pipe_valid_q <= 0;
			if(pipe_valid_q)begin
				for (branch = 0; branch < 2; branch = branch + 1)
					if(pipe_branches_q[branch])begin
						pair_data_q[pipe_dest_q][branch*256+:256] <= pipe_data_q[branch*256+:256];
						pair_ready_q[pipe_dest_q][branch] <= 1;
					end
			end
			if(ctrl_valid_i && ctrl_ok)begin
				case (ctrl_op_i)
					1: begin
						context_q[ctrl_ctx_i] <= ctrl_data_i;
						context_valid_q[ctrl_ctx_i] <= 1;
						tile_valid_q[ctrl_ctx_i] <= 0;
					end
					2: begin
						tile_q[ctrl_ctx_i][ctrl_index_i[TW-1:0]] <= ctrl_data_i;
						tile_valid_q[ctrl_ctx_i][ctrl_index_i[TW-1:0]] <= 1;
					end
					3:
					for (x = 0; x < T; x = x + 1)
						if(ctrl_data_i[7:0] == 0 || ctrl_data_i[x])begin
							slot = sid(ctrl_ctx_i, int'(ctrl_index_i), x);
							slot_valid_q[slot] <= 1;
							slot_owner_q[slot] <= ctrl_ctx_i;
							slot_claimed_q[slot] <= 0;
							written_q[slot] <= 0;
							read_q[slot] <= 0;
						end
				endcase
			end

			if(cap_valid_i && cap_ok)begin
				for (rr = 0; rr < 8; rr = rr + 1)
					if(rr == int'(cap_row_i))begin
						written_q[cs][rr] <= 1;
					end
			end
			if(p_valid_i && p_ok)begin
				slot_claimed_q[ps] <= 1;
				slot_dest_q[ps] <= p_dest_i[TW-1:0];
				read_q[ps] <= read_q[ps] | p_mask;
				if(p_release)begin
					slot_valid_q[ps] <= 0;
				end

				if(!p_block)begin
					pipe_valid_q <= 1;
					pipe_data_q <= p_data;
					pipe_dest_q <= p_dest_i[TW-1:0];
					pipe_ctx_q <= p_ctx_i;
					pipe_branches_q <= p_branches;
					pair_fill_q[p_dest_i[TW-1:0]] <= pair_fill_q[p_dest_i[TW-1:0]] | p_branches;
					pair_ctx_q[p_dest_i[TW-1:0]] <= p_ctx_i;
					pair_sequence_q[p_dest_i[TW-1:0]] <= p_sequence_i;
				end
			end
			for (x = 0; x < T; x = x + 1) begin
				if(run_valid_i[x] && start_ok[x])begin
					run_active_q[x] <= 1;
					run_ctx_q[x] <= run_ctx_i;
					timer_q[x] <= run_delay_i;
					interval_q[x] <= run_interval_i;
					remaining_q[x] <= run_count_i;
					sequence_q[x] <= run_sequence_i;
					high_q[x] <= 0;
				end
				else if(run_active_q[x])begin
					if(timer_q[x] != 0 && !high_q[x])begin
						timer_q[x] <= timer_q[x] - 1'b1;
					end
					else if(!send_ok[x])begin
						run_active_q[x] <= 0;
					end  // explicit fault, never retry
					else if(context_q[run_ctx_q[x]][114] && context_q[run_ctx_q[x]][116] && !high_q[x])begin
						high_q[x] <= 1;
					end
					else begin
						high_q[x] <= 0;
						pair_fill_q[x] <= 0;
						pair_ready_q[x] <= 0;
						if(remaining_q[x] == 1)begin
							run_active_q[x] <= 0;
						end
						else begin
							remaining_q[x] <= remaining_q[x] - 1'b1;
							sequence_q[x] <= sequence_q[x] + 1'b1;
							timer_q[x] <= interval_q[x] - (high_q[x] ? 2 : 1);
						end
					end
				end
			end
		end
	end
`ifndef SYNTHESIS
	initial
		if((T!=2 && T!=4 && T!=8) || TIMER_BITS<2 || TIMER_BITS>24 || (PORT_STREAMS!=16 && PORT_STREAMS!=32))
	 begin
			$fatal(1, "unsupported SXM row geometry/timer width");
		end

`endif
endmodule
