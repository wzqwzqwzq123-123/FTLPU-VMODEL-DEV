// Private program storage and decoder contexts of ONE actual MEM or MXM queue.
// Each slot can be fetched and primed while the other dispatches. A selected
// queue runs on its own segment clock; QCTL enable stalls that clock only.
module lpu_miu_icu_target
	import lpu_miu_cfg_pkg::*;
#(
	parameter int LANES = 2,
	KIND = 0,
	ID = 0,
	QUEUE_KIND = 0,
	DEPTH = 320,
	CTX = 4,
	ROW_BITS = 10,
	parameter bit PP = 1,
	localparam int S = PP ? 2 : 1,
	W = KIND == 0 ? 96 : 128,
	localparam int AW = $clog2(DEPTH),
	A = $clog2((DEPTH + 1) / 2),
	CW = $clog2(DEPTH + 1)
) (
	input logic clk_i,
	input logic rst_ni,

	// Instruction mover requests and per-lane target acknowledgements.
	input iport_t [LANES-1:0] port,
	output iack_t [LANES-1:0] ack,

	// Slot promotion and scheduled instruction issue.
	input logic enable,
	input logic safe_edge,
	input logic issue_ready,
	output logic issue,
	output logic [48:0] op,
	output logic [31:0] stamp,
	output logic running,
	output logic fault,
	output logic flip
);
	typedef enum logic [2:0] {
		FREE,
		FILL,
		SEALED,
		WARM,
		PRIMED,
		ACTIVE,
		BAD
	} state_t;
	state_t st[S];
	logic sel, sel_valid;
	logic [17:0] next_word[S], limit[S];
	logic [S-1:0] prefix, dec_fault, drained, iv, observed_fault;
	logic [48:0] inst[S];
	logic [31:0] tick, phase[S];
	logic [S-1:0] run_slot;
	logic [S-1:0] start, write_word, seal, warm, promote, poison;
	// ci[slot] and wi[slot] select the command and word-write lanes; -1 means no requester.
	int ci[S], wi[S];
	logic [LANES-1:0] hit;
	logic newsel;
	logic [LANES-1:0] owner[S];

	// Route accepted commands and word writes to a target slot; report illegal slot transitions to the requesting lane.
	always_comb begin
		ack = '0;
		hit = 0;
		start = 0;
		write_word = 0;
		seal = 0;
		warm = 0;
		promote = 0;
		poison = 0;
		newsel = 0;
		for(int i = 0; i < LANES; i++)begin
			hit[i] = port[i].d.kind == KIND && port[i].d.queue_id == ID;
			ack[i].hit = hit[i];
			ack[i].executing = sel_valid && (!drained[sel] || !safe_edge);
			if(port[i].inspect == {4'(KIND), 8'(ID)})begin
				ack[i].status[31] = 1;
				ack[i].status[7:6] = {sel_valid, sel};
				ack[i].status[8] = ack[i].executing;
				ack[i].status[9] = safe_edge;
				ack[i].status[10] = fault;
				for(int s = 0; s < S; s++)begin
					ack[i].status[s*3+:3] = st[s];
				end
			end
			if(hit[i] && int'(port[i].d.slot) >= S)begin
				ack[i].ready = 1;
				ack[i].err = 1;
				ack[i].wready = 1;
				ack[i].werr = 1;
			end
		end
		for(int s = 0; s < S; s++)begin
			ci[s] = -1;
			wi[s] = -1;
			for(int i = 0; i < LANES; i++)begin
				if(hit[i] && int'(port[i].d.slot) == s)begin
					if(port[i].cmd && ci[s] < 0)begin
						ci[s] = i;
					end
					if(port[i].wr && wi[s] < 0)begin
						wi[s] = i;
					end
					if(port[i].abort_slot && owner[s][i] && st[s] == FILL)begin
						poison[s] = 1;
					end
				end
			end
			if(wi[s] >= 0)begin
				int i;
				i = wi[s];
				ack[i].wready = 1;
				ack[i].werr = !owner[s][i] || st[s] != FILL || !(port[i].wc inside {1, 2}) ||
					{1'b0, port[i].wa} != next_word[s] || next_word[s] + port[i].wc > limit[s];
				write_word[s] = !ack[i].werr;
				poison[s] |= ack[i].werr && st[s] == FILL && owner[s][i];
			end
			if(ci[s] >= 0)begin
				int i;
				i = ci[s];
				ack[i].ready = 1;
				case (port[i].d.opcode)
					LOAD_IMEM: begin
						ack[i].err = !(st[s] inside {FREE, BAD} ||
										(!PP && st[s] == ACTIVE && drained[s] && safe_edge)) || port[i].d.fmt128 !=
							(KIND != 0) || port[i].d.words == 0 || int'(port[i].d.base) + int'(port[i].d.words) > DEPTH;
						start[s] = !ack[i].err;
						if(ack[i].err && st[s] inside {FREE, BAD})begin
							poison[s] = 1;
						end
					end
					SEAL_SLOT: begin
						ack[i].err = st[s] != FILL || next_word[s] != limit[s];
						seal[s] = !ack[i].err;
					end
					PRIME_SLOT: begin
						ack[i].err = !(st[s] inside {SEALED, WARM}) || dec_fault[s];
						warm[s] = st[s] == SEALED && !ack[i].err;
						ack[i].ready = ack[i].err || (st[s] == WARM && prefix[s]);
					end
					ARM_SLOT_SWAP: begin
						ack[i].err = st[s] != PRIMED || observed_fault[s];
						ack[i].ready = ack[i].err ||
							(enable && (!sel_valid || (drained[sel] && safe_edge)) && !(|promote));
						if(ack[i].ready && !ack[i].err)begin
							promote[s] = 1;
							newsel = 1'(s);
						end
					end
					default: ack[i].err = 1;
				endcase
			end
		end
	end
	assign flip = |promote;
	wire selected = flip ? newsel : sel;
	assign running = (sel_valid || flip) && !(drained[selected] && !flip);
	assign fault = sel_valid && dec_fault[sel];
	assign issue = (sel_valid || flip) && iv[selected];
	assign op = inst[selected];
	assign stamp = phase[selected];

	// Select the promoted slot and maintain its execution cycle counter.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			sel <= 0;
			sel_valid <= 0;
			tick <= 0;
		end
		else if(flip)begin
			sel <= newsel;
			sel_valid <= 1;
			tick <= 1;
		end
		else if(sel_valid && start[sel])begin
			sel_valid <= 0;
			tick <= 0;
		end
		else if(sel_valid && enable && !drained[sel])begin
			tick <= tick + 1'b1;
		end
	end
	for(genvar s = 0; s < S; s++)begin : g_slot
		wire [W-1:0] word_q;
		logic [17:0] rd;
		logic valid_q, last_q, word_ready, decoder_done, decoder_idle;
		logic reset_q;

		// Latch a decoder fault for this slot until its next start or local decoder reset.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				observed_fault[s] <= 0;
			end
			else if(start[s] || reset_q)begin
				observed_fault[s] <= 0;
			end
			else begin
				observed_fault[s] <= dec_fault[s];
			end
		end
		assign drained[s] = rd == limit[s] && !valid_q && decoder_done && decoder_idle;
		assign run_slot[s] = enable && (sel_valid || flip) && selected == s && !observed_fault[s] && !drained[s];
		wire [31:0] cycle = flip ? 0 : tick;
		wire decoder_rst = rst_ni && !reset_q;
		if(KIND == 0)begin : g_mem
			logic [31:0] native_op;

			lpu_mem_macro_frontend #(
				.PACKED_MEM_ROW_BITS(ROW_BITS),
				.ACTIVE_CONTEXTS(CTX)
			) dec (
				.clk_i,
				.rst_ni(decoder_rst),
				.run_i(run_slot[s]),
				.prime_i((st[s] inside {WARM, PRIMED}) && !run_slot[s]),
				.schedule_cycle_i(cycle),
				.fetch_word_valid_i(valid_q),
				.fetch_word_ready_o(word_ready),
				.fetch_word_i(word_q),
				.fetch_word_last_i(last_q),
				.mem_issue_valid_o(iv[s]),
				.mem_issue_ready_i(issue_ready),
				.mem_issue_instruction_o(native_op),
				.mem_issue_cycle_o(phase[s]),
				.decoder_done_o(decoder_done),
				.idle_o(decoder_idle),
				.prime_ready_o(prefix[s]),
				.word_fifo_level_o(),
				.context_fifo_level_o(),
				.active_count_o(),
				.fault_code_o(),
				.fault_o(dec_fault[s])
			);
			assign inst[s] = 49'(native_op);
		end
		else begin : g_mxm

			lpu_mxm_macro_frontend #(
				.QUEUE_KIND(QUEUE_KIND),
				.ACTIVE_CONTEXTS(CTX)
			) dec (
				.clk_i,
				.rst_ni(decoder_rst),
				.run_i(run_slot[s]),
				.prime_i((st[s] inside {WARM, PRIMED}) && !run_slot[s]),
				.schedule_cycle_i(cycle),
				.fetch_word_valid_i(valid_q),
				.fetch_word_ready_o(word_ready),
				.fetch_word_i(word_q),
				.fetch_word_last_i(last_q),
				.issue_valid_o(iv[s]),
				.issue_ready_i(issue_ready),
				.issue_instruction_o(inst[s]),
				.issue_cycle_o(phase[s]),
				.decoder_done_o(decoder_done),
				.idle_o(decoder_idle),
				.prime_ready_o(prefix[s]),
				.word_fifo_level_o(),
				.context_fifo_level_o(),
				.active_count_o(),
				.fault_code_o(),
				.fault_o(dec_fault[s])
			);
		end

		// FILL owns both parity banks for loading. WARM/PRIMED/ACTIVE own fetch.
		wire fetch = rst_ni && (st[s] inside {WARM, PRIMED, ACTIVE}) &&
		             rd < limit[s] && (!valid_q || word_ready);
		wire iport_t wp = port[wi[s] < 0 ? 0 : wi[s]];
		wire [17:0] first = {1'b0, wp.wa};
		wire [17:0] second = first + 1'b1;
		wire [W-1:0] bank_q[2];
		logic read_parity_q;
		always_ff @(posedge clk_i) if (fetch) read_parity_q <= rd[0];
		assign word_q = bank_q[read_parity_q];
		for (genvar parity=0; parity<2; parity++) begin : g_parity
			wire first_here = first[0] == 1'(parity);
			wire wr = write_word[s] && (first_here || wp.wc == 2);
			wire re = fetch && rd[0] == 1'(parity);
			wire [A-1:0] addr = wr ? A'((first_here ? first : second) >> 1) : A'(rd >> 1);
			lpu_compiled_sp #(.WIDTH(W), .DEPTH((DEPTH+1)/2), .AW(A),
				.CELL_WORDS(KIND == 0 ? 1568 : 4096), .CELL_BITS(W)) u_imem (
				.clk_i, .enable_i(wr || re), .write_i(wr), .addr_i(addr),
				.data_i(first_here ? wp.wd[0+:W] : wp.wd[128+:W]), .data_o(bank_q[parity]));
		end

		// Track this slot's loading lane, next write address and exclusive end address.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				next_word[s] <= 0;
				limit[s] <= 0;
				owner[s] <= 0;
			end
			else begin
				if(write_word[s])begin
					next_word[s] <= next_word[s] + port[wi[s]].wc;
				end
				if(start[s])begin
					owner[s] <= LANES'(1) << ci[s];
					next_word[s] <= {1'b0, port[ci[s]].d.base};
					limit[s] <= 18'(port[ci[s]].d.base) + port[ci[s]].d.words;
				end
			end
		end

		// Advance the slot through loading, priming and execution; hold each fetched word until its decoder accepts it.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				st[s] <= FREE;
				reset_q <= 1;
				valid_q <= 0;
				rd <= 0;
			end
			else begin
				reset_q <= 0;
				if(valid_q && word_ready)begin
					valid_q <= 0;
				end
				if(fetch)begin
					rd <= rd + 1'b1;
					last_q <= rd + 1'b1 == limit[s];
					valid_q <= 1;
				end

				if(start[s])begin
					st[s] <= FILL;
					reset_q <= 1;
					valid_q <= 0;
					rd <= {1'b0, port[ci[s]].d.base};
				end
				else if(poison[s] || (dec_fault[s] && st[s] inside {WARM, PRIMED}))begin
					st[s] <= BAD;
					valid_q <= 0;
				end
				else if(seal[s])begin
					st[s] <= SEALED;
				end
				else if(warm[s])begin
					st[s] <= WARM;
				end
				else if(st[s] == WARM && ci[s] >= 0 && port[ci[s]].d.opcode == PRIME_SLOT && ack[ci[s]].ready &&
							!ack[ci[s]].err)begin
					st[s] <= PRIMED;
				end
				else if(promote[s])begin
					st[s] <= ACTIVE;
				end
				else if(flip && sel_valid && sel == s)begin
					st[s] <= FREE;
					valid_q <= 0;
				end
			end
		end
	end
endmodule
