// Multiple independent native LOAD contexts behind ONE MIU DATA sub_ch.
// Physical bursts return in client issue order; descriptors retire in ring order.
module lpu_miu_load_contexts
	import lpu_miu_cfg_pkg::*;
#(
	parameter int C = 3,
	V = 16,
	RT = 128,
	ROWS = 1024,
	BANKS = 104,
	OUT = 32,
	localparam int A = $clog2(RT),
	K = C < 2 ? 1 : $clog2(C)
) (
	input logic clk_i,
	input logic rst_ni,

	// Descriptor admission and weight window control.
	input logic offer,
	input d_desc_t d,
	output logic admit,
	output logic active,
	input logic [63:0] cycle_i,
	input logic [63:0] generation_i,
	input logic abort_expert,
	output logic [C-1:0] weight_live,
	output logic [C-1:0] expert_live,

	// Head-of-ring completion metadata.
	output logic result_slot,
	output logic result_last,
	output logic result_weight,
	output logic result_expert,
	output logic done,
	output logic error,
	output logic [7:0] signal_id,

	// DDR burst issue and ordered responses.
	output logic av,
	input logic ar,
	output rd_req_t ax,
	input logic rv,
	output logic rr,
	input rd_rsp_t r,

	// Per-context MEM bank requests and retirement.
	output logic [C-1:0] mv,
	input logic [C-1:0] mr,
	input logic [C-1:0] ret,
	input logic [C-1:0] me,
	output logic [C-1:0][6:0] bank,
	output logic [C-1:0][4:0] stream,
	output logic [C-1:0][14:0] row,
	output logic [C-1:0][V*8-1:0] payload
);
	logic [C-1:0] live, bad, finished;
	logic [K-1:0] head, tail, turn;
	logic [C-1:0] weight_q, expert_q, slot_q, last_q, killing, grant;
	logic [C-1:0][31:0] native_left;
	logic [C-1:0][63:0] first_q, limit_q, gen_q;
	assign weight_live = live & weight_q;
	assign expert_live = live & expert_q;
	assign result_weight = weight_q[head];
	assign result_expert = expert_q[head];
	assign result_slot = slot_q[head];
	assign result_last = last_q[head];
	logic [C-1:0][63:0] addr;
	logic [C-1:0][31:0] stride, todo;
	logic [C-1:0][14:0] step;
	logic [C-1:0][ 7:0] sig;
	logic [C-1:0][A:0] promised, level;
	logic [C-1:0][A-1:0] wp, rp;
	logic [C-1:0][ $clog2(OUT+1)-1:0] flight;
	logic [C-1:0][$clog2(18+V/8)-1:0] debt;

	function automatic logic [K-1:0] inc(logic [K-1:0] x);
		return x == C - 1 ? 0 : x + 1'b1;
	endfunction
	wire [64:0] last_addr = {1'b0, d.addr} + 65'(d.count - 1'b1) * 65'(d.stride) + V - 1;
	wire legal = d.count != 0 && d.count <= ROWS && d.row_step != 0 &&
		d.bank < BANKS && 64'(d.row) + 64'(d.count - 1'b1) * d.row_step < ROWS && d.addr % V == 0 &&
		(d.count == 1 || (d.stride != 0 && d.stride % V == 0)) && !last_addr[64];

	// Admit a descriptor only when the tail slot is free and its bank and stream are unclaimed.
	always_comb begin
		admit = !live[tail];
		for(int j = 0; j < C; j++)begin
			if(live[j] && (bank[j] == d.bank || stream[j] == d.stream))begin
				admit = 0;
			end
		end
	end
	wire start = offer && admit;
	assign active = |live;
	assign done = live[head] && finished[head];
	assign error = bad[head];
	assign signal_id = sig[head];
	typedef struct packed {
		logic [K-1:0] ctx;
		logic [7:0] nv;
		logic upper;
	} meta_t;
	meta_t pending, front;
	logic space, valid_meta;
	logic [7:0] consumed;
	wire af = av && ar;
	wire rf = rv && rr;
	assign rr = valid_meta;

	lpu_queue_fifo #(
		.DEPTH(OUT),
		.DATA_WIDTH($bits(meta_t))
	) orderq (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(af),
		.enqueue_ready_o(space),
		.enqueue_data_i(pending),
		.dequeue_valid_o(valid_meta),
		.dequeue_ready_i(rf && r.last),
		.dequeue_data_o(front),
		.level_o()
	);
	wire upper = front.upper && consumed == 0;
	wire [1:0] got = (V == 16 && !upper && int'(front.nv) - int'(consumed) > 1) ? 2 : 1;
	logic found;
	logic [K-1:0] chosen;
	logic [7:0] nv, beats;

	// Choose a live context and bound its burst by page, stride and available vector storage.
	always_comb begin
		found = 0;
		chosen = turn;
		nv = 0;
		beats = 0;
		for(int j = 0; j < C; j++)begin
			int c, n, offset, limit, b;
			c = int'(turn) + j;
			if(c >= C)begin
				c -= C;
			end
			offset = int'(addr[c][4:0]) / V;
			limit = MIU_MAX_BURST_BEATS * (32 / V) - offset;
			n = int'(todo[c]);
			if(n > limit)begin
				n = limit;
			end
			limit = (4096 - int'(addr[c][11:0])) / V;
			if(n > limit)begin
				n = limit;
			end
			if(stride[c] != V && n > 1)begin
				n = 1;
			end
			limit = RT - int'(promised[c]);
			if(n > limit)begin
				n = limit;
			end
			b = (n + offset + 32 / V - 1) / (32 / V);
			if(!found && live[c] && !bad[c] && !killing[c] && n > 0)begin
				found = 1;
				chosen = K'(c);
				nv = 8'(n);
				beats = 8'(b);
			end
		end
	end

	// Hold each AR with its context metadata and count returned vectors within the burst.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			turn <= 0;
			av <= 0;
			ax <= '0;
			pending <= '0;
			consumed <= 0;
		end
		else begin
			if(af)begin
				av <= 0;
				turn <= inc(pending.ctx);
			end
			if(!av && space && found)begin
				av <= 1;
				ax <= '{addr: {addr[chosen][63:5], 5'b0}, len: beats - 1'b1};
				pending <= '{ctx: chosen, nv: nv, upper: V == 16 && addr[chosen][4]};
			end
			if(rf)begin
				consumed <= r.last ? 0 : consumed + got;
			end
		end
	end

	// Advance the allocation cursor on admission and the retirement cursor on ordered completion.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			head <= 0;
			tail <= 0;
		end
		else begin
			if(start)begin
				tail <= inc(tail);
			end
			if(done)begin
				head <= inc(head);
			end
		end
	end
	for(genvar c = 0; c < C; c++)begin : g_ctx
		// a accepts a read burst for context c; b accepts one returning beat for that same context.
		wire a = af && pending.ctx == c, b = rf && front.ctx == c;
		wire put = b && !bad[c] && r.resp == 0, fire = mv[c] && mr[c];
		// A posted AR cannot be retracted. Stop new waves/bursts, drain its R
		// and every wave already accepted. Last tile may retire after the window.
		assign killing[c] = weight_live[c] && ((expert_q[c] && abort_expert) || gen_q[c] != generation_i ||
												(native_left[c] != 0 && cycle_i >= limit_q[c]));

		lpu_dma_weight_window #(
			.T(V / 8),
			.F(BANKS / 2)
		) window_check (
			.valid_i(native_left[c] != 0),
			.cancel_i(killing[c]),
			.cycle_i,
			.first_i(first_q[c]),
			.limit_i(limit_q[c]),
			.epoch_i(generation_i),
			.desc_epoch_i(gen_q[c]),
			.hem_i(1'b0),
			.reserved_hem_i(1'b0),
			.bank_i(bank[c]),
			.reserved_banks_i(BANKS'(1) << bank[c]),
			.lane_i(stream[c][2:0]),
			.reserved_lane_i(stream[c][2:0]),
			.stream_i(stream[c]),
			.reserved_stream_i(stream[c]),
			.grant_o(grant[c])
		);
		assign mv[c] = live[c] && !bad[c] && level[c] != 0 && (!weight_q[c] || grant[c]) && !(b && r.resp != 0) &&
			!(ret[c] && me[c]);
		assign finished[c] = (bad[c] || todo[c] == 0) && flight[c] == 0 && !(av && pending.ctx == c) && debt[c] == 0 &&
			(bad[c] || level[c] == 0);

		lpu_miu_rx_pair #(
			.V(V),
			.DEPTH(RT)
		) unpack (
			.clk_i,
			.put,
			.upper_only(upper),
			.n(got),
			.data(r.data),
			.wp(wp[c]),
			.rp(rp[c]),
			.first(payload[c])
		);

		// Track this context's promised vectors, buffered returns and outstanding native waves through drain or abort.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				live[c] <= 0;
				bad[c] <= 0;
				promised[c] <= 0;
				level[c] <= 0;
				flight[c] <= 0;
				debt[c] <= 0;
				wp[c] <= 0;
				rp[c] <= 0;
				addr[c] <= 0;
				todo[c] <= 0;
				stride[c] <= 0;
				bank[c] <= 0;
				stream[c] <= 0;
				row[c] <= 0;
				step[c] <= 0;
				sig[c] <= 0;
				weight_q[c] <= 0;
				expert_q[c] <= 0;
				slot_q[c] <= 0;
				last_q[c] <= 0;
				first_q[c] <= 0;
				limit_q[c] <= 0;
				gen_q[c] <= 0;
				native_left[c] <= 0;
			end
			else if(start && tail == c)begin
				live[c] <= 1;
				bad[c] <= !legal;
				addr[c] <= d.addr;
				todo[c] <= d.count;
				stride[c] <= d.stride;
				weight_q[c] <= d.opcode inside {BG_WEIGHT_LOAD, EXPERT_LOAD};
				expert_q[c] <= d.opcode == EXPERT_LOAD;
				slot_q[c] <= d.lease[0];
				last_q[c] <= d.lease[2:1] inside {2'd0, 2'd3};
				first_q[c] <= d.ext[191:128];
				limit_q[c] <= d.ext[255:192];
				gen_q[c] <= d.ext[63:0];
				native_left[c] <= d.count;
				bank[c] <= d.bank;
				stream[c] <= d.stream;
				row[c] <= d.row[14:0];
				step[c] <= d.row_step[14:0];
				sig[c] <= d.signal_id;
				promised[c] <= 0;
				level[c] <= 0;
				flight[c] <= 0;
				debt[c] <= 0;
				wp[c] <= 0;
				rp[c] <= 0;
			end
			else begin
				if(done && head == c)begin
					live[c] <= 0;
				end
				if(a)begin
					addr[c] <= addr[c] + 64'(pending.nv) * stride[c];
					todo[c] <= todo[c] - pending.nv;
				end
				if((b && r.resp != 0) || (ret[c] && me[c]) || killing[c])begin
					bad[c] <= 1;
				end
				if(fire)begin
					native_left[c] <= native_left[c] - 1'b1;
				end
				promised[c] <= promised[c] + (a ? pending.nv : 0) - int'(fire);
				flight[c] <= flight[c] + int'(a) - int'(b && r.last);
				debt[c] <= debt[c] + int'(fire) - int'(ret[c]);
				level[c] <= level[c] + (put ? got : 0) - int'(fire);
				if(put)begin
					wp[c] <= wp[c] + got;
				end
				if(fire)begin
					rp[c] <= rp[c] + 1'b1;
					row[c] <= row[c] + step[c];
				end
			end
		end
	end
endmodule
