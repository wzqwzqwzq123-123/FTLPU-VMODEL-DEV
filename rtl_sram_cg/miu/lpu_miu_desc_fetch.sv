// Independent eight-entry ring FIFOs. One header can be outstanding per ring;
// other channels can issue during its DDR latency. The MIU orders the shared
// descriptor client's responses. Advance the software head only after capture.
module lpu_miu_desc_fetch
	import lpu_miu_cfg_pkg::*;
#(
	parameter int N = 4,
	BEATS = 1,
	DEPTH = 8,
	localparam int A = N > 1 ? $clog2(N) : 1
) (
	input logic clk_i,
	input logic rst_ni,

	// Ring doorbells, descriptor data and consumption.
	input logic [N-1:0] pending,
	input logic [N-1:0][63:0] addr,
	output logic [N-1:0] fetched,
	output logic [N-1:0] valid,
	output logic [N-1:0] bad,
	output logic [N-1:0][BEATS*256-1:0] descriptor,
	input logic [N-1:0] consume,

	// DDR descriptor reads and ordered beat returns.
	output logic req_valid,
	input logic req_ready,
	output rd_req_t req,
	input logic rsp_valid,
	output logic rsp_ready,
	input rd_rsp_t rsp
);
	logic [N-1:0] room, inflight;
	logic [A-1:0] rr, offer, owner, pick;
	logic found, space, ordered, second, err;
	logic [255:0] lower;
	wire af = req_valid && req_ready, rf = rsp_valid && rsp_ready;
	wire complete = rf && rsp.last;

	// Scan from the round-robin cursor for a pending ring with no descriptor in flight.
	always_comb begin
		found = 0;
		pick = 0;
		for(int k = 0; k < N; k++)begin
			int i;
			i = int'(rr) + k;
			if(i >= N)begin
				i -= N;
			end
			if(!found && pending[i] && room[i] && !inflight[i])begin
				found = 1;
				pick = A'(i);
			end
		end
	end

	lpu_queue_fifo #(
		.DEPTH(N),
		.DATA_WIDTH(A)
	) tickets (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(af),
		.enqueue_ready_o(space),
		.enqueue_data_i(offer),
		.dequeue_valid_o(ordered),
		.dequeue_ready_i(complete),
		.dequeue_data_o(owner),
		.level_o()
	);
	assign rsp_ready = ordered && room[owner];
	for(genvar i = 0; i < N; i++)begin : g_ring
		wire [BEATS*256-1:0] assembled;
		if(BEATS == 1) assign assembled = rsp.data;
		else assign assembled = {rsp.data, lower};
		assign fetched[i] = complete && owner == i;

		lpu_queue_fifo #(
			.DEPTH(DEPTH),
			.DATA_WIDTH(BEATS * 256 + 1)
		) descriptors (
			.clk_i,
			.rst_ni,
			.enqueue_valid_i(fetched[i]),
			.enqueue_ready_o(room[i]),
			.enqueue_data_i({err || rsp.resp != 0 || second != (BEATS == 2), assembled}),
			.dequeue_valid_o(valid[i]),
			.dequeue_ready_i(consume[i]),
			.dequeue_data_o({bad[i], descriptor[i]}),
			.level_o()
		);
	end

	// Hold the selected AR until acceptance and advance the arbitration cursor.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			rr <= 0;
			req_valid <= 0;
			offer <= 0;
			req <= '0;
		end
		else begin
			if(!req_valid && found && space)begin
				offer <= pick;
				req_valid <= 1;
				req <= '{addr: addr[pick], len: 8'(BEATS - 1)};
				rr <= pick == N - 1 ? 0 : pick + 1'b1;
			end
			if(af)begin
				req_valid <= 0;
			end
		end
	end

	// Reserve one descriptor per ring and release its reservation on the final accepted R beat.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			inflight <= 0;
		end
		else begin
			if(!req_valid && found && space)begin
				inflight[pick] <= 1;
			end
			if(rf && rsp.last)begin
				inflight[owner] <= 0;
			end
		end
	end

	// Assemble beats in DDR order and carry response errors into the completed descriptor.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			second <= 0;
			err <= 0;
		end
		else begin
			if(rf)begin
				if(!second)begin
					lower <= rsp.data;
				end
				second <= !rsp.last;
				err <= !rsp.last && (err || second || rsp.resp != 0);
			end
		end
	end
	initial
		if(!(BEATS inside {1, 2}) || N < 2 || DEPTH < 8)begin
			$fatal(1, "descriptor fetch geometry");
		end
endmodule
