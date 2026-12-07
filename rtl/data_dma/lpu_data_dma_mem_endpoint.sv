// Native-MEM attachment for a Data DMA. The queued request owns one complete
// vector (one SRAM row in each superlane) and is independent of the ICU.
module lpu_data_dma_mem_endpoint #(
	parameter integer QUEUE_DEPTH = 2,
	parameter integer BANK_COUNT = 104,
	parameter integer COLUMNS = 14,
	parameter integer TILES = 4
) (
	input logic clk_i,
	input logic rst_ni,
	input logic launch_allowed_i,

	// One queued native request. The direction and stream are fixed per vector.
	input logic request_valid_i,
	output logic request_ready_o,
	input logic request_write_i,
	input logic [6:0] request_bank_i,
	input logic [4:0] request_stream_i,
	input logic [14:0] request_row_i,
	input logic [TILES*64-1:0] request_data_i,

	// A queued request retires only after all MEM/SRF tiles have responded.
	output logic response_valid_o,
	output logic response_error_o,
	output logic [TILES*64-1:0] response_data_o,
	output logic busy_o,
	output logic owns_mem_o,

	// Native MEM command plus westbound SRF injection and eastbound collection.
	output logic [BANK_COUNT-1:0] command_valid_o,
	output logic [31:0] command_o,
	output logic [TILES*32-1:0] inject_valid_o,
	output logic [TILES*32*64-1:0] inject_data_o,
	input logic [TILES*32-1:0] collect_valid_i,
	input logic [TILES*32*64-1:0] collect_data_i,

	// Consume[boundary][direction][stream][tile] is asserted on the same
	// sampling edge as the leaf's normal SRAM write (not a DMA input handshake).
	input logic [(BANK_COUNT/8+1)*2*32*TILES-1:0] mem_consume_i,
	input logic mem_fault_i
);
	typedef struct packed {
		logic write_to_mem;
		logic [6:0] bank;
		logic [4:0] stream;
		logic [14:0] row;
		logic [TILES*64-1:0] data;
	} request_t;

	localparam integer INJECT_COUNT_WIDTH = $clog2(TILES+1);
	localparam integer TRAVEL_WIDTH = $clog2(COLUMNS+1);
	request_t enqueue_request, head_request, active_request_q;
	logic head_valid, head_ready, launch;
	logic active_q, command_sent_q, wave_fault_q;
	logic [INJECT_COUNT_WIDTH-1:0] inject_tile_q;
	logic [TRAVEL_WIDTH-1:0] travel_left_q;
	logic [TILES-1:0] expected_tile_q, observed_tile_w, committed_tile_q;
	logic [TILES-1:0] write_sample_w;
	logic wave_fault_w;

	assign enqueue_request = {request_write_i, request_bank_i, request_stream_i, request_row_i, request_data_i};
	assign head_ready = launch_allowed_i && !active_q && !response_valid_o;
	assign launch = head_valid && head_ready;
	assign busy_o = head_valid || active_q || response_valid_o;
	assign owns_mem_o = active_q;
	assign wave_fault_w = mem_fault_i ||
		((|expected_tile_q) && observed_tile_w != expected_tile_q);

	lpu_fifo #(
		.DATA_WIDTH($bits(request_t)),
		.DEPTH(QUEUE_DEPTH)
	) u_request_queue (
		.clk_i,
		.rst_ni,
		.enqueue_valid_i(request_valid_i),
		.enqueue_ready_o(request_ready_o),
		.enqueue_data_i(enqueue_request),
		.dequeue_valid_o(head_valid),
		.dequeue_ready_i(head_ready),
		.dequeue_data_o(head_request),
		.level_o()
	);

	// Each bank group owns the westbound stream on its right SRF boundary.
	// WriteCommit[tile] follows Consume[bank_group+1][West][stream][tile].
	always_comb begin
		write_sample_w = '0;
		observed_tile_w = '0;
		if(active_q)begin
			for(int tile = 0; tile < TILES; tile++)begin
				write_sample_w[tile] = mem_consume_i[
					(((int'(active_request_q.bank[6:3])+1)*2+1)*32+int'(active_request_q.stream))*TILES+tile];
				observed_tile_w[tile] = active_request_q.write_to_mem ?
					committed_tile_q[tile] : collect_valid_i[tile*32+int'(active_request_q.stream)];
			end
		end
	end

	// The 32-bit native command selects short hops, no preserve, and one MEM
	// bank. A Store reads East from MEM. A Load writes the injected West stream.
	// Inject[tile][stream] maps to the 64-bit Vector[tile] segment.
	always_comb begin
		command_valid_o = '0;
		command_o = {2'b00, active_request_q.row, 6'b0, active_request_q.write_to_mem,
			active_request_q.stream, 2'b00, active_request_q.write_to_mem};
		inject_valid_o = '0;
		inject_data_o = '0;
		if(active_q)begin
			if(active_request_q.write_to_mem && int'(inject_tile_q) < TILES)begin
				inject_valid_o[int'(inject_tile_q)*32+int'(active_request_q.stream)] = 1'b1;
				inject_data_o[(int'(inject_tile_q)*32+int'(active_request_q.stream))*64+:64] =
					active_request_q.data[int'(inject_tile_q)*64+:64];
			end
			if(!command_sent_q && (!active_request_q.write_to_mem || travel_left_q == 1))begin
				command_valid_o[active_request_q.bank] = 1'b1;
			end
		end
	end

	// Register normal-write observation after the SRAM sampling edge. Only the
	// reserved wave owns this bank and stream while active.
	always_ff @(posedge clk_i or negedge rst_ni)begin
		if(!rst_ni)begin
			committed_tile_q <= '0;
		end
		else begin
			committed_tile_q <= write_sample_w;
		end
	end

	// Run a nonstallable wave once dequeued. At launch edge 0, the first
	// injection is presented for edge 1. The distance to the group's right
	// boundary plus the SRAM sampling edge is COLUMNS - bank_group.
	// For Store, the read issues on edge 1, then traverses the eastbound fabric.
	always_ff @(posedge clk_i or negedge rst_ni)begin
		if(!rst_ni)begin
			active_q <= 1'b0;
			active_request_q <= '0;
			command_sent_q <= 1'b0;
			inject_tile_q <= '0;
			travel_left_q <= '0;
			expected_tile_q <= '0;
			wave_fault_q <= 1'b0;
			response_valid_o <= 1'b0;
			response_error_o <= 1'b0;
			response_data_o <= '0;
		end
		else begin
			response_valid_o <= 1'b0;
			if(launch)begin
				active_request_q <= head_request;
				expected_tile_q <= '0;
				command_sent_q <= 1'b0;
				inject_tile_q <= '0;
				travel_left_q <= TRAVEL_WIDTH'(COLUMNS-int'(head_request.bank[6:3]));
				wave_fault_q <= 1'b0;
				response_error_o <= int'(head_request.bank) >= BANK_COUNT;
				// Reject before selecting a physical bank or SRF boundary.
				active_q <= int'(head_request.bank) < BANK_COUNT;
				response_valid_o <= int'(head_request.bank) >= BANK_COUNT;
			end
			else if(active_q)begin
				if(int'(inject_tile_q) < TILES)begin
					inject_tile_q <= inject_tile_q + 1'b1;
				end
				if(|command_valid_o)begin
					command_sent_q <= 1'b1;
				end
				if(travel_left_q != 0)begin
					travel_left_q <= travel_left_q - 1'b1;
				end
				expected_tile_q <= (expected_tile_q << 1) | TILES'(travel_left_q == 1);
				if(!active_request_q.write_to_mem)begin
					for(int tile = 0; tile < TILES; tile++)begin
						if(expected_tile_q[tile] && observed_tile_w[tile])begin
							response_data_o[tile*64+:64] <=
								collect_data_i[(tile*32+int'(active_request_q.stream))*64+:64];
						end
					end
				end
				wave_fault_q <= wave_fault_q || wave_fault_w;
				if(expected_tile_q[TILES-1])begin
					active_q <= 1'b0;
					response_valid_o <= 1'b1;
					response_error_o <= wave_fault_q || wave_fault_w;
				end
			end
		end
	end
endmodule
