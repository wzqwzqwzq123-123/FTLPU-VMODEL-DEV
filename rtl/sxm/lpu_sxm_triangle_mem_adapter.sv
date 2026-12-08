`timescale 1ns / 1ps
// Native WriteTap scheduler. No payload registers; existing SRF captures wide P.
module lpu_sxm_triangle_mem_adapter #(
	parameter integer T = 4,
	H = 2,
	DEPTH = 4096,
	localparam integer TW = $clog2(T)
) (

	// Job admission checks the requested matrix count, starting SRAM row and Tile permutation.
	input wire clk_i,
	rst_ni,
	job_valid_i,
	fp32_i,
	resources_ready_i,
	input wire [15:0] matrices_i,
	input wire [14:0] base_i,
	input wire [T*TW-1:0] tile_map_i,
	output wire job_ready_o,

	// Each accepted block carries its matrix and input block-column tags.
	input wire [T-1:0] block_valid_i,
	block_fp32_i,
	input wire [T*2048-1:0] block_data_i,
	input wire [T*16-1:0] block_matrix_i,
	input wire [T*TW-1:0] block_column_i,
	output reg [T-1:0] block_ready_o,

	// Output byte streams, MEM commands and target addresses refer to the same fixed WriteTap calendar.
	output reg [T*32-1:0] stream_valid_o,
	output reg [T*2048-1:0] stream_data_o,
	output reg [31:0] mem_issue_valid_o,
	output reg [1023:0] mem_issue_o,
	output reg [4*T-1:0] target_tap_o,
	output reg [4*T*15-1:0] target_address_o,
	output wire busy_o,
	fault_o
);

	// Retain admitted job geometry and elapsed cycles until the last command wave drains.
	reg active_q, bad_q, fp32_q;
	reg [15:0] matrices_q;
	reg [14:0] base_q;
	reg [31:0] age_q;
	reg [T*TW-1:0] inverse_q;
	reg [T*TW-1:0] inverse_now;
	reg legal_map;
	integer ma, mb;

	// Invert the block-row to destination-Tile map and reject duplicate or out-of-range destinations.
	always @* begin
		inverse_now = 0;
		legal_map = 1;
		for (ma = 0; ma < T; ma = ma + 1) begin
			if(int'(tile_map_i[ma*TW+:TW]) >= T)begin
				legal_map = 0;
			end
			else begin
				inverse_now[int'(tile_map_i[ma*TW+:TW])*TW+:TW] = TW'(ma);
			end

			for (mb = 0; mb < ma; mb = mb + 1)
				if(tile_map_i[ma*TW+:TW] == tile_map_i[mb*TW+:TW])begin
					legal_map = 0;
				end
		end
	end
	wire legal_job=legal_map && matrices_i!=0 && 32'(base_i)+32'(matrices_i)*T<=DEPTH && 32'(base_i)+32'(matrices_i)*T<=32768;
	assign busy_o = active_q;
	assign fault_o = bad_q;
	assign job_ready_o = !active_q && !bad_q && resources_ready_i && legal_job;
	integer d, g, b, q, l, st, k, n, delta, bytes_per_element;
	reg expected_block, bad_now;

	// Match incoming blocks to the fixed Tile wave, split elements into byte streams and issue WriteTap commands.
	always @* begin
		block_ready_o = 0;
		stream_valid_o = 0;
		stream_data_o = 0;
		mem_issue_valid_o = 0;
		mem_issue_o = 0;
		target_tap_o = 0;
		target_address_o = 0;
		k = 0;
		n = 0;
		delta = 0;
		st = 0;
		expected_block = 0;
		bad_now = 0;
		bytes_per_element = fp32_q ? 4 : 2;
		for (d = 0; d < T; d = d + 1) begin
			expected_block = 0;
			if(active_q && age_q >= 8 && age_q[2:0] == 0)begin

				// At age 8+8*k, destination d expects item n=k-inverse[d], with matrix=n/T and block column=n%T.
				k = int'(age_q >> 3) - 1;
				n = k - int'(inverse_q[d*TW+:TW]);
				expected_block = n >= 0 && n < int'(matrices_q) * T;
				if(expected_block)begin
					if(!block_valid_i[d] || block_fp32_i[d]!=fp32_q
						|| int'(block_matrix_i[d*16+:16])!=n/T || int'(block_column_i[d*TW+:TW])!=n%T)begin
						bad_now = 1;
					end
				end
			end
			if(block_valid_i[d] && !expected_block)begin
				bad_now = 1;
			end

			block_ready_o[d] = expected_block && !bad_q;
			// Constant destinations: one format mux per output byte. A runtime
			// scatter index q*bytes_per_element expands into a wide insertion network.

			// For B=4 (FP32) or 2 (BF16), Stream[B*q+b][lane] = Block[q][lane].byte[b].
			for (st = 0; st < 32; st = st + 1) begin
				stream_valid_o[d*32+st] = block_valid_i[d] && block_ready_o[d] && (fp32_q || st < 16);
				for (l = 0; l < 8; l = l + 1) begin
					if(fp32_q)begin
						stream_data_o[(d*32+st)*64+l*8+:8] = block_data_i[d*2048+((st/4)*8+l)*32+(st%4)*8+:8];
					end
					else if(st < 16)begin
						stream_data_o[(d*32+st)*64+l*8+:8] = block_data_i[d*2048+((st/2)*8+l)*32+(st%2)*8+:8];
					end
				end
			end
		end

		// Group g carries byte plane g. Commands for destination d launch d hops before the common tap edge.
		for (g = 0; g < 4; g = g + 1)
			if(g < bytes_per_element && active_q && !bad_q)begin
				for (d = 0; d < T; d = d + 1) begin
					delta = int'(age_q) - (8 + H + g - d);
					if(delta >= 0 && delta % 8 == 0)begin
						k = delta / 8;
						n = k - int'(inverse_q[d*TW+:TW]);
						if(n >= 0 && n < int'(matrices_q) * T)begin
							for (b = 0; b < 8; b = b + 1) begin
								mem_issue_valid_o[g*8+b] = 1;
								mem_issue_o[(g*8+b)*32+:32]=32'h80000101 | (32'(g*8+b)<<3) | ((32'(base_q)+32'(n))<<15);
							end
						end
					end
					delta = int'(age_q) - (8 + H + g);
					if(delta >= 0 && delta % 8 == 0)begin
						k = delta / 8;
						n = k - int'(inverse_q[d*TW+:TW]);
						if(n >= 0 && n < int'(matrices_q) * T)begin
							target_tap_o[g*T+d] = 1;
							target_address_o[(g*T+d)*15+:15] = base_q + 15'(n);
						end
					end
				end
			end
		// Reject malformed wide transactions atomically, before SRF capture.
		if(bad_now)begin
			block_ready_o = 0;
			stream_valid_o = 0;
		end
	end

	// Latch a legal idle job, advance its calendar and retain a sticky fault until reset.
	always @(posedge clk_i) begin
		if(!rst_ni)begin
			active_q <= 0;
			bad_q <= 0;
			fp32_q <= 0;
			matrices_q <= 0;
			base_q <= 0;
			age_q <= 0;
			inverse_q <= 0;
		end
		else begin
			if(bad_now)begin
				bad_q <= 1;
			end

			if(active_q)begin
				age_q <= age_q + 1;
				// Include harmless trailing non-target commands at the final Tile.
				if(age_q == 8 + 8 * (32'(matrices_q) * T + T - 2) + H + 32'(fp32_q ? 3 : 1) + T)begin
					active_q <= 0;
				end
			end
			if(job_valid_i)begin
				if(!job_ready_o)begin
					bad_q <= 1;
				end
				else begin
					active_q <= 1;
					fp32_q <= fp32_i;
					matrices_q <= matrices_i;
					base_q <= base_i;
					age_q <= 0;
					inverse_q <= inverse_now;
				end
			end
		end
	end
`ifndef SYNTHESIS
	initial
		if((T != 2 && T != 4 && T != 8) || H < 1 || DEPTH > 32768)begin
			$fatal(1, "WriteTap profile");
		end

`endif
endmodule
