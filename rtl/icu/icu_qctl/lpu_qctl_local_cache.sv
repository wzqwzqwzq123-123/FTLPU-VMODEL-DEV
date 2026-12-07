// One Queue's physical QCTL storage. Only validity resets; stale data is never exposed.
module lpu_qctl_local_cache #(
	parameter integer DEPTH = 16,
	parameter integer INDEX_WIDTH = DEPTH <= 1 ? 1 : $clog2(DEPTH),
	parameter integer COUNT_WIDTH = $clog2(DEPTH + 1)
) (
	input logic clk_i,
	input logic rst_ni,
	input logic clear_i,

	// Endpoint validates configuration, generation and scope before enabling an SRAM-less write.
	input logic write_enable_i,
	input logic [INDEX_WIDTH-1:0] write_offset_i,
	input logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] write_record_i,
	output logic write_offset_valid_o,

	// Every valid bit below the configured Count is required for Loaded.
	input logic [COUNT_WIDTH-1:0] expected_count_i,
	output logic complete_o,

	// Combinational read of the current retire offset, only inside the active interval.
	input logic head_enable_i,
	input logic [COUNT_WIDTH-1:0] head_offset_i,
	output logic head_valid_o,
	output logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] head_record_o
);
	logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] qctl_cache_mem [0:DEPTH-1];
	logic [DEPTH-1:0] qctl_cache_valid_q;

	// The input offset may use a non-power-of-two depth, so guard before indexing.
	always_comb begin
		write_offset_valid_o = 1'b0;
		if(write_offset_i < DEPTH)begin
			write_offset_valid_o = qctl_cache_valid_q[write_offset_i];
		end
	end

	// A zero-entry partition is complete without accessing record storage.
	always_comb begin
		complete_o = expected_count_i <= DEPTH;
		for(integer offset = 0; offset < DEPTH; offset++)begin
			if(offset < expected_count_i && !qctl_cache_valid_q[offset])begin
				complete_o = 1'b0;
			end
		end
	end

	// Present a usable record before the same-cycle Scheduler deadline comparison.
	always_comb begin
		head_valid_o = 1'b0;
		head_record_o = '0;
		if(head_enable_i && (head_offset_i < expected_count_i) && (head_offset_i < DEPTH))begin
			if(qctl_cache_valid_q[head_offset_i[INDEX_WIDTH-1:0]])begin
				head_valid_o = 1'b1;
				head_record_o = qctl_cache_mem[head_offset_i[INDEX_WIDTH-1:0]];
			end
		end
	end

	// Invalidate ownership on reset/clear without initializing the record bits.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			qctl_cache_valid_q <= '0;
		end
		else if(clear_i)begin
			qctl_cache_valid_q <= '0;
		end
		else if(write_enable_i && (write_offset_i < DEPTH))begin
			qctl_cache_valid_q[write_offset_i] <= 1'b1;
		end
	end

	// Only a validated write handshake can update payload storage.
	always_ff @(posedge clk_i) begin
		if(rst_ni && !clear_i && write_enable_i && (write_offset_i < DEPTH))begin
			qctl_cache_mem[write_offset_i] <= write_record_i;
		end
	end
endmodule
