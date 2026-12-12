// Logical single-port bank. A request is SERVICED on its sampling edge E0;
// captured read data is published at E1. The output register does not occupy
// the SRAM port, so another read or write can be serviced on E1.
module lpu_mxm_accumulator_bank #(
	parameter integer WIDTH = 256,
	DEPTH = 512,
	localparam integer ADDRESS_BITS = DEPTH > 1 ? $clog2(DEPTH) : 1
) (
	input logic clk_i,
	rst_ni,
	run_i,

	// Each accepted request uses the single SRAM port for either a read or a write.
	input logic request_valid_i,
	write_i,
	input logic [ADDRESS_BITS-1:0] address_i,
	input logic [WIDTH-1:0] write_data_i,
	output logic read_valid_o,
	output logic [WIDTH-1:0] read_data_o,
	output logic [ADDRESS_BITS-1:0] read_address_o,
	output wire invalid_read_o
);
	logic [DEPTH-1:0] initialized_q;

	logic capture_valid_q;
	logic [WIDTH-1:0] capture_data_q;
	logic [ADDRESS_BITS-1:0] capture_address_q;

	assign invalid_read_o=run_i && request_valid_i && !write_i &&
	(int'(address_i)>=DEPTH || !initialized_q[address_i]);

	// Macro Q is the E0 capture. The existing register publishes it on E1.
	lpu_compiled_sp #(.WIDTH(WIDTH), .DEPTH(DEPTH), .CELL_WORDS(512), .CELL_BITS(128))
	u_macro (.clk_i, .enable_i(rst_ni && run_i && request_valid_i &&
		(write_i || !invalid_read_o)), .write_i, .addr_i(address_i),
		.data_i(write_data_i), .data_o(capture_data_q));

	// Capture the serviced read, then publish its data, address and valid together on the following edge.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			initialized_q <= 0;
			capture_valid_q <= 0;
			read_valid_o <= 0;
			capture_address_q <= 0;
			read_data_o <= 0;
			read_address_o <= 0;
			// Data array is not reset. Validity prevents consumption before STORE.
		end
		else if(!run_i)begin
			capture_valid_q <= 0;
			read_valid_o <= 0;
		end
		else begin
			capture_valid_q <= request_valid_i && !write_i && !invalid_read_o;
			read_valid_o <= capture_valid_q;
			if(capture_valid_q)begin
				read_data_o <= capture_data_q;
				read_address_o <= capture_address_q;
			end
			if(request_valid_i && int'(address_i) < DEPTH)begin
				if(write_i)begin
					initialized_q[address_i] <= 1;
				end
				else if(!invalid_read_o)begin
					capture_address_q <= address_i;
				end
			end
		end
	end
	initial
		if(DEPTH < 1 || WIDTH < 1)begin
			$fatal(1, "Invalid accumulator bank");
		end

endmodule
