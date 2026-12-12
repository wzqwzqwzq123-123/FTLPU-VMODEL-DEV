module lpu_sram #(
	parameter integer DATA_WIDTH = 1,
	parameter integer DEPTH = 16,
	parameter integer ADDRESS_WIDTH = DEPTH <= 1 ? 1 : $clog2(DEPTH),
	parameter integer MACRO_WORDS = DATA_WIDTH == 128 ? 8192 : 3136
) (
	input logic clk_i,
	input logic rst_ni,

	// cen_i and wen_i are active high. A write owns the single port for the cycle.
	input logic cen_i,
	input logic wen_i,
	input logic [ADDRESS_WIDTH-1:0] address_i,
	input logic [DATA_WIDTH-1:0] wdata_i,

	// A read produces rvalid_o and rdata_o after the accepting rising edge.
	output logic rvalid_o,
	output logic [DATA_WIDTH-1:0] rdata_o
);
	logic rvalid_q;
	logic has_read_q;
	logic [DATA_WIDTH-1:0] rdata_q;

	initial begin
		if(DATA_WIDTH < 1 || DEPTH < 1)begin
			$error("DATA_WIDTH and DEPTH must be positive");
		end
	end

	assign rvalid_o = rvalid_q;
	assign rdata_o = has_read_q ? rdata_q : '0;

	lpu_compiled_sp #(.WIDTH(DATA_WIDTH), .DEPTH(DEPTH), .AW(ADDRESS_WIDTH),
		.CELL_BITS(DATA_WIDTH == 128 ? 128 : 96), .CELL_WORDS(MACRO_WORDS))
	u_macro (.clk_i, .enable_i(rst_ni && cen_i), .write_i(wen_i),
		.addr_i(address_i), .data_i(wdata_i), .data_o(rdata_q));
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			rvalid_q <= 1'b0;
			has_read_q <= 1'b0;
		end
		else begin
			rvalid_q <= cen_i && !wen_i;
			if(cen_i && !wen_i) has_read_q <= 1'b1;
		end
	end
endmodule
