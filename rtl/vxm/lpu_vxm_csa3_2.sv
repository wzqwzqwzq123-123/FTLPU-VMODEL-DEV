// Three-to-two carry-save compressor.  carry_o is already shifted left by
// one bit, so sum_o + carry_o represents a_i + b_i + c_i modulo 2**WIDTH.
// No horizontal carry propagation occurs inside this module.
module lpu_vxm_csa3_2 #(
	// Bit width of each arithmetic operand/result; the compressor always has three input operands.
	parameter integer WIDTH = 48
) (
	input logic [WIDTH-1:0] a_i,
	input logic [WIDTH-1:0] b_i,
	input logic [WIDTH-1:0] c_i,
	output logic [WIDTH-1:0] sum_o,
	output logic [WIDTH-1:0] carry_o
);
	logic [WIDTH-1:0] carry_unshifted;

	// Compress three WIDTH-bit operands into a same-weight sum and a one-bit-left-shifted carry.
	always_comb begin
		sum_o = a_i ^ b_i ^ c_i;
		carry_unshifted = (a_i & b_i) | (a_i & c_i) | (b_i & c_i);
		carry_o = carry_unshifted << 1;
	end
endmodule
