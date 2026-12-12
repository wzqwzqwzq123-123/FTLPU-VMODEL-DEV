module lpu_miu_native_port
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS,
	T = 4,
	F = 52,
	localparam int C = waves(M),
	L = waves(M)
) (
	input logic clk_i,
	input logic rst_ni,
	input logic legacy_block,

	// Client vector operations and lease permission.
	input logic [C-1:0] req,
	input logic [C-1:0] write_en,
	input logic [C-1:0] lease_ok,
	input logic [C-1:0][6:0] bank,
	input logic [C-1:0][4:0] stream,
	input logic [C-1:0][14:0] row,
	input logic [C-1:0][T*64-1:0] payload,
	output logic [C-1:0] ready,
	output logic [C-1:0] ret,
	output logic [C-1:0] error,
	output logic [C-1:0][T*64-1:0] value,

	// Outstanding native bank and stream ownership.
	output logic idle,
	output logic [2*F-1:0] busy_bank,
	output logic [31:0] busy_stream,

	// Bank write commits and east-side readback.
	input logic [2*F*T-1:0] committed,
	input logic [2*F-1:0] bank_fault,
	input logic [T*32-1:0] east_v,
	input logic [T*32*64-1:0] east_d,
	input logic collision,

	// Bank commands and west-side SRF injection.
	output logic [2*F-1:0] cmd_v,
	output logic [2*F-1:0][31:0] cmd,
	output logic [T*32-1:0] west_v,
	output logic [T*32*64-1:0] west_d
);
	localparam int A = $clog2(C);
	logic [L-1:0] v, w, ok, rdy, rv, er;
	logic [L-1:0][ 6:0] bk;
	logic [L-1:0][ 4:0] sr;
	logic [L-1:0][14:0] rw;
	logic [L-1:0][T*64-1:0] dat, q;
	logic [L-1:0][A-1:0] owner, pick;
	logic [L-1:0][$clog2(18+T)-1:0] debt;
	logic [L-1:0][6:0] saved_bank;

	// Mark the bank and stream held by each lane with unretired waves.
	always_comb begin
		busy_bank = 0;
		busy_stream = 0;
		for(int l = 0; l < L; l++)begin
			if(debt[l] != 0)begin
				busy_bank[saved_bank[l]] = 1;
				busy_stream[32-L+l] = 1;
			end
		end
	end
	assign idle = debt == '0;

	// Assign eligible clients to issue lanes while respecting existing lane ownership.
	always_comb begin
		v = 0;
		w = 0;
		ok = 0;
		bk = 0;
		rw = 0;
		dat = 0;
		sr = 0;
		pick = 0;
		for(int l = 0; l < L; l++)begin
			for(int c = 0; c < C; c++)begin
				if(!v[l] && req[c] && lease_ok[c] && !legacy_block && int'(stream[c]) == 32 - L + l &&
					(debt[l] == 0 || int'(owner[l]) == c))begin
					pick[l] = A'(c);
					v[l] = 1;
					w[l] = write_en[c];
					ok[l] = 1;
					bk[l] = bank[c];
					rw[l] = row[c];
					dat[l] = payload[c];
					sr[l] = stream[c];
				end
			end
		end
	end

	// Route acceptance and native return data to their respective clients.
	always_comb begin
		ready = 0;
		ret = 0;
		error = 0;
		value = 0;
		for(int l = 0; l < L; l++)begin
			if(v[l])begin
				ready[pick[l]] = rdy[l];
			end
			if(rv[l])begin
				ret[owner[l]] = 1;
				error[owner[l]] = er[l];
				value[owner[l]] = q[l];
			end
		end
	end
	for(genvar l = 0; l < L; l++)

	// Remember the client and bank until this lane has retired all its accepted waves.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			debt[l] <= 0;
			owner[l] <= 0;
			saved_bank[l] <= 0;
		end
		else begin
			if(v[l] && rdy[l])begin
				owner[l] <= pick[l];
				saved_bank[l] <= bk[l];
			end
			debt[l] <= debt[l] + int'(v[l] && rdy[l]) - int'(rv[l]);
		end
	end

	lpu_miu_wave_bank #(
		.M(M),
		.T(T),
		.F(F)
	) waves_i (
		.clk_i,
		.rst_ni,
		.req(v),
		.write_en(w),
		.lease_ok(ok),
		.bank(bk),
		.stream(sr),
		.row(rw),
		.payload(dat),
		.ready(rdy),
		.ret(rv),
		.error(er),
		.value(q),
		.committed,
		.bank_fault,
		.east_v,
		.east_d,
		.collision,
		.cmd_v,
		.cmd,
		.west_v,
		.west_d
	);
endmodule
