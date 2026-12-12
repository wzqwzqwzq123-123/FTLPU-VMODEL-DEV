// One hemisphere. A lane owns its (bank, SR stream) until its last return.
// No AXI or downstream READY is allowed to interrupt a launched tile wave.
module lpu_miu_wave_bank
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS,
	T = 4,
	F = 52,
	localparam int L = waves(M),
	S = 16 + T
) (
	input logic clk_i,
	input logic rst_ni,

	// Native requests and returns indexed by wave lane.
	input logic [L-1:0] req,
	input logic [L-1:0] write_en,
	input logic [L-1:0] lease_ok,
	input logic [L-1:0][6:0] bank,
	input logic [L-1:0][4:0] stream,
	input logic [L-1:0][14:0] row,
	input logic [L-1:0][T*64-1:0] payload,
	output logic [L-1:0] ready,
	output logic [L-1:0] ret,
	output logic [L-1:0] error,
	output logic [L-1:0][T*64-1:0] value,

	// Per-bank tile commits and east-side SRF readback.
	input logic [2*F*T-1:0] committed,
	input logic [2*F-1:0] bank_fault,
	input logic [T*32-1:0] east_v,
	input logic [T*32*64-1:0] east_d,
	input logic collision,

	// Physical bank commands and west-side SRF injection.
	output logic [2*F-1:0] cmd_v,
	output logic [2*F-1:0][31:0] cmd,
	output logic [T*32-1:0] west_v,
	output logic [T*32*64-1:0] west_d
);
	logic [L-1:0][S-1:0] live;
	logic [L-1:0][6:0] bq;
	logic [L-1:0][4:0] sq;
	logic [L-1:0] wq;
	logic [$clog2(T)-1:0] gap[L];
	logic [14:0] rq[L][S];
	logic [T*64-1:0] data[L][S], samples[L][S];
	logic failed[L][S];
	logic [4:0] age[L][S];
	logic [$clog2(S)-1:0] tail[L];

	// Check bank and stream ownership across lanes; lower lane indices win conflicts on simultaneous admission.
	always_comb begin
		ready = '0;
		for(int i = 0; i < L; i++)begin
			ready[i] = lease_ok[i] && bank[i] < 2 * F && gap[i] == 0 && !live[i][tail[i]] &&
				(live[i] == '0 || (bq[i] == bank[i] && sq[i] == stream[i] && wq[i] == write_en[i]));
			for(int j = 0; j < L; j++)begin
				if(j != i && (|live[j]) && (bank[i] == bq[j] || stream[i] == sq[j]))begin
					ready[i] = 0;
				end
			end
			for(int j = 0; j < i; j++)begin
				if(req[j] && ready[j] && (bank[i] == bank[j] || stream[i] == stream[j]))begin
					ready[i] = 0;
				end
			end
		end
	end

	// Drive each live wave's MEM command and west-side SRF vector at its scheduled age.
	always_comb begin
		cmd_v = '0;
		cmd = '0;
		west_v = '0;
		west_d = '0;
		for(int i = 0; i < L; i++)begin
			for(int k = 0; k < S; k++)begin
				if(live[i][k])begin
					int a, c;
					a = int'(age[i][k]);
					c = int'(bq[i][6:3]);
					if(wq[i] && a < T)begin
						// WestSRF[tile=a][stream=sq[i]] = wave_data[lane=i][slot=k][tile=a] (64 bits).
						west_v[a*32+sq[i]] = 1;
						west_d[(a*32+sq[i])*64+:64] = data[i][k][a*64+:64];
					end
					if(wq[i] ? a == 15 - c : a == 0)begin
						cmd_v[bq[i]] = 1;
						cmd[bq[i]] = {2'b00, rq[i][k], 6'b0, wq[i], sq[i], 2'b0, wq[i]};
					end
				end
			end
		end
	end
	for(genvar i = 0; i < L; i++)begin : g_stream
		// Advance each wave through its tile samples, accumulate errors and return the vector at the last tile.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				live[i] <= 0;
				gap[i] <= 0;
				tail[i] <= 0;
				ret[i] <= 0;
				error[i] <= 0;
			end
			else begin
				ret[i] <= 0;
				error[i] <= 0;
				if(gap[i] != 0)begin
					gap[i] <= gap[i] - 1'b1;
				end
				if(req[i] && ready[i])begin
					live[i][tail[i]] <= 1;
					age[i][tail[i]] <= 0;
					failed[i][tail[i]] <= 0;
					rq[i][tail[i]] <= row[i];
					data[i][tail[i]] <= payload[i];
					samples[i][tail[i]] <= '0;
					bq[i] <= bank[i];
					sq[i] <= stream[i];
					wq[i] <= write_en[i];
					gap[i] <= T - 1;
					tail[i] <= tail[i] == S - 1 ? '0 : tail[i] + 1'b1;
				end
				for(int k = 0; k < S; k++)begin
					if(live[i][k])begin
						int t;
						logic bad;
						logic [T*64-1:0] gathered;
						t = int'(age[i][k]) - 16 + int'(bq[i][6:3]);
						bad = failed[i][k] || collision || bank_fault[bq[i]];
						gathered = samples[i][k];
						if(t >= 0 && t < T)begin
							if(wq[i])begin
								bad |= !committed[int'(bq[i])*T+t];
							end
							else begin
								bad |= !east_v[t*32+sq[i]];
								// ReadVector[tile=t] = EastSRF[tile=t][stream=sq[i]] (64 bits per tile).
								gathered[t*64+:64] = east_d[(t*32+sq[i])*64+:64];
							end
						end
						failed[i][k] <= bad;
						samples[i][k] <= gathered;
						age[i][k] <= age[i][k] + 1'b1;
						if(t == T - 1)begin
							ret[i] <= 1;
							error[i] <= bad;
							value[i] <= gathered;
							live[i][k] <= 0;
						end
					end
				end
			end
		end
	end
	initial
		if(!(M inside {4, 6, 8}) || !(T inside {2, 4}) || F < 1 || F > 52)begin
			$fatal(1, "wave geometry");
		end
endmodule
