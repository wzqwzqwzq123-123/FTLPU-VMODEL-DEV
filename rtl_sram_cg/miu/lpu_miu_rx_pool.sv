// One physical port, one plane. Reserve a contiguous circular span for the
// whole burst before AR is advertised. R may interleave slots arbitrarily.
module lpu_miu_rx_pool
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS,
	parameter plane_t PL = DATA,
	localparam int N = 2 + ni(M) + nd(M),
	DEPTH = rx_depth(PL),
	A = $clog2(DEPTH)
) (
	input logic clk_i,
	input logic rst_ni,

	// Pool health, free beats and reservation slots.
	input logic quarantine,
	output logic [A:0] credit,
	output logic slot_free,
	output logic [2:0] next_slot,

	// Reserve burst storage and mark issued requests.
	input logic alloc,
	input logic [2:0] sub_ch,
	input logic [7:0] len,
	input logic [7:0] ticket,
	input logic posted,
	input logic [2:0] posted_slot,

	// Physical DDR R channel.
	input logic rx,
	input r_t r,
	output logic expected,

	// Next client ticket and ordered return.
	input logic [N-1:0][7:0] want,
	output logic valid,
	input logic pop,
	output logic [2:0] owner,
	output rd_rsp_t rsp
);
	logic [257:0] ram[DEPTH];  // payload + beat-local AXI response
	logic [7:0] live, on_bus, consumed;
	logic [2:0] head, scan, pick, held;
	logic hold;
	logic [A-1:0] base[8], wp;
	logic [7:0] written[8], taken[8], length[8], seqno[8];
	logic [2:0] sub_id[8];
	wire [2:0] rs = r.id[2:0];
	assign expected = live[rs] && on_bus[rs] && sub_id[rs] == r.id[5:3] && (r.last == (written[rs] == length[rs]));
	// Keep wire credits frozen permanently after an unattributable return.
	// Client-side error retirement is independent of returning a wire credit.
	wire reclaim = !quarantine && live[head] && consumed[head];
	assign slot_free = !live[next_slot];

	// Find a slot carrying its client's next ticket and keep the selection while the output stalls.
	always_comb begin
		valid = 0;
		pick = held;
		for(int k = 0; k < 8; k++)begin
			logic [2:0] j;
			int c;
			j = scan + 3'(k);
			c = client_idx(M, PL, sub_id[j]);
			if(!valid && live[j] && !consumed[j] && (written[j] > taken[j] || quarantine) && seqno[j] == want[c] &&
				(!hold || j == held))begin
				valid = 1;
				pick = j;
			end
		end
	end

	// Read the selected beat; synthesize an error only for missing beats of a quarantined burst.
	always_comb begin
		owner = sub_id[pick];
		// Burst[slot][beat] = ram[(base[slot] + beat) mod DEPTH].
		{rsp.resp, rsp.data} = ram[A'(base[pick]+taken[pick])];
		if(quarantine && taken[pick] >= written[pick])begin
			rsp.resp = 2'b11;
			rsp.data = 0;
		end
		rsp.last = taken[pick] == length[pick];
	end

	// Reserve buffer spans, accept interleaved returns by slot ID and reclaim completed spans in allocation order.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			live <= 0;
			on_bus <= 0;
			consumed <= 0;
			next_slot <= 0;
			head <= 0;
			wp <= 0;
			scan <= 0;
			hold <= 0;
			held <= 0;
		end
		else begin
			if(alloc)begin
				live[next_slot] <= 1;
				consumed[next_slot] <= 0;
				on_bus[next_slot] <= 0;
				base[next_slot] <= wp;
				sub_id[next_slot] <= sub_ch;
				length[next_slot] <= len;
				seqno[next_slot] <= ticket;
				written[next_slot] <= 0;
				taken[next_slot] <= 0;
				wp <= A'(wp + len + 1);
				next_slot <= next_slot + 1'b1;
			end
			if(posted)begin
				on_bus[posted_slot] <= 1;
			end
			if(rx)begin
				ram[A'(base[rs]+written[rs])] <= {r.resp, r.data};
				written[rs] <= written[rs] + 1'b1;
				if(r.last)begin
					on_bus[rs] <= 0;
				end
			end
			if(valid && !pop)begin
				hold <= 1;
				held <= pick;
			end
			if(valid && pop)begin
				hold <= 0;
				scan <= pick + 1'b1;
				taken[pick] <= taken[pick] + 1'b1;
				if(rsp.last)begin
					consumed[pick] <= 1;
				end
			end
			if(reclaim)begin
				live[head] <= 0;
				consumed[head] <= 0;
				head <= head + 1'b1;
			end
		end
	end

	// Charge all beats at allocation and restore credits when the oldest span is reclaimed.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			credit <= (A + 1)'(DEPTH);
		end
		else begin
			credit <= credit - (alloc ? (A + 1)'(int'(len) + 1) : 0) + (reclaim ? (A + 1)'(int'(length[head]) + 1) : 0);
		end
	end
endmodule
