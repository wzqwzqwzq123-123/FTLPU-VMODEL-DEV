// Read switch. Request clients are I-desc, D-desc, NI loaders, ND movers.
// A channel sees its original burst order, including across mode changes.
module lpu_miu
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS,
	localparam int N = 2 + ni(M) + nd(M)
) (
	input logic clk_i,
	input logic rst_ni,

	// DDR routing policy and port eligibility.
	input logic striped_i,
	input logic [1:0] stripe_size_i,
	input logic [M-1:0] i_mask,
	input logic [M-1:0] d_mask,
	input logic [M-1:0] external_quarantine,

	// Descriptor, instruction and data clients.
	input logic [N-1:0] req_valid,
	output logic [N-1:0] req_ready,
	input rd_req_t req[N],
	output logic [N-1:0] rsp_valid,
	input logic [N-1:0] rsp_ready,
	output rd_rsp_t rsp[N],

	// Physical DDR read channels and port isolation.
	output logic [M-1:0] arvalid,
	output logic [M-1:0] rready,
	output logic [M-1:0] port_isolated,
	input logic [M-1:0] arready,
	input logic [M-1:0] rvalid,
	output ax_t ar[M],
	input r_t r[M]
);
	localparam int NI = ni(M);
	typedef struct packed {
		rd_req_t req;
		logic [2:0] sub_ch;
		logic [7:0] ticket;
	} entry_t;
	logic [M-1:0][3:0] full, enq, deq;
	logic [M-1:0][3:0] reject_pop;
	logic [M-1:0][3:0][7:0] reject_index;
	logic [M-1:0][3:0][$clog2(N)-1:0] src;
	entry_t q[M][4];
	logic [N-1:0][7:0] alloc_seq, retire_seq;
	logic [M-1:0][2:0][7:0] free_beats;
	logic [M-1:0][2:0] slot_free, rv, rpop;
	rd_rsp_t ret[M][3];
	logic [M-1:0][2:0][2:0] ret_sub;
	logic [$clog2(N)-1:0] first_client;
	logic [$clog2(M)-1:0] first_port;

	function automatic int group_of(int c);
		return c < 2 ? 0 : c < 2 + NI ? 1 : c < 2 + NI + M / 2 ? 2 : 3;
	endfunction
	initial
		if(!(M inside {4, 6, 8}))begin
			$fatal(1, "unsupported physical port count");
		end

	// Different clients can enter distinct lanes on the same edge. Mask bits
	// are preferred ports under contention, not a barrier to idle borrowing.
	// Assign each requesting client a physical port and input group with room for its whole burst.
	always_comb begin
		logic d_demand, i_demand;
		d_demand = |req_valid[N-1:NI+2];
		i_demand = |req_valid[NI+1:2];
		enq = '0;
		src = '0;
		req_ready = '0;
		for(int j = 0; j < N; j++)begin
			int c, g, pl, idx, best, pick, k;
			logic [M-1:0] eligible, pref, route_mask;
			c = int'(first_client) + j;
			if(c >= N)begin
				c -= N;
			end
			g = group_of(c);
			pl = g < 2 ? g : 2;
			eligible = 0;
			for(int p = 0; p < M; p++)begin
				eligible[p] = !port_isolated[p] && !external_quarantine[p] && !enq[p][g] &&
					(!full[p][g] || deq[p][g]) && slot_free[p][pl] && free_beats[p][pl] > req[c].len;
			end
			pref = (g == 1 && d_demand) ? i_mask : (g >= 2 && i_demand) ? d_mask : '1;
			// Do not invade a contended owner's quota even if all own slots are
			// occupied. If there is no healthy owned port, operate in degraded mode.
			route_mask = ~(port_isolated | external_quarantine);
			if(|(pref & route_mask))begin
				route_mask &= pref;
			end
			eligible &= route_mask;
			k = $countones(route_mask);
			pick = -1;
			best = 2147483647;
			idx = striped_i && k != 0 ? folded_mod(req[c].addr >> (8 + int'(stripe_size_i)), k) : 0;
			for(int n = 0; n < M; n++)begin
				int p, load;
				p = striped_i ? n : int'(first_port) + n;
				if(p >= M)begin
					p -= M;
				end
				load = rx_depth(plane_t'(pl)) - int'(free_beats[p][pl]);
				if(striped_i && route_mask[p])begin
					if(idx == 0 && eligible[p])begin
						pick = p;
					end
					idx--;
				end
				if(!striped_i && eligible[p] && load < best)begin
					pick = p;
					best = load;
				end
			end
			if(req_valid[c] && pick >= 0)begin
				req_ready[c] = 1;
				enq[pick][g] = 1;
				src[pick][g] = $clog2(N)'(c);
			end
		end
	end

	// Rotate the starting port and client after admitting at least one request.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			first_port <= 0;
			first_client <= 0;
		end
		else begin
			if(|req_ready)begin
				first_port <= first_port == M - 1 ? '0 : first_port + 1'b1;
				first_client <= first_client == N - 1 ? '0 : first_client + 1'b1;
			end
		end
	end

	// Allocate one ticket per admitted burst and retire it on the client's last R handshake.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			alloc_seq <= '0;
			retire_seq <= '0;
		end
		else begin
			for(int c = 0; c < N; c++)begin
				if(req_ready[c])begin
					alloc_seq[c] <= alloc_seq[c] + 1'b1;
				end
				if(rsp_valid[c] && rsp_ready[c] && rsp[c].last)begin
					retire_seq[c] <= retire_seq[c] + 1'b1;
				end
			end
		end
	end

	// Track the queued request for each port and group. An enqueue can replace a request removed on this edge.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			full <= '0;
			reject_index <= '0;
		end
		else begin
			for(int p = 0; p < M; p++)begin
				for(int g = 0; g < 4; g++)begin
					if(deq[p][g])begin
						full[p][g] <= 0;
					end
					if(reject_pop[p][g])begin
						reject_index[p][g] <= reject_index[p][g] + 1'b1;
						if(reject_index[p][g] == q[p][g].req.len)begin
							full[p][g] <= 0;
						end
					end
					if(enq[p][g])begin
						int c;
						c = int'(src[p][g]);
						full[p][g] <= 1;
						q[p][g] <= '{
							req: req[c],
							sub_ch: 3'(g == 0 ? c : g == 1 ? c - 2 : c - 2 - NI),
							ticket: alloc_seq[c]
						};
					end
				end
			end
		end
	end
	for(genvar p = 0; p < M; p++)begin : g_port
		logic [2:0] exp_r;
		logic [3:0] ok;
		logic [1:0] grant, turn;
		logic [2:0][2:0] slot;
		plane_t sel_pl;
		logic pick, read_fault;
		wire [1:0] ret_pl = r[p].id[7:6];

		// Select an eligible group on this port; the descriptor group has final priority.
		always_comb begin
			for(int g = 0; g < 4; g++)begin
				ok[g] = full[p][g] && slot_free[p][g<2?g : 2] && (free_beats[p][g<2?g : 2] > q[p][g].req.len);
			end
			grant = 0;
			pick = 0;
			for(int n = 0; n < 4; n++)begin
				logic [1:0] g;
				g = turn + 2'(n);
				if(!pick && ok[g])begin
					grant = g;
					pick = 1;
				end
			end
			if(i_mask[p] && ok[1])begin
				grant = 1;
			end
			if(d_mask[p] && (ok[2] || ok[3]))begin
				grant = ok[2] && (!ok[3] || turn != 3) ? 2 : 3;
			end
			if(ok[0])begin
				grant = 0;
			end
			sel_pl = grant < 2 ? plane_t'(grant) : DATA;
			deq[p] = 0;
			if(pick && !port_isolated[p] && !external_quarantine[p] && !read_fault &&
				(!arvalid[p] || arready[p]))begin
				deq[p][grant] = 1;
			end
		end
		assign rready[p] = rst_ni && !port_isolated[p];
		assign read_fault = rvalid[p] && (ret_pl == 3 || !exp_r[ret_pl]);
		for(genvar b = 0; b < 3; b++)begin : g_plane
			localparam int A = $clog2(rx_depth(plane_t'(b)));
			logic [A:0] credit;
			assign free_beats[p][b] = 8'(credit);

			lpu_miu_rx_pool #(
				.M(M),
				.PL(plane_t'(b))
			) pool (
				.clk_i,
				.rst_ni,
				.quarantine(port_isolated[p]),
				.credit,
				.slot_free(slot_free[p][b]),
				.next_slot(slot[b]),
				.alloc((|deq[p]) && sel_pl == b),
				.sub_ch(q[p][grant].sub_ch),
				.len(q[p][grant].req.len),
				.ticket(q[p][grant].ticket),
				.posted(arvalid[p] && arready[p] && ar[p].id[7:6] == b),
				.posted_slot(ar[p].id[2:0]),
				.rx(rvalid[p] && rready[p] && !read_fault && ret_pl == b),
				.r(r[p]),
				.expected(exp_r[b]),
				.want(retire_seq),
				.valid(rv[p][b]),
				.pop(rpop[p][b]),
				.owner(ret_sub[p][b]),
				.rsp(ret[p][b])
			);
		end

		// Hold AR until accepted and isolate the port on an unexpected R response.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				arvalid[p] <= 0;
				ar[p] <= '0;
				port_isolated[p] <= 0;
				turn <= 0;
			end
			else begin
				if(read_fault || external_quarantine[p])begin
					port_isolated[p] <= 1;
				end
				if(arvalid[p] && arready[p])begin
					arvalid[p] <= 0;
				end
				if(|deq[p])begin
					arvalid[p] <= 1;
					turn <= grant + 1'b1;
					ar[p] <= '{
						addr: q[p][grant].req.addr,
						id: {sel_pl, q[p][grant].sub_ch, slot[sel_pl]},
						len: q[p][grant].req.len,
						size: 3'd5,
						burst: 2'b01
					};
				end
			end
		end
	end

	// Return each client's next ticket from a response pool or from a rejected request.
	always_comb begin
		rsp_valid = '0;
		rpop = '0;
		reject_pop = '0;
		foreach (rsp[c])begin
			rsp[c] = '0;
		end
		for(int p = 0; p < M; p++)begin
			for(int b = 0; b < 3; b++)begin
				if(rv[p][b])begin
					int c;
					c = client_idx(M, plane_t'(b), ret_sub[p][b]);
					rsp[c] = ret[p][b];
					rsp_valid[c] = 1;
					rpop[p][b] = rsp_ready[c];
				end
			end
		end
		// Stage-1 accepted before quarantine but had not published AR yet.
		for(int p = 0; p < M; p++)begin
			for(int g = 0; g < 4; g++)begin
				if(port_isolated[p] && full[p][g])begin
					int c;
					c = client_idx(M, g == 0 ? DESC : g == 1 ? INS : DATA, q[p][g].sub_ch);
					if(q[p][g].ticket == retire_seq[c])begin
						rsp_valid[c] = 1;
						rsp[c] = '{data: 0, resp: 2'b11, last: reject_index[p][g] == q[p][g].req.len};
						reject_pop[p][g] = rsp_ready[c];
					end
				end
			end
		end
	end
endmodule
