// AXI4 W has no ID. Bind each source to one port until accepted WLAST;
// never switch its W stream on a mask update or when AW is stalled.
module lpu_miu_writer
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS
) (
	input logic clk_i,
	input logic rst_ni,

	// Routing policy, instruction demand and healthy data ports.
	input logic striped_i,
	input logic [1:0] stripe_size_i,
	input logic [M-1:0] d_mask,
	input logic [M-1:0] read_isolated,
	input logic i_pending,

	// Client write address, data and response.
	input logic [M-1:0] av,
	input logic [M-1:0] wv,
	input rd_req_t a[M],
	input w_t w[M],
	output logic [M-1:0] aok,
	output logic [M-1:0] wok,
	output logic [M-1:0] bv,
	output logic [M-1:0][1:0] resp,

	// Physical DDR write channels and isolation.
	input logic [M-1:0] awready,
	input logic [M-1:0] wready,
	input logic [M-1:0] bvalid,
	input b_t b[M],
	output logic [M-1:0] awvalid,
	output logic [M-1:0] wvalid,
	output logic [M-1:0] bready,
	output logic [M-1:0] bad_port,
	output ax_t aw[M],
	output w_t wd[M]
);
	logic [M-1:0] busy, awend, wend, choose;
	logic [2:0] rr;
	logic [M-1:0][2:0] sel, bind_src, slot, free_slot;
	logic [M-1:0][7:0] live, posted, seen;
	logic [2:0] owner[M][8];
	logic [1:0] result[M][8];
	logic [M-1:0][7:0] remain;
	logic [M-1:0][7:0] release_b;

	// Bind each accepted write address to an eligible physical port and an available response slot.
	always_comb begin
		logic [M-1:0] used;
		used = 0;
		choose = 0;
		sel = '0;
		aok = '0;
		for(int p = 0; p < M; p++)begin
			free_slot[p] = 0;
			for(int j = 7; j >= 0; j--)begin
				if(!live[p][j])begin
					free_slot[p] = 3'(j);
				end
			end
			if(busy[p])begin
				used[bind_src[p]] = 1;
			end
		end
		for(int k = 0; k < M; k++)begin
			int c, n, best, chosen, idx;
			logic [M-1:0] ok, route_mask;
			c = int'(rr) + k;
			if(c >= M)begin
				c -= M;
			end
			route_mask = ~(bad_port | read_isolated);
			if(i_pending && (|(d_mask & route_mask)))begin
				route_mask &= d_mask;
			end
			ok = route_mask & ~(busy | choose);
			for(int p = 0; p < M; p++)begin
				if(&live[p])begin
					ok[p] = 0;
				end
			end
			n = $countones(route_mask);
			best = 9;
			chosen = -1;
			idx = n != 0 ? folded_mod(a[c].addr >> (8 + int'(stripe_size_i)), n) : 0;
			for(int j = 0; j < M; j++)begin
				int p, load;
				p = striped_i ? j : int'(rr) + j;
				if(p >= M)begin
					p -= M;
				end
				load = $countones(live[p]);
				if(striped_i && route_mask[p])begin
					if(idx == 0 && ok[p])begin
						chosen = p;
					end
					idx--;
				end
				if(!striped_i && ok[p] && load < best)begin
					best = load;
					chosen = p;
				end
			end
			if(av[c] && !used[c] && chosen >= 0)begin
				choose[chosen] = 1;
				sel[chosen] = 3'(c);
				aok[c] = 1;
			end
		end
	end

	// Route W beats and propagate WREADY to the source bound to each active port.
	always_comb begin
		wok = 0;
		for(int p = 0; p < M; p++)begin
			wd[p] = w[bind_src[p]];
			wvalid[p] = busy[p] && !wend[p] && wv[bind_src[p]];
			if(busy[p] && !wend[p])begin
				wok[bind_src[p]] = wready[p];
			end
		end
	end

	// Select an observed B response only when its ticket is next for the originating client.
	always_comb begin
		bv = 0;
		resp = '0;
		release_b = '0;
		for(int p = 0; p < M; p++)begin
			for(int j = 0; j < 8; j++)begin
				if(seen[p][j] && !bv[owner[p][j]])begin
					bv[owner[p][j]] = 1;
					resp[owner[p][j]] = result[p][j];
					release_b[p][j] = 1;
				end
			end
		end
	end

	// Rotate source arbitration after binding a write.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			rr <= 0;
		end
		else if(|choose)begin
			rr <= rr == M - 1 ? 0 : rr + 1'b1;
		end
	end
	for(genvar p = 0; p < M; p++)begin : g_aw
		wire af = awvalid[p] && awready[p], wf = wvalid[p] && wready[p];
		wire tail = wf && wd[p].last;
		wire [2:0] bs = b[p].id[2:0];
		wire matched = posted[p][bs] && b[p].id == {DATA, owner[p][bs], bs};
		assign bready[p] = rst_ni && !bad_port[p];

		// Hold the port binding through AW and W, match B by ID, and isolate a port on an invalid response.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				busy[p] <= 0;
				awend[p] <= 0;
				wend[p] <= 0;
				awvalid[p] <= 0;
				bad_port[p] <= 0;
				live[p] <= 0;
				posted[p] <= 0;
				seen[p] <= 0;
				bind_src[p] <= 0;
				remain[p] <= 0;
				slot[p] <= 0;
				aw[p] <= '0;
			end
			else begin
				if(choose[p])begin
					busy[p] <= 1;
					awend[p] <= 0;
					wend[p] <= 0;
					awvalid[p] <= 1;
					bind_src[p] <= sel[p];
					slot[p] <= free_slot[p];
					live[p][free_slot[p]] <= 1;
					owner[p][free_slot[p]] <= sel[p];
					remain[p] <= a[sel[p]].len;
					aw[p] <= '{a[sel[p]].addr, {DATA, sel[p], free_slot[p]}, a[sel[p]].len, 3'd5, 2'b01};
				end
				if(af)begin
					awvalid[p] <= 0;
					awend[p] <= 1;
				end
				if(wf)begin
					remain[p] <= remain[p] - 1'b1;
					if(wd[p].last != (remain[p] == 0))begin
						bad_port[p] <= 1;
					end
				end
				if(tail)begin
					wend[p] <= 1;
				end
				if(busy[p] && (awend[p] || af) && (wend[p] || tail))begin
					posted[p][slot[p]] <= 1;
					busy[p] <= 0;
				end
				if(bvalid[p] && bready[p])begin
					if(!matched)begin
						bad_port[p] <= 1;
					end
					else begin
						posted[p][bs] <= 0;
						seen[p][bs] <= 1;
						result[p][bs] <= b[p].resp;
					end
				end
				for(int j = 0; j < 8; j++)begin
					if((bad_port[p] || read_isolated[p]) && posted[p][j])begin
						posted[p][j] <= 0;
						seen[p][j] <= 1;
						result[p][j] <= 2'b11;
					end
					if(release_b[p][j])begin
						if(!bad_port[p] && !read_isolated[p])begin
							live[p][j] <= 0;
						end
						seen[p][j] <= 0;
					end
				end
			end
		end
	end
endmodule
