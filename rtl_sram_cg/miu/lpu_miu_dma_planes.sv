// AXI-Lite doorbells -> actual DDR descriptor fetch -> movers -> native
// endpoints. I endpoint ready denotes a physical write/control acknowledgement,
// D mem_ret denotes native retirement, not acceptance into a transport FIFO.
module lpu_miu_dma_planes
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS,
	T = 4,
	F = 52,
	ROWS = 8192,
	parameter int RT = lpu_pkg::dma_mixed_rt(T * 8),
	Q = lpu_pkg::dma_mixed_q(T * 8),
	parameter bit ARM = ENABLE_SOC_ARM_CTRL,
	PP = ENABLE_IMEM_PINGPONG,
	localparam int NI = ni(M),
	ND = nd(M),
	NW = 2 * waves(M),
	NC = 2 + NI + ND,
	NR = NI + ND + 2,
	V = T * 8
) (
	input logic clk_i,
	input logic rst_ni,

	// Host AXI-Lite doorbells and status.
	input logic awvalid,
	input logic wvalid,
	input logic bready,
	input logic arvalid,
	input logic rready,
	input logic [15:0] awaddr,
	input logic [15:0] araddr,
	input logic [31:0] wdata,
	input logic [3:0] wstrb,
	output logic awready,
	output logic wready,
	output logic bvalid,
	output logic arready,
	output logic rvalid,
	output logic [1:0] bresp,
	output logic [1:0] rresp,
	output logic [31:0] rdata,

	// Physical DDR channels indexed by port.
	output logic [M-1:0] marv,
	output logic [M-1:0] mrr,
	output logic [M-1:0] mawv,
	output logic [M-1:0] mwv,
	output logic [M-1:0] mbr,
	output logic [M-1:0] isolated,
	input logic [M-1:0] marr,
	input logic [M-1:0] mrv,
	input logic [M-1:0] mawr,
	input logic [M-1:0] mwr,
	input logic [M-1:0] mbv,
	output ax_t mar[M],
	output ax_t maw[M],
	output w_t mw[M],
	input r_t mr[M],
	input b_t mb[M],

	// Instruction descriptors and iMEM writes indexed by mover.
	output logic [NI-1:0] icmd,
	output logic [NI-1:0] iwvalid,
	output logic [NI-1:0] ifail,
	output i_desc_t imeta[NI],
	input logic [NI-1:0] icmd_ready,
	input logic [NI-1:0] icmd_error,
	input logic [NI-1:0] iwready,
	input logic [NI-1:0] iwerror,
	output logic [NI-1:0][16:0] iwaddr,
	output logic [NI-1:0][1:0] iwcount,
	output logic [NI-1:0][255:0] iwords,

	// Native MEM requests and retirement indexed by wave lane.
	output logic [NW-1:0] mem_req,
	output logic [NW-1:0] mem_write,
	output logic [NW-1:0][6:0] mem_bank,
	output logic [NW-1:0][4:0] mem_stream,
	output logic [NW-1:0][14:0] mem_row,
	output logic [NW-1:0][V*8-1:0] mem_data,
	input logic [NW-1:0][V*8-1:0] mem_q,
	input logic [NW-1:0] mem_ready,
	input logic [NW-1:0] mem_ret,
	input logic [NW-1:0] mem_err,
	// P descriptors are fetched via the peer plane's independent TCM port.
	output logic p_req,
	input logic p_ready,
	output rd_req_t p_addr,
	input logic p_rvalid,
	input rd_rsp_t p_r,
	output logic p_rready,
	output logic [1:0] p_valid,
	output logic [1:0][255:0] p_desc,
	input logic [1:0] p_done,
	input logic [1:0] p_error,

	// Bank claims and weight lease visibility.
	input logic [4*F-1:0] inflight,
	input logic [4*F-1:0] external_claim,
	output logic [4*F-1:0] protect,
	output logic [4*F-1:0] readable,
	output logic [NW-1:0] weight_wave,

	// Feature enables, interrupts and target status.
	input logic weight_enabled,
	input logic q_enabled,
	output logic irq,
	output logic [NI-1:0][11:0] inspect,
	input logic [NI-1:0][31:0] target_status,

	// QCTL feedback and completion events.
	input qin_t qfb,
	output qout_t qctl,
	output logic [63:0] event_status
);
	logic [M-1:0] im, dm, ri, wi;
	logic striped;
	logic [1:0] stripe_size;
	logic [NC-1:0] iv, ir, ov, orr;
	rd_req_t rq[NC];
	rd_rsp_t rs[NC];
	logic wx, wwbad, wrbad;
	logic [15:0] wwa, wra;
	logic [31:0] wwd, wrd;
	logic [ND-1:0]
		wwanted, wfree, wtake, whold, wdone, wpost, waccepted, wresult, werr, wslot, wlast, wexpert, xlive, wempty;
	logic wfailed, xabort;
	logic [63:0] wcycle, wepoch;
	logic [7:0] wsig;
	d_desc_t wdescs[ND], segment;

	lpu_miu_weight_ctrl #(
		.M(M),
		.T(T),
		.F(F),
		.ROWS(ROWS),
		.ARM(ARM)
	) weight (
		.clk_i,
		.rst_ni,
		.enabled(weight_enabled),
		.wr(wx),
		.wa(wwa),
		.ra(wra),
		.wd(wwd),
		.wbad(wwbad),
		.rbad(wrbad),
		.rd(wrd),
		.want(wwanted),
		.free_engine(wfree),
		.desc(wdescs),
		.take(wtake),
		.hold(whold),
		.done(wdone),
		.failed(wfailed),
		.sig(wsig),
		.post(wpost),
		.accepted(waccepted),
		.result(wresult),
		.err(werr),
		.result_slot(wslot),
		.result_last(wlast),
		.result_expert(wexpert),
		.expert_live(xlive),
		.empty_engine(wempty),
		.segment,
		.cycle_no(wcycle),
		.epoch(wepoch),
		.abort_expert(xabort),
		.inflight,
		.external_claim,
		.protect,
		.readable
	);
	logic [NR-1:0] pending, fetched, completed, failed;
	logic [NR-1:0][ 63:0] addr;
	logic [NI-1:0][255:0] di;
	logic [ND-1:0][511:0] dd;
	logic [NI-1:0] ivd, ibad, itake, ibusy, idone, ifault, icancel;
	logic [ND-1:0] dvd, dbad, dtake, dav, dar, dwv, dwr, dbv;
	logic [ND-1:0][1:0] db;
	logic [1:0] pv, pbad;
	rd_req_t da[ND];
	w_t dw[ND];
	logic [NR-1:0][63:0] signal_evt;
	logic [63:0] events_set;
	logic [31:0] pending_bytes;
	logic [NI-1:0][31:0] in_service_bytes;

	// Sum instruction bytes still in the movers and pending LOAD descriptors, saturating the CSR count.
	always_comb begin
		logic [63:0] sum;
		sum = 0;
		for(int i = 0; i < NI; i++)begin
			i_desc_t packet;
			packet = i_desc_t'(di[i]);
			sum += in_service_bytes[i];
			if(ivd[i] && packet.opcode == LOAD_IMEM)begin
				sum += packet.bytes;
			end
		end
		pending_bytes = (|sum[63:32]) ? '1 : sum[31:0];
	end

	// Combine completion event masks from all descriptor rings.
	always_comb begin
		events_set = 0;
		for(int i = 0; i < NR; i++)begin
			events_set |= signal_evt[i];
		end
	end
	// Report a physical port as isolated when either its read or write path has quarantined it.
	assign isolated = ri | wi;

	lpu_miu_csr #(
		.M(M),
		.ARM(ARM),
		.PP(PP)
	) csr (
		.*,
		.i_mask(im),
		.d_mask(dm),
		.rd_fire(mrv & mrr),
		.wr_fire(mwv & mwr),
		.i_pending_bytes(pending_bytes),
		.i_wait((|iv[2+:NI]) && !(|(iv[2+:NI] & ir[2+:NI]))),
		.desc_addr(addr),
		.events(event_status)
	);

	lpu_miu #(
		.M(M)
	) reads (
		.clk_i,
		.rst_ni,
		.striped_i(striped),
		.stripe_size_i(stripe_size),
		.i_mask(im),
		.d_mask(dm),
		.external_quarantine(wi),
		.req_valid(iv),
		.req_ready(ir),
		.req(rq),
		.rsp_valid(ov),
		.rsp_ready(orr),
		.rsp(rs),
		.arvalid(marv),
		.arready(marr),
		.ar(mar),
		.rvalid(mrv),
		.rready(mrr),
		.r(mr),
		.port_isolated(ri)
	);

	lpu_miu_writer #(
		.M(M)
	) writes (
		.clk_i,
		.rst_ni,
		.striped_i(striped),
		.stripe_size_i(stripe_size),
		.d_mask(dm),
		.read_isolated(ri),
		.i_pending(|iv[NI+1:2]),
		.av(dav),
		.a(da),
		.aok(dar),
		.wv(dwv),
		.w(dw),
		.wok(dwr),
		.bv(dbv),
		.resp(db),
		.awvalid(mawv),
		.awready(mawr),
		.aw(maw),
		.wvalid(mwv),
		.wready(mwr),
		.wd(mw),
		.bready(mbr),
		.bvalid(mbv),
		.b(mb),
		.bad_port(wi)
	);

	lpu_miu_desc_fetch #(
		.N(NI)
	) ifetch (
		.clk_i,
		.rst_ni,
		.pending(pending[0+:NI]),
		.addr(addr[0+:NI]),
		.fetched(fetched[0+:NI]),
		.valid(ivd),
		.bad(ibad),
		.descriptor(di),
		.consume(itake),
		.req_valid(iv[0]),
		.req_ready(ir[0]),
		.req(rq[0]),
		.rsp_valid(ov[0]),
		.rsp_ready(orr[0]),
		.rsp(rs[0])
	);

	lpu_miu_desc_fetch #(
		.N(ND),
		.BEATS(2)
	) dfetch (
		.clk_i,
		.rst_ni,
		.pending(pending[NI+:ND]),
		.addr(addr[NI+:ND]),
		.fetched(fetched[NI+:ND]),
		.valid(dvd),
		.bad(dbad),
		.descriptor(dd),
		.consume(dtake),
		.req_valid(iv[1]),
		.req_ready(ir[1]),
		.req(rq[1]),
		.rsp_valid(ov[1]),
		.rsp_ready(orr[1]),
		.rsp(rs[1])
	);

	lpu_miu_desc_fetch #(
		.N(2)
	) pfetch (
		.clk_i,
		.rst_ni,
		.pending(pending[NI+ND+:2]),
		.addr(addr[NI+ND+:2]),
		.fetched(fetched[NI+ND+:2]),
		.valid(pv),
		.bad(pbad),
		.descriptor(p_desc),
		.consume(completed[NI+ND+:2]),
		.req_valid(p_req),
		.req_ready(p_ready),
		.req(p_addr),
		.rsp_valid(p_rvalid),
		.rsp_ready(p_rready),
		.rsp(p_r)
	);
	assign p_valid = pv & ~pbad;
	assign completed[NI+ND+:2] = pv & (p_done | pbad);
	assign failed[NI+ND+:2] = pbad | p_error;
	for(genvar j = 0; j < 2; j++)begin : g_peer_event
		wire p_desc_t d = p_desc_t'(p_desc[j]);
		assign signal_evt[NI+ND+j] = completed[NI+ND+j] && !failed[NI+ND+j] && d.signal_id[7] ?
			(64'b1 << d.signal_id[5:0]) : 0;
	end
	for(genvar i = 0; i < NI; i++)begin : g_loader
		wire i_desc_t d = i_desc_t'(di[i]);
		i_desc_t saved;
		logic ready, endpoint_fail;
		wire dep = !d.dep_id[7] || event_status[d.dep_id[5:0]];
		wire invalid = ibad[i] || d.opcode > ARM_SLOT_SWAP || (!PP && d.slot) || d.hem != (i / reasm_per_hem(
			M
		)) || (|d.reserved) || d.dep_id[6] || d.signal_id[6];
		assign imeta[i] = ibusy[i] || idone[i] ? saved : d;
		wire local_op = d.opcode inside {WAIT_EVENT, SIGNAL_EVENT};
		wire issue = ivd[i] && ready && !idone[i] && (invalid || dep);
		assign icmd[i] = issue && !invalid && !local_op;
		assign itake[i] = issue && (invalid || local_op || icmd_ready[i]);
		wire start_load = itake[i] && !invalid && d.opcode == LOAD_IMEM && !icmd_error[i];

		// Save the accepted instruction descriptor and remember target write errors until the next load.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				endpoint_fail <= 0;
			end
			else if(start_load)begin
				saved <= d;
				endpoint_fail <= 0;
			end
			else if(iwvalid[i] && iwready[i] && iwerror[i])begin
				endpoint_fail <= 1;
			end
		end
		assign completed[i] = idone[i] || (itake[i] && !start_load);
		assign failed[i] = idone[i] ? (ifault[i] || endpoint_fail) : (invalid || (!local_op && icmd_error[i]));
		wire [7:0] sig = idone[i] ? saved.signal_id : d.signal_id;
		assign signal_evt[i] = completed[i] && !failed[i] && sig[7] ? (64'b1 << sig[5:0]) : 0;
		assign ifail[i] = idone[i] && failed[i];

		lpu_idma_engine #(
			.OUT(8 * M)
		) engine (
			.clk_i,
			.rst_ni,
			.cmd_valid(start_load),
			.cmd_ready(ready),
			.src(d.addr),
			.bytes(d.bytes),
			.imem_base(d.base),
			.words(d.words),
			.fmt128(d.fmt128),
			.cancel(endpoint_fail || icancel[i]),
			.req_valid(iv[2+i]),
			.req_ready(ir[2+i]),
			.req(rq[2+i]),
			.rsp_valid(ov[2+i]),
			.rsp_ready(orr[2+i]),
			.rsp(rs[2+i]),
			.wr_valid(iwvalid[i]),
			.wr_ready(iwready[i]),
			.wr_addr(iwaddr[i]),
			.wr_count(iwcount[i]),
			.wr_words(iwords[i]),
			.busy(ibusy[i]),
			.done(idone[i]),
			.failed(ifault[i]),
			.pending_bytes(in_service_bytes[i])
		);
	end
	for(genvar i = 0; i < ND; i++)begin : g_mover
		localparam int X = 2 + NI + i, B = dbase(M, i), C = dcontexts(M, i);
		wire d_desc_t d = d_desc_t'(dd[i]);
		logic cr, res, err, rav, rar, rrv, rrr, rl, av, ar, wv, wr, wl;
		rd_req_t ra, a;
		logic [V*8-1:0] ret_data, wdata_v;
		logic [1:0] resp_v;
		logic [7:0] sig_q;
		// Never lower an unchecked expert or background request into a direct LOAD.
		wire weight_op = d.opcode inside {BG_WEIGHT_LOAD, EXPERT_LOAD};
		wire invalid = dbad[i] || d.opcode > EXPERT_LOAD || (!weight_enabled && weight_op) || d.hem != (i / (ND / 2)) ||
			(|d.reserved) || d.dep_id[6] || d.signal_id[6] ||
			(d.opcode != EXPERT_LOAD && (d.row[15] || d.row_step[15] || int'(d.stream) < 32 - waves(
			M
		)));
		wire allow_desc = dvd[i] && (invalid || !d.dep_id[7] || event_status[d.dep_id[5:0]]);
		wire fast = d.opcode == DIRECT_LOAD && !invalid;
		wire fa, fr, fd, fe, fav, frr, sav, srr, sv, sw, sbusy;
		rd_req_t fax, sax;
		wire [7:0] fsig;
		wire [6:0] sb;
		wire [4:0] ss;
		wire [14:0] srow;
		wire [V*8-1:0] sd;
		wire [C-1:0] fv;
		wire [C-1:0][6:0] fb;
		wire [C-1:0][4:0] fstream;
		wire [C-1:0][14:0] frow;
		wire [C-1:0][V*8-1:0] fdata;
		assign wdescs[i] = d;
		assign wwanted[i] = allow_desc && weight_op && !invalid;
		wire [C-1:0] weight_ctx, expert_ctx;
		wire fw;
		wire [C-1:0] fw_live = weight_ctx;
		assign wempty[i] = !fa && cr && !res;
		assign wfree[i] = !sbusy && !res && (!fa || (|fw_live));  // normal and leased batches never mix
		assign waccepted[i] = wpost[i] && fr;
		assign wresult[i] = fd && fw;
		assign werr[i] = fe;
		assign xlive[i] = |expert_ctx;
		wire normal = allow_desc && !whold[i] && !(|fw_live) && (!weight_op || invalid);
		wire scalar_result = res;
		wire ring_load_done = fd && (!fw || !wexpert[i]);
		assign dtake[i] = wtake[i] || (normal && (fast ? (fr && !sbusy && !res) : (!fa && cr)));

		// Capture the completion event ID before this data mover starts a non-fast descriptor.
		always_ff @(posedge clk_i) begin
			if(dtake[i] && !fast)begin
				sig_q <= d.signal_id;
			end
		end
		assign completed[NI+i] = wdone[i] || ring_load_done || scalar_result || (dtake[i] && invalid);
		assign failed[NI+i] = wdone[i] ? wfailed : ring_load_done ? fe : scalar_result ? err : invalid;
		wire [7:0] dsig = wdone[i] ? wsig : ring_load_done ? fsig : sig_q;
		assign signal_evt[NI+i] = (wdone[i] || ring_load_done || scalar_result) && !failed[NI+i] && dsig[7] ?
			(64'b1 << dsig[5:0]) : 0;
		wire d_desc_t load_desc = wpost[i] ? segment : d;

		lpu_miu_load_contexts #(
			.C(C),
			.V(V),
			.RT(RT),
			.ROWS(ROWS),
			.BANKS(2 * F),
			.OUT(8 * M)
		) loads (
			.clk_i,
			.rst_ni,
			.offer(wpost[i] || (normal && fast && !sbusy && !res)),
			.d(load_desc),
			.admit(fr),
			.active(fa),
			.done(fd),
			.error(fe),
			.signal_id(fsig),
			.cycle_i(wcycle),
			.generation_i(wepoch),
			.abort_expert(xabort),
			.weight_live(weight_ctx),
			.expert_live(expert_ctx),
			.result_slot(wslot[i]),
			.result_last(wlast[i]),
			.result_weight(fw),
			.result_expert(wexpert[i]),
			.av(fav),
			.ar(ir[X] && fa),
			.ax(fax),
			.rv(ov[X] && fa),
			.rr(frr),
			.r(rs[X]),
			.mv(fv),
			.mr(mem_ready[B+:C]),
			.ret(fa ? mem_ret[B+:C] : '0),
			.me(mem_err[B+:C]),
			.bank(fb),
			.stream(fstream),
			.row(frow),
			.payload(fdata)
		);
		assign iv[X] = fa ? fav : sav;
		assign rq[X] = fa ? fax : sax;
		assign orr[X] = fa ? frr : srr;
		for(genvar j = 0; j < C; j++)begin : g_native
			assign weight_wave[B+j] = weight_ctx[j];
			assign mem_req[B+j] = fa ? fv[j] : j == 0 && sv;
			assign mem_write[B+j] = fa || sw;
			assign mem_bank[B+j] = fa ? fb[j] : sb;
			assign mem_row[B+j] = fa ? frow[j] : srow;
			assign mem_stream[B+j] = fa ? fstream[j] : ss;
			assign mem_data[B+j] = fa ? fdata[j] : sd;
		end
		wire d_desc_t work = d;

		lpu_dma_data_channel #(
			.W(V * 8),
			.RT(RT),
			.Q(Q),
			.ROWS(ROWS),
			.BANKS(2 * F),
			.EXPLICIT_MEM_LAYOUT(1),
			.MEM_SLOTS(16 + T),
			.WIRE_BEAT_BYTES(32),
			.MAX_VECTOR_BURST(MIU_MAX_BURST_BEATS * (32 / V))
		) mover (
			.clk_i,
			.rst_ni,
			.enable_i(1'b1),
			.isolated_i(1'b0),
			.cancel_i(1'b0),
			.desc_valid_i(normal && !invalid && !fast && !fa),
			.desc_ready_o(cr),
			.store_i(work.opcode == DIRECT_STORE),
			.hem_i(work.hem),
			.bank_i(work.bank),
			.lane_i(work.stream[2:0]),
			.row_i(work.row[14:0]),
			.addr_i(work.addr),
			.count_i(work.count),
			.stride_i(work.stride),
			.tag_i(32'd0),
			.indexed_i(work.opcode == INDEXED_LOAD),
			.index_addr_i(d.ext[63:0]),
			.row_limit_i(d.ext[95:64]),
			.busy_o(sbusy),
			.result_valid_o(res),
			.result_ready_i(1'b1),
			.result_error_o(err),
			.result_tag_o(),
			.mem_req(sv),
			.mem_ready(mem_ready[B] && !fa),
			.mem_write(sw),
			.mem_hem(),
			.mem_bank(sb),
			.mem_lane(),
			.mem_row(srow),
			.mem_data(sd),
			.mem_ret(mem_ret[B] && !fa),
			.mem_err(mem_err[B]),
			.mem_q(mem_q[B]),
			.arvalid(rav),
			.arready(rar),
			.araddr(ra.addr),
			.arlen(ra.len),
			.rvalid(rrv),
			.rready(rrr),
			.rdata(ret_data),
			.rresp(resp_v),
			.rlast(rl),
			.r_expected(),
			.last_expected(),
			.b_expected(),
			.awvalid(av),
			.awready(ar),
			.awaddr(a.addr),
			.awlen(a.len),
			.wvalid(wv),
			.wready(wr),
			.wdata(wdata_v),
			.wlast(wl),
			.bvalid(dbv[i]),
			.bresp(db[i]),
			.row_stride_i(work.row_step[14:0]),
			.fabric_stream_i(work.stream),
			.mem_stream(ss)
		);

		lpu_miu_gearbox #(
			.V(V)
		) width_adapter (
			.clk_i,
			.rst_ni,
			.rv(rav),
			.ra,
			.rok(rar),
			.retv(rrv),
			.retr(rrr),
			.retdata(ret_data),
			.rerr(resp_v),
			.retlast(rl),
			.rqv(sav),
			.rqr(ir[X] && !fa),
			.rq(sax),
			.mrv(ov[X] && !fa),
			.mrr(srr),
			.mr(rs[X]),
			.av,
			.a,
			.aok(ar),
			.wv,
			.wok(wr),
			.data(wdata_v),
			.last(wl),
			.qav(dav[i]),
			.qar(dar[i]),
			.qa(da[i]),
			.qwv(dwv[i]),
			.qwr(dwr[i]),
			.qw(dw[i])
		);
	end
	initial
		if($bits(i_desc_t) != 256 || $bits(d_desc_t) != 512 || $bits(p_desc_t) != 256)begin
			$fatal(1, "descriptor ABI");
		end
endmodule
