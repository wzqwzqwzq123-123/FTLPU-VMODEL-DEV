// Ring-owned page allocator and segment issuer. Uses the existing expert table
// scanner and calendar checker. Payload uses an ND data client, never a new AXI ID.
module lpu_miu_weight_ctrl
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = 6,
	T = 4,
	F = 52,
	ROWS = 8192,
	parameter bit ARM = 0,
	localparam int B = 4 * F,
	V = T * 8,
	A = $clog2(M)
) (
	input logic clk_i,
	input logic rst_ni,

	// Software weight-control register window.
	input logic enabled,
	input logic wr,
	input logic [15:0] wa,
	input logic [15:0] ra,
	input logic [31:0] wd,
	output logic wbad,
	output logic rbad,
	output logic [31:0] rd,

	// Descriptor arbitration and engine ownership.
	input logic [M-1:0] want,
	input logic [M-1:0] free_engine,
	input d_desc_t desc[M],
	output logic [M-1:0] take,
	output logic [M-1:0] hold,
	output logic [M-1:0] done,
	output logic failed,
	output logic [7:0] sig,

	// Segment issue and completion.
	output logic [M-1:0] post,
	input logic [M-1:0] accepted,
	input logic [M-1:0] result,
	input logic [M-1:0] err,
	input logic [M-1:0] result_slot,
	input logic [M-1:0] result_last,
	input logic [M-1:0] result_expert,
	input logic [M-1:0] expert_live,
	input logic [M-1:0] empty_engine,
	output d_desc_t segment,
	output logic [63:0] cycle_no,
	output logic [63:0] epoch,
	output logic abort_expert,

	// Physical bank claims and lease protection.
	input logic [B-1:0] inflight,
	input logic [B-1:0] external_claim,
	output logic [B-1:0] protect,
	output logic [B-1:0] readable
);
	typedef enum logic [2:0] {
		IDLE,
		DISPATCH,
		SEGMENT,
		WAIT_SEG,
		WAIT_EX,
		FINISH
	} st_t;
	st_t state;
	d_desc_t job;
	logic [A-1:0] owner, rr, selected;
	logic [1:0] leased, resident, tainted;
	logic [1:0][B-1:0] lease_map;  // Written only in the autonomous hardware branch.
	logic [1:0][63:0] page, version;
	logic [1:0][223:0] masks;
	wire  [1:0][B-1:0] held_map;
	for(genvar s = 0; s < 2; s++) assign held_map[s] = ARM ? (leased[s] ? B'(masks[s]) : '0) : lease_map[s];
	logic [B-1:0] allowed;
	logic [63:0] staged_gen, staged_page, efirst, elimit, img;
	logic [10:0] nexpert;
	logic [ 8:0] nsegment;
	logic [543:0] base, xc, cmd;
	logic xr, xcfg, xv, xd, xe, xb, xpartial, xfire, xerror, wr_clear, wr_word;
	logic activate, can_bind, legal, xfault;
	logic [1:0] bg_pending;
	logic [A-1:0] service;
	logic [B-1:0] xmask;
	wire expert = job.opcode == EXPERT_LOAD;
	wire busy = state != IDLE || (|bg_pending);
	wire lock_cfg = busy || (|leased);
	wire slot = job.lease[0];
	wire [M-1:0] requested = enabled ? want : 0;

	// Choose the next weight descriptor and its DDR client from the current round-robin position.
	always_comb begin
		selected = rr;
		take = 0;
		if(state == IDLE && !wr)begin
			for(int j = M - 1; j >= 0; j--)begin
				int c, p;
				c = int'(rr) + j;
				if(c >= M)begin
					c -= M;
				end
				p = (c + M / 2) % M;
				if(requested[c] && free_engine[c] && !bg_pending[desc[c].lease[0]] &&
					(desc[c].opcode != EXPERT_LOAD || (empty_engine[c] && empty_engine[p])))begin
					selected = A'(c);
					take = M'(1) << c;
				end
			end
		end
	end

	// Hold the owner's engine and, for expert loads, the corresponding engine in the other hemisphere.
	always_comb begin
		hold = 0;
		if(state != IDLE)begin
			hold[owner] = 1;
			if(expert)begin
				hold[(int'(owner)+M/2)%M] = 1;
			end
		end
		if(|take)begin
			hold |= take;
			if(desc[selected].opcode == EXPERT_LOAD)begin
				hold[(int'(selected)+M/2)%M] = 1;
			end
		end
	end
	assign sig = job.signal_id;
	assign done = state == FINISH && expert_live == '0 && empty_engine[owner] ? (M'(1) << owner) : 0;
	assign protect = held_map[0] | held_map[1] | ((state != IDLE && state != FINISH) ? allowed : '0);
	assign readable = (resident[0] ? held_map[0] : 0) | (resident[1] ? held_map[1] : 0);

	// Pack the background or expert segment template from the selected descriptor and active window.
	always_comb begin
		base = '0;
		base[63:0] = job.ext[63:0];
		base[127:64] = job.ext[127:64];
		base[191:128] = expert ? efirst : job.ext[191:128];
		base[255:192] = expert ? elimit : job.ext[255:192];
		base[319:256] = job.addr;
		base[351:320] = job.count;
		base[383:352] = job.stride;
		base[399:384] = job.row;
		base[415:400] = job.row_step;
		base[422:416] = job.bank;
		base[423] = job.hem;
		base[431:427] = job.stream;
		base[432] = slot;
		base[434:433] = expert || job.lease[2:1] == 0 ? 2'b11 : {job.lease[2:1] == 3, job.lease[2:1] == 1};
		base[543:480] = img;
	end

	// Choose the segment command, map its service client and derive the data-mover descriptor.
	always_comb begin
		cmd = expert ? xc : base;
		service = A'(int'(owner) % (M / 2) + (cmd[423] ? M / 2 : 0));
		segment = job;
		segment.addr = cmd[319:256];
		segment.count = cmd[351:320];
		segment.stride = cmd[383:352];
		segment.bank = cmd[422:416];
		segment.stream = cmd[431:427];
		segment.hem = cmd[423];
		segment.row = cmd[399:384];
		segment.row_step = cmd[415:400];
		segment.ext[255:128] = cmd[255:128];
	end
	wire [31:0] legal_streams = 32'hffffffff << (32 - waves(M));
	wire [31:0] xstreams = job.ext[170:139] & legal_streams;
	wire header_ok = enabled && job.mask_idx < 2 && (!ARM || job.mask_idx[0] == slot) &&
		(expert ? job.lease < 2 : job.lease < 8) && allowed != 0 && epoch != 0 && job.ext[63:0] == epoch &&
		job.ext[127:64] != 0 && (expert || !(job.lease[2:1] inside {2'd1, 2'd2}) || !job.signal_id[7]) &&
		(!expert || (!ARM && job.ext[255:171] == 0 && xstreams != 0)) && base[191:128] < base[255:192] &&
		cycle_no < base[255:192];
	// The expert scanner checks every row, DDR extent, stream and mask before
	// issuing any payload; the calendar additionally checks every launched wave.
	wire [31:0] dest = (cmd[423] ? 2 * F : 0) + cmd[422:416];
	wire legal_page = cmd[422:416] < 2 * F && allowed[dest] && cmd[431:427] >= 32 - waves(
		M
	) && (cmd[433] ?
			(!leased[slot] && (epoch > version[slot] || (epoch == version[slot] && job.ext[127:64] > page[slot])) &&
			!(|(allowed & held_map[!slot]))) : (leased[slot] && !resident[slot] && !tainted[slot] && version[slot] ==
												epoch && page[slot] == job.ext[127:64] && held_map[slot] == allowed));
	wire cand = state == SEGMENT && (!expert || xv);
	wire quiet = !(|(allowed & external_claim)) && (cmd[433] ? !(|(allowed & inflight)) : !inflight[dest]);
	wire xret_bad = |(result & result_expert & err);
	assign abort_expert = xfault || xret_bad;
	assign post = cand && legal_page && quiet && cycle_no < cmd[255:192] && (!expert || !abort_expert) ?
		(M'(1) << service) : 0;
	assign legal = |(post & accepted);
	assign xfire = expert && legal;
	assign xerror = cand && (!legal_page || cycle_no >= cmd[255:192]);
	// Epoch/image can change only with no live lease or staged command.
	assign can_bind = !(&img);
	wire page_fence = state == WAIT_SEG && expert_live == '0;
	if(!ARM)begin : g_hw_expert

		lpu_dma_expert_loader #(
			.F(F),
			.V(V),
			.ROWS(ROWS),
			.PAGE_FENCE(1)
		) u_expert (
			.clk_i,
			.rst_ni,
			.clear_i(wr_clear),
			.word_valid_i(wr_word),
			.word_i(wd),
			.experts_i(nexpert),
			.segments_i(nsegment),
			.config_ready_o(xcfg),
			.task_valid_i(state == DISPATCH && expert && header_ok),
			.task_ready_o(xr),
			.expert_i(job.ext[137:128]),
			.xor_i(job.ext[138]),
			.template_i(base),
			.banks_i(allowed),
			.streams_i(xstreams),
			.available_i(1'b1),
			.config_safe_i(!lock_cfg),
			.cancel_i(xfault),
			.resident_i(resident),
			.leased_i(leased),
			.generation_i(epoch),
			.image_i(img),
			.cycle_i(cycle_no),
			.busy_o(xb),
			.valid_o(xv),
			.command_o(xc),
			.mask_o(xmask),
			.accepted_i(xfire),
			.rejected_i(xerror),
			.result_i(page_fence),
			.error_i(xfault),
			.failed_partial_o(xpartial),
			.done_o(xd),
			.error_o(xe),
			.done_ready_i(xd)
		);
	end
	else begin
		assign {xcfg, xr, xb, xv, xc, xmask, xpartial, xd, xe} = '0;
	end

	// Control registers are per MIU, not per AXI port. Never sample live host
	// mask bits as proof of a lease; snapshot the selected table entry on take.
	// Validate weight-control writes and decide whether an activation can proceed.
	always_comb begin
		wbad = !enabled;
		activate = 0;
		if(enabled)begin
			case (wa)
				'h2800, 'h2804, 'h281c, 'h2820: wbad = busy;
				'h2808: begin
					wbad = lock_cfg || wd != 1 || staged_gen == 0 || staged_gen <= epoch || !can_bind;
					activate = wr && !wbad;
				end
				'h2824:
				wbad = busy || wd > 1 || !leased[wd[0]] || version[wd[0]] != staged_gen || page[wd[0]] != staged_page;
				'h2828, 'h282c, 'h2830, 'h2834: wbad = busy;
				'h2838: wbad = ARM || lock_cfg || wd[31:20] != 0;
				'h283c, 'h2880: wbad = ARM || !xcfg;
				default: begin
					if(wa inside {['h2840 : 'h2858], ['h2860 : 'h2878]})begin
						wbad = lock_cfg || (224'(wd) << (32 * int'(wa[4:2])) >> B) != 0;
					end
					else begin
						wbad = 1;
					end
				end
			endcase
		end
	end

	// Decode weight-control status and descriptor window registers for software readback.
	always_comb begin
		rbad = !enabled;
		rd = 0;
		case (ra)
			'h2800:  rd = epoch[31:0];
			'h2804:  rd = epoch[63:32];
			'h280c:  rd = {25'd0, tainted, busy, resident, leased};
			'h2810:  rd = cycle_no[31:0];
			'h2814:  rd = cycle_no[63:32];
			'h2818:  rd = img[31:0];
			default: rbad = 1;
		endcase
	end
	// config_ready does not depend on word_valid. Do not feed the response
	// back through clear_i, which is itself part of the table-full exception.
	assign wr_clear = wr && enabled && wa == 'h283c && !ARM && !lock_cfg;
	assign wr_word = wr && enabled && wa == 'h2880 && !ARM && !lock_cfg;

	// Track the descriptor owner, lease, segment launch and completion until the job is released.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			state <= IDLE;
			owner <= 0;
			rr <= 0;
			leased <= 0;
			resident <= 0;
			tainted <= 0;
			page <= 0;
			version <= 0;
			lease_map <= 0;
			allowed <= 0;
			job <= '0;
			failed <= 0;
			epoch <= 0;
			cycle_no <= 0;
			masks <= 0;
			efirst <= 0;
			elimit <= 0;
			staged_gen <= 0;
			staged_page <= 0;
			nexpert <= 0;
			nsegment <= 0;
			img <= 0;
			bg_pending <= 0;
			xfault <= 0;
		end
		else begin
			cycle_no <= cycle_no + 1;
			if(activate)begin
				img <= img + 1'b1;
			end
			if(xret_bad)begin
				xfault <= 1;
			end
			for(int c = 0; c < M; c++)begin
				if(result[c] && !result_expert[c])begin
					bg_pending[result_slot[c]] <= 0;
					if(err[c])begin
						tainted[result_slot[c]] <= 1;
					end
					else if(result_last[c])begin
						resident[result_slot[c]] <= 1;
					end
				end
			end
			if(wr && !wbad)begin
				case (wa)
					'h2800: staged_gen[31:0] <= wd;
					'h2804: staged_gen[63:32] <= wd;
					'h2808: epoch <= staged_gen;
					'h281c: staged_page[31:0] <= wd;
					'h2820: staged_page[63:32] <= wd;
					'h2824: begin
						leased[wd[0]] <= 0;
						resident[wd[0]] <= 0;
						tainted[wd[0]] <= 0;
						lease_map[wd[0]] <= 0;
					end
					'h2828: efirst[31:0] <= wd;
					'h282c: efirst[63:32] <= wd;
					'h2830: elimit[31:0] <= wd;
					'h2834: elimit[63:32] <= wd;
					'h2838: begin
						nexpert <= wd[10:0];
						nsegment <= wd[19:11];
					end
					default:
					if(wa inside {['h2840 : 'h2858], ['h2860 : 'h2878]})begin
						masks[wa[5]][32*wa[4:2]+:32] <= wd;
					end
				endcase
			end
			case (state)
				IDLE:
				if(|take)begin
					job <= desc[selected];
					owner <= selected;
					failed <= 0;
					xfault <= 0;
					state <= DISPATCH;
					allowed <= B'(masks[desc[selected].mask_idx[0]]);
					rr <= selected == M - 1 ? 0 : selected + 1'b1;
				end
				DISPATCH:
				if(!header_ok)begin
					failed <= 1;
					state <= FINISH;
				end
				else if(!expert || xr)begin
					state <= SEGMENT;
				end
				SEGMENT:
				if(expert && xd)begin
					failed <= xe;
					state <= FINISH;
				end
				else if(xerror)begin
					failed <= 1;
					xfault <= expert;
					state <= expert ? WAIT_EX : FINISH;
				end
				else if(legal)begin
					if(!expert)begin
						bg_pending[slot] <= 1;
						state <= IDLE;
					end
					else if(cmd[434])begin
						state <= WAIT_SEG;
					end
					if(cmd[433])begin
						leased[slot] <= 1;
						resident[slot] <= 0;
						if(!ARM)begin
							lease_map[slot] <= allowed;
						end
						version[slot] <= epoch;
						page[slot] <= job.ext[127:64];
					end
				end
				WAIT_SEG:
				if(page_fence)begin
					if(!xfault)begin
						resident[slot] <= 1;
					end
					state <= WAIT_EX;
				end
				WAIT_EX:
				if(xd)begin
					failed <= xe || xfault;
					state <= FINISH;
				end
				FINISH:
				if(expert_live == '0 && empty_engine[owner])begin
					if(failed && leased[slot] && !resident[slot] && version[slot] == job.ext[63:0] &&
						page[slot] == job.ext[127:64])begin
						tainted[slot] <= 1;
					end
					state <= IDLE;
				end
				default: state <= IDLE;
			endcase
		end
	end
endmodule
