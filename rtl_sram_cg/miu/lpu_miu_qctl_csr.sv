// One armable, generation-owned notification. An actual fabric receipt, not
// QCTL ingress READY, publishes done_evt. No lossy pulse across backpressure.
module lpu_miu_qctl_csr
	import lpu_miu_cfg_pkg::*;
(
	input logic clk_i,
	input logic rst_ni,

	// Host QCTL register access.
	input logic enabled,
	input logic write_en,
	input logic [15:0] wa,
	input logic [15:0] ra,
	input logic [31:0] wd,
	output logic wbad,
	output logic rbad,
	output logic [31:0] rd,

	// Dependency and release events.
	input logic [63:0] events,
	output logic [63:0] release_event,

	// Queue-control requests and execution feedback.
	output qout_t q,
	input qin_t fb
);
	typedef enum logic [1:0] {
		EMPTY,
		ARMED,
		OFFER,
		RECEIPT
	} st_t;
	st_t st;
	logic [255:0] mask;
	logic [63:0] gen, epoch, stamp;
	logic [31:0] tag, last_tag, receipts;
	logic [63:0] last_gen;
	logic [5:0] source, dest;
	logic arm, immediate, clr, partition, loadword, consume;
	wire idle = st == EMPTY && !q.pv && !q.lv;
	wire receipt_match = st == RECEIPT && fb.receipt && fb.tag == tag && fb.generation == gen && !fb.fault;
	assign q.mask = mask[227:0];
	assign q.gen = gen;
	assign q.tag = tag;
	assign q.event_v = st == OFFER;
	assign release_event = receipt_match ? (64'd1 << dest) : 0;

	// Decode the QCTL register write and validate the requested command against the current state.
	always_comb begin
		wbad = !enabled;
		arm = 0;
		immediate = wd[31];
		clr = 0;
		partition = 0;
		loadword = 0;
		consume = 0;
		if(enabled)begin
			case (wa)
				'h4100, 'h4104, 'h4108, 'h410c, 'h4110, 'h4114, 'h4118, 'h411c:
				wbad = !idle || (wa == 'h411c && wd[31:4] != 0);
				'h4120, 'h4124, 'h4128, 'h4150, 'h4154, 'h4158, 'h415c, 'h4160: wbad = !idle;
				'h412c: begin
					wbad = !idle || fb.fault || gen == 0 || gen != epoch || mask == 0 || |(mask[227:0] & ~fb.active) ||
						|(wd & 32'h7fffc0c0) || (!immediate && events[wd[5:0]]) || events[wd[13:8]] ||
						(!immediate && wd[5:0] == wd[13:8]);
					arm = !wbad;
				end
				'h4164: begin
					wbad = !idle || !q.load_mode || !(wd inside {1, 2}) ||
						(wd == 1 && (gen == 0 || (epoch != 0 && gen != epoch) || q.queue_id >= 228 || q.count == 0 ||
										q.count > 16 || int'(q.base_idx) + int'(q.count) > 512));
					partition = !wbad && wd == 1;
					loadword = !wbad && wd == 2;
				end
				'h4168: begin
					wbad = !idle || !(wd inside {0, 1, 2, 4}) || (wd == 2 && !fb.primed) ||
						(wd == 4 && q.run && !fb.done && !fb.fault);
					clr = !wbad && wd == 4;
				end
				// Abort an unsent binding only. An accepted token remains fabric-owned.
				'h416c: begin
					wbad = st != ARMED || wd != 1;
					consume = !wbad;
				end
				default: wbad = 1;
			endcase
		end
	end

	// Select the addressed QCTL readback and signal unsupported accesses.
	always_comb begin
		rd = 0;
		rbad = !enabled;
		case (ra)
			'h4100, 'h4104, 'h4108, 'h410c, 'h4110, 'h4114, 'h4118, 'h411c: rd = mask[32*ra[4:2]+:32];
			'h4120: rd = gen[31:0];
			'h4124: rd = gen[63:32];
			'h4128: rd = tag;
			'h4130: rd = {23'd0, fb.fault, fb.done, fb.primed, q.run, q.load_mode, q.lv, q.pv, st};
			'h4134: rd = receipts;
			'h4138: rd = last_tag;
			'h413c: rd = last_gen[31:0];
			'h4140: rd = last_gen[63:32];
			'h4144: rd = stamp[31:0];
			'h4148: rd = stamp[63:32];
			default: rbad = 1;
		endcase
	end

	// Hold the programmed epoch and command until the corresponding QCTL handshake or completion.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			st <= EMPTY;
			gen <= 0;
			epoch <= 0;
			tag <= 0;
			mask <= 0;
			source <= 0;
			dest <= 0;
			receipts <= 0;
			stamp <= 0;
			last_tag <= 0;
			last_gen <= 0;
			q.run <= 0;
			q.clear_epoch <= 0;
			q.load_mode <= 0;
			q.pv <= 0;
			q.lv <= 0;
			q.count <= 0;
			q.queue_id <= 0;
			q.base_idx <= 0;
			q.word_addr <= 0;
			q.word_data <= 0;
		end
		else begin
			q.clear_epoch <= 0;
			if(q.pv && fb.pr)begin
				q.pv <= 0;
				epoch <= gen;
			end
			if(q.lv && fb.lr)begin
				q.lv <= 0;
			end
			if(st == ARMED && events[source])begin
				st <= OFFER;
			end
			if(st == OFFER && fb.er)begin
				st <= RECEIPT;
			end
			if(receipt_match)begin
				st <= EMPTY;
				receipts <= receipts + 1;
				last_tag <= fb.tag;
				last_gen <= fb.generation;
				stamp <= fb.edge_stamp;
			end
			if(write_en && !wbad)begin
				if(arm)begin
					source <= wd[5:0];
					dest <= wd[13:8];
					st <= immediate ? OFFER : ARMED;
				end
				if(consume)begin
					st <= EMPTY;
				end
				if(partition)begin
					q.pv <= 1;
				end
				if(loadword)begin
					q.lv <= 1;
				end
				case (wa)
					'h4100, 'h4104, 'h4108, 'h410c, 'h4110, 'h4114, 'h4118, 'h411c: mask[32*wa[4:2]+:32] <= wd;
					'h4120: gen[31:0] <= wd;
					'h4124: gen[63:32] <= wd;
					'h4128: tag <= wd;
					'h4150: begin
						q.queue_id <= wd[7:0];
						q.base_idx <= wd[16:8];
						q.count <= wd[21:17];
					end
					'h4154: q.word_addr <= wd[8:0];
					'h4158: q.word_data[31:0] <= wd;
					'h415c: q.word_data[63:32] <= wd;
					'h4160: q.word_data[95:64] <= wd;
					'h4168: begin
						q.load_mode <= wd == 1;
						q.run <= wd == 2;
						if(clr)begin
							epoch <= 0;
							q.clear_epoch <= 1;
						end
					end
					default: ;
				endcase
			end
		end
	end
endmodule
