module lpu_miu_csr
	import lpu_miu_cfg_pkg::*;
#(
	parameter int M = MIU_AXI_PORTS,
	parameter bit ARM = ENABLE_SOC_ARM_CTRL,
	PP = ENABLE_IMEM_PINGPONG,
	localparam int NI = ni(M),
	N = NI + nd(M) + 2
) (
	input logic clk_i,
	input logic rst_ni,

	// Host AXI-Lite register access.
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

	// DDR port activity and arbitration policy.
	input logic [M-1:0] isolated,
	input logic [M-1:0] rd_fire,
	input logic [M-1:0] wr_fire,
	input logic [31:0] i_pending_bytes,
	input logic i_wait,
	output logic [M-1:0] i_mask,
	output logic [M-1:0] d_mask,
	output logic striped,
	output logic [1:0] stripe_size,

	// Descriptor rings and completion feedback.
	output logic [N-1:0] pending,
	output logic [N-1:0][63:0] desc_addr,
	input logic [N-1:0] fetched,
	input logic [N-1:0] completed,
	input logic [N-1:0] failed,

	// Weight-control register window.
	output logic wx,
	output logic [15:0] wwa,
	output logic [15:0] wra,
	output logic [31:0] wwd,
	input logic wwbad,
	input logic wrbad,
	input logic [31:0] wrd,

	// Instruction target status and cancellation.
	output logic [NI-1:0][11:0] inspect,
	input logic [NI-1:0][31:0] target_status,
	input logic [NI-1:0] ibusy,
	output wire [NI-1:0] icancel,
	output logic irq,

	// QCTL control and feedback.
	input logic q_enabled,
	input qin_t qfb,
	output qout_t qctl,

	// Sticky completion events.
	input logic [63:0] events_set,
	output logic [63:0] events
);
	localparam bit [31:0] CAP = {
		2'b00, ARM, PP, 4'(PP ? 2 : 1), 4'(waves(M)), 4'(NI), 4'(nd(M)), 4'(M - md0(M)), 4'(md0(M)), 4'(M)
	};
	logic [31:0] irq_mask, irq_pending, raised;

	// Map failed completions and QCTL faults to interrupt-pending bits.
	always_comb begin
		raised = '0;
		raised[24] = q_enabled && qfb.fault;
		for(int i = 0; i < N; i++)begin
			if(completed[i] && failed[i])begin
				raised[i<NI?i : i<NI+M?8+i-NI : 16+i-NI-M] = 1;
			end
		end
	end
	assign irq = |(irq_pending & irq_mask);
	mode_t mode;
	logic auto_boot, override_mask;
	logic [M-1:0] custom_i, custom_d, stage_i, stage_d;
	logic [31:0] hi, lo;
	wire [31:0] pmu[8], wpmu[8];
	logic [N-1:0][63:0] base;
	logic [N-1:0][31:0] head, tail, cq, errors;
	logic [N-1:0][4:0] lg;
	logic have_a, have_w;
	logic [15:0] wa;
	logic [31:0] wd;
	logic [ 3:0] ws;
	assign wwa = wa;
	assign wra = araddr;
	assign wwd = wd;
	assign wx = have_a && have_w && wa[15:8] == 'h28 && ws == 15 && wa[1:0] == 0;
	wire q_write = wa[15:8] == 'h41, q_read = araddr[15:8] == 'h41;
	logic qwbad, qrbad;
	logic [31:0] qrd;
	logic [63:0] released;

	lpu_miu_qctl_csr qs (
		.clk_i,
		.rst_ni,
		.enabled(q_enabled),
		.write_en(have_a && have_w && q_write && ws == 15 && wa[1:0] == 0),
		.wa,
		.ra(araddr),
		.wd,
		.wbad(qwbad),
		.rbad(qrbad),
		.rd(qrd),
		.events,
		.release_event(released),
		.q(qctl),
		.fb(qfb)
	);

	function automatic int ring(input logic [15:0] a);
		int s;
		s = int'(a[8:6]);
		if(a[11:9] != 0)begin
			return -1;
		end
		case (a[15:12])
			1: return s < NI ? s : -1;
			2: return s < M ? NI + s : -1;
			3: return s < 2 ? NI + M + s : -1;
			default: return -1;
		endcase
	endfunction
	for(genvar c = 0; c < NI; c++)
		assign icancel[c] = have_a && have_w && ws == 15 && wa == 16'('h1024 + 64 * c) && wd == 1 && ibusy[c];
	for(genvar i = 0; i < N; i++)begin
		localparam int SHIFT = (i >= NI && i < NI + M) ? 6 : 5;
		assign pending[i] = head[i] != tail[i];
		// Descriptor[ring i][head mod ring_depth] starts at base + slot * descriptor_bytes.
		assign desc_addr[i] = base[i] + (64'(head[i] & ((32'd1 << lg[i]) - 1)) << SHIFT);
	end
	if(!ARM)begin : g_adapt
		logic [$clog2(MIU_MAX_BURST_BEATS+1)-1:0] age;

		// Enter boot allocation on instruction pressure and leave it once the backlog drops below the low threshold.
		always_ff @(posedge clk_i or negedge rst_ni) begin
			if(!rst_ni)begin
				auto_boot <= 0;
				age <= 0;
			end
			else begin
				if(!i_wait)begin
					age <= 0;
				end
				else if(age < MIU_MAX_BURST_BEATS)begin
					age <= age + 1'b1;
				end
				if(i_pending_bytes > hi || (i_wait && age >= MIU_MAX_BURST_BEATS - 1))begin
					auto_boot <= 1;
				end
				else if(!i_wait && i_pending_bytes <= lo)begin
					auto_boot <= 0;
				end
			end
		end
	end
	else assign auto_boot = 0;

	// Derive instruction and data port masks from the selected policy or the software override.
	always_comb begin
		for(int p = 0; p < M; p++)begin
			d_mask[p] = override_mask ? custom_d[p] :
				p < default_data_ports(M, mode == AUTO_MODE && auto_boot ? BOOT : mode);
			i_mask[p] = override_mask ? custom_i[p] : !d_mask[p];
		end
	end
	assign awready = !have_a && !bvalid;
	assign wready = !have_w && !bvalid;
	assign arready = !rvalid || rready;

	// Capture AW and W separately, apply the decoded write, and retain the B response until accepted.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			have_a <= 0;
			have_w <= 0;
			bvalid <= 0;
			bresp <= 0;
			inspect <= 0;
			irq_mask <= 0;
			irq_pending <= 0;
			base <= 0;
			head <= 0;
			tail <= 0;
			cq <= 0;
			errors <= 0;
			lg <= 0;
			mode <= STEADY;
			override_mask <= 0;
			custom_d <= M'((1 << md0(M)) - 1);
			custom_i <= ~M'((1 << md0(M)) - 1);
			striped <= 0;
			stripe_size <= 0;
			stage_d <= M'((1 << md0(M)) - 1);
			stage_i <= ~M'((1 << md0(M)) - 1);
			hi <= (M - md0(M)) * 2048;
			lo <= (M - md0(M)) * 512;
			events <= 0;
		end
		else begin
			logic [63:0] set_sw, clear_sw;
			set_sw = 0;
			clear_sw = 0;
			irq_pending <= irq_pending | raised;

			for(int i = 0; i < N; i++)begin
				if(fetched[i])begin
					head[i] <= head[i] + 1;
				end
				if(completed[i])begin
					cq[i] <= cq[i] + 1;
					if(failed[i])begin
						errors[i] <= errors[i] + 1;
					end
				end
			end
			if(bvalid && bready)begin
				bvalid <= 0;
			end

			if(awvalid && awready)begin
				have_a <= 1;
				wa <= awaddr;
			end
			if(wvalid && wready)begin
				have_w <= 1;
				ws <= wstrb;
				wd <= wdata;
			end
			if(have_a && have_w)begin
				int   i;
				logic idle;
				i = ring(wa);
				idle = 0;
				have_a <= 0;
				have_w <= 0;
				bvalid <= 1;
				bresp <= 0;
				if(ws != 4'hf || wa[1:0] != 0)begin
					bresp <= 2;
				end
				else if(wa[15:8] == 'h28)begin
					bresp <= wwbad ? 2 : 0;
				end
				else if(q_write)begin
					bresp <= qwbad ? 2 : 0;
				end
				else if(wa[15:12] inside {1, 2, 3})begin
					if(i >= 0)begin
						idle = tail[i] == head[i] && cq[i] == head[i];
						case (wa[5:0])
							0:
							if(idle && (wd & ((i >= NI && i < NI + M) ? 63 : 31)) == 0)begin
								base[i][31:0] <= wd;
							end
							else begin
								bresp <= 2;
							end
							4:
							if(idle)begin
								base[i][63:32] <= wd;
							end
							else begin
								bresp <= 2;
							end
							8:
							if(idle && wd inside {[1 : 16]})begin
								lg[i] <= wd[4:0];
							end
							else begin
								bresp <= 2;
							end
							16:
							if(lg[i] != 0 && wd - tail[i] <= ((32'd1 << lg[i]) - (tail[i] - head[i])) &&
								base[i] <= 64'hffff_ffff_ffff_ffff -
								((64'd1 << lg[i]) * ((i >= NI && i < NI + M) ? 64 : 32) - 1))begin
								tail[i] <= wd;
							end
							else begin
								bresp <= 2;
							end
							36:
							if(!(i < NI && wd == 1 && ibusy[i]))begin
								bresp <= 2;
							end
							40:
							if(idle && wd == 1)begin
								head[i] <= 0;
								tail[i] <= 0;
								cq[i] <= 0;
								errors[i] <= 0;
							end
							else begin
								bresp <= 2;
							end
							28:
							if(i < NI && wd[31:12] == 0)begin
								inspect[i] <= wd[11:0];
							end
							else begin
								bresp <= 2;
							end
							default: bresp <= 2;
						endcase
					end  // inactive ABI slots are RAZ/WI
				end
				else begin
					case (wa)
						'h4:
						if(wd[2:0] <= AUTO_MODE && !(ARM && wd[2:0] == AUTO_MODE) &&
							(!wd[8] || ((stage_i & stage_d) == '0 && (stage_i | stage_d) == '1)))begin
							mode <= mode_t'(wd[2:0]);
							override_mask <= wd[8];
							custom_i <= stage_i;
							custom_d <= stage_d;
						end
						else begin
							bresp <= 2;
						end
						'h8: stage_i <= wd[M-1:0];
						'hc: stage_d <= wd[M-1:0];
						'h10:
						if(wd[2:1] < 3)begin
							striped <= wd[0];
							stripe_size <= wd[2:1];
						end
						else begin
							bresp <= 2;
						end
						'h14:
						if(wd > lo)begin
							hi <= wd;
						end
						else begin
							bresp <= 2;
						end
						'h18:
						if(wd < hi)begin
							lo <= wd;
						end
						else begin
							bresp <= 2;
						end
						'h4000: set_sw[31:0] = wd;
						'h4004: set_sw[63:32] = wd;
						'h4010: irq_mask <= wd;
						'h4014: irq_pending <= (irq_pending & ~wd) | raised;
						'h4008: clear_sw[31:0] = wd;
						'h400c: clear_sw[63:32] = wd;
						default:
						if(!(wa inside {['h100 : 'h13c]}))begin
							bresp <= 2;
						end
					endcase
				end
			end
			events <= (events & ~clear_sw) | set_sw | events_set | released;
		end
	end

	// Sample the addressed CSR on AR acceptance and hold the R response under backpressure.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			rvalid <= 0;
			rresp <= 0;
			rdata <= 0;
		end
		else begin
			if(rvalid && rready)begin
				rvalid <= 0;
			end
			if(arvalid && arready)begin
				int i;
				i = ring(araddr);
				rvalid <= 1;
				rresp <= 0;
				rdata <= 0;
				if(araddr[1:0] != 0)begin
					rresp <= 2;
				end
				else if(araddr[15:8] == 'h28)begin
					rresp <= wrbad ? 2 : 0;
					rdata <= wrd;
				end
				else if(q_read)begin
					rresp <= qrbad ? 2 : 0;
					rdata <= qrd;
				end
				else if(araddr[15:12] inside {1, 2, 3})begin
					if(i >= 0)begin
						case (araddr[5:0])
							0: rdata <= base[i][31:0];
							4: rdata <= base[i][63:32];
							8: rdata <= lg[i];
							12: rdata <= head[i];
							16: rdata <= tail[i];
							20: rdata <= cq[i];
							24: rdata <= errors[i];
							28:
							if(i < NI)begin
								rdata <= 32'(inspect[i]);
							end
							else begin
								rresp <= 2;
							end
							32:
							if(i < NI)begin
								rdata <= target_status[i];
							end
							else begin
								rresp <= 2;
							end
							default: rresp <= 2;
						endcase
					end
				end
				else begin
					case (araddr)
						0: rdata <= CAP;
						4: rdata <= {23'b0, override_mask, 5'b0, mode};
						8: rdata <= i_mask;
						12: rdata <= d_mask;
						16: rdata <= {29'b0, stripe_size, striped};
						20: rdata <= hi;
						24: rdata <= lo;
						28: rdata <= isolated;
						'h4010: rdata <= irq_mask;
						'h4014: rdata <= irq_pending;
						'h4000: rdata <= events[31:0];
						'h4004: rdata <= events[63:32];
						default:
						if(araddr inside {['h100 : 'h11c]})begin
							rdata <= pmu[araddr[4:2]];
						end
						else if(araddr inside {['h120 : 'h13c]})begin
							rdata <= wpmu[araddr[4:2]];
						end
						else begin
							rresp <= 2;
						end
					endcase
				end
			end
		end
	end

	// Eight CSR slots; only physical DDR ports have counters.
	for (genvar p = 0; p < 8; p++) begin : g_pmu_slot
		if (p < M) begin : g_port
			logic [31:0] reads, writes;
			always_ff @(posedge clk_i or negedge rst_ni) begin
				if (!rst_ni) begin
					reads  <= '0;
					writes <= '0;
				end else begin
					reads  <= reads + rd_fire[p];
					writes <= writes + wr_fire[p];
				end
			end
			assign pmu[p] = reads;
			assign wpmu[p] = writes;
		end else begin : g_reserved
			assign pmu[p] = 32'b0;
			assign wpmu[p] = 32'b0;
		end
	end
endmodule
