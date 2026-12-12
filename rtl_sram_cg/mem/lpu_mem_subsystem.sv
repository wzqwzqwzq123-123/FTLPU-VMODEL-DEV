module lpu_mem_subsystem #(
    parameter bit MIU_MODE=0,PP=1,
    parameter int M=lpu_miu_cfg_pkg::MIU_AXI_PORTS,localparam int MC=lpu_miu_cfg_pkg::waves(M),IL=lpu_miu_cfg_pkg::reasm_per_hem(M),
	parameter bit HAS_WRITETAP=0,
	parameter integer PACKED_MEM_ROW_BITS = 13,
	parameter integer DMA_TILES = 4,
	parameter integer IMEM_DEPTH = 131072,
	parameter integer ACTIVE_CONTEXTS = 4,
	parameter integer FU_QUEUE_DEPTH = 16,
	parameter integer DEPTH_ROWS = 2048,
	parameter integer ACTIVE_COLUMNS = 52
) (
	input wire [31:0] wt_cmd_valid_i,
    input wire [1023:0] wt_cmd_i,
    input wire [DMA_TILES*32-1:0] wt_valid_i,
    input wire [DMA_TILES*2048-1:0] wt_data_i,
    input wire [4*DMA_TILES-1:0] wt_target_i,
    output wire [DMA_TILES*32-1:0] wt_sample_valid_o,
    output wire [31:0] wt_foreign_cmd_o,
    output wire [3:0] wt_busy_o,wt_fault_o,
    input logic clk_i,
    input lpu_miu_cfg_pkg::iport_t [IL-1:0] ib,output lpu_miu_cfg_pkg::iack_t [IL-1:0] back,
    input wire [MC-1:0] miu_v,miu_w,miu_lease,
    input wire [MC-1:0][6:0] miu_bank,input wire [MC-1:0][4:0] miu_sr,
    input wire [MC-1:0][14:0] miu_row,input wire [MC-1:0][DMA_TILES*64-1:0] miu_payload,
    output wire [MC-1:0] miu_ready,miu_ret,miu_err,output wire [MC-1:0][DMA_TILES*64-1:0] miu_value,
	input logic rst_ni,
	input logic dma_req_i,dma_write_i,input logic [6:0] dma_bank_i,input logic [4:0] dma_stream_i,
	input logic [14:0] dma_row_i,input logic [64*DMA_TILES-1:0] dma_wdata_i,
	output logic dma_ready_o,dma_ret_o,dma_err_o,output logic [64*DMA_TILES-1:0] dma_rdata_o,
	input logic program_reset_i,
	input logic run_i,
	input logic [31:0] schedule_cycle_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_active_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_scheduler_enable_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*32-1:0] qctl_schedule_cycle_i,

	input wire [103:0] bank_valid_i,output wire [103:0] bank_ready_o,
    input wire [6:0] bank_ctl_i,bank_last_i,input wire [27:0] bank_strb_i,
    input wire [118:0] bank_addr_i,input wire [895:0] bank_data_i,
    output wire [6:0] physical_writes_o,output wire program_error_o,

	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] local_issue_valid_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] local_issue_instruction_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*32-1:0] local_issue_cycle_o,

	output logic frontends_ready_o,
	output logic frontends_idle_o,
	output logic execution_busy_o,
	output logic frontend_fault_o,
	output logic [5:0] frontend_fault_code_o,

	input logic [DMA_TILES*32-1:0] east_edge_valid_i,
	input logic [DMA_TILES*32*64-1:0] east_edge_data_i,
	output logic [DMA_TILES*32-1:0] east_edge_valid_o,
	output logic [DMA_TILES*32*64-1:0] east_edge_data_o,
	input logic [DMA_TILES*32-1:0] west_edge_valid_i,
	input logic [DMA_TILES*32*64-1:0] west_edge_data_i,
	output logic [DMA_TILES*32-1:0] west_edge_valid_o,
	output logic [DMA_TILES*32*64-1:0] west_edge_data_o,

	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] mem_fault_o,
	output logic conflict_o
);
    /* verilator hier_block */
	import lpu_program_load_pkg::*;
	localparam integer QUEUE_COUNT = lpu_pkg::MEM_BANKS_PER_HEMISPHERE;
	localparam integer ACTIVE_BANKS = ACTIVE_COLUMNS * 2;

	wire [QUEUE_COUNT-1:0] bank_write,bank_invalid;
    assign physical_writes_o=7'($countones(bank_write));
    assign program_error_o=|bank_invalid;
    logic [QUEUE_COUNT-1:0] load_ready;
	logic [QUEUE_COUNT-1:0] prime_ready;
	logic [QUEUE_COUNT-1:0] frontend_ready;
	logic [QUEUE_COUNT-1:0] frontend_idle;
	logic [QUEUE_COUNT-1:0] frontend_fault;
	logic [QUEUE_COUNT*6-1:0] frontend_fault_code;
	logic [QUEUE_COUNT-1:0] frontend_issue_valid;
	logic [QUEUE_COUNT*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] frontend_issue_instruction;
	logic [QUEUE_COUNT*32-1:0] frontend_issue_cycle;
	
	
	
	logic [QUEUE_COUNT-1:0] execution_issue_valid;
	logic [QUEUE_COUNT-1:0] execution_issue_ready;
	logic [QUEUE_COUNT*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] execution_issue_instruction;
	logic frontend_rst_ni;

	assign frontend_rst_ni = rst_ni && !program_reset_i;
	assign frontends_ready_o = &frontend_ready;
	assign frontends_idle_o = (&frontend_idle);
	assign frontend_fault_o = (|frontend_fault) || (|mem_fault_o);
	assign frontend_fault_code_o = (|mem_fault_o) ? 6'd3 :
		(((|frontend_fault)) ? 6'd2 : 6'd0);
	assign execution_issue_valid = local_issue_valid_o;
	assign execution_issue_instruction = local_issue_instruction_o;

    lpu_miu_cfg_pkg::iack_t [IL-1:0] ba[ACTIVE_BANKS];
    always_comb begin back='0;for(int j=0;j<ACTIVE_BANKS;j++)back|=ba[j];end
        generate
        for(genvar q=0;q<(MIU_MODE?ACTIVE_BANKS:0);q++)begin:gen_miu_bank
          wire [48:0] op;wire live;
          // Old bank work only. Tile 0 acts on issue; each further hop costs
          // one or three edges, then one R1 edge for reads. Overlaps retain the latest tail.
          localparam CW=$clog2(3*DMA_TILES+2);
          logic [CW-1:0] remaining;
          wire [CW-1:0] next_tail=CW'((op[30]?3:1)*(DMA_TILES-1)+
                                      ((op[2:0] inside {3'd0,3'd5})?1:0));
          always_ff @(posedge clk_i or negedge rst_ni)
            if(!rst_ni)remaining<=0;
            else if(local_issue_valid_o[q] && (remaining==0 || next_tail>=remaining-1'b1))remaining<=next_tail;
            else if(remaining!=0)remaining<=remaining-1'b1;
          lpu_miu_icu_target #(.LANES(IL),.KIND(0),.ID(q),.DEPTH(IMEM_DEPTH),.CTX(ACTIVE_CONTEXTS),
                                .ROW_BITS(PACKED_MEM_ROW_BITS),.PP(PP)) target(
            .clk_i,.rst_ni,.port(ib),.ack(ba[q]),.enable(!qctl_active_i[q]||qctl_scheduler_enable_i[q]),
            .safe_edge(remaining==0),.issue_ready(execution_issue_ready[q]),.issue(local_issue_valid_o[q]),
            .op,.stamp(local_issue_cycle_o[q*32+:32]),.running(live),.fault(frontend_fault[q]),.flip());
          assign local_issue_instruction_o[q*32+:32]=op[31:0];
          assign frontend_idle[q]=!live;assign frontend_ready[q]=1;assign frontend_fault_code[q*6+:6]=0;
          assign bank_ready_o[q]=1;assign bank_invalid[q]=bank_valid_i[q];assign bank_write[q]=0;
        end
        for(genvar queue_gen = 0; queue_gen < (MIU_MODE?0:ACTIVE_BANKS); queue_gen++)begin : gen_bank_frontend			
			localparam integer R=queue_gen/16;
            assign ba[queue_gen]='0;
            wire write_valid=bank_valid_i[queue_gen] && !bank_ctl_i[R];
            wire prime_valid=bank_valid_i[queue_gen] && bank_ctl_i[R];
            assign bank_ready_o[queue_gen]=bank_ctl_i[R]?prime_ready[queue_gen]:load_ready[queue_gen];
            assign bank_invalid[queue_gen]=write_valid && load_ready[queue_gen] && !bank_write[queue_gen];
            logic frontend_run;
			logic [31:0] frontend_schedule_cycle;

			// QCTL controls only the selected Bank. The adjacent Bank retains its
			// own local time and can continue independently.
			assign frontend_run = 				(qctl_active_i[queue_gen] ? qctl_scheduler_enable_i[queue_gen] : run_i);
			assign frontend_schedule_cycle = qctl_active_i[queue_gen] ?
				qctl_schedule_cycle_i[queue_gen*32+:32] : schedule_cycle_i;

			lpu_mem_local_imem_frontend #(
		.PACKED_MEM_ROW_BITS(PACKED_MEM_ROW_BITS),
				.IMEM_DEPTH(IMEM_DEPTH),
				.ACTIVE_CONTEXTS(ACTIVE_CONTEXTS)
			) u_frontend (
				.clk_i, .rst_ni, .program_reset_i, .clear_i(1'b0),
				.load_valid_i(write_valid),
				.load_ready_o(load_ready[queue_gen]), .load_imem_address_i(bank_addr_i[R*17+:17]),
				.load_data_i(bank_data_i[R*128+:128]), .load_strb_i(bank_strb_i[R*4+:4]),
				.load_last_i(bank_last_i[R]),.physical_write_o(bank_write[queue_gen]),
				.prime_valid_i(prime_valid),
				.prime_ready_o(prime_ready[queue_gen]), .run_i(frontend_run),
				.schedule_cycle_i(frontend_schedule_cycle),
				.mem_issue_valid_o(local_issue_valid_o[queue_gen]),
				.mem_issue_ready_i(execution_issue_ready[queue_gen]),
				.mem_issue_instruction_o(local_issue_instruction_o[
					queue_gen*lpu_pkg::MEM_INSTRUCTION_WIDTH+:lpu_pkg::MEM_INSTRUCTION_WIDTH]),
				.mem_issue_cycle_o(local_issue_cycle_o[queue_gen*32+:32]),
				.configured_o(), .frontend_ready_o(frontend_ready[queue_gen]),
				.frontend_idle_o(frontend_idle[queue_gen]),
				.fault_o(frontend_fault[queue_gen]),
				.fault_code_o(frontend_fault_code[queue_gen*6+:6])
			);

			// The main scheduler issues directly at the queue-local logical edge.
		end
		// Reduced physical profiles do not instantiate phantom instruction RAMs.
		// Their global IDs remain reserved and Program Load rejects them above.
		for(genvar q = ACTIVE_BANKS; q < QUEUE_COUNT; q++)begin : gen_inactive_bank
			assign bank_ready_o[q]=1'b1;assign bank_invalid[q]=bank_valid_i[q];assign bank_write[q]=0;
            assign load_ready[q] = 1'b1;
			assign prime_ready[q] = 1'b1;
			assign frontend_ready[q] = 1'b1;
			assign frontend_idle[q] = 1'b1;
			assign frontend_fault[q] = 1'b0;
			assign frontend_fault_code[q*6+:6] = '0;
			assign frontend_issue_valid[q] = 1'b0;
			assign frontend_issue_instruction[q*32+:32] = '0;
			assign frontend_issue_cycle[q*32+:32] = '0;
			assign local_issue_valid_o[q] = 1'b0;
			assign local_issue_instruction_o[q*32+:32] = '0;
			assign local_issue_cycle_o[q*32+:32] = '0;
		end
	endgenerate

    // The local native interface is authoritative: no 47/64-bit translator.
    logic [ACTIVE_BANKS-1:0] native_bank_fault;
    localparam T=DMA_TILES;
    logic [2*16*T-1:0] srf_collision;
    logic [ACTIVE_COLUMNS*2*T-1:0] internal_collision;
    logic [2*16*T*32-1:0] sr_valid;
    logic [ACTIVE_BANKS*T-1:0] normal_write_committed;
    logic [ACTIVE_BANKS-1:0] wave_cmd;
    logic [T*32-1:0] wave_valid,ev,wv;
    logic [T*32*64-1:0] wave_data,ed,wd;
    wire [ACTIVE_BANKS-1:0] multi_cmd,classic_cmd;
    wire [ACTIVE_BANKS-1:0][31:0] multi_inst;
    wire [T*32-1:0] multi_v,classic_v;
    wire [T*32*64-1:0] multi_data,classic_data;
    wire multi_idle,classic_ready; logic classic_live;
    wire [ACTIVE_BANKS-1:0] multi_bank;wire [31:0] multi_stream;
    logic [6:0] classic_bank;logic [4:0] classic_sr;wire [MC-1:0] local_lease;
    wire classic_permit=MIU_MODE?(!multi_bank[dma_bank_i]&&!multi_stream[dma_stream_i]):multi_idle;
    assign dma_ready_o=classic_ready&&classic_permit;
    always_ff @(posedge clk_i)if(dma_req_i&&dma_ready_o)begin classic_bank<=dma_bank_i;classic_sr<=dma_stream_i;end
    for(genvar c=0;c<MC;c++)assign local_lease[c]=miu_lease[c]&&(!MIU_MODE||
      ((!classic_live||(miu_bank[c]!=classic_bank&&miu_sr[c]!=classic_sr))&&
       (!dma_req_i||(miu_bank[c]!=dma_bank_i&&miu_sr[c]!=dma_stream_i))));
    always_ff @(posedge clk_i or negedge rst_ni)
      if(!rst_ni)classic_live<=0;
      else if(dma_req_i&&dma_ready_o)classic_live<=1;else if(dma_ret_o)classic_live<=0;
    lpu_miu_native_port #(.M(M),.T(T),.F(ACTIVE_COLUMNS)) multi_wave(
      .clk_i,.rst_ni,.legacy_block(!MIU_MODE&&(classic_live||dma_req_i)),.req(miu_v),.write_en(miu_w),
      .lease_ok(local_lease),.bank(miu_bank),.stream(miu_sr),.row(miu_row),.payload(miu_payload),
      .ready(miu_ready),.ret(miu_ret),.error(miu_err),.value(miu_value),.idle(multi_idle),.busy_bank(multi_bank),.busy_stream(multi_stream),
      .committed(normal_write_committed),.bank_fault(native_bank_fault),.east_v(ev),.east_d(ed),
      .collision(conflict_o),.cmd_v(multi_cmd),.cmd(multi_inst),.west_v(multi_v),.west_d(multi_data));
    assign wave_cmd=classic_cmd|multi_cmd;
    logic [31:0] wave_inst;
    logic [ACTIVE_BANKS*32-1:0] bank_inst;
    assign wave_valid=classic_v|multi_v;
    assign wave_data=classic_data|multi_data;
    wire [ACTIVE_BANKS-1:0] bank_valid,bank_clash;
    for(genvar k=0;k<ACTIVE_BANKS;k++)begin:g_bank_mux
      localparam WG=(ACTIVE_BANKS-1-k)/8;
      localparam Q=WG*8+k%8;
      // An invalid overlapping grant cannot overwrite a scheduled FU operation.
      // conflict_o flags the colliding DMA wave; keep the compute instruction.
      wire granted_wave=wave_cmd[k]&&!(multi_cmd[k]&&execution_issue_valid[k]);
      wire native_valid=granted_wave || execution_issue_valid[k];
      wire [31:0] native_inst=multi_cmd[k]?multi_inst[k]:wave_inst;
      if(HAS_WRITETAP && WG<4)begin
        assign bank_clash[k]=wt_cmd_valid_i[Q] && native_valid;
        assign bank_valid[k]=(wt_cmd_valid_i[Q] || native_valid) && !bank_clash[k];
        assign bank_inst[k*32+:32]=wt_cmd_valid_i[Q]?wt_cmd_i[Q*32+:32]:
                                   granted_wave?native_inst:execution_issue_instruction[k*32+:32];
      end else begin
        assign bank_clash[k]=0;
        assign bank_valid[k]=native_valid;
        assign bank_inst[k*32+:32]=granted_wave?native_inst:execution_issue_instruction[k*32+:32];
      end
    end
    for(genvar q=0;q<32;q++)begin:g_wt_foreign
      localparam B=ACTIVE_BANKS-(q/8+1)*8+q%8;
      if(HAS_WRITETAP && B>=0)assign wt_foreign_cmd_o[q]=wave_cmd[B] || execution_issue_valid[B];
      else assign wt_foreign_cmd_o[q]=0;
    end
    assign east_edge_valid_o=ev;assign west_edge_valid_o=wv;
    assign east_edge_data_o=ed;assign west_edge_data_o=wd;
    lpu_dma_mem_wave #(.T(T),.F(ACTIVE_COLUMNS)) u_mem_wave(
      .clk_i,.rst_ni,.req(dma_req_i&&classic_permit),.write_i(dma_write_i),.bank_i(dma_bank_i),
      .stream_i(dma_stream_i),
      .row_i(dma_row_i),.vector_i(dma_wdata_i),.ready(classic_ready),.ret(dma_ret_o),.err(dma_err_o),
      .vector_o(dma_rdata_o),.cmd_valid(classic_cmd),.cmd(wave_inst),.normal_write_committed,
      .east_valid(ev),.east_data(ed),.west_valid(classic_v),.west_data(classic_data),
      .native_fault(|native_bank_fault),.collision(conflict_o));
    logic native_busy;
    assign execution_busy_o = native_busy || (|execution_issue_valid) ||
        (|sr_valid) || (|east_edge_valid_i) || (|west_edge_valid_i);
    initial begin
        if (ACTIVE_COLUMNS < 4 || ACTIVE_COLUMNS > 52 || ACTIVE_COLUMNS % 4 != 0)
            $fatal(1, "ACTIVE_COLUMNS must be a multiple of four in [4,52]");
    end
    assign execution_issue_ready = '1;
    always_comb begin
        mem_fault_o = '0;
        mem_fault_o[ACTIVE_BANKS-1:0] = native_bank_fault;
        for (integer b=ACTIVE_BANKS;b<QUEUE_COUNT;b++)
            mem_fault_o[b] = execution_issue_valid[b];
    end
    assign conflict_o = (|bank_clash) || (|srf_collision) || (|internal_collision) ||
        (|(wave_cmd & execution_issue_valid[ACTIVE_BANKS-1:0]));
    lpu_mem_srf_integration #(
        .HAS_WRITETAP(HAS_WRITETAP),.HAS_FU_RETURN(1), .MEM_SLICES(ACTIVE_COLUMNS), .MEM_DEPTH_ROWS(DEPTH_ROWS),.SUPERLANES(T)
    ) u_native_mem (
        .clk_i, .rst_ni,
        .wt_valid_i,.wt_data_i,.wt_target_i,.wt_sample_valid_o,.wt_busy_o,.wt_fault_o,
        .bank_issue_valid_i(bank_valid),
        .bank_issue_i(bank_inst),
        .fu_return_valid_i(west_edge_valid_i[T*32-1:0]),.fu_return_data_i(west_edge_data_i[T*32*64-1:0]),
        .boundary_valid_i({wave_valid,east_edge_valid_i[T*32-1:0]}),
        .boundary_data_i({wave_data,east_edge_data_i[T*32*64-1:0]}),
        .boundary_valid_o({wv,ev}),.boundary_data_o({wd,ed}),
        .state_valid_o(sr_valid), .state_data_o(), .mem_boundary_consume_o(),
        .normal_write_committed_o(normal_write_committed),
        .mem_producer_valid_o(), .mem_producer_data_o(), .mem_producer_direction_o(),
        .mem_producer_stream_o(), .mem_producer_boundary_o(),
        .srf_collision_o(srf_collision), .srf_invalid_consume_o(),
        .mem_internal_collision_o(internal_collision),
        .mem_bank_fault_valid_o(native_bank_fault), .mem_fault_valid_o(), .mem_busy_o(native_busy)
    );
endmodule
