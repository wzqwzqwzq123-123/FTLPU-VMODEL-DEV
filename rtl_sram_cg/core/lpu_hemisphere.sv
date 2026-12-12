// One physical side: local program writes, queue clocks, execution and stream wiring.
module lpu_hemisphere #(
    parameter bit MIU_MODE=0,PP=1,
    parameter int M=lpu_miu_cfg_pkg::MIU_AXI_PORTS,localparam int MC=lpu_miu_cfg_pkg::waves(M),IL=lpu_miu_cfg_pkg::reasm_per_hem(M),
    parameter integer H = 0,
    parameter integer PACKED_MEM_ROW_BITS = 13,
    parameter integer DMA_TILES=4,
    localparam integer ACTIVE_MXMS=lpu_pkg::mxms_per_hemisphere(DMA_TILES),
    parameter integer MEM_IMEM_DEPTH = 131072,
    parameter integer MXM_IMEM_DEPTH = 65536,
    parameter integer SXM_IMEM_DEPTH = 1024,
    parameter integer ACTIVE_CONTEXTS = 4,
    parameter integer MEM_DEPTH_ROWS = lpu_pkg::SRAM_DEPTH_ROWS,
    parameter integer ACTIVE_MEM_COLUMNS = 52,
    parameter integer MXM_ACCUMULATOR_BLOCK_COUNT = lpu_pkg::MXM_ACCUMULATOR_BLOCK_COUNT,
    parameter bit ENABLE_SXM_VXM_EXECUTION = 1'b1,
    parameter integer QCTL_QUEUE_COUNT = 228,
    parameter bit ENABLE_PEER_PROGRAM=0
) (
    input logic clk_i,
    input logic rst_ni,
    input lpu_miu_cfg_pkg::iport_t [IL-1:0] ib,output lpu_miu_cfg_pkg::iack_t [IL-1:0] back,
    input wire [MC-1:0] miu_v,miu_w,miu_lease,
    input wire [MC-1:0][6:0] miu_bank,input wire [MC-1:0][4:0] miu_sr,
    input wire [MC-1:0][14:0] miu_row,input wire [MC-1:0][DMA_TILES*64-1:0] miu_payload,
    output wire [MC-1:0] miu_ready,miu_ret,miu_err,output wire [MC-1:0][DMA_TILES*64-1:0] miu_value,
    input logic program_reset_i,
    input logic discard_partial_sums_i,
    input logic execution_run,
    input logic datapath_enabled_q,
    input logic [32-1:0] schedule_cycle_q,
    input logic dma_req_i,
    input logic dma_write_i,
    input logic [5-1:0] dma_stream_i,
    input logic [7-1:0] dma_bank_i,
    input logic [15-1:0] dma_row_i,
    input logic [DMA_TILES*64-1:0] dma_wdata_i,
    output logic dma_ready_o,
    output logic dma_ret_o,
    output logic dma_err_o,
    output logic [DMA_TILES*64-1:0] dma_rdata_o,
    input logic endpoint_load_valid_i,
    output logic endpoint_load_ready_o,
    input logic endpoint_load_control_i,
    input logic [128-1:0] endpoint_load_data_i,
    input logic [4-1:0] endpoint_load_strb_i,
    input logic [4-1:0] endpoint_load_target_kind_i,
    input logic [8-1:0] endpoint_load_queue_id_i,
    input logic [17-1:0] endpoint_load_imem_address_i,
    input logic endpoint_load_last_i,
    input logic endpoint_commit_ready_i,
    output logic endpoint_commit_error_o,
    output logic endpoint_commit_valid_o,
    input logic raw_sink_ready,
    output logic central_fire_o,
    output logic central_control_o,
    output logic [128-1:0] central_data_o,
    output logic [4-1:0] central_strb_o,
    output logic [4-1:0] central_target_kind_o,
    output logic [8-1:0] central_queue_id_o,
    output logic [17-1:0] central_imem_address_o,
    output logic central_last_o,
    input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] mem_active_i,
    input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] mem_enable_i,
    input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*32-1:0] mem_cycle_i,
    input logic [10-1:0] mxm_active_i,
    input logic [10-1:0] mxm_enable_i,
    input logic [320-1:0] mxm_cycle_i,
    output logic half_ready_o,
    output logic half_idle_o,
    output logic half_busy_o,
    output logic half_frontend_fault_o,
    output logic half_route_error_o,
    output logic half_relay_fault_o,
    output logic half_mem_program_error_o,
    output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] local_mem_issue_valid_o,
    output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] local_mem_issue_instruction_o,
    output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*32-1:0] local_mem_issue_cycle_o,
    output logic [2-1:0] local_mxm_load_issue_valid_o,
    output logic [58-1:0] local_mxm_load_issue_instruction_o,
    output logic [64-1:0] local_mxm_load_issue_cycle_o,
    output logic [2-1:0] local_mxm_dequant_issue_valid_o,
    output logic [32-1:0] local_mxm_dequant_issue_instruction_o,
    output logic [64-1:0] local_mxm_dequant_issue_cycle_o,
    output logic [2-1:0] local_mxm_compute_issue_valid_o,
    output logic [98-1:0] local_mxm_compute_issue_instruction_o,
    output logic [64-1:0] local_mxm_compute_issue_cycle_o,
    output logic [DMA_TILES*32-1:0] mem_east_edge_valid_o,
    output logic [DMA_TILES*32*64-1:0] mem_east_edge_data_o,
    input logic [DMA_TILES*32-1:0] mem_west_edge_valid_i,
    input logic [DMA_TILES*32*64-1:0] mem_west_edge_data_i,
    output logic [DMA_TILES*32-1:0] mem_west_edge_valid_o,
    output logic [DMA_TILES*32*64-1:0] mem_west_edge_data_o,
    input logic [DMA_TILES*32-1:0] vxm_to_mem_east_valid,
    input logic [DMA_TILES*32*64-1:0] vxm_to_mem_east_data,
    output logic [DMA_TILES*32-1:0] mem_to_vxm_west_valid,
    output logic [DMA_TILES*32*64-1:0] mem_to_vxm_west_data,
    output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] mem_fault_o,
    output logic sxm_fault_o,
    output logic mxm_fault_o,
    output logic local_conflict_o
);
    import lpu_program_load_pkg::*;
    wire sink_valid_i, sink_control_i, sink_last_i;
    logic sink_ready_o;
    wire [3:0] sink_target_kind_i, sink_strb_i;
    wire [7:0] sink_queue_id_i;
    wire [16:0] sink_imem_address_i;
    wire [127:0] sink_data_i;
    wire [103:0] bv, br;
    wire [6:0] bc, bl, phys;
    wire [27:0] bs;
    wire [118:0] ba;
    wire [895:0] bd;
    wire relay_idle, relay_fault, mem_program_error;
    wire mem_frontends_ready, mem_frontends_idle, mem_execution_busy, mem_frontend_fault;
    wire [1:0] mxm_execution_busy;
    wire [5:0] mem_frontend_fault_code;
    wire [12:0] launch, enqueue, lr, er, cal_ready, cal_idle, cal_fault;
    lpu_miu_cfg_pkg::iack_t [IL-1:0] mem_ack,qa[13];
    wire [1:0] mxm_tail;
    logic [12:0][31:0] issue_stamp;
    always_comb begin back=mem_ack;for(int j=0;j<13;j++)back|=qa[j];end
    wire [127:0] word_q[13]; wire [31:0] aux_q[13];
    wire sxm_busy, edge_execution_busy;
    logic selected_ready_w, selected_valid_w, write_fire_w, write_error_w, route_error_fire_w;
    logic commit_valid_q, commit_error_q;
    assign endpoint_commit_valid_o = commit_valid_q;
    assign endpoint_commit_error_o = commit_error_q;
    assign half_ready_o = relay_idle && mem_frontends_ready && (&cal_ready);
    assign half_idle_o = relay_idle && mem_frontends_idle && (&cal_idle);
    assign half_busy_o = sxm_busy || mem_execution_busy || (|mxm_execution_busy) || edge_execution_busy;
    assign half_frontend_fault_o = (|cal_fault) || mem_frontend_fault;
    assign half_route_error_o = write_error_w || route_error_fire_w || mem_program_error || relay_fault;
    assign half_relay_fault_o = relay_fault;
    assign half_mem_program_error_o = mem_program_error;
    // Tap the accepted terminal/bypass record, not an independent second consumer.
    assign central_fire_o = sink_valid_i && sink_ready_o;
    assign {central_control_o, central_last_o, central_target_kind_o, central_strb_o,
            central_queue_id_o, central_imem_address_o, central_data_o} =
           {sink_control_i, sink_last_i, sink_target_kind_i, sink_strb_i,
            sink_queue_id_i, sink_imem_address_i, sink_data_i};
      lpu_product_program_relay #(.H(H),.ACTIVE_COLUMNS(ACTIVE_MEM_COLUMNS),.MXMS(ACTIVE_MXMS)) u_relay(
       .clk_i,.rst_ni(rst_ni && !program_reset_i),.in_valid(endpoint_load_valid_i),.in_ready(endpoint_load_ready_o),
       .in_ctl(endpoint_load_control_i),.in_last(endpoint_load_last_i),.in_kind(endpoint_load_target_kind_i),
       .in_strb(endpoint_load_strb_i),.in_idx(endpoint_load_queue_id_i),.in_addr(endpoint_load_imem_address_i),.in_data(endpoint_load_data_i),
       .fu_valid(sink_valid_i),.fu_ready(sink_ready_o),.fu_ctl(sink_control_i),.fu_last(sink_last_i),
       .fu_kind(sink_target_kind_i),.fu_strb(sink_strb_i),.fu_idx(sink_queue_id_i),
       .fu_addr(sink_imem_address_i),.fu_data(sink_data_i),
       .bank_valid(bv),.bank_ready(br),.bank_ctl(bc),.bank_last(bl),.bank_strb(bs),.bank_addr(ba),.bank_data(bd),.idle(relay_idle),.fault(relay_fault));
      for(genvar q=0;q<13;q++)begin:g_queue
        localparam int ID=q<3?0:(q-3)/5;
        localparam int MXM_SLOT=q<3?0:(q-3)%5;
        localparam logic [3:0] M=MXM_SLOT==0?PROGRAM_TARGET_MXM_LOAD:
                                 MXM_SLOT==1?PROGRAM_MACRO_PARAM:
                                 MXM_SLOT==2?PROGRAM_TARGET_MXM_DEQUANT:
                                 MXM_SLOT==3?PROGRAM_TARGET_MXM_COMPUTE:
                                 PROGRAM_MACRO_BACKEND;
        localparam int KIND=q<3?-1:
                            MXM_SLOT==0?lpu_mxm_isa_pkg::MXM_QUEUE_LOAD:
                            MXM_SLOT==1?lpu_mxm_isa_pkg::MXM_QUEUE_PARAM_LOAD:
                            MXM_SLOT==2?lpu_mxm_isa_pkg::MXM_QUEUE_DEQUANT:
                            MXM_SLOT==3?lpu_mxm_isa_pkg::MXM_QUEUE_COMPUTE:
                            lpu_mxm_isa_pkg::MXM_QUEUE_BACKEND;
        if(!(MIU_MODE && q>=3 && ID<ACTIVE_MXMS))begin
          assign qa[q]='0;
        end
        wire addressed=(q<2 ? (sink_target_kind_i==(q==0 ? PROGRAM_TARGET_SXM_TRANSPOSE : PROGRAM_TARGET_SXM_PERMUTE)) :
                        (q>=3 && sink_target_kind_i==M)) && sink_queue_id_i==ID;
        wire fire=sink_valid_i && sink_ready_o;
        wire ctl=sink_control_i;
        if(q<3)begin assign lr[q]=1;assign er[q]=1;end
        assign enqueue[q]=(q>=3) && launch[q];
        localparam integer QID=(MXM_SLOT==0?208:MXM_SLOT==1?220:MXM_SLOT==2?212:MXM_SLOT==3?216:224)+2*H+ID;
        localparam integer LOCAL_CTL=(MXM_SLOT==0?0:MXM_SLOT==1?6:MXM_SLOT==2?2:MXM_SLOT==3?4:8)+ID;
        wire local_run;
        wire [31:0] local_cycle;
        if(q>=3 && QID<QCTL_QUEUE_COUNT)begin:g_queue_clock
          assign local_run=execution_run && (!mxm_active_i[LOCAL_CTL] || mxm_enable_i[LOCAL_CTL]);
          assign local_cycle=mxm_active_i[LOCAL_CTL]?mxm_cycle_i[32*LOCAL_CTL+:32]:schedule_cycle_q;
        end else begin
          assign local_run=execution_run; assign local_cycle=schedule_cycle_q;
        end
        if(!(MIU_MODE && q>=3 && ID<ACTIVE_MXMS))assign issue_stamp[q]=local_cycle;
        if(q<2 && ENABLE_SXM_VXM_EXECUTION)begin:g_sxm_calendar
          wire [15:0] operand;
          lpu_sxm_fifo_frontend #(.T(DMA_TILES),.ROT(q==1),.DEPTH(SXM_IMEM_DEPTH),.CTX(SXM_IMEM_DEPTH)) u_calendar(
            .clk(clk_i),.rst_n(rst_ni && !program_reset_i),.wr(fire && addressed && ctl==PROGRAM_LOAD_WRITE),
            .prime(fire && addressed && ctl==PROGRAM_LOAD_PRIME),.run(local_run),.cycle(local_cycle),
            .addr(sink_imem_address_i),.data(sink_data_i[95:0]),.strb(sink_strb_i),
            .last(sink_last_i),.issue(launch[q]),.op(operand),
            .ready(cal_ready[q]),.idle(cal_idle[q]),.fault(cal_fault[q]));
          assign word_q[q]={112'b0,operand}; assign aux_q[q]='0;
        end else if (MIU_MODE && q>=3 && ID<ACTIVE_MXMS) begin:g_miu_icu
          wire live;wire [48:0] instruction;
          lpu_miu_icu_target #(.LANES(IL),.KIND(M),.ID(ID),.QUEUE_KIND(KIND),.DEPTH(MXM_IMEM_DEPTH),.CTX(ACTIVE_CONTEXTS),.PP(PP)) target(
            .clk_i,.rst_ni,.port(ib),.ack(qa[q]),.enable(!mxm_active_i[LOCAL_CTL]||mxm_enable_i[LOCAL_CTL]),
            .safe_edge(!mxm_tail[ID]),.issue_ready(er[q]&&lr[q]),.issue(launch[q]),.op(instruction),
            .stamp(issue_stamp[q]),.running(live),.fault(cal_fault[q]),.flip());
          assign word_q[q]=128'(instruction);assign aux_q[q]=0;
          assign cal_ready[q]=1;assign cal_idle[q]=!live;
        end else if (q>=3 && ID<ACTIVE_MXMS) begin:g_icu
          // The product loader uses 12/13 for packed PARAM/BACKEND; translate to canonical target kinds.
          localparam logic [3:0] TARGET=MXM_SLOT==1 ? PROGRAM_TARGET_MXM_PARAM_LOAD :
                                        MXM_SLOT==4 ? PROGRAM_TARGET_MXM_BACKEND : M;
          wire [48:0] instruction;
          lpu_mxm_local_imem_frontend #(.TARGET_KIND(TARGET),.IMEM_DEPTH(MXM_IMEM_DEPTH),
            .ACTIVE_CONTEXTS(ACTIVE_CONTEXTS)) u_issue_frontend(
            .clk_i,.rst_ni,.program_reset_i,.clear_i(1'b0),
            .load_valid_i(fire && addressed && ctl==PROGRAM_LOAD_WRITE),.load_ready_o(),
            .load_address_i(sink_imem_address_i),.load_data_i(sink_data_i),.load_strb_i(sink_strb_i),.load_last_i(sink_last_i),
            .prime_valid_i(fire && addressed && ctl==PROGRAM_LOAD_PRIME),.prime_ready_o(),
            .run_i(local_run),.schedule_cycle_i(local_cycle),.issue_ready_i(er[q] && lr[q]),
            .issue_valid_o(launch[q]),.issue_instruction_o(instruction),.issue_cycle_o(),.configured_o(),
            .frontend_ready_o(cal_ready[q]),.frontend_idle_o(cal_idle[q]),.fault_o(cal_fault[q]),.fault_code_o());
          assign word_q[q]=128'(instruction);assign aux_q[q]='0;
        end else begin
          assign {launch[q],word_q[q],aux_q[q],cal_fault[q]}='0;
          assign {cal_ready[q],cal_idle[q]}=2'b11;
        end
      end
    always_comb begin
            selected_valid_w = 1'b0;
            selected_ready_w = 1'b1;
            case(sink_target_kind_i)
                PROGRAM_TARGET_MEM: selected_valid_w=0; // consumed only at the bank-local relay

                PROGRAM_TARGET_MXM_LOAD,
                PROGRAM_TARGET_MXM_DEQUANT,
                PROGRAM_TARGET_MXM_COMPUTE: begin
                    if(sink_queue_id_i < (ACTIVE_MXMS))begin
                        selected_valid_w = 1'b1;
                    end
                end
                PROGRAM_PEER_IMEM: selected_valid_w=ENABLE_PEER_PROGRAM && H==0;
                PROGRAM_TARGET_VXM: begin selected_valid_w=ENABLE_SXM_VXM_EXECUTION && H==0 && sink_queue_id_i<8;selected_ready_w=!selected_valid_w || raw_sink_ready;end
                PROGRAM_TARGET_SXM_TRANSPOSE,PROGRAM_TARGET_SXM_PERMUTE:
                  selected_valid_w=ENABLE_SXM_VXM_EXECUTION && sink_queue_id_i==0;
                PROGRAM_MACRO_PARAM,PROGRAM_MACRO_BACKEND:
                  selected_valid_w=sink_queue_id_i<ACTIVE_MXMS;
                default: selected_valid_w = 1'b0;
            endcase

            sink_ready_o = selected_ready_w &&
                ((sink_control_i != PROGRAM_LOAD_WRITE) ||
                 !commit_valid_q || endpoint_commit_ready_i);
            write_fire_w = sink_valid_i &&
                sink_ready_o &&
                (sink_control_i == PROGRAM_LOAD_WRITE);

            write_error_w = write_fire_w &&
                (!selected_valid_w ||
                 ((sink_target_kind_i inside {PROGRAM_TARGET_SXM_TRANSPOSE,PROGRAM_TARGET_SXM_PERMUTE}) &&
                  (sink_strb_i!=4'b0111 || sink_imem_address_i>=SXM_IMEM_DEPTH)) ||
                 ((sink_target_kind_i==PROGRAM_PEER_IMEM) && sink_strb_i!=4'b0111) ||
                 ((sink_target_kind_i == PROGRAM_TARGET_MEM) &&
                  ((sink_strb_i != 4'b0111) ||
                   (sink_imem_address_i >= MEM_IMEM_DEPTH))) ||
                 ((sink_target_kind_i inside {PROGRAM_TARGET_MXM_LOAD,PROGRAM_TARGET_MXM_DEQUANT,PROGRAM_TARGET_MXM_COMPUTE,PROGRAM_MACRO_PARAM,PROGRAM_MACRO_BACKEND}) &&
                  ((sink_strb_i != 4'b1111) ||
                   (sink_imem_address_i >= MXM_IMEM_DEPTH))));
            route_error_fire_w = sink_valid_i &&
                sink_ready_o &&
                (((sink_control_i == PROGRAM_LOAD_PRIME) &&
                  !selected_valid_w) ||
                 ((sink_control_i != PROGRAM_LOAD_WRITE) &&
                  ((sink_data_i != '0) ||
                   (sink_strb_i != '0))));
    end
            // Loader credit limits bound pending local responses. Multiple relays can write on one edge.
            logic [31:0] pending;
            wire mem_return=(pending!=0) && !write_fire_w && (!commit_valid_q || endpoint_commit_ready_i);
            always_ff @(posedge clk_i or negedge rst_ni) if(!rst_ni)pending<=0;else if(program_reset_i)pending<=0;else pending<=pending+phys-mem_return;
            always_ff @(posedge clk_i or negedge rst_ni) begin
                if(!rst_ni)begin
                    commit_valid_q <= 1'b0;
                    commit_error_q <= 1'b0;
                end
                else if(program_reset_i)begin
                    commit_valid_q <= 1'b0;
                    commit_error_q <= 1'b0;
                end
                else begin
                    if(commit_valid_q && endpoint_commit_ready_i)begin
                        commit_valid_q <= 1'b0;
                    end
                    if(write_fire_w || mem_return)begin
                        commit_valid_q <= 1'b1;
                        commit_error_q <= write_fire_w && write_error_w;
                    end
                end
            end
            logic [DMA_TILES*32-1:0] mem_east_valid;
            logic [DMA_TILES*32*64-1:0] mem_east_data;
            logic [DMA_TILES*32-1:0] mem_west_valid;
            logic [DMA_TILES*32*64-1:0] mem_west_data;
            logic [DMA_TILES*32-1:0] sxm_east_valid;
            logic [DMA_TILES*32*64-1:0] sxm_east_data;
            logic [DMA_TILES*32-1:0] sxm_west_valid;
            logic [DMA_TILES*32*64-1:0] sxm_west_data;
            logic [DMA_TILES*32-1:0] mxm_west_valid;
            logic [DMA_TILES*32*64-1:0] mxm_west_data;
            logic [DMA_TILES*32-1:0] mxm_east_valid;
            logic [DMA_TILES*32*64-1:0] mxm_east_data;
            logic [2*DMA_TILES*32-1:0] local_mxm_west_valid;
            logic [2*DMA_TILES*32*64-1:0] local_mxm_west_data;
            logic [2*DMA_TILES*32-1:0] local_mxm_east_valid;
            logic [2*DMA_TILES*32*64-1:0] local_mxm_east_data;
            logic [1:0] local_mxm_fault;
            logic [1:0] local_mxm_conflict;
            logic mem_stream_conflict;
            logic sxm_stream_conflict;
            logic sxm_fault;
            logic mxm_stream_conflict;
            logic mxm_fault;

            wire [31:0] wt_cmd_valid,wt_foreign;
            wire [1023:0] wt_cmd;
            wire [DMA_TILES*32-1:0] wt_valid,wt_sample;
            wire [DMA_TILES*2048-1:0] wt_data;
            wire [DMA_TILES*4-1:0] wt_target;
            wire [3:0] wt_busy,wt_fault;
            lpu_mem_subsystem #(
                .M(M),.MIU_MODE(MIU_MODE),.PP(PP),
                .HAS_WRITETAP(1'b0),
        .PACKED_MEM_ROW_BITS(PACKED_MEM_ROW_BITS),
                .DMA_TILES(DMA_TILES),
                .IMEM_DEPTH(MEM_IMEM_DEPTH),
                .ACTIVE_CONTEXTS(ACTIVE_CONTEXTS),
                .DEPTH_ROWS(MEM_DEPTH_ROWS),
                .ACTIVE_COLUMNS(ACTIVE_MEM_COLUMNS)
            ) u_mem_subsystem (
                .ib,.back(mem_ack),.miu_v,.miu_w,.miu_lease,.miu_bank,.miu_sr,.miu_row,.miu_payload,
                .miu_ready,.miu_ret,.miu_err,.miu_value,
                .wt_cmd_valid_i(wt_cmd_valid),.wt_cmd_i(wt_cmd),.wt_valid_i(wt_valid),.wt_data_i(wt_data),
                .wt_target_i(wt_target),.wt_sample_valid_o(wt_sample),.wt_foreign_cmd_o(wt_foreign),
                .wt_busy_o(wt_busy),.wt_fault_o(wt_fault),
                .dma_req_i(dma_req_i),.dma_write_i,.dma_stream_i,.dma_bank_i,
                .dma_row_i,.dma_wdata_i,.dma_ready_o,.dma_ret_o,
                .dma_err_o,.dma_rdata_o,
                .clk_i, .rst_ni, .program_reset_i,
                .run_i(execution_run), .schedule_cycle_i(schedule_cycle_q),
                .qctl_active_i(mem_active_i),
                .qctl_scheduler_enable_i(mem_enable_i),
                .qctl_schedule_cycle_i(mem_cycle_i),
                .bank_valid_i(bv),.bank_ready_o(br),.bank_ctl_i(bc),.bank_last_i(bl),
                .bank_addr_i(ba),.bank_data_i(bd),.bank_strb_i(bs),.physical_writes_o(phys),.program_error_o(mem_program_error),

                .local_issue_valid_o(local_mem_issue_valid_o),
                .local_issue_instruction_o(local_mem_issue_instruction_o),
                .local_issue_cycle_o(local_mem_issue_cycle_o),
                .frontends_ready_o(mem_frontends_ready),
                .frontends_idle_o(mem_frontends_idle),
                .execution_busy_o(mem_execution_busy),
                .frontend_fault_o(mem_frontend_fault),
                .frontend_fault_code_o(mem_frontend_fault_code),
                .east_edge_valid_i(vxm_to_mem_east_valid),
                .east_edge_data_i(vxm_to_mem_east_data),
                .east_edge_valid_o(mem_east_valid), .east_edge_data_o(mem_east_data),
                .west_edge_valid_i(sxm_west_valid), .west_edge_data_i(sxm_west_data),
                .west_edge_valid_o(mem_west_valid), .west_edge_data_o(mem_west_data),
                .mem_fault_o(mem_fault_o),
                .conflict_o(mem_stream_conflict)
            );

            if (ENABLE_SXM_VXM_EXECUTION) begin : gen_sxm_execution
            assign {wt_cmd_valid,wt_cmd,wt_valid,wt_data,wt_target}='0;
            wire [15:0] txop=word_q[0][15:0],rxop=word_q[1][15:0];
            lpu_sxm_fifo_execution #(.T(DMA_TILES)) u_sxm_fifo (
                .clk(clk_i),.rst_n(rst_ni && !program_reset_i),.run(execution_run||MIU_MODE),
                .trans(launch[0]),.local_mode(txop[15]),.ts(txop[5:0]),.td(txop[11:6]),.tp(txop[12]),
                .rotate(launch[1]),.rs(rxop[5:0]),.rd(rxop[11:6]),.rp(rxop[12]),
                .shift(rxop[13+:$clog2(DMA_TILES)]),.busy(sxm_busy),
                .ev(mem_east_valid),.ed(mem_east_data),.eo(sxm_east_valid),.de(sxm_east_data),
                .wv(mxm_west_valid),.wd(mxm_west_data),.wo(sxm_west_valid),.dw(sxm_west_data),
                .fault(sxm_fault),.conflict(sxm_stream_conflict));
            end else begin : gen_sxm_passive
                assign {wt_cmd_valid,wt_cmd,wt_valid,wt_data,wt_target}='0;
                assign sxm_busy=0;
                // Match the one-cycle pass-through of SXM with no issued work.
                always_ff @(posedge clk_i or negedge rst_ni) begin
                    if (!rst_ni) begin
                        sxm_east_valid <= '0;
                        sxm_west_valid <= '0;
                    end else if (!execution_run&&!MIU_MODE) begin
                        sxm_east_valid <= '0;
                        sxm_west_valid <= '0;
                    end else begin
                        sxm_east_valid <= mem_east_valid;
                        sxm_west_valid <= mxm_west_valid;
                    end
                end
                always_ff @(posedge clk_i) begin
                    sxm_east_data <= mem_east_data;
                    sxm_west_data <= mxm_west_data;
                end
                assign sxm_fault = 1'b0;
                assign sxm_stream_conflict = 1'b0;
            end
            for(genvar local_mxm_gen = 0; local_mxm_gen < 2; local_mxm_gen = local_mxm_gen + 1)begin : gen_mxm
                localparam integer MXM_INDEX = local_mxm_gen;
                localparam Q=3+5*local_mxm_gen;
                  if (local_mxm_gen >= ACTIVE_MXMS) begin : g_unused
                    assign mxm_tail[MXM_INDEX]=0;
                    assign er[Q+:5]='0;
                    assign lr[Q+:5]='0;
                    assign local_mxm_east_valid[local_mxm_gen*DMA_TILES*32+:DMA_TILES*32]=sxm_east_valid;
                    assign {local_mxm_west_valid[local_mxm_gen*DMA_TILES*32+:DMA_TILES*32],
                            local_mxm_west_data[local_mxm_gen*DMA_TILES*2048+:DMA_TILES*2048],
                            local_mxm_east_data[local_mxm_gen*DMA_TILES*2048+:DMA_TILES*2048],
                            local_mxm_fault[local_mxm_gen],local_mxm_conflict[local_mxm_gen],mxm_execution_busy[MXM_INDEX]}='0;
                  end
                  if (local_mxm_gen < ACTIVE_MXMS) begin : g_native
                    wire [639:0] payload;
                  for(genvar j=0;j<5;j++)assign payload[j*128+:128]=word_q[Q+j];

                    lpu_mxm_native_stream #(.T(DMA_TILES)) u_execution(
                    .clk_i,.rst_ni(rst_ni && !discard_partial_sums_i),.run_i(datapath_enabled_q||MIU_MODE),
                    .enqueue_i(enqueue[Q+:5]),.launch_i(launch[Q+:5]),
                    .payload_i(payload),.enqueue_ready_o(er[Q+:5]),.launch_ready_o(lr[Q+:5]),
                    .east_valid_i(sxm_east_valid),.east_data_i(sxm_east_data),
                    .west_valid_i(local_mxm_gen==0?mem_west_edge_valid_i:'0),
                    .west_data_i(mem_west_edge_data_i),
                    .east_valid_o(local_mxm_east_valid[local_mxm_gen*DMA_TILES*32+:DMA_TILES*32]),.east_data_o(local_mxm_east_data[local_mxm_gen*DMA_TILES*32*64+:DMA_TILES*32*64]),
                    .west_valid_o(local_mxm_west_valid[local_mxm_gen*DMA_TILES*32+:DMA_TILES*32]),.west_data_o(local_mxm_west_data[local_mxm_gen*DMA_TILES*32*64+:DMA_TILES*32*64]),
                    .fault_o(local_mxm_fault[local_mxm_gen]),.conflict_o(local_mxm_conflict[local_mxm_gen]),.busy_o(mxm_execution_busy[MXM_INDEX]),.tail_busy_o(mxm_tail[MXM_INDEX]));
                  end
                  begin : g_native_status
                  assign local_mxm_load_issue_valid_o[MXM_INDEX]=launch[Q];
                  assign local_mxm_load_issue_instruction_o[MXM_INDEX*29+:29]=29'(word_q[Q]);
                  assign local_mxm_load_issue_cycle_o[MXM_INDEX*32+:32]=issue_stamp[Q];
                  assign local_mxm_dequant_issue_valid_o[MXM_INDEX]=launch[Q+2];
                  assign local_mxm_dequant_issue_instruction_o[MXM_INDEX*16+:16]=16'(word_q[Q+2]);
                  assign local_mxm_dequant_issue_cycle_o[MXM_INDEX*32+:32]=issue_stamp[Q+2];
                  assign local_mxm_compute_issue_valid_o[MXM_INDEX]=launch[Q+3];
                  assign local_mxm_compute_issue_instruction_o[MXM_INDEX*49+:49]=49'(word_q[Q+3]);
                  assign local_mxm_compute_issue_cycle_o[MXM_INDEX*32+:32]=issue_stamp[Q+3];
                end
            end

            always_comb begin
                mxm_east_valid = local_mxm_east_valid[0+:DMA_TILES*32] & local_mxm_east_valid[DMA_TILES*32+:DMA_TILES*32];
                mxm_east_data = local_mxm_east_data[0+:DMA_TILES*32*64];
                mxm_west_valid = local_mxm_west_valid[0+:DMA_TILES*32];
                mxm_west_data = local_mxm_west_data[0+:DMA_TILES*32*64];
                mxm_stream_conflict = |local_mxm_conflict;
                for(integer stream_cell = 0; stream_cell < DMA_TILES*32; stream_cell = stream_cell + 1)begin
                    if(local_mxm_west_valid[DMA_TILES*32+stream_cell])begin
                        if(mxm_west_valid[stream_cell])begin
                            mxm_stream_conflict = 1'b1;
                        end
                        else begin
                            mxm_west_valid[stream_cell] = 1'b1;
                            mxm_west_data[stream_cell*64+:64] =
                                local_mxm_west_data[(DMA_TILES*32+stream_cell)*64+:64];
                        end
                    end
                end
                mxm_fault = |local_mxm_fault;
            end

            assign mem_east_edge_valid_o = mxm_east_valid;
            assign mem_east_edge_data_o = mxm_east_data;
            assign mem_west_edge_valid_o = mem_west_valid;
            assign mem_west_edge_data_o = mem_west_data;
            assign mem_to_vxm_west_valid = mem_west_valid;
            assign mem_to_vxm_west_data = mem_west_data;
            assign sxm_fault_o = sxm_fault;
            assign mxm_fault_o = mxm_fault;
            // Wait for values still travelling between units, as well as each unit’s busy signal.
            assign edge_execution_busy = (|mem_east_valid) ||
                (|mem_west_valid) || (|sxm_east_valid) || (|sxm_west_valid) ||
                (|local_mxm_east_valid) || (|local_mxm_west_valid);
            assign local_conflict_o = mem_stream_conflict | sxm_stream_conflict | mxm_stream_conflict;
endmodule
