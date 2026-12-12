module lpu_mem_subsystem #(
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

        generate
        for(genvar queue_gen = 0; queue_gen < ACTIVE_BANKS; queue_gen++)begin : gen_bank_frontend
			localparam integer R=queue_gen/16;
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
    logic [31:0] wave_inst;
    logic [ACTIVE_BANKS*32-1:0] bank_inst;
    wire [ACTIVE_BANKS-1:0] bank_valid,bank_clash;
    for(genvar k=0;k<ACTIVE_BANKS;k++)begin:g_bank_mux
      localparam WG=(ACTIVE_BANKS-1-k)/8;
      localparam Q=WG*8+k%8;
      // An invalid overlapping grant cannot overwrite a scheduled FU operation.
      // conflict_o flags the colliding DMA wave; keep the compute instruction.
      wire granted_wave=wave_cmd[k] && !execution_issue_valid[k];
      wire native_valid=granted_wave || execution_issue_valid[k];
      wire [31:0] native_inst=wave_inst;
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
      .clk_i,.rst_ni,.req(dma_req_i),.write_i(dma_write_i),.bank_i(dma_bank_i),
      .stream_i(dma_stream_i),
      .row_i(dma_row_i),.vector_i(dma_wdata_i),.ready(dma_ready_o),.ret(dma_ret_o),.err(dma_err_o),
      .vector_o(dma_rdata_o),.cmd_valid(wave_cmd),.cmd(wave_inst),.normal_write_committed,
      .east_valid(ev),.east_data(ed),.west_valid(wave_valid),.west_data(wave_data),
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
