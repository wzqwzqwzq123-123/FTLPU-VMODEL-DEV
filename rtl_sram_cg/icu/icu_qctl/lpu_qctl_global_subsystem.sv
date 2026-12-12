module lpu_qctl_global_subsystem #(
	parameter integer POOL_DEPTH = 512,
	parameter integer QUEUE_COUNT = 228,
	parameter integer QUEUE_ENTRY_LIMIT = 16,
	parameter integer CACHE_DEPTH = 4,
	parameter integer EVENT_TOKEN_DEPTH = 8,
	parameter integer SYNC_TOKEN_DEPTH = 8,
	parameter integer READ_LATENCY = 2,
	parameter integer GENERATION_WIDTH = 64,
	parameter integer POOL_ADDRESS_WIDTH = POOL_DEPTH <= 1 ? 1 : $clog2(POOL_DEPTH),
	parameter integer QUEUE_ID_WIDTH = QUEUE_COUNT <= 1 ? 1 : $clog2(QUEUE_COUNT),
	parameter integer ENTRY_INDEX_WIDTH = QUEUE_ENTRY_LIMIT <= 1 ? 1 : $clog2(QUEUE_ENTRY_LIMIT),
	parameter integer ENTRY_COUNT_WIDTH = $clog2(QUEUE_ENTRY_LIMIT + 1)
) (
	input logic clk_i,
	input logic rst_ni,
	input logic clear_i,
	input logic run_i,

	// QCTL images use a dedicated 96-bit physical record path. Program Loader
	// routing is intentionally outside this execution fabric.
	input logic load_mode_i,
	input logic partition_valid_i,
	output logic partition_ready_o,
	input logic [QUEUE_ID_WIDTH-1:0] partition_queue_i,
	input logic [POOL_ADDRESS_WIDTH-1:0] partition_base_i,
	input logic [ENTRY_COUNT_WIDTH-1:0] partition_count_i,
	input logic [GENERATION_WIDTH-1:0] partition_generation_i,
	input logic load_valid_i,
	output logic load_ready_o,
	input logic [POOL_ADDRESS_WIDTH-1:0] load_address_i,
	input logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] load_data_i,

	// Each vector lane is owned by the Scheduler with the same logical Queue ID.
	input logic event_valid_i,
	output logic event_ready_o,
	input logic [31:0] event_tag_i,
	input logic [QUEUE_COUNT-1:0] event_mask_i,
	input logic [GENERATION_WIDTH-1:0] event_generation_i,
	input logic event_phase_i,
	output logic receipt_valid_o,
	input logic receipt_ready_i,
	output logic [31:0] receipt_tag_o,
	output logic [GENERATION_WIDTH-1:0] receipt_generation_o,
	output logic [63:0] receipt_cycle_o,
	input logic [QUEUE_COUNT-1:0] sync_valid_i,
	output logic [QUEUE_COUNT-1:0] sync_ready_o,
	output logic [QUEUE_COUNT-1:0] notify_valid_o,
	input logic [QUEUE_COUNT-1:0] notify_ready_i,
	output logic [QUEUE_COUNT-1:0] mem_packet_valid_o,
	output logic [QUEUE_COUNT*lpu_qctl_pkg::QCTL_OPERAND_WIDTH-1:0] mem_packet_ordinal_o,
	input logic [QUEUE_COUNT-1:0] mem_packet_retired_i,

	output logic [QUEUE_COUNT-1:0] queue_active_o,
	output logic [QUEUE_COUNT-1:0] scheduler_enable_o,
	output logic [QUEUE_COUNT*lpu_qctl_pkg::QCTL_CYCLE_WIDTH-1:0] queue_cycle_o,
	output logic [QUEUE_COUNT-1:0] wait_event_blocked_o,
	output logic [QUEUE_COUNT*lpu_qctl_pkg::QCTL_OPERAND_WIDTH-1:0] wait_event_tag_o,
	output logic [QUEUE_COUNT-1:0] primed_o,
	output logic [QUEUE_COUNT-1:0] done_o,
	output logic all_primed_o,
	output logic all_done_o,
	output logic fault_o,
	output logic [7:0] fault_code_o
);
    localparam TOTAL_CAPACITY=POOL_DEPTH, REGION_DEPTH=18*QUEUE_ENTRY_LIMIT,RELAY_BUFFER_DEPTH=2;
    wire [QUEUE_COUNT-1:0] endpoint_configure_valid_o,endpoint_store_loaded_o,endpoint_head_valid_o,endpoint_head_error_o;
    wire [QUEUE_COUNT*ENTRY_COUNT_WIDTH-1:0] endpoint_configure_count_o;
    wire [QUEUE_COUNT*GENERATION_WIDTH-1:0] endpoint_configure_generation_o,endpoint_head_generation_i;
    wire [QUEUE_COUNT*ENTRY_INDEX_WIDTH-1:0] endpoint_head_index_i;
    wire [QUEUE_COUNT*96-1:0] endpoint_head_record_o;
    wire [QUEUE_COUNT-1:0] east_step,west_step,fire,ep_fault;
    wire [QUEUE_COUNT*4-1:0] ep_code;
    logic [GENERATION_WIDTH-1:0] epoch;
    logic epoch_error;wire event_empty,event_fault;
    always_ff @(posedge clk_i or negedge rst_ni)if(!rst_ni)begin epoch<=0;epoch_error<=0;end
      else if(clear_i)begin epoch<=0;epoch_error<=0;end
      else if(partition_valid_i && partition_ready_o)begin
        if(epoch!=0 && epoch!=partition_generation_i)epoch_error<=1;else epoch<=partition_generation_i;
      end
    lpu_qctl_event_buffer #(.N(QUEUE_COUNT),.G(GENERATION_WIDTH),.DEPTH(EVENT_TOKEN_DEPTH)) u_generation_events(
      .clk_i,.rst_ni,.clear_i,.generation_i(epoch),.event_valid_i,.event_ready_o,.event_tag_i,.event_generation_i,.event_mask_i,.event_phase_i,
      .active_i(queue_active_o),.wait_i(wait_event_blocked_o),.wait_tag_i(wait_event_tag_o),.fire_o(fire),.receipt_valid_o,.receipt_ready_i,
      .receipt_tag_o,.receipt_generation_o,.receipt_cycle_o,.idle_o(event_empty),.fault_o(event_fault));
	logic relay_packet_valid;
	logic relay_packet_ready;
	logic relay_packet_kind;
	logic [QUEUE_ID_WIDTH-1:0] relay_packet_queue;
	logic [ENTRY_INDEX_WIDTH-1:0] relay_packet_offset;
	logic [ENTRY_COUNT_WIDTH-1:0] relay_packet_count;
	logic [GENERATION_WIDTH-1:0] relay_packet_generation;
	logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] relay_packet_record;
	logic packet_hemisphere_w;
	logic east_packet_ready;
	logic west_packet_ready;
	logic manager_idle;
	logic manager_fault;
	logic [3:0] manager_fault_code;

	logic [QUEUE_COUNT-1:0] east_queue_configured;
	logic [QUEUE_COUNT-1:0] west_queue_configured;
	logic [QUEUE_COUNT-1:0] east_queue_loaded;
	logic [QUEUE_COUNT-1:0] west_queue_loaded;
	logic [QUEUE_COUNT-1:0] east_head_valid;
	logic [QUEUE_COUNT-1:0] west_head_valid;
	logic [QUEUE_COUNT*lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] east_head_record;
	logic [QUEUE_COUNT*lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] west_head_record;
	logic [QUEUE_COUNT-1:0] east_head_error;
	logic [QUEUE_COUNT-1:0] west_head_error;
	logic [QUEUE_COUNT-1:0] east_configure_valid;
	logic [QUEUE_COUNT-1:0] west_configure_valid;
	logic [QUEUE_COUNT*ENTRY_COUNT_WIDTH-1:0] east_configure_count;
	logic [QUEUE_COUNT*ENTRY_COUNT_WIDTH-1:0] west_configure_count;
	logic [QUEUE_COUNT*GENERATION_WIDTH-1:0] east_configure_generation;
	logic [QUEUE_COUNT*GENERATION_WIDTH-1:0] west_configure_generation;
	logic east_chain_idle;
	logic west_chain_idle;
	logic east_chain_fault;
	logic west_chain_fault;
	logic [3:0] east_chain_fault_code;
	logic [3:0] west_chain_fault_code;

	logic [QUEUE_COUNT-1:0] store_queue_configured;
	logic [QUEUE_COUNT-1:0] store_queue_loaded;

    wire load_complete_o;wire [QUEUE_COUNT-1:0] endpoint_configured_i;
    initial if(QUEUE_COUNT!=228 && QUEUE_COUNT!=220)$error("Declare product ABI 220 or 228");
	assign packet_hemisphere_w = lpu_qctl_pkg::qctl_queue_hemisphere(relay_packet_queue);
	assign relay_packet_ready = packet_hemisphere_w ? west_packet_ready : east_packet_ready;
	assign store_queue_configured = east_queue_configured | west_queue_configured;
	assign store_queue_loaded = east_queue_loaded | west_queue_loaded;
	assign endpoint_configure_valid_o = east_configure_valid | west_configure_valid;
	assign endpoint_configure_count_o = east_configure_count | west_configure_count;
	assign endpoint_configure_generation_o = east_configure_generation | west_configure_generation;
	assign endpoint_store_loaded_o = store_queue_loaded;
	assign endpoint_head_valid_o = east_head_valid | west_head_valid;
	assign endpoint_head_record_o = east_head_record | west_head_record;
	assign endpoint_head_error_o = east_head_error | west_head_error;
	assign queue_active_o = endpoint_configured_i;
	assign load_complete_o = manager_idle && east_chain_idle && west_chain_idle &&
		&(store_queue_loaded | ~store_queue_configured) &&
		!manager_fault && !east_chain_fault && !west_chain_fault;

    assign all_primed_o=load_complete_o && (&(primed_o | ~queue_active_o));
    assign all_done_o=event_empty && (&(done_o | ~queue_active_o));
    assign fault_o=manager_fault || east_chain_fault || west_chain_fault || event_fault || epoch_error || (|ep_fault);
    always_comb begin
      fault_code_o=0;
      for(int j=0;j<QUEUE_COUNT;j++)if(ep_fault[j] && fault_code_o==0)fault_code_o={4'h6,ep_code[j*4+:4]};
      if(manager_fault)fault_code_o={4'h1,manager_fault_code};
      else if(east_chain_fault)fault_code_o={4'h4,east_chain_fault_code};
      else if(west_chain_fault)fault_code_o={4'h5,west_chain_fault_code};
      else if(event_fault || epoch_error)fault_code_o=epoch_error?8'h21:8'h20;
    end
	lpu_qctl_load_manager #(
		.TOTAL_CAPACITY(TOTAL_CAPACITY), .QUEUE_COUNT(QUEUE_COUNT),
		.QUEUE_ENTRY_LIMIT(QUEUE_ENTRY_LIMIT), .GENERATION_WIDTH(GENERATION_WIDTH)
	) u_load_manager (
		.clk_i, .rst_ni, .clear_i, .load_mode_i,
		.partition_valid_i, .partition_ready_o, .partition_queue_i,
		.partition_base_i, .partition_count_i, .partition_generation_i,
		.load_valid_i, .load_ready_o, .load_address_i, .load_data_i,
		.relay_packet_valid_o(relay_packet_valid), .relay_packet_ready_i(relay_packet_ready),
		.relay_packet_kind_o(relay_packet_kind), .relay_packet_queue_o(relay_packet_queue),
		.relay_packet_offset_o(relay_packet_offset), .relay_packet_count_o(relay_packet_count),
		.relay_packet_generation_o(relay_packet_generation),
		.relay_packet_record_o(relay_packet_record),
		.idle_o(manager_idle), .fault_o(manager_fault), .fault_code_o(manager_fault_code)
	);

	lpu_qctl_relay_chain #(
		.HEMISPHERE_ID(0), .QUEUE_COUNT(QUEUE_COUNT), .REGION_DEPTH(REGION_DEPTH),
		.BUFFER_DEPTH(RELAY_BUFFER_DEPTH), .QUEUE_ENTRY_LIMIT(QUEUE_ENTRY_LIMIT),
		.GENERATION_WIDTH(GENERATION_WIDTH)
	) u_east_relay_chain (
		.clk_i, .rst_ni, .clear_i,
		.packet_valid_i(relay_packet_valid && !packet_hemisphere_w),
		.packet_ready_o(east_packet_ready), .packet_kind_i(relay_packet_kind),
		.packet_queue_i(relay_packet_queue), .packet_offset_i(relay_packet_offset),
		.packet_count_i(relay_packet_count), .packet_generation_i(relay_packet_generation),
		.packet_record_i(relay_packet_record),
		.queue_head_index_i(endpoint_head_index_i),
		.queue_head_generation_i(endpoint_head_generation_i),
		.queue_configured_o(east_queue_configured), .queue_loaded_o(east_queue_loaded),
		.queue_head_valid_o(east_head_valid), .queue_head_record_o(east_head_record),
		.queue_step_allowed_o(east_step),.queue_head_error_o(east_head_error),
		.configure_valid_o(east_configure_valid), .configure_count_o(east_configure_count),
		.configure_generation_o(east_configure_generation),
		.idle_o(east_chain_idle), .fault_o(east_chain_fault),
		.fault_code_o(east_chain_fault_code)
	);

	lpu_qctl_relay_chain #(
		.HEMISPHERE_ID(1), .QUEUE_COUNT(QUEUE_COUNT), .REGION_DEPTH(REGION_DEPTH),
		.BUFFER_DEPTH(RELAY_BUFFER_DEPTH), .QUEUE_ENTRY_LIMIT(QUEUE_ENTRY_LIMIT),
		.GENERATION_WIDTH(GENERATION_WIDTH)
	) u_west_relay_chain (
		.clk_i, .rst_ni, .clear_i,
		.packet_valid_i(relay_packet_valid && packet_hemisphere_w),
		.packet_ready_o(west_packet_ready), .packet_kind_i(relay_packet_kind),
		.packet_queue_i(relay_packet_queue), .packet_offset_i(relay_packet_offset),
		.packet_count_i(relay_packet_count), .packet_generation_i(relay_packet_generation),
		.packet_record_i(relay_packet_record),
		.queue_head_index_i(endpoint_head_index_i),
		.queue_head_generation_i(endpoint_head_generation_i),
		.queue_configured_o(west_queue_configured), .queue_loaded_o(west_queue_loaded),
		.queue_head_valid_o(west_head_valid), .queue_head_record_o(west_head_record),
		.queue_step_allowed_o(west_step),.queue_head_error_o(west_head_error),
		.configure_valid_o(west_configure_valid), .configure_count_o(west_configure_count),
		.configure_generation_o(west_configure_generation),
		.idle_o(west_chain_idle), .fault_o(west_chain_fault),
		.fault_code_o(west_chain_fault_code)
	);


    for(genvar q=0;q<QUEUE_COUNT;q++)begin:g_local
      logic [31:0] cycle_q;
      logic [$clog2(SYNC_TOKEN_DEPTH+1)-1:0] tokens;
      wire arrive;wire release_token=arrive && tokens!=0;
      assign queue_cycle_o[q*32+:32]=cycle_q;
      assign sync_ready_o[q]=endpoint_configured_i[q] && !ep_fault[q] && ((tokens<SYNC_TOKEN_DEPTH)||release_token);
      wire receive=sync_valid_i[q] && sync_ready_o[q];
      always_ff @(posedge clk_i or negedge rst_ni)if(!rst_ni)begin cycle_q<=0;tokens<=0;end
        else if(clear_i || endpoint_configure_valid_o[q])begin cycle_q<=0;tokens<=0;end
        else begin cycle_q<=cycle_q+scheduler_enable_o[q];tokens<=tokens+receive-release_token;end
      assign wait_event_tag_o[q*32+:32]=endpoint_head_record_o[q*96+64+:32];
      lpu_qctl_endpoint #(.QUEUE_ENTRY_LIMIT(QUEUE_ENTRY_LIMIT),.GENERATION_WIDTH(GENERATION_WIDTH)) endpoint(
        .clk_i,.rst_ni,.clear_i,.run_i,.configure_valid_i(endpoint_configure_valid_o[q]),.configure_count_i(endpoint_configure_count_o[q*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH]),
        .configure_generation_i(endpoint_configure_generation_o[q*GENERATION_WIDTH+:GENERATION_WIDTH]),.store_head_index_o(endpoint_head_index_i[q*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH]),
        .store_head_generation_o(endpoint_head_generation_i[q*GENERATION_WIDTH+:GENERATION_WIDTH]),.store_loaded_i(endpoint_store_loaded_o[q]),
        .store_head_valid_i(endpoint_head_valid_o[q]),.store_head_record_i(endpoint_head_record_o[q*96+:96]),.store_head_error_i(endpoint_head_error_o[q]),
        .store_step_allowed_i(east_step[q] || west_step[q]),.scheduler_cycle_i(cycle_q),.scheduler_counter_ce_o(scheduler_enable_o[q]),
        .event_valid_i(fire[q]),.event_tag_i(wait_event_tag_o[q*32+:32]),.event_wait_o(wait_event_blocked_o[q]),.event_consume_o(),
        .sync_arrive_valid_o(arrive),.sync_release_valid_i(release_token),.notify_valid_o(notify_valid_o[q]),.notify_ready_i(notify_ready_i[q]),
        .mem_packet_valid_o(mem_packet_valid_o[q]),.mem_packet_ordinal_o(mem_packet_ordinal_o[q*32+:32]),.mem_packet_retired_i(mem_packet_retired_i[q]),
        .configured_o(endpoint_configured_i[q]),.primed_o(primed_o[q]),.done_o(done_o[q]),.fault_o(ep_fault[q]),.fault_code_o(ep_code[q*4+:4]));
    end
endmodule
