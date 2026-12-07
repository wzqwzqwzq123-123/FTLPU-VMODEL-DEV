module lpu_mem_subsystem #(
	parameter integer HEMISPHERE_INDEX = lpu_program_load_pkg::PROGRAM_HEMISPHERE_EAST,
	parameter integer IMEM_DEPTH = 131072,
	parameter integer ACTIVE_CONTEXTS = 4,
	parameter integer PROGRAM_PORT_COUNT = lpu_program_load_pkg::PROGRAM_RELAY_COUNT,
	parameter integer PROGRAM_BANKS_PER_PORT = lpu_program_load_pkg::PROGRAM_RELAY_BANKS_PER_STAGE,
	parameter integer DEPTH_ROWS = lpu_pkg::SRAM_DEPTH_ROWS,
	parameter integer ACTIVE_COLUMNS = 52,
	parameter bit USE_SRAM_MACRO = 1'b0,
	parameter bit USE_NATIVE_MEM = 1'b1,
	parameter logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] SXM_MEM_BANK_MASK = '0,
	// Standalone MEM/SRF keeps the historical 16-column fabric.  A complete
	// FU cluster passes the 14 physical MEM boundaries because SXM/MXM own the
	// remaining two registered boundaries outside this subsystem.
	parameter integer NATIVE_SRF_COLUMNS = 16,
	parameter integer QCTL_QUEUE_ENTRY_LIMIT = 16,
	parameter integer QCTL_GENERATION_WIDTH = 64,
	parameter integer QCTL_ENTRY_INDEX_WIDTH = QCTL_QUEUE_ENTRY_LIMIT <= 1 ? 1 : $clog2(QCTL_QUEUE_ENTRY_LIMIT),
	parameter integer QCTL_ENTRY_COUNT_WIDTH = $clog2(QCTL_QUEUE_ENTRY_LIMIT + 1),
	parameter bit ENABLE_DATA_DMA = 1'b0,
	parameter integer DATA_DMA_MEM_QUEUE_DEPTH = 2
) (
	// Clock, reset and execution control.
	input logic clk_i,
	input logic rst_ni,
	input logic program_reset_i,
	input logic local_frontend_enable_i,
	input logic run_i,
	input logic [31:0] schedule_cycle_i,

	// QCTL queue configuration from the regional store.
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_configure_valid_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*QCTL_ENTRY_COUNT_WIDTH-1:0] qctl_configure_count_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*QCTL_GENERATION_WIDTH-1:0] qctl_configure_generation_i,

	// QCTL head lookup uses a queue-relative index and generation. The regional store returns the head or an error.
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*QCTL_ENTRY_INDEX_WIDTH-1:0] qctl_head_index_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*QCTL_GENERATION_WIDTH-1:0] qctl_head_generation_o,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_store_loaded_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_head_valid_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] qctl_head_record_i,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_head_error_i,

	// QCTL event wait and consume. The event tag is shared; valid is per queue.
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_event_valid_i,
	input logic [lpu_qctl_pkg::QCTL_OPERAND_WIDTH-1:0] qctl_event_tag_i,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_event_wait_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_event_consume_o,

	// QCTL barrier arrival and release, followed by notification acceptance.
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_sync_arrive_valid_o,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_sync_release_valid_i,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_notify_valid_o,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_notify_ready_i,

	// QCTL packet-retirement wait. The ordinal identifies the packet to wait for.
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_mem_packet_valid_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*lpu_qctl_pkg::QCTL_OPERAND_WIDTH-1:0] qctl_mem_packet_ordinal_o,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_mem_packet_retired_i,

	// QCTL lifecycle and fault status per queue.
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_configured_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_primed_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_done_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] qctl_fault_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*4-1:0] qctl_fault_code_o,

	// Program Distribution ports. Each Relay serves its own group of destination MEM banks.
	input logic [PROGRAM_PORT_COUNT-1:0] program_valid_i,
	output logic [PROGRAM_PORT_COUNT-1:0] program_ready_o,
	input logic [PROGRAM_PORT_COUNT*lpu_program_load_pkg::PROGRAM_LOAD_CONTROL_WIDTH-1:0]
		program_control_i,
	input logic [PROGRAM_PORT_COUNT*lpu_program_load_pkg::PROGRAM_DESTINATION_WIDTH-1:0]
		program_destination_i,
	input logic [PROGRAM_PORT_COUNT*17-1:0] program_imem_address_i,
	input logic [PROGRAM_PORT_COUNT*128-1:0] program_data_i,
	input logic [PROGRAM_PORT_COUNT*4-1:0] program_strb_i,
	input logic [PROGRAM_PORT_COUNT-1:0] program_last_i,
	output logic [PROGRAM_PORT_COUNT-1:0] program_error_o,

	// External MEM issue path used when local instruction frontends are disabled.
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] external_issue_valid_i,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] external_issue_ready_o,
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] external_issue_instruction_i,

	// Selected physical banks deliver local issues to a separate diagonal-capable executor.
	input logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] sxm_mem_issue_ready_i,
	input logic sxm_mem_execution_busy_i,

	// Per-bank local scheduler issue outputs: valid, native instruction container and cycle.
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] local_issue_valid_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] local_issue_instruction_o,
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE*32-1:0] local_issue_cycle_o,

	// Aggregate bank frontend readiness, idle state and fault status.
	output logic frontends_ready_o,
	output logic frontends_idle_o,
	output logic frontend_fault_o,
	output logic [5:0] frontend_fault_code_o,

	// Eastbound MEM-boundary Streams.
	input logic [4*32-1:0] east_edge_valid_i,
	input logic [4*32*64-1:0] east_edge_data_i,
	output logic [4*32-1:0] east_edge_valid_o,
	output logic [4*32*64-1:0] east_edge_data_o,

	// Westbound MEM-boundary Streams.
	input logic [4*32-1:0] west_edge_valid_i,
	input logic [4*32*64-1:0] west_edge_data_i,
	output logic [4*32-1:0] west_edge_valid_o,
	output logic [4*32*64-1:0] west_edge_data_o,

	// MEM execution fault and Stream conflict status.
	output logic [lpu_pkg::MEM_BANKS_PER_HEMISPHERE-1:0] mem_fault_o,
	output logic conflict_o,

	// Independent, queued Data DMA vector commands for the native executor.
	input logic dma_mem_valid_i,
	output logic dma_mem_ready_o,
	input logic dma_mem_write_i,
	input logic [6:0] dma_mem_bank_i,
	input logic [4:0] dma_mem_stream_i,
	input logic [14:0] dma_mem_row_i,
	input logic [255:0] dma_mem_data_i,
	output logic dma_mem_response_valid_o,
	output logic dma_mem_response_error_o,
	output logic [255:0] dma_mem_response_data_o,
	output logic dma_mem_pending_o
);
	import lpu_program_load_pkg::*;
	localparam integer QUEUE_COUNT = lpu_pkg::MEM_BANKS_PER_HEMISPHERE;

	logic [PROGRAM_PORT_COUNT-1:0] write_fire_w;
	logic [PROGRAM_PORT_COUNT-1:0] prime_fire_w;
	logic [PROGRAM_PORT_COUNT-1:0] destination_legal_w;
	logic [PROGRAM_PORT_COUNT*PROGRAM_TARGET_KIND_WIDTH-1:0] program_target_kind_w;
	logic [PROGRAM_PORT_COUNT*PROGRAM_TARGET_INDEX_WIDTH-1:0] program_queue_id_w;
	logic [QUEUE_COUNT-1:0] load_ready;
	logic [QUEUE_COUNT-1:0] prime_ready;
	logic [QUEUE_COUNT-1:0] frontend_ready;
	logic [QUEUE_COUNT-1:0] frontend_idle;
	logic [QUEUE_COUNT-1:0] frontend_fault;
	logic [QUEUE_COUNT*6-1:0] frontend_fault_code;
	logic [QUEUE_COUNT-1:0] execution_issue_valid;
	logic [QUEUE_COUNT-1:0] execution_issue_ready;
	logic [QUEUE_COUNT*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] execution_issue_instruction;
	logic frontend_rst_ni;

	initial begin
		if(PROGRAM_PORT_COUNT < 1 || PROGRAM_BANKS_PER_PORT < 1)begin
			$error("MEM Program port organization must be positive");
		end
		if((PROGRAM_PORT_COUNT * PROGRAM_BANKS_PER_PORT) < QUEUE_COUNT ||
			((PROGRAM_PORT_COUNT - 1) * PROGRAM_BANKS_PER_PORT) >= QUEUE_COUNT)begin
			$error("MEM Program ports must cover every Bank exactly once");
		end
	end

	assign frontend_rst_ni = rst_ni && !program_reset_i;
	assign frontends_ready_o = &frontend_ready;
	logic native_execution_busy;
	assign frontends_idle_o = (&frontend_idle) &&
		((SXM_MEM_BANK_MASK == '0) || (USE_NATIVE_MEM ? !native_execution_busy :
		 !(sxm_mem_execution_busy_i === 1'b1)));
	assign frontend_fault_o = (|frontend_fault) || (|mem_fault_o);
	assign frontend_fault_code_o = (|mem_fault_o) ? 6'd3 :
		((|frontend_fault) ? 6'd2 : 6'd0);
	// Native execution owns all enabled banks, including the banks that accept diagonal images.
	// The legacy adapter still cannot consume those native-only instructions.
	assign execution_issue_valid = local_frontend_enable_i ?
		(USE_NATIVE_MEM ? local_issue_valid_o : (local_issue_valid_o & ~SXM_MEM_BANK_MASK)) : external_issue_valid_i;
	assign execution_issue_instruction = local_frontend_enable_i ?
		local_issue_instruction_o : external_issue_instruction_i;
	// The external issue interface is available only with local scheduling disabled.
	assign external_issue_ready_o = local_frontend_enable_i ? '0 : execution_issue_ready;

	// Every Program port is owned by one Relay and can address only that Relay's
	// disjoint Bank range. Invalid destinations are consumed with an error.
	generate
		for(genvar program_port_gen = 0; program_port_gen < PROGRAM_PORT_COUNT;
			program_port_gen = program_port_gen + 1)begin : gen_program_port
			localparam integer LOCAL_BANK_BASE = program_port_gen * PROGRAM_BANKS_PER_PORT;
			localparam integer LOCAL_BANK_COUNT =
				((QUEUE_COUNT - LOCAL_BANK_BASE) > PROGRAM_BANKS_PER_PORT) ?
				PROGRAM_BANKS_PER_PORT : (QUEUE_COUNT - LOCAL_BANK_BASE);
			logic selected_load_ready;
			logic selected_prime_ready;

			assign program_target_kind_w[program_port_gen*PROGRAM_TARGET_KIND_WIDTH+:
				PROGRAM_TARGET_KIND_WIDTH] = program_destination_i[
				program_port_gen*PROGRAM_DESTINATION_WIDTH+PROGRAM_DESTINATION_KIND_LSB+:
				PROGRAM_TARGET_KIND_WIDTH];
			assign program_queue_id_w[program_port_gen*PROGRAM_TARGET_INDEX_WIDTH+:
				PROGRAM_TARGET_INDEX_WIDTH] = program_destination_i[
				program_port_gen*PROGRAM_DESTINATION_WIDTH+PROGRAM_DESTINATION_INDEX_LSB+:
				PROGRAM_TARGET_INDEX_WIDTH];
			assign destination_legal_w[program_port_gen] =
				(program_destination_i[program_port_gen*PROGRAM_DESTINATION_WIDTH+
				 PROGRAM_DESTINATION_HEMISPHERE_BIT] == HEMISPHERE_INDEX) &&
				(program_target_kind_w[program_port_gen*PROGRAM_TARGET_KIND_WIDTH+:
				 PROGRAM_TARGET_KIND_WIDTH] == PROGRAM_TARGET_MEM) &&
				(program_queue_id_w[program_port_gen*PROGRAM_TARGET_INDEX_WIDTH+:
				 PROGRAM_TARGET_INDEX_WIDTH] >= LOCAL_BANK_BASE) &&
				(program_queue_id_w[program_port_gen*PROGRAM_TARGET_INDEX_WIDTH+:
				 PROGRAM_TARGET_INDEX_WIDTH] < LOCAL_BANK_BASE + LOCAL_BANK_COUNT);
			assign selected_load_ready = destination_legal_w[program_port_gen] ?
				load_ready[program_queue_id_w[program_port_gen*PROGRAM_TARGET_INDEX_WIDTH+:
				 PROGRAM_TARGET_INDEX_WIDTH]] : 1'b1;
			assign selected_prime_ready = destination_legal_w[program_port_gen] ?
				prime_ready[program_queue_id_w[program_port_gen*PROGRAM_TARGET_INDEX_WIDTH+:
				 PROGRAM_TARGET_INDEX_WIDTH]] : 1'b1;
			assign program_ready_o[program_port_gen] =
				(program_control_i[program_port_gen*PROGRAM_LOAD_CONTROL_WIDTH+:
				 PROGRAM_LOAD_CONTROL_WIDTH] == PROGRAM_LOAD_WRITE) ?
				selected_load_ready : selected_prime_ready;
			assign program_error_o[program_port_gen] = program_valid_i[program_port_gen] &&
				program_ready_o[program_port_gen] &&
				(!destination_legal_w[program_port_gen] ||
				 ((program_control_i[program_port_gen*PROGRAM_LOAD_CONTROL_WIDTH+:
				   PROGRAM_LOAD_CONTROL_WIDTH] == PROGRAM_LOAD_WRITE) &&
				  ((program_strb_i[program_port_gen*4+:4] != 4'b0111) ||
				   (program_imem_address_i[program_port_gen*17+:17] >= IMEM_DEPTH))));
			assign write_fire_w[program_port_gen] = program_valid_i[program_port_gen] &&
				program_ready_o[program_port_gen] &&
				(program_control_i[program_port_gen*PROGRAM_LOAD_CONTROL_WIDTH+:
				 PROGRAM_LOAD_CONTROL_WIDTH] == PROGRAM_LOAD_WRITE) &&
				destination_legal_w[program_port_gen] &&
				(program_strb_i[program_port_gen*4+:4] == 4'b0111) &&
				(program_imem_address_i[program_port_gen*17+:17] < IMEM_DEPTH);
			assign prime_fire_w[program_port_gen] = program_valid_i[program_port_gen] &&
				program_ready_o[program_port_gen] &&
				(program_control_i[program_port_gen*PROGRAM_LOAD_CONTROL_WIDTH+:
				 PROGRAM_LOAD_CONTROL_WIDTH] == PROGRAM_LOAD_PRIME) &&
				destination_legal_w[program_port_gen];
		end
	endgenerate

	// Instantiate one complete Instruction Frontend per MEM Bank. Each Frontend
	// owns its Local iMEM and Macro pipeline; its Scheduler drives MEM directly.
	generate
		for(genvar queue_gen = 0; queue_gen < QUEUE_COUNT; queue_gen++)begin : gen_bank_frontend
			localparam integer PROGRAM_PORT_INDEX = queue_gen / PROGRAM_BANKS_PER_PORT;
			logic frontend_run;
			logic [31:0] frontend_schedule_cycle;
			logic qctl_scheduler_counter_ce;
			logic [31:0] qctl_scheduler_cycle_q;

			// QCTL pauses only this Bank's Scheduler-facing Frontend. Execution
			// already accepted by the MEM datapath continues independently.
			assign frontend_run = local_frontend_enable_i &&
				(qctl_configured_o[queue_gen] ? qctl_scheduler_counter_ce : run_i);
			assign frontend_schedule_cycle = qctl_configured_o[queue_gen] ?
				qctl_scheduler_cycle_q : schedule_cycle_i;

			lpu_qctl_endpoint #(
				.QUEUE_ENTRY_LIMIT(QCTL_QUEUE_ENTRY_LIMIT),
				.GENERATION_WIDTH(QCTL_GENERATION_WIDTH)
			) u_qctl_endpoint (
				.clk_i, .rst_ni, .clear_i(program_reset_i), .run_i(run_i),
				.configure_valid_i(qctl_configure_valid_i[queue_gen]),
				.configure_count_i(qctl_configure_count_i[
					queue_gen*QCTL_ENTRY_COUNT_WIDTH+:QCTL_ENTRY_COUNT_WIDTH]),
				.configure_generation_i(qctl_configure_generation_i[
					queue_gen*QCTL_GENERATION_WIDTH+:QCTL_GENERATION_WIDTH]),
				.store_head_index_o(qctl_head_index_o[
					queue_gen*QCTL_ENTRY_INDEX_WIDTH+:QCTL_ENTRY_INDEX_WIDTH]),
				.store_head_generation_o(qctl_head_generation_o[
					queue_gen*QCTL_GENERATION_WIDTH+:QCTL_GENERATION_WIDTH]),
				.store_loaded_i(qctl_store_loaded_i[queue_gen]),
				.store_head_valid_i(qctl_head_valid_i[queue_gen]),
				.store_head_record_i(qctl_head_record_i[
					queue_gen*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH]),
				.store_head_error_i(qctl_head_error_i[queue_gen]),
				.scheduler_cycle_i(qctl_scheduler_cycle_q),
				.scheduler_counter_ce_o(qctl_scheduler_counter_ce),
				.event_valid_i(qctl_event_valid_i[queue_gen]), .event_tag_i(qctl_event_tag_i),
				.event_wait_o(qctl_event_wait_o[queue_gen]),
				.event_consume_o(qctl_event_consume_o[queue_gen]),
				.sync_arrive_valid_o(qctl_sync_arrive_valid_o[queue_gen]),
				.sync_release_valid_i(qctl_sync_release_valid_i[queue_gen]),
				.notify_valid_o(qctl_notify_valid_o[queue_gen]),
				.notify_ready_i(qctl_notify_ready_i[queue_gen]),
				.mem_packet_valid_o(qctl_mem_packet_valid_o[queue_gen]),
				.mem_packet_ordinal_o(qctl_mem_packet_ordinal_o[
					queue_gen*lpu_qctl_pkg::QCTL_OPERAND_WIDTH+:lpu_qctl_pkg::QCTL_OPERAND_WIDTH]),
				.mem_packet_retired_i(qctl_mem_packet_retired_i[queue_gen]),
				.configured_o(qctl_configured_o[queue_gen]),
				.primed_o(qctl_primed_o[queue_gen]), .done_o(qctl_done_o[queue_gen]),
				.fault_o(qctl_fault_o[queue_gen]),
				.fault_code_o(qctl_fault_code_o[queue_gen*4+:4])
			);

			// The Bank Scheduler owns its local cycle. QCTL supplies only the
			// counter-enable decision for the current physical edge.
			always_ff @(posedge clk_i or negedge rst_ni) begin
				if(!rst_ni)begin
					qctl_scheduler_cycle_q <= '0;
				end
				else if(program_reset_i || qctl_configure_valid_i[queue_gen])begin
					qctl_scheduler_cycle_q <= '0;
				end
				else begin
					if(qctl_configured_o[queue_gen] && qctl_scheduler_counter_ce)begin
						qctl_scheduler_cycle_q <= qctl_scheduler_cycle_q + 1'b1;
					end
				end
			end

			// Each handoff is local to this Queue; no stage is inserted between the siblings.
			localparam bit STREAMING_IMAGE = SXM_MEM_BANK_MASK[queue_gen];
			localparam integer MACRO_ACTIVE_CONTEXTS = ACTIVE_CONTEXTS;
			logic fetch_word_valid, fetch_word_ready, fetch_word_last;
			logic [95:0] fetch_word;
			logic queue_configured, queue_prime_started, queue_fetch_complete, native_image;
			logic imem_fault, macro_fault, macro_idle;
			logic [5:0] imem_fault_code;
			logic decoder_done, scheduler_prime_ready, active_window_full;
			logic [$clog2(MACRO_ACTIVE_CONTEXTS+1)-1:0] active_count;

			assign frontend_fault[queue_gen] = imem_fault || macro_fault;
			assign frontend_fault_code[queue_gen*6+:6] = imem_fault ? imem_fault_code : (macro_fault ? 6'd5 : 6'd0);
			// Preserve the ordinary MEM full-window bypass and the streaming image prime contract.
			assign active_window_full = !STREAMING_IMAGE && !frontend_run && (active_count == MACRO_ACTIVE_CONTEXTS);
			assign frontend_ready[queue_gen] = !queue_configured || (queue_prime_started && !frontend_fault[queue_gen] &&
				(active_window_full || (scheduler_prime_ready && (STREAMING_IMAGE || (queue_fetch_complete && decoder_done)))));
			assign frontend_idle[queue_gen] = !queue_configured || (macro_idle && queue_fetch_complete && (STREAMING_IMAGE || decoder_done));

			lpu_mem_local_imem_frontend #(
				.IMEM_DEPTH(IMEM_DEPTH),
				.TRACK_NATIVE_IMAGE(STREAMING_IMAGE)
			) u_imem_frontend (
				.clk_i,
				.rst_ni(frontend_rst_ni),
				.load_valid_i(write_fire_w[PROGRAM_PORT_INDEX] &&
					(program_queue_id_w[PROGRAM_PORT_INDEX*PROGRAM_TARGET_INDEX_WIDTH+:
					 PROGRAM_TARGET_INDEX_WIDTH] == queue_gen)),
				.load_ready_o(load_ready[queue_gen]),
				.load_imem_address_i(program_imem_address_i[PROGRAM_PORT_INDEX*17+:17]),
				.load_data_i(program_data_i[PROGRAM_PORT_INDEX*128+:128]),
				.load_strb_i(program_strb_i[PROGRAM_PORT_INDEX*4+:4]),
				.load_last_i(program_last_i[PROGRAM_PORT_INDEX]),
				.prime_valid_i(prime_fire_w[PROGRAM_PORT_INDEX] &&
					(program_queue_id_w[PROGRAM_PORT_INDEX*PROGRAM_TARGET_INDEX_WIDTH+:
					 PROGRAM_TARGET_INDEX_WIDTH] == queue_gen)),
				.prime_ready_o(prime_ready[queue_gen]),
				.fetch_word_valid_o(fetch_word_valid),
				.fetch_word_ready_i(fetch_word_ready),
				.fetch_word_o(fetch_word),
				.fetch_word_last_o(fetch_word_last),
				.configured_o(queue_configured),
				.prime_started_o(queue_prime_started),
				.fetch_complete_o(queue_fetch_complete),
				.native_image_o(native_image),
				.fault_o(imem_fault),
				.fault_code_o(imem_fault_code)
			);

			lpu_mem_macro_frontend #(
				.ACTIVE_CONTEXTS(MACRO_ACTIVE_CONTEXTS),
				.WORD_FIFO_DEPTH(4),
				.CONTEXT_FIFO_DEPTH(4),
				.ENABLE_DIAGONAL_OPS(SXM_MEM_BANK_MASK[queue_gen])
			) u_macro_frontend (
				.clk_i,
				.rst_ni(frontend_rst_ni),
				.run_i(frontend_run),
				.prime_i(queue_prime_started && !frontend_run),
				.schedule_cycle_i(frontend_schedule_cycle),
				.native_image_i(native_image),
				.fetch_word_valid_i(fetch_word_valid),
				.fetch_word_ready_o(fetch_word_ready),
				.fetch_word_i(fetch_word),
				.fetch_word_last_i(fetch_word_last),
				.mem_issue_valid_o(local_issue_valid_o[queue_gen]),
				.mem_issue_ready_i(!USE_NATIVE_MEM && SXM_MEM_BANK_MASK[queue_gen] && local_frontend_enable_i ?
					(sxm_mem_issue_ready_i[queue_gen] === 1'b1) : execution_issue_ready[queue_gen]),
				.mem_issue_instruction_o(local_issue_instruction_o[
					queue_gen*lpu_pkg::MEM_INSTRUCTION_WIDTH+:lpu_pkg::MEM_INSTRUCTION_WIDTH]),
				.mem_issue_cycle_o(local_issue_cycle_o[queue_gen*32+:32]),
				.decoder_done_o(decoder_done),
				.word_fifo_level_o(),
				.context_fifo_level_o(),
				.active_count_o(active_count),
				.idle_o(macro_idle),
				.prime_ready_o(scheduler_prime_ready),
				.fault_o(macro_fault),
				.fault_code_o()
			);
		end
	endgenerate

	// Select the native MEM command path or the legacy Slice-compatible path
	// while preserving the same Bank-local issue ownership at this boundary.
	generate
		if(USE_NATIVE_MEM)begin : gen_native_execution
			logic [QUEUE_COUNT-1:0] native_issue_valid;
			logic [QUEUE_COUNT*lpu_pkg::MEM_NATIVE_COMMAND_WIDTH-1:0] native_command;
			logic [QUEUE_COUNT-1:0] command_fault;
			logic [QUEUE_COUNT-1:0] command_unsupported;
			logic [QUEUE_COUNT-1:0] native_bank_fault;
			logic [2*4*32-1:0] boundary_valid_out;
			logic [2*4*32*64-1:0] boundary_data_out;
			logic [2*NATIVE_SRF_COLUMNS*4-1:0] srf_collision;
			logic [52*8-1:0] internal_collision;

			logic [QUEUE_COUNT-1:0] dma_native_valid;
			logic [31:0] dma_native_command;
			logic [4*32-1:0] dma_inject_valid;
			logic [4*32*64-1:0] dma_inject_data;
			logic [2*NATIVE_SRF_COLUMNS*4*32-1:0] srf_state_valid;
			logic [(QUEUE_COUNT/8+1)*2*32*4-1:0] mem_consume;
			logic dma_owns_mem;

			assign execution_issue_ready = '1;
			assign mem_fault_o = command_fault | native_bank_fault;
			assign east_edge_valid_o = dma_owns_mem ? '0 : boundary_valid_out[0+:4*32];
			assign east_edge_data_o = boundary_data_out[0+:4*32*64];
			assign west_edge_valid_o = dma_owns_mem ? '0 : boundary_valid_out[4*32+:4*32];
			assign west_edge_data_o = boundary_data_out[4*32*64+:4*32*64];
			assign conflict_o = (|srf_collision) || (|internal_collision);

			if(ENABLE_DATA_DMA)begin : gen_dma_endpoint
				// Wait until the earlier MEM command and SRF streams have drained.
				// A wave, once started, runs without any further ready handshake.
				lpu_data_dma_mem_endpoint #(
					.QUEUE_DEPTH(DATA_DMA_MEM_QUEUE_DEPTH),
					.BANK_COUNT(QUEUE_COUNT),
					.COLUMNS(NATIVE_SRF_COLUMNS)
				) u_dma_endpoint (
					.clk_i,
					.rst_ni,
					.launch_allowed_i(!run_i && !native_execution_busy && !(|srf_state_valid) &&
						!(|east_edge_valid_i) && !(|west_edge_valid_i)),
					.request_valid_i(dma_mem_valid_i),
					.request_ready_o(dma_mem_ready_o),
					.request_write_i(dma_mem_write_i),
					.request_bank_i(dma_mem_bank_i),
					.request_stream_i(dma_mem_stream_i),
					.request_row_i(dma_mem_row_i),
					.request_data_i(dma_mem_data_i),
					.response_valid_o(dma_mem_response_valid_o),
					.response_error_o(dma_mem_response_error_o),
					.response_data_o(dma_mem_response_data_o),
					.busy_o(dma_mem_pending_o),
					.owns_mem_o(dma_owns_mem),
					.command_valid_o(dma_native_valid),
					.command_o(dma_native_command),
					.inject_valid_o(dma_inject_valid),
					.inject_data_o(dma_inject_data),
					.collect_valid_i(boundary_valid_out[0+:4*32]),
					.collect_data_i(boundary_data_out[0+:4*32*64]),
					.mem_consume_i(mem_consume),
					.mem_fault_i((|native_bank_fault) || conflict_o || (|execution_issue_valid) ||
						(|east_edge_valid_i) || (|west_edge_valid_i))
				);
			end
			else begin : gen_no_dma_endpoint
				assign dma_mem_ready_o = 1'b0;
				assign dma_mem_response_valid_o = 1'b0;
				assign dma_mem_response_error_o = 1'b0;
				assign dma_mem_response_data_o = '0;
				assign dma_mem_pending_o = 1'b0;
				assign dma_owns_mem = 1'b0;
				assign dma_native_valid = '0;
				assign dma_native_command = '0;
				assign dma_inject_valid = '0;
				assign dma_inject_data = '0;
			end

			lpu_mem_srf_command_integration #(
				.MEM_SLICES(lpu_pkg::MEM_SLICES_PER_HEMISPHERE),
				.MEM_SLICES_PER_GROUP(lpu_pkg::MEM_SLICES_PER_GROUP),
				.MEM_DEPTH_ROWS(DEPTH_ROWS),
				.COLUMNS(NATIVE_SRF_COLUMNS),
				.ENABLE_DMA_NATIVE(ENABLE_DATA_DMA)
			) u_native_mem (
				.clk_i, .rst_ni,
				.vmodel_issue_valid_i(execution_issue_valid),
				.vmodel_issue_instruction_i(execution_issue_instruction),
				.native_issue_valid_o(native_issue_valid), .native_issue_o(native_command),
				.command_fault_o(command_fault), .command_unsupported_o(command_unsupported),
				.dma_native_valid_i(dma_native_valid),
				.dma_native_command_i(dma_native_command),
				.boundary_valid_i(dma_owns_mem ? {dma_inject_valid, {4*32{1'b0}}} :
					{west_edge_valid_i, east_edge_valid_i}),
				.boundary_data_i(dma_owns_mem ? {dma_inject_data, {4*32*64{1'b0}}} :
					{west_edge_data_i, east_edge_data_i}),
				.boundary_valid_o(boundary_valid_out), .boundary_data_o(boundary_data_out),
				.state_valid_o(srf_state_valid), .state_data_o(), .mem_boundary_consume_o(mem_consume),
				.mem_producer_valid_o(), .mem_producer_data_o(),
				.mem_producer_direction_o(), .mem_producer_stream_o(),
				.mem_producer_boundary_o(), .srf_collision_o(srf_collision),
				.srf_invalid_consume_o(), .mem_internal_collision_o(internal_collision),
				.mem_bank_fault_valid_o(native_bank_fault), .mem_fault_valid_o(),
				.mem_busy_o(native_execution_busy)
			);
		end
		else begin : gen_legacy_execution
			assign native_execution_busy = 1'b0;
			assign dma_mem_ready_o = 1'b0;
			assign dma_mem_response_valid_o = 1'b0;
			assign dma_mem_response_error_o = 1'b0;
			assign dma_mem_response_data_o = '0;
			assign dma_mem_pending_o = 1'b0;
			logic [51:0] legacy_issue_valid;
			logic [52*lpu_pkg::MEM_INSTRUCTION_WIDTH-1:0] legacy_issue_instruction;
			logic [52*4-1:0] legacy_tile_fault;
			logic [51:0] bank1_fault_q;

			assign execution_issue_ready = '1;
			for(genvar slice_gen = 0; slice_gen < 52; slice_gen++)begin : gen_legacy_bank_map
				assign legacy_issue_valid[slice_gen] = execution_issue_valid[slice_gen*2];
				assign legacy_issue_instruction[
					slice_gen*lpu_pkg::MEM_INSTRUCTION_WIDTH+:lpu_pkg::MEM_INSTRUCTION_WIDTH] =
					execution_issue_instruction[
					(slice_gen*2)*lpu_pkg::MEM_INSTRUCTION_WIDTH+:lpu_pkg::MEM_INSTRUCTION_WIDTH];
				assign mem_fault_o[slice_gen*2] = |legacy_tile_fault[slice_gen*4+:4];
				assign mem_fault_o[slice_gen*2+1] = bank1_fault_q[slice_gen];
				// Latch unsupported legacy Bank 1 traffic as a compatibility fault.
				always_ff @(posedge clk_i or negedge frontend_rst_ni) begin
					if(!frontend_rst_ni)begin
						bank1_fault_q[slice_gen] <= 1'b0;
					end
					else if(execution_issue_valid[slice_gen*2+1])begin
						bank1_fault_q[slice_gen] <= 1'b1;
					end
				end
			end

			// Legacy has one issue path per Slice, so Bank 1 raises a compatibility fault.
			lpu_mem_hemisphere #(
				.DEPTH_ROWS(DEPTH_ROWS), .ACTIVE_COLUMNS(ACTIVE_COLUMNS),
				.USE_SRAM_MACRO(USE_SRAM_MACRO)
			) u_legacy_mem (
				.clk_i, .rst_ni, .run_i, .issue_valid_i(legacy_issue_valid),
				.issue_instruction_i(legacy_issue_instruction),
				.east_edge_valid_i, .east_edge_data_i, .east_edge_valid_o, .east_edge_data_o,
				.west_edge_valid_i, .west_edge_data_i, .west_edge_valid_o, .west_edge_data_o,
				.mem_fault_o(legacy_tile_fault), .conflict_o
			);
		end
	endgenerate
endmodule


