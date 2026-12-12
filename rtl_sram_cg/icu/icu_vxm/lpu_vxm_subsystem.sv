// Central VXM: eight sequential iMEM queues feeding one resident execution Slice.
module lpu_vxm_subsystem #(
	parameter integer TILES=4, IMEM_DEPTH = 256,
	parameter integer CONFIG_FIFO_DEPTH = 3
) (
	input logic clk_i,
	input logic rst_ni,
	input logic program_reset_i,
	input logic run_i,
	input logic [31:0] schedule_cycle_i,

    input tri0 lut_config_valid_i,
    input wire [1:0] lut_config_bank_i,
    input wire [15:0] lut_config_input_min_i,
    input wire [15:0] lut_config_segment_width_i,
    input tri0 lut_write_valid_i,
    input wire [1:0] lut_write_bank_i,
    input wire [5:0] lut_write_address_i,
    input wire [15:0] lut_write_k_i,
    input wire [15:0] lut_write_b_i,
    input wire [49:0] lut_write_log_i,
    output wire busy_o,
    input logic program_valid_i,
	output logic program_ready_o,
	input logic [lpu_program_load_pkg::PROGRAM_LOAD_CONTROL_WIDTH-1:0] program_control_i,
	input logic [lpu_program_load_pkg::PROGRAM_DESTINATION_WIDTH-1:0] program_destination_i,
	input logic [16:0] program_address_i,
	input logic [127:0] program_data_i,
	input logic [3:0] program_strb_i,
	input logic program_last_i,
	output logic program_error_o,
	output logic frontend_ready_o,
	output logic frontend_idle_o,
	output logic done_o,
	input logic [2*TILES*32-1:0] west_from_mem_valid_i,
	input logic [2*TILES*32*64-1:0] west_from_mem_data_i,
	input logic [2*TILES*32-1:0] external_east_valid_i,
	input logic [2*TILES*32*64-1:0] external_east_data_i,
	output logic [2*TILES*32-1:0] east_to_mem_valid_o,
	output logic [2*TILES*32*64-1:0] east_to_mem_data_o,
	output logic fault_o,
	output logic conflict_o
);
	import lpu_program_load_pkg::*;
	logic local_rst_n;
	logic [7:0] configured, queue_ready, queue_idle, queue_fault;
	logic [7:0] load_ready, prime_ready, dispatch_valid, dispatch_ready;
	logic [7:0] config_valid, config_pop;
	localparam integer CONFIG_BITS=7+15+32+4+1+32;
	logic [CONFIG_BITS-1:0] dispatch_config[8];
	logic [31:0] dispatch_cycle[8];
	// Packed decoder output buses: every stage is a distinct, visible input to
	// the shared command mux. Inactive/empty FIFO heads do not contribute phase.
	logic [7:0][6:0] native_local;
	logic [7:0][14:0] native_global;
	logic [7:0][31:0] native_count, native_immediate;
	logic [7:0][3:0] native_phase;
	logic [7:0] native_immediate_valid;
	logic route_legal, route_fault_q, bundle_fault_q;
	logic [7:0] queue_index;
	logic [55:0] bundle_local;
	logic [255:0] bundle_immediate, command_immediate_q;
	logic [7:0] command_immediate_valid_q;
	logic [14:0] bundle_global;
	logic [31:0] bundle_count;
	logic [3:0] bundle_phase;
	logic bundle_valid, bundle_legal, command_ready, command_fire;

	logic config_load, config_ready;
	logic [7:0] config_active;
	logic [55:0] config_local;
	logic [14:0] config_global;
	logic execute_valid, execute_ready;
	logic [3:0] repeat_phase;
	logic controller_busy, controller_done, controller_fault;
	logic execution_idle, execution_fault, completed_q;

	assign local_rst_n = rst_ni && !program_reset_i;
	assign queue_index = program_destination_i[7:0];
	assign route_legal = program_destination_i[11:8] == PROGRAM_TARGET_VXM && queue_index < 8;
	// Central routing is canonicalized by the Distributor; Hemisphere does not
	// select another VXM or encode the data-flow direction.
	assign program_ready_o = !run_i && !fault_o && (!route_legal ||
		(program_control_i == PROGRAM_LOAD_WRITE ? load_ready[queue_index[2:0]] : prime_ready[queue_index[2:0]]));
	assign program_error_o = route_fault_q || (program_valid_i && program_ready_o && !route_legal) || (|queue_fault);
	assign frontend_ready_o = (&queue_ready) && !fault_o;
	assign frontend_idle_o = (&queue_idle) && !(|config_valid) && !controller_busy && execution_idle;
	assign done_o = completed_q;
	assign fault_o = route_fault_q || bundle_fault_q || (|queue_fault) || controller_fault || execution_fault;
	assign command_fire = bundle_valid && bundle_legal && command_ready && run_i && !fault_o;
	assign config_pop = command_fire ? configured : 8'b0;

	// Every queue owns SRAM, prefetch, NOP cursor and absolute dispatch checks.
	for(genvar queue = 0; queue < 8; queue++)begin : gen_queue
		wire [CONFIG_BITS-1:0] config_head;assign dispatch_config[queue]=config_head;
		lpu_vxm_local_imem_frontend #(
			.QUEUE_ID(queue),
			.IMEM_DEPTH(IMEM_DEPTH)
		) u_frontend (
			.clk_i,
			.rst_ni(local_rst_n),
			.load_valid_i(program_valid_i && program_ready_o && route_legal &&
				queue_index == queue && program_control_i == PROGRAM_LOAD_WRITE),
			.load_ready_o(load_ready[queue]),
			.load_address_i(program_address_i),
			.load_data_i(program_data_i),
			.load_strb_i(program_strb_i),
			.load_last_i(program_last_i),
			.prime_valid_i(program_valid_i && program_ready_o && route_legal &&
				queue_index == queue && program_control_i == PROGRAM_LOAD_PRIME),
			.prime_ready_o(prime_ready[queue]),
			.run_i(run_i && !fault_o),
			.schedule_cycle_i,
			.issue_valid_o(dispatch_valid[queue]),
			.issue_ready_i(dispatch_ready[queue]),
			.issue_config_o(config_head),
			.issue_cycle_o(dispatch_cycle[queue]),
			.configured_o(configured[queue]),
			.ready_o(queue_ready[queue]),
			.idle_o(queue_idle[queue]),
			.fault_o(queue_fault[queue])
		);

		// FU configuration buffering precedes execution, with no post-Scheduler
		// Timed Queue and no combinational issue bypass.
		// Capture the decoded record at the scheduler handshake. The next raw
		// head may change as soon as dispatch is accepted.
		lpu_fifo #(
			.DATA_WIDTH(CONFIG_BITS),
			.DEPTH(CONFIG_FIFO_DEPTH)
		) u_config_fifo (
			.clk_i,
			.rst_ni(local_rst_n),
			.enqueue_valid_i(dispatch_valid[queue]),
			.enqueue_ready_o(dispatch_ready[queue]),
			.enqueue_data_i(config_head),
			.dequeue_valid_o(config_valid[queue]),
			.dequeue_ready_i(config_pop[queue]),
			.dequeue_data_o({native_local[queue],native_global[queue],native_count[queue],native_phase[queue],native_immediate_valid[queue],native_immediate[queue]}),
			.level_o()
		);
	end

    // One constant-index bank per queue. Select only valid FIFO heads. Header and
    // tail muxes are separate from legality reduction; an empty FIFO may drive X.
    wire [7:0] heads = configured & config_valid;
    wire [14:0] ref_global[9];wire [31:0] ref_count[9];wire [3:0] ref_phase[9];
    wire [7:0] tail_head, incompatible;
    assign ref_global[8]='0;assign ref_count[8]='0;assign ref_phase[8]='0;
    assign bundle_global=ref_global[0];assign bundle_count=ref_count[0];assign bundle_phase=ref_phase[0];
    assign bundle_valid=(configured!=0) && (heads==configured);
    assign bundle_legal=!(|incompatible);
    for(genvar q=0;q<8;q++)begin:g_command_bank
      wire pair_mode=bundle_global[13:12]==0;
      wire quad_mode=bundle_global[13:12]==1;
      localparam logic [7:0] PAIR=8'h03<<(2*(q/2)), QUAD=8'h0f<<(4*(q/4));
      wire [7:0] group_mask=pair_mode?PAIR:quad_mode?QUAD:8'hff;
      assign ref_global[q]=heads[q]?native_global[q]:ref_global[q+1];
      assign ref_count[q]=heads[q]?native_count[q]:ref_count[q+1];
      assign tail_head[q]=heads[q] && (pair_mode?(q%2==1):quad_mode?(q%4==3):(q==7));
      assign ref_phase[q]=tail_head[q]?native_phase[q]:ref_phase[q+1];
      assign bundle_local[q*7+:7]=heads[q]?native_local[q]:7'b0;
      assign bundle_immediate[q*32+:32]=heads[q]?native_immediate[q]:32'b0;
      assign incompatible[q]=(configured[q] && (configured & group_mask)!=group_mask) ||
        (heads[q] && (native_count[q]!=bundle_count || native_global[q]!=bundle_global)) ||
        (tail_head[q] && native_phase[q]!=bundle_phase);
    end

	lpu_vxm_instruction_controller #(
		.REPEAT_COUNT_WIDTH(32),
		.SEQUENTIAL_PHASE(1'b1)
	) u_instruction_controller (
		.clk_i,
		.rst_ni(local_rst_n),
		.command_valid_i(command_fire),
		.command_ready_o(command_ready),
		.command_local_active_i(configured),
		.command_local_instruction_i(bundle_local),
		.command_global_config_i(bundle_global),
		.command_repeat_count_i(bundle_count),
		.command_repeat_interval_i(8'd1),
		.command_accumulator_enable_i(bundle_phase[2]),
		.command_output_enable_i(bundle_phase[3]),
		.command_repeat_phase_i(bundle_phase),
		.local_config_load_o(config_load),
		.local_config_ready_i(config_ready),
		.local_config_active_o(config_active),
		.local_config_instruction_o(config_local),
		.global_config_valid_o(),
		.global_config_o(config_global),
		.execute_valid_o(execute_valid),
		.execute_ready_i(execute_ready),
		.repeat_control_o(repeat_phase),
		.config_done_i(execution_idle),
		.busy_o(controller_busy),
		.done_o(controller_done),
		.fault_o(controller_fault)
	);

	// Only the controller creates Execute; a configuration load has no implicit
	// execution side effect. All four rows must drain before command retirement.
	assign busy_o=controller_busy || !execution_idle || (|config_valid);
    lpu_vxm_slice #(.TILES(TILES)) u_execution (
		.clk_i,
		.rst_ni(local_rst_n),
		.run_i(run_i && !fault_o),

        .local_issue_valid_i({8{config_load && config_ready}} & config_active),
        .local_issue_instruction_i(config_local),
        .global_issue_valid_i(config_load && config_ready),
        .global_issue_instruction_i(config_global),
        .sequential_i(1'b1),.seq_config_ready_o(config_ready),
		.seq_execute_i(execute_valid && run_i && !fault_o),
		.seq_execute_ready_o(execute_ready),
		.seq_phase_i(repeat_phase),
		.seq_immediate_valid_i(command_immediate_valid_q),
		.seq_immediate_i(command_immediate_q),
		.seq_idle_o(execution_idle),

        .lut_config_valid_i,
        .lut_config_bank_i,
        .lut_config_input_min_i,
        .lut_config_segment_width_i,
        .lut_write_valid_i,
        .lut_write_bank_i,
        .lut_write_address_i,
        .lut_write_k_i,
        .lut_write_b_i,
        .lut_write_log_i,
		.west_from_mem_valid_i,
		.west_from_mem_data_i,
		.external_east_valid_i,
		.external_east_data_i,
		.east_to_mem_valid_o,
		.east_to_mem_data_o,
		.fault_o(execution_fault),
		.conflict_o
	);

	// Capture only accepted immediates; failures require reset/reload. An empty
	// or exhausted partner queue cannot silently reuse its previous Local word.
	always_ff @(posedge clk_i or negedge local_rst_n) begin
		if(!local_rst_n)begin
			route_fault_q <= 0;
			bundle_fault_q <= 0;
			command_immediate_q <= 0;
			command_immediate_valid_q <= 0;
			completed_q <= 0;
		end
		else begin
			if(execution_fault || controller_fault)begin
				bundle_fault_q <= 1;
			end
			if(program_valid_i && program_ready_o && !route_legal)begin
				route_fault_q <= 1;
			end
			if(run_i && bundle_valid && !bundle_legal)begin
				bundle_fault_q <= 1;
			end
			if(run_i && |config_valid)begin
				for(integer queue = 0; queue < 8; queue++)begin
					if(configured[queue] && queue_idle[queue] && !config_valid[queue])begin
						bundle_fault_q <= 1;
					end
				end
			end
			if(command_fire)begin
				command_immediate_q <= bundle_immediate;
				command_immediate_valid_q <= native_immediate_valid & configured;
			end
			if(run_i && frontend_idle_o && !fault_o)begin
				completed_q <= 1;
			end
		end
	end
endmodule
