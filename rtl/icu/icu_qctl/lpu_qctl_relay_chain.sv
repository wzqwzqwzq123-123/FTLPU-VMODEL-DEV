// One Hemisphere QCTL Relay chain. Its seven stages mirror Program Distribution
// and terminate all Queue traffic locally before RUN begins.
module lpu_qctl_relay_chain #(
	parameter integer HEMISPHERE_ID = 0,
	parameter integer RELAY_COUNT = 7,
	parameter integer QUEUE_COUNT = lpu_qctl_pkg::QCTL_QUEUE_COUNT,
	parameter integer BUFFER_DEPTH = 2,
	parameter integer QUEUE_ENTRY_LIMIT = 16,
	parameter integer GENERATION_WIDTH = 64,
	parameter integer QUEUE_ID_WIDTH = QUEUE_COUNT <= 1 ? 1 : $clog2(QUEUE_COUNT),
	parameter integer ENTRY_INDEX_WIDTH = QUEUE_ENTRY_LIMIT <= 1 ? 1 : $clog2(QUEUE_ENTRY_LIMIT),
	parameter integer ENTRY_COUNT_WIDTH = $clog2(QUEUE_ENTRY_LIMIT + 1)
) (
	input logic clk_i,
	input logic rst_ni,
	input logic clear_i,

	// Load packet ingress for this Hemisphere. Queue selects the regional owner.
	input logic packet_valid_i,
	output logic packet_ready_o,
	input logic packet_kind_i,
	input logic [QUEUE_ID_WIDTH-1:0] packet_queue_i,
	input logic [ENTRY_INDEX_WIDTH-1:0] packet_offset_i,
	input logic [ENTRY_COUNT_WIDTH-1:0] packet_count_i,
	input logic [GENERATION_WIDTH-1:0] packet_generation_i,
	input logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] packet_record_i,

	// One destination-indexed ready and exclusive Partition/Record valid pair per Queue.
	input logic [QUEUE_COUNT-1:0] load_ready_i,
	output logic [QUEUE_COUNT-1:0] configure_valid_o,
	output logic [QUEUE_COUNT*ENTRY_COUNT_WIDTH-1:0] configure_count_o,
	output logic [QUEUE_COUNT*GENERATION_WIDTH-1:0] load_generation_o,
	output logic [QUEUE_COUNT-1:0] load_record_valid_o,
	output logic [QUEUE_COUNT*ENTRY_INDEX_WIDTH-1:0] load_offset_o,
	output logic [QUEUE_COUNT*lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] load_record_o,

	// Transit drain and first route fault.
	output logic idle_o,
	output logic fault_o,
	output logic [3:0] fault_code_o
);
	logic [RELAY_COUNT-1:0] relay_input_valid;
	logic [RELAY_COUNT-1:0] relay_input_ready;
	logic [RELAY_COUNT-1:0] relay_input_kind;
	logic [RELAY_COUNT*QUEUE_ID_WIDTH-1:0] relay_input_queue;
	logic [RELAY_COUNT*ENTRY_INDEX_WIDTH-1:0] relay_input_offset;
	logic [RELAY_COUNT*ENTRY_COUNT_WIDTH-1:0] relay_input_count;
	logic [RELAY_COUNT*GENERATION_WIDTH-1:0] relay_input_generation;
	logic [RELAY_COUNT*lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] relay_input_record;

	logic [RELAY_COUNT-1:0] relay_output_valid;
	logic [RELAY_COUNT-1:0] relay_output_ready;
	logic [RELAY_COUNT-1:0] relay_output_kind;
	logic [RELAY_COUNT*QUEUE_ID_WIDTH-1:0] relay_output_queue;
	logic [RELAY_COUNT*ENTRY_INDEX_WIDTH-1:0] relay_output_offset;
	logic [RELAY_COUNT*ENTRY_COUNT_WIDTH-1:0] relay_output_count;
	logic [RELAY_COUNT*GENERATION_WIDTH-1:0] relay_output_generation;
	logic [RELAY_COUNT*lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] relay_output_record;

	logic [RELAY_COUNT-1:0] relay_local_valid;
	logic [RELAY_COUNT-1:0] relay_local_ready;
	logic [RELAY_COUNT-1:0] relay_idle;
	logic [RELAY_COUNT-1:0] relay_fault;
	logic [RELAY_COUNT*4-1:0] relay_fault_code;
	assign relay_input_valid[0] = packet_valid_i;
	assign packet_ready_o = relay_input_ready[0];
	assign relay_input_kind[0] = packet_kind_i;
	assign relay_input_queue[0+:QUEUE_ID_WIDTH] = packet_queue_i;
	assign relay_input_offset[0+:ENTRY_INDEX_WIDTH] = packet_offset_i;
	assign relay_input_count[0+:ENTRY_COUNT_WIDTH] = packet_count_i;
	assign relay_input_generation[0+:GENERATION_WIDTH] = packet_generation_i;
	assign relay_input_record[0+:lpu_qctl_pkg::QCTL_RECORD_WIDTH] = packet_record_i;
	assign relay_output_ready[RELAY_COUNT-1] = 1'b1;
	assign idle_o = (&relay_idle) && !packet_valid_i;
	assign fault_o = |relay_fault;

	// Preserve the first physical Relay fault code in chain order.
	always_comb begin
		fault_code_o = 4'd0;
		for(integer relay_index = 0; relay_index < RELAY_COUNT; relay_index++)begin
			if((fault_code_o == 0) && relay_fault[relay_index])begin
				fault_code_o = relay_fault_code[relay_index*4+:4];
			end
		end
	end

	// The owner index is static; a Relay can deliver to at most one queue each cycle.
	for(genvar queue = 0; queue < QUEUE_COUNT; queue++)begin : gen_queue_port
		localparam logic [QUEUE_ID_WIDTH-1:0] QUEUE_ID = QUEUE_ID_WIDTH'(queue);
		localparam integer OWNER = lpu_qctl_pkg::qctl_queue_relay_index(QUEUE_ID);
		if(lpu_qctl_pkg::qctl_queue_hemisphere(QUEUE_ID) == HEMISPHERE_ID &&
			OWNER < RELAY_COUNT)begin : gen_owned
			logic selected_w;
			assign selected_w = relay_local_valid[OWNER] &&
				(relay_input_queue[OWNER*QUEUE_ID_WIDTH+:QUEUE_ID_WIDTH] == QUEUE_ID);
			assign configure_valid_o[queue] = selected_w &&
				(relay_input_kind[OWNER] == lpu_qctl_pkg::QCTL_RELAY_PARTITION);
			assign load_record_valid_o[queue] = selected_w &&
				(relay_input_kind[OWNER] == lpu_qctl_pkg::QCTL_RELAY_RECORD);
			assign configure_count_o[queue*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH] =
				relay_input_count[OWNER*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH];
			assign load_generation_o[queue*GENERATION_WIDTH+:GENERATION_WIDTH] =
				relay_input_generation[OWNER*GENERATION_WIDTH+:GENERATION_WIDTH];
			assign load_offset_o[queue*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH] =
				relay_input_offset[OWNER*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH];
			assign load_record_o[queue*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH] =
				relay_input_record[OWNER*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH];
		end
		else begin : gen_unowned
			assign configure_valid_o[queue] = 1'b0;
			assign load_record_valid_o[queue] = 1'b0;
			assign configure_count_o[queue*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH] = '0;
			assign load_generation_o[queue*GENERATION_WIDTH+:GENERATION_WIDTH] = '0;
			assign load_offset_o[queue*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH] = '0;
			assign load_record_o[queue*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH] = '0;
		end
	end

	// Instantiate the same ordered seven-stage physical topology as Program Distribution.
	generate
		for(genvar relay_gen = 0; relay_gen < RELAY_COUNT; relay_gen++)begin : gen_relay
			if(relay_gen > 0)begin : gen_chain_link
				assign relay_input_valid[relay_gen] = relay_output_valid[relay_gen-1];
				assign relay_output_ready[relay_gen-1] = relay_input_ready[relay_gen];
				assign relay_input_kind[relay_gen] = relay_output_kind[relay_gen-1];
				assign relay_input_queue[relay_gen*QUEUE_ID_WIDTH+:QUEUE_ID_WIDTH] =
					relay_output_queue[(relay_gen-1)*QUEUE_ID_WIDTH+:QUEUE_ID_WIDTH];
				assign relay_input_offset[relay_gen*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH] =
					relay_output_offset[(relay_gen-1)*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH];
				assign relay_input_count[relay_gen*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH] =
					relay_output_count[(relay_gen-1)*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH];
				assign relay_input_generation[relay_gen*GENERATION_WIDTH+:GENERATION_WIDTH] =
					relay_output_generation[(relay_gen-1)*GENERATION_WIDTH+:GENERATION_WIDTH];
				assign relay_input_record[
					relay_gen*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH] =
					relay_output_record[(relay_gen-1)*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:
					 lpu_qctl_pkg::QCTL_RECORD_WIDTH];
			end

			wire [QUEUE_ID_WIDTH-1:0] destination = relay_input_queue[relay_gen*QUEUE_ID_WIDTH+:QUEUE_ID_WIDTH];
			// The route check in the Relay rejects out-of-range destinations before delivery.
			assign relay_local_ready[relay_gen] = (destination < QUEUE_COUNT) && load_ready_i[destination];

			lpu_qctl_relay #(
				.HEMISPHERE_ID(HEMISPHERE_ID), .RELAY_INDEX(relay_gen),
				.LAST_RELAY(relay_gen == RELAY_COUNT - 1),
				.QUEUE_COUNT(QUEUE_COUNT),
				.BUFFER_DEPTH(BUFFER_DEPTH),
				.QUEUE_ENTRY_LIMIT(QUEUE_ENTRY_LIMIT), .GENERATION_WIDTH(GENERATION_WIDTH)
			) u_relay (
				.clk_i, .rst_ni, .clear_i,
				.chain_packet_valid_i(relay_input_valid[relay_gen]),
				.chain_packet_ready_o(relay_input_ready[relay_gen]),
				.chain_packet_kind_i(relay_input_kind[relay_gen]),
				.chain_packet_queue_i(relay_input_queue[relay_gen*QUEUE_ID_WIDTH+:QUEUE_ID_WIDTH]),
				.chain_packet_offset_i(relay_input_offset[
					relay_gen*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH]),
				.chain_packet_count_i(relay_input_count[
					relay_gen*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH]),
				.chain_packet_generation_i(relay_input_generation[
					relay_gen*GENERATION_WIDTH+:GENERATION_WIDTH]),
				.chain_packet_record_i(relay_input_record[
					relay_gen*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH]),
				.next_packet_valid_o(relay_output_valid[relay_gen]),
				.next_packet_ready_i(relay_output_ready[relay_gen]),
				.next_packet_kind_o(relay_output_kind[relay_gen]),
				.next_packet_queue_o(relay_output_queue[relay_gen*QUEUE_ID_WIDTH+:QUEUE_ID_WIDTH]),
				.next_packet_offset_o(relay_output_offset[
					relay_gen*ENTRY_INDEX_WIDTH+:ENTRY_INDEX_WIDTH]),
				.next_packet_count_o(relay_output_count[
					relay_gen*ENTRY_COUNT_WIDTH+:ENTRY_COUNT_WIDTH]),
				.next_packet_generation_o(relay_output_generation[
					relay_gen*GENERATION_WIDTH+:GENERATION_WIDTH]),
				.next_packet_record_o(relay_output_record[
					relay_gen*lpu_qctl_pkg::QCTL_RECORD_WIDTH+:lpu_qctl_pkg::QCTL_RECORD_WIDTH]),
				.local_packet_valid_o(relay_local_valid[relay_gen]),
				.local_packet_ready_i(relay_local_ready[relay_gen]),
				.idle_o(relay_idle[relay_gen]), .fault_o(relay_fault[relay_gen]),
				.fault_code_o(relay_fault_code[relay_gen*4+:4])
			);
		end
	endgenerate

endmodule
