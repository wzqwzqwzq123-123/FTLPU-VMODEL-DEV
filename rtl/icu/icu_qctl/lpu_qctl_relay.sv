// Route one load packet to its local endpoint or to the next Relay's registered Transit FIFO.
module lpu_qctl_relay #(
	parameter integer HEMISPHERE_ID = 0,
	parameter integer RELAY_INDEX = 0,
	parameter bit LAST_RELAY = 1'b0,
	parameter integer QUEUE_COUNT = lpu_qctl_pkg::QCTL_QUEUE_COUNT,
	parameter integer BUFFER_DEPTH = 2,
	parameter integer QUEUE_ENTRY_LIMIT = 16,
	parameter integer GENERATION_WIDTH = 64,
	parameter integer QUEUE_ID_WIDTH = QUEUE_COUNT <= 1 ? 1 : $clog2(QUEUE_COUNT),
	parameter integer ENTRY_INDEX_WIDTH = QUEUE_ENTRY_LIMIT <= 1 ? 1 : $clog2(QUEUE_ENTRY_LIMIT),
	parameter integer ENTRY_COUNT_WIDTH = $clog2(QUEUE_ENTRY_LIMIT + 1),
	parameter integer FIFO_PTR_WIDTH = BUFFER_DEPTH <= 1 ? 1 : $clog2(BUFFER_DEPTH),
	parameter integer FIFO_LEVEL_WIDTH = $clog2(BUFFER_DEPTH + 1)
) (
	input logic clk_i,
	input logic rst_ni,
	input logic clear_i,

	// chain_packet_* receives a QCTL load packet from the manager or preceding Relay.
	// Queue identifies the global owner. Partition uses count; Record uses a Queue-relative offset and payload.
	// Generation identifies the program for both packet kinds.
	input logic chain_packet_valid_i,
	output logic chain_packet_ready_o,
	input logic chain_packet_kind_i,
	input logic [QUEUE_ID_WIDTH-1:0] chain_packet_queue_i,
	input logic [ENTRY_INDEX_WIDTH-1:0] chain_packet_offset_i,
	input logic [ENTRY_COUNT_WIDTH-1:0] chain_packet_count_i,
	input logic [GENERATION_WIDTH-1:0] chain_packet_generation_i,
	input logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] chain_packet_record_i,

	// next_packet_* forwards the same fields from the registered transit head to the next Relay.
	// Valid advertises the head; the downstream handshake advances it.
	output logic next_packet_valid_o,
	input logic next_packet_ready_i,
	output logic next_packet_kind_o,
	output logic [QUEUE_ID_WIDTH-1:0] next_packet_queue_o,
	output logic [ENTRY_INDEX_WIDTH-1:0] next_packet_offset_o,
	output logic [ENTRY_COUNT_WIDTH-1:0] next_packet_count_o,
	output logic [GENERATION_WIDTH-1:0] next_packet_generation_o,
	output logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] next_packet_record_o,

	// A target packet uses the current ingress payload. Its ready is returned by the selected endpoint.
	output logic local_packet_valid_o,
	input logic local_packet_ready_i,

	// Load drain and sticky route fault.
	output logic idle_o,
	output logic fault_o,
	output logic [3:0] fault_code_o
);
	logic fifo_kind_q [0:BUFFER_DEPTH-1];
	logic [QUEUE_ID_WIDTH-1:0] fifo_queue_q [0:BUFFER_DEPTH-1];
	logic [ENTRY_INDEX_WIDTH-1:0] fifo_offset_q [0:BUFFER_DEPTH-1];
	logic [ENTRY_COUNT_WIDTH-1:0] fifo_count_q [0:BUFFER_DEPTH-1];
	logic [GENERATION_WIDTH-1:0] fifo_generation_q [0:BUFFER_DEPTH-1];
	logic [lpu_qctl_pkg::QCTL_RECORD_WIDTH-1:0] fifo_record_q [0:BUFFER_DEPTH-1];
	logic [FIFO_PTR_WIDTH-1:0] fifo_write_ptr_q;
	logic [FIFO_PTR_WIDTH-1:0] fifo_read_ptr_q;
	logic [FIFO_LEVEL_WIDTH-1:0] fifo_level_q;

	logic route_legal_w, local_target_w, input_fire_w, forward_enqueue_w, forward_dequeue_w;
	logic [2:0] target_relay_w;
	logic fault_q;

	initial begin
		if(BUFFER_DEPTH < 1 || RELAY_INDEX < 0 ||
			RELAY_INDEX >= lpu_qctl_pkg::QCTL_RELAY_COUNT_PER_HEMISPHERE)begin
			$error("Invalid QCTL Relay buffer depth or route index");
		end
	end

	assign target_relay_w = lpu_qctl_pkg::qctl_queue_relay_index(chain_packet_queue_i);
	assign route_legal_w = lpu_qctl_pkg::qctl_queue_valid(chain_packet_queue_i) &&
		(lpu_qctl_pkg::qctl_queue_hemisphere(chain_packet_queue_i) == HEMISPHERE_ID) &&
		(target_relay_w >= RELAY_INDEX) && (!LAST_RELAY || (target_relay_w == RELAY_INDEX));
	assign local_target_w = route_legal_w && (target_relay_w == RELAY_INDEX);
	assign local_packet_valid_o = chain_packet_valid_i && local_target_w && !fault_q && !clear_i;
	assign chain_packet_ready_o = !fault_q && !clear_i &&
		(!route_legal_w || (local_target_w ? local_packet_ready_i : (fifo_level_q < BUFFER_DEPTH)));
	// A local handshake sends the ingress packet directly; an illegal one is consumed as a fault.
	assign input_fire_w = chain_packet_valid_i && chain_packet_ready_o;
	assign forward_enqueue_w = input_fire_w && route_legal_w && !local_target_w;
	assign forward_dequeue_w = next_packet_valid_o && next_packet_ready_i;

	assign next_packet_valid_o = (fifo_level_q != 0) && !fault_q && !clear_i;
	assign next_packet_kind_o = fifo_kind_q[fifo_read_ptr_q];
	assign next_packet_queue_o = fifo_queue_q[fifo_read_ptr_q];
	assign next_packet_offset_o = fifo_offset_q[fifo_read_ptr_q];
	assign next_packet_count_o = fifo_count_q[fifo_read_ptr_q];
	assign next_packet_generation_o = fifo_generation_q[fifo_read_ptr_q];
	assign next_packet_record_o = fifo_record_q[fifo_read_ptr_q];
	assign idle_o = (fifo_level_q == 0) && !chain_packet_valid_i;
	assign fault_o = fault_q;
	assign fault_code_o = fault_q ? 4'd7 : 4'd0;

	// The only payload registers in a Relay belong to the bounded Transit FIFO.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			fifo_write_ptr_q <= '0;
			fifo_read_ptr_q <= '0;
			fifo_level_q <= '0;
		end
		else if(clear_i)begin
			fifo_write_ptr_q <= '0;
			fifo_read_ptr_q <= '0;
			fifo_level_q <= '0;
		end
		else begin
			if(forward_enqueue_w)begin
				fifo_write_ptr_q <= fifo_write_ptr_q == BUFFER_DEPTH-1 ? '0 : fifo_write_ptr_q + 1'b1;
			end
			if(forward_dequeue_w)begin
				fifo_read_ptr_q <= fifo_read_ptr_q == BUFFER_DEPTH-1 ? '0 : fifo_read_ptr_q + 1'b1;
			end
			case({forward_enqueue_w, forward_dequeue_w})
				2'b10: fifo_level_q <= fifo_level_q + 1'b1;
				2'b01: fifo_level_q <= fifo_level_q - 1'b1;
				default: begin
				end
			endcase
		end
	end

	always_ff @(posedge clk_i) begin
		if(rst_ni && forward_enqueue_w)begin
			fifo_kind_q[fifo_write_ptr_q] <= chain_packet_kind_i;
			fifo_queue_q[fifo_write_ptr_q] <= chain_packet_queue_i;
			fifo_offset_q[fifo_write_ptr_q] <= chain_packet_offset_i;
			fifo_count_q[fifo_write_ptr_q] <= chain_packet_count_i;
			fifo_generation_q[fifo_write_ptr_q] <= chain_packet_generation_i;
			fifo_record_q[fifo_write_ptr_q] <= chain_packet_record_i;
		end
	end

	// Wrong Hemisphere, invalid Queue ID or an unreachable target is never forwarded.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			fault_q <= 1'b0;
		end
		else if(clear_i)begin
			fault_q <= 1'b0;
		end
		else if(input_fire_w && !route_legal_w)begin
			fault_q <= 1'b1;
		end
	end
endmodule
