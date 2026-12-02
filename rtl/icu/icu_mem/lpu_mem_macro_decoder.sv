module lpu_mem_macro_decoder #(
	// Enable only on an instruction path with a diagonal-capable consumer.
	parameter bit ENABLE_DIAGONAL_OPS = 1'b0,
	parameter bit SXM_STREAM = 1'b0,
	parameter bit SXM_ROTATE = 1'b0
) (
	input  logic        clk_i,
	input  logic        rst_ni,

	// 96-bit packed-v1 iMEM word stream. word_last_i marks the final image word.
	input  logic        word_valid_i,
	output logic        word_ready_o,
	input  logic [95:0] word_i,
	input  logic        word_last_i,

	// Decoded MEM Macro Context. All fields remain stable while ready is low.
	output logic        context_valid_o,
	input  logic        context_ready_i,
	output logic [31:0] context_instruction_o,
	output logic [31:0] context_start_cycle_o,

	// Inner loop iteration count, cycle interval and signed operand step.
	output logic [31:0] context_inner_count_o,
	output logic [31:0] context_inner_interval_o,
	output logic signed [31:0] context_inner_stride_o,

	// Outer loop iteration count, start-to-start cycle interval and signed operand step.
	output logic [31:0] context_outer_count_o,
	output logic [31:0] context_outer_interval_o,
	output logic signed [31:0] context_outer_stride_o,

	// MEM induction selects the SRAM row field and supplies its starting row.
	output logic [1:0]  context_induction_target_o,
	output logic [12:0] context_address_o,

	// Terminal status remains asserted until reset.
	output logic        done_o,
	output logic        fault_o,
	output logic [3:0]  fault_code_o
);
	localparam integer RESERVOIR_BITS = 288;
	// SXM has no initial row address and carries its operand after the template header.
	localparam logic [8:0] INITIAL_WIDTH = SXM_STREAM ? 9'd32 : 9'd45;
	localparam logic [8:0] EXTENDED_HEADER_WIDTH = SXM_STREAM ? 9'd1 : 9'd33;
	localparam logic [8:0] COMPACT_HEADER_WIDTH = SXM_STREAM ? 9'd3 : 9'd11;
	localparam logic [1:0] MEM_ADDRESS_TARGET = 2'd1;

	localparam logic [3:0] FAULT_NONE = 4'd0;
	localparam logic [3:0] FAULT_CONTROL = 4'd1;
	localparam logic [3:0] FAULT_RESERVED = 4'd2;
	localparam logic [3:0] FAULT_TRUNCATED = 4'd3;
	localparam logic [3:0] FAULT_DICTIONARY = 4'd4;
	localparam logic [3:0] FAULT_RUN_LENGTH = 4'd5;
	localparam logic [3:0] FAULT_NATIVE = 4'd6;
	localparam logic [3:0] FAULT_SCHEDULE = 4'd7;
	localparam logic [3:0] FAULT_DELTA = 4'd8;

	// 	// Top-level states own parser and Context-delivery boundaries; field phases are listed below.
	typedef enum logic [3:0] {
		// After reset, accept and validate one Queue Control Word; an empty image ends here.
		IDLE_GLOBAL,
		// For a nonempty queue, capture the Dictionary count and then its entries.
		DICT_STORE,
		// After Dictionary setup, capture the initial absolute cycle and running 13-bit MEM SRAM row address.
		INIT_GLOBAL,
		// After initialization or a previous Run, parse the singleton flag or encoded length.
		RUN_HEADER,
		// After a Run Header, capture the native template and validate its loop schedule.
		TEMPLATE,
		// After a Run's last Context is accepted, start another Run or report Queue completion.
		IDLE,
		// After a later Template or a nonfinal Context, classify the next Delta prefix.
		GET_DELTA,
		// After a legal Dictionary symbol, latch its Delta pair and advance in one cycle.
		DICT_LOOKUP,
		// After the Escape prefix, read the mode bit and its compact or wide Delta payload.
		ESCAPE,
		// After Dictionary lookup or Escape capture, validate and apply the running Delta.
		APPLY_DELTA,
		// After generating a Context, hold its registered fields until accepted.
		OUTPUT_CONTEXT,
		// After a parser error, stop normal actions and retain the registered fault until reset.
		FAULT
	} state_t;

	localparam logic DICT_PHASE_COUNT = 1'b0;
	localparam logic DICT_PHASE_ENTRY = 1'b1;
	localparam logic RUN_PHASE_FLAG = 1'b0;
	localparam logic RUN_PHASE_LENGTH = 1'b1;
	localparam logic [1:0] TEMPLATE_PHASE_HEADER = 2'd0;
	localparam logic [1:0] TEMPLATE_PHASE_PAYLOAD = 2'd1;
	localparam logic [1:0] TEMPLATE_PHASE_VALIDATE = 2'd2;
	localparam logic ESCAPE_PHASE_MODE = 1'b0;
	localparam logic ESCAPE_PHASE_PAYLOAD = 1'b1;

	state_t state_q;
	state_t state_d;

	// These registers sequence fields inside a state; they are not state_t values.
	// Dictionary: COUNT -> ENTRY unless empty. Run Header: FLAG -> LENGTH only for an explicit length.
	// Template: HEADER -> optional PAYLOAD chunks -> VALIDATE. Escape: MODE -> PAYLOAD.
	logic dict_store_phase_q;
	logic run_header_phase_q;
	logic [1:0] template_phase_q;
	logic escape_phase_q;

	// Word input and cross-word bit reservoir. Bit zero is always consumed first.
	logic [RESERVOIR_BITS-1:0] reservoir_q;
	logic [8:0] reservoir_bits_q;
	logic input_last_q;
	logic word_fire;
	// Pop the low LSB-first field only without word fire; width is the number of bits shifted and subtracted.
	logic parser_consume_bits_w;
	logic [8:0] parser_consume_width_w;

	// Queue-level configuration, Dictionary storage and first-Macro tracking.
	logic control_received_q;
	logic first_macro_pending_q;
	logic [2:0] dictionary_count_q;
	logic [2:0] dictionary_index_q;
	logic [2:0] dictionary_lookup_index_q;
	logic [31:0] dictionary_start_q [0:6];
	logic signed [31:0] dictionary_operand_q [0:6];

	// These are the only two Macro remaining counters.
	logic [23:0] queue_macro_remaining_q;
	logic [16:0] run_macro_remaining_q;

	// Reconstructed absolute Queue state.
	logic [31:0] running_start_cycle_q;
	logic [12:0] running_address_q;
	logic [31:0] pending_delta_start_q;
	logic signed [31:0] pending_delta_operand_q;
	logic delta_wide_q;

	// Current Run Template and its normalized two-level schedule.
	logic template_extended_q;
	logic [1:0] template_shape_q;
	logic [31:0] template_native_q;
	logic [209:0] template_payload_q;
	logic sxm_fifo_image_q;
	logic [7:0] sxm_operand_width_w;
	logic [193:0] template_schedule_bits_w;
	logic [31:0] decoded_native_w;
	logic [7:0] template_payload_count_q;
	logic [7:0] template_payload_target_q;
	logic [31:0] template_inner_count_q;
	logic [31:0] template_inner_interval_q;
	logic signed [31:0] template_inner_stride_q;
	logic [31:0] template_outer_count_q;
	logic [31:0] template_outer_interval_q;
	logic signed [31:0] template_outer_stride_q;
	logic [1:0] template_target_q;

	// Context holding registers are written before entering OUTPUT_CONTEXT.
	logic [31:0] context_instruction_q;
	logic [31:0] context_start_cycle_q;
	logic [31:0] context_inner_count_q;
	logic [31:0] context_inner_interval_q;
	logic signed [31:0] context_inner_stride_q;
	logic [31:0] context_outer_count_q;
	logic [31:0] context_outer_interval_q;
	logic signed [31:0] context_outer_stride_q;
	logic [1:0] context_target_q;
	logic [12:0] context_address_q;

	// Sticky Fault information.
	logic fault_q;
	logic [3:0] fault_code_q;

	// Pure decode and arithmetic results.
	logic control_reserved_illegal_w;
	logic control_legal_w;
	logic [16:0] run_length_value_w;
	logic [7:0] template_remaining_width_w;
	logic [7:0] template_chunk_width_w;
	logic [31:0] compact_native_w;
	logic [7:0] compact_payload_target_w;
	logic [31:0] decoded_inner_count_w;
	logic [31:0] decoded_inner_interval_w;
	logic signed [31:0] decoded_inner_stride_w;
	logic [31:0] decoded_outer_count_w;
	logic [31:0] decoded_outer_interval_w;
	logic signed [31:0] decoded_outer_stride_w;
	logic [1:0] decoded_target_w;
	logic [63:0] decoded_inner_span_w;
	logic decoded_native_illegal_w;
	logic decoded_schedule_illegal_w;
	logic delta_prefix_recognized_w;
	logic [2:0] delta_prefix_symbol_w;
	logic [2:0] delta_prefix_width_w;
	logic [32:0] delta_start_sum_w;
	logic signed [33:0] delta_address_sum_w;
	logic delta_illegal_w;
	logic context_fire;

	// ctrl_*_w are active-high combinational actions scoped to their named parser state.
	// Reservoir reads require a complete field for the current phase and no same-cycle refill.
	// IDLE_GLOBAL word fire marks the control beat; legal words initialize Queue count and first-Macro state.
	logic ctrl_idle_global_accept_control_w;
	// COUNT with 3 buffered bits consumes the count, initializes the write index and selects ENTRY or INIT_GLOBAL.
	logic ctrl_dict_store_capture_count_w;
	// ENTRY with 36 buffered bits consumes and writes one Delta pair; the final entry finishes Dictionary setup.
	logic ctrl_dict_store_capture_entry_w;
	// A full initial field consumes bits and loads the running absolute cycle and 13-bit MEM SRAM row address.
	logic ctrl_init_global_capture_state_w;
	// FLAG consumes one bit; zero initializes a singleton Run, one selects the LENGTH phase.
	logic ctrl_run_header_capture_flag_w;
	// LENGTH consumes 16 buffered bits when decoded length fits the Queue remainder; load the Run counter.
	logic ctrl_run_header_capture_length_w;
	// HEADER tag one with a full header captures the native template and initializes Extended payload collection.
	logic ctrl_template_capture_extended_w;
	// HEADER tag zero with a full header captures Compact fields; a zero-size payload skips to VALIDATE.
	logic ctrl_template_capture_compact_w;
	// PAYLOAD with a complete chunk consumes and appends its bits, advancing the count toward VALIDATE.
	logic ctrl_template_capture_payload_w;
	// VALIDATE with legal native instruction and schedule writes normalized loop fields and completes TEMPLATE.
	logic ctrl_template_latch_schedule_w;
	// The first validated Macro preloads the Context from initial running state and current decoded schedule.
	logic ctrl_template_load_initial_context_w;
	// Marks an accepted Delta prefix; no read-side consumer. The parser consume pair drives the actual shift.
	logic ctrl_get_delta_consume_prefix_w;
	// A recognized non-Escape symbol within Dictionary count consumes its prefix and saves the lookup index.
	logic ctrl_get_delta_capture_lookup_w;
	// Recognized symbol 7 consumes its prefix and seeds the Escape MODE phase.
	logic ctrl_get_delta_select_escape_w;
	// Asserted in DICT_LOOKUP to copy the indexed Dictionary Delta pair into pending registers.
	logic ctrl_dict_lookup_select_entry_w;
	// MODE with one buffered bit consumes the width selector, then advances to PAYLOAD.
	logic ctrl_escape_capture_mode_w;
	// PAYLOAD with all 36 or 64 bits buffered consumes the payload and captures the pending Delta pair.
	logic ctrl_escape_capture_payload_w;
	// APPLY_DELTA with legal sums writes the running cycle and 13-bit MEM SRAM row address; illegal sums leave them unchanged.
	logic ctrl_apply_delta_update_state_w;
	// The same legal sums generate the held Context using the registered Run schedule.
	logic ctrl_apply_delta_load_context_w;
	// State-only level in OUTPUT_CONTEXT; exposes the held Context until Context fire, without writing it.
	logic ctrl_output_context_valid_w;
	// IDLE with Queue Macros left selects RUN_HEADER in next-state logic; it does not consume bits.
	logic ctrl_idle_start_next_run_w;
	// Parser error requests the FAULT transition and capture of sticky fault status at the edge.
	logic ctrl_set_fault_w;
	// Combinational error selector paired with set_fault; the fault register samples it only on that request.
	logic [3:0] ctrl_fault_code_w;

	integer reservoir_bit_index;
	integer template_bit_index;
	integer dictionary_reset_index;

	// Word fire accepts the upstream beat; Context fire retires exactly one Macro from both counters.
	assign word_fire = word_valid_i && word_ready_o;
	assign context_fire = context_valid_o && context_ready_i;

	// ISA v0.4 section 3.4: normal MEM uses bit 1 as the queue enable.
	localparam bit ORDINARY_MEM = !SXM_STREAM && !ENABLE_DIAGONAL_OPS;
	logic control_enabled_w;
	assign control_enabled_w = (ENABLE_DIAGONAL_OPS && !SXM_STREAM) || word_i[1];
	assign control_reserved_illegal_w = (word_i[95:29] != '0) || (!SXM_STREAM && word_i[28]) ||
		(SXM_STREAM && SXM_ROTATE && word_i[1] && (word_i[27:4] != 0) && !word_i[28]);
	assign control_legal_w = word_i[0] && (word_i[3:2] == 2'b01) && !control_reserved_illegal_w;
	assign run_length_value_w = {1'b0, reservoir_q[15:0]} + 17'd1;
	assign template_remaining_width_w = template_payload_target_q - template_payload_count_q;
	assign template_chunk_width_w = template_remaining_width_w > 8'd64 ? 8'd64 : template_remaining_width_w;
	// Widen the cycle and signed 13-bit MEM SRAM row address sums so overflow is checked before truncating.
	assign delta_start_sum_w = {1'b0, running_start_cycle_q} + {1'b0, pending_delta_start_q};
	assign delta_address_sum_w = $signed({21'd0, running_address_q}) + $signed({{2{pending_delta_operand_q[31]}}, pending_delta_operand_q});
	assign delta_illegal_w = delta_start_sum_w[32] || (SXM_STREAM ? (pending_delta_operand_q != 0) :
		((delta_address_sum_w < 0) || (delta_address_sum_w > 34'sd8191)));

	assign context_valid_o = ctrl_output_context_valid_w;
	assign context_instruction_o = context_instruction_q;
	assign context_start_cycle_o = context_start_cycle_q;
	assign context_inner_count_o = context_inner_count_q;
	assign context_inner_interval_o = context_inner_interval_q;
	assign context_inner_stride_o = context_inner_stride_q;
	assign context_outer_count_o = context_outer_count_q;
	assign context_outer_interval_o = context_outer_interval_q;
	assign context_outer_stride_o = context_outer_stride_q;
	assign context_induction_target_o = context_target_q;
	assign context_address_o = context_address_q;
	assign done_o = ((state_q == IDLE_GLOBAL) && control_received_q && (!ORDINARY_MEM || input_last_q) && (queue_macro_remaining_q == 24'd0)) ||
		((state_q == IDLE) && (queue_macro_remaining_q == 24'd0));
	assign fault_o = fault_q;
	assign fault_code_o = fault_code_q;

	// The Control Word is accepted directly; later words feed the bounded reservoir.
	always_comb begin
		word_ready_o = 1'b0;
		if(state_q == IDLE_GLOBAL)begin
			word_ready_o = !fault_q && (!control_received_q || (ORDINARY_MEM && !input_last_q));
		end
		else if((state_q != OUTPUT_CONTEXT) && (state_q != FAULT) && !done_o && !input_last_q && (reservoir_bits_q <= 9'd192))begin
			word_ready_o = 1'b1;
		end
	end

	// Apply a reconstructed 13-bit MEM address without changing other native fields.
	function automatic logic [31:0] mem_instruction_with_address(
		input logic [31:0] native_instruction,
		input logic [12:0] address
	);
		begin
			mem_instruction_with_address = native_instruction;
			if(!SXM_STREAM)begin
				mem_instruction_with_address[30:28] = 3'd0;
				mem_instruction_with_address[27:15] = address;
			end
		end
	endfunction

	// Compact headers directly encode operation, stream, address-preserve and shape.
	always_comb begin
		compact_native_w = '0;
		compact_native_w[2:0] = reservoir_q[3] ? 3'd1 : 3'd0;
		compact_native_w[8:3] = reservoir_q[9:4];
		compact_native_w[31] = reservoir_q[3] && reservoir_q[10];
		case(reservoir_q[2:1])
			2'd0: compact_payload_target_w = 8'd0;
			2'd1: compact_payload_target_w = 8'd29;
			2'd2: compact_payload_target_w = 8'd36;
			default: compact_payload_target_w = 8'd65;
		endcase
	end

	// T/P stream Macro prefixes a 15-bit operand; full FIFO T uses a 16-bit operand
	// ending in selector 13. A private bit 15 distinguishes the two T issue operations.
	assign sxm_operand_width_w = sxm_fifo_image_q ? 8'd16 : 8'd15;
	assign template_schedule_bits_w = !SXM_STREAM ? template_payload_q[193:0] :
		(sxm_fifo_image_q ? template_payload_q[16+:194] : template_payload_q[15+:194]);
	assign decoded_native_w = !SXM_STREAM ? template_native_q :
		(sxm_fifo_image_q ? {16'd0, 1'b1, 2'b00, 1'b1, template_payload_q[11:0]} :
		 {17'd0, template_payload_q[14:0]});

	// Normalize Compact and Extended schedule payloads to the common Context shape.
	always_comb begin
		decoded_inner_count_w = 32'd1;
		decoded_inner_interval_w = 32'd1;
		decoded_inner_stride_w = 32'sd0;
		decoded_outer_count_w = 32'd1;
		decoded_outer_interval_w = 32'd1;
		decoded_outer_stride_w = 32'sd0;
		decoded_target_w = SXM_STREAM ? 2'd0 : MEM_ADDRESS_TARGET;

		if(template_extended_q)begin
			decoded_inner_count_w = template_schedule_bits_w[31:0];
			decoded_inner_interval_w = template_schedule_bits_w[63:32];
			decoded_inner_stride_w = $signed(template_schedule_bits_w[95:64]);
			decoded_outer_count_w = template_schedule_bits_w[127:96];
			decoded_outer_interval_w = template_schedule_bits_w[159:128];
			decoded_outer_stride_w = $signed(template_schedule_bits_w[191:160]);
			decoded_target_w = template_schedule_bits_w[193:192];
		end
		else begin
			case(template_shape_q)
				2'd1: begin
					decoded_inner_count_w = {21'd0, template_schedule_bits_w[10:0]} + 32'd1;
					decoded_inner_interval_w = {24'd0, template_schedule_bits_w[18:11]} + 32'd1;
					decoded_inner_stride_w = {{22{template_schedule_bits_w[28]}}, template_schedule_bits_w[28:19]};
				end
				2'd2: begin
					decoded_outer_count_w = {23'd0, template_schedule_bits_w[8:0]} + 32'd1;
					decoded_outer_interval_w = {17'd0, template_schedule_bits_w[23:9]} + 32'd1;
					decoded_outer_stride_w = {{20{template_schedule_bits_w[35]}}, template_schedule_bits_w[35:24]};
				end
				2'd3: begin
					decoded_inner_count_w = {21'd0, template_schedule_bits_w[10:0]} + 32'd1;
					decoded_inner_interval_w = {24'd0, template_schedule_bits_w[18:11]} + 32'd1;
					decoded_inner_stride_w = {{22{template_schedule_bits_w[28]}}, template_schedule_bits_w[28:19]};
					decoded_outer_count_w = {23'd0, template_schedule_bits_w[37:29]} + 32'd1;
					decoded_outer_interval_w = ({17'd0, template_schedule_bits_w[52:38]} + 32'd1) +
						(({21'd0, template_schedule_bits_w[10:0]}) * ({24'd0, template_schedule_bits_w[18:11]} + 32'd1));
					decoded_outer_stride_w = {{20{template_schedule_bits_w[64]}}, template_schedule_bits_w[64:53]};
				end
				default: begin
				end
			endcase
		end
	end

	// Extended templates carry opcodes 5/6 for DiagonalRead/Write on opted-in paths.
	// Compact templates remain READ/WRITE only. Reserved bits and the WRITE-only tap still apply.
	always_comb begin
		if(SXM_STREAM)begin
			// A two-byte-plane stream pair cannot cross either direction's boundary.
			decoded_native_illegal_w = (sxm_fifo_image_q && (template_payload_q[15:12] != 4'd13)) ||
				(!SXM_ROTATE && (decoded_native_w[14:13] != 0)) ||
				(decoded_native_w[12] && ((decoded_native_w[4:0] == 5'd31) ||
				(decoded_native_w[10:6] == 5'd31)));
		end
		else begin
			decoded_native_illegal_w = (template_native_q[30:28] != 3'd0) ||
				!((template_native_q[2:0] == 3'd0) || (template_native_q[2:0] == 3'd1) ||
				(template_native_q[2:0] == 3'd3) || (template_native_q[2:0] == 3'd4) ||
				(ENABLE_DIAGONAL_OPS && ((template_native_q[2:0] == 3'd5) ||
				(template_native_q[2:0] == 3'd6)))) ||
				(template_native_q[31] && (template_native_q[2:0] != 3'd1));
		end
	end

	// The inner span is measured in cycles from the first to the last issue of one row.
	assign decoded_inner_span_w = {32'd0, decoded_inner_count_w - 32'd1} * {32'd0, decoded_inner_interval_w};

	// Validate the normalized schedule independently of native instruction legality.
	always_comb begin
		decoded_schedule_illegal_w = (decoded_target_w != (SXM_STREAM ? 2'd0 : MEM_ADDRESS_TARGET)) ||
			(SXM_STREAM && ((decoded_inner_stride_w != 0) || (decoded_outer_stride_w != 0))) ||
			(decoded_inner_count_w == 32'd0) || (decoded_inner_interval_w == 32'd0) ||
			(decoded_outer_count_w == 32'd0) || (decoded_outer_interval_w == 32'd0) ||
			((decoded_outer_count_w > 32'd1) && ({32'd0, decoded_outer_interval_w} <= decoded_inner_span_w));
	end

	// Delta symbols use the packed-v1 LSB-first prefix tree; symbol seven is Escape.
	always_comb begin
		delta_prefix_recognized_w = 1'b0;
		delta_prefix_symbol_w = 3'd0;
		delta_prefix_width_w = 3'd0;

		if((reservoir_bits_q >= 9'd1) && !reservoir_q[0])begin
			delta_prefix_recognized_w = 1'b1;
			delta_prefix_symbol_w = 3'd0;
			delta_prefix_width_w = 3'd1;
		end
		else if((reservoir_bits_q >= 9'd2) && !reservoir_q[1])begin
			delta_prefix_recognized_w = 1'b1;
			delta_prefix_symbol_w = 3'd1;
			delta_prefix_width_w = 3'd2;
		end
		else if((reservoir_bits_q >= 9'd4) && !reservoir_q[2])begin
			delta_prefix_recognized_w = 1'b1;
			delta_prefix_symbol_w = reservoir_q[3] ? 3'd3 : 3'd2;
			delta_prefix_width_w = 3'd4;
		end
		else if((reservoir_bits_q >= 9'd5) && reservoir_q[2])begin
			delta_prefix_recognized_w = 1'b1;
			if(!reservoir_q[3])begin
				delta_prefix_symbol_w = reservoir_q[4] ? 3'd5 : 3'd4;
			end
			else begin
				delta_prefix_symbol_w = reservoir_q[4] ? 3'd7 : 3'd6;
			end
			delta_prefix_width_w = 3'd5;
		end
	end


	// Accept the global control word or advance Dictionary, initial-state and Run fields.
	always_comb begin
		ctrl_idle_global_accept_control_w = 1'b0;
		ctrl_dict_store_capture_count_w = 1'b0;
		ctrl_dict_store_capture_entry_w = 1'b0;
		ctrl_init_global_capture_state_w = 1'b0;
		ctrl_run_header_capture_flag_w = 1'b0;
		ctrl_run_header_capture_length_w = 1'b0;

		case(state_q)
			IDLE_GLOBAL: begin
				// A handshake marks the control beat; the register write also requires control_legal_w.
				ctrl_idle_global_accept_control_w = word_fire && !control_received_q;
			end
			DICT_STORE: begin
				// Select the count or one complete entry when refill is not using the Reservoir.
				if(!word_fire)begin
					if(dict_store_phase_q == DICT_PHASE_COUNT)begin
						if(reservoir_bits_q >= 9'd3)begin
							ctrl_dict_store_capture_count_w = 1'b1;
						end
					end
					else if(reservoir_bits_q >= 9'd36)begin
						ctrl_dict_store_capture_entry_w = 1'b1;
					end
				end
			end
			INIT_GLOBAL: begin
				// Initialize the absolute cycle and running MEM row address together.
				if(!word_fire && (reservoir_bits_q >= INITIAL_WIDTH))begin
					ctrl_init_global_capture_state_w = 1'b1;
				end
			end
			RUN_HEADER: begin
				// FLAG either completes a singleton or enables LENGTH; LENGTH must fit the Queue.
				if(!word_fire)begin
					if(run_header_phase_q == RUN_PHASE_FLAG)begin
						if(reservoir_bits_q >= 9'd1)begin
							ctrl_run_header_capture_flag_w = 1'b1;
						end
					end
					else if(reservoir_bits_q >= 9'd16)begin
						ctrl_run_header_capture_length_w = 1'b1;
						if({7'd0, run_length_value_w} > queue_macro_remaining_q)begin
							ctrl_run_header_capture_length_w = 1'b0;
						end
					end
				end
			end
			default: begin
			end
		endcase
	end

	// Capture a Template header or payload, then latch a validated Run schedule.
	always_comb begin
		ctrl_template_capture_extended_w = 1'b0;
		ctrl_template_capture_compact_w = 1'b0;
		ctrl_template_capture_payload_w = 1'b0;
		ctrl_template_latch_schedule_w = 1'b0;
		ctrl_template_load_initial_context_w = 1'b0;

		if((state_q == TEMPLATE) && !word_fire)begin
			case(template_phase_q)
				TEMPLATE_PHASE_HEADER: begin
					// The format tag selects which complete native header may be captured.
					if(reservoir_bits_q >= 9'd1)begin
						if(reservoir_q[0])begin
							if(reservoir_bits_q >= EXTENDED_HEADER_WIDTH)begin
								ctrl_template_capture_extended_w = 1'b1;
							end
						end
						else if(reservoir_bits_q >= COMPACT_HEADER_WIDTH)begin
							ctrl_template_capture_compact_w = 1'b1;
						end
					end
				end
				TEMPLATE_PHASE_PAYLOAD: begin
					// Append a complete chunk, up to 64 bits, to the saved payload.
					if(reservoir_bits_q >= {1'b0, template_chunk_width_w})begin
						ctrl_template_capture_payload_w = 1'b1;
					end
				end
				TEMPLATE_PHASE_VALIDATE: begin
					// The initial Context uses the decoded schedule before it is registered.
					if(decoded_native_illegal_w || decoded_schedule_illegal_w)begin
						ctrl_template_latch_schedule_w = 1'b0;
					end
					else begin
						ctrl_template_latch_schedule_w = 1'b1;
						ctrl_template_load_initial_context_w = first_macro_pending_q;
					end
				end
				default: begin
				end
			endcase
		end
	end

	// Classify the Delta source, capture its fields and apply only legal sums.
	always_comb begin
		ctrl_get_delta_consume_prefix_w = 1'b0;
		ctrl_get_delta_capture_lookup_w = 1'b0;
		ctrl_get_delta_select_escape_w = 1'b0;
		ctrl_dict_lookup_select_entry_w = 1'b0;
		ctrl_escape_capture_mode_w = 1'b0;
		ctrl_escape_capture_payload_w = 1'b0;
		ctrl_apply_delta_update_state_w = 1'b0;
		ctrl_apply_delta_load_context_w = 1'b0;

		case(state_q)
			GET_DELTA: begin
				// Symbol 7 selects Escape; other accepted symbols must select a stored entry.
				if(!word_fire && delta_prefix_recognized_w)begin
					if(delta_prefix_symbol_w == 3'd7)begin
						ctrl_get_delta_select_escape_w = 1'b1;
					end
					else if(delta_prefix_symbol_w < dictionary_count_q)begin
						ctrl_get_delta_capture_lookup_w = 1'b1;
					end
				end
				ctrl_get_delta_consume_prefix_w = ctrl_get_delta_select_escape_w || ctrl_get_delta_capture_lookup_w;
			end
			DICT_LOOKUP: begin
				// The selected entry is already in bounds; no Reservoir bits are consumed.
				ctrl_dict_lookup_select_entry_w = 1'b1;
			end
			ESCAPE: begin
				// MODE selects the width; PAYLOAD requires all compact or wide Delta bits.
				if(!word_fire)begin
					if(escape_phase_q == ESCAPE_PHASE_MODE)begin
						if(reservoir_bits_q >= 9'd1)begin
							ctrl_escape_capture_mode_w = 1'b1;
						end
					end
					else if(reservoir_bits_q >= (delta_wide_q ? 9'd64 : 9'd36))begin
						ctrl_escape_capture_payload_w = 1'b1;
					end
				end
			end
			APPLY_DELTA: begin
				// A legal sum writes both the running state and the held Context at the edge.
				if(delta_illegal_w)begin
					ctrl_apply_delta_update_state_w = 1'b0;
				end
				else begin
					ctrl_apply_delta_update_state_w = 1'b1;
					ctrl_apply_delta_load_context_w = 1'b1;
				end
			end
			default: begin
			end
		endcase
	end

	// Only successful field captures consume bits; validation and Context delivery do not shift the Reservoir.
	always_comb begin
		parser_consume_bits_w = 1'b1;
		parser_consume_width_w = '0;
		case(1'b1)
			ctrl_dict_store_capture_count_w: parser_consume_width_w = 9'd3;
			ctrl_dict_store_capture_entry_w: parser_consume_width_w = 9'd36;
			ctrl_init_global_capture_state_w: parser_consume_width_w = INITIAL_WIDTH;
			ctrl_run_header_capture_flag_w: parser_consume_width_w = 9'd1;
			ctrl_run_header_capture_length_w: parser_consume_width_w = 9'd16;
			ctrl_template_capture_extended_w: parser_consume_width_w = EXTENDED_HEADER_WIDTH;
			ctrl_template_capture_compact_w: parser_consume_width_w = COMPACT_HEADER_WIDTH;
			ctrl_template_capture_payload_w: parser_consume_width_w = {1'b0, template_chunk_width_w};
			ctrl_get_delta_select_escape_w,
			ctrl_get_delta_capture_lookup_w: parser_consume_width_w = {6'd0, delta_prefix_width_w};
			ctrl_escape_capture_mode_w: parser_consume_width_w = 9'd1;
			ctrl_escape_capture_payload_w: parser_consume_width_w = delta_wide_q ? 9'd64 : 9'd36;
			default: begin
				parser_consume_bits_w = 1'b0;
			end
		endcase
	end

	// Expose the held Context from state alone; IDLE requests another Run only if the Queue has work left.
	always_comb begin
		ctrl_output_context_valid_w = 1'b0;
		ctrl_idle_start_next_run_w = 1'b0;
		case(state_q)
			OUTPUT_CONTEXT: ctrl_output_context_valid_w = 1'b1;
			IDLE: ctrl_idle_start_next_run_w = queue_macro_remaining_q != 24'd0;
			default: begin
			end
		endcase
	end

	// Classify errors separately from legal actions. A short field faults only after the last input word.
	always_comb begin
		ctrl_fault_code_w = FAULT_NONE;
		case(state_q)
			IDLE_GLOBAL: begin
				if(ctrl_idle_global_accept_control_w && control_reserved_illegal_w)begin
					ctrl_fault_code_w = FAULT_RESERVED;
				end
				else if(ctrl_idle_global_accept_control_w && !control_legal_w)begin
					ctrl_fault_code_w = FAULT_CONTROL;
				end
			end
			DICT_STORE: begin
				if(!word_fire && input_last_q && !ctrl_dict_store_capture_count_w && !ctrl_dict_store_capture_entry_w)begin
					ctrl_fault_code_w = FAULT_TRUNCATED;
				end
			end
			INIT_GLOBAL: begin
				if(!word_fire && input_last_q && !ctrl_init_global_capture_state_w)begin
					ctrl_fault_code_w = FAULT_TRUNCATED;
				end
			end
			RUN_HEADER: begin
				if(!word_fire)begin
					if(run_header_phase_q == RUN_PHASE_FLAG)begin
						if(input_last_q && !ctrl_run_header_capture_flag_w)begin
							ctrl_fault_code_w = FAULT_TRUNCATED;
						end
					end
					else if(reservoir_bits_q >= 9'd16)begin
						if(!ctrl_run_header_capture_length_w)begin
							ctrl_fault_code_w = FAULT_RUN_LENGTH;
						end
					end
					else if(input_last_q)begin
						ctrl_fault_code_w = FAULT_TRUNCATED;
					end
				end
			end
			TEMPLATE: begin
				if(!word_fire)begin
					case(template_phase_q)
						TEMPLATE_PHASE_HEADER: begin
							if(input_last_q && !ctrl_template_capture_extended_w && !ctrl_template_capture_compact_w)begin
								ctrl_fault_code_w = FAULT_TRUNCATED;
							end
						end
						TEMPLATE_PHASE_PAYLOAD: begin
							if(input_last_q && !ctrl_template_capture_payload_w)begin
								ctrl_fault_code_w = FAULT_TRUNCATED;
							end
						end
						TEMPLATE_PHASE_VALIDATE: begin
							// Native encodings take priority over schedule faults.
							if(decoded_native_illegal_w)begin
								ctrl_fault_code_w = FAULT_NATIVE;
							end
							else if(decoded_schedule_illegal_w)begin
								ctrl_fault_code_w = FAULT_SCHEDULE;
							end
						end
						default: ctrl_fault_code_w = FAULT_CONTROL;
					endcase
				end
			end
			GET_DELTA: begin
				if(!word_fire)begin
					if(delta_prefix_recognized_w)begin
						if(!ctrl_get_delta_select_escape_w && !ctrl_get_delta_capture_lookup_w)begin
							ctrl_fault_code_w = FAULT_DICTIONARY;
						end
					end
					else if(input_last_q)begin
						ctrl_fault_code_w = FAULT_TRUNCATED;
					end
				end
			end
			ESCAPE: begin
				if(!word_fire && input_last_q && !ctrl_escape_capture_mode_w && !ctrl_escape_capture_payload_w)begin
					ctrl_fault_code_w = FAULT_TRUNCATED;
				end
			end
			APPLY_DELTA: begin
				if(delta_illegal_w)begin
					ctrl_fault_code_w = FAULT_DELTA;
				end
			end
			DICT_LOOKUP,
			OUTPUT_CONTEXT,
			IDLE,
			FAULT: begin
			end
			default: ctrl_fault_code_w = FAULT_CONTROL;
		endcase
		ctrl_set_fault_w = (ctrl_fault_code_w != FAULT_NONE);
	end

	// Hold by default. Select the next registered state after a completed action, handshake or fault.
	always_comb begin
		state_d = state_q;
		case(state_q)
			IDLE_GLOBAL: begin
				// Stay for no word or a legal zero-Macro queue; a legal nonempty queue starts Dictionary parsing.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_idle_global_accept_control_w && control_legal_w && control_enabled_w && (word_i[27:4] != 24'd0))begin
					state_d = DICT_STORE;
				end
			end

			DICT_STORE: begin
				// Zero entries or capture of the last entry completes the Dictionary; refill or a partial field holds.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_dict_store_capture_count_w && (reservoir_q[2:0] == 3'd0))begin
					state_d = INIT_GLOBAL;
				end
				else if(ctrl_dict_store_capture_entry_w && ((dictionary_index_q + 1'b1) == dictionary_count_q))begin
					state_d = INIT_GLOBAL;
				end
			end

			INIT_GLOBAL: begin
				// Advance to the first Run Header only after the initial cycle and 13-bit MEM SRAM row address are captured.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_init_global_capture_state_w)begin
					state_d = RUN_HEADER;
				end
			end

			RUN_HEADER: begin
				// Enter Template after a singleton flag or legal explicit length; flag one alone only changes the phase.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_run_header_capture_flag_w && !reservoir_q[0])begin
					state_d = TEMPLATE;
				end
				else if(ctrl_run_header_capture_length_w)begin
					state_d = TEMPLATE;
				end
			end

			TEMPLATE: begin
				// A validated first Macro enters OUTPUT_CONTEXT; later Runs need a Delta even for their first Context.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_template_latch_schedule_w)begin
					state_d = first_macro_pending_q ? OUTPUT_CONTEXT : GET_DELTA;
				end
			end

			GET_DELTA: begin
				// A legal symbol chooses DICT_LOOKUP or ESCAPE. An incomplete prefix waits unless the stream has ended.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_get_delta_select_escape_w)begin
					state_d = ESCAPE;
				end
				else if(ctrl_get_delta_capture_lookup_w)begin
					state_d = DICT_LOOKUP;
				end
			end

			DICT_LOOKUP: begin
				// The index was checked in GET_DELTA; the following cycle applies the registered pair.
				state_d = APPLY_DELTA;
			end

			ESCAPE: begin
				// The mode bit only selects PAYLOAD; enter APPLY_DELTA once the complete payload is captured.
				if(ctrl_set_fault_w)begin
					state_d = FAULT;
				end
				else if(ctrl_escape_capture_payload_w)begin
					state_d = APPLY_DELTA;
				end
			end

			APPLY_DELTA: begin
				// Advance to OUTPUT_CONTEXT on legal sums or FAULT on overflow or an illegal 13-bit MEM SRAM row address.
				state_d = ctrl_set_fault_w ? FAULT : OUTPUT_CONTEXT;
			end

			OUTPUT_CONTEXT: begin
				// On Context fire, use the pre-decrement Run remainder: more than one means another Delta, otherwise IDLE.
				if(context_fire)begin
					state_d = (run_macro_remaining_q > 17'd1) ? GET_DELTA : IDLE;
				end
			end

			IDLE: begin
				// Use the Queue remainder after the previous handshake; zero keeps the completed Queue in IDLE.
				if(ctrl_idle_start_next_run_w)begin
					state_d = RUN_HEADER;
				end
			end

			FAULT: begin
				// Remain terminal until reset returns the decoder to IDLE_GLOBAL.
				state_d = FAULT;
			end

			default: begin
				state_d = FAULT;
			end
		endcase
	end

	// Architectural FSM state register.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			state_q <= IDLE_GLOBAL;
		end
		else begin
			state_q <= state_d;
		end
	end

	// Reservoir refill and bit consumption are mutually exclusive each cycle.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			reservoir_q <= '0;
			reservoir_bits_q <= '0;
			input_last_q <= 1'b0;
		end
		else begin
			if(word_fire)begin
				if(state_q == IDLE_GLOBAL)begin
					input_last_q <= word_last_i;
				end
				else begin
					for(reservoir_bit_index = 0; reservoir_bit_index < 96; reservoir_bit_index = reservoir_bit_index + 1)begin
						reservoir_q[reservoir_bits_q + reservoir_bit_index] <= word_i[reservoir_bit_index];
					end
					reservoir_bits_q <= reservoir_bits_q + 9'd96;
					if(word_last_i)begin
						input_last_q <= 1'b1;
					end
				end
			end
			else if(parser_consume_bits_w)begin
				reservoir_q <= reservoir_q >> parser_consume_width_w;
				reservoir_bits_q <= reservoir_bits_q - parser_consume_width_w;
			end
		end
	end

	// Queue Control, the two Macro counters and first-Macro identity share the
	// Context Fire boundary so one accepted Context consumes exactly one Macro.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			control_received_q <= 1'b0;
			first_macro_pending_q <= 1'b0;
			queue_macro_remaining_q <= '0;
			sxm_fifo_image_q <= 1'b0;
			run_macro_remaining_q <= '0;
		end
		else begin
			if(ctrl_idle_global_accept_control_w && control_legal_w)begin
				control_received_q <= 1'b1;
				queue_macro_remaining_q <= control_enabled_w ? word_i[27:4] : '0;
				sxm_fifo_image_q <= SXM_STREAM && !SXM_ROTATE && !word_i[28];
				first_macro_pending_q <= control_enabled_w && (word_i[27:4] != 24'd0);
			end

			if(ctrl_run_header_capture_flag_w && !reservoir_q[0])begin
				run_macro_remaining_q <= 17'd1;
			end
			else if(ctrl_run_header_capture_length_w)begin
				run_macro_remaining_q <= run_length_value_w;
			end
			else if(context_fire)begin
				queue_macro_remaining_q <= queue_macro_remaining_q - 1'b1;
				run_macro_remaining_q <= run_macro_remaining_q - 1'b1;
				first_macro_pending_q <= 1'b0;
			end
		end
	end

	// Parser subphases only sequence fields within one architectural state.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			dict_store_phase_q <= DICT_PHASE_COUNT;
			run_header_phase_q <= RUN_PHASE_FLAG;
			template_phase_q <= TEMPLATE_PHASE_HEADER;
			escape_phase_q <= ESCAPE_PHASE_MODE;
		end
		else begin
			if(ctrl_dict_store_capture_count_w && (reservoir_q[2:0] != 3'd0))begin
				dict_store_phase_q <= DICT_PHASE_ENTRY;
			end

			if(ctrl_run_header_capture_flag_w)begin
				run_header_phase_q <= reservoir_q[0] ? RUN_PHASE_LENGTH : RUN_PHASE_FLAG;
			end
			else if(ctrl_run_header_capture_length_w)begin
				run_header_phase_q <= RUN_PHASE_FLAG;
			end

			if(ctrl_template_capture_extended_w)begin
				template_phase_q <= TEMPLATE_PHASE_PAYLOAD;
			end
			else if(ctrl_template_capture_compact_w)begin
				// A scalar SXM template has no schedule bits, but still carries its operand.
				template_phase_q <= (!SXM_STREAM && (compact_payload_target_w == 8'd0)) ?
					TEMPLATE_PHASE_VALIDATE : TEMPLATE_PHASE_PAYLOAD;
			end
			else if(ctrl_template_capture_payload_w && ((template_payload_count_q + template_chunk_width_w) == template_payload_target_q))begin
				template_phase_q <= TEMPLATE_PHASE_VALIDATE;
			end
			else if(ctrl_template_latch_schedule_w)begin
				template_phase_q <= TEMPLATE_PHASE_HEADER;
			end

			if(ctrl_get_delta_select_escape_w)begin
				escape_phase_q <= ESCAPE_PHASE_MODE;
			end
			else if(ctrl_escape_capture_mode_w)begin
				escape_phase_q <= ESCAPE_PHASE_PAYLOAD;
			end
			else if(ctrl_escape_capture_payload_w)begin
				escape_phase_q <= ESCAPE_PHASE_MODE;
			end
		end
	end

	// Dictionary entries are Queue-local and are written once before execution.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			dictionary_count_q <= '0;
			dictionary_index_q <= '0;
			dictionary_lookup_index_q <= '0;
			for(dictionary_reset_index = 0; dictionary_reset_index < 7; dictionary_reset_index = dictionary_reset_index + 1)begin
				dictionary_start_q[dictionary_reset_index] <= '0;
				dictionary_operand_q[dictionary_reset_index] <= '0;
			end
		end
		else begin
			if(ctrl_dict_store_capture_count_w)begin
				dictionary_count_q <= reservoir_q[2:0];
				dictionary_index_q <= 3'd0;
			end
			if(ctrl_dict_store_capture_entry_w)begin
				dictionary_start_q[dictionary_index_q] <= {10'd0, reservoir_q[21:0]};
				dictionary_operand_q[dictionary_index_q] <= {{18{reservoir_q[35]}}, reservoir_q[35:22]};
				if((dictionary_index_q + 1'b1) != dictionary_count_q)begin
					dictionary_index_q <= dictionary_index_q + 1'b1;
				end
			end
			if(ctrl_get_delta_capture_lookup_w)begin
				dictionary_lookup_index_q <= delta_prefix_symbol_w;
			end
		end
	end

	// Running state and pending Delta fields are independent of Run boundaries.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			running_start_cycle_q <= '0;
			running_address_q <= '0;
			pending_delta_start_q <= '0;
			pending_delta_operand_q <= '0;
			delta_wide_q <= 1'b0;
		end
		else begin
			if(ctrl_init_global_capture_state_w)begin
				running_start_cycle_q <= reservoir_q[31:0];
				running_address_q <= SXM_STREAM ? '0 : reservoir_q[44:32];
			end
			else if(ctrl_apply_delta_update_state_w)begin
				running_start_cycle_q <= delta_start_sum_w[31:0];
				running_address_q <= delta_address_sum_w[12:0];
			end

			if(ctrl_dict_lookup_select_entry_w)begin
				pending_delta_start_q <= dictionary_start_q[dictionary_lookup_index_q];
				pending_delta_operand_q <= dictionary_operand_q[dictionary_lookup_index_q];
			end
			else if(ctrl_escape_capture_payload_w)begin
				if(delta_wide_q)begin
					pending_delta_start_q <= reservoir_q[31:0];
					pending_delta_operand_q <= $signed(reservoir_q[63:32]);
				end
				else begin
					pending_delta_start_q <= {10'd0, reservoir_q[21:0]};
					pending_delta_operand_q <= {{18{reservoir_q[35]}}, reservoir_q[35:22]};
				end
			end

			if(ctrl_escape_capture_mode_w)begin
				delta_wide_q <= reservoir_q[0];
			end
		end
	end

	// Template capture and normalized schedule registers are updated once per Run.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			template_extended_q <= 1'b0;
			template_shape_q <= '0;
			template_native_q <= '0;
			template_payload_q <= '0;
			template_payload_count_q <= '0;
			template_payload_target_q <= '0;
			template_inner_count_q <= 32'd1;
			template_inner_interval_q <= 32'd1;
			template_inner_stride_q <= 32'sd0;
			template_outer_count_q <= 32'd1;
			template_outer_interval_q <= 32'd1;
			template_outer_stride_q <= 32'sd0;
			template_target_q <= MEM_ADDRESS_TARGET;
		end
		else begin
			if(ctrl_template_capture_extended_w)begin
				template_extended_q <= 1'b1;
				template_shape_q <= 2'd0;
				template_native_q <= reservoir_q[32:1];
				template_payload_q <= '0;
				template_payload_count_q <= 8'd0;
				template_payload_target_q <= 8'd194 + (SXM_STREAM ? sxm_operand_width_w : 8'd0);
			end
			else if(ctrl_template_capture_compact_w)begin
				template_extended_q <= 1'b0;
				template_shape_q <= reservoir_q[2:1];
				template_native_q <= compact_native_w;
				template_payload_q <= '0;
				template_payload_count_q <= 8'd0;
				template_payload_target_q <= compact_payload_target_w + (SXM_STREAM ? sxm_operand_width_w : 8'd0);
			end
			else if(ctrl_template_capture_payload_w)begin
				for(template_bit_index = 0; template_bit_index < 64; template_bit_index = template_bit_index + 1)begin
					if(template_bit_index[7:0] < template_chunk_width_w)begin
						template_payload_q[template_payload_count_q + template_bit_index] <= reservoir_q[template_bit_index];
					end
				end
				template_payload_count_q <= template_payload_count_q + template_chunk_width_w;
			end

			if(ctrl_template_latch_schedule_w)begin
				template_native_q <= decoded_native_w;
				template_inner_count_q <= decoded_inner_count_w;
				template_inner_interval_q <= decoded_inner_interval_w;
				template_inner_stride_q <= decoded_inner_stride_w;
				template_outer_count_q <= decoded_outer_count_w;
				template_outer_interval_q <= decoded_outer_interval_w;
				template_outer_stride_q <= decoded_outer_stride_w;
				template_target_q <= decoded_target_w;
			end
		end
	end

	// Context registers separate generation from delivery; OUTPUT_CONTEXT is the
	// only state that asserts valid, and backpressure cannot change these fields.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			context_instruction_q <= '0;
			context_start_cycle_q <= '0;
			context_inner_count_q <= '0;
			context_inner_interval_q <= '0;
			context_inner_stride_q <= '0;
			context_outer_count_q <= '0;
			context_outer_interval_q <= '0;
			context_outer_stride_q <= '0;
			context_target_q <= '0;
			context_address_q <= '0;
		end
		else begin
			if(ctrl_template_load_initial_context_w)begin
				context_instruction_q <= mem_instruction_with_address(decoded_native_w, running_address_q);
				context_start_cycle_q <= running_start_cycle_q;
				context_inner_count_q <= decoded_inner_count_w;
				context_inner_interval_q <= decoded_inner_interval_w;
				context_inner_stride_q <= decoded_inner_stride_w;
				context_outer_count_q <= decoded_outer_count_w;
				context_outer_interval_q <= decoded_outer_interval_w;
				context_outer_stride_q <= decoded_outer_stride_w;
				context_target_q <= decoded_target_w;
				context_address_q <= running_address_q;
			end
			else if(ctrl_apply_delta_load_context_w)begin
				context_instruction_q <= mem_instruction_with_address(template_native_q, delta_address_sum_w[12:0]);
				context_start_cycle_q <= delta_start_sum_w[31:0];
				context_inner_count_q <= template_inner_count_q;
				context_inner_interval_q <= template_inner_interval_q;
				context_inner_stride_q <= template_inner_stride_q;
				context_outer_count_q <= template_outer_count_q;
				context_outer_interval_q <= template_outer_interval_q;
				context_outer_stride_q <= template_outer_stride_q;
				context_target_q <= template_target_q;
				context_address_q <= delta_address_sum_w[12:0];
			end
		end
	end

	// Fault code is captured at the failing state and remains sticky until reset.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			fault_q <= 1'b0;
			fault_code_q <= FAULT_NONE;
		end
		else if(ctrl_set_fault_w)begin
			fault_q <= 1'b1;
			fault_code_q <= ctrl_fault_code_w;
		end
	end
endmodule
