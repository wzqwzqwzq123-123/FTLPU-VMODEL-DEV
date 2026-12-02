module lpu_vxm_tile_execution #(
	// Number of physical ALU positions, not pipeline latency; each position has LANES parallel vector elements.
	parameter integer STAGES = lpu_pkg::VXM_ALU_COUNT,
	parameter integer LANES = lpu_pkg::LANES_PER_TILE,
	parameter integer CONTAINER_WIDTH = 32,
	parameter integer LUT_BANK_COUNT = 3,
	parameter integer LUT_ENTRY_COUNT = 64,
	parameter integer LUT_BANK_WIDTH = LUT_BANK_COUNT <= 1 ? 1 : $clog2(LUT_BANK_COUNT),
	parameter integer LUT_ADDRESS_WIDTH = LUT_ENTRY_COUNT <= 1 ? 1 : $clog2(LUT_ENTRY_COUNT),
	parameter integer LUT_STAGE_WIDTH = STAGES <= 1 ? 1 : $clog2(STAGES),
	parameter integer EXTERNAL_LUT = 0
) (
	input logic clk_i,
	input logic rst_ni,

	input logic local_config_load_i,
	output logic local_config_ready_o,
	// Enable bitmap for the eight logical Local instructions, mirrored into physical positions q and q+8.
	input logic [lpu_pkg::VXM_LOCAL_QUEUE_COUNT-1:0] local_config_active_i,
	input logic [lpu_pkg::VXM_LOCAL_QUEUE_COUNT* lpu_pkg::VXM_LOCAL_MAX_INSTRUCTION_WIDTH-1:0] local_config_instruction_i,
	// Execute is repeated while the resident local configuration stays fixed.
	// The final bit is opaque metadata until it returns as config_done.
	input logic execute_valid_i,
	output logic execute_ready_o,
	// Per-Execute flags {output_enable,accumulator_enable,first_iteration,last_iteration}; not a numeric repeat count.
	input logic [lpu_pkg::VXM_REPEAT_CONTROL_WIDTH-1:0] repeat_control_i,
	output logic config_done_o,
	input logic global_config_valid_i,
	input logic [lpu_pkg::VXM_GLOBAL_CONFIG_WIDTH-1:0] global_config_i,

	input logic [lpu_pkg::STREAMS_PER_DIRECTION-1:0] stream_valid_i,
	input logic [lpu_pkg::STREAMS_PER_DIRECTION*LANES*8-1:0] stream_data_i,
	output logic [lpu_pkg::STREAMS_PER_DIRECTION-1:0] stream_consumed_o,
	input logic [lpu_pkg::VXM_LOCAL_QUEUE_COUNT-1:0] immediate_valid_i,
	input logic [lpu_pkg::VXM_LOCAL_QUEUE_COUNT*CONTAINER_WIDTH-1:0] immediate_data_i,

	// Function 0/1/2 selects EXP/RECIP/RSQRT; optional function 3 is Log.
	// Standalone mode owns the LUT set; EXTERNAL_LUT selects the Slice's private per-Tile function/Lane SRAMs.
	input logic lut_config_valid_i,
	input logic [LUT_BANK_WIDTH-1:0] lut_config_bank_i,
	input logic [15:0] lut_config_input_min_i,
	input logic [15:0] lut_config_segment_width_i,
	input logic lut_write_valid_i,
	input logic [LUT_BANK_WIDTH-1:0] lut_write_bank_i,
	input logic [LUT_ADDRESS_WIDTH-1:0] lut_write_address_i,
	input logic [15:0] lut_write_k_i,
	input logic [15:0] lut_write_b_i,
	input logic [49:0] lut_write_log_i,

	input logic [LUT_BANK_COUNT-1:0] lut_shared_configured_i,
	input logic [LUT_BANK_COUNT*16-1:0] lut_shared_input_min_i,
	input logic [LUT_BANK_COUNT*16-1:0] lut_shared_segment_width_i,
	output logic [LUT_BANK_COUNT*LANES-1:0] lut_lane_request_valid_o,
	output logic [LUT_BANK_COUNT*LANES*LUT_ADDRESS_WIDTH-1:0] lut_lane_request_address_o,
	// Physical requesting ALU id per {function,Lane} port, returned as response metadata; not an extra address axis.
	output logic [LUT_BANK_COUNT*LANES*LUT_STAGE_WIDTH-1:0] lut_lane_request_stage_o,
	input logic [LUT_BANK_COUNT*LANES-1:0] lut_lane_response_valid_i,
	input logic [LUT_BANK_COUNT*LANES*LUT_STAGE_WIDTH-1:0] lut_lane_response_stage_i,
	input logic [LUT_BANK_COUNT*LANES*16-1:0] lut_lane_response_k_i,
	input logic [LUT_BANK_COUNT*LANES*16-1:0] lut_lane_response_b_i,
	input logic [LUT_BANK_COUNT*LANES*50-1:0] lut_lane_response_log_i,

	// Every physical two-ALU block owns one fixed pair of byte streams for its
	// result. FP16/BF16 use one beat; FP32 uses low-16 then high-16 beats.
	input logic [lpu_pkg::STREAMS_PER_DIRECTION-1:0] output_ready_i,
	output logic [lpu_pkg::STREAMS_PER_DIRECTION-1:0] output_valid_o,
	output logic [lpu_pkg::STREAMS_PER_DIRECTION*LANES*8-1:0] output_data_o,

	// Raw results remain visible for debug. Only decoded chain tails assert
	// tail_valid; architected output traffic uses output_valid/output_data.
	output logic [STAGES*LANES-1:0] tail_valid_o,
	output logic [STAGES*LANES*CONTAINER_WIDTH-1:0] tail_value_o,
	output logic [STAGES*LANES*CONTAINER_WIDTH-1:0] tail_original_o,
	output logic [STAGES*LANES*CONTAINER_WIDTH-1:0] tail_auxiliary_o,
	output logic [STAGES*LANES-1:0] accumulator_state_valid_o,
	output logic [STAGES*LANES*CONTAINER_WIDTH-1:0] accumulator_state_data_o,
	output logic [STAGES*LANES-1:0] feedback_state_valid_o,
	output logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_state_value_o,
	output logic [STAGES-1:0] instruction_pending_o,
	output logic idle_o,
	output logic fault_o
);
	import lpu_pkg::*;

	// A block is two adjacent physical ALUs; its four input byte streams carry independent LHS/RHS pairs.
	localparam integer STREAM_BLOCKS = STAGES / 2;
	// Comment-only views below use physical ALU s and Lane l; LaneResult[s][l].value names lane_result_value's element.
	// Stream[st][l]=stream_data_i's byte; Lhs[b][l]/Rhs[b][l] view lhs_input_data_q/rhs_input_data_q by two-ALU block b.

	vxm_global_config_t active_config;
	vxm_global_config_t incoming_config;
	// Resident Global/Local configuration has been captured; it stays loaded across multiple Execute tokens.
	logic config_loaded_q;
	logic [VXM_GLOBAL_CONFIG_WIDTH-1:0] global_config_q;
	logic [STAGES-1:0] active_stage_q;
	// Per physical ALU, an accepted Execute is waiting to enter its Lane datapaths; not a configuration FIFO level.
	logic [STAGES-1:0] pending_valid_q;
	logic [STAGES*VXM_LOCAL_MAX_INSTRUCTION_WIDTH-1:0] pending_instruction_q;
	logic [STAGES*VXM_REPEAT_CONTROL_WIDTH-1:0] pending_repeat_q;
	logic [STAGES*VXM_REPEAT_CONTROL_WIDTH-1:0] inflight_repeat_q;
	logic [STAGES-1:0] inflight_accumulator_write_q;
	logic pending_end_marker_q;
	logic [STAGES*LANES-1:0] input_token_valid_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] input_token_value_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] input_token_original_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] input_token_auxiliary_q;
	// Exactly one physical sideband route is live: lane 0 of one selected
	// chain. Other lanes remain data-lockstep and do not duplicate the marker.
	logic [STAGES-1:0] input_token_end_marker_q;
	logic [STAGES*LANES-1:0] accumulator_valid_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] accumulator_data_q;
	logic [STAGES*LANES-1:0] feedback_valid_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_value_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_original_q;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_auxiliary_q;
	// A completed vector result remains in this two-ALU block's output buffer until every required byte beat transfers.
	logic [STREAM_BLOCKS-1:0] output_pending_q;
	// Per output block, phase 0 emits bits [15:0]; phase 1 emits [31:16] only for FP32.
	logic [STREAM_BLOCKS-1:0] output_phase_q;
	logic [STREAM_BLOCKS-1:0] output_fp32_q;
	logic [STREAM_BLOCKS*LANES*CONTAINER_WIDTH-1:0] output_value_q;
	// Per input block/operand, phase 1 means a low half is held and the next accepted beat supplies bits [31:16].
	logic [STREAM_BLOCKS-1:0] lhs_input_phase_q;
	logic [STREAM_BLOCKS-1:0] rhs_input_phase_q;
	// "ready" here means one complete input operand is resident; these flags are storage state, not upstream ready ports.
	logic [STREAM_BLOCKS-1:0] lhs_input_ready_q;
	logic [STREAM_BLOCKS-1:0] rhs_input_ready_q;
	logic [STREAM_BLOCKS*LANES*CONTAINER_WIDTH-1:0] lhs_input_data_q;
	logic [STREAM_BLOCKS*LANES*CONTAINER_WIDTH-1:0] rhs_input_data_q;
	// Capture pulses consume the fixed byte-stream pair only when both bytes are valid and the operand slot is free.
	logic [STREAM_BLOCKS-1:0] lhs_input_capture;
	logic [STREAM_BLOCKS-1:0] rhs_input_capture;

	logic [STAGES*LANES-1:0] feedback_to_stage_valid;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_to_stage_value;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_to_stage_original;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] feedback_to_stage_auxiliary;
	logic [STAGES*LANES-1:0] accumulator_to_stage_valid;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] accumulator_to_stage_data;

	logic [STAGES*LANES-1:0] lut_request_valid;
	logic [STAGES*LANES*LUT_BANK_WIDTH-1:0] lut_request_bank;
	logic [STAGES*LANES*LUT_ADDRESS_WIDTH-1:0] lut_request_address;
	logic [STAGES*LANES-1:0] lut_response_valid;
	logic [STAGES*LANES*16-1:0] lut_response_k;
	logic [STAGES*LANES*16-1:0] lut_response_b;
	logic [STAGES*LANES*50-1:0] lut_response_log;
	logic [LUT_BANK_COUNT*LANES*50-1:0] selected_lut_response_log;
	logic [LUT_BANK_COUNT-1:0] lut_configured;
	logic [LUT_BANK_COUNT*16-1:0] lut_input_min;
	logic [LUT_BANK_COUNT*16-1:0] lut_segment_width;
	logic lut_storage_fault;
	logic lut_lane_protocol_fault;
	logic [LUT_BANK_COUNT*LANES-1:0] selected_lut_response_valid;
	logic [LUT_BANK_COUNT*LANES*LUT_STAGE_WIDTH-1:0] selected_lut_response_stage;
	logic [LUT_BANK_COUNT*LANES*16-1:0] selected_lut_response_k;
	logic [LUT_BANK_COUNT*LANES*16-1:0] selected_lut_response_b;
	logic internal_lut_collision;

	logic [STAGES*LANES-1:0] lane_input_ready;
	logic [STAGES*LANES-1:0] lane_request_accepted;
	logic [STAGES*LANES-1:0] lane_result_valid;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] lane_result_value;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] lane_result_original;
	logic [STAGES*LANES*CONTAINER_WIDTH-1:0] lane_result_auxiliary;
	logic [STAGES*LANES-1:0] lane_result_end_marker;
	logic [STAGES*LANES-1:0] lane_fault;
	logic [STAGES*LANES-1:0] lane_chain_head;
	logic [STAGES*LANES-1:0] lane_chain_tail;
	logic [STAGES-1:0] stage_chain_head;
	logic [STAGES-1:0] stage_chain_tail;
	// A pending physical Stage advances only when every Lane accepts its request in the same cycle.
	logic [STAGES-1:0] stage_accept;
	// Same-cycle Lane-result reductions: any flags partial arrival, all permits vector-state advancement.
	logic [STAGES-1:0] stage_result_any;
	logic [STAGES-1:0] stage_result_all;
	// Lane zero carries the unique end marker; config_done requires all Lanes at the selected tail to complete.
	logic [STAGES-1:0] stage_result_end_marker;
	// Accumulator updates suppress downstream emission until the final Repeat iteration; other results always emit.
	logic [STAGES-1:0] stage_emit;
	// Highest active physical chain tail and its matching head; -1 means no active completion route exists.
	integer completion_tail_stage;
	integer completion_head_stage;

	// Interpret the incoming Global configuration fields for the next resident-configuration load.
	always_comb begin
		incoming_config = vxm_global_config_t'(global_config_i);
	end

	function automatic logic chain_head_for(input integer physical_stage, input logic [1:0] chain_length);
		case (chain_length)
			VXM_CHAIN_LENGTH_2: chain_head_for = ((physical_stage % 2) == 0);
			VXM_CHAIN_LENGTH_4: chain_head_for = ((physical_stage % 4) == 0);
			VXM_CHAIN_LENGTH_8: chain_head_for = ((physical_stage % 8) == 0);
			default: chain_head_for = 1'b0;
		endcase
	endfunction

	function automatic logic chain_tail_for(input integer physical_stage, input logic [1:0] chain_length);
		case (chain_length)
			VXM_CHAIN_LENGTH_2: chain_tail_for = ((physical_stage % 2) == 1);
			VXM_CHAIN_LENGTH_4: chain_tail_for = ((physical_stage % 4) == 3);
			VXM_CHAIN_LENGTH_8: chain_tail_for = ((physical_stage % 8) == 7);
			default: chain_tail_for = 1'b0;
		endcase
	endfunction

	function automatic logic accumulator_write_for(input integer physical_stage, 
		input logic [VXM_LOCAL_MAX_INSTRUCTION_WIDTH-1:0] instruction, 
		input logic [VXM_REPEAT_CONTROL_WIDTH-1:0] repeat_word);
		begin
			accumulator_write_for = repeat_word[VXM_REPEAT_ACCUMULATOR_BIT] && 
				(((physical_stage % 4) == 1) || ((physical_stage % 4) == 3)) && 
				((instruction[2:0] == VXM_LOCAL_ADD) || (instruction[2:0] == VXM_LOCAL_MAX)) && 
				(instruction[4:3] == 2'b11);
		end
	endfunction

	function automatic logic feedback_slot_consumed(input integer tail_stage, input logic [1:0] chain_length);
		integer head_stage;
		begin
			case (chain_length)
				VXM_CHAIN_LENGTH_2: head_stage = tail_stage - 1;
				VXM_CHAIN_LENGTH_4: head_stage = tail_stage - 3;
				VXM_CHAIN_LENGTH_8: head_stage = tail_stage - 7;
				default: head_stage = -1;
			endcase
			feedback_slot_consumed = 1'b0;
			if(head_stage >= 0)begin
				feedback_slot_consumed = stage_accept[head_stage] && (pending_instruction_q[head_stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+3+:2] == 2'b10);
			end
		end
	endfunction

	// Derive resident-chain completion/readiness, serialize pending outputs, and route per-stage accumulator/feedback operands.
	always_comb begin
		// Physical tail Stage supplying a head's Feedback operands, or -1 for a non-head/illegal chain length.
		integer feedback_source_stage;
		active_config = vxm_global_config_t'(global_config_q);
		completion_tail_stage = -1;
		completion_head_stage = -1;
		// find_tail scans physical ALU Stages [0,STAGES-1]; the highest active chain tail owns the single completion marker.
		for (integer find_tail = 0; find_tail < STAGES; find_tail++)begin
			if(active_stage_q[find_tail] && chain_tail_for(find_tail, active_config.chain_length))begin
				completion_tail_stage = find_tail;
			end
		end
		if(completion_tail_stage >= 0)begin
			case (active_config.chain_length)
				VXM_CHAIN_LENGTH_2: completion_head_stage = completion_tail_stage - 1;
				VXM_CHAIN_LENGTH_4: completion_head_stage = completion_tail_stage - 3;
				VXM_CHAIN_LENGTH_8: completion_head_stage = completion_tail_stage - 7;
				default: completion_head_stage = -1;
			endcase
		end
		instruction_pending_o = pending_valid_q;
		execute_ready_o = config_loaded_q && !(|pending_valid_q) && (completion_head_stage >= 0) && !local_config_load_i;
		config_done_o = 1'b0;
		output_valid_o = '0;
		output_data_o = '0;
		// Out=output_data_o as bytes [Stream][Lane]; OutputBuffer=output_value_q as 32-bit elements [two-ALU block][Lane].
		// While a block is pending: Out[2*b+j][l]=OutputBuffer[b][l][16*p+8*j +: 8], j=[0,1].
		// p=output_phase_q[b] for FP32 and 0 for FP16/BF16; p advances only after both output Streams accept the beat.
		for (integer output_block = 0; output_block < STREAM_BLOCKS; output_block++)begin
			if(output_pending_q[output_block])begin
				output_valid_o[output_block*2] = 1'b1;
				output_valid_o[output_block*2+1] = 1'b1;
				// output_lane=l selects the same vector element on both bytes j; output_block=b is the physical two-ALU block.
				for (integer output_lane = 0; output_lane < LANES; output_lane++)begin
					if(output_fp32_q[output_block] && output_phase_q[output_block])begin
						output_data_o[((output_block*2)*LANES+output_lane)*8+:8] = output_value_q[(output_block*LANES+output_lane)*CONTAINER_WIDTH+16+:8];
						output_data_o[((output_block*2+1)*LANES+output_lane)*8+:8] = output_value_q[(output_block*LANES+output_lane)*CONTAINER_WIDTH+24+:8];
					end
					else begin
						output_data_o[((output_block*2)*LANES+output_lane)*8+:8] = output_value_q[(output_block*LANES+output_lane)*CONTAINER_WIDTH+:8];
						output_data_o[((output_block*2+1)*LANES+output_lane)*8+:8] = output_value_q[(output_block*LANES+output_lane)*CONTAINER_WIDTH+8+:8];
					end
				end
			end
		end
		accumulator_state_valid_o = accumulator_valid_q;
		accumulator_state_data_o = accumulator_data_q;
		feedback_state_valid_o = feedback_valid_q;
		feedback_state_value_o = feedback_value_q;
		tail_valid_o = '0;
		tail_value_o = lane_result_value;
		tail_original_o = lane_result_original;
		tail_auxiliary_o = lane_result_auxiliary;
		feedback_to_stage_valid = '0;
		feedback_to_stage_value = '0;
		feedback_to_stage_original = '0;
		feedback_to_stage_auxiliary = '0;
		accumulator_to_stage_valid = accumulator_valid_q;
		accumulator_to_stage_data = accumulator_data_q;
		// stage=s is a physical ALU position [0,STAGES-1]; each LaneResult[s][l] retains the same Lane coordinate l.
		for (integer stage = 0; stage < STAGES; stage++)begin
			stage_chain_head[stage] = chain_head_for(stage, active_config.chain_length);
			stage_chain_tail[stage] = chain_tail_for(stage, active_config.chain_length);
			stage_accept[stage] = pending_valid_q[stage] && (&lane_request_accepted[stage*LANES+:LANES]);
			stage_result_any[stage] = |lane_result_valid[stage*LANES+:LANES];
			stage_result_all[stage] = &lane_result_valid[stage*LANES+:LANES];
			stage_result_end_marker[stage] = lane_result_end_marker[stage*LANES];
			stage_emit[stage] = !inflight_accumulator_write_q[stage] || inflight_repeat_q[stage*VXM_REPEAT_CONTROL_WIDTH+VXM_REPEAT_LAST_ITERATION_BIT];
			if(stage_chain_tail[stage] && stage_emit[stage])begin
				tail_valid_o[stage*LANES+:LANES] = lane_result_valid[stage*LANES+:LANES];
			end
			if((stage == completion_tail_stage) && stage_result_all[stage] && stage_result_end_marker[stage])begin
				config_done_o = 1'b1;
			end

			// Accumulator reset supplies the operation's neutral value directly to
			// the ALU on the initializing request; the completed result becomes the
			// first stored accumulator value.
			if(pending_valid_q[stage] && accumulator_write_for( stage, pending_instruction_q[stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+:VXM_LOCAL_MAX_INSTRUCTION_WIDTH], pending_repeat_q[stage*VXM_REPEAT_CONTROL_WIDTH+:VXM_REPEAT_CONTROL_WIDTH] ) && pending_repeat_q[stage*VXM_REPEAT_CONTROL_WIDTH+VXM_REPEAT_FIRST_ITERATION_BIT])begin
				accumulator_to_stage_valid[stage*LANES+:LANES] = '1;
				// At the first accumulating request: AccumulatorInput[s][l]=neutral(opcode), -Inf for MAX and +0 for ADD.
				// AccumulatorInput views accumulator_to_stage_data; reset_lane=l is a Lane of physical Stage s=stage.
				for (integer reset_lane = 0; reset_lane < LANES; reset_lane++)begin
					accumulator_to_stage_data[ (stage*LANES+reset_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] = pending_instruction_q[ stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH +: 3] == VXM_LOCAL_MAX ? (active_config.compute_dtype == VXM_FORMAT_FP32 ? 32'hff800000 : (active_config.compute_dtype == VXM_FORMAT_BF16 ? 32'h0000ff80 : 32'h0000fc00)) : 32'h00000000;
				end
			end

			feedback_source_stage = -1;
			if(stage_chain_head[stage])begin
				case (active_config.chain_length)
					VXM_CHAIN_LENGTH_2: feedback_source_stage = stage + 1;
					VXM_CHAIN_LENGTH_4: feedback_source_stage = stage + 3;
					VXM_CHAIN_LENGTH_8: feedback_source_stage = stage + 7;
					default: feedback_source_stage = -1;
				endcase
			end
			if((feedback_source_stage >= 0) && (feedback_source_stage < STAGES))begin
				feedback_to_stage_valid[stage*LANES+:LANES] = feedback_valid_q[feedback_source_stage*LANES+:LANES];
				// For a chain head h: HeadFeedback[h][l]=TailFeedback[h+chain_length-1][l], including Original/Auxiliary data.
				// HeadFeedback views feedback_to_stage_*; TailFeedback views feedback_*_q; chain_length is the decoded 2/4/8 ALU count.
				for (integer feedback_lane = 0; feedback_lane < LANES; feedback_lane++)begin
					feedback_to_stage_value[ (stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] = feedback_value_q[ (feedback_source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
					feedback_to_stage_original[ (stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] = feedback_original_q[ (feedback_source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
					feedback_to_stage_auxiliary[ (stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] = feedback_auxiliary_q[ (feedback_source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
				end
			end
		end
		idle_o = !(|pending_valid_q) && !(|input_token_valid_q) && (&lane_input_ready) && !(|lane_result_valid) && !(|output_pending_q);
		local_config_ready_o = idle_o;
	end

	// A fixed stream pair carries 16 bits per lane. FP16/BF16 consume one beat;
	// FP32 consumes low-half then high-half beats under the per-operand phase
	// state. LHS and RHS collect independently for mixed read widths.
	always_comb begin
		stream_consumed_o = '0;
		lhs_input_capture = '0;
		rhs_input_capture = '0;
		// For physical block b: Lhs uses Stream[4*b+j][l], Rhs uses Stream[4*b+2+j][l], byte j=[0,1].
		// block=b has head_stage=2*b; each operand captures only when both of its byte Streams are present and its buffer is free.
		for (integer block = 0; block < STREAM_BLOCKS; block++)begin
			integer head_stage;
			logic   head_pending;
			logic   lhs_uses_stream;
			logic   rhs_uses_stream;
			head_stage = block * 2;
			head_pending = pending_valid_q[head_stage] && chain_head_for(head_stage, active_config.chain_length);
			lhs_uses_stream = pending_instruction_q[head_stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+3+:2] == 2'b00;
			if((head_stage % VXM_LOCAL_QUEUE_COUNT) == 0)begin
				rhs_uses_stream = !pending_instruction_q[head_stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+5];
			end
			else begin
				rhs_uses_stream = pending_instruction_q[head_stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+5+:2] == 2'b00;
			end

			lhs_input_capture[block] = head_pending && lhs_uses_stream && !lhs_input_ready_q[block] && stream_valid_i[block*4] && stream_valid_i[block*4+1];
			rhs_input_capture[block] = head_pending && rhs_uses_stream && !rhs_input_ready_q[block] && stream_valid_i[block*4+2] && stream_valid_i[block*4+3];

			if(lhs_input_capture[block])begin
				stream_consumed_o[block*4] = 1'b1;
				stream_consumed_o[block*4+1] = 1'b1;
			end
			if(rhs_input_capture[block])begin
				stream_consumed_o[block*4+2] = 1'b1;
				stream_consumed_o[block*4+3] = 1'b1;
			end
		end
	end

	// Collapse the physical Stage requests into one request per function/Lane.
	// A legal schedule never asks the same function/Lane from two Stages in the
	// same cycle. Different functions and different Lanes remain independent.
	always_comb begin
		lut_lane_request_valid_o = '0;
		lut_lane_request_address_o = '0;
		lut_lane_request_stage_o = '0;
		lut_response_valid = '0;
		lut_response_k = '0;
		lut_response_b = '0;
		lut_response_log = '0;
		lut_lane_protocol_fault = 1'b0;

		// AluReq[s][l] views lut_request_* by physical Stage/Lane; LutReq[f][l] views lut_lane_request_* by function/Lane.
		// For a valid AluReq[s][l] selecting f: LutReq[f][l].address=AluReq[s][l].address; LutReq[f][l].stage=s.
		// Each {f,l} permits one requesting Stage; a second requester faults rather than creating another read port.
		for (integer function_id = 0; function_id < LUT_BANK_COUNT; function_id++)begin
			// lane_id is the vector Lane [0,LANES-1]; different Lanes own distinct LUT SRAMs.
			for (integer lane_id = 0; lane_id < LANES; lane_id++)begin
				integer lane_function_index;
				// lane_function_index only accesses the packed form of LutReq[function_id][lane_id].
				lane_function_index = function_id * LANES + lane_id;
				// stage_id=s scans AluReq[s][lane_id] for this function, preserving the Lane axis.
				for (integer stage_id = 0; stage_id < STAGES; stage_id++)begin
					integer client_index;
					client_index = stage_id * LANES + lane_id;
					if(lut_request_valid[client_index] && (lut_request_bank[client_index*LUT_BANK_WIDTH+:LUT_BANK_WIDTH] == function_id))begin
						if(lut_lane_request_valid_o[lane_function_index])begin
							lut_lane_protocol_fault = 1'b1;
						end
						else begin
							lut_lane_request_valid_o[lane_function_index] = 1'b1;
							lut_lane_request_address_o[lane_function_index*LUT_ADDRESS_WIDTH+:LUT_ADDRESS_WIDTH] = lut_request_address[client_index*LUT_ADDRESS_WIDTH+:LUT_ADDRESS_WIDTH];
							lut_lane_request_stage_o[lane_function_index*LUT_STAGE_WIDTH+:LUT_STAGE_WIDTH] = stage_id[LUT_STAGE_WIDTH-1:0];
						end
					end
				end

				// AluRsp[tag][l]=LutRsp[f][l], with tag=LutRsp[f][l].stage; invalid tags or duplicate responses fault.
				// AluRsp views lut_response_* and LutRsp views selected_lut_response_*; the k/b/Log payload follows the same mapping.
				if(selected_lut_response_valid[lane_function_index])begin
					integer response_stage;
					integer response_client;
					response_stage = selected_lut_response_stage[lane_function_index*LUT_STAGE_WIDTH+:LUT_STAGE_WIDTH];
					response_client = response_stage * LANES + lane_id;
					if(response_stage >= STAGES)begin
						lut_lane_protocol_fault = 1'b1;
					end
					else if(lut_response_valid[response_client])begin
						lut_lane_protocol_fault = 1'b1;
					end
					else begin
						lut_response_valid[response_client] = 1'b1;
						lut_response_k[response_client*16+:16] = selected_lut_response_k[lane_function_index*16+:16];
						lut_response_log[response_client*50+:50] = selected_lut_response_log[lane_function_index*50+:50];
						lut_response_b[response_client*16+:16] = selected_lut_response_b[lane_function_index*16+:16];
					end
				end
			end
		end

		// client_index scans all {physical Stage,Lane} requesters and rejects any out-of-range function bank.
		for (integer client_index = 0; client_index < STAGES * LANES; client_index++)begin
			if(lut_request_valid[client_index] && (lut_request_bank[client_index*LUT_BANK_WIDTH+:LUT_BANK_WIDTH] >= LUT_BANK_COUNT))begin
				lut_lane_protocol_fault = 1'b1;
			end
		end
	end

	// Choose a supplied per-Tile LUT service or elaborate the equivalent standalone private SRAM set.
	generate
		if(EXTERNAL_LUT != 0)begin : g_external_lut
			assign lut_configured = lut_shared_configured_i;
			assign lut_input_min = lut_shared_input_min_i;
			assign lut_segment_width = lut_shared_segment_width_i;
			assign selected_lut_response_valid = lut_lane_response_valid_i;
			assign selected_lut_response_stage = lut_lane_response_stage_i;
			assign selected_lut_response_k = lut_lane_response_k_i;
			assign selected_lut_response_b = lut_lane_response_b_i;
			assign selected_lut_response_log = lut_lane_response_log_i;
			assign lut_storage_fault = 1'b0;
			assign internal_lut_collision = 1'b0;
		end
		else begin : g_internal_lut
			assign internal_lut_collision = 1'b0;

			lpu_vxm_tile_lut #(
				.FUNCTION_COUNT(LUT_BANK_COUNT),
				.LANES(LANES),
				.ENTRY_COUNT(LUT_ENTRY_COUNT),
				.STAGE_WIDTH(LUT_STAGE_WIDTH),
				.FUNCTION_WIDTH(LUT_BANK_WIDTH),
				.ADDRESS_WIDTH(LUT_ADDRESS_WIDTH)
			) u_standalone_lut (
				.clk_i,
				.rst_ni,
				.config_valid_i(lut_config_valid_i),
				.config_function_i(lut_config_bank_i),
				.config_input_min_i(lut_config_input_min_i),
				.config_segment_width_i(lut_config_segment_width_i),
				.write_valid_i(lut_write_valid_i),
				.write_function_i(lut_write_bank_i),
				.write_address_i(lut_write_address_i),
				.write_k_i(lut_write_k_i),
				.write_b_i(lut_write_b_i),
				.write_log_i(lut_write_log_i),
				.request_valid_i(lut_lane_request_valid_o),
				.request_address_i(lut_lane_request_address_o),
				.request_stage_i(lut_lane_request_stage_o),
				.response_valid_o(selected_lut_response_valid),
				.response_stage_o(selected_lut_response_stage),
				.response_k_o(selected_lut_response_k),
				.response_b_o(selected_lut_response_b),
				.response_log_o(selected_lut_response_log),
				.configured_o(lut_configured),
				.input_min_o(lut_input_min),
				.segment_width_o(lut_segment_width),
				.fault_o(lut_storage_fault)
			);

		end
	endgenerate

	genvar stage;
	genvar lane;
	generate
		// stage elaborates one physical ALU position; Local queue=stage%8 and fixed operand block=stage/2.
		for (stage = 0; stage < STAGES; stage = stage + 1)begin : g_stage
			// Modulo selects the logical instruction; integer division groups neighboring physical ALUs by Stream input.
			localparam integer LOCAL_QUEUE = stage % VXM_LOCAL_QUEUE_COUNT;
			localparam integer SPECIAL_KIND = ((LOCAL_QUEUE == 1) || (LOCAL_QUEUE == 5)) ? VXM_SPECIAL_EXP : (((LOCAL_QUEUE == 3) || (LOCAL_QUEUE == 7)) ? VXM_SPECIAL_RECIP_RSQRT : VXM_SPECIAL_NONE);
			localparam integer BLOCK = stage / 2;

			wire fixed_lhs_valid = lhs_input_ready_q[BLOCK];
			wire fixed_rhs_valid = rhs_input_ready_q[BLOCK];
			wire feedback_group_valid = &feedback_to_stage_valid[stage*LANES+:LANES];
			wire accumulator_group_valid = &accumulator_to_stage_valid[stage*LANES+:LANES];

			// FixedLhs[s][l]=Lhs[s/2][l] and FixedRhs[s][l]=Rhs[s/2][l]; integer s/2 selects this ALU pair's input buffers.
			// FixedLhs/FixedRhs name the generated fixed_lhs_data/fixed_rhs_data wires; lane=l is a parallel vector element.
			for (lane = 0; lane < LANES; lane = lane + 1)begin : g_lane
				wire [CONTAINER_WIDTH-1:0] fixed_lhs_data = lhs_input_data_q[(BLOCK*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH];
				wire [CONTAINER_WIDTH-1:0] fixed_rhs_data = rhs_input_data_q[(BLOCK*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH];

				lpu_vxm_execution_stage #(
					.LOCAL_QUEUE(LOCAL_QUEUE),
					.PHYSICAL_STAGE(stage),
					.SPECIAL_KIND(SPECIAL_KIND),
					.CONTAINER_WIDTH(CONTAINER_WIDTH),
					.LUT_BANK_COUNT(LUT_BANK_COUNT),
					.LUT_ENTRY_COUNT(LUT_ENTRY_COUNT),
					.LUT_BANK_WIDTH(LUT_BANK_WIDTH),
					.LUT_ADDRESS_WIDTH(LUT_ADDRESS_WIDTH)
				) u_execution_stage (
					.clk_i,
					.rst_ni,
					// Global configuration is sampled with local_config_load_i. Its
					// input valid is a load qualifier, not an execute-time dependency.
					.instruction_valid_i(pending_valid_q[stage] && config_loaded_q),
					.instruction_i(pending_instruction_q[stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+:VXM_LOCAL_MAX_INSTRUCTION_WIDTH]),
					.chain_length_i(active_config.chain_length),
					.compute_dtype_i(active_config.compute_dtype),
					.lhs_dtype_i(active_config.lhs_dtype),
					.rhs_dtype_i(active_config.rhs_dtype),
					.head_lhs_valid_i(fixed_lhs_valid),
					.head_lhs_data_i(fixed_lhs_data),
					.head_rhs_valid_i(fixed_rhs_valid),
					.head_rhs_data_i(fixed_rhs_data),
					.previous_valid_i(input_token_valid_q[stage*LANES+lane]),
					.previous_value_i(input_token_value_q[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.previous_original_i(input_token_original_q[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.previous_auxiliary_i(input_token_auxiliary_q[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.feedback_valid_i(feedback_group_valid),
					.feedback_value_i(feedback_to_stage_value[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.feedback_original_i(feedback_to_stage_original[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.feedback_auxiliary_i(feedback_to_stage_auxiliary[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.immediate_valid_i(immediate_valid_i[LOCAL_QUEUE]),
					.immediate_data_i(immediate_data_i[LOCAL_QUEUE*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.accumulator_valid_i(accumulator_group_valid),
					.accumulator_data_i(accumulator_to_stage_data[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.request_end_marker_i((lane == 0) ? (stage_chain_head[stage] ? ((stage == completion_head_stage) ? pending_end_marker_q : 1'b0) : input_token_end_marker_q[stage]) : 1'b0),
					.lut_configured_i(lut_configured),
					.lut_input_min_i(lut_input_min),
					.lut_segment_width_i(lut_segment_width),
					.lut_read_valid_o(lut_request_valid[stage*LANES+lane]),
					.lut_read_bank_o(lut_request_bank[(stage*LANES+lane)*LUT_BANK_WIDTH+:LUT_BANK_WIDTH]),
					.lut_read_address_o(lut_request_address[(stage*LANES+lane)*LUT_ADDRESS_WIDTH+:LUT_ADDRESS_WIDTH]),
					.lut_read_valid_i(lut_response_valid[stage*LANES+lane]),
					.lut_read_k_i(lut_response_k[(stage*LANES+lane)*16+:16]),
					.lut_read_b_i(lut_response_b[(stage*LANES+lane)*16+:16]),
					.lut_read_log_i(lut_response_log[(stage*LANES+lane)*50+:50]),
					.input_ready_o(lane_input_ready[stage*LANES+lane]),
					.request_accepted_o(lane_request_accepted[stage*LANES+lane]),
					.result_valid_o(lane_result_valid[stage*LANES+lane]),
					.result_value_o(lane_result_value[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.result_original_o(lane_result_original[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.result_auxiliary_o(lane_result_auxiliary[(stage*LANES+lane)*CONTAINER_WIDTH+:CONTAINER_WIDTH]),
					.result_end_marker_o(lane_result_end_marker[stage*LANES+lane]),
					.chain_head_o(lane_chain_head[stage*LANES+lane]),
					.chain_tail_o(lane_chain_tail[stage*LANES+lane]),
					.fault_o(lane_fault[stage*LANES+lane])
				);
			end
		end
	endgenerate

	// Retain operand halves, resident configuration and execution tokens; same-edge new results replace consumed slots.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			config_loaded_q <= 1'b0;
			global_config_q <= '0;
			active_stage_q <= '0;
			pending_valid_q <= '0;
			pending_instruction_q <= '0;
			pending_repeat_q <= '0;
			inflight_repeat_q <= '0;
			inflight_accumulator_write_q <= '0;
			pending_end_marker_q <= '0;
			input_token_valid_q <= '0;
			input_token_value_q <= '0;
			input_token_original_q <= '0;
			input_token_auxiliary_q <= '0;
			input_token_end_marker_q <= '0;
			accumulator_valid_q <= '0;
			accumulator_data_q <= '0;
			feedback_valid_q <= '0;
			feedback_value_q <= '0;
			feedback_original_q <= '0;
			feedback_auxiliary_q <= '0;
			output_pending_q <= '0;
			output_phase_q <= '0;
			output_fp32_q <= '0;
			output_value_q <= '0;
			lhs_input_phase_q <= '0;
			rhs_input_phase_q <= '0;
			lhs_input_ready_q <= '0;
			rhs_input_ready_q <= '0;
			lhs_input_data_q <= '0;
			rhs_input_data_q <= '0;
			fault_o <= 1'b0;
		end
		else begin
			// The two byte streams form one atomic 16-bit beat. FP32 advances from
			// its low half to its high half; FP16/BF16 retire after the first beat.
			// output_block scans registered output pairs; both byte streams must accept a beat before its phase advances.
			for (integer output_block = 0; output_block < STREAM_BLOCKS; output_block++)begin
				if(output_pending_q[output_block] && output_ready_i[output_block*2] && output_ready_i[output_block*2+1])begin
					if(output_fp32_q[output_block] && !output_phase_q[output_block])begin
						output_phase_q[output_block] <= 1'b1;
					end
					else begin
						output_pending_q[output_block] <= 1'b0;
						output_phase_q[output_block] <= 1'b0;
					end
				end
			end

			// Capture a single 16-bit beat or assemble two FP32 beats.  The low
			// half always arrives first. A complete operand remains resident until
			// its chain-head instruction is accepted.
			// input_block scans the fixed two-ALU operand buffers; each side independently holds low/high-half phase state.
			for (integer input_block = 0; input_block < STREAM_BLOCKS; input_block++)begin
				if(stage_accept[input_block*2])begin
					lhs_input_ready_q[input_block] <= 1'b0;
					rhs_input_ready_q[input_block] <= 1'b0;
					lhs_input_phase_q[input_block] <= 1'b0;
					rhs_input_phase_q[input_block] <= 1'b0;
				end

				if(lhs_input_capture[input_block])begin
					// On LHS capture: Lhs[b][l][16*p +: 16] <- {Stream[4*b+1][l],Stream[4*b][l]}.
					// b=input_block, l=input_lane, p=LHS phase for FP32; FP16/BF16 use p=0 and clear Lhs[b][l][31:16].
					for (integer input_lane = 0; input_lane < LANES; input_lane++)begin
						if((active_config.lhs_read_bits == VXM_READ_BITS_32) && lhs_input_phase_q[input_block])begin
							lhs_input_data_q[(input_block*LANES+input_lane)*CONTAINER_WIDTH+16+:16] <= { stream_data_i[((input_block*4+1)*LANES+input_lane)*8+:8], stream_data_i[((input_block*4)*LANES+input_lane)*8+:8] };
						end
						else begin
							lhs_input_data_q[(input_block*LANES+input_lane)*CONTAINER_WIDTH+:16] <= { stream_data_i[((input_block*4+1)*LANES+input_lane)*8+:8], stream_data_i[((input_block*4)*LANES+input_lane)*8+:8] };
							lhs_input_data_q[(input_block*LANES+input_lane)*CONTAINER_WIDTH+16+:16] <= 16'b0;
						end
					end
					if(active_config.lhs_read_bits == VXM_READ_BITS_32)begin
						if(lhs_input_phase_q[input_block])begin
							lhs_input_ready_q[input_block] <= 1'b1;
							lhs_input_phase_q[input_block] <= 1'b0;
						end
						else begin
							lhs_input_phase_q[input_block] <= 1'b1;
						end
					end
					else if(active_config.lhs_read_bits == VXM_READ_BITS_16)begin
						lhs_input_ready_q[input_block] <= 1'b1;
					end
					else begin
						fault_o <= 1'b1;
					end
				end

				if(rhs_input_capture[input_block])begin
					// On RHS capture: Rhs[b][l][16*p +: 16] <- {Stream[4*b+3][l],Stream[4*b+2][l]}.
					// p is the independent RHS phase for FP32; FP16/BF16 use p=0 and clear Rhs[b][l][31:16].
					for (integer input_lane = 0; input_lane < LANES; input_lane++)begin
						if((active_config.rhs_read_bits == VXM_READ_BITS_32) && rhs_input_phase_q[input_block])begin
							rhs_input_data_q[(input_block*LANES+input_lane)*CONTAINER_WIDTH+16+:16] <= { stream_data_i[((input_block*4+3)*LANES+input_lane)*8+:8], stream_data_i[((input_block*4+2)*LANES+input_lane)*8+:8] };
						end
						else begin
							rhs_input_data_q[(input_block*LANES+input_lane)*CONTAINER_WIDTH+:16] <= { stream_data_i[((input_block*4+3)*LANES+input_lane)*8+:8], stream_data_i[((input_block*4+2)*LANES+input_lane)*8+:8] };
							rhs_input_data_q[(input_block*LANES+input_lane)*CONTAINER_WIDTH+16+:16] <= 16'b0;
						end
					end
					if(active_config.rhs_read_bits == VXM_READ_BITS_32)begin
						if(rhs_input_phase_q[input_block])begin
							rhs_input_ready_q[input_block] <= 1'b1;
							rhs_input_phase_q[input_block] <= 1'b0;
						end
						else begin
							rhs_input_phase_q[input_block] <= 1'b1;
						end
					end
					else if(active_config.rhs_read_bits == VXM_READ_BITS_16)begin
						rhs_input_ready_q[input_block] <= 1'b1;
					end
					else begin
						fault_o <= 1'b1;
					end
				end
			end

			// A non-head consumes the token held directly before its ALU.
			// clear_stage is the consuming physical ALU; clear only the token/metadata that it accepted or completed.
			for (integer clear_stage = 0; clear_stage < STAGES; clear_stage++)begin
				if(stage_accept[clear_stage] && !stage_chain_head[clear_stage])begin
					input_token_valid_q[clear_stage*LANES+:LANES] <= '0;
					input_token_end_marker_q[clear_stage] <= 1'b0;
				end
				if(stage_result_all[clear_stage])begin
					inflight_repeat_q[clear_stage*VXM_REPEAT_CONTROL_WIDTH+:VXM_REPEAT_CONTROL_WIDTH] <= '0;
					inflight_accumulator_write_q[clear_stage] <= 1'b0;
				end
				if(stage_accept[clear_stage])begin
					pending_valid_q[clear_stage] <= 1'b0;
					if(clear_stage == completion_head_stage)begin
						pending_end_marker_q <= 1'b0;
					end
					inflight_repeat_q[clear_stage*VXM_REPEAT_CONTROL_WIDTH+:VXM_REPEAT_CONTROL_WIDTH] <= pending_repeat_q[clear_stage*VXM_REPEAT_CONTROL_WIDTH+:VXM_REPEAT_CONTROL_WIDTH];
					inflight_accumulator_write_q[clear_stage] <= accumulator_write_for( clear_stage, pending_instruction_q[clear_stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+:VXM_LOCAL_MAX_INSTRUCTION_WIDTH], pending_repeat_q[clear_stage*VXM_REPEAT_CONTROL_WIDTH+:VXM_REPEAT_CONTROL_WIDTH] );
				end

				// A Feedback head consumes the fixed tail slot selected by the
				// current chain length. A same-edge new tail result below has
				// priority and replaces the consumed value.
				if(stage_accept[clear_stage] && stage_chain_head[clear_stage] && (pending_instruction_q[clear_stage*VXM_LOCAL_MAX_INSTRUCTION_WIDTH+3+:2] == 2'b10))begin
					case (active_config.chain_length)
						VXM_CHAIN_LENGTH_2: feedback_valid_q[(clear_stage+1)*LANES+:LANES] <= '0;
						VXM_CHAIN_LENGTH_4: feedback_valid_q[(clear_stage+3)*LANES+:LANES] <= '0;
						VXM_CHAIN_LENGTH_8: feedback_valid_q[(clear_stage+7)*LANES+:LANES] <= '0;
						default: fault_o <= 1'b1;
					endcase
				end
				if((|lane_request_accepted[clear_stage*LANES+:LANES]) && !(&lane_request_accepted[clear_stage*LANES+:LANES]))begin
					fault_o <= 1'b1;
				end
				if((lane_chain_head[clear_stage*LANES +: LANES] != {LANES{stage_chain_head[clear_stage]}}) || (lane_chain_tail[clear_stage*LANES +: LANES] != {LANES{stage_chain_tail[clear_stage]}}))begin
					fault_o <= 1'b1;
				end
				// Only Lane 0 carries the shared end marker. Shifting the complete
				// Lane vector avoids a zero-width part select when LANES=1.
				if(stage_result_any[clear_stage] && (|(lane_result_end_marker[clear_stage*LANES+:LANES] >> 1)))begin
					fault_o <= 1'b1;
				end
			end

			// Results are lockstep. Non-tail tokens enter the following physical
			// stage; writes have priority over same-edge consumption.
			// source_stage is the completing physical ALU; non-tail results feed source_stage+1 without changing Lane.
			for (integer source_stage = 0; source_stage < STAGES; source_stage++)begin
				if(stage_result_any[source_stage] && !stage_result_all[source_stage])begin
					fault_o <= 1'b1;
				end
				if(stage_result_all[source_stage] && stage_emit[source_stage] && !stage_chain_tail[source_stage] && (source_stage + 1 < STAGES))begin
					if((|input_token_valid_q[(source_stage+1)*LANES+:LANES]) && !(stage_accept[source_stage+1] && !stage_chain_head[source_stage+1]))begin
						fault_o <= 1'b1;
					end
					input_token_valid_q[(source_stage+1)*LANES+:LANES] <= '1;
					input_token_end_marker_q[source_stage+1] <= lane_result_end_marker[source_stage*LANES];
					// On a non-tail result: Token[s+1][l] <- LaneResult[s][l], preserving the {value,original,auxiliary} tuple.
					// Token views input_token_*_q; LaneResult views lane_result_*; s=source_stage and l=result_lane.
					for (integer result_lane = 0; result_lane < LANES; result_lane++)begin
						input_token_value_q[ ((source_stage+1)*LANES+result_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_value[ (source_stage*LANES+result_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
						input_token_original_q[ ((source_stage+1)*LANES+result_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_original[ (source_stage*LANES+result_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
						input_token_auxiliary_q[ ((source_stage+1)*LANES+result_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_auxiliary[ (source_stage*LANES+result_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
					end
				end

				if(stage_result_all[source_stage] && inflight_accumulator_write_q[source_stage])begin
					accumulator_valid_q[source_stage*LANES+:LANES] <= '1;
					// On an accumulating result: Accumulator[s][l] <- LaneResult[s][l].value; s=source_stage, l=accumulator_lane.
					// Accumulator views accumulator_data_q; this write keeps the physical ALU and Lane coordinates unchanged.
					for (integer accumulator_lane = 0; accumulator_lane < LANES; accumulator_lane++)begin
						accumulator_data_q[ (source_stage*LANES+accumulator_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_value[ (source_stage*LANES+accumulator_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
					end
				end

				if(stage_result_all[source_stage] && stage_emit[source_stage] && stage_chain_tail[source_stage])begin
					if(inflight_repeat_q[ source_stage*VXM_REPEAT_CONTROL_WIDTH + VXM_REPEAT_OUTPUT_ENABLE_BIT] && inflight_repeat_q[ source_stage*VXM_REPEAT_CONTROL_WIDTH + VXM_REPEAT_LAST_ITERATION_BIT])begin
						if(output_pending_q[source_stage/2] && !(output_ready_i[(source_stage/2)*2] && output_ready_i[(source_stage/2)*2+1] && (!output_fp32_q[source_stage/2] || output_phase_q[source_stage/2])))begin
							fault_o <= 1'b1;
						end
						output_pending_q[source_stage/2] <= 1'b1;
						output_phase_q[source_stage/2] <= 1'b0;
						output_fp32_q[source_stage/2] <= active_config.compute_dtype == VXM_FORMAT_FP32;
						// On an output-enabled final tail result: OutputBuffer[s/2][l] <- LaneResult[s][l].value.
						// Integer s/2 selects the tail ALU's physical output pair; output_lane=l preserves the vector element.
						for (integer output_lane = 0; output_lane < LANES; output_lane++)begin
							output_value_q[ ((source_stage/2)*LANES+output_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_value[ (source_stage*LANES+output_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
						end
					end
					else begin
						if((|feedback_valid_q[source_stage*LANES+:LANES]) && !feedback_slot_consumed(source_stage, active_config.chain_length))begin
							fault_o <= 1'b1;
						end
						feedback_valid_q[source_stage*LANES+:LANES] <= '1;
						// On a retained tail result: TailFeedback[s][l] <- LaneResult[s][l], including Original/Auxiliary data.
						for (integer feedback_lane = 0; feedback_lane < LANES; feedback_lane++)begin
							feedback_value_q[ (source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_value[ (source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
							feedback_original_q[ (source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_original[ (source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
							feedback_auxiliary_q[ (source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH] <= lane_result_auxiliary[ (source_stage*LANES+feedback_lane)*CONTAINER_WIDTH +: CONTAINER_WIDTH];
						end
					end
				end
			end

			// Configuration is resident: the eight logical queue words are loaded
			// once and mirrored into the two eight-stage physical halves. Repeat
			// execution below only creates tokens; it does not rewrite instructions.
			if(local_config_load_i && local_config_ready_o)begin
				config_loaded_q <= 1'b1;
				global_config_q <= global_config_i;
				lhs_input_phase_q <= '0;
				rhs_input_phase_q <= '0;
				lhs_input_ready_q <= '0;
				rhs_input_ready_q <= '0;
				if(((incoming_config.lhs_dtype == VXM_FORMAT_FP32) !=
				(incoming_config.lhs_read_bits == VXM_READ_BITS_32)) ||
			((incoming_config.rhs_dtype == VXM_FORMAT_FP32) !=
				(incoming_config.rhs_read_bits == VXM_READ_BITS_32)) ||
			((incoming_config.lhs_dtype == VXM_FORMAT_FP16) &&
				(incoming_config.lhs_read_bits != VXM_READ_BITS_16)) ||
			((incoming_config.rhs_dtype == VXM_FORMAT_FP16) &&
				(incoming_config.rhs_read_bits != VXM_READ_BITS_16)) ||
			((incoming_config.lhs_dtype == VXM_FORMAT_BF16) &&
				(incoming_config.lhs_read_bits != VXM_READ_BITS_16)) ||
			((incoming_config.rhs_dtype == VXM_FORMAT_BF16) &&
				(incoming_config.rhs_read_bits != VXM_READ_BITS_16)) ||
			((incoming_config.compute_dtype != VXM_FORMAT_FP16) &&
				(incoming_config.compute_dtype != VXM_FORMAT_BF16) &&
				(incoming_config.compute_dtype != VXM_FORMAT_FP32)))begin
					fault_o <= 1'b1;
				end
				// On configuration acceptance: ResidentInstruction[q]=ResidentInstruction[q+8]=LocalInstruction[q].
				// Views name pending_instruction_q/local_config_instruction_i; Active[q]=Active[q+8]=local_config_active_i[q].
				for (integer queue = 0; queue < VXM_LOCAL_QUEUE_COUNT; queue++)begin
					active_stage_q[queue] <= local_config_active_i[queue];
					active_stage_q[queue+VXM_LOCAL_QUEUE_COUNT] <= local_config_active_i[queue];
					pending_instruction_q[ queue*VXM_LOCAL_MAX_INSTRUCTION_WIDTH +: VXM_LOCAL_MAX_INSTRUCTION_WIDTH] <= local_config_instruction_i[ queue*VXM_LOCAL_MAX_INSTRUCTION_WIDTH +: VXM_LOCAL_MAX_INSTRUCTION_WIDTH];
					pending_instruction_q[ (queue+VXM_LOCAL_QUEUE_COUNT)* VXM_LOCAL_MAX_INSTRUCTION_WIDTH +: VXM_LOCAL_MAX_INSTRUCTION_WIDTH] <= local_config_instruction_i[ queue*VXM_LOCAL_MAX_INSTRUCTION_WIDTH +: VXM_LOCAL_MAX_INSTRUCTION_WIDTH];
				end
			end

			// One execute token starts every configured ALU in lockstep. Only the
			// final iteration injects the single logical end marker, at the head of
			// one representative active chain. It follows the same registered path
			// as that chain's data and returns as config_done_o at its tail.
			if(execute_valid_i && execute_ready_o)begin
				pending_valid_q <= active_stage_q;
				pending_end_marker_q <= repeat_control_i[VXM_REPEAT_LAST_ITERATION_BIT];
				// execute_stage scans physical ALUs; a single accepted Execute copies the same Repeat metadata into each Stage.
				for (integer execute_stage = 0; execute_stage < STAGES; execute_stage++)begin
					pending_repeat_q[execute_stage*VXM_REPEAT_CONTROL_WIDTH+:VXM_REPEAT_CONTROL_WIDTH] <= repeat_control_i;
				end
			end

			if(|lane_fault)begin
				fault_o <= 1'b1;
			end
			if(lut_storage_fault)begin
				fault_o <= 1'b1;
			end
			if(lut_lane_protocol_fault || internal_lut_collision)begin
				fault_o <= 1'b1;
			end
			if(local_config_load_i && local_config_ready_o && !global_config_valid_i)begin
				fault_o <= 1'b1;
			end
		end
	end

	initial begin
		// LANES=1 is the independently verifiable Lane building block; LANES=8
		// is the production Superlane with shared control and lockstep datapaths.
		if((STAGES != 16) || ((LANES != 1) && (LANES != lpu_pkg::LANES_PER_TILE)) || (CONTAINER_WIDTH != 32))begin
			$error("VXM execution requires 16 stages, 1 or 8 lanes, and 32-bit containers");
		end
	end
endmodule
