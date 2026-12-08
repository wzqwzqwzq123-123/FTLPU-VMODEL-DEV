`timescale 1ns/1ps

module lpu_vxm_slice_bf16_special_tb;
  import lpu_pkg::*;

  localparam integer TILES = 4;
  localparam integer HEMISPHERES = 2;
  localparam integer CELLS = TILES*HEMISPHERES;
  localparam integer STREAMS = STREAMS_PER_DIRECTION;
  localparam integer LANES = LANES_PER_TILE;
  localparam integer WORD_WIDTH = LANES*8;
  localparam integer LOCAL_WIDTH = VXM_LOCAL_MAX_INSTRUCTION_WIDTH;
  localparam logic [STREAMS-1:0] ALL_INPUTS = 32'hffffffff;
  localparam logic [STREAMS-1:0] ALL_CHAIN2_OUTPUTS = 32'h0000ffff;

  logic clk;
  logic rst_n;
  logic run;
  logic [7:0] local_issue_valid;
  logic [8*LOCAL_WIDTH-1:0] local_issue_instruction;
  logic global_issue_valid;
  logic [VXM_GLOBAL_CONFIG_WIDTH-1:0] global_issue_instruction;
  vxm_global_config_t global_fields;
  logic lut_config_valid;
  logic [1:0] lut_config_bank;
  logic [15:0] lut_config_min;
  logic [15:0] lut_config_width;
  logic lut_write_valid;
  logic [1:0] lut_write_bank;
  logic [5:0] lut_write_address;
  logic [15:0] lut_write_k;
  logic [15:0] lut_write_b;
  logic [CELLS*STREAMS-1:0] west_valid;
  logic [CELLS*STREAMS*WORD_WIDTH-1:0] west_data;
  logic [CELLS*STREAMS-1:0] external_east_valid;
  logic [CELLS*STREAMS*WORD_WIDTH-1:0] external_east_data;
  wire [CELLS*STREAMS-1:0] east_valid;
  wire [CELLS*STREAMS*WORD_WIDTH-1:0] east_data;
  wire fault;
  wire conflict;

  logic active_direction;
  bit collide;
  int launch_block [TILES];
  logic [7:0] consumed_blocks [TILES];
  logic collision_seen;

  always @(posedge clk) begin
    if (!rst_n)
      collision_seen <= 1'b0;
    else if (dut.gen_tile[0].u_tile.lut_lane_protocol_fault)
      collision_seen <= 1'b1;
  end

  logic [TILES-1:0] row_data_valid;
  logic [TILES-1:0] input_seen;
  logic [TILES-1:0] done_seen;
  logic [CELLS*STREAMS-1:0] result_seen;
  integer cycle_count;
  integer row_load_cycle [0:TILES-1];
  integer input_cycle [0:TILES-1];

  // Check the coefficient SRAM boundary for every physical row, function and lane.
  int lut_reads [TILES][3][LANES];
  for (genvar row_id=0; row_id<TILES; row_id++) begin : g_check_row
    for (genvar fn=0; fn<3; fn++) begin : g_check_function
      for (genvar lane_id=0; lane_id<LANES; lane_id++) begin : g_check_lane
        localparam int PORT = (row_id*4+fn)*LANES+lane_id;
        logic previous_read;
        logic [3:0] expected_stage;
        always @(posedge clk) begin
          if (!rst_n) begin
            previous_read <= 1'b0;
            expected_stage <= '0;
            lut_reads[row_id][fn][lane_id] <= 0;
          end else if (!collide) begin
            previous_read <= dut.tile_lut_request_valid[PORT];
            expected_stage <= dut.tile_lut_request_stage[4*PORT+:4];
            if (dut.tile_lut_request_valid[PORT]) begin
              if (dut.tile_lut_request_address[6*PORT+:6] !== 6'd0)
                $fatal(1, "unexpected coefficient address, port %0d", PORT);
              lut_reads[row_id][fn][lane_id] <= lut_reads[row_id][fn][lane_id] + 1;
            end
            if (dut.tile_lut_response_valid[PORT] !== previous_read)
              $fatal(1, "missing or spurious SRAM response, port %0d", PORT);
            if (previous_read &&
                ({dut.tile_lut_response_stage[4*PORT+:4],
                  dut.tile_lut_response_k[16*PORT+:16], dut.tile_lut_response_b[16*PORT+:16]} !==
                 {expected_stage, (fn==0 ? 16'h1000 : 16'h0000), (fn==0 ? 16'h0000 : 16'h8000)}))
              $fatal(1, "wrong Stage or coefficient SRAM contents, port %0d", PORT);
          end
        end
      end
    end
  end

  always #5 clk = ~clk;

  logic execute_request = 1'b0;
  wire execute_ready;
  lpu_vxm_slice dut (
    .clk_i(clk),
    .rst_ni(rst_n),
    .run_i(run),
    .local_issue_valid_i(local_issue_valid),
    .local_issue_instruction_i(local_issue_instruction),
    .sequential_i(1'b1),
    .seq_config_ready_o(),
    .seq_execute_i(execute_request),
    .seq_execute_ready_o(execute_ready),
    .seq_phase_i(4'b1011),
    .seq_immediate_valid_i('0),
    .seq_immediate_i('0),
    .seq_idle_o(),
    .global_issue_valid_i(global_issue_valid),
    .global_issue_instruction_i(global_issue_instruction),
    .lut_config_valid_i(lut_config_valid),
    .lut_config_bank_i(lut_config_bank),
    .lut_config_input_min_i(lut_config_min),
    .lut_config_segment_width_i(lut_config_width),
    .lut_write_valid_i(lut_write_valid),
    .lut_write_bank_i(lut_write_bank),
    .lut_write_address_i(lut_write_address),
    .lut_write_k_i(lut_write_k),
    .lut_write_log_i('0),
    .lut_write_b_i(lut_write_b),
    .west_from_mem_valid_i(west_valid),
    .west_from_mem_data_i(west_data),
    .external_east_valid_i(external_east_valid),
    .external_east_data_i(external_east_data),
    .east_to_mem_valid_o(east_valid),
    .east_to_mem_data_o(east_data),
    .fault_o(fault),
    .conflict_o(conflict)
  );

  function automatic integer source_cell(input integer row);
    source_cell = active_direction == VXM_FLOW_LEFT_TO_RIGHT ?
      row : TILES+row;
  endfunction

  function automatic integer destination_cell(input integer row);
    destination_cell = active_direction == VXM_FLOW_LEFT_TO_RIGHT ?
      TILES+row : row;
  endfunction

  function automatic logic [15:0] operand_for_block(input integer block);
    case (block % 4)
      0, 2: operand_for_block = 16'h0000; // Exp(0) = 1.
      1:    operand_for_block = 16'h4000; // Reciprocal(2) = 0.5.
      default: operand_for_block = 16'h4080; // Rsqrt(4) = 0.5.
    endcase
  endfunction

  always_comb begin
    west_valid = '0;
    west_data = '0;
    for (integer row = 0; row < TILES; row++) begin
      if (row_data_valid[row]) begin
        west_valid[source_cell(row)*STREAMS +: STREAMS] = collide ? ALL_INPUTS : (32'hf << (4*launch_block[row]));
        for (integer block = 0; block < 8; block++) begin
          logic [15:0] operand;
          operand = operand_for_block(block);
          for (integer lane = 0; lane < LANES; lane++) begin
            west_data[
              ((source_cell(row)*STREAMS+block*4)*LANES+lane)*8 +: 8] =
              operand[7:0];
            west_data[
              ((source_cell(row)*STREAMS+block*4+1)*LANES+lane)*8 +: 8] =
              operand[15:8];
            west_data[
              ((source_cell(row)*STREAMS+block*4+2)*LANES+lane)*8 +: 8] =
              8'h00;
            west_data[
              ((source_cell(row)*STREAMS+block*4+3)*LANES+lane)*8 +: 8] =
              8'h00;
          end
        end
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      input_seen <= '0;
      done_seen <= '0;
      result_seen <= '0;
      cycle_count <= 0;
      for (integer row = 0; row < TILES; row++) begin
        row_load_cycle[row] <= -1;
        consumed_blocks[row] <= '0;
        input_cycle[row] <= -1;
      end
    end else begin
      cycle_count <= cycle_count + 1;
      done_seen <= done_seen | dut.tile_config_done;
      for (integer row = 0; row < TILES; row++) begin
        integer boundary_cell;
        boundary_cell = destination_cell(row);
        if (dut.row_config_fire[row] && (row_load_cycle[row] < 0))
          row_load_cycle[row] <= cycle_count;

        if (row_data_valid[row]) begin
          if (!collide) begin
            if (consumed_blocks[row][launch_block[row]] ||
                cycle_count != row_load_cycle[row] + 5 + 1 * launch_block[row])
              $fatal(1, "wrong block input slot row=%0d block=%0d", row, launch_block[row]);
            consumed_blocks[row][launch_block[row]] <= 1'b1;
          end
          if (dut.tile_stream_consumed[row*STREAMS +: STREAMS] !==
              (collide ? ALL_INPUTS : (32'hf << (4*launch_block[row]))))
            $fatal(1,
              "direction %0d row %0d BF16 Special beat not consumed",
              active_direction, row);
          input_seen[row] <= 1'b1;
          if (collide || launch_block[row] == 0) input_cycle[row] <= cycle_count;
        end else if (|dut.tile_stream_consumed[row*STREAMS +: STREAMS]) begin
          $fatal(1, "Slice consumed BF16 Special data outside a port beat");
        end

        for (integer block = 0; block < 8; block++) begin
          integer low_stream;
          logic pair_valid;
          logic [15:0] observed;
          logic [15:0] expected;
          low_stream = block*2;
          pair_valid = east_valid[boundary_cell*STREAMS+low_stream] &&
            east_valid[boundary_cell*STREAMS+low_stream+1];
          if (pair_valid) begin
            expected = ((block % 4) == 0 || (block % 4) == 2) ?
              16'h3f80 : 16'h3f00;
            for (integer lane = 0; lane < LANES; lane++) begin
              observed[7:0] = east_data[
                ((boundary_cell*STREAMS+low_stream)*LANES+lane)*8 +: 8];
              observed[15:8] = east_data[
                ((boundary_cell*STREAMS+low_stream+1)*LANES+lane)*8 +: 8];
              if (observed !== expected)
                $fatal(1,
                  "direction %0d row %0d block %0d BF16 Special mismatch",
                  active_direction, row, block);
            end
            result_seen[boundary_cell*STREAMS+low_stream] <= 1'b1;
            result_seen[boundary_cell*STREAMS+low_stream+1] <= 1'b1;
          end
        end
      end
      if (fault && !collide)
        $fatal(1, "BF16 Special Slice reported a fault");
      if (conflict)
        $fatal(1, "BF16 Special Slice reported a routing conflict");
    end
  end

  task automatic program_lut(
    input logic [1:0] bank,
    input logic [15:0] input_min,
    input logic [15:0] segment_width,
    input logic [15:0] k,
    input logic [15:0] b
  );
    begin
      @(negedge clk);
      lut_config_bank = bank;
      lut_config_min = input_min;
      lut_config_width = segment_width;
      lut_write_bank = bank;
      lut_write_address = '0;
      lut_write_k = k;
      lut_write_b = b;
      lut_config_valid = 1'b1;
      lut_write_valid = 1'b1;
      @(posedge clk);
      @(negedge clk);
      lut_config_valid = 1'b0;
      lut_write_valid = 1'b0;
    end
  endtask

  task automatic run_direction(input logic direction);
    logic [CELLS*STREAMS-1:0] expected_mask;
    integer destination;
    begin
      rst_n = 1'b0;
      run = 1'b0;
      local_issue_valid = '0;
      local_issue_instruction = '0;
      global_issue_valid = 1'b0;
      global_issue_instruction = '0;
      lut_config_valid = 1'b0;
      lut_write_valid = 1'b0;
      row_data_valid = '0;
      external_east_valid = '0;
      external_east_data = '0;
      active_direction = direction;

      repeat (3) @(posedge clk);
      @(negedge clk);
      rst_n = 1'b1;
      program_lut(2'd0, 16'h0000, 16'h3c00, 16'h1000, 16'h0000);
      program_lut(2'd1, 16'h3c00, 16'h3c00, 16'h0000, 16'h8000);
      program_lut(2'd2, 16'h3c00, 16'h3c00, 16'h0000, 16'h8000);

      global_fields = '0;
      global_fields.flow_direction = direction;
      global_fields.chain_length = VXM_CHAIN_LENGTH_2;
      global_fields.compute_dtype = VXM_FORMAT_BF16;
      global_fields.lhs_dtype = VXM_FORMAT_BF16;
      global_fields.rhs_dtype = VXM_FORMAT_BF16;
      global_issue_instruction = global_fields;
      local_issue_instruction = '0;
      local_issue_instruction[1*LOCAL_WIDTH +: 3] = VXM_LOCAL_SPECIAL0;
      local_issue_instruction[3*LOCAL_WIDTH +: 3] = VXM_LOCAL_SPECIAL0;
      local_issue_instruction[5*LOCAL_WIDTH +: 3] = VXM_LOCAL_SPECIAL0;
      local_issue_instruction[7*LOCAL_WIDTH +: 3] = VXM_LOCAL_SPECIAL1;

      expected_mask = '0;
      for (integer row = 0; row < TILES; row++) begin
        destination = direction == VXM_FLOW_LEFT_TO_RIGHT ? TILES+row : row;
        expected_mask[destination*STREAMS +: STREAMS] = ALL_CHAIN2_OUTPUTS;
      end

      run = 1'b1;
      local_issue_valid = 8'hff;
      global_issue_valid = 1'b1;
      @(posedge clk);
      @(negedge clk);
      local_issue_valid = '0;
      global_issue_valid = 1'b0;

      // Complete the configuration wave, then explicitly accept one Execute.
      // Input beat zero follows row-0 Execute by one cycle, not config by two.
      repeat (4) @(posedge clk);
      @(negedge clk);
      if(!execute_ready) $fatal(1, "explicit Execute not ready");
      execute_request = 1'b1;
      @(posedge clk); @(negedge clk);
      execute_request = 1'b0;
      // The first block of row r arrives one cycle after Execute reaches r.
      // Stagger chain heads so mirrors sharing a function SRAM read in different slots.
      for (integer wave = 0; wave < TILES + (collide ? 0 : 7); wave++) begin
        row_data_valid = '0;
        for (integer row = 0; row < TILES; row++) begin
          integer beat;
          beat = wave - row;
          if (beat >= 0 && beat < (collide ? 1 : 8)) begin
            launch_block[row] = beat / 1;
            row_data_valid[row] = 1'b1;
          end
        end
        @(posedge clk);
        @(negedge clk);
      end
      row_data_valid = '0;

      if (collide) begin
        wait (fault);
        if (!collision_seen || conflict)
          $fatal(1, "fault did not come from duplicate function/Lane requests");
        $display("VXM_LUT_COLLISION_NEGATIVE_PASS");
        $finish;
      end
      wait ((result_seen & expected_mask) == expected_mask);
      for (integer row = 0; row < TILES; row++)
        if (consumed_blocks[row] !== 8'hff)
          $fatal(1, "missing chain-head block in row %0d", row);
      wait (done_seen == {TILES{1'b1}});
      foreach (lut_reads[row_id,fn,lane_id]) begin
        if (lut_reads[row_id][fn][lane_id] != (fn==0 ? 4 : 2))
          $fatal(1,"missing/duplicate LUT read row=%0d function=%0d lane=%0d", row_id,fn,lane_id);
      end
      for (integer row = 0; row < TILES; row++)
        if (input_cycle[row] != row_load_cycle[row] + 5)
          $fatal(1, "row %0d BF16 Special beat was misaligned", row);
      if (input_seen != {TILES{1'b1}})
        $fatal(1, "not every Slice row consumed its BF16 beat");
    end
  endtask

  initial begin
    collide = $test$plusargs("LUT_COLLISION");
    clk = 1'b0;
    rst_n = 1'b0;
    run = 1'b0;
    local_issue_valid = '0;
    local_issue_instruction = '0;
    global_issue_valid = 1'b0;
    global_issue_instruction = '0;
    lut_config_valid = 1'b0;
    lut_config_bank = '0;
    lut_config_min = '0;
    lut_config_width = '0;
    lut_write_valid = 1'b0;
    lut_write_bank = '0;
    lut_write_address = '0;
    lut_write_k = '0;
    lut_write_b = '0;
    external_east_valid = '0;
    external_east_data = '0;
    active_direction = VXM_FLOW_LEFT_TO_RIGHT;
    row_data_valid = '0;

    run_direction(VXM_FLOW_LEFT_TO_RIGHT);
    run_direction(VXM_FLOW_RIGHT_TO_LEFT);
    $display("LPU_VXM_SLICE_BF16_SPECIAL_TB_PASS");
    $finish;
  end

  initial begin
    #100000;
    $fatal(1, "BF16 Special Slice timeout");
  end
endmodule
