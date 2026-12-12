`timescale 1ns/1ps

module ftlpu_sr_hemisphere_fabric_lane #(
  parameter integer COLUMNS         = 16,
  parameter integer SUPERLANES      = 4,
  parameter integer STREAMS         = 32,
  parameter integer LANES           = 8,
  parameter integer DATA_BITS       = 8,
  parameter integer LOCAL_PRODUCERS = 2,
  parameter integer LOCAL_CONSUMERS = 2
) (
  input  logic clk_i,
  input  logic rst_ni,
  input logic [(2*SUPERLANES*STREAMS)*LANES-1:0] boundary_valid_i,
  input  logic [2*SUPERLANES*STREAMS*LANES*DATA_BITS-1:0] boundary_data_i,
  output logic [(2*SUPERLANES*STREAMS)*LANES-1:0] boundary_valid_o,
  output logic [2*SUPERLANES*STREAMS*LANES*DATA_BITS-1:0] boundary_data_o,
  input logic [(2*COLUMNS*SUPERLANES*LOCAL_PRODUCERS*STREAMS)*LANES-1:0] inject_valid_i,
  input  logic [2*COLUMNS*SUPERLANES*LOCAL_PRODUCERS*STREAMS*LANES*DATA_BITS-1:0]
    inject_data_i,
  input logic [(2*COLUMNS*SUPERLANES*LOCAL_CONSUMERS*STREAMS)*LANES-1:0] consume_i,
  output logic [2*COLUMNS*SUPERLANES-1:0] collision_o,
  output logic [2*COLUMNS*SUPERLANES-1:0] invalid_consume_o,
  output logic [(2*COLUMNS*SUPERLANES*STREAMS)*LANES-1:0] state_valid_o,
  output logic [2*COLUMNS*SUPERLANES*STREAMS*LANES*DATA_BITS-1:0]
    state_data_o
);
`ifndef SYNTHESIS
  initial begin : check_parameters
    if (COLUMNS <= 0 || SUPERLANES <= 0 || STREAMS <= 0 || LANES <= 0 || DATA_BITS <= 0 || LOCAL_PRODUCERS <= 0 || LOCAL_CONSUMERS <= 0)
      $fatal(1, "%m dimensions and slot counts must be positive");
  end
`endif
  localparam integer BOUNDARY_VALID_BITS = (SUPERLANES * STREAMS) * LANES;
  localparam integer BOUNDARY_DATA_BITS =
    SUPERLANES * STREAMS * LANES * DATA_BITS;
  localparam integer DIRECTION_INJECT_VALID_BITS =
    (COLUMNS * SUPERLANES * LOCAL_PRODUCERS * STREAMS) * LANES;
  localparam integer DIRECTION_INJECT_DATA_BITS =
    COLUMNS * SUPERLANES * LOCAL_PRODUCERS * STREAMS * LANES * DATA_BITS;
  localparam integer DIRECTION_CONSUME_BITS =
    (COLUMNS * SUPERLANES * LOCAL_CONSUMERS * STREAMS) * LANES;
  localparam integer DIRECTION_STATUS_BITS = COLUMNS * SUPERLANES;
  localparam integer DIRECTION_STATE_VALID_BITS =
    (COLUMNS * SUPERLANES * STREAMS) * LANES;
  localparam integer DIRECTION_STATE_DATA_BITS =
    COLUMNS * SUPERLANES * STREAMS * LANES * DATA_BITS;

  generate
    for (genvar direction = 0; direction < 2; direction = direction + 1) begin : gen_direction
      ftlpu_sr_direction_fabric_lane #(
        .COLUMNS(COLUMNS),
        .SUPERLANES(SUPERLANES),
        .STREAMS(STREAMS),
        .LANES(LANES),
        .DATA_BITS(DATA_BITS),
        .LOCAL_PRODUCERS(LOCAL_PRODUCERS),
        .LOCAL_CONSUMERS(LOCAL_CONSUMERS),
        .DIRECTION(direction)
      ) u_direction (
        .clk_i,
        .rst_ni,
        .stream_valid_i(boundary_valid_i[
          direction*BOUNDARY_VALID_BITS +: BOUNDARY_VALID_BITS]),
        .stream_data_i(boundary_data_i[
          direction*BOUNDARY_DATA_BITS +: BOUNDARY_DATA_BITS]),
        .stream_valid_o(boundary_valid_o[
          direction*BOUNDARY_VALID_BITS +: BOUNDARY_VALID_BITS]),
        .stream_data_o(boundary_data_o[
          direction*BOUNDARY_DATA_BITS +: BOUNDARY_DATA_BITS]),
        .inject_valid_i(inject_valid_i[
          direction*DIRECTION_INJECT_VALID_BITS +:
          DIRECTION_INJECT_VALID_BITS]),
        .inject_data_i(inject_data_i[
          direction*DIRECTION_INJECT_DATA_BITS +:
          DIRECTION_INJECT_DATA_BITS]),
        .consume_i(consume_i[
          direction*DIRECTION_CONSUME_BITS +: DIRECTION_CONSUME_BITS]),
        .collision_o(collision_o[
          direction*DIRECTION_STATUS_BITS +: DIRECTION_STATUS_BITS]),
        .invalid_consume_o(invalid_consume_o[
          direction*DIRECTION_STATUS_BITS +: DIRECTION_STATUS_BITS]),
        .state_valid_o(state_valid_o[
          direction*DIRECTION_STATE_VALID_BITS +:
          DIRECTION_STATE_VALID_BITS]),
        .state_data_o(state_data_o[
          direction*DIRECTION_STATE_DATA_BITS +:
          DIRECTION_STATE_DATA_BITS])
      );
    end
  endgenerate
endmodule

module ftlpu_sr_hemisphere_fabric #(
  parameter integer COLUMNS         = 16,
  parameter integer SUPERLANES      = 4,
  parameter integer STREAMS         = 32,
  parameter integer LANES           = 8,
  parameter integer DATA_BITS       = 8,
  parameter integer LOCAL_PRODUCERS = 2,
  parameter integer LOCAL_CONSUMERS = 2
) (
  input  logic clk_i,
  input  logic rst_ni,
  input  logic [2*SUPERLANES*STREAMS-1:0] boundary_valid_i,
  input  logic [2*SUPERLANES*STREAMS*LANES*DATA_BITS-1:0] boundary_data_i,
  output logic [2*SUPERLANES*STREAMS-1:0] boundary_valid_o,
  output logic [2*SUPERLANES*STREAMS*LANES*DATA_BITS-1:0] boundary_data_o,
  input  logic [2*COLUMNS*SUPERLANES*LOCAL_PRODUCERS*STREAMS-1:0]
    inject_valid_i,
  input  logic [2*COLUMNS*SUPERLANES*LOCAL_PRODUCERS*STREAMS*LANES*DATA_BITS-1:0]
    inject_data_i,
  input  logic [2*COLUMNS*SUPERLANES*LOCAL_CONSUMERS*STREAMS-1:0]
    consume_i,
  output logic [2*COLUMNS*SUPERLANES-1:0] collision_o,
  output logic [2*COLUMNS*SUPERLANES-1:0] invalid_consume_o,
  output logic [2*COLUMNS*SUPERLANES*STREAMS-1:0] state_valid_o,
  output logic [2*COLUMNS*SUPERLANES*STREAMS*LANES*DATA_BITS-1:0]
    state_data_o
);
  // Segment inputs have one enable for the entire payload. Each stream can
  // therefore use one control cell whose data word contains all LANES in
  // their original order: payload[stream][lane][bit].
  localparam integer SEGMENT_BITS = LANES * DATA_BITS;

  ftlpu_sr_hemisphere_fabric_lane #(
    .COLUMNS(COLUMNS),
    .SUPERLANES(SUPERLANES),
    .STREAMS(STREAMS),
    .LANES(1),
    .DATA_BITS(SEGMENT_BITS),
    .LOCAL_PRODUCERS(LOCAL_PRODUCERS),
    .LOCAL_CONSUMERS(LOCAL_CONSUMERS)
  ) u_lane (
    .clk_i(clk_i),
    .rst_ni(rst_ni),
    .boundary_valid_i(boundary_valid_i),
    .boundary_data_i(boundary_data_i),
    .boundary_valid_o(boundary_valid_o),
    .boundary_data_o(boundary_data_o),
    .inject_valid_i(inject_valid_i),
    .inject_data_i(inject_data_i),
    .consume_i(consume_i),
    .collision_o(collision_o),
    .invalid_consume_o(invalid_consume_o),
    .state_valid_o(state_valid_o),
    .state_data_o(state_data_o)
  );

  // synopsys translate_off
`ifndef SYNTHESIS
  initial begin
    if (LANES <= 0 || DATA_BITS <= 0)
      $fatal(1, "%m LANES and DATA_BITS must be positive");
  end

  // Preserve the observation signals used by the existing simulation binds.
  // Each segment has one actual valid bit; these views expose it per lane.
  wire [2*SUPERLANES*STREAMS*LANES-1:0] lane_boundary_valid_o;
  wire [2*COLUMNS*SUPERLANES*STREAMS*LANES-1:0] lane_state_valid_o;
  for (genvar b = 0; b < 2*SUPERLANES*STREAMS; b++) begin : gen_boundary_monitor
    assign lane_boundary_valid_o[b*LANES +: LANES] = {LANES{boundary_valid_o[b]}};
  end
  for (genvar s = 0; s < 2*COLUMNS*SUPERLANES*STREAMS; s++) begin : gen_state_monitor
    assign lane_state_valid_o[s*LANES +: LANES] = {LANES{state_valid_o[s]}};
  end
`endif
  // synopsys translate_on
endmodule
