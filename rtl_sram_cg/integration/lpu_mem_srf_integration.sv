`timescale 1ns/1ps

// Phase 2A standalone MEM/SRF data-plane integration variant.
//
// The adapter in this module is purely combinational.  The authoritative SRF
// owns all stream state; MEM only observes current boundary state and produces
// consume/inject candidates.  MEM uses two independent local candidate slots (Q06=A).
module lpu_mem_srf_integration #(
  parameter bit HAS_FU_RETURN = 0, HAS_WRITETAP = 0,
  parameter integer MEM_SLICES           = 52,
  parameter integer MEM_SLICES_PER_GROUP = 4,
  parameter integer MEM_DEPTH_ROWS       = 32768,
  parameter integer COLUMNS              = 16,
  parameter integer SUPERLANES           = 4,
  parameter integer STREAMS              = 32,
  parameter integer SEGMENT_BITS         = 64,
  parameter integer LOCAL_PRODUCERS      = 2,
  parameter integer LOCAL_CONSUMERS      = 2,
  parameter integer P_LPU_PROFILE        = 0,
  parameter integer MEM_ACTIVE_ROWS      = MEM_DEPTH_ROWS,
  localparam integer F = P_LPU_PROFILE == 0 ? MEM_SLICES : 52,
  localparam integer G = P_LPU_PROFILE == 0 ? MEM_SLICES_PER_GROUP : 4,
  localparam integer T = P_LPU_PROFILE == 0 ? SUPERLANES : lpu_native_config_pkg::tile_rows(P_LPU_PROFILE),
  localparam integer P = P_LPU_PROFILE == 0 ? MEM_DEPTH_ROWS : lpu_native_config_pkg::mem_depth_rows(P_LPU_PROFILE),
  localparam integer E = P_LPU_PROFILE == 0 ? MEM_ACTIVE_ROWS : P
) (
  input  logic clk_i,
  input  logic rst_ni,

  input wire [T*32-1:0] wt_valid_i,
  input wire [T*2048-1:0] wt_data_i,
  input wire [4*T-1:0] wt_target_i,
  output wire [32*T-1:0] wt_sample_valid_o,
  output wire [3:0] wt_busy_o,wt_fault_o,

  // Native MEM command issue interface: one 32-bit command per {slice,bank}.
  input  logic [F*2-1:0]    bank_issue_valid_i,
  input  logic [F*2*32-1:0] bank_issue_i,

  // SXM has already registered the reverse hop from the MXM edge. Insert at
  // the outermost MEM boundary, not the input of the entire SR fabric.
  input wire [T*STREAMS-1:0] fu_return_valid_i,
  input wire [T*STREAMS*SEGMENT_BITS-1:0] fu_return_data_i,

  // External SRF hemisphere boundaries.  Direction 0 is East and direction 1
  // is West.  Each valid bit describes one complete 64-bit segment.
  input  logic [2*T*STREAMS-1:0] boundary_valid_i,
  input  logic [2*T*STREAMS*SEGMENT_BITS-1:0]
    boundary_data_i,
  output logic [2*T*STREAMS-1:0] boundary_valid_o,
  output logic [2*T*STREAMS*SEGMENT_BITS-1:0]
    boundary_data_o,

  // Observation ports used by the standalone integration verification.
  output logic [2*COLUMNS*T*STREAMS-1:0] state_valid_o,
  output logic [2*COLUMNS*T*STREAMS*SEGMENT_BITS-1:0]
    state_data_o,
  output logic [(F/G+1)*(2*STREAMS*T)-1:0]
    mem_boundary_consume_o,
  output logic [F*2*T-1:0] normal_write_committed_o,
  output logic [F*2*T-1:0] mem_producer_valid_o,
  output logic [F*2*T*SEGMENT_BITS-1:0] mem_producer_data_o,
  output logic [F*2*T-1:0] mem_producer_direction_o,
  output logic [F*2*T*5-1:0] mem_producer_stream_o,
  output logic [F*2*T*4-1:0] mem_producer_boundary_o,
  output logic [2*COLUMNS*T-1:0] srf_collision_o,
  output logic [2*COLUMNS*T-1:0] srf_invalid_consume_o,
  output logic [F*2*T-1:0] mem_internal_collision_o,
  output logic [F*2-1:0] mem_bank_fault_valid_o,
  output logic mem_fault_valid_o,
  output logic mem_busy_o
);
  localparam integer DIRECTIONS = 2;
  localparam integer MEM_GROUPS = F / G;
  localparam integer MEM_BOUNDARIES = MEM_GROUPS + 1;
  localparam integer MEM_PRODUCERS = F * 2 * T;
  localparam integer SRF_STATE_CELLS =
    DIRECTIONS * COLUMNS * T * STREAMS;
  localparam integer SRF_INJECT_CELLS =
    DIRECTIONS * COLUMNS * T * LOCAL_PRODUCERS * STREAMS;
  localparam integer SRF_CONSUME_CELLS =
    DIRECTIONS * COLUMNS * T * LOCAL_CONSUMERS * STREAMS;

  logic [MEM_BOUNDARIES*(2*STREAMS*T)-1:0] mem_boundary_state_valid;
  logic [MEM_BOUNDARIES*(2*STREAMS*T)*SEGMENT_BITS-1:0]
    mem_boundary_state_data;
  logic [MEM_BOUNDARIES*MEM_PRODUCERS-1:0]
    unused_external_collision;
  logic [F*2*3-1:0] mem_bank_fault_code;
  logic [F*2-1:0] mem_bank_fault_tile_valid;
  logic [F*2*((T>1)?$clog2(T):1)-1:0] mem_bank_fault_tile_id;
  logic [F*2*15-1:0] mem_bank_fault_row;
  logic [MEM_GROUPS-1:0] mem_group_fault_valid;
  logic [MEM_GROUPS-1:0] mem_group_busy;

  logic [SRF_INJECT_CELLS-1:0] srf_inject_valid;
  logic [SRF_INJECT_CELLS*SEGMENT_BITS-1:0] srf_inject_data;
  logic [SRF_CONSUME_CELLS-1:0] srf_consume;

  for(genvar g=0;g<4;g++)begin:g_wt_group
    if(HAS_WRITETAP && g<MEM_GROUPS)begin
      assign wt_busy_o[g]=mem_group_busy[MEM_GROUPS-1-g];
      assign wt_fault_o[g]=mem_group_fault_valid[MEM_GROUPS-1-g];
      for(genvar b=0;b<8;b++)for(genvar t=0;t<T;t++)
        assign wt_sample_valid_o[(8*g+b)*T+t]=state_valid_o[((COLUMNS+MEM_GROUPS-g)*T+t)*32+8*g+b];
    end else begin
      assign wt_busy_o[g]=0;
      assign wt_fault_o[g]=0;
      assign wt_sample_valid_o[g*8*T+:8*T]='0;
    end
  end

  integer boundary;
  integer direction;
  integer superlane;
  integer stream;
  integer mem_cell;
  integer srf_cell;
  integer srf_slot_cell;

  // Static format and slot conversion.  There is deliberately no register,
  // queue, arbitration, or collision-feedback path in this adapter.
  always_comb begin
    mem_boundary_state_valid = '0;
    mem_boundary_state_data = '0;
    unused_external_collision = '0;
    srf_consume = '0;

    // boundary b maps directly to sreg column b.  A MEM boundary cell is
    // ordered {direction,stream,superlane}; SRF is
    // {direction,column,superlane,stream}.
    for (boundary = 0; boundary < MEM_BOUNDARIES; boundary = boundary + 1) begin
      for (direction = 0; direction < DIRECTIONS; direction = direction + 1) begin
        for (stream = 0; stream < STREAMS; stream = stream + 1) begin
          for (superlane = 0; superlane < T;
               superlane = superlane + 1) begin
            mem_cell = boundary*(2*STREAMS*T) + (direction*STREAMS + stream)*T + superlane;
            srf_cell = ((direction*COLUMNS + boundary)*T +
                        superlane)*STREAMS + stream;
            mem_boundary_state_valid[mem_cell] = state_valid_o[srf_cell];
            mem_boundary_state_data[mem_cell*SEGMENT_BITS +: SEGMENT_BITS] =
              state_data_o[srf_cell*SEGMENT_BITS +: SEGMENT_BITS];

            // MEM consumes complete segments through SRF consumer slot 0.
            srf_slot_cell = ((((direction*COLUMNS + boundary)*T +
                              superlane)*LOCAL_CONSUMERS)*STREAMS) + stream;
            srf_consume[srf_slot_cell] =
              mem_boundary_consume_o[mem_cell];
          end
        end
      end
    end

    if(HAS_WRITETAP)for(integer t=0;t<T;t++)for(integer b=0;b<32;b++)begin
      if(b/8<MEM_GROUPS)begin
        srf_slot_cell=(((COLUMNS+MEM_GROUPS-b/8)*T+t)*LOCAL_CONSUMERS+1)*STREAMS+b;
        srf_consume[srf_slot_cell]=wt_target_i[(b/8)*T+t] && wt_sample_valid_o[b*T+t];
      end
    end

  end

  // Each directed boundary is written by at most one MEM group. Keep the
  // original ascending {slice, bank} order independently for every stream.
  for (genvar d = 0; d < 2; d++) begin : gen_direction
    for (genvar b = 0; b < COLUMNS; b++) begin : gen_column
      localparam integer GROUP_ID = d == 0 ? b - 1 : b;
      for (genvar t = 0; t < T; t++) begin : gen_tile
        for (genvar s = 0; s < STREAMS; s++) begin : gen_stream
          localparam integer SLOT0 = (((d*COLUMNS + b)*T + t)*LOCAL_PRODUCERS)*STREAMS + s;
          if (GROUP_ID >= 0 && GROUP_ID < MEM_GROUPS) begin : gen_mem
            wire [2*G-1:0] bank_hit;
            wire [2*G*SEGMENT_BITS-1:0] payloads;
            for (genvar k = 0; k < 2*G; k++) begin : gen_bank
              localparam integer SRC = (GROUP_ID*2*G + k)*T + t;
              assign bank_hit[k] = mem_producer_valid_o[SRC] &&
                                  mem_producer_direction_o[SRC] == d &&
                                  mem_producer_stream_o[SRC*5 +: 5] == s;
              assign payloads[k*SEGMENT_BITS +: SEGMENT_BITS] =
                  mem_producer_data_o[SRC*SEGMENT_BITS +: SEGMENT_BITS];
            end
            logic [1:0] occupied;
            logic [SEGMENT_BITS-1:0] first_word, second_word;
            always_comb begin
              occupied = '0;
              first_word = '0;
              second_word = '0;
              for (int k = 0; k < 2*G; k++) begin
                if (bank_hit[k]) begin
                  if (!occupied[0]) begin
                    occupied[0] = 1'b1;
                    first_word = payloads[k*SEGMENT_BITS +: SEGMENT_BITS];
                  end else if (!occupied[1]) begin
                    occupied[1] = 1'b1;
                    second_word = payloads[k*SEGMENT_BITS +: SEGMENT_BITS];
                  end
                end
              end
            end
            assign srf_inject_valid[SLOT0] = occupied[0];
            assign srf_inject_valid[SLOT0 + STREAMS] = occupied[1];
            assign srf_inject_data[SLOT0*SEGMENT_BITS +: SEGMENT_BITS] = first_word;
            assign srf_inject_data[(SLOT0 + STREAMS)*SEGMENT_BITS +: SEGMENT_BITS] = second_word;
          end else begin : gen_non_mem
            if (d == 1 && b == MEM_GROUPS && HAS_FU_RETURN) begin : gen_fu
              assign srf_inject_valid[SLOT0] = fu_return_valid_i[t*STREAMS+s];
              assign srf_inject_data[SLOT0*SEGMENT_BITS +: SEGMENT_BITS] =
                  fu_return_data_i[(t*STREAMS+s)*SEGMENT_BITS +: SEGMENT_BITS];
            end else if (d == 1 && b == MEM_GROUPS+1 && HAS_WRITETAP) begin : gen_wt
              assign srf_inject_valid[SLOT0] = wt_valid_i[t*32+s];
              assign srf_inject_data[SLOT0*SEGMENT_BITS +: SEGMENT_BITS] =
                  wt_data_i[(t*32+s)*SEGMENT_BITS +: SEGMENT_BITS];
            end else begin : gen_unused
              assign srf_inject_valid[SLOT0] = 1'b0;
              assign srf_inject_data[SLOT0*SEGMENT_BITS +: SEGMENT_BITS] = '0;
            end
            assign srf_inject_valid[SLOT0+STREAMS] = 1'b0;
            assign srf_inject_data[(SLOT0+STREAMS)*SEGMENT_BITS +: SEGMENT_BITS] = '0;
          end
          for (genvar p = 2; p < LOCAL_PRODUCERS; p++) begin : gen_spare
            assign srf_inject_valid[SLOT0+p*STREAMS] = 1'b0;
            assign srf_inject_data[(SLOT0+p*STREAMS)*SEGMENT_BITS +: SEGMENT_BITS] = '0;
          end
        end
      end
    end
  end

  ftlpu_sr_hemisphere_fabric #(
    .COLUMNS(COLUMNS),
    .SUPERLANES(T),
    .STREAMS(STREAMS),
    .LANES(8),
    .DATA_BITS(8),
    .LOCAL_PRODUCERS(LOCAL_PRODUCERS),
    .LOCAL_CONSUMERS(LOCAL_CONSUMERS)
  ) u_srf (
    .clk_i,
    .rst_ni,
    .boundary_valid_i,
    .boundary_data_i,
    .boundary_valid_o,
    .boundary_data_o,
    .inject_valid_i(srf_inject_valid),
    .inject_data_i(srf_inject_data),
    .consume_i(srf_consume),
    .collision_o(srf_collision_o),
    .invalid_consume_o(srf_invalid_consume_o),
    .state_valid_o,
    .state_data_o
  );

  mem_hemisphere #(
    .P_MEM_SLICES_PER_HEMI(F),
    .P_MEM_SLICES_PER_GROUP(G),
    .P_MEM_BANK_DEPTH_ROWS(P),
    .P_SLICE_FAULT_CODE_BITS(3),
    .P_TILE_ROWS(T),
    .P_MEM_ACTIVE_ROWS(E)
  ) u_mem (
    .clk_i,
    .rst_ni,
    .bank_issue_valid_i,
    .bank_issue_i,
    .boundary_state_valid_i(mem_boundary_state_valid),
    .boundary_state_data_i(mem_boundary_state_data),
    .external_producer_collision_i(unused_external_collision),
    .boundary_consume_o(mem_boundary_consume_o),
    .normal_write_committed_o,
    .producer_valid_o(mem_producer_valid_o),
    .producer_data_o(mem_producer_data_o),
    .producer_stream_dir_o(mem_producer_direction_o),
    .producer_stream_idx_o(mem_producer_stream_o),
    .producer_boundary_o(mem_producer_boundary_o),
    .internal_mem_collision_o(mem_internal_collision_o),
    .bank_fault_valid_o(mem_bank_fault_valid_o),
    .bank_fault_code_o(mem_bank_fault_code),
    .bank_fault_tile_valid_o(mem_bank_fault_tile_valid),
    .bank_fault_tile_id_o(mem_bank_fault_tile_id),
    .bank_fault_row_o(mem_bank_fault_row),
    .group_fault_valid_o(mem_group_fault_valid),
    .hemisphere_fault_valid_o(mem_fault_valid_o),
    .group_busy_o(mem_group_busy),
    .hemisphere_busy_o(mem_busy_o)
  );

`ifndef SYNTHESIS
  initial begin
    if (!lpu_native_config_pkg::profile_valid(P_LPU_PROFILE))
      $fatal(1, "illegal MEM P_LPU_PROFILE");
    if ((F % G) != 0 ||
        MEM_BOUNDARIES > 14 || COLUMNS != 16 || (T != 2 && T != 4 && T != 8) ||
        STREAMS != 32 || SEGMENT_BITS != 64 || LOCAL_PRODUCERS < 2 ||
        LOCAL_CONSUMERS < (HAS_WRITETAP?2:1)) begin
      $fatal(1, "lpu_mem_srf_integration parameter contract violation");
    end
  end
`endif
endmodule
