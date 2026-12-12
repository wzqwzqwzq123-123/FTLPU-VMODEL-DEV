// Product transport: lpu transport context admission.
`timescale 1ns/1ps
module lpu_transport_context_admission #(
    parameter bit WAVE = 1'b0
) (
    input wire clk_i,
    input wire rst_ni,
    input wire dma_busy_o,
    input wire result_v,
    input wire peer_busy_o,
    input wire ip_busy,
    input wire dma_hem_i,
    input wire [6:0] dma_bank_i,
    input wire peer_hem_i,
    input wire [6:0] peer_bank_i,
    input wire mem_hem,
    input wire [6:0] mem_bank,
    input wire peer_hem,
    input wire [6:0] peer_bank,
    input wire boundary_ok,
    input wire endpoint_execution_drained,
    input wire peer_cmd_valid_i,
    input wire bg,
    input wire dma_indexed_i, index_work,
    input wire peer_cmd_ready_o,
    input wire dma_desc_valid_i,
    input wire dma_desc_ready_o,
    input wire last_was_bg,
    output logic dctx,
    output logic host_ctx,
    output logic same_input,
    output logic context_turn,
    output logic give_peer,
    output logic data_slot,
    output logic permit
);

    assign dctx=dma_busy_o || result_v;
    assign host_ctx=peer_busy_o && !ip_busy;
    assign same_input={dma_hem_i,dma_bank_i}=={peer_hem_i,peer_bank_i};
    wire same_dctx={mem_hem,mem_bank}=={peer_hem_i,peer_bank_i};
    wire same_pctx={dma_hem_i,dma_bank_i}=={peer_hem,peer_bank};
    wire peer_candidate=boundary_ok && endpoint_execution_drained && !host_ctx && !dctx;
    assign give_peer=WAVE && context_turn && peer_candidate && peer_cmd_valid_i && same_input && !bg && !dma_indexed_i;
    assign data_slot=!peer_busy_o || (WAVE && host_ctx && !bg && !dma_indexed_i && !same_pctx && boundary_ok);
    always_ff @(posedge clk_i or negedge rst_ni)
      if(!rst_ni)context_turn<=0;
      else if(peer_cmd_valid_i && peer_cmd_ready_o)context_turn<=0;
      else if(dma_desc_valid_i && dma_desc_ready_o && !bg)context_turn<=1;
      // Legacy serializes endpoints. Wave mode compares live and incoming
      // bank keys; static and loader boundaries take precedence in both.
      assign permit=boundary_ok && (endpoint_execution_drained || (WAVE && dctx)) &&
        (WAVE ? ((!dctx || (!same_dctx && !last_was_bg && !index_work)) &&
                  (!dma_desc_valid_i || (!bg && (dctx || (!dma_indexed_i && (!same_input || give_peer))))))
              : (!dctx && !dma_desc_valid_i));
endmodule
