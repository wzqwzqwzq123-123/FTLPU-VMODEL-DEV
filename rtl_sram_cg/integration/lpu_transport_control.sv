// Product transport: lpu transport control.
`timescale 1ns/1ps
module lpu_transport_control #(
    parameter bit WAVE = 1'b0,
    parameter bit ENABLE_PEER = 1'b0,
    parameter bit ENABLE_STATIC_WEIGHTS = 1'b0
) (
    input wire clk_i,
    input wire rst_ni,
    input wire control_load_ready,
    input wire pending_peer_image,
    input wire loading_peer_image,
    input wire program_load_complete_o,
    input wire ip_config,
    input wire admit_epoch,
    input wire pidle,
    input wire program_running_o,
    input wire program_fault_o,
    input wire bg_active,
    input wire [1:0] leased,
    input wire page_pending,
    input wire page_armed,
    input wire ex_partial,
    input wire ex_busy,
    input wire expert_valid_i,
    input wire program_load_start_valid_i,
    input wire program_start_request_i,
    input wire start_wait,
    input wire dma_isolated_o,
    input wire peer_busy_o,
    input wire peer_link_drained_i,
    input wire peer_rx_valid_i,
    input wire peer_program_rx_armed_o,
    input wire ip_rx_only,
    input wire wave_live,
    input wire result_v,
    input wire dma_busy_o,
    input wire last_was_bg,
    input wire dma_result_valid_o,
    input wire cancel_transport,
    input wire host_ctx,
    input wire dctx,
    input wire bind_boundary,
    input wire sc_bind_ready,
    input wire data_slot,
    input wire give_peer,
    input wire bg,
    input wire bg_legal,
    input wire ordinary_ok,
    input wire endpoint_execution_drained,
    input wire program_dependencies_ready_i,
    input wire start_page_ready,
    input wire dma_result_error_o,
    input wire mem_hem,
    input wire [6:0] mem_bank,
    input wire peer_hem,
    input wire [6:0] peer_bank,
    input wire ip_busy,
    input wire peer_req,
    input wire peer_ready,
    input wire mem_req,
    input wire mem_ready,
    input wire native_ret,
    input wire peer_return,
    input wire data_return,
    input wire desc_fire,
    input wire dma_desc_valid_i,
    input wire dma_desc_ready_o,
    input wire program_reload_ack_o,
    output logic boundary_ok,
    output logic peer_epoch_clear,
    output logic axi_idle,
    output logic load_permitted,
    output logic data_enable,
    output logic start_permit
);

    // pidle alone is also high between LOAD start and its first AXI AR.
    // Before the first load control_load_ready is high; after acceptance
    // wait for the image, while preserving ordinary Program/Data AXI sharing.
    wire image_boundary=!WAVE || control_load_ready || program_load_complete_o;
    assign boundary_ok=image_boundary && !ip_config && admit_epoch && pidle && !program_running_o &&
        !program_fault_o && !bg_active && !(|leased) && !page_pending && !page_armed &&
        !ex_partial && !ex_busy && !expert_valid_i && !program_load_start_valid_i &&
        !program_start_request_i && !start_wait && !dma_isolated_o;
	assign peer_epoch_clear=!ENABLE_PEER || (!peer_busy_o && peer_link_drained_i && !peer_rx_valid_i);
	// LOAD and RELOAD always use live drain. For START only, a checked RX
    // slot can be pre-authorized before the peer exposes the current word.
    // The coordinator must own both epochs until completion or paired abort.
    wire peer_start_clear=peer_epoch_clear || (peer_program_rx_armed_o && ip_rx_only && !peer_busy_o);
    assign axi_idle=peer_epoch_clear && (!WAVE || (!wave_live && !result_v)) && pidle && !ex_busy && !ex_partial && !dma_busy_o && !dma_isolated_o &&
        !(last_was_bg && (dma_result_valid_o || (!cancel_transport && (page_pending || page_armed))));
    // Ordinary instruction prefetch is not an execution epoch switch. The
    // original shared-AXI protocol allows it during an ordinary descriptor
    // (the external master may withhold R until it sees the program AR).
    // Never use this exception for a Peer image, result, lease or live wave.
    wire ordinary_prefetch=dma_busy_o && !result_v && !ip_config && !pending_peer_image && !host_ctx &&
        !bg_active && !last_was_bg && !(|leased) && !page_pending && !page_armed &&
        !ex_busy && !ex_partial && !dma_isolated_o && !program_fault_o;
	assign load_permitted=admit_epoch && peer_epoch_clear && (!WAVE || (!wave_live && (!dctx || ordinary_prefetch))) && (!ENABLE_STATIC_WEIGHTS || (bind_boundary && sc_bind_ready));
    // Do not enter from the opposite direction after accepting the exclusive LOAD.
    wire loading_peer=WAVE && loading_peer_image;
    assign data_enable=admit_epoch && !loading_peer && data_slot && !give_peer && (!WAVE || bg || !program_load_start_valid_i) && !ex_partial && !page_pending && !page_armed &&
              (bg || (!start_wait && !program_start_request_i)) && !program_fault_o &&
	            (bg ? bg_legal && (program_running_o || endpoint_execution_drained) :
	                  ordinary_ok && !program_running_o && (endpoint_execution_drained || (WAVE && host_ctx)));
    assign start_permit=program_dependencies_ready_i && peer_start_clear && (!WAVE || (!wave_live && !result_v)) && (!ip_config || (!(|leased) && !ex_busy && !ex_partial && !result_v && !bg_active && !page_pending && !page_armed)) && start_page_ready && admit_epoch && !dma_busy_o && !program_fault_o &&
		   !(dma_result_valid_o && dma_result_error_o);
`ifndef SYNTHESIS
    if(WAVE) always @(posedge clk_i) if(rst_ni)begin
        assert(!(host_ctx && dctx && {mem_hem,mem_bank}=={peer_hem,peer_bank})) else $fatal(1,"bank alias");
        assert(!(ip_busy && (wave_live || dctx || host_ctx))) else $fatal(1,"program overlaps transport");
        assert(!(peer_req && peer_ready && mem_req && mem_ready)) else $fatal(1,"double wave");
        if(native_ret && !ip_busy)assert(wave_live && (peer_return ^ data_return)) else $fatal(1,"orphan return");
        if(!bg)assert(desc_fire==(dma_desc_valid_i && dma_desc_ready_o)) else $fatal(1,"hidden descriptor");
        if(program_reload_ack_o)assert(!dctx && !peer_busy_o && !wave_live) else $fatal(1,"reload live");
    end
`endif
endmodule
