// Product transport: lpu peer subsystem.
`timescale 1ns/1ps
module lpu_peer_subsystem #(
    parameter bit RING_ONLY=0,
    parameter bit ENABLE_PEER = 1'b0,
    parameter integer T = 4,
    parameter integer W = 256,
    parameter integer NATIVE_MEM_ROWS = 8192,
    parameter integer ACTIVE_MEM_COLUMNS = 52
) (
    input wire clk_i,
    input wire rst_ni,
    input wire admit_epoch,
    input wire program_cancel_valid_i,
    input wire program_reset_i,
    input wire program_reload_ack_o,
    input wire program_fault_o,
    input wire program_start_ack_o,
    input wire endpoint_started,
    input wire program_load_start_valid_i,
    input wire program_load_start_ready_o,
    input wire peer_program_rx_arm_i,
    input wire program_ready_o,
    input wire peer_epoch_clear,
    input wire dma_busy_o,
    input wire result_v,
    input wire ex_busy,
    input wire ex_partial,
    input wire bg_active,
    input wire [1:0] leased,
    input wire page_pending,
    input wire page_armed,
    input wire endpoint_execution_drained,
    input wire cancel_transport,
    input wire [1:0] endpoint_load_valid,
    input wire [1:0] endpoint_load_ready,
    input wire [7:0] endpoint_load_target_kind,
    input wire [1:0] endpoint_load_control,
    input wire [15:0] endpoint_load_queue_id,
    input wire [255:0] endpoint_load_data,
    input wire [1:0] endpoint_load_last,
    input wire [33:0] endpoint_load_imem_address,
    input wire program_load_complete_o,
    input wire peer_rx_valid_i,
    input wire [W-1:0] peer_rx_data_i,
    input wire peer_tx_ready_i,
    input wire program_native_ready,
    input wire program_return,
    input wire program_error,
    input wire [W-1:0] mem_q,
    input wire permit,
    input wire [6:0] peer_bank_i,
    input wire [14:0] peer_row_i,
    input wire program_cancel_ready_o,
    input wire peer_cmd_valid_i,
    input wire peer_send_i,
    input wire peer_hem_i,
    input wire [2:0] peer_lane_i,
    input wire [4:0] peer_sr_i,
    input wire peer_result_ready_i,
    input wire peer_ready,
    input wire peer_return,
    input wire native_err,
    output logic peer_program_rx_armed_o,
    output logic ip_rx_only,
    output logic peer_busy_o,
    output logic peer_tx_valid_o,
    output logic [W-1:0] peer_tx_data_o,
    output logic peer_rx_ready_o,
    output logic peer_rx_credit_o,
    output logic ip_config,
    output logic ip_busy,
    output logic ip_fault,
    output logic [1:0] peer_program_retired_o,
    output logic [2:0] peer_program_lane_o,
    output logic [4:0] peer_program_sr_o,
    output logic ip_req,
    output logic ip_write,
    output logic ip_hem,
    output logic [6:0] ip_bank,
    output logic [4:0] ip_sr,
    output logic [14:0] ip_row,
    output logic [W-1:0] ip_data,
    output logic peer_cmd_ready_o,
    output logic peer_result_o,
    output logic peer_error_o,
    output logic [2:0] peer_result_lane_o,
    output logic [4:0] peer_result_sr_o,
    output logic peer_req,
    output logic peer_write,
    output logic peer_hem,
    output logic [6:0] peer_bank,
    output logic [14:0] peer_row,
    output logic [W-1:0] peer_payload
);
    wire ip_txv,ip_rxr,ip_credit;
    wire [W-1:0] ip_txd;
    if(ENABLE_PEER) begin : g_peer
      always_ff @(posedge clk_i or negedge rst_ni)begin
        if(!rst_ni)peer_program_rx_armed_o<=0;
        else if(!admit_epoch || program_cancel_valid_i || program_reset_i ||
            program_reload_ack_o || program_fault_o || program_start_ack_o || endpoint_started ||
            (program_load_start_valid_i && program_load_start_ready_o))peer_program_rx_armed_o<=0;
        else if(peer_program_rx_arm_i && program_ready_o && ip_rx_only && peer_epoch_clear &&
            !dma_busy_o && !result_v && !ex_busy && !ex_partial && !bg_active &&
            !(|leased) && !page_pending && !page_armed && endpoint_execution_drained)
          peer_program_rx_armed_o<=1;
      end
      logic host_busy,host_txv,host_rxr,host_credit;logic [W-1:0] host_data;
      assign peer_busy_o=host_busy || ip_busy;
      assign peer_tx_valid_o=ip_busy?ip_txv:host_txv;
      assign peer_tx_data_o=ip_busy?ip_txd:host_data;
      assign peer_rx_ready_o=ip_busy?ip_rxr:host_rxr;
      assign peer_rx_credit_o=ip_busy?ip_credit:host_credit;
      lpu_peer_program #(.W(W),.ROWS(NATIVE_MEM_ROWS),.BANKS(2*ACTIVE_MEM_COLUMNS)) u_program(
        .clk_i,.rst_ni,.clear_i(program_reload_ack_o),.halt_i(cancel_transport || program_fault_o),
        .load_i(!RING_ONLY && endpoint_load_valid[0] && endpoint_load_ready[0] &&
                endpoint_load_target_kind[3:0]==lpu_program_load_pkg::PROGRAM_PEER_IMEM),
        .control_i(endpoint_load_control[0]),.queue_i(endpoint_load_queue_id[7:0]),
        .word_i(endpoint_load_data[95:0]),.last_i(endpoint_load_last[0]),
        .address_i(endpoint_load_imem_address[16:0]),.complete_i(program_load_complete_o),.start_i(program_start_ack_o),
        .rx_only_ready_o(ip_rx_only),.configured_o(ip_config),.busy_o(ip_busy),.fault_o(ip_fault),
        .retired_o(peer_program_retired_o),.retire_lane_o(peer_program_lane_o),.retire_sr_o(peer_program_sr_o),
        .rx_valid_i(peer_rx_valid_i),.rx_data_i(peer_rx_data_i),.rx_ready_o(ip_rxr),.credit_o(ip_credit),
        .tx_valid_o(ip_txv),.tx_data_o(ip_txd),.tx_ready_i(peer_tx_ready_i),
        .req_o(ip_req),.write_o(ip_write),.hem_o(ip_hem),.bank_o(ip_bank),.sr_o(ip_sr),
        .row_o(ip_row),.data_o(ip_data),.ready_i(program_native_ready),.ret_i(program_return),.err_i(program_error),.read_i(mem_q));
      if(T!=2 && T!=4) initial $fatal(1,"decoded Peer validated geometry is T=2 or T=4");
      lpu_peer_native_port #(.W(W)) u_peer(.clk_i,.rst_ni,.permit_i(permit),
        .layout_ok_i(peer_bank_i<2*ACTIVE_MEM_COLUMNS && peer_row_i<NATIVE_MEM_ROWS),
        .abort_i(!RING_ONLY && (cancel_transport || program_fault_o || (program_cancel_valid_i && program_cancel_ready_o))),
        .cmd_valid_i(peer_cmd_valid_i),.send_i(peer_send_i),.hem_i(peer_hem_i),
        .bank_i(peer_bank_i),.row_i(peer_row_i),.lane_i(peer_lane_i),.sr_i(peer_sr_i),
        .ready_o(peer_cmd_ready_o),.busy_o(host_busy),.result_o(peer_result_o),
        .error_o(peer_error_o),.ack_i(peer_result_ready_i),.lane_o(peer_result_lane_o),.sr_o(peer_result_sr_o),
        .rx_valid_i(peer_rx_valid_i),.rx_data_i(peer_rx_data_i),.rx_ready_o(host_rxr),
        .rx_credit_o(host_credit),.tx_valid_o(host_txv),.tx_data_o(host_data),.tx_ready_i(peer_tx_ready_i),
        .req_o(peer_req),.write_o(peer_write),.hem_o(peer_hem),.bank_o(peer_bank),.row_o(peer_row),
        .payload_o(peer_payload),.ready_i(peer_ready),.ret_i(peer_return),.err_i(peer_return && native_err),.data_i(mem_q));
    end else begin : g_no_peer
      assign {ip_rx_only,peer_program_rx_armed_o}=0;
      assign {peer_program_retired_o,peer_program_lane_o,peer_program_sr_o}='0;
      assign {ip_config,ip_busy,ip_fault,ip_req,ip_write,ip_hem,ip_txv,ip_rxr,ip_credit,ip_sr,ip_bank,ip_row,ip_data,ip_txd}='0;
      assign {peer_busy_o,peer_cmd_ready_o,peer_result_o,peer_error_o,peer_result_lane_o,
        peer_result_sr_o,peer_rx_ready_o,peer_rx_credit_o,peer_tx_valid_o,peer_tx_data_o,
        peer_req,peer_write,peer_hem,peer_bank,peer_row,peer_payload}='0;
    end
endmodule
