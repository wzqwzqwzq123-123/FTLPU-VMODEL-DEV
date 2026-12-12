// One hemisphere. MEM banks consume directly from their physical relay, while
// MXM/SXM consume the terminal port. Central VXM/Peer never enter the chain.
module lpu_product_program_relay #(parameter H=0, ACTIVE_COLUMNS=52, MXMS=2)(
 input wire clk_i,rst_ni,in_valid,output wire in_ready,input wire in_ctl,in_last,
 input wire [3:0] in_kind,in_strb,input wire [7:0] in_idx,input wire [16:0] in_addr,input wire [127:0] in_data,
 output wire fu_valid,input wire fu_ready,output wire fu_ctl,fu_last,output wire [3:0] fu_kind,fu_strb,
 output wire [7:0] fu_idx,output wire [16:0] fu_addr,output wire [127:0] fu_data,
 output wire [103:0] bank_valid,input wire [103:0] bank_ready,output wire [6:0] bank_ctl,bank_last,
 output wire [27:0] bank_strb,output wire [118:0] bank_addr,output wire [895:0] bank_data,
 output wire idle,fault);
 import lpu_program_load_pkg::*;
 wire bypass=in_kind==PROGRAM_TARGET_VXM || in_kind==PROGRAM_PEER_IMEM;
 wire chain_ready,tail_valid,tail_ctl,tail_last;
 wire [14:0] tail_key;
 wire [3:0] tail_strb; wire [16:0] tail_addr; wire [127:0] tail_data;
 assign in_ready=bypass?(!tail_valid && fu_ready):chain_ready;
 assign fu_valid=tail_valid || (bypass && in_valid);
 assign {fu_ctl,fu_kind,fu_idx,fu_addr,fu_strb,fu_data,fu_last}=tail_valid?
   {tail_ctl,endpoint_kind(tail_key),tail_key[7:0],tail_addr,tail_strb,tail_data,tail_last}:
   {in_ctl,in_kind,in_idx,in_addr,in_strb,in_data,in_last};
 lpu_program_distribute_relay_chain #(.HEMISPHERE_ID(H),.MXM_INSTANCES_PER_HEMISPHERE(MXMS)) chain (
   .clk_i,.rst_ni,.distributor_record_valid_i(in_valid && !bypass),.distributor_record_ready_o(chain_ready),
   .distributor_record_control_i(in_ctl),.distributor_record_data_i(in_data),.distributor_record_strb_i(in_strb),
   .distributor_record_scope_i(2'(H)),.distributor_record_destination_i(transfer_key(2'(H),in_kind,in_idx)),
   .distributor_record_imem_address_i(in_addr),.distributor_record_last_i(in_last),
   .mem_endpoint_valid_o(bank_valid),.mem_endpoint_ready_i(bank_ready),.mem_endpoint_control_o(bank_ctl),
   .mem_endpoint_data_o(bank_data),.mem_endpoint_strb_o(bank_strb),.mem_endpoint_scope_o(),.mem_endpoint_destination_o(),
   .mem_endpoint_imem_address_o(bank_addr),.mem_endpoint_last_o(bank_last),
   .outer_endpoint_valid_o(tail_valid),.outer_endpoint_ready_i(fu_ready),.outer_endpoint_control_o(tail_ctl),
   .outer_endpoint_data_o(tail_data),.outer_endpoint_strb_o(tail_strb),.outer_endpoint_scope_o(),
   .outer_endpoint_destination_o(tail_key),.outer_endpoint_imem_address_o(tail_addr),.outer_endpoint_last_o(tail_last),
   .relay_level_o(),.idle_o(idle),.fault_o(fault),.fault_code_o());
endmodule
