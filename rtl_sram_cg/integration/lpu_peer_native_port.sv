// Boundary-only fixed peer. A command owns one complete native MEM/SRF
// wave and its TX holding register or RX queue slot before tile zero.
module lpu_peer_native_port #(parameter W=256)(
 input logic clk_i,rst_ni,permit_i,layout_ok_i,abort_i,
 input logic cmd_valid_i,send_i,hem_i,input logic [6:0] bank_i,
 input logic [14:0] row_i,input logic [2:0] lane_i,input logic [4:0] sr_i,
 output logic ready_o,busy_o,result_o,error_o,input logic ack_i,
 output logic [2:0] lane_o,output logic [4:0] sr_o,
 input logic rx_valid_i,input logic [W-1:0] rx_data_i,
 output logic rx_ready_o,rx_credit_o,tx_valid_o,output logic [W-1:0] tx_data_o,input logic tx_ready_i,
 output logic req_o,write_o,hem_o,output logic [6:0] bank_o,output logic [14:0] row_o,
 output logic [W-1:0] payload_o,input logic ready_i,ret_i,err_i,input logic [W-1:0] data_i);
 typedef enum logic [2:0]{IDLE,RECEIVE,ISSUE,RETIRE,TRANSMIT,RESULT} phase_t;
 phase_t state;
 logic killed,failed,full,buffered;
 wire aborting=killed || abort_i;
 assign busy_o=state!=IDLE;
 assign ready_o=rst_ni && state==IDLE && permit_i;
 assign result_o=state==RESULT;
 assign error_o=failed || killed;
 assign rx_ready_o=state==RECEIVE && !full;
 assign req_o=state==ISSUE && !aborting && (!write_o || buffered);
 assign rx_credit_o=state==ISSUE && write_o && buffered && (aborting || ready_i);
 assign tx_valid_o=state==TRANSMIT;
 c2c_rx_ready_fifo #(.DEPTH(1),.BITS(W)) u_rx_fifo(.clk_i,.rst_ni,
   .enq_valid_i(rx_valid_i && rx_ready_o),.enq_payload_i(rx_data_i),
   .deq_pop_i(rx_credit_o),.deq_valid_o(buffered),.deq_payload_o(payload_o),.full_o(full),.empty_o(),.count_o());
 always_ff @(posedge clk_i or negedge rst_ni)
   if(!rst_ni)begin state<=IDLE;killed<=0;failed<=0;end
   else begin
     if(busy_o && state!=RESULT && abort_i) killed<=1;
     case(state)
       IDLE:if(cmd_valid_i && ready_o)begin
         killed<=0;failed<=!layout_ok_i;write_o<=!send_i;hem_o<=hem_i;bank_o<=bank_i;
         row_o<=row_i;sr_o<=sr_i;lane_o<=lane_i;
         state<=!layout_ok_i?RESULT:(send_i?ISSUE:RECEIVE);
       end
       // Once posted, consume exactly one promised word even after cancel;
       // do not reinterpret an old in-flight word under the next descriptor.
       RECEIVE:if(rx_valid_i && rx_ready_o)state<=ISSUE;
       ISSUE:if(aborting)state<=RESULT;else if(req_o && ready_i)state<=RETIRE;
       RETIRE:if(ret_i)begin
         failed<=err_i;
         if(write_o || err_i || aborting)state<=RESULT;
         else begin tx_data_o<=data_i;state<=TRANSMIT;end
       end
       TRANSMIT:if(tx_ready_i)state<=RESULT; // stable data/valid under backpressure
       RESULT:if(ack_i)state<=IDLE;
       default:state<=IDLE;
     endcase
   end
endmodule
