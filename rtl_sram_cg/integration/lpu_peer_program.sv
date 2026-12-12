// Native-96, exclusive fixed-peer program frontend. The loader aperture carries
// unmodified physical words: q=0,1 TX(E,W); 2,3 RX(E,W); 4+global MEM bank.
// One entry per endpoint, one bank's ordered MEM iMEM. Execution and PRIME are
// separate; no external command/row/SR input can substitute for these iMEMs.
module lpu_peer_program #(parameter W=256, ROWS=8192,BANKS=104)(
 input logic clk_i,rst_ni,clear_i,halt_i,load_i,input logic control_i,
 input logic [7:0] queue_i,input logic [16:0] address_i,input logic [95:0] word_i,
 input logic last_i,complete_i,start_i,
 output logic configured_o,busy_o,fault_o,rx_only_ready_o,
 output logic [1:0] retired_o,output logic [2:0] retire_lane_o,output logic [4:0] retire_sr_o,
 input logic rx_valid_i,input logic [W-1:0] rx_data_i,output logic rx_ready_o,credit_o,
 output logic tx_valid_o,output logic [W-1:0] tx_data_o,input logic tx_ready_i,
 output logic req_o,write_o,hem_o,output logic [6:0] bank_o,output logic [4:0] sr_o,
 output logic [14:0] row_o,output logic [W-1:0] data_o,input logic ready_i,ret_i,err_i,input logic [W-1:0] read_i);
 import lpu_program_load_pkg::*;
 localparam STRIDE=lpu_pkg::MEM_BANKS_PER_HEMISPHERE;
 logic [95:0] tx_imem,rx_imem,mem_imem[0:4];
 logic [2:0] present,primed;logic tx_half,rx_half;logic [7:0] mq;
 logic [2:0] words;
 wire [1:0] dst=queue_i<2?0:(queue_i<4?1:2);
 wire tx=present[0],rx=present[1];
 assign configured_o=|present;
 assign hem_o=mq>=STRIDE;
 assign bank_o=hem_o?mq-STRIDE:mq;
 wire [2:0] head=tx?1:0;
 wire [95:0] hdr=mem_imem[head],wr=mem_imem[head+1],gap=mem_imem[head+2];
 wire [95:0] rd=mem_imem[0];
 wire [95:0] consumer=mem_imem[tx?4:3];
 wire follow=rx && words==head+4;
 function automatic logic mem_ok(input logic [95:0] m,input logic west);
   return m[95:32]==0 && m[31:17]<ROWS && m[16:11]==0 && m[10]==west &&
       m[4:0]==(west?5'd4:5'd0);
 endfunction
 // Only single-vector instructions with the canonical local propagation delay
 // are admitted. Stride is immaterial for count=1. Reject other timing
 // programs before any native request, rather than silently alter their ISA.
 wire [15:0] key=rx_imem[43:28]!=0 ? rx_imem[43:28]:{11'd0,rx_imem[11:7]};
 wire tx_ok=!tx || (tx_half==hem_o && tx_imem[95:12]==0 && tx_imem[3:0]=={hem_o,3'b000} &&
                      mem_ok(rd,0) && rd[9:5]==tx_imem[11:7]);
 wire rx_ok=!rx || (rx_half==hem_o && rx_imem[95:53]==0 && rx_imem[52]==bank_o[0] &&
          rx_imem[51:46]==bank_o[6:1] && rx_imem[45]==hem_o && rx_imem[44] &&
          rx_imem[27:12]==0 && rx_imem[3:0]=={hem_o,3'b100} &&
          hdr[95:88]==8'h06 && hdr[87:64]<16 && hdr[33:18]==key && hdr[17:0]==3 &&
          (bank_o/8)<lpu_pkg::MEM_BANKS_PER_HEMISPHERE/8-1 &&
          hdr[49:34]==lpu_pkg::MEM_BANKS_PER_HEMISPHERE/8-2-bank_o/8 &&
          mem_ok(wr,1) && wr[9:5]==rx_imem[11:7]);
 wire schedule_ok=(tx||rx) && present[2] && present==primed && bank_o<BANKS &&
        (words==head+(rx?2:0) || follow) && tx_ok && rx_ok &&
        (!follow || (gap[95:10]==0 && gap[1:0]==1 && gap[9:2]>=W/64 &&
                      mem_ok(consumer,0) && consumer[31:17]==wr[31:17]));
 // One posted vector belongs to this validated RX-only image (never TX or host).
 assign rx_only_ready_o=complete_i && present==3'b110 && schedule_ok && !fault_o;
 typedef enum logic[3:0]{IDLE,TX_REQ,TX_RET,TX_ACK,RX_POST,RX_REQ,RX_RET,
                         GAP_WAIT,READ_REQ,READ_RET} state_t;
 state_t state;
 logic [7:0] countdown;logic failed,killed;
 wire stopping=killed || halt_i;
 assign fault_o=failed || (configured_o && complete_i && !schedule_ok);
 assign busy_o=state!=IDLE;
 assign req_o=!stopping && (state==TX_REQ || state==RX_REQ || state==READ_REQ);
 assign write_o=state==RX_REQ || state==RX_RET;
 assign rx_ready_o=state==RX_POST;
 assign tx_valid_o=state==TX_ACK;
 assign credit_o=state==RX_REQ && (ready_i || stopping);
 wire consume=state==READ_REQ || state==READ_RET;
 assign sr_o=write_o?rx_imem[11:7]:(consume?consumer[9:5]:tx_imem[11:7]);
 assign row_o=write_o?wr[31:17]:(consume?consumer[31:17]:rd[31:17]);
 wire retire_tx=tx_valid_o && tx_ready_i && !stopping, retire_rx=state==RX_RET && ret_i && !err_i && !stopping;
 // One pulse per IQ entry, valid after link ACK (TX) or native return (RX).
 // Logical lane is command metadata, never a selector for a physical SR.
 assign retired_o={retire_rx,retire_tx};
 assign retire_lane_o=retire_rx?rx_imem[6:4]:tx_imem[6:4];
 assign retire_sr_o=retire_rx?rx_imem[11:7]:tx_imem[11:7];
 always_ff @(posedge clk_i or negedge rst_ni) begin
   if(!rst_ni)begin
     killed<=0;
     state<=IDLE;present<=0;primed<=0;words<=0;failed<=0;mq<=0;
   end else if(clear_i)begin
     killed<=0;
     state<=IDLE;present<=0;primed<=0;words<=0;failed<=0;mq<=0;
   end else begin
     if(busy_o && halt_i)killed<=1;
     if(load_i && control_i==PROGRAM_LOAD_WRITE)begin
       if(dst==0)begin tx_imem<=word_i;tx_half<=queue_i[0];end
       if(dst==1)begin rx_imem<=word_i;rx_half<=queue_i[0];end
       if(dst==2 && address_i<5)begin mem_imem[address_i[2:0]]<=word_i;mq<=queue_i-4;end
       if(last_i)begin present[dst]<=1;if(dst==2)words<=address_i+1'b1;end
     end
     if(load_i && control_i==PROGRAM_LOAD_PRIME)begin
       if(!present[dst] || primed[dst] || (dst==0 && queue_i[0]!=tx_half) ||
           (dst==1 && queue_i[0]!=rx_half) || (dst==2 && queue_i!=mq+4))failed<=1;
       else primed[dst]<=1;
     end
     case(state)
       IDLE:if(start_i && configured_o && schedule_ok && !stopping)state<=tx?TX_REQ:RX_POST;
       TX_REQ:if(stopping)state<=IDLE;else if(ready_i)state<=TX_RET;
       TX_RET:if(ret_i)begin tx_data_o<=read_i;failed<=err_i;state<=(err_i || stopping)?IDLE:TX_ACK;end
       // A presented TX must still handshake. A posted RX likewise consumes
       // and releases exactly one promised word. Neither is a successful
       // retirement when killed. Already accepted SRAM writes cannot roll back.
       TX_ACK:if(tx_ready_i)state<=rx && !stopping?RX_POST:IDLE;
       RX_POST:if(rx_valid_i)begin data_o<=rx_data_i;state<=RX_REQ;end
       RX_REQ:if(stopping)state<=IDLE;else if(ready_i)state<=RX_RET;
       RX_RET:if(ret_i)begin failed<=err_i;countdown<=gap[9:2];state<=!err_i && !stopping && follow?GAP_WAIT:IDLE;end
       GAP_WAIT:if(stopping)state<=IDLE;else if(countdown<=1)state<=READ_REQ;else countdown<=countdown-1'b1;
       READ_REQ:if(stopping)state<=IDLE;else if(ready_i)state<=READ_RET;
       READ_RET:if(ret_i)begin failed<=err_i;state<=IDLE;end
       default:state<=IDLE;
     endcase
   end
 end
endmodule
