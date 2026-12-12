// Queue-local packed Macro96 reader. PRIME walks the bounded image before
// START. Store one schedule per descriptor, not one event per repetition.
module lpu_sxm_fifo_frontend #(parameter T=4, ROT=0, DEPTH=256, CTX=256)(
 input wire clk,rst_n,wr,prime,run,last,input wire [16:0] addr,
 input wire [3:0] strb,input wire [95:0] data,input wire [31:0] cycle,
 output wire issue,ready,idle,output wire [15:0] op,output logic fault);
 localparam B=$clog2(T), SB=B<2?2:B;
 typedef struct packed {logic [31:0] start,ni,di,no_,do_;logic [15:0] operand;} ctx_t;
 ctx_t ctx[CTX],current;
 logic [95:0] im[DEPTH];logic sealed,stream_fmt,wide;
 logic [16:0] image_base;
 integer words,n,pc,pos,rems,repeat_n,nd,j,field;
 logic [21:0] dict[7];
 logic [31:0] base,ni,di,no_,do_,oi,ii;
 logic [63:0] previous_end;
 logic [15:0] operand;
 logic [1:0] shape;
 typedef enum logic [4:0] {LOAD,HEADER,DICTN,DICT,BASE,RUNLEN,TPL,OPER,SCHED,EXTD,
      DELTA,ESCAPE,EMIT,TAIL,ARMED} state_t;
 state_t st;
 // A field spans at most two adjacent words. Truncation is rejected via
 // pos/words before a decoded schedule is exposed to execution.
 wire [95:0] header=im[image_base];
 wire [95:0] lo=(pos/96<words)?im[image_base+pos/96]:'0;
 wire [95:0] hi=(pos/96+1<words)?im[image_base+pos/96+1]:'0;
 wire [95:0] bits=({hi,lo}>>(pos%96));
 wire [2:0] symbol=!bits[0]?0:!bits[1]?1:!bits[2]?2+bits[3]:4+{bits[3],bits[4]};
 wire [31:0] prefix=symbol==0?1:symbol==1?2:symbol<4?4:5;
 wire [63:0] span=64'(ni-1)*di, last_at=64'(base)+span+64'(no_-1)*do_;
 wire [31:0] delta=bits[0]?bits[32:1]:{10'b0,bits[22:1]};
 wire [16:0] runlen=bits[0]?17'd1+{1'b0,bits[16:1]}:17'd1;
 wire [31:0] ic={21'b0,bits[10:0]}+1, ig={24'b0,bits[18:11]}+1;
 assign ready=!fault && ((st==LOAD && !words)||st==ARMED);
 assign idle=!words || (st==ARMED && pc==n);
 always_comb begin current='0;if(pc<n && pc<CTX)current=ctx[pc];end
 wire [63:0] due=64'(current.start)+64'(ii)*current.di+64'(oi)*current.do_;
 assign issue=run && st==ARMED && !fault && pc<n && cycle==due;
 // bit 15 = local transpose; for rotate it is unused. Bits 14:13 = shift
 // for the LPU16/32 profiles. Payload does not encode physical mux polarity.
 assign op=current.operand;
 always_ff @(posedge clk or negedge rst_n)begin
   if(!rst_n)begin words<=0;image_base<=0;n<=0;pc<=0;pos<=0;ii<=0;oi<=0;fault<=0;sealed<=0;st<=LOAD;end
   else if(!fault)begin
     if(wr)begin
       if(st!=LOAD||sealed||(words!=0 && addr!=image_base+words)||addr>=DEPTH||strb!=7||run)fault<=1;
       else begin if(!words)image_base<=addr;im[addr]<=data;words<=words+1;sealed<=last;end
     end
     if(prime)begin if(st!=LOAD||!sealed||wr||run)fault<=1;else st<=HEADER;end
     if(st!=LOAD && pos>words*96)fault<=1;
     case(st)
       HEADER:begin
         pos<=96;rems<=header[27:4];stream_fmt<=header[28];
         if(header[95:29]!=0 || (header[3:0]!=7 && header[3:0]!=5))fault<=1;
         else if(!header[1])st<=ARMED;
         else if(header[27:4]==0)st<=TAIL;
         else if((ROT && !header[28])||header[27:4]>CTX)fault<=1;
         else st<=DICTN;
       end
       DICTN:begin nd<=bits[2:0];j<=0;pos<=pos+3;st<=bits[2:0]==0?BASE:DICT;end
       DICT:begin dict[j]<=bits[21:0];if(bits[35:22]!=0)fault<=1;
         pos<=pos+36;j<=j+1;if(j+1==nd)st<=BASE;end
       BASE:begin base<=bits[31:0];pos<=pos+32;st<=RUNLEN;end
       RUNLEN:begin repeat_n<=runlen;if(runlen>rems)fault<=1;
         pos<=pos+(bits[0]?17:1);st<=TPL;end
       TPL:begin wide<=bits[0];shape<=bits[2:1];pos<=pos+(bits[0]?1:3);st<=OPER;end
       OPER:begin
         if((!stream_fmt && bits[15:12]!=13) ||
            ((stream_fmt?bits[12]:1'b1) && (bits[4:0]==31||bits[10:6]==31)) ||
            (stream_fmt && (ROT?bits[13+:SB]>=T:bits[13+:SB]!=0)))fault<=1;
         operand<={stream_fmt && !ROT,stream_fmt?bits[14:13]:2'b0,stream_fmt?bits[12]:1'b1,bits[11:0]};
         pos<=pos+(stream_fmt?13+SB:16);ni<=1;di<=1;no_<=1;do_<=1;field<=0;
         st<=wide?EXTD:SCHED;
       end
       SCHED:begin
         case(shape)
           1:begin ni<=ic;di<=ig;if(bits[28:19]!=0)fault<=1;end
           2:begin no_<={23'b0,bits[8:0]}+1;do_<={17'b0,bits[23:9]}+1;if(bits[35:24]!=0)fault<=1;end
           3:begin ni<=ic;di<=ig;no_<={23'b0,bits[37:29]}+1;do_<=(ic-1)*ig+{17'b0,bits[52:38]}+1;
             if(bits[28:19]!=0||bits[64:53]!=0)fault<=1;end
           default:;
         endcase
         pos<=pos+(shape==0?0:shape==1?29:shape==2?36:65);
         st<=n==0?EMIT:DELTA;
       end
       EXTD:begin
         case(field)
           0:ni<=bits[31:0];1:di<=bits[31:0];3:no_<=bits[31:0];4:do_<=bits[31:0];
           6:if(bits[1:0]!=0)fault<=1;default:if(bits[31:0]!=0)fault<=1;
         endcase
         pos<=pos+(field==6?2:32);field<=field+1;if(field==6)st<=n==0?EMIT:DELTA;
       end
       DELTA:begin pos<=pos+prefix;
         if(symbol<nd)begin if(64'(base)+dict[symbol]>64'hffffffff)fault<=1;
           base<=base+dict[symbol];st<=EMIT;end
         else if(symbol==7)st<=ESCAPE;else fault<=1;
       end
       ESCAPE:begin
         if((bits[0]?bits[64:33]!=0:bits[36:23]!=0)||64'(base)+delta>64'hffffffff)fault<=1;
         base<=base+delta;pos<=pos+(bits[0]?65:37);st<=EMIT;
       end
       EMIT:begin
         if(ni==0||di==0||no_==0||do_==0||(no_>1 && do_<=span)||
            span>32'hffffffff || 64'(no_-1)*do_>32'hffffffff ||
            last_at>32'hffffffff||(n && base<=previous_end)||n>=CTX)fault<=1;
         else begin ctx[n]<={base,ni,di,no_,do_,operand};n<=n+1;previous_end<=last_at;
           rems<=rems-1;repeat_n<=repeat_n-1;st<=rems==1?TAIL:repeat_n==1?RUNLEN:DELTA;end
       end
       TAIL:begin if(words!=(pos+95)/96 || bits!=0)fault<=1;else st<=ARMED;end
       ARMED:if(run && pc<n)begin
         if(cycle>due)fault<=1;
         if(issue)begin if(ii+1<current.ni)ii<=ii+1;else begin ii<=0;
           if(oi+1<current.no_)oi<=oi+1;else begin oi<=0;pc<=pc+1;end end end
       end
       default:;
     endcase
   end
 end
endmodule
