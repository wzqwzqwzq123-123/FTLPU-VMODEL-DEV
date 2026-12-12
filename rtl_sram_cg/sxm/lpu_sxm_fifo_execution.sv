// Fixed-latency SR pipeline. Bubbles shift like data. Only valid bits reset.
module lpu_sxm_delay #(parameter W=1,D=1)(
  input wire clk,rst_n,ce,v, input wire [W-1:0] x, output wire vo,output wire [W-1:0] y);
  if(D==0) begin assign vo=v; assign y=x; end else begin
    logic [D-1:0] valid;
    logic [W-1:0] data[D];
    always_ff @(posedge clk or negedge rst_n)
      if(!rst_n) valid<='0; else if(ce) valid<=(valid<<1)|D'(v);
    always_ff @(posedge clk) if(ce)begin
      if(v)data[0]<=x;
      for(int j=1;j<D;j++)if(valid[j-1])data[j]<=data[j-1];
    end
    assign vo=valid[D-1]; assign y=data[D-1];
  end
endmodule

// ISA stream selectors: E0..31, W0..31. Two independent issue queues:
// transpose (full FIFO or local 8x8) and whole-superlane rotation.
module lpu_sxm_fifo_execution #(parameter T=4, localparam B=$clog2(T), W=8*T)(
 input wire clk,rst_n,run,trans,local_mode,rotate,
 input wire [5:0] ts,td,rs,rd,input wire tp,rp,input wire [B-1:0] shift,
 input wire [T*32-1:0] ev,wv,input wire [T*2048-1:0] ed,wd,
 output wire [T*32-1:0] eo,wo,output wire [T*2048-1:0] de,dw,
 output wire busy,output logic fault,conflict);
 localparam P=4, PW=128+6+B;
 wire [T*P*6-1:0] sel,dsel;
 wire [T*P-1:0] rv,take,put;
 wire [T*P*64-1:0] data,wdata;
 wire [T-1:0] bad;
 wire clash;
 // Holdoffs count logical issue cycles, including the last output beat.
 integer full_left,local_left,rot_left,cool;
 wire tx=run && trans && !cool && (local_mode ? !full_left : !(local_left||rot_left||rotate))
     && (!tp || (ts[4:0]!=31 && td[4:0]!=31)) && (local_mode || tp);
 wire rx=run && rotate && !full_left && !(trans && !local_mode) &&
     (!rp || (rs[4:0]!=31 && rd[4:0]!=31));
 assign busy=(full_left!=0 || local_left!=0 || rot_left!=0);
 always_ff @(posedge clk or negedge rst_n)begin
   if(!rst_n)begin full_left<=0;local_left<=0;rot_left<=0;cool<=0;fault<=0;conflict<=0;end
   else if(run)begin
     if(full_left)full_left<=full_left-1;
     if(local_left)local_left<=local_left-1;
     if(rot_left)rot_left<=rot_left-1;
     if(cool)cool<=cool-1;
     if(tx)begin cool<=local_mode?7:W-1;
       if(local_mode)local_left<=16+T-2;else full_left<=2*W+T-2;end
     if(rx)rot_left<=2*T-1;
     fault<=fault || (trans && !tx) || (rotate && !rx) || (|bad);
     conflict<=conflict || clash;
   end
 end
 lpu_sxm_stream_boundary #(.T(T),.PORTS(P)) boundary(
   .clk_i(clk),.rst_ni(rst_n),.run_i(run),.east_valid_i(ev),.west_valid_i(wv),
   .east_data_i(ed),.west_data_i(wd),.east_valid_o(eo),.west_valid_o(wo),
   .east_data_o(de),.west_data_o(dw),.read_sel_i(sel),.read_valid_o(rv),.read_data_o(data),
   .consume_i(take),.write_sel_i(dsel),.write_valid_i(put),.write_data_i(wdata),.conflict_o(clash));
 wire [PW-1:0] path[B+1][T]; wire [T-1:0] pv[B+1];
 wire [127:0] aligned[T]; wire [T-1:0] av;
 wire rcmd; wire [B+6:0] rout;
 lpu_sxm_delay #(.W(B+7),.D(T)) rc(clk,rst_n,run,rx,{shift,rp,rd},rcmd,rout);
 logic next_bank;
 always_ff @(posedge clk or negedge rst_n)
   if(!rst_n)next_bank<=0;else if(tx && local_mode)next_bank<=!next_bank;
 for(genvar s=0;s<T;s++)begin:g_sl
   wire trig,loc,planes,first;wire [5:0] src,dst;
   lpu_sxm_delay #(.W(15),.D(s)) tc(clk,rst_n,run,tx,{local_mode,tp,next_bank,ts,td},
     trig,{loc,planes,first,src,dst});
   // A single row counter at each tile. The read side is the capture schedule
   // delayed by eight cycles; adjacent jobs can therefore use different tags.
   logic [B+2:0] index;logic active,lq,pq,bq;logic [5:0] sq,dq;
   wire valid=trig||active, l=trig?loc:lq, p=trig?planes:pq;
   wire [B+2:0] row=trig?'0:index;
   wire bank=(trig?first:bq)^row[3];
   wire [5:0] source=trig?src:sq, dest=trig?dst:dq;
   always_ff @(posedge clk or negedge rst_n)
     if(!rst_n)begin active<=0;index<=0;end else if(run && valid)begin
       active<=row!=(l?7:W-1);index<=row+1'b1;
       if(trig)begin lq<=loc;pq<=planes;bq<=first;sq<=src;dq<=dst;end
     end
   logic [127:0] banks[2][8];
   wire missing=valid && (!rv[P*s] || (p&&!rv[P*s+1]));
   always_ff @(posedge clk)if(run && valid && !missing)banks[bank][row[2:0]]<=data[P*s*64+:128];
   wire out,lout,pout,bout;wire [5:0] dest_o;wire [B+2:0] col;
   lpu_sxm_delay #(.D(8),.W(B+12)) tc_out(clk,rst_n,run,valid&&!missing,
     {l,p,bank,dest,row},out,{lout,pout,bout,dest_o,col});
   wire [127:0] column;
   for(genvar j=0;j<8;j++)for(genvar a=0;a<2;a++)
     assign column[64*a+8*j+:8]=banks[bout][j][64*a+8*col[2:0]+:8];
   lpu_sxm_delay #(.D(7*s),.W(PW)) before_net(clk,rst_n,run,out&&!lout,
     {col[B+2:3],dest_o,column},pv[0][s],path[0][s]);
   wire ov;wire [PW-1:0] od;
   lpu_sxm_delay #(.D(7*(T-1-s)),.W(PW)) after_net(clk,rst_n,run,pv[B][s],path[B][s],ov,od);
   wire local_out=out&&lout;
   wire [127:0] result=local_out?column:od[127:0];
   wire [5:0] target=local_out?dest_o:od[133:128];
   wire rot_in,pr;wire [5:0] sr;
   lpu_sxm_delay #(.D(s),.W(7)) rr(clk,rst_n,run,rx,{rp,rs},rot_in,{pr,sr});
   wire rm=rot_in && (!rv[P*s+2] || (pr&&!rv[P*s+3]));
   lpu_sxm_delay #(.D(T-s),.W(128)) align_rot(clk,rst_n,run,rot_in&&!rm,data[(P*s+2)*64+:128],av[s],aligned[s]);
   wire [B-1:0] pick=B'(s)-rout[B+6:7];
   wire rot_out,rot_pair;wire [5:0] rot_dst;wire [127:0] rot_data;
   lpu_sxm_delay #(.D(s),.W(135)) dest_rot(clk,rst_n,run,rcmd && av[pick],
     {rout[6:0],aligned[pick]},rot_out,{rot_pair,rot_dst,rot_data});
   for(genvar a=0;a<2;a++)begin
     localparam K=P*s+a;
     // The boundary mux's high bit denotes East; the ISA's high bit denotes West.
     assign sel[K*6+:6]=(source+6'(a))^6'h20;
     assign sel[(K+2)*6+:6]=(sr+6'(a))^6'h20;
     assign take[K]=valid&&!missing&&(a==0||p);
     assign take[K+2]=rot_in&&!rm&&(a==0||pr);
     assign put[K]=ov || (local_out&&(a==0||pout));
     assign put[K+2]=rot_out&&(a==0||rot_pair);
     assign dsel[K*6+:6]=(target+6'(a))^6'h20;
     assign dsel[(K+2)*6+:6]=(rot_dst+6'(a))^6'h20;
     assign wdata[K*64+:64]=result[a*64+:64];
     assign wdata[(K+2)*64+:64]=rot_data[a*64+:64];
   end
   assign bad[s]=missing||rm||(ov&&local_out)||
     (valid&&rot_in&&(source==sr || (p&&source+6'd1==sr) || (pr&&sr+6'd1==source)));
 end
 // High-to-low butterfly; a distance-d switch consumes d registered hops.
 for(genvar g=0;g<B;g++)begin:g_exchange
   localparam D=1<<(B-g-1);
   for(genvar s=0;s<T;s++)begin:g_port
     localparam O=s^D;
     wire a=pv[g][s] && path[g][s][134+B-g-1]==((s&D)!=0);
     wire b=pv[g][O] && path[g][O][134+B-g-1]==((s&D)!=0);
     lpu_sxm_delay #(.W(PW),.D(D)) hop(clk,rst_n,run,a||b,
         a?path[g][s]:path[g][O],pv[g+1][s],path[g+1][s]);
`ifndef SYNTHESIS
     always @(posedge clk)if(rst_n&&run&&a&&b)$fatal(1,"SXM exchange collision");
`endif
   end
 end
endmodule
