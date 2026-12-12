`timescale 1ns/1ps
module fixed_inst_axi_tb;
	bit clk, rst_n, cancel, cmd, take, arready, rvalid, rlast;
	bit [63:0] address;
	bit [31:0] length;
	bit [7:0] id, rid;
	bit [255:0] data;
	bit [1:0] resp;
	wire cmd_ready, valid, last, error, idle, proto, arvalid, rready;
	wire [63:0] araddr;
	wire [7:0] arid, arlen, response_id;
	wire [2:0] size;
	wire [1:0] burst;
	wire [31:0] keep;
	wire [255:0] payload;
	always #5 clk=!clk;
	lpu_program_axi_read dut(
		.clk_i(clk), .rst_ni(rst_n), .cancel_i(cancel),
		.command_valid_i(cmd), .command_ready_o(cmd_ready), .command_address_i(address),
		.command_length_i(length), .command_id_i(id),
		.response_valid_o(valid), .response_ready_i(take), .response_data_o(payload),
		.response_keep_o(keep), .response_last_o(last), .response_id_o(response_id),
		.response_error_o(error), .idle_o(idle), .protocol_error_o(proto),
		.araddr_o(araddr), .arid_o(arid), .arlen_o(arlen), .arsize_o(size),
		.arburst_o(burst), .arvalid_o(arvalid), .arready_i(arready),
		.rdata_i(data), .rid_i(rid), .rresp_i(resp), .rlast_i(rlast),
		.rvalid_i(rvalid), .rready_o(rready)
	);
	task automatic submit(int start, num, seq);
		@(negedge clk); cmd=1;address=start;length=num;id=seq;
		do @(posedge clk); while(!cmd_ready);
		@(negedge clk); cmd=0;
	endtask
	task automatic reply(int expected, int n, int lead, bit final_word, bit err);
		wait(arvalid); repeat(2) @(negedge clk);
		if({araddr,arid,arlen,size,burst}!=={64'(expected),id,8'd0,3'd5,2'b01}) $fatal(1,"physical request");
		arready=1;@(negedge clk);arready=0;
		for(int j=0;j<32;j++) data[j*8+:8]=8'(expected+j);
		resp=err ? 2:0; rid=id;rlast=1;rvalid=1;
		do @(posedge clk);while(!rready);
		@(negedge clk);rvalid=0;
		repeat(3) begin
			@(negedge clk);
			if(!valid || last!==final_word || error!==err || response_id!==id ||
			   keep!==(32'hffffffff >> (32-n))) $fatal(1,"response metadata keep=%h n=%d",keep,n);
			for(int j=0;j<n;j++) if(payload[8*j+:8]!==8'(expected+lead+j)) $fatal(1,"shifted data");
		end
		take=1; @(negedge clk);take=0;
	endtask
	initial begin
		repeat(3) @(negedge clk);rst_n=1;
		submit('hffb,40,17);reply('hfe0,5,27,0,0);reply('h1000,32,0,0,0);reply('h1020,3,0,1,0);
		submit('h2000,8,23);reply('h2000,8,0,1,1);
		submit('h3000,0,24);wait(valid);if(!last || !error || keep!=0 || arvalid) $fatal(1,"invalid range");
		take=1;@(negedge clk);take=0;
		submit('h4000,32,25);wait(arvalid);@(negedge clk);cancel=1;
		@(negedge clk);cancel=0;if(!arvalid) $fatal(1,"cancel revoked AR");
		arready=1;@(negedge clk);arready=0;rvalid=1;rid=id;resp=0;rlast=1;
		@(negedge clk);rvalid=0;
		if(!idle || valid || proto) $fatal(1,"cancel drain");
		$display("FIXED_INST_AXI_PASS range=5+32+3 response_stall=3 ids=4 cancel=1");$finish;
	end
	initial #20000 $fatal(1,"instruction master timeout");
endmodule
