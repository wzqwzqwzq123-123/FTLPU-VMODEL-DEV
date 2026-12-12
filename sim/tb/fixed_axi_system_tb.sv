`timescale 1ns/1ps
module fixed_axi_system_tb #(parameter T=4);
	import lpu_program_load_pkg::*;
	localparam V=T*8, N=5, SRC=4096-V, DST=8192-V;
	bit clk, rst_n, desc_valid, dest, store, indexed, cancel, reload, start, result_ready=1;
	bit cmd_valid, load_valid;
	logic desc_ready, result_valid, result_error, isolated, cmd_ready, load_ready, loaded;
	logic cancel_ready, reload_ack, start_ack, done, fault;
	logic [5:0] fault_code;
	bit [2:0] pc,op;
	bit [7:0] queue_id;
	bit [14:0] row;
	bit [31:0] length,tag;
	logic [31:0] result_tag;
	bit [63:0] addr;
	bit [1:0][7:0] bank_grant='1;
	bit bg, retire, ex_clear,ex_wr,ex_valid;
	bit [31:0] ex_word;
	wire ex_ready,ex_cfg,ex_done,ex_error,retire_ready;
	wire [63:0] image_id;
	wire [1:0] resident;
	bit [543:0] weight_cmd;
	int cycles, results, retired[2], issued[2], writes[2], overlap, seen_tag[64];
	int nerrors, last_error_tag;
	bit expect_fault;
	bit [1:0] data_cancel;
	logic [383:0] image, second_image;
	always #5 clk=!clk;
	wire [2:0][63:0] araddr;
	wire [2:0][7:0] arid;
	wire [2:0][7:0] arlen;
	wire [2:0][2:0] arsize;
	wire [2:0][1:0] arburst;
	wire [2:0] arvalid;
	bit [2:0] arready;
	bit [2:0][255:0] rdata;
	bit [2:0][7:0] rid;
	bit [2:0][1:0] rresp;
	bit [2:0] rlast;
	bit [2:0] rvalid;
	wire [2:0] rready;
	wire [2:0][63:0] awaddr;
	wire [2:0][7:0] awid;
	wire [2:0][7:0] awlen;
	wire [2:0][2:0] awsize;
	wire [2:0][1:0] awburst;
	wire [2:0] awvalid;
	bit [2:0] awready;
	wire [2:0][255:0] wdata;
	wire [2:0][31:0] wstrb;
	wire [2:0] wlast;
	wire [2:0] wvalid;
	bit [2:0] wready;
	bit [2:0][7:0] bid;
	bit [2:0][1:0] bresp;
	bit [2:0] bvalid;
	wire [2:0] bready;

	lpu_top #(.T(T), .ACTIVE_MEM_COLUMNS(4), .MEM_DEPTH_ROWS(64),
		.PROGRAM_COMMAND_DEPTH(8), .PROGRAM_MEM_IMEM_DEPTH(16), .PROGRAM_MXM_IMEM_DEPTH(16),
		.DMA_RT(8), .DMA_Q(12), .ENABLE_SXM_VXM_EXECUTION(0),
		.ENABLE_STATIC_WEIGHTS(1), .MXM_ACCUMULATOR_BLOCK_COUNT(1)) dut (
		.lut_config_valid_i('0),
		.lut_config_bank_i('0),
		.lut_config_input_min_i('0),
		.lut_config_segment_width_i('0),
		.lut_write_valid_i('0),
		.lut_write_bank_i('0),
		.lut_write_address_i('0),
		.lut_write_k_i('0),
		.lut_write_b_i('0),
		.lut_write_log_i('0),
		.clk_i(clk),
		.rst_ni(rst_n),
		.dma_bank_lease_i(bank_grant),
		.dma_sr_lease_i('1),
		.dma_cancel_i(data_cancel),
		.program_reset_i(reload),
		.program_cancel_valid_i(cancel),
		.program_cancel_ready_o(cancel_ready),
		.program_reload_ack_o(reload_ack),
		.program_command_write_valid_i(cmd_valid),
		.program_command_write_ready_o(cmd_ready),
		.program_command_write_address_i(pc),
		.program_command_write_opcode_i(op),
		.program_command_write_source_address_i(64'h8005 + 64'(queue_id)*64),
		.program_command_write_byte_count_i(48),
		.program_command_write_target_kind_i(PROGRAM_TARGET_MEM),
		.program_command_write_global_queue_id_i(queue_id),
		.program_command_write_format_i(PROGRAM_FORMAT_96),
		.program_command_write_encoding_mode_i(2'd0),
		.program_command_write_imem_base_address_i('0),
		.program_command_write_image_first_i(1'b1),
		.program_command_write_image_last_i(1'b1),
		.program_command_write_expected_word_count_i(4),
		.program_command_write_jump_address_i('0),
		.program_load_start_valid_i(load_valid),
		.program_load_start_ready_o(load_ready),
		.program_load_start_command_count_i(7),
		.dma_page_last_i('0),
		.dma_page_event_tag_i('0),
		.dma_page_generation_i('0),
		.dma_page_mask_i('0),
		.dma_bg_load_i(bg),
		.dma_bg_cancel_i('0),
		.dma_bg_command_i(weight_cmd),
		.dma_bg_image_o(image_id),
		.dma_bg_epoch_i(64'd11),
		.dma_bg_bank_mask_i(16'h0101),
		.dma_bg_resident_o(resident),
		.dma_bg_retire_i(retire),
		.dma_bg_retire_slot_i('0),
		.dma_bg_retire_page_i(64'd1),
		.dma_bg_retire_epoch_i(64'd11),
		.dma_bg_retire_ready_o(retire_ready),
		.dma_start_needs_page_i('0),
		.dma_start_slot_i('0),
		.dma_start_generation_i('0),
		.dma_start_page_i('0),
		.dma_desc_valid_i(desc_valid),
		.dma_desc_ready_o(desc_ready),
		.dma_store_i(store),
		.dma_hem_i(dest),
		.dma_bank_i(0),
		.dma_lane_i(0),
		.dma_row_i(row),
		.dma_addr_i(addr),
		.dma_count_i(length),
		.dma_stride_i(V),
		.dma_tag_i(tag),
		.dma_indexed_i(indexed),
		.dma_index_addr_i(64'h208),
		.dma_row_limit_i(8),
		.expert_clear_i(ex_clear),
		.expert_word_valid_i(ex_wr),
		.expert_valid_i(ex_valid),
		.expert_done_ready_i(1'b1),
		.expert_word_i(ex_word),
		.expert_stream_mask_i(32'h01000000),
		.expert_count_i(1),
		.expert_segment_count_i(1),
		.expert_id_i(0),
		.expert_bank_xor_i('0),
		.expert_config_ready_o(ex_cfg),
		.expert_ready_o(ex_ready),
		.expert_done_o(ex_done),
		.expert_error_o(ex_error),
		.dma_result_valid_o(result_valid),
		.dma_result_error_o(result_error),
		.dma_isolated_o(isolated),
		.dma_result_ready_i(result_ready),
		.dma_result_tag_o(result_tag),
		.data_axi0_araddr_o(araddr[0]),
		.data_axi0_arid_o(arid[0]),
		.data_axi0_arlen_o(arlen[0]),
		.data_axi0_arsize_o(arsize[0]),
		.data_axi0_arburst_o(arburst[0]),
		.data_axi0_arvalid_o(arvalid[0]),
		.data_axi0_arready_i(arready[0]),
		.data_axi0_rdata_i(rdata[0]),
		.data_axi0_rid_i(rid[0]),
		.data_axi0_rresp_i(rresp[0]),
		.data_axi0_rlast_i(rlast[0]),
		.data_axi0_rvalid_i(rvalid[0]),
		.data_axi0_rready_o(rready[0]),
		.data_axi0_awaddr_o(awaddr[0]),
		.data_axi0_awid_o(awid[0]),
		.data_axi0_awlen_o(awlen[0]),
		.data_axi0_awsize_o(awsize[0]),
		.data_axi0_awburst_o(awburst[0]),
		.data_axi0_awvalid_o(awvalid[0]),
		.data_axi0_awready_i(awready[0]),
		.data_axi0_wdata_o(wdata[0]),
		.data_axi0_wstrb_o(wstrb[0]),
		.data_axi0_wlast_o(wlast[0]),
		.data_axi0_wvalid_o(wvalid[0]),
		.data_axi0_wready_i(wready[0]),
		.data_axi0_bid_i(bid[0]),
		.data_axi0_bresp_i(bresp[0]),
		.data_axi0_bvalid_i(bvalid[0]),
		.data_axi0_bready_o(bready[0]),
		.data_axi1_araddr_o(araddr[1]),
		.data_axi1_arid_o(arid[1]),
		.data_axi1_arlen_o(arlen[1]),
		.data_axi1_arsize_o(arsize[1]),
		.data_axi1_arburst_o(arburst[1]),
		.data_axi1_arvalid_o(arvalid[1]),
		.data_axi1_arready_i(arready[1]),
		.data_axi1_rdata_i(rdata[1]),
		.data_axi1_rid_i(rid[1]),
		.data_axi1_rresp_i(rresp[1]),
		.data_axi1_rlast_i(rlast[1]),
		.data_axi1_rvalid_i(rvalid[1]),
		.data_axi1_rready_o(rready[1]),
		.data_axi1_awaddr_o(awaddr[1]),
		.data_axi1_awid_o(awid[1]),
		.data_axi1_awlen_o(awlen[1]),
		.data_axi1_awsize_o(awsize[1]),
		.data_axi1_awburst_o(awburst[1]),
		.data_axi1_awvalid_o(awvalid[1]),
		.data_axi1_awready_i(awready[1]),
		.data_axi1_wdata_o(wdata[1]),
		.data_axi1_wstrb_o(wstrb[1]),
		.data_axi1_wlast_o(wlast[1]),
		.data_axi1_wvalid_o(wvalid[1]),
		.data_axi1_wready_i(wready[1]),
		.data_axi1_bid_i(bid[1]),
		.data_axi1_bresp_i(bresp[1]),
		.data_axi1_bvalid_i(bvalid[1]),
		.data_axi1_bready_o(bready[1]),
		.inst_axi_araddr_o(araddr[2]),
		.inst_axi_arid_o(arid[2]),
		.inst_axi_arlen_o(arlen[2]),
		.inst_axi_arsize_o(arsize[2]),
		.inst_axi_arburst_o(arburst[2]),
		.inst_axi_arvalid_o(arvalid[2]),
		.inst_axi_arready_i(arready[2]),
		.inst_axi_rdata_i(rdata[2]),
		.inst_axi_rid_i(rid[2]),
		.inst_axi_rresp_i(rresp[2]),
		.inst_axi_rlast_i(rlast[2]),
		.inst_axi_rvalid_i(rvalid[2]),
		.inst_axi_rready_o(rready[2]),
		.program_start_request_i(start),
		.program_dependencies_ready_i(1'b1),
		.program_start_ack_o(start_ack),
		.program_load_complete_o(loaded),
		.program_done_o(done),
		.program_fault_o(fault),
		.program_fault_code_o(fault_code),
		.qctl_load_mode_i('0),
		.qctl_partition_valid_i('0),
		.qctl_partition_queue_i('0),
		.qctl_partition_base_i('0),
		.qctl_partition_count_i('0),
		.qctl_partition_generation_i('0),
		.qctl_load_valid_i('0),
		.qctl_load_address_i('0),
		.qctl_load_data_i('0),
		.qctl_event_valid_i('0),
		.qctl_event_tag_i('0),
		.qctl_event_mask_i('0),
		.qctl_event_generation_i('0),
		.qctl_event_phase_i('0),
		.qctl_receipt_ready_i('0),
		.qctl_sync_valid_i('0),
		.qctl_notify_ready_i('0),
		.qctl_mem_packet_retired_i('0),
		.mem_east_edge_valid_i('0),
		.mem_east_edge_data_i('0),
		.mem_west_edge_valid_i('0),
		.mem_west_edge_data_i('0)
	);

	always @(posedge clk) if(rst_n) begin
		cycles++;
		if(cycles>4000) $fatal(1,"watchdog T=%0d desc=%b ready=%b result=%b AR=%b R=%b fault=%b/%d",T,desc_valid,desc_ready,result_valid,arvalid,rvalid,fault,fault_code);
		if(!expect_fault && fault !== 1'b0) $fatal(1,"unexpected fault=%b code=%h issue=%0d,%0d desc=%b isolation=%b bg=%b mem=%h endpoint=%h",fault,fault_code,issued[0],issued[1],dut.desc_failed,isolated,dut.bg_abort,dut.mem_fault_o,dut.endpoint_fault_code);
		if((rvalid & rready) == 3'b111) overlap++;
		for(int h=0;h<2;h++) begin
			if(dut.dm_ret[h]) begin
				if(dut.dm_err[h]) $fatal(1,"native retirement error %d",h);
				retired[h]++;
			end
			if(dut.local_mem_issue_valid[h]) begin
				if(dut.local_mem_issue_instruction[32*h+:32] !== 32'h00018000) $fatal(1,"wrong decoded instruction");
				issued[h]++;
			end
		end
		if(result_valid && result_ready) begin
			if(result_tag>=64 || seen_tag[result_tag]!=0) $fatal(1,"unknown or duplicate tag %d",result_tag);
			seen_tag[result_tag]++;
			if(result_error) begin nerrors++; last_error_tag=result_tag; end
			else if(result_error !== 1'b0) $fatal(1,"unknown result");
			results++;
		end
	end
	for(genvar i=0;i<2;i++) begin
		always @(posedge clk) if(rst_n && dut.gen_hemisphere[0].u_half.u_mem_subsystem.bank_write[i]) writes[i]++;
	end

	task automatic command(input int slot, opcode, q);
		@(negedge clk); cmd_valid=1; pc=slot; op=opcode; queue_id=q;
		do @(posedge clk); while(!cmd_ready);
		@(negedge clk); cmd_valid=0;
	endtask
	task automatic submit(input bit side, wr, input int address, num, id, target_row, input bit index_mode=0);
		@(negedge clk); dest=side; store=wr; addr=address; length=num; tag=id; row=target_row; indexed=index_mode; desc_valid=1;
		do @(posedge clk); while(!desc_ready);
		@(negedge clk); desc_valid=0;
	endtask
	// Every byte has a lane-, hemisphere- and address-dependent value.
	function automatic byte pattern(input int side, address);
		return 8'(3+side*77+address*11+(address>>5)*19);
	endfunction
	function automatic byte program_byte(input int a);
		int offset;
		offset=a-32'h8005;
		if(offset>=64 && offset<112) return second_image[8*(offset-64)+:8];
		if(offset>=0 && offset<48) return image[8*offset+:8];
		return 8'hdc;
	endfunction
	// Drive a complete physical burst. A half-word at a boundary is carried
	// in its actual byte lanes on the 256-bit bus.
	task automatic supply(input int p, expected_addr, input int kind=0, input int inject=0);
		int base, len; logic [7:0] id;
		@(negedge clk); while(arvalid[p]!==1'b1) @(negedge clk);
		if(araddr[p]!==64'(expected_addr) || arsize[p]!==5 || arburst[p]!==1 ||
			araddr[p][4:0]!==0 || (int'(araddr[p][11:0])+32*(int'(arlen[p])+1))>4096) $fatal(1,"AR port=%0d addr=%h expected=%h len=%d",p,araddr[p],expected_addr,arlen[p]);
		base=int'(araddr[p]); len=arlen[p]; id=arid[p];
		if(p<2 && id!==8'(p)) $fatal(1,"data ARID");
		arready[p]=1; @(negedge clk); arready[p]=0;
		for(int beat=0;beat<=len;beat++) begin
			if(beat && p==1) repeat(2) @(negedge clk);
			for(int b=0;b<32;b++) begin
				rdata[p][b*8+:8] = p==2 ? program_byte(base+32*beat+b) :
					kind==1 ? (b==8 ? 8'd2 : 0) : pattern(p,base+beat*32+b);
			end
			rid[p]=id^(inject==1 ? 8'h80 : 0);
			rlast[p]=(beat==len)^(inject==2);
			rresp[p]=inject==3 ? 2 : 0;
			rvalid[p]=1;
			do @(posedge clk); while(!rready[p]);
			@(negedge clk); rvalid[p]=0;
		end
	endtask
	// Reconstruct the bytes written back to DDR and verify every byte enable,
	// including the unused half of leading and trailing T=2 physical beats.
	task automatic drain_store(input int p, dst, src, num, input bit bad_response=0);
		int cursor, limit_addr, base, beats;
		logic [7:0] id;
		cursor=dst; limit_addr=dst+num*V;
		while(cursor<limit_addr) begin
			@(negedge clk); while(!awvalid[p]) @(negedge clk);
			if(awaddr[p]!==64'(cursor & ~31) || awsize[p]!==5 || awburst[p]!==1 || awid[p]!==8'(p)) $fatal(1,"AW port %d addr %h next %h",p,awaddr[p],cursor);
			base=int'(awaddr[p]); beats=int'(awlen[p])+1; id=awid[p];
			if((base & 4095)+32*beats>4096) $fatal(1,"AW crosses page");
			repeat(p+1) @(negedge clk);
			awready[p]=1; @(negedge clk); awready[p]=0;
			for(int k=0;k<beats;k++) begin
				while(!wvalid[p]) @(negedge clk);
				if(wlast[p] !== (k+1==beats)) $fatal(1,"WLAST");
				for(int b=0;b<32;b++) begin
					int at_byte; at_byte=base+k*32+b;
					if(wstrb[p][b]) begin
						if(at_byte!=cursor || cursor>=limit_addr ||
							wdata[p][8*b+:8]!==pattern(p,src+cursor-dst))
							$fatal(1,"DDR write p=%d byte=%h cursor=%h got=%h expected=%h",p,at_byte,cursor,wdata[p][8*b+:8],pattern(p,src+cursor-dst));
						cursor++;
					end else if(at_byte==cursor && cursor<limit_addr && !(T==2 && b>=16 && k+1==beats)) begin
						$fatal(1,"unexpected disabled byte %h",cursor);
					end
				end
				wready[p]=1; @(negedge clk); wready[p]=0;
			end
			bid[p]=id;bresp[p]=bad_response?2:0;bvalid[p]=1;
			do @(posedge clk); while(!bready[p]);
			@(negedge clk);bvalid[p]=0;
		end
	endtask

	task automatic program_table;
		for(int q=0;q<2;q++) begin
			command(q*3,PROGRAM_LOADER_LOAD_IMEM,q);
			command(q*3+1,PROGRAM_LOADER_WAIT_DMA,q);
			command(q*3+2,PROGRAM_LOADER_COMMIT_QUEUE,q);
		end
		command(6,PROGRAM_LOADER_END,0);
		@(negedge clk); load_valid=1;
		do @(posedge clk); while(!load_ready);
		@(negedge clk); load_valid=0;
	endtask

	initial begin
		logic [287:0] body;
		int scenario, r0, r1;
		body='0;body[3+:32]=5;body[35+:13]=3;body[49]=1;body[50+:32]=32'h00018000;
		body[82+:32]=1;body[114+:32]=1;body[178+:32]=1;body[210+:32]=1;body[274+:2]=1;
		if(T==2) body={3'b0,body[287:48],body[44:0]};
		image={body,96'h17};
		// Separate the two bank reads in time so they share the same SR stream legally.
		body[3+:32]=48;second_image={body,96'h17};
		scenario=0;
		void'($value$plusargs("CASE=%d",scenario));
		repeat(5) @(negedge clk); rst_n=1;
		if(scenario inside {1,2,3,4,5}) begin
			expect_fault=1;
			submit(0,0,SRC,1,1,2);
			if(scenario==4) begin
				// Cancel while AR is stalled, then drain the already published burst.
				wait(arvalid[0]); @(negedge clk); data_cancel[0]=1;
				@(negedge clk); data_cancel[0]=0;
			end
			if(scenario==5) begin
				wait(arvalid[0]); @(negedge clk);rst_n=0;
				repeat(2) @(negedge clk);
				if(arvalid!==0 || isolated!==0 || result_valid!==0) $fatal(1,"reset failed");
			end else begin
				supply(0,SRC & ~31,0,scenario<=3?scenario:0);
				if(scenario<3) begin
					wait(isolated);
					if(retired[0]!=0 || seen_tag[1]) $fatal(1,"accepted corrupt read");
				end else begin
					wait(seen_tag[1]);
					if(nerrors!=1 || isolated || retired[0]) $fatal(1,"data error/cancel retirement");
				end
			end
		end else if(scenario inside {6,7,8}) begin
			expect_fault=1; program_table();
			if(scenario==7) begin
				wait(arvalid[2]); @(negedge clk);cancel=1;
				do @(posedge clk);while(!cancel_ready);
				@(negedge clk);cancel=0;
			end
			supply(2,'h8000,0,scenario==6?3:scenario==8?1:0);
			if(scenario==7) begin
				wait(dut.pidle);
				@(negedge clk); reload=1;
				wait(reload_ack); @(negedge clk);reload=0;
			end else wait(fault);
			if(writes[0] || writes[1]) $fatal(1,"bad program accepted");
		end else if(scenario==10) begin
			// A stalled East AXI cannot prevent West retirement. The host can
			// hold West's tag while East completes without changing the payload.
			result_ready=0;
			submit(0,0,'h3000,1,21,3); submit(1,0,'h3100,1,22,3);
			wait(arvalid[0] && arvalid[1]); supply(1,'h3100);
			wait(result_valid); @(negedge clk);
			if(result_tag!==22 || retired[0]!=0 || retired[1]!=1 || !arvalid[0]) $fatal(1,"stalled East blocked West");
			supply(0,'h3000);wait(retired[0]==1);
			repeat(5) begin @(negedge clk);if(result_tag!==22 || !result_valid) $fatal(1,"completion changed under stall");end
			result_ready=1;wait(seen_tag[21] && seen_tag[22]);
			if(nerrors) $fatal(1,"independent result error");
		end else if(scenario==11) begin
			expect_fault=1;
			submit(1,0,'h3100,1,22,3);supply(1,'h3100);wait(seen_tag[22]);
			submit(1,1,'h4400,1,23,3);
			fork
				begin drain_store(1,'h4400,'h3100,1);end
				begin wait(bvalid[1]);bid[1]=8'hff;wait(isolated);end
			join_any
			disable fork;
			if(!isolated || seen_tag[23]) $fatal(1,"foreign BID attributed");
		end else if(scenario==9) begin
			program_table();
			supply(2,'h8000); supply(2,'h8020); supply(2,'h8040); supply(2,'h8060);
			wait(loaded);
			// The host-scheduled page spans both hemispheres. Publish only after
			// the second native write retires. A resident slot protects both banks.
			weight_cmd='0;
			weight_cmd[63:0]=11; weight_cmd[127:64]=1; weight_cmd[255:192]=64'd3000;
			weight_cmd[319:256]='h6000; weight_cmd[351:320]=1; weight_cmd[383:352]=V;
			weight_cmd[398:384]=14; weight_cmd[414:400]=1; weight_cmd[431:427]=24;
			weight_cmd[433]=1; weight_cmd[479:448]=11; weight_cmd[543:480]=image_id;
			bg=1;
			submit(0,0,0,0,0,0);supply(0,'h6000);wait(seen_tag[11]);
			if(resident!==0 || retired[0]!=1) $fatal(1,"premature page publication");
			weight_cmd[423]=1; weight_cmd[433]=0; weight_cmd[434]=1;
			weight_cmd[479:448]=12;weight_cmd[319:256]='h6100;
			submit(1,0,0,0,0,0);supply(1,'h6100);wait(seen_tag[12] && resident[0]);
			if(retired[1]!=1) $fatal(1,"weight did not commit");
			bg=0;
			submit(1,1,'h7000,1,13,14);drain_store(1,'h7000,'h6100,1);wait(seen_tag[13]);
			@(negedge clk);retire=1; do @(posedge clk);while(!retire_ready);
			@(negedge clk);retire=0;wait(resident==0);
			// Install one expert directory entry and one eight-word West segment.
			ex_clear=1;do @(posedge clk);while(!ex_cfg);@(negedge clk);ex_clear=0;
			for(int i=0;i<10;i++) begin
				case(i)
					1,4,5: ex_word=1;
					2: ex_word='h6400;
					8: ex_word=15;
					9: ex_word=24;
					default: ex_word=0;
				endcase
				ex_wr=1;do @(posedge clk);while(!ex_cfg);@(negedge clk);
			end
			ex_wr=0;weight_cmd[127:64]=2;weight_cmd[479:448]=14;
			ex_valid=1;do @(posedge clk);while(!ex_ready);@(negedge clk);ex_valid=0;
			supply(1,'h6400);wait(ex_done);
			if(ex_error || resident!==2'b01 || seen_tag[14]) $fatal(1,"expert completion");
			submit(1,1,'h7400,1,15,15);drain_store(1,'h7400,'h6400,1);wait(seen_tag[15]);
			if(nerrors) $fatal(1,"static/expert result");
			$display("STATIC_EXPERT_PASS first_east=1 last_west=1 expert_west=1");
		end else begin
			program_table();
			submit(0,0,SRC,N,1,3);
			submit(1,0,SRC,N,2,3);
			// All three requests must be visible before any slave permits AR.
			wait(arvalid===3'b111);
			fork
				begin supply(2,'h8000); supply(2,'h8020); supply(2,'h8040); supply(2,'h8060); end
				begin supply(0,SRC & ~31); repeat(120) @(negedge clk); supply(0,4096); end
				begin supply(1,SRC & ~31); supply(1,4096); end
			join
			wait(seen_tag[1] && seen_tag[2] && loaded);
			if(nerrors || retired[0]!=N || retired[1]!=N || writes[0]!=4 || writes[1]!=4 || overlap==0)
				$fatal(1,"load counts r=%d,%d image=%d,%d concurrent=%d",retired[0],retired[1],writes[0],writes[1],overlap);
			$display("THREE_AXI_PARALLEL T=%0d simultaneous_R=%0d SRAM_vectors=%0d iMEM_words=%0d",T,overlap,retired[0]+retired[1],writes[0]+writes[1]);
			submit(0,1,DST,N,3,3);
			submit(1,1,DST,N,4,3);
			fork drain_store(0,DST,SRC,N); drain_store(1,DST,SRC,N); join
			wait(seen_tag[3] && seen_tag[4]);
			if(nerrors || retired[0]!=2*N || retired[1]!=2*N) $fatal(1,"store retirement");
			// Index read at offset 8 selects row 2 (512 bytes per table row).
			submit(1,0,'h3000,1,5,12,1);
			supply(1,'h200,1);
			supply(1,'h3400);
			wait(seen_tag[5]);
			submit(1,1,'h5000,1,6,12);
			drain_store(1,'h5000,'h3400,1);
			wait(seen_tag[6]);
			if(nerrors) $fatal(1,"indexed data");
			// Slots are per hemisphere. Block bank grants and check that no
			// native write or completion appears until the grant is restored.
			bank_grant[0]=0; r0=retired[0];
			submit(0,0,'h2800,1,7,12);supply(0,'h2800);
			repeat(16) @(negedge clk);
			if(retired[0]!=r0 || seen_tag[7]) $fatal(1,"ungranted launch");
			bank_grant[0]='1;wait(seen_tag[7]);
			@(negedge clk);start=1; wait(start_ack);@(negedge clk);start=0;
			wait(done);
			if(issued[0]!=1 || issued[1]!=1) $fatal(1,"program retirement %d,%d",issued[0],issued[1]);
			$display("PROGRAM_DONE T=%0d issue_q0=%0d issue_q1=%0d cycle=%0d",T,issued[0],issued[1],cycles);
			@(negedge clk);reload=1;wait(reload_ack);@(negedge clk);reload=0;
			repeat(4) @(negedge clk);
			expect_fault=1;
			submit(0,1,'h5000,1,8,12);drain_store(0,'h5000,'h2800,1,1);
			wait(seen_tag[8]);if(nerrors!=1 || last_error_tag!=8 || isolated) $fatal(1,"BRESP attribution");
		end
		$display("FIXED_AXI_SYSTEM_PASS T=%0d CASE=%0d cycles=%0d",T,scenario,cycles);
		$finish;
	end
endmodule
