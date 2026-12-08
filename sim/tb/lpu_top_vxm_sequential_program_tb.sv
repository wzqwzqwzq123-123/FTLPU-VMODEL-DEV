`timescale 1ns/1ps
module lpu_top_vxm_sequential_program_tb;
 import lpu_program_load_pkg::*;
 localparam PROGRAM_COMMAND_ADDRESS_WIDTH=5,PROGRAM_COMMAND_DEPTH=32,PROGRAM_DMA_DATA_WIDTH=256,QCTL_QUEUE_COUNT=228;
 logic  clk_i;
 logic  rst_ni;
 logic  program_reset_i;
 logic  program_cmd_write_valid_i;
 logic  program_cmd_write_ready_o;
 logic [PROGRAM_COMMAND_ADDRESS_WIDTH-1:0] program_cmd_write_address_i;
 logic [2:0] program_cmd_write_opcode_i;
 logic [63:0] program_cmd_write_source_address_i;
 logic [31:0] program_cmd_write_byte_count_i;
 logic [lpu_program_load_pkg::PROGRAM_DESTINATION_WIDTH-1:0] program_cmd_write_destination_i;
 logic [1:0] program_cmd_write_format_i;
 logic [1:0] program_cmd_write_encoding_mode_i;
 logic [16:0] program_cmd_write_imem_base_address_i;
 logic  program_cmd_write_image_first_i;
 logic  program_cmd_write_image_last_i;
 logic [15:0] program_cmd_write_expected_word_count_i;
 logic [PROGRAM_COMMAND_ADDRESS_WIDTH-1:0] program_cmd_write_jump_address_i;
 logic  program_load_start_valid_i;
 logic  program_load_start_ready_o;
 logic [PROGRAM_COMMAND_ADDRESS_WIDTH:0] program_load_start_command_count_i;
 logic  program_ddr_read_req_valid_o;
 logic  program_ddr_read_req_ready_i;
 logic [63:0] program_ddr_read_req_address_o;
 logic [31:0] program_ddr_read_req_length_o;
 logic [7:0] program_ddr_read_req_id_o;
 logic  program_ddr_read_rsp_valid_i;
 logic  program_ddr_read_rsp_ready_o;
 logic [PROGRAM_DMA_DATA_WIDTH-1:0] program_ddr_read_rsp_data_i;
 logic [PROGRAM_DMA_DATA_WIDTH/8-1:0] program_ddr_read_rsp_keep_i;
 logic  program_ddr_read_rsp_last_i;
 logic [7:0] program_ddr_read_rsp_id_i;
 logic  program_ddr_read_rsp_error_i;
 logic  program_start_request_i;
 logic  program_dependencies_ready_i;
 logic  program_start_ack_o;
 logic  program_load_complete_o;
 logic  program_ready_o;
 logic  program_running_o;
 logic  program_done_o;
 logic  program_fault_o;
 logic [5:0] program_fault_code_o;
 logic [31:0] program_schedule_cycle_o;
 logic  qctl_load_mode_i;
 logic  qctl_partition_valid_i;
 logic  qctl_partition_ready_o;
 logic [$clog2(QCTL_QUEUE_COUNT)-1:0] qctl_partition_queue_i;
 logic [8:0] qctl_partition_base_i;
 logic [4:0] qctl_partition_count_i;
 logic [63:0] qctl_partition_generation_i;
 logic  qctl_load_valid_i;
 logic  qctl_load_ready_o;
 logic [8:0] qctl_load_address_i;
 logic [95:0] qctl_load_data_i;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_sync_participant_mask_i;
 logic  qctl_event_valid_i;
 logic  qctl_event_ready_o;
 logic [31:0] qctl_event_tag_i;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_event_target_mask_i;
 logic  qctl_event_backpressure_o;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_mem_packet_valid_o;
 logic [QCTL_QUEUE_COUNT*32-1:0] qctl_mem_packet_ordinal_o;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_mem_packet_retired_i;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_queue_active_o;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_wait_event_blocked_o;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_primed_o;
 logic [QCTL_QUEUE_COUNT-1:0] qctl_done_o;
 logic  qctl_fault_o;
 logic [7:0] qctl_fault_code_o;
 logic [2*4*32-1:0] mem_east_edge_valid_i;
 logic [2*4*32*64-1:0] mem_east_edge_data_i;
 logic [2*4*32-1:0] mem_east_edge_valid_o;
 logic [2*4*32*64-1:0] mem_east_edge_data_o;
 logic [2*4*32-1:0] mem_west_edge_valid_i;
 logic [2*4*32*64-1:0] mem_west_edge_data_i;
 logic [2*4*32-1:0] mem_west_edge_valid_o;
 logic [2*4*32*64-1:0] mem_west_edge_data_o;
 logic [lpu_pkg::MEM_BANK_COUNT-1:0] mem_fault_o;
 logic [1:0] mxm_fault_o;
 logic [1:0] sxm_fault_o;
 logic  vxm_fault_o;
 logic [1:0] stream_conflict_o;
 logic [63:0] cycle_o;

	lpu_top #(
		.MEM_DEPTH_ROWS(16),
		.ACTIVE_MEM_COLUMNS(52),
		.MXM_ACCUMULATOR_BLOCK_COUNT(1),
		.PROGRAM_MEM_IMEM_DEPTH(64),
		.PROGRAM_MXM_IMEM_DEPTH(64),
		.PROGRAM_ACTIVE_CONTEXTS(2)
	) dut (
		.sxm_mem_issue_ready_i('0), .sxm_mem_execution_busy_i('0),
		.sxm_tp_issue_valid_o(), .sxm_tp_issue_ready_i('0), .sxm_tp_issue_operand_o(), .sxm_tp_issue_fifo_transpose_o(),
		.sxm_tp_issue_cycle_o(), .sxm_tp_execution_busy_i('0),
		.sxm_mem_issue_valid_o(), .sxm_mem_issue_instruction_o(), .sxm_mem_issue_cycle_o(),
		// No Data DMA descriptors or AXI responses accompany this compute program.
		.dma_window_i('0),
		.dma_desc_valid_i('0),
		.dma_desc_ready_o(),
		.dma_desc_store_i('0),
		.dma_desc_hemisphere_i('0),
		.dma_desc_bank_i('0),
		.dma_desc_lane_i('0),
		.dma_desc_row_i('0),
		.dma_desc_address_i('0),
		.dma_desc_count_i('0),
		.dma_desc_stride_i('0),
		.dma_desc_tag_i('0),
		.dma_desc_indexed_i('0),
		.dma_desc_index_address_i('0),
		.dma_desc_index_limit_i('0),
		.dma_busy_o(),
		.dma_isolated_o(),
		.dma_result_valid_o(),
		.dma_result_ready_i('0),
		.dma_result_error_o(),
		.dma_result_tag_o(),
		.data_axi_araddr_o(),
		.data_axi_arid_o(),
		.data_axi_arlen_o(),
		.data_axi_arsize_o(),
		.data_axi_arburst_o(),
		.data_axi_arvalid_o(),
		.data_axi_arready_i('0),
		.data_axi_rdata_i('0),
		.data_axi_rid_i('0),
		.data_axi_rresp_i('0),
		.data_axi_rlast_i('0),
		.data_axi_rvalid_i('0),
		.data_axi_rready_o(),
		.data_axi_awaddr_o(),
		.data_axi_awid_o(),
		.data_axi_awlen_o(),
		.data_axi_awsize_o(),
		.data_axi_awburst_o(),
		.data_axi_awvalid_o(),
		.data_axi_awready_i('0),
		.data_axi_wdata_o(),
		.data_axi_wstrb_o(),
		.data_axi_wvalid_o(),
		.data_axi_wlast_o(),
		.data_axi_wready_i('0),
		.data_axi_bid_i('0),
		.data_axi_bresp_i('0),
		.data_axi_bvalid_i('0),
		.data_axi_bready_o(),
		.*
	);
	always #5 clk_i = ~clk_i;
	byte image[16][256];
	int word_count[16], command_index, checks, scenario;
	int dispatch_seen[8], execute_count, output_count[4], consume_count[4];
	int feed_cycle[16], execute_cycle[16], output_cycle[4][16];
	int expected_iterations, command_count;
	int config_seen[4], row_exec_seen[4], bypass_seen[4];
	logic sample_enable;
	wire [7:0] dispatch_valid = dut.u_fu_subsystems.u_vxm_subsystem.dispatch_valid;
	wire [7:0] dispatch_ready = dut.u_fu_subsystems.u_vxm_subsystem.dispatch_ready;
	`define VXM_SLICE dut.u_fu_subsystems.u_vxm_subsystem.u_execution
	wire [3:0] row_config, row_execute, row_execute_ready;
	wire [3:0] row_phase [4];
	wire [7:0] row_immediate_valid [4];
	wire [255:0] row_immediate [4];
	// Sample each destination Tile's ports, including the phase actually delivered to its Execute.
	for(genvar row=0;row<4;row++)begin : gen_tile_monitor
		assign row_config[row] = `VXM_SLICE.gen_tile[row].u_tile.local_config_load_i;
		assign row_execute[row] = `VXM_SLICE.gen_tile[row].u_tile.execute_valid_i;
		assign row_execute_ready[row] = `VXM_SLICE.gen_tile[row].u_tile.execute_ready_o;
		assign row_phase[row] = `VXM_SLICE.gen_tile[row].u_tile.repeat_control_i;
		assign row_immediate_valid[row] = `VXM_SLICE.gen_tile[row].u_tile.immediate_valid_i;
		assign row_immediate[row] = `VXM_SLICE.gen_tile[row].u_tile.immediate_data_i;
	end
	wire [127:0] consumed = dut.u_fu_subsystems.u_vxm_subsystem.u_execution.tile_stream_consumed;
	wire [255:0] boundary_valid = dut.u_fu_subsystems.vxm_to_mem_east_valid;
	wire [16383:0] boundary_data = dut.u_fu_subsystems.vxm_to_mem_east_data;
	// Event-only trace of every actual queue boundary; compiler products stay
	// in the isolated run directory rather than creating a source-tree report.
	for(genvar queue=0;queue<8;queue++)begin : gen_program_trace
		always @(posedge clk_i)begin
			if(rst_ni && !program_reset_i)begin
				if(dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.load_fire)begin
					$display("IMEM_WRITE queue=%0d address=%0d word=%024h",queue,
						dut.vxm_program_address,dut.vxm_program_data[95:0]);
				end
				if(dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.req_valid &&
					dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.req_ready)begin
					$display("FETCH queue=%0d address=%0d",queue,
						dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.req_address);
				end
				if(dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.decode_fire)begin
					$display("DECODE queue=%0d cursor=%0d word=%024h legal=%b supported=%b",queue,
						dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.cursor_q,
						dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.word_data,
						dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.legal,
						dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[queue].u_frontend.supported);
				end
			end
		end
	end
	task automatic check(input bit ok, input string message);
		if(!ok)begin
			$fatal(1,"scenario=%0d cycle=%0d %s fault=%b/%0d vxm=%b q=%h bundle=%b",scenario,program_schedule_cycle_o,message,program_fault_o,program_fault_code_o,vxm_fault_o,dut.u_fu_subsystems.u_vxm_subsystem.queue_fault,dut.u_fu_subsystems.u_vxm_subsystem.bundle_fault_q);
		end
		checks++;
	endtask
	// Literal ABI builder independent of DUT: 00 envelope, 54 control bits,
	// FP32 immediate at bits 87:56. No native Local/Global word is supplied.
	task automatic append_word(input int q,input logic [95:0] word_value);
		for(int b=0;b<12;b++)begin
			image[q][word_count[q]*12+b]=word_value[b*8+:8];
		end
		word_count[q]++;
	endtask
	function automatic [95:0] config_word(input int q,op,repeats);
		logic [95:0] w;
		w=0;
		w[5:2]=4'(op);
		w[8:6]=q==0?3'd4:3'd0;
		w[11:9]=q==0?3'd4:3'd1;
		if(scenario==5 && q==0)begin
			w[11:9]=6;
			w[87:56]=32'h40000000;
		end
		w[14:13]=1; // FP16 cast, precision=FP16.
		w[15]=q!=0; // Only a chain tail emits to its fixed Stream pair.
		w[18]=1; // Accumulator emit is true; ordinary repeats emit each time.
		w[52:21]=32'(repeats);
		return w;
	endfunction
	task automatic command(input int op,q);
		program_cmd_write_valid_i=1;
		program_cmd_write_address_i=5'(command_index);
		program_cmd_write_opcode_i=3'(op);
		program_cmd_write_destination_i=program_destination_pack(0,q>=8?PROGRAM_TARGET_MEM:PROGRAM_TARGET_VXM,8'(q>=8?q-8:q));
		program_cmd_write_source_address_i=64'(q*4096);
		program_cmd_write_byte_count_i=32'(word_count[q]*12);
		program_cmd_write_format_i=PROGRAM_FORMAT_96;
		program_cmd_write_encoding_mode_i=q>=8?0:1;
		program_cmd_write_expected_word_count_i=16'(word_count[q]);
		program_cmd_write_imem_base_address_i=0;
		program_cmd_write_image_first_i=1;
		program_cmd_write_image_last_i=1;
		#1;check(program_cmd_write_ready_o,"command ready");
		@(posedge clk_i);@(negedge clk_i);
		program_cmd_write_valid_i=0;command_index++;
	endtask
	task automatic serve(input int q);
		int timeout,n,bytes_left;
		logic [7:0] tag;
		timeout=0;
		while(!program_ddr_read_req_valid_o && timeout<1000)begin
			@(negedge clk_i);timeout++;
		end
		check(program_ddr_read_req_valid_o,"DDR request");
		check(program_ddr_read_req_address_o==q*4096 && program_ddr_read_req_length_o==word_count[q]*12,"descriptor identity");
		tag=program_ddr_read_req_id_o;
		repeat(2)@(negedge clk_i);
		program_ddr_read_req_ready_i=1;
		@(posedge clk_i);@(negedge clk_i);program_ddr_read_req_ready_i=0;
		n=0;
		while(n<word_count[q]*12)begin
			program_ddr_read_rsp_valid_i=1;
			program_ddr_read_rsp_data_i=0;program_ddr_read_rsp_keep_i=0;
			bytes_left=word_count[q]*12-n;
			for(int b=0;b<32;b++)begin
				if(b<bytes_left)begin
					program_ddr_read_rsp_data_i[b*8+:8]=image[q][n+b];
					program_ddr_read_rsp_keep_i[b]=1;
				end
			end
			program_ddr_read_rsp_last_i=bytes_left<=32;
			program_ddr_read_rsp_id_i=tag;
			#1;timeout=0;
			while(!program_ddr_read_rsp_ready_o && timeout<1000)begin
				@(negedge clk_i);timeout++;
			end
			check(program_ddr_read_rsp_ready_o,"DDR response ready");
			@(posedge clk_i);@(negedge clk_i);
			program_ddr_read_rsp_valid_i=0;
			n+=32;
			@(negedge clk_i);
		end
	endtask
	function automatic [15:0] operand_a(input int row,lane);
		return (row==3 && lane==7)?16'h4200:16'h3c00; // 3 or 1.
	endfunction
	function automatic [15:0] result_value(input int row,lane,iteration);
		bit second_config;
		second_config = scenario==2 && iteration>=2;
		if(second_config)begin
			return (row==3 && lane==7)?16'h4600:16'h4000; // MUL: 3*2=6, 1*2=2.
		end
		return (row==3 && lane==7)?16'h4500:16'h4200; // ADD: 3+2=5, 1+2=3.
	endfunction

	// Test-only SRAM initialization; all command/data movement afterwards uses
	// production Program Load, MEM Macro, SRAM Read and SRF circuitry.
	for(genvar bank=0;bank<8;bank++)begin : gen_mem_init
		for(genvar row=0;row<4;row++)begin : gen_row
			initial begin
				logic [63:0] segment;
				wait(rst_ni);
				segment=0;
				for(int lane=0;lane<8;lane++)begin
					segment[lane*8+:8]=bank%4<2?
						8'(operand_a(row,lane)>>(8*(bank%2))):
						8'(16'h4000>>(8*(bank%2)));
				end
				dut.u_fu_subsystems.gen_hemisphere[0].u_mem_subsystem.gen_native_execution.u_native_mem.u_phase2a_data_plane.u_mem.gen_group[0].u_group.gen_slice[bank/2].u_slice.gen_bank[bank%2].u_logical_bank.gen_leaf[row].u_leaf.mem_array[1]=segment;
			end
		end
	end
    task automatic run_eight_frontends;
        logic [95:0] word_value;
        int timeout;
        scenario=8; sample_enable=0; command_index=0;
        program_reset_i=1;
        repeat(3) @(negedge clk_i);
        program_reset_i=0;
        for (int q=0;q<8;q++) begin
            word_count[q]=0;
            append_word(q,96'(4*(q+1)+1));
            word_value=config_word(q%2,q%2==0 ? 1 : 0,1);
            append_word(q,word_value);
            command(0,q); command(1,q); command(2,q);
        end
        command(5,0);
        program_load_start_command_count_i=6'(command_index);
        program_load_start_valid_i=1; #1; check(program_load_start_ready_o,"load eight images");
        @(posedge clk_i); @(negedge clk_i); program_load_start_valid_i=0;
        for(int q=0;q<8;q++) serve(q);
        timeout=0;
        while(!program_ready_o && !program_fault_o && timeout<3000) begin @(negedge clk_i); timeout++; end
        check(program_ready_o && !program_fault_o,"eight frontends primed");
        program_start_request_i=1; program_dependencies_ready_i=1;
        timeout=0;
        while(!program_start_ack_o && timeout<50) begin @(negedge clk_i); timeout++; end
        check(program_start_ack_o,"common START");
        @(posedge clk_i); @(negedge clk_i); program_start_request_i=0;
        for(int t=0;t<16;t++) begin
            check(dispatch_valid==((t>=1 && t<=8)?8'(1<<(t-1)):8'b0),"per-stage deadlines");
            check((dispatch_valid & ~dispatch_ready)==0 && !vxm_fault_o,"configuration FIFO credit");
            if (t==9) check(dut.u_fu_subsystems.u_vxm_subsystem.command_fire,"all eight configurations accepted");
            @(negedge clk_i);
        end
        $display("VXM_EIGHT_FRONTENDS_PASS checks=%0d",checks);
    endtask
	task automatic run_case(input int id);
		int timeout;
		scenario=id;sample_enable=0;
		program_reset_i=1;program_start_request_i=0;
		repeat(3)@(negedge clk_i);program_reset_i=0;
		command_index=0;execute_count=0;
		foreach(word_count[q])begin
			word_count[q]=0;
		end
		foreach(dispatch_seen[q])begin
			dispatch_seen[q]=0;
		end
		foreach(output_count[r])begin
			output_count[r]=0;consume_count[r]=0;
			config_seen[r]=0;row_exec_seen[r]=0;bypass_seen[r]=0;
		end
		expected_iterations=id==2?3:((id==3 || id==6)?0:1);
		command_count=id==2?2:(id==6?6:1);
		for(int q=0;q<2;q++)begin

			if(id==6)begin
				// More configurations than the real three-entry FU FIFO can
				// retain while the first resident command awaits SRAM input.
				for(int event_index=0;event_index<6;event_index++)begin
					append_word(q,config_word(q,q==0?1:0,1));
				end
			end
			else if(id==7)begin
				append_word(q,config_word(q,q==0?1:0,1));
			end
			else begin
			// Deliberately different arrival cycles prove independent queue dispatch.
			append_word(q,96'((3+q)*4+1));
			append_word(q,config_word(q,q==0?1:0,id==2?2:1));
			if(id==2)begin
				append_word(q,96'((80-(4+q))*4+1));
				append_word(q,config_word(q,q==0?3:0,1));
			end
			if(id==3 && q==1)begin
				// A legal but incompatible repeat count cannot be silently merged.
				word_count[q]=1;append_word(q,config_word(q,0,2));
			end
			end
			command(0,q);command(1,q);command(2,q);
		end

		// Eight independent Bank-local MEM programs read real SRAM. Each Bank
		// provides one byte Stream across four rows and eight Lanes.
		if(id!=3 && id!=6)begin
			for(int bank=0;bank<8;bank++)begin
				logic [95:0] payload;
				payload=0;
				payload[34:3]=25;
				payload[47:35]=1;
				payload[59:49]=11'(2+((32+(bank<4?bank:bank+12))<<4));
				payload[70:60]=11'(expected_iterations-1);
				payload[78:71]=39; // Inner interval=40, zero address stride.
				append_word(8+bank,96'h17);
				append_word(8+bank,payload);
				command(0,8+bank);command(1,8+bank);command(2,8+bank);
			end
		end
		command(5,0);
		program_load_start_command_count_i=6'(command_index);
		program_load_start_valid_i=1;#1;check(program_load_start_ready_o,"load start");
		@(posedge clk_i);@(negedge clk_i);program_load_start_valid_i=0;
		serve(0);serve(1);
		if(id!=3 && id!=6)begin
			for(int bank=0;bank<8;bank++)begin
				serve(8+bank);
			end
		end
		timeout=0;
		while(!program_ready_o && !program_fault_o && timeout<3000)begin
			@(negedge clk_i);timeout++;
		end
		check(program_ready_o && program_load_complete_o && !program_fault_o,"load committed and frontend primed");
		program_start_request_i=1;program_dependencies_ready_i=1;
		#1;timeout=0;
		while(!program_start_ack_o && timeout<50)begin
			@(negedge clk_i);timeout++;
		end
		check(program_start_ack_o,"START acknowledged");
		@(posedge clk_i);@(negedge clk_i);program_start_request_i=0;
		sample_enable=1;
		for(int step=0;step<240;step++)begin
			mem_west_edge_valid_i=0;mem_west_edge_data_i=0;
			// Place an independent producer on the result cell while the real MEM-fed ADD is returning.
			if(id==9 && program_schedule_cycle_o==32)begin
				check(`VXM_SLICE.produced_valid[128]===1'b1 && !stream_conflict_o,
					"the returning row-zero ALU result owns this cell before collision");
				sample_enable=0;
				mem_east_edge_valid_i[128]=1'b1;
				mem_east_edge_data_i[128*64+:64]=64'hc011_1de0_deaf_beef;
				#1;
				check(`VXM_SLICE.bridge_conflict && boundary_data[128*64+:64]===64'hc011_1de0_deaf_beef,
					"external East retains priority at a colliding result cell");
				@(posedge clk_i); @(negedge clk_i);
				check(`VXM_SLICE.conflict_o && stream_conflict_o===2'b11,
					"registered bridge conflict reaches both top-level hemisphere status bits");
				mem_east_edge_valid_i='0;
				$display("VXM_STREAM_CONFLICT_PASS checks=%0d",checks);
				return;
			end
			// Two external East producers in distinct hemispheres and rows must keep their own cells.
			if(id==4 && step==12)begin
				mem_east_edge_valid_i[2*32+31]=1'b1;
				mem_east_edge_data_i[(2*32+31)*64+:64]=64'hface_b00c_c001_cafe;
				mem_east_edge_valid_i[128+32+30]=1'b1;
				mem_east_edge_data_i[(128+32+30)*64+:64]=64'h1234_5678_9abc_def0;
				#1;
				check(boundary_valid[2*32+31] && boundary_data[(2*32+31)*64+:64]===64'hface_b00c_c001_cafe,
					"external East in hemisphere zero retains row, stream and lane order");
				check(boundary_valid[128+32+30] && boundary_data[(128+32+30)*64+:64]===64'h1234_5678_9abc_def0,
					"external East in hemisphere one retains row, stream and lane order");
			end else begin
				mem_east_edge_valid_i='0;
			end
			@(posedge clk_i);@(negedge clk_i);
			if((id==3 || id==6) && program_fault_o)begin
				check(vxm_fault_o && execute_count==0 && !program_done_o,"unsupported bundle or full FIFO faults before Execute");
				if(id==6)begin
					check(dut.u_fu_subsystems.u_vxm_subsystem.queue_fault==8'h03 &&
						dut.u_fu_subsystems.u_vxm_subsystem.gen_queue[0].u_config_fifo.level_o==3,
						"the actual FU FIFO is full and both queue deadline checks fault");
					check(program_schedule_cycle_o==5 && !dut.u_fu_subsystems.u_vxm_subsystem.bundle_fault_q,
						"Cycle4 deadline failure is observed after its edge, not a bundle-format fault");
				end
				else begin
					check(dut.u_fu_subsystems.u_vxm_subsystem.bundle_fault_q &&
						dut.u_fu_subsystems.u_vxm_subsystem.queue_fault==0,
						"nonuniform repeat is a bundle capability fault, not a dispatch failure");
				end
				repeat(4)@(negedge clk_i);
				check(program_fault_o && execute_count==0,"sticky fault no retry");
				check(dispatch_valid==0,"faulted configurations are not reoffered after the deadline");
				break;
			end
			if(program_done_o)begin
				$display("DONE scenario=%0d cycle=%0d",scenario,program_schedule_cycle_o);
				break;
			end
		end
		sample_enable=0;
		if(id!=3 && id!=6)begin
			check(program_done_o && !program_fault_o && !vxm_fault_o,"system Done after drain");
			check(execute_count==expected_iterations,"exact Execute count");
			for(int row=0;row<4;row++)begin
				check(output_count[row]==expected_iterations,"all row/mirror outputs");
				check(consume_count[row]==expected_iterations,"all row input beats consumed once");
				if(id==5)begin
					check(bypass_seen[row]==expected_iterations,"all unconsumed RHS Stream pairs crossed to the opposite boundary");
				end
				check(row_exec_seen[row]==expected_iterations && config_seen[row]==command_count,"all four rows accept every configuration/Execute once");
			end
			for(int q=0;q<2;q++)begin
				check(dispatch_seen[q]==command_count,"each queue dispatches once per config");
			end
		end
		if(id==3 || id==6)begin
			check(program_fault_o && !program_done_o,"negative scenario must reach Fault");
		end
		$display("CASE_PASS scenario=%0d executes=%0d",id,execute_count);
	endtask
	always @(posedge clk_i)begin
		if(rst_ni && !program_reset_i)begin
			if(dut.vxm_program_valid && dut.vxm_program_ready)begin
				$display("LOAD fire control=%0d queue=%0d address=%0d strb=%h last=%b",dut.vxm_program_control,dut.vxm_program_destination[7:0],dut.vxm_program_address,dut.vxm_program_strb,dut.vxm_program_last);
			end
			if(sample_enable)begin
				if(`VXM_SLICE.global_issue_valid_i)begin
					check(`VXM_SLICE.sequential_i && `VXM_SLICE.seq_config_ready_o, "accepted program drives Sequential mode and a ready Slice");
					check(`VXM_SLICE.local_issue_valid_i === 8'h03 && `VXM_SLICE.global_issue_instruction_i === 15'b0,
						"two active locals, FP16, left-to-right, length two at the Slice input");
					check(`VXM_SLICE.local_issue_instruction_i === (scenario==5 ? 56'd33 : (config_seen[0]==0 ? 56'd1 : 56'd3)),
						"decoded ADD, immediate ADD or MUL at the Slice input");
				end
				if(`VXM_SLICE.seq_execute_i)begin
					check(`VXM_SLICE.sequential_i && `VXM_SLICE.seq_execute_ready_o && `VXM_SLICE.seq_phase_i===4'h9,
						"a ready sequential Slice accepts the buffered controller phase");
				end
				if(|mem_west_edge_valid_i || |dut.u_fu_subsystems.mem_to_vxm_west_valid)begin
					$display("STREAM cycle=%0d external=%h vxm_input=%h",program_schedule_cycle_o,mem_west_edge_valid_i,dut.u_fu_subsystems.mem_to_vxm_west_valid);
				end
				for(int q=0;q<8;q++)begin
					if(dispatch_valid[q] && dispatch_ready[q])begin
						check(program_schedule_cycle_o==(scenario==6?dispatch_seen[q]:(scenario==7?0:(dispatch_seen[q]==0?3+q:80))),"absolute per-queue configuration deadline");
						dispatch_seen[q]++;
						$display("DISPATCH cycle=%0d queue=%0d",program_schedule_cycle_o,q);
					end
					else if(dispatch_valid[q])begin
						$display("DEADLINE_REJECT cycle=%0d queue=%0d",program_schedule_cycle_o,q);
					end
				end
				if(dut.u_fu_subsystems.u_vxm_subsystem.execute_valid && dut.u_fu_subsystems.u_vxm_subsystem.execute_ready)begin
					execute_cycle[execute_count]=program_schedule_cycle_o;
					feed_cycle[execute_count]=program_schedule_cycle_o+1;
					execute_count++;
				end
				for(int row=0;row<4;row++)begin
					if(row_config[row])begin
						check(program_schedule_cycle_o==(config_seen[row]==0?((scenario==6 || scenario==7)?3:7)+row:83+row),"fixed configuration row wave");
						check(dut.u_fu_subsystems.u_vxm_subsystem.u_execution.tile_local_valid[row*8+:8]==8'h03 &&
							dut.u_fu_subsystems.u_vxm_subsystem.u_execution.tile_global_config[row*15+:15]==0,
							"Tile receives the correct Active mask and derived Global");
						check(dut.u_fu_subsystems.u_vxm_subsystem.u_execution.tile_local_instruction[row*56+:56]==
							(scenario==5?56'd33:(config_seen[row]==0?56'd1:56'd3)),"Tile receives ADD/MUL plus BYPASS, not stale locals");
						if(scenario==5)begin
							check(row_immediate_valid[row]===8'h01 && row_immediate[row][31:0]===32'h4000,
								"immediate survives the complete four-row configuration path");
						end
						config_seen[row]++;
						$display("CONFIG cycle=%0d row=%0d active=%h global=%h local=%h",program_schedule_cycle_o,row,dut.u_fu_subsystems.u_vxm_subsystem.config_active,dut.u_fu_subsystems.u_vxm_subsystem.config_global,dut.u_fu_subsystems.u_vxm_subsystem.config_local);
					end
					if(row_execute[row])begin
						check(program_schedule_cycle_o==execute_cycle[row_exec_seen[row]]+1+row,"fixed Execute row wave");
						check(row_execute_ready[row] && row_phase[row]===4'h9,"compact phase is unchanged on every repetition");
						if(scenario==5)begin
							check(row_immediate_valid[row]===8'h01 && row_immediate[row][31:0]===32'h4000,
								"immediate remains paired with Execute through the last row");
						end
						row_exec_seen[row]++;
						$display("EXEC cycle=%0d row=%0d phase=%h",program_schedule_cycle_o,row,dut.u_fu_subsystems.u_vxm_subsystem.repeat_phase);
					end
					if(consumed[row*32])begin
						check(program_schedule_cycle_o==27+row+40*consume_count[row],"MEM Read and SRAM/SRF row arrival cycle");
						consume_count[row]++;
						// With an immediate RHS, both mirrored heads leave the SRAM RHS bytes available to the bridge.
						if(scenario==5)begin
							for(int mirror=0;mirror<2;mirror++)begin
								int st;
								st=row*32+mirror*16+2;
								check(`VXM_SLICE.west_from_mem_valid_i[st+:2]===2'b11 && boundary_valid[128+st+:2]===2'b11 &&
									boundary_data[(128+st)*64+:128]===`VXM_SLICE.west_from_mem_data_i[st*64+:128],
									"unconsumed RHS reached the opposite hemisphere on the same row and stream");
							end
							bypass_seen[row]++;
						end
						check(consumed[row*32+:4]==(scenario==5?4'h3:4'hf) && consumed[row*32+16+:4]==(scenario==5?4'h3:4'hf),"both mirrored heads consume exactly the selected Stream operands");
						$display("CONSUME cycle=%0d row=%0d",program_schedule_cycle_o,row);
					end
					if(boundary_valid[128+row*32])begin
						check(program_schedule_cycle_o==32+row+40*output_count[row]+((scenario==2 && output_count[row]==2)?1:0),"actual ALU result cycle at right MEM boundary");
						for(int mirror=0;mirror<2;mirror++)begin
							check(boundary_valid[128+row*32+mirror*8+:2]==2'b11,"right MEM output Stream pair valid");
							for(int lane=0;lane<8;lane++)begin
								check({boundary_data[(128+row*32+mirror*8+1)*64+lane*8+:8],boundary_data[(128+row*32+mirror*8)*64+lane*8+:8]}===result_value(row,lane,output_count[row]),"right boundary FP16 value and Lane mapping");
							end
						end
						output_cycle[row][output_count[row]]=program_schedule_cycle_o;
						$display("RESULT cycle=%0d row=%0d value=%h",program_schedule_cycle_o,row,boundary_data[(128+row*32+1)*64+:8]);
						output_count[row]++;
					end
				end
				if(scenario!=3 && scenario!=6)begin
					check(!program_fault_o && !vxm_fault_o && stream_conflict_o==0,"legal run remains fault free");
				end
			end
		end
	end
 initial begin
 clk_i='0;
 rst_ni='0;
 program_reset_i='0;
 program_cmd_write_valid_i='0;
 program_cmd_write_address_i='0;
 program_cmd_write_opcode_i='0;
 program_cmd_write_source_address_i='0;
 program_cmd_write_byte_count_i='0;
 program_cmd_write_destination_i='0;
 program_cmd_write_format_i='0;
 program_cmd_write_encoding_mode_i='0;
 program_cmd_write_imem_base_address_i='0;
 program_cmd_write_image_first_i='0;
 program_cmd_write_image_last_i='0;
 program_cmd_write_expected_word_count_i='0;
 program_cmd_write_jump_address_i='0;
 program_load_start_valid_i='0;
 program_load_start_command_count_i='0;
 program_ddr_read_req_ready_i='0;
 program_ddr_read_rsp_valid_i='0;
 program_ddr_read_rsp_data_i='0;
 program_ddr_read_rsp_keep_i='0;
 program_ddr_read_rsp_last_i='0;
 program_ddr_read_rsp_id_i='0;
 program_ddr_read_rsp_error_i='0;
 program_start_request_i='0;
 program_dependencies_ready_i='0;
 qctl_load_mode_i='0;
 qctl_partition_valid_i='0;
 qctl_partition_queue_i='0;
 qctl_partition_base_i='0;
 qctl_partition_count_i='0;
 qctl_partition_generation_i='0;
 qctl_load_valid_i='0;
 qctl_load_address_i='0;
 qctl_load_data_i='0;
 qctl_sync_participant_mask_i='0;
 qctl_event_valid_i='0;
 qctl_event_tag_i='0;
 qctl_event_target_mask_i='0;
 qctl_mem_packet_retired_i='0;
 mem_east_edge_valid_i='0;
 mem_east_edge_data_i='0;
 mem_west_edge_valid_i='0;
 mem_west_edge_data_i='0;

		checks=0;sample_enable=0;repeat(4)@(negedge clk_i);rst_ni=1;
		if ($test$plusargs("NATIVE_VXM_CONFLICT")) begin run_case(9); $finish; end
		if ($test$plusargs("NATIVE_VXM_EIGHT")) begin run_eight_frontends(); $finish; end
		if ($test$plusargs("NATIVE_VXM_PRESSURE")) begin run_case(6); $finish; end
		run_case(1);
		run_case(2);
		run_case(3);
		run_case(4);
		run_case(5);
		run_case(6);
		run_case(7);
		$display("VXM_SEQUENTIAL_PROGRAM_PASS scenarios=7 checks=%0d",checks);
		$finish;
	end
	initial begin
		#300000;$fatal(1,"watchdog");
	end
`undef VXM_SLICE
endmodule

