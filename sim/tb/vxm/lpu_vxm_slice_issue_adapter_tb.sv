`timescale 1ns/1ps
module lpu_vxm_slice_issue_adapter_tb;
	logic clk = 0;
	logic rst_n, run, load, valid, cfg_ready, accept, native_cfg_ready;
	logic native_ready, idle, busy, global_valid, launch, drained, fault;
	logic [7:0] active, local_valid;
	logic [3:0] phase, native_phase;
	integer checks = 0;
	always #5 clk = !clk;

	lpu_vxm_slice_issue_adapter dut (
		.clk_i(clk),
		.rst_ni(rst_n),
		.run_i(run),
		.config_load_i(load),
		.config_active_i(active),
		.config_ready_o(cfg_ready),
		.execute_valid_i(valid),
		.execute_ready_o(accept),
		.repeat_phase_i(phase),
		.slice_config_ready_i(native_cfg_ready),
		.slice_local_valid_o(local_valid),
		.slice_global_valid_o(global_valid),
		.slice_execute_ready_i(native_ready),
		.slice_execute_o(launch),
		.slice_phase_o(native_phase),
		.slice_idle_i(idle),
		.slice_busy_i(busy),
		.drained_o(drained),
		.fault_o(fault)
	);

	task automatic check(input logic ok, input string reason);
		checks++;
		if(ok !== 1'b1)begin
			$fatal(1, "%s", reason);
		end
	endtask

	task automatic tick;
		@(posedge clk);
		#1;
	endtask

	initial begin
		rst_n = 0;
		run = 1;
		load = 0;
		valid = 0;
		native_cfg_ready = 0;
		native_ready = 0;
		idle = 1;
		busy = 0;
		active = 8'hc3;
		phase = 4'h9;
		tick();
		rst_n = 1;
		load = 1;
		#1;
		check(!cfg_ready && !global_valid && local_valid == 0, "stalled configuration leaked");
		native_cfg_ready = 1;
		#1;
		check(cfg_ready && global_valid && local_valid == active, "active Local lanes must load with Global");
		tick();
		load = 0;
		valid = 1;
		busy = 1;
		native_ready = 1;
		#1;
		check(!accept && !launch && !drained, "configuration wave still busy");
		tick();
		busy = 0;
		idle = 0;
		#1;
		check(!accept && !launch && !drained, "a later row is still active");
		idle = 1;
		native_ready = 0;
		#1;
		check(!accept && !launch, "row zero denied Execute");
		native_ready = 1;
		#1;
		check(accept && !launch, "Execute must be registered");
		tick();
		valid = 0;
		phase = 4'h6;
		#1;
		check(launch && native_phase == 4'h9 && !accept && !drained, "accepted phase must travel with its token");
		tick();
		check(!launch && drained && !fault, "single Execute retired");
		valid = 1;
		tick();
		valid = 0;
		run = 0;
		#1;
		check(!launch && !accept && !cfg_ready && !drained, "halt must preserve the reserved token");
		tick();
		run = 1;
		#1;
		check(launch && native_phase == 4'h6, "reserved phase after resuming");
		native_ready = 0;
		tick();
		check(fault && !launch, "reject a reserved launch at its edge");
		native_ready = 1;
		tick();
		check(fault && !launch, "sticky fault; a missed launch must not recur");
		rst_n = 0;
		tick();
		check(!fault && !launch && drained, "reset clears fault and reserved token");
		$display("VXM_SLICE_ISSUE_ADAPTER_PASS checks=%0d", checks);
		$finish;
	end
endmodule
