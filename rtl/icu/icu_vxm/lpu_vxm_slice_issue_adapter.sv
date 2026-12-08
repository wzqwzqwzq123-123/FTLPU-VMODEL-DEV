// Adapt the DEV controller's registered Execute boundary to the Slice's row-zero issue port.
module lpu_vxm_slice_issue_adapter (
	input logic clk_i,
	input logic rst_ni,
	input logic run_i,

	// The controller retains one resident command until the entire Slice drains.
	input logic config_load_i,
	input logic [7:0] config_active_i,
	output logic config_ready_o,
	input logic execute_valid_i,
	output logic execute_ready_o,
	input logic [3:0] repeat_phase_i,

	// All active Local queues and the Global word commit on the same edge.
	input logic slice_config_ready_i,
	output logic [7:0] slice_local_valid_o,
	output logic slice_global_valid_o,

	// A transferred Execute reaches row zero on the following active clock edge.
	input logic slice_execute_ready_i,
	output logic slice_execute_o,
	output logic [3:0] slice_phase_o,

	// Include the pending launch and the native configuration wave in command retirement.
	input logic slice_idle_i,
	input logic slice_busy_i,
	output logic drained_o,
	output logic fault_o
);
	logic launch_q;
	logic [3:0] phase_q;

	// Only STATE_LOAD can request a configuration, after the previous command has retired.
	assign config_ready_o = run_i && slice_config_ready_i;
	assign slice_global_valid_o = config_load_i && config_ready_o;
	assign slice_local_valid_o = {8{slice_global_valid_o}} & config_active_i;

	// The native row-zero Execute is combinational. Retain DEV's one registered launch
	// and wait for all rows to drain before accepting another repetition.
	assign drained_o = !launch_q && slice_idle_i && !slice_busy_i;
	assign execute_ready_o = run_i && drained_o && slice_execute_ready_i;
	assign slice_execute_o = run_i && launch_q;
	assign slice_phase_o = phase_q;

	// Latch the phase with the accepted token. A rejected reserved launch faults on its
	// scheduled edge. The previous token cannot be retried as a later repetition.
	always_ff @(posedge clk_i or negedge rst_ni) begin
		if(!rst_ni)begin
			launch_q <= 1'b0;
			phase_q <= '0;
			fault_o <= 1'b0;
		end
		else if(run_i)begin
			launch_q <= execute_valid_i && execute_ready_o;
			if(execute_valid_i && execute_ready_o)begin
				phase_q <= repeat_phase_i;
			end
			if(launch_q && !slice_execute_ready_i)begin
				fault_o <= 1'b1;
			end
		end
	end
endmodule
