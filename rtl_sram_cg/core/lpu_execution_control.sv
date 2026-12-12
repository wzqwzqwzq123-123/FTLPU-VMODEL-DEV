// Global START, run clock and retirement predicate; no second clock per hemisphere.
module lpu_execution_control #(parameter bit ENABLE_QCTL=0) (
    input logic clk_i, rst_ni, program_reset_i, segment_retired_i, program_start_i,
    input logic [1:0] half_ready, half_idle, half_busy, half_frontend_fault,
                      half_route_error, half_relay_fault, half_mem_program_error,
    input logic [1:0] commit_valid_q,
    input logic external_edge_valid, raw_ready, raw_idle, raw_fault, vxm_busy,
    input logic compat_ready, compat_idle, compat_fault,
    input logic qctl_all_primed, qctl_all_done, qctl_fault_o,
    output logic program_start_ready_o, all_frontends_ready_o, all_frontends_idle_o,
                 execution_drained_o, started_o, execution_run, datapath_enabled_q, frontend_fault_o,
    output logic [5:0] frontend_fault_code_o,
    output logic [31:0] schedule_cycle_o
);
    localparam logic [5:0] FAULT_NONE = 6'd0;
    localparam logic [5:0] FAULT_ROUTE = 6'd1;
    localparam logic [5:0] FAULT_FRONTEND = 6'd2;
    localparam logic [5:0] FAULT_QCTL = 6'd3;
    logic started_q, route_fault_q;
    logic [31:0] schedule_cycle_q;
    assign execution_run = started_q && !segment_retired_i;
    assign started_o = started_q;
    assign schedule_cycle_o = schedule_cycle_q;
    assign all_frontends_ready_o = (&half_ready) && raw_ready && compat_ready &&
        (!ENABLE_QCTL || qctl_all_primed) && !(|commit_valid_q) && !frontend_fault_o;
    assign all_frontends_idle_o = (&half_idle) && raw_idle && compat_idle &&
        (!ENABLE_QCTL || qctl_all_done) && !(|commit_valid_q);
    assign execution_drained_o = !(|half_busy) && !vxm_busy && !external_edge_valid;
    assign program_start_ready_o = all_frontends_ready_o && !started_q;
    wire frontend_error = (|half_frontend_fault) || raw_fault || compat_fault;
    assign frontend_fault_o = (|half_relay_fault) || (|half_mem_program_error) ||
        route_fault_q || frontend_error || (ENABLE_QCTL && qctl_fault_o);
    assign frontend_fault_code_o = route_fault_q ? FAULT_ROUTE : frontend_error ? FAULT_FRONTEND :
        (ENABLE_QCTL && qctl_fault_o) ? FAULT_QCTL : FAULT_NONE;
    // Schedule Cycle 0 becomes visible on the accepted START edge.
    // Segment re-arm clears issue state, but keeps datapath SRAM/weights live.
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) datapath_enabled_q <= 1'b0;
        else if (program_start_i && program_start_ready_o) datapath_enabled_q <= 1'b1;
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)begin
            started_q <= 1'b0;
            schedule_cycle_q <= '0;
        end
        else if(program_reset_i)begin
            started_q <= 1'b0;
            schedule_cycle_q <= '0;
        end
        else begin
            if(program_start_i && program_start_ready_o)begin
                started_q <= 1'b1;
            end
            if(execution_run)begin
                schedule_cycle_q <= schedule_cycle_q + 1'b1;
            end
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if(!rst_ni)begin
            route_fault_q <= 1'b0;
        end
        else if(program_reset_i)begin
            route_fault_q <= 1'b0;
        end
        else if(!route_fault_q && (|half_route_error))begin
            route_fault_q <= 1'b1;
        end
    end
endmodule
