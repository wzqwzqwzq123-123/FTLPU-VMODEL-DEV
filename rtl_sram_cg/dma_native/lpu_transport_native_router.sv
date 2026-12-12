// Product transport: lpu transport native router.
`timescale 1ns/1ps
module lpu_transport_native_router #(
    parameter bit WAVE = 1'b0,
    parameter integer W = 256
) (
    input wire bg_active,
    input wire sc_req,
    input wire mem_req,
    input wire pick,
    input wire peer_busy_o,
    input wire ip_busy,
    input wire ip_req,
    input wire peer_req,
    input wire native_mem_ready,
    input wire wave_live,
    input wire native_ret,
    input wire wave_peer,
    input wire host_ctx,
    input wire native_err,
    input wire sc_mem_ready,
    input wire ip_write,
    input wire peer_write,
    input wire mem_write,
    input wire wave_half,
    input wire ip_hem,
    input wire peer_hem,
    input wire mem_hem,
    input wire [6:0] ip_bank,
    input wire [6:0] peer_bank,
    input wire [6:0] mem_bank,
    input wire [4:0] ip_sr,
    input wire [4:0] peer_result_sr_o,
    input wire [4:0] active_stream,
    input wire [14:0] ip_row,
    input wire [14:0] peer_row,
    input wire [14:0] mem_row,
    input wire [W-1:0] ip_data,
    input wire [W-1:0] peer_payload,
    input wire [W-1:0] mem_data,
    output logic native_req,
    output logic peer_sel,
    output logic bus_req,
    output logic bus_ready,
    output logic data_ready,
    output logic peer_ready,
    output logic data_return,
    output logic peer_return,
    output logic mem_ret,
    output logic mem_err,
    output logic mem_ready,
    output logic route_req,
    output logic route_write,
    output logic route_half,
    output logic [6:0] route_bank,
    output logic [4:0] route_sr,
    output logic [14:0] route_row,
    output logic [W-1:0] route_data,
    output logic sched_ready,
    output logic program_native_ready,
    output logic program_return,
    output logic program_error
);

    assign native_req=bg_active?sc_req:mem_req;
    assign peer_sel=WAVE?pick:peer_busy_o;
    assign bus_req=ip_busy?ip_req:(peer_sel?peer_req:native_req);
    assign bus_ready=native_mem_ready && !(WAVE && wave_live);
    assign data_ready=!ip_busy && !peer_sel && bus_ready;
    assign peer_ready=!ip_busy && peer_sel && bus_ready;
    assign data_return=native_ret && (WAVE?(wave_live && !wave_peer):!peer_busy_o);
    assign peer_return=native_ret && (WAVE?(wave_live && wave_peer):host_ctx);
    assign mem_ret=data_return;
    assign mem_err=data_return && native_err;
    assign mem_ready=bg_active?sc_mem_ready:data_ready;
    assign route_req=bus_req && !(WAVE && wave_live);
    assign route_write=ip_busy?ip_write:(peer_sel?peer_write:mem_write);
    assign route_half=WAVE && wave_live?wave_half:(ip_busy?ip_hem:(peer_sel?peer_hem:mem_hem));
    assign route_bank=ip_busy?ip_bank:(peer_sel?peer_bank:mem_bank);
    assign route_sr=ip_busy?ip_sr:(peer_sel?peer_result_sr_o:active_stream);
    assign route_row=ip_busy?ip_row:(peer_sel?peer_row:mem_row);
    assign route_data=ip_busy?ip_data:(peer_sel?peer_payload:mem_data);
    assign sched_ready=WAVE?(!wave_live && !host_ctx && !ip_busy && native_mem_ready):native_mem_ready;
    assign program_native_ready=native_mem_ready && ip_busy && !(WAVE && wave_live);
    assign program_return=native_ret && ip_busy;
    assign program_error=native_err && ip_busy;
endmodule
