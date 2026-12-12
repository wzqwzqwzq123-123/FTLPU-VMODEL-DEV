`timescale 1ns/1ps

// One physical MEM storage leaf for a fixed
// (hemisphere, mem_slice, bank, superlane) coordinate.
//
// The SRAM array is single-port: at most one complete-row Read or Write is
// accepted in a cycle. Reset clears only control/output state; SRAM contents
// are intentionally not reset.
module mem_bank_superlane_leaf #(
    parameter P_MEM_BANK_DEPTH_ROWS = 32768,
    parameter P_LANES_PER_TILE      = 8,
    parameter P_MEM_ELEMENT_BITS    = 8,
    parameter P_MEM_READ_TO_SR_CYCLES = 1,
    parameter P_MEM_FAULT_BITS      = 2,
    parameter P_MEM_ACTIVE_ROWS     = P_MEM_BANK_DEPTH_ROWS
) (
    input  wire                             clk_i,
    input  wire                             rst_ni,

    input  wire                             cmd_valid_i,
    input  wire [2:0]                       cmd_opcode_i,
    input  wire [14:0]                      cmd_row_i,
    input  wire                             cmd_stream_dir_i,
    input  wire [4:0]                       cmd_stream_idx_i,
    input  wire                             cmd_preserve_i,

    input  wire                             stream_valid_i,
    input  wire [P_LANES_PER_TILE*P_MEM_ELEMENT_BITS-1:0] stream_data_i,

    output reg                              stream_consume_o,

    output reg                              read_valid_o,
    output reg  [P_LANES_PER_TILE*P_MEM_ELEMENT_BITS-1:0] read_data_o,
    output reg                              read_stream_dir_o,
    output reg  [4:0]                       read_stream_idx_o,

    output reg                              fault_valid_o,
    output reg  [P_MEM_FAULT_BITS-1:0]      fault_code_o
);

    localparam P_ROW_BITS = P_LANES_PER_TILE * P_MEM_ELEMENT_BITS;

    localparam [2:0] MEM_OPCODE_READ  = 3'b000;
    localparam [2:0] MEM_OPCODE_WRITE = 3'b001;
    localparam [2:0] MEM_OPCODE_DIAGONAL_READ = 3'd5;
    localparam [2:0] MEM_OPCODE_DIAGONAL_WRITE = 3'd6;
    wire read_opcode = cmd_opcode_i == MEM_OPCODE_READ || cmd_opcode_i == MEM_OPCODE_DIAGONAL_READ;
    wire write_opcode = cmd_opcode_i == MEM_OPCODE_WRITE || cmd_opcode_i == MEM_OPCODE_DIAGONAL_WRITE;

    // IMPLEMENTATION CHOICE: the specification does not freeze numeric fault
    // encoding. These symbolic values are local to this first leaf model.
    localparam [P_MEM_FAULT_BITS-1:0] MEM_FAULT_NONE           = 0;
    localparam [P_MEM_FAULT_BITS-1:0] MEM_FAULT_ILLEGAL_OPCODE = 1;
    localparam [P_MEM_FAULT_BITS-1:0] MEM_FAULT_READ_PRESERVE  = 2;
    localparam [P_MEM_FAULT_BITS-1:0] MEM_FAULT_INVALID_WRITE  = 3;
    // Address errors share the existing illegal-request class. Detailed
    // causes are retained by the simulation checker, not a wider fault port.
    localparam [P_MEM_FAULT_BITS-1:0] MEM_FAULT_INVALID_ADDRESS = 1;

    wire address_ok = cmd_row_i < P_MEM_ACTIVE_ROWS && cmd_row_i < P_MEM_BANK_DEPTH_ROWS;
    wire read_fire = rst_ni && cmd_valid_i && address_ok && read_opcode && !cmd_preserve_i;
    wire write_fire = rst_ni && cmd_valid_i && address_ok && write_opcode && stream_valid_i &&
                      !(cmd_preserve_i && cmd_opcode_i == MEM_OPCODE_DIAGONAL_WRITE);
    wire [P_ROW_BITS-1:0] macro_q;
    logic has_read_q;
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) has_read_q <= 1'b0;
        else if (read_fire) has_read_q <= 1'b1;
    end
    assign read_data_o = has_read_q ? macro_q : '0;

    // Only active rows can be addressed. The functional data macro starts zero
    // once at power-up in simulation. An execution reset retains the words.
    lpu_compiled_sp #(.WIDTH(P_ROW_BITS), .DEPTH(P_MEM_ACTIVE_ROWS), .AW(15),
        .CELL_WORDS(8192), .CELL_BITS(64)) u_data (
        .clk_i, .enable_i(read_fire || write_fire), .write_i(write_fire),
        .addr_i(cmd_row_i), .data_i(stream_data_i), .data_o(macro_q));

`ifndef SYNTHESIS
    initial begin : check_parameters
        if (P_MEM_BANK_DEPTH_ROWS < 16 || P_MEM_BANK_DEPTH_ROWS > 32768 ||
            (P_MEM_BANK_DEPTH_ROWS & (P_MEM_BANK_DEPTH_ROWS-1)) != 0 ||
            P_MEM_ACTIVE_ROWS <= 0 || P_MEM_ACTIVE_ROWS > P_MEM_BANK_DEPTH_ROWS ||
            (P_MEM_ACTIVE_ROWS & (P_MEM_ACTIVE_ROWS-1)) != 0)
            $fatal(1, "%m illegal MEM physical/active depth");
        if (P_LANES_PER_TILE != 8 || P_MEM_ELEMENT_BITS != 8 ||
            P_MEM_READ_TO_SR_CYCLES != 1 || P_MEM_FAULT_BITS < 2)
            $fatal(1, "%m unsupported MEM leaf profile");
    end
`endif

    // P_MEM_READ_TO_SR_CYCLES is fixed to 1 for this implementation stage.
    // A legal Read is sampled at the active edge and produces one registered
    // response pulse carrying data and stream metadata.
    always @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            stream_consume_o  <= 1'b0;
            read_valid_o      <= 1'b0;
            read_stream_dir_o <= 1'b0;
            read_stream_idx_o <= 5'b0;
            fault_valid_o     <= 1'b0;
            fault_code_o      <= MEM_FAULT_NONE;
        end else begin
            // Event outputs are one-cycle pulses.
            stream_consume_o <= 1'b0;
            read_valid_o     <= 1'b0;
            fault_valid_o    <= 1'b0;
            fault_code_o     <= MEM_FAULT_NONE;

            if (cmd_valid_i &&
                (read_opcode || write_opcode) &&
                !(read_opcode && cmd_preserve_i) &&
                (cmd_row_i >= P_MEM_BANK_DEPTH_ROWS || cmd_row_i >= P_MEM_ACTIVE_ROWS)) begin
                // Reject before any array access, even for a missing Tap.
                fault_valid_o <= 1'b1;
                fault_code_o  <= MEM_FAULT_INVALID_ADDRESS;
            end else if (cmd_valid_i) begin
                case (cmd_opcode_i)
                    MEM_OPCODE_READ, MEM_OPCODE_DIAGONAL_READ: begin
                        if (cmd_preserve_i) begin
                            // preserve is not legal for Read.
                            fault_valid_o <= 1'b1;
                            fault_code_o  <= MEM_FAULT_READ_PRESERVE;
                        end else begin
                            read_stream_dir_o <= cmd_stream_dir_i;
                            read_stream_idx_o <= cmd_stream_idx_i;
                            read_valid_o      <= 1'b1;
                        end
                    end

                    MEM_OPCODE_WRITE, MEM_OPCODE_DIAGONAL_WRITE: begin
                        if (cmd_preserve_i && (cmd_opcode_i == MEM_OPCODE_DIAGONAL_WRITE)) begin
                            fault_valid_o <= 1'b1;
                            fault_code_o <= MEM_FAULT_ILLEGAL_OPCODE;
                        end else if (cmd_preserve_i) begin
                            // WriteTap stores a valid input without consuming it.
                        end else if (stream_valid_i) begin
                            stream_consume_o     <= 1'b1;
                        end else begin
                            // Missing data is a scheduling fault, not a write.
                            fault_valid_o <= 1'b1;
                            fault_code_o  <= MEM_FAULT_INVALID_WRITE;
                        end
                    end

                    default: begin
                        // 3'b010 is retired/illegal; 3'b011..111 are reserved.
                        fault_valid_o <= 1'b1;
                        fault_code_o  <= MEM_FAULT_ILLEGAL_OPCODE;
                    end
                endcase
            end
        end
    end

endmodule
