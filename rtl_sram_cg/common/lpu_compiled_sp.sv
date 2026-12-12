// 1RW compiler macros. All seven use active-low CEN/WEN, no write-through,
// and the same nominal EMA settings. Q holds across writes and idle edges.
module lpu_compiled_sp #(
    parameter int WIDTH = 96, DEPTH = 3136,
    parameter int CELL_BITS = 96, CELL_WORDS = 3136,
    parameter int AW = DEPTH <= 1 ? 1 : $clog2(DEPTH)
) (
    input logic clk_i, enable_i, write_i,
    input logic [AW-1:0] addr_i,
    input logic [WIDTH-1:0] data_i,
    output wire [WIDTH-1:0] data_o
);
    localparam int BANKS = (DEPTH + CELL_WORDS - 1) / CELL_WORDS;
    localparam int SLICES = (WIDTH + CELL_BITS - 1) / CELL_BITS;
    localparam int ROW_BITS = $clog2(CELL_WORDS);
    localparam int BANK_BITS = BANKS <= 1 ? 1 : $clog2(BANKS);
    wire [BANK_BITS-1:0] bank = BANKS == 1 ? '0 : BANK_BITS'(addr_i / CELL_WORDS);
    wire [ROW_BITS-1:0] row = BANKS == 1 ? ROW_BITS'(addr_i) : ROW_BITS'(addr_i % CELL_WORDS);
    wire [SLICES*CELL_BITS-1:0] padded = (SLICES*CELL_BITS)'(data_i);
    wire [SLICES*CELL_BITS-1:0] bank_q[BANKS];
    logic [BANK_BITS-1:0] read_bank_q;
    logic bad_address_q;
    always_ff @(posedge clk_i) begin
        if (enable_i && !write_i) begin
            read_bank_q <= bank;
            bad_address_q <= !(int'({1'b0,addr_i}) < DEPTH);
        end
    end
    assign data_o = bad_address_q ? 'x : WIDTH'(bank_q[BANKS == 1 ? 0 : read_bank_q]);

    for (genvar b=0; b<BANKS; b++) begin : g_bank
        wire bank_access = enable_i && bank == b && int'({1'b0,addr_i}) < DEPTH;
        wire cen = !bank_access;
        wire bank_clk;
        // All width slices in this bank service the same read/write request.
        CKLNQD1BWP12T40P140 u_icg (.CP(clk_i), .E(bank_access), .TE(1'b0), .Q(bank_clk));
        for (genvar s=0; s<SLICES; s++) begin : g_slice
            wire [CELL_BITS-1:0] d = padded[s*CELL_BITS +: CELL_BITS];
            wire [CELL_BITS-1:0] q;
            assign bank_q[b][s*CELL_BITS +: CELL_BITS] = q;
            if (CELL_WORDS == 8192 && CELL_BITS == 64) begin : g_8192x64
                lpu_sp_8192x64 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else if (CELL_WORDS == 3136 && CELL_BITS == 96) begin : g_3136x96
                lpu_sp_3136x96 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else if (CELL_WORDS == 1568 && CELL_BITS == 96) begin : g_1568x96
                lpu_sp_1568x96 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else if (CELL_WORDS == 8192 && CELL_BITS == 128) begin : g_8192x128
                lpu_sp_8192x128 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else if (CELL_WORDS == 4096 && CELL_BITS == 128) begin : g_4096x128
                lpu_sp_4096x128 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else if (CELL_WORDS == 1536 && CELL_BITS == 96) begin : g_1536x96
                lpu_sp_1536x96 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else if (CELL_WORDS == 512 && CELL_BITS == 128) begin : g_512x128
                lpu_sp_512x128 u_ram (.clk(bank_clk), .cen(cen), .wen(!write_i), .a(row),
                    .d(d), .q(q), .ema(3'd3), .emaw(2'd1), .emas(1'b0), .ret1n(1'b1));
            end else begin : g_unsupported
                initial $fatal(1, "Unsupported compiler SRAM %0dx%0d", CELL_WORDS, CELL_BITS);
            end
        end
    end
endmodule
