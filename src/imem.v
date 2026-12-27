/*
 * Copyright (c) 2026 Ankit Gupta
 * SPDX-License-Identifier: Apache-2.0
 *
 * One lane's program store: 64 x 16 flops, one write port, one read port.
 * A foundry SRAM can replace this module later without an ISA change.
 */

`default_nettype none

module imem (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        we,
    input  wire [5:0]  waddr,
    input  wire [15:0] wdata,
    input  wire [5:0]  next_addr,
    output wire [15:0] rdata
);

    reg [15:0] mem [0:63];
    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 64; i = i + 1)
                mem[i] <= 16'h0000;
        end else if (we) begin
            mem[waddr] <= wdata;
        end
    end

    // One-hot word select advances with the PC. A write to the current
    // word is visible immediately after the write edge, as before.
    reg [63:0] select_word;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            select_word <= 64'd1;
        else
            select_word <= 64'd1 << next_addr;
    end

    genvar bitno, row;
    generate
        for (bitno = 0; bitno < 16; bitno = bitno + 1) begin : g_bit
            wire [63:0] column;
            for (row = 0; row < 64; row = row + 1) begin : g_row
                assign column[row] = mem[row][bitno];
            end
            assign rdata[bitno] = |(select_word & column);
        end
    endgenerate

endmodule

`default_nettype wire
