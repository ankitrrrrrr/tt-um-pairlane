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
    input  wire [5:0]  raddr,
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

    assign rdata = mem[raddr];

endmodule

`default_nettype wire
