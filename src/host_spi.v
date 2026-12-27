/*
 * Copyright (c) 2026 Ankit Gupta
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host port on ui/uo. SPI mode 0, 32-bit words, MSB first.
 * SCK must stay high and low for several clk cycles (synchronizer).
 * The first word after CS_n falls shifts out 0. A read result is
 * shifted out on the next word.
 */

`default_nettype none

module host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sck,
    input  wire        mosi,
    input  wire        cs_n,
    output wire        miso,
    input  wire [15:0] rdata,

    output reg         word_done,
    output reg  [31:0] word_q
);

    reg [1:0] sck_s;
    reg [1:0] cs_s;
    reg [1:0] mosi_s;
    reg       sck_d;
    reg       cs_d;

    reg [5:0]  bitcnt;
    reg [31:0] mosi_sr;
    reg [31:0] miso_sr;
    reg        miso_pin;
    reg [31:0] result;

    wire cs_l   = cs_s[1];
    wire sck_l  = sck_s[1];
    wire mosi_l = mosi_s[1];
    wire cs_fall  = cs_d & ~cs_l;
    wire sck_rise = ~sck_d & sck_l & ~cs_l;
    wire sck_fall = sck_d & ~sck_l & ~cs_l;

    wire [3:0] op_q = word_q[31:28];

    assign miso = cs_l ? 1'b0 : miso_pin;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_s    <= 2'b00;
            cs_s     <= 2'b11;
            mosi_s   <= 2'b00;
            sck_d    <= 1'b0;
            cs_d     <= 1'b1;
            bitcnt   <= 6'd0;
            mosi_sr  <= 32'h0;
            miso_sr  <= 32'h0;
            miso_pin <= 1'b0;
            result   <= 32'h0;
            word_q   <= 32'h0;
            word_done <= 1'b0;
        end else begin
            sck_s  <= {sck_s[0], sck};
            cs_s   <= {cs_s[0], cs_n};
            mosi_s <= {mosi_s[0], mosi};
            sck_d  <= sck_l;
            cs_d   <= cs_l;

            word_done <= 1'b0;

            if (word_done) begin
                if (op_q == 4'h2)
                    result <= {8'h00, word_q[23:16], rdata};
                else
                    result <= 32'h0;
            end

            if (cs_fall) begin
                bitcnt   <= 6'd0;
                mosi_sr  <= 32'h0;
                miso_sr  <= 32'h0;
                miso_pin <= 1'b0;
            end else if (sck_rise && bitcnt < 6'd32) begin
                mosi_sr <= {mosi_sr[30:0], mosi_l};
                if (bitcnt == 6'd31) begin
                    word_q    <= {mosi_sr[30:0], mosi_l};
                    word_done <= 1'b1;
                end
                bitcnt <= bitcnt + 6'd1;
            end else if (sck_fall) begin
                if (bitcnt == 6'd32) begin
                    miso_pin <= result[31];
                    miso_sr  <= {result[30:0], 1'b0};
                    bitcnt   <= 6'd0;
                end else if (bitcnt != 6'd0) begin
                    miso_pin <= miso_sr[31];
                    miso_sr  <= {miso_sr[30:0], 1'b0};
                end
            end
        end
    end

endmodule

`default_nettype wire
