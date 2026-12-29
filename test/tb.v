`default_nettype none
`timescale 1ns / 1ps

// Cocotb drives the regs. loopback ties RX (uio bit 1) to the resolved TX
// pad (uio bit 0) with a pull-up when TX is released. od_mask enables
// wired-AND open-drain modeling per bit (bench sets uio_in=1 to release
// with pull-up, 0 to pull low). Spec section 9: zero pad delay.
module tb;
    reg clk;
    reg rst_n;
    reg ena;
    reg [7:0] ui_in;
    reg [7:0] uio_in;
    reg loopback;
    reg [7:0] od_mask;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    wire rx_pin = uio_oe[0] ? uio_out[0] : 1'b1;
    wire [7:0] base_in = loopback ? {uio_in[7:2], rx_pin, uio_in[0]} : uio_in;
    wire [7:0] od_in = (~(uio_oe & ~uio_out)) & uio_in;
    wire [7:0] pin_in = (od_mask & od_in) | (~od_mask & base_in);

    initial begin
        $dumpfile("tb.fst");
        $dumpvars(0, tb);
        loopback = 1'b0;
        od_mask = 8'h00;
    end

    tt_um_pairlane user_project (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (pin_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

`ifndef GL_TEST
    // Golden SPEC model (verif/golden), driven by the same host port and
    // pad inputs as the tapeout RTL. Only test_differential reads these;
    // all other suites drive/observe the tapeout instance above.
    wire [7:0] g_uo_out;
    wire [7:0] g_uio_out;
    wire [7:0] g_uio_oe;
    tt_um_pair_lane golden_project (
        .ui_in  (ui_in),
        .uo_out (g_uo_out),
        .uio_in (pin_in),
        .uio_out(g_uio_out),
        .uio_oe (g_uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );
`include "monitor.svh"
`endif
endmodule
`default_nettype wire
