/*
 * Copyright (c) 2026 Ankit Gupta
 * SPDX-License-Identifier: Apache-2.0
 *
 * Eight pads. Lower lane number wins a pad. Same-lane P and Q index
 * leaves Q unmapped. Open-drain: 0 pulls down, 1 releases.
 */

`default_nettype none

module pin_map (
    input  wire [7:0] uio_in,
    output reg  [7:0] uio_out,
    output reg  [7:0] uio_oe,

    input  wire [3:0] p_level,
    input  wire [3:0] p_dir,
    input  wire [3:0] p_od,
    input  wire [3:0] q_level,
    input  wire [3:0] q_dir,
    input  wire [3:0] q_od,
    input  wire [3:0] lane_en,   // 1 = lane is enabled; disabled lanes never own pads
    // lane 0 in [2:0], lane 1 in [5:3], lane 2 in [8:6], lane 3 in [11:9]
    input  wire [11:0] p_sel,
    input  wire [11:0] q_sel,

    output reg [3:0] p_sample,
    output reg [3:0] q_sample
);

    integer ln;
    reg [7:0] taken;
    reg [2:0] idx_p;
    reg [2:0] idx_q;
    reg       lvl;
    reg       dir;
    reg       od;

    always @* begin
        uio_out  = 8'h00;
        uio_oe   = 8'h00;
        p_sample = 4'h0;
        q_sample = 4'h0;
        taken    = 8'h00;

        for (ln = 0; ln < 4; ln = ln + 1) begin
            idx_p = p_sel[ln * 3 +: 3];
            lvl   = p_level[ln];
            dir   = p_dir[ln];
            od    = p_od[ln];
            if (lane_en[ln] && !taken[idx_p]) begin
                taken[idx_p]   = 1'b1;
                uio_out[idx_p] = od ? 1'b0 : (dir ? lvl : 1'b0);
                uio_oe[idx_p]  = od ? ~lvl : (dir ? 1'b1 : 1'b0);
                p_sample[ln]   = uio_in[idx_p];
            end

            idx_q = q_sel[ln * 3 +: 3];
            lvl   = q_level[ln];
            dir   = q_dir[ln];
            od    = q_od[ln];
            if (lane_en[ln] && idx_q != idx_p && !taken[idx_q]) begin
                taken[idx_q]   = 1'b1;
                uio_out[idx_q] = od ? 1'b0 : (dir ? lvl : 1'b0);
                uio_oe[idx_q]  = od ? ~lvl : (dir ? 1'b1 : 1'b0);
                q_sample[ln]   = uio_in[idx_q];
            end
        end
    end

endmodule

`default_nettype wire
