/*
 * Copyright (c) 2026 Ankit Gupta
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top-level TinyTapeout module for the 4-lane Pair-Lane Protocol Engine.
 * UART, SPI, I2C, SMBus, and Classic CAN are lane programs (docs/SPEC.md);
 * there is no dedicated protocol block.
 * Target: IHP 130nm CMOS5L (ihp-sg13g2 / ihp-sg13cmos5l), 8x4 tiles.
 */

`default_nettype none

module tt_um_pairlane (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    wire _ena_unused = ena;

    localparam [3:0] OP_NOP  = 4'h0;
    localparam [3:0] OP_WR   = 4'h1;
    localparam [3:0] OP_RD   = 4'h2;
    localparam [3:0] OP_WIM  = 4'h3;

`include "dft_params.vh"

    // DFT debug scan (SPEC section 10). ui_in[7] is the DFT strap: sampled
    // once at reset release into dft_mode, and also level-active so a
    // running chip can freeze for a live capture. ui_in[3]=capture,
    // ui_in[4]=shift enable, ui_in[5]=scan in, ui_in[6]=apply strobe,
    // uo_out[1]=scan out while DFT is active (0 otherwise, as before).
    reg        dft_mode;
    reg        dft_sampled;
    reg [DFT_W-1:0] dft_scan_reg;
    wire       dft_active  = dft_mode | ui_in[7];
    wire       dft_scan_out = dft_active & dft_scan_reg[DFT_W-1];

    // Host SPI interface
    wire        miso;
    reg  [15:0] rdata;
    wire        word_done;
    wire [31:0] word_q;

    assign uo_out = {6'b0, dft_scan_out, miso};

    host_spi u_host_spi (
        .clk       (clk),
        .rst_n     (rst_n),
        .sck       (ui_in[0]),
        .mosi      (ui_in[1]),
        .cs_n      (ui_in[2]),
        .miso      (miso),
        .rdata     (rdata),
        .word_done (word_done),
        .word_q    (word_q)
    );

    wire [3:0]  h_op    = word_q[31:28];
    wire [3:0]  h_ln    = word_q[27:24];
    wire [1:0]  h_lane  = word_q[25:24];
    wire [7:0]  h_addr  = word_q[23:16];
    wire [15:0] h_wdata = word_q[15:0];
    wire        h_ln_ok = (h_ln < 4'd4);

    // Global & per-lane CSRs
    reg        global_en;
    reg        lane_en   [0:3];
    reg        gang_next;
    reg        shift_dir [0:3];
    reg [15:0] div_r     [0:3];
    reg [2:0]  p_sel     [0:3];
    reg [2:0]  q_sel     [0:3];
    reg        mapped    [0:3];
    reg        p_od      [0:3];
    reg        q_od      [0:3];
    reg        r_od_2;
    reg        s_od_2;
    reg [1:0]  role      [0:3];

    // Lane outputs
    wire [5:0] pc_q         [0:3];
    wire       p_level      [0:3];
    wire       p_dir        [0:3];
    wire       q_level      [0:3];
    wire       q_dir        [0:3];
    wire       r_level      [0:3];
    wire       s_level      [0:3];
    wire       stalled      [0:3];
    wire       tx_empty     [0:3];
    wire       rx_nonempty  [0:3];
    wire [3:0] tx_count     [0:3];
    wire [3:0] rx_count     [0:3];
    wire       tx_full      [0:3];
    wire       rx_empty     [0:3];
    wire       tx_overflow  [0:3];
    wire       rx_underflow [0:3];
    wire [7:0] rx_head      [0:3];

    // DFT lane state slices (packed by lane.v per dft_params.vh)
    wire [109:0] lane_dft_state [0:3];
    wire [109:0] lane_apply_state [0:3];

    // Apply interlock (SPEC section 10): only with every lane disabled and
    // global enable clear. Refused apply is a no-op in both implementations.
    wire dft_apply_ok = dft_active & ui_in[6] & ~global_en &
                        ~lane_en[0] & ~lane_en[1] & ~lane_en[2] & ~lane_en[3];

    // Live state packed for capture, same bit map as the golden model.
    reg [DFT_W-1:0] dft_live;
    integer pk;
    always @* begin
        dft_live = {DFT_W{1'b0}};
        dft_live[DFT_OFF_GLOBAL_EN] = global_en;
        dft_live[DFT_OFF_GANG_NEXT] = gang_next;
        dft_live[DFT_OFF_R_OD_2]    = r_od_2;
        dft_live[DFT_OFF_S_OD_2]    = s_od_2;
        for (pk = 0; pk < 4; pk = pk + 1) begin
            dft_live[DFT_OFF_L0_LANE_EN   + pk*DFT_TOP_STRIDE] = lane_en[pk];
            dft_live[DFT_OFF_L0_SHIFT_DIR + pk*DFT_TOP_STRIDE] = shift_dir[pk];
            dft_live[DFT_OFF_L0_DIV       + pk*DFT_TOP_STRIDE +: 16] = div_r[pk];
            dft_live[DFT_OFF_L0_P_SEL     + pk*DFT_TOP_STRIDE +: 3]  = p_sel[pk];
            dft_live[DFT_OFF_L0_Q_SEL     + pk*DFT_TOP_STRIDE +: 3]  = q_sel[pk];
            dft_live[DFT_OFF_L0_MAPPED    + pk*DFT_TOP_STRIDE] = mapped[pk];
            dft_live[DFT_OFF_L0_P_OD      + pk*DFT_TOP_STRIDE] = p_od[pk];
            dft_live[DFT_OFF_L0_Q_OD      + pk*DFT_TOP_STRIDE] = q_od[pk];
            dft_live[DFT_OFF_L0_ROLE      + pk*DFT_TOP_STRIDE +: 2]  = role[pk];
            dft_live[DFT_GLOBAL_W + pk*DFT_LANE_W +: DFT_LANE_W] = lane_dft_state[pk];
        end
    end

    // Pin map wires
    wire [3:0] p_sample;
    wire [3:0] q_sample;
    wire       gang_active = lane_en[2] & gang_next;

    wire [3:0] pm_p_level = {gang_active ? r_level[2] : p_level[3], p_level[2], p_level[1], p_level[0]};
    wire [3:0] pm_p_dir   = {gang_active ? 1'b1       : p_dir[3],   p_dir[2],   p_dir[1],   p_dir[0]};
    wire [3:0] pm_p_od    = {gang_active ? r_od_2     : p_od[3],    p_od[2],    p_od[1],    p_od[0]};
    wire [3:0] pm_q_level = {gang_active ? s_level[2] : q_level[3], q_level[2], q_level[1], q_level[0]};
    wire [3:0] pm_q_dir   = {gang_active ? 1'b0       : q_dir[3],   q_dir[2],   q_dir[1],   q_dir[0]};
    wire [3:0] pm_q_od    = {gang_active ? s_od_2     : q_od[3],    q_od[2],    q_od[1],    q_od[0]};
    wire [3:0] pm_mapped  = {mapped[3], mapped[2], mapped[1], mapped[0]};
    wire [11:0] pm_p_sel  = {p_sel[3], p_sel[2], p_sel[1], p_sel[0]};
    wire [11:0] pm_q_sel  = {q_sel[3], q_sel[2], q_sel[1], q_sel[0]};

    pin_map u_pin_map (
        .uio_in   (uio_in),
        .uio_out  (uio_out),
        .uio_oe   (uio_oe),
        .p_level  (pm_p_level),
        .p_dir    (pm_p_dir),
        .p_od     (pm_p_od),
        .q_level  (pm_q_level),
        .q_dir    (pm_q_dir),
        .q_od     (pm_q_od),
        .lane_en  (pm_mapped),
        .p_sel    (pm_p_sel),
        .q_sel    (pm_q_sel),
        .p_sample (p_sample),
        .q_sample (q_sample)
    );

    // Lane strobe generation from host SPI
    reg [3:0] pc_we;
    reg [3:0] imem_we;
    reg [3:0] tx_push;
    reg [3:0] rx_pop;
    reg [3:0] clr_ov;
    reg [3:0] clr_uf;

    integer k;
    always @* begin
        pc_we   = 4'b0;
        imem_we = 4'b0;
        tx_push = 4'b0;
        rx_pop  = 4'b0;
        clr_ov  = 4'b0;
        clr_uf  = 4'b0;

        // In DFT mode executor/FIFO/imem host writes are ignored (SPEC 10);
        // config CSR writes in the block below still work so lanes can be
        // disabled for apply.
        if (word_done && h_ln_ok && !dft_active) begin
            if (h_op == OP_WIM && !lane_en[h_lane] && (h_addr < 8'd64)) begin
                imem_we[h_lane] = 1'b1;
            end else if (h_op == OP_WR) begin
                if (h_addr == 8'h14 && !lane_en[h_lane])
                    pc_we[h_lane] = 1'b1;
                else if (h_addr == 8'h15 && !lane_en[h_lane])
                    tx_push[h_lane] = 1'b1;
                else if (h_addr == 8'h17 && !lane_en[h_lane]) begin
                    clr_ov[h_lane] = h_wdata[8];
                    clr_uf[h_lane] = h_wdata[9];
                end
            end else if (h_op == OP_RD && h_addr == 8'h16) begin
                rx_pop[h_lane] = 1'b1;
            end
        end
    end

    // Read mux for host_spi (combinational, sampled on word_done)
    always @* begin
        rdata = 16'h0000;
        case (h_addr)
            8'h00: rdata = 16'h5031;
            8'h01: rdata = {15'b0, global_en};
            8'h02: rdata = {
                rx_nonempty[3], rx_nonempty[2], rx_nonempty[1], rx_nonempty[0],
                tx_empty[3],    tx_empty[2],    tx_empty[1],    tx_empty[0],
                (lane_en[3] & global_en), (lane_en[2] & global_en),
                (lane_en[1] & global_en), (lane_en[0] & global_en),
                stalled[3],     stalled[2],     stalled[1],     stalled[0]
            };
            8'h03: rdata = {8'b0, role[3], role[2], role[1], role[0]};
            8'h10: if (h_ln_ok) rdata = {13'b0, shift_dir[h_lane], (h_lane == 2'd2) ? gang_next : 1'b0, lane_en[h_lane]};
            8'h11: if (h_ln_ok) rdata = div_r[h_lane];
            8'h12: if (h_ln_ok) rdata = {9'b0, q_sel[h_lane], 1'b0, p_sel[h_lane]};
            8'h13: if (h_ln_ok) rdata = {12'b0, (h_lane == 2'd2) ? s_od_2 : 1'b0, (h_lane == 2'd2) ? r_od_2 : 1'b0, q_od[h_lane], p_od[h_lane]};
            8'h14: if (h_ln_ok) rdata = {10'b0, pc_q[h_lane]};
            8'h15: if (h_ln_ok) rdata = {12'b0, tx_count[h_lane]};
            8'h16: if (h_ln_ok) rdata = rx_empty[h_lane] ? 16'h0000 : {8'b0, rx_head[h_lane]};
            8'h17: if (h_ln_ok) rdata = {4'b0, rx_empty[h_lane], tx_full[h_lane], rx_underflow[h_lane], tx_overflow[h_lane], rx_count[h_lane], tx_count[h_lane]};
            8'h18: if (h_ln_ok) rdata = {14'b0, role[h_lane]};
            // 8'h20-8'h30: former CAN CSRs, removed; read 0 (default).
            default: rdata = 16'h0000;
        endcase
    end

    // CSR writes
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            global_en <= 1'b0;
            gang_next <= 1'b0;
            r_od_2    <= 1'b0;
            s_od_2    <= 1'b0;
            for (k = 0; k < 4; k = k + 1) begin
                lane_en[k]   <= 1'b0;
                shift_dir[k] <= 1'b0;
                div_r[k]     <= 16'd1;
                p_sel[k]     <= 3'd0;
                q_sel[k]     <= 3'd0;
                mapped[k]    <= 1'b0;
                p_od[k]      <= 1'b0;
                q_od[k]      <= 1'b0;
                role[k]      <= 2'd0;
            end
        end else if (dft_apply_ok) begin
            // SPEC section 10 apply, top-CSR half (lane half in lane.v).
            // Wins over a same-cycle host CSR write; do not pulse apply
            // during a host word (SPEC section 10).
            global_en <= dft_scan_reg[DFT_OFF_GLOBAL_EN];
            gang_next <= dft_scan_reg[DFT_OFF_GANG_NEXT];
            r_od_2    <= dft_scan_reg[DFT_OFF_R_OD_2];
            s_od_2    <= dft_scan_reg[DFT_OFF_S_OD_2];
            for (k = 0; k < 4; k = k + 1) begin
                lane_en[k]   <= dft_scan_reg[DFT_OFF_L0_LANE_EN   + k*DFT_TOP_STRIDE];
                shift_dir[k] <= dft_scan_reg[DFT_OFF_L0_SHIFT_DIR + k*DFT_TOP_STRIDE];
                div_r[k]     <= dft_scan_reg[DFT_OFF_L0_DIV       + k*DFT_TOP_STRIDE +: 16];
                p_sel[k]     <= dft_scan_reg[DFT_OFF_L0_P_SEL     + k*DFT_TOP_STRIDE +: 3];
                q_sel[k]     <= dft_scan_reg[DFT_OFF_L0_Q_SEL     + k*DFT_TOP_STRIDE +: 3];
                mapped[k]    <= dft_scan_reg[DFT_OFF_L0_MAPPED    + k*DFT_TOP_STRIDE];
                p_od[k]      <= dft_scan_reg[DFT_OFF_L0_P_OD      + k*DFT_TOP_STRIDE];
                q_od[k]      <= dft_scan_reg[DFT_OFF_L0_Q_OD      + k*DFT_TOP_STRIDE];
                role[k]      <= dft_scan_reg[DFT_OFF_L0_ROLE      + k*DFT_TOP_STRIDE +: 2];
            end
        end else if (word_done && h_op == OP_WR) begin
            if (h_addr == 8'h01) begin
                global_en <= h_wdata[0];
            end else if (h_ln_ok) begin
                if (h_addr == 8'h10) begin
                    if (lane_en[h_lane]) begin
                        if (!h_wdata[0])
                            lane_en[h_lane] <= 1'b0;
                    end else begin
                        lane_en[h_lane]   <= h_wdata[0];
                        shift_dir[h_lane] <= h_wdata[2];
                        if (h_lane == 2'd2)
                            gang_next <= h_wdata[1];
                    end
                end else if (!lane_en[h_lane]) begin
                    case (h_addr)
                        8'h11: div_r[h_lane] <= (h_wdata == 16'd0) ? 16'd1 : h_wdata;
                        8'h12: begin
                            p_sel[h_lane]  <= h_wdata[2:0];
                            q_sel[h_lane]  <= h_wdata[6:4];
                            mapped[h_lane] <= 1'b1;
                        end
                        8'h13: begin
                            p_od[h_lane] <= h_wdata[0];
                            q_od[h_lane] <= h_wdata[1];
                            if (h_lane == 2'd2) begin
                                r_od_2 <= h_wdata[2];
                                s_od_2 <= h_wdata[3];
                            end
                        end
                        8'h18: role[h_lane] <= h_wdata[1:0];
                        default: ;
                    endcase
                end
            end
        end
    end

    // Shadow chain: strap latch, capture (parallel load), shift.
    // Capture has priority over shift; apply loads from dft_scan_reg and
    // does not modify it. Assert capture/shift/apply one pin at a time.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dft_mode     <= 1'b0;
            dft_sampled  <= 1'b0;
            dft_scan_reg <= {DFT_W{1'b0}};
        end else begin
            if (!dft_sampled) begin
                dft_mode    <= ui_in[7];
                dft_sampled <= 1'b1;
            end
            if (dft_active) begin
                if (ui_in[3])
                    dft_scan_reg <= dft_live;
                else if (ui_in[4])
                    dft_scan_reg <= {dft_scan_reg[DFT_W-2:0], ui_in[5]};
            end
        end
    end

    // Four lane instances
    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : g_lane
            wire lane_run = global_en & lane_en[gi] & ~((gi == 3) ? gang_active : 1'b0) & ~dft_active;
            wire lane_gang = (gi == 2) ? gang_next : 1'b0;
            wire pin_r_in  = (gi == 2) ? p_sample[3] : 1'b0;
            wire pin_s_in  = (gi == 2) ? q_sample[3] : 1'b0;
            assign lane_apply_state[gi] = dft_scan_reg[DFT_GLOBAL_W + gi*DFT_LANE_W +: DFT_LANE_W];

            lane u_lane (
                .clk          (clk),
                .rst_n        (rst_n),
                .run          (lane_run),
                .gang_en      (lane_gang),
                .div_cfg      (div_r[gi]),
                .shift_dir    (shift_dir[gi]),
                .p_od         (p_od[gi]),
                .q_od         (q_od[gi]),
                .pin_p        (p_sample[gi]),
                .pin_q        (q_sample[gi]),
                .pin_r        (pin_r_in),
                .pin_s        (pin_s_in),
                .pc_we        (pc_we[gi]),
                .pc_wdata     (h_wdata[5:0]),
                .imem_we      (imem_we[gi]),
                .imem_waddr   (h_addr[5:0]),
                .imem_wdata   (h_wdata),
                .tx_push      (tx_push[gi]),
                .tx_wdata     (h_wdata[7:0]),
                .rx_pop       (rx_pop[gi]),
                .clr_ov       (clr_ov[gi]),
                .clr_uf       (clr_uf[gi]),
                .dft_freeze   (dft_active),
                .dft_apply    (dft_apply_ok),
                .dft_apply_state (lane_apply_state[gi]),
                .dft_state    (lane_dft_state[gi]),
                .pc_q         (pc_q[gi]),
                .p_level      (p_level[gi]),
                .p_dir        (p_dir[gi]),
                .q_level      (q_level[gi]),
                .q_dir        (q_dir[gi]),
                .r_level      (r_level[gi]),
                .s_level      (s_level[gi]),
                .stalled      (stalled[gi]),
                .tx_empty     (tx_empty[gi]),
                .rx_nonempty  (rx_nonempty[gi]),
                .tx_count     (tx_count[gi]),
                .rx_count     (rx_count[gi]),
                .tx_full      (tx_full[gi]),
                .rx_empty     (rx_empty[gi]),
                .tx_overflow  (tx_overflow[gi]),
                .rx_underflow (rx_underflow[gi]),
                .rx_head      (rx_head[gi])
            );
        end
    endgenerate

endmodule

`default_nettype wire
