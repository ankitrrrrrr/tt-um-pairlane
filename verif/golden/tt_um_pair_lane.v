// Spec-accurate golden model of docs/SPEC.md for the verification environment.
// Lives in verif/golden/ (not in src/): synthesis never picks this top up.
// The modular tapeout RTL (../../src/tt_um_pairlane.v) is the chip; this
// model must keep the same ports and the same host-visible behavior,
// including the SPEC 5.8/5.11 CRC, INC/XOR, MOV-to-PC, and 64-word PC
// enhancements. There is no UART, SPI, I2C, SMBus, or CAN block here.
//
// Side-set has no data bit in the encoding. A side-set writes 1 onto the
// selected Q attribute (level high, or direction = drive). Open-drain
// ignores a direction side-set. The opcode runs after the side-set and
// wins if it writes the same pin.
`default_nettype none

module tt_um_pair_lane (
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

    // DFT debug scan (SPEC section 10), identical pin protocol and chain
    // map to the tapeout RTL. This model has its own scan register block
    // below; executor state is packed from the arrays here.
    reg        dft_mode;
    reg        dft_sampled;
    reg [DFT_W-1:0] dft_scan_reg;
    wire       dft_active_w = dft_mode | ui_in[7];
    wire       dft_scan_out_w = dft_active_w & dft_scan_reg[DFT_W-1];

    reg [15:0] imem  [0:3][0:63];
    reg [7:0]  txm   [0:3][0:3];
    reg [7:0]  rxm   [0:3][0:3];
    reg [1:0]  tx_w  [0:3];
    reg [1:0]  tx_r  [0:3];
    reg [2:0]  tx_n  [0:3];
    reg [1:0]  rx_w  [0:3];
    reg [1:0]  rx_r  [0:3];
    reg [2:0]  rx_n  [0:3];
    reg        tx_ovf [0:3];
    reg        rx_unf [0:3];

    reg        global_en;
    reg        lane_en [0:3];
    reg [1:0]  role [0:3];
    reg        gang_next;
    reg        r_lvl [0:3];
    reg        s_lvl [0:3];
    reg        r_od  [0:3];
    reg        s_od  [0:3];
    reg        shift_dir [0:3];
    reg [15:0] div_r [0:3];
    reg [2:0]  p_sel [0:3];
    reg [2:0]  q_sel [0:3];
    reg        p_od  [0:3];
    reg        q_od  [0:3];
    reg        mapped [0:3];
    reg [5:0]  pc    [0:3];
    reg [14:0] crc_r [0:3];
    reg        crc_mask_r [0:3];
    reg [7:0]  xreg  [0:3];
    reg [7:0]  yreg  [0:3];
    reg [7:0]  osr   [0:3];
    reg [7:0]  isr   [0:3];
    reg [3:0]  osr_cnt [0:3];
    reg [3:0]  isr_cnt [0:3];
    reg        p_lvl [0:3];
    reg        q_lvl [0:3];
    reg        p_dir [0:3];
    reg        q_dir [0:3];
    reg [15:0] div_cnt [0:3];
    reg        delaying [0:3];
    reg [2:0]  delay_left [0:3];
    reg [5:0]  delay_pc [0:3];
    reg        stalled [0:3];

    reg        sck_q, cs_q;
    reg [5:0]  spi_bit;
    reg [31:0] mosi_sr;
    reg [31:0] miso_sr;
    reg [31:0] miso_pending;

    wire sck  = ui_in[0];
    wire mosi = ui_in[1];
    wire cs_n = ui_in[2];

    assign uo_out = {6'b0, dft_scan_out_w, (cs_n ? 1'b0 : miso_sr[31])};

    integer li, wi;

    reg [7:0] oe_c;
    reg [7:0] out_c;
    integer pi, lj;
    reg p_map, q_map, drive_ok;
    reg [2:0] idx;
    reg is_p, lvl, dirb, odb;

    assign uio_oe  = oe_c;
    assign uio_out = out_c;

    // Pad mux. Lower lane number wins. Q is unmapped when its index equals P.
    // A lane enters arbitration once its PINSEL (0x12) is written after reset.
    always @* begin
        oe_c  = 8'b0;
        out_c = 8'b0;
        for (pi = 0; pi < 8; pi = pi + 1) begin
            drive_ok = 1'b0;
            is_p = 1'b0;
            lvl = 1'b0;
            dirb = 1'b0;
            odb = 1'b0;
            for (lj = 0; lj < 4; lj = lj + 1) begin
                if (lj == 3 && lane_en[2] && gang_next) begin
                    // Ganged Lane 2 drives R on Lane 3's P pad (push-pull, od per r_od[2]).
                    // S (Lane 3 Q / MISO) stays an input in push-pull; od per s_od[2].
                    if (!drive_ok && mapped[3] && p_sel[3] == pi[2:0]) begin
                        drive_ok = 1'b1;
                        is_p = 1'b1;
                        lvl  = r_lvl[2];
                        dirb = 1'b1;
                        odb  = r_od[2];
                    end else if (!drive_ok && mapped[3] && q_sel[3] != p_sel[3] && q_sel[3] == pi[2:0]) begin
                        drive_ok = 1'b1;
                        is_p = 1'b0;
                        lvl  = s_lvl[2];
                        dirb = 1'b0;
                        odb  = s_od[2];
                    end
                end else begin
                    if (!drive_ok && mapped[lj] && p_sel[lj] == pi[2:0]) begin
                        drive_ok = 1'b1;
                        is_p = 1'b1;
                        lvl  = p_lvl[lj];
                        dirb = p_dir[lj];
                        odb  = p_od[lj];
                    end else if (!drive_ok && mapped[lj] && q_sel[lj] != p_sel[lj] && q_sel[lj] == pi[2:0]) begin
                        drive_ok = 1'b1;
                        is_p = 1'b0;
                        lvl  = q_lvl[lj];
                        dirb = q_dir[lj];
                        odb  = q_od[lj];
                    end
                end
            end
            if (drive_ok) begin
                if (odb) begin
                    out_c[pi] = 1'b0;
                    oe_c[pi]  = ~lvl;
                end else if (dirb) begin
                    out_c[pi] = lvl;
                    oe_c[pi]  = 1'b1;
                end
            end
        end
    end

    function automatic lost_pin;
        input integer lane;
        input integer is_q;
        integer t;
        reg [2:0] mine;
        reg hit;
        begin
            mine = is_q ? q_sel[lane] : p_sel[lane];
            if (!mapped[lane]) begin
                lost_pin = 1'b1;
            end else if (is_q && q_sel[lane] == p_sel[lane]) begin
                lost_pin = 1'b1;
            end else begin
                hit = 1'b0;
                for (t = 0; t < lane; t = t + 1) begin
                    if (mapped[t]) begin
                        if (p_sel[t] == mine) hit = 1'b1;
                        if (q_sel[t] != p_sel[t] && q_sel[t] == mine) hit = 1'b1;
                    end
                end
                lost_pin = hit;
            end
        end
    endfunction

    function automatic pin_bit;
        input integer lane;
        input integer which; // 0 P, 1 Q
        reg [2:0] mine;
        begin
            mine = (which == 0) ? p_sel[lane] : q_sel[lane];
            if (lost_pin(lane, which)) pin_bit = 1'b0;
            else pin_bit = uio_in[mine];
        end
    endfunction

    // Apply interlock (SPEC section 10): identical to tapeout RTL.
    wire dft_apply_ok_w = dft_active_w & ui_in[6] & ~global_en &
                          ~lane_en[0] & ~lane_en[1] & ~lane_en[2] & ~lane_en[3];

    // Live state packed for capture, same bit map as the tapeout RTL.
    reg [DFT_W-1:0] dft_live_g;
    integer pk_g;
    always @* begin
        dft_live_g = {DFT_W{1'b0}};
        dft_live_g[DFT_OFF_GLOBAL_EN] = global_en;
        dft_live_g[DFT_OFF_GANG_NEXT] = gang_next;
        dft_live_g[DFT_OFF_R_OD_2]    = r_od[2];
        dft_live_g[DFT_OFF_S_OD_2]    = s_od[2];
        for (pk_g = 0; pk_g < 4; pk_g = pk_g + 1) begin
            dft_live_g[DFT_OFF_L0_LANE_EN   + pk_g*DFT_TOP_STRIDE] = lane_en[pk_g];
            dft_live_g[DFT_OFF_L0_SHIFT_DIR + pk_g*DFT_TOP_STRIDE] = shift_dir[pk_g];
            dft_live_g[DFT_OFF_L0_DIV       + pk_g*DFT_TOP_STRIDE +: 16] = div_r[pk_g];
            dft_live_g[DFT_OFF_L0_P_SEL     + pk_g*DFT_TOP_STRIDE +: 3]  = p_sel[pk_g];
            dft_live_g[DFT_OFF_L0_Q_SEL     + pk_g*DFT_TOP_STRIDE +: 3]  = q_sel[pk_g];
            dft_live_g[DFT_OFF_L0_MAPPED    + pk_g*DFT_TOP_STRIDE] = mapped[pk_g];
            dft_live_g[DFT_OFF_L0_P_OD      + pk_g*DFT_TOP_STRIDE] = p_od[pk_g];
            dft_live_g[DFT_OFF_L0_Q_OD      + pk_g*DFT_TOP_STRIDE] = q_od[pk_g];
            dft_live_g[DFT_OFF_L0_ROLE      + pk_g*DFT_TOP_STRIDE +: 2]  = role[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_PC +: 6]           = pc[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_X +: 8]            = xreg[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_Y +: 8]            = yreg[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_OSR +: 8]          = osr[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_ISR +: 8]          = isr[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_CRC +: 15]         = crc_r[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_CRC_MASK]          = crc_mask_r[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_OSR_CNT +: 4]      = osr_cnt[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_ISR_CNT +: 4]      = isr_cnt[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_P_LVL]             = p_lvl[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_Q_LVL]             = q_lvl[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_P_DIR]             = p_dir[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_Q_DIR]             = q_dir[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_R_LVL]             = r_lvl[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_S_LVL]             = s_lvl[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_PHASE_DELAY]       = delaying[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_DELAY_LEFT +: 3]   = delay_left[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_PEND_PC +: 6]      = delay_pc[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_DIV_CNT +: 16]     = div_cnt[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_TX_WPTR +: 2]      = tx_w[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_TX_RPTR +: 2]      = tx_r[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_TX_CNT +: 3]       = tx_n[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_TX_OVF]            = tx_ovf[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_RX_WPTR +: 2]      = rx_w[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_RX_RPTR +: 2]      = rx_r[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_RX_CNT +: 3]       = rx_n[pk_g];
            dft_live_g[DFT_GLOBAL_W + pk_g*DFT_LANE_W + DFT_L_OFF_RX_UNF]            = rx_unf[pk_g];
        end
    end

    function automatic [14:0] crc_stepf;
        input [14:0] c;
        input        b;
        reg fb;
        reg [14:0] shifted;
        begin
            fb = c[14] ^ b;
            shifted = {c[13:0], 1'b0};
            crc_stepf = fb ? (shifted ^ 15'h4599) : shifted;
        end
    endfunction

    reg [15:0] instr;
    reg [2:0]  op, fa, fdelay;
    reg [4:0]  fb;
    reg        side_en, side_tgt;
    reg        do_stall;
    reg        taken;
    reg [5:0]  npc;
    reg [7:0]  dest_old;
    reg [14:0] crc_tmp;
    reg [7:0]  sample;
    reg [3:0]  nbits;
    reg [3:0]  bi;
    reg        bitv;
    reg [7:0]  sh;
    reg [3:0]  sc;
    reg [7:0]  acc, mask;
    reg        go;
    integer    k;

    // Shadow chain: strap latch, capture, shift (identical to tapeout RTL).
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
            if (dft_active_w) begin
                if (ui_in[3])
                    dft_scan_reg <= dft_live_g;
                else if (ui_in[4])
                    dft_scan_reg <= {dft_scan_reg[DFT_W-2:0], ui_in[5]};
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            global_en <= 1'b0;
            gang_next <= 1'b0;
            sck_q <= 1'b0;
            cs_q <= 1'b1;
            spi_bit <= 6'd0;
            mosi_sr <= 32'b0;
            miso_sr <= 32'b0;
            miso_pending <= 32'b0;
            for (li = 0; li < 4; li = li + 1) begin
                lane_en[li] <= 1'b0;
                role[li] <= 2'b0;
                shift_dir[li] <= 1'b0;
                div_r[li] <= 16'd1;
                p_sel[li] <= 3'd0;
                q_sel[li] <= 3'd0;
                p_od[li] <= 1'b0;
                q_od[li] <= 1'b0;
                mapped[li] <= 1'b0;
                pc[li] <= 6'd0;
                crc_r[li] <= 15'd0;
                crc_mask_r[li] <= 1'b0;
                xreg[li] <= 8'd0;
                yreg[li] <= 8'd0;
                osr[li] <= 8'd0;
                isr[li] <= 8'd0;
                osr_cnt[li] <= 4'd0;
                isr_cnt[li] <= 4'd0;
                p_lvl[li] <= 1'b0;
                q_lvl[li] <= 1'b0;
                p_dir[li] <= 1'b0;
                q_dir[li] <= 1'b0;
                r_lvl[li] <= 1'b0;
                s_lvl[li] <= 1'b0;
                r_od[li]  <= 1'b0;
                s_od[li]  <= 1'b0;
                div_cnt[li] <= 16'd0;
                delaying[li] <= 1'b0;
                delay_left[li] <= 3'd0;
                delay_pc[li] <= 5'd0;
                stalled[li] <= 1'b0;
                tx_w[li] <= 2'd0;
                tx_r[li] <= 2'd0;
                tx_n[li] <= 3'd0;
                rx_w[li] <= 2'd0;
                rx_r[li] <= 2'd0;
                rx_n[li] <= 3'd0;
                tx_ovf[li] <= 1'b0;
                rx_unf[li] <= 1'b0;
                for (wi = 0; wi < 64; wi = wi + 1) imem[li][wi] <= 16'b0;
                for (wi = 0; wi < 4; wi = wi + 1) begin
                    txm[li][wi] <= 8'b0;
                    rxm[li][wi] <= 8'b0;
                end
            end
        end else if (dft_apply_ok_w) begin
            // SPEC section 10 apply: load every scanned flop from the chain.
            // FIFO/imem contents keep their values. SPI edge trackers still
            // update; do not pulse apply during a host word.
            sck_q <= sck;
            cs_q  <= cs_n;
            global_en <= dft_scan_reg[DFT_OFF_GLOBAL_EN];
            gang_next <= dft_scan_reg[DFT_OFF_GANG_NEXT];
            r_od[2]   <= dft_scan_reg[DFT_OFF_R_OD_2];
            s_od[2]   <= dft_scan_reg[DFT_OFF_S_OD_2];
            for (li = 0; li < 4; li = li + 1) begin
                lane_en[li]   <= dft_scan_reg[DFT_OFF_L0_LANE_EN   + li*DFT_TOP_STRIDE];
                shift_dir[li] <= dft_scan_reg[DFT_OFF_L0_SHIFT_DIR + li*DFT_TOP_STRIDE];
                div_r[li]     <= dft_scan_reg[DFT_OFF_L0_DIV       + li*DFT_TOP_STRIDE +: 16];
                p_sel[li]     <= dft_scan_reg[DFT_OFF_L0_P_SEL     + li*DFT_TOP_STRIDE +: 3];
                q_sel[li]     <= dft_scan_reg[DFT_OFF_L0_Q_SEL     + li*DFT_TOP_STRIDE +: 3];
                mapped[li]    <= dft_scan_reg[DFT_OFF_L0_MAPPED    + li*DFT_TOP_STRIDE];
                p_od[li]      <= dft_scan_reg[DFT_OFF_L0_P_OD      + li*DFT_TOP_STRIDE];
                q_od[li]      <= dft_scan_reg[DFT_OFF_L0_Q_OD      + li*DFT_TOP_STRIDE];
                role[li]      <= dft_scan_reg[DFT_OFF_L0_ROLE      + li*DFT_TOP_STRIDE +: 2];
                pc[li]        <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_PC +: 6];
                xreg[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_X +: 8];
                yreg[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_Y +: 8];
                osr[li]       <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_OSR +: 8];
                isr[li]       <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_ISR +: 8];
                crc_r[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_CRC +: 15];
                crc_mask_r[li] <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_CRC_MASK];
                osr_cnt[li]   <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_OSR_CNT +: 4];
                isr_cnt[li]   <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_ISR_CNT +: 4];
                p_lvl[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_P_LVL];
                q_lvl[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_Q_LVL];
                p_dir[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_P_DIR];
                q_dir[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_Q_DIR];
                r_lvl[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_R_LVL];
                s_lvl[li]     <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_S_LVL];
                delaying[li]  <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_PHASE_DELAY];
                delay_left[li] <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_DELAY_LEFT +: 3];
                delay_pc[li]  <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_PEND_PC +: 6];
                div_cnt[li]   <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_DIV_CNT +: 16];
                tx_w[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_TX_WPTR +: 2];
                tx_r[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_TX_RPTR +: 2];
                tx_n[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_TX_CNT +: 3];
                tx_ovf[li]    <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_TX_OVF];
                rx_w[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_RX_WPTR +: 2];
                rx_r[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_RX_RPTR +: 2];
                rx_n[li]      <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_RX_CNT +: 3];
                rx_unf[li]    <= dft_scan_reg[DFT_GLOBAL_W + li*DFT_LANE_W + DFT_L_OFF_RX_UNF];
                stalled[li]   <= 1'b0;
            end
        end else begin
            sck_q <= sck;
            cs_q  <= cs_n;

            // Host SPI. A word committed on this edge is visible to the
            // lanes on the next rising clk (nonblocking assign below).
            if (cs_n) begin
                spi_bit <= 6'd0;
            end else if (cs_q) begin
                miso_sr <= 32'b0;
                spi_bit <= 6'd0;
                mosi_sr <= 32'b0;
            end else if (sck && !sck_q) begin
                mosi_sr <= {mosi_sr[30:0], mosi};
                if (spi_bit == 6'd31) begin
                    spi_bit <= 6'd32;
                    begin : commit
                        reg [31:0] word;
                        reg [3:0]  hop;
                        reg [1:0]  hlane;
                        reg [7:0]  haddr;
                        reg [15:0] wdata;
                        reg [15:0] rdata;
                        word  = {mosi_sr[30:0], mosi};
                        hop   = word[31:28];
                        hlane = word[25:24];
                        haddr = word[23:16];
                        wdata = word[15:0];
                        rdata = 16'b0;
                        miso_pending <= 32'b0;
                        if (word[27:26] == 2'b00) begin
                            if (hop == OP_RD) begin
                                if (haddr == 8'h00) rdata = 16'h5031;
                                else if (haddr == 8'h01) rdata = {15'b0, global_en};
                                else if (haddr == 8'h02) begin
                                    rdata = {
                                        (rx_n[3] != 0), (rx_n[2] != 0), (rx_n[1] != 0), (rx_n[0] != 0),
                                        (tx_n[3] == 0), (tx_n[2] == 0), (tx_n[1] == 0), (tx_n[0] == 0),
                                        (lane_en[3] & global_en), (lane_en[2] & global_en),
                                        (lane_en[1] & global_en), (lane_en[0] & global_en),
                                        stalled[3], stalled[2], stalled[1], stalled[0]
                                    };
                                end else if (haddr == 8'h03) begin
                                    rdata = {8'b0, role[3], role[2], role[1], role[0]};
                                end else if (haddr == 8'h10) begin
                                    rdata = {13'b0, shift_dir[hlane], (hlane == 2'b10) ? gang_next : 1'b0, lane_en[hlane]};
                                end else if (haddr == 8'h11) rdata = div_r[hlane];
                                else if (haddr == 8'h12) rdata = {9'b0, q_sel[hlane], 1'b0, p_sel[hlane]};
                                else if (haddr == 8'h13) rdata = {12'b0, s_od[hlane], r_od[hlane], q_od[hlane], p_od[hlane]};
                                else if (haddr == 8'h14) rdata = {10'b0, pc[hlane]};
                                else if (haddr == 8'h15) rdata = {12'b0, 1'b0, tx_n[hlane]};
                                else if (haddr == 8'h16) begin
                                    // In DFT mode the read does not pop (SPEC 10).
                                    if (rx_n[hlane] == 0) begin
                                        rdata = 16'b0;
                                        if (!dft_active_w) rx_unf[hlane] <= 1'b1;
                                    end else begin
                                        rdata = {8'b0, rxm[hlane][rx_r[hlane]]};
                                        if (!dft_active_w) begin
                                            rx_r[hlane] <= rx_r[hlane] + 2'd1;
                                            rx_n[hlane] <= rx_n[hlane] - 3'd1;
                                        end
                                    end
                                end else if (haddr == 8'h17) begin
                                    rdata = {4'b0, (rx_n[hlane] == 0), (tx_n[hlane] == 4),
                                             rx_unf[hlane], tx_ovf[hlane], 1'b0, rx_n[hlane], 1'b0, tx_n[hlane]};
                                end else if (haddr == 8'h18) begin
                                    rdata = {14'b0, role[hlane]};
                                end
                                miso_pending <= {8'h00, haddr, rdata};
                            end else if (hop == OP_WR || hop == OP_WIM || hop == OP_NOP) begin
                                miso_pending <= 32'b0;
                                if (hop == OP_WR && haddr == 8'h01) begin
                                    global_en <= wdata[0];
                                end else if (hop == OP_WR && haddr == 8'h17 && !dft_active_w) begin
                                    if (wdata[8]) tx_ovf[hlane] <= 1'b0;
                                    if (wdata[9]) rx_unf[hlane] <= 1'b0;
                                end else if (hop == OP_WR || hop == OP_WIM) begin
                                    // In DFT mode config CSR writes (LCTRL/DIV/
                                    // PINSEL/PINMODE/ROLE, SPEC section 10) still
                                    // work as in the tapeout top; imem/PC/TX writes
                                    // are ignored.
                                    if (((!dft_active_w) || (hop == OP_WR &&
                                            (haddr == 8'h10 || haddr == 8'h11 ||
                                             haddr == 8'h12 || haddr == 8'h13 ||
                                             haddr == 8'h18))) &&
                                        (!lane_en[hlane] || (hop == OP_WR && haddr == 8'h10 && wdata[0] == 1'b0))) begin
                                        if (hop == OP_WIM) begin
                                            if (haddr < 8'd64)
                                                imem[hlane][haddr[5:0]] <= wdata;
                                        end else if (haddr == 8'h10) begin
                                            if (lane_en[hlane]) begin
                                                if (!wdata[0]) lane_en[hlane] <= 1'b0;
                                            end else begin
                                                lane_en[hlane] <= wdata[0];
                                                if (hlane == 2'b10) gang_next <= wdata[1];
                                                shift_dir[hlane] <= wdata[2];
                                            end
                                        end else if (haddr == 8'h11) begin
                                            div_r[hlane] <= (wdata == 16'd0) ? 16'd1 : wdata;
                                        end else if (haddr == 8'h12) begin
                                            p_sel[hlane] <= wdata[2:0];
                                            q_sel[hlane] <= wdata[6:4];
                                            mapped[hlane] <= 1'b1;
                                        end else if (haddr == 8'h13) begin
                                            p_od[hlane] <= wdata[0];
                                            q_od[hlane] <= wdata[1];
                                            r_od[hlane] <= wdata[2];
                                            s_od[hlane] <= wdata[3];
                                        end else if (haddr == 8'h14) begin
                                            pc[hlane] <= wdata[5:0];
                                        end else if (haddr == 8'h18) begin
                                            role[hlane] <= wdata[1:0];
                                        end else if (haddr == 8'h15) begin
                                            if (tx_n[hlane] == 4) tx_ovf[hlane] <= 1'b1;
                                            else begin
                                                txm[hlane][tx_w[hlane]] <= wdata[7:0];
                                                tx_w[hlane] <= tx_w[hlane] + 2'd1;
                                                tx_n[hlane] <= tx_n[hlane] + 3'd1;
                                            end
                                        end
                                    end
                                end
                            end
                        end
                    end
                end else begin
                    spi_bit <= spi_bit + 6'd1;
                end
            end else if (!sck && sck_q) begin
                if (spi_bit == 6'd32) begin
                    miso_sr <= miso_pending;
                    spi_bit <= 6'd0;
                end else begin
                    miso_sr <= {miso_sr[30:0], 1'b0};
                end
            end

            // DFT freeze (SPEC section 10): hold every executor flop,
            // including div_cnt; stall bits read 0 as in the tapeout RTL.
            if (dft_active_w) begin
                for (k = 0; k < 4; k = k + 1)
                    stalled[k] <= 1'b0;
            end else for (k = 0; k < 4; k = k + 1) begin
                go = global_en & lane_en[k] & ~((k == 3) && lane_en[2] && gang_next);
                if (!go) begin
                    div_cnt[k] <= 16'd0;
                    stalled[k] <= 1'b0;
                end else if (div_cnt[k] + 16'd1 < div_r[k]) begin
                    div_cnt[k] <= div_cnt[k] + 16'd1;
                end else begin
                    div_cnt[k] <= 16'd0;
                    if (delaying[k]) begin
                        stalled[k] <= 1'b0;
                        if (delay_left[k] <= 3'd1) begin
                            delaying[k] <= 1'b0;
                            pc[k] <= delay_pc[k];
                        end else begin
                            delay_left[k] <= delay_left[k] - 3'd1;
                        end
                    end else begin
                        instr    = imem[k][pc[k]];
                        op       = instr[15:13];
                        side_en  = instr[12];
                        side_tgt = instr[11];
                        fdelay   = instr[10:8];
                        fa       = instr[7:5];
                        fb       = instr[4:0];
                        do_stall = 1'b0;
                        if (op == 3'b001) begin
                            // WAIT. R/S conditions stall forever while gang is off.
                            if (fa[2] && !((k == 2) && gang_next && lane_en[2])) do_stall = 1'b1;
                            else begin
                                bitv = 1'b0;
                                if (fa[2:0] == 3'b000) bitv = pin_bit(k, 0);
                                else if (fa[2:0] == 3'b001) bitv = pin_bit(k, 0);
                                else if (fa[2:0] == 3'b010) bitv = pin_bit(k, 1);
                                else if (fa[2:0] == 3'b011) bitv = pin_bit(k, 1);
                                else if ((k == 2) && gang_next && fa[2:0] == 3'b100) bitv = pin_bit(3, 0); // R = lane 3's P
                                else if ((k == 2) && gang_next && fa[2:0] == 3'b101) bitv = pin_bit(3, 0); // R
                                else if ((k == 2) && gang_next && fa[2:0] == 3'b110) bitv = pin_bit(3, 1); // S = lane 3's Q
                                else if ((k == 2) && gang_next && fa[2:0] == 3'b111) bitv = pin_bit(3, 1); // S
                                if (fa[0] == 1'b0) do_stall = bitv;
                                else do_stall = ~bitv;
                            end
                        end else if (op == 3'b110 && fb[0] && tx_n[k] == 0) begin
                            do_stall = 1'b1;
                        end else if (op == 3'b111 && fb[0] && rx_n[k] == 4) begin
                            do_stall = 1'b1;
                        end
                        stalled[k] <= do_stall;
                        if (!do_stall) begin
                            if (side_en && !(side_tgt && q_od[k])) begin
                                if (side_tgt) q_dir[k] <= 1'b1;
                                else q_lvl[k] <= 1'b1;
                            end
                            npc   = pc[k] + 6'd1;
                            taken = 1'b0;
                            if (op == 3'b000) begin
                                if (fa == 3'b000) taken = 1'b1;
                                else if (fa == 3'b001) taken = (xreg[k] == 8'd0);
                                else if (fa == 3'b010) begin
                                    taken = (xreg[k] != 8'd0);
                                    xreg[k] <= xreg[k] - 8'd1;
                                end else if (fa == 3'b011) begin
                                    taken = (yreg[k] != 8'd0);
                                    yreg[k] <= yreg[k] - 8'd1;
                                end else if (fa == 3'b100) taken = pin_bit(k, 0);
                                else if (fa == 3'b101) taken = pin_bit(k, 1);
                                else if (fa == 3'b110) taken = (osr_cnt[k] != 0);
                                else taken = (isr_cnt[k] != 0);
                                if (taken) npc = {1'b0, fb};
                            end else if (op == 3'b010 || op == 3'b011) begin
                                nbits = (fb[2:0] == 3'b0) ? 4'd8 : {1'b0, fb[2:0]};
                                acc   = 8'h00;
                                mask  = 8'hff >> (4'd8 - nbits);
                                if (op == 3'b010) begin
                                    case (fa)
                                        3'b001: sample = {7'b0, pin_bit(k, 1)};
                                        3'b010: sample = ((k == 2) && gang_next) ? {7'b0, pin_bit(3, 0)} : 8'b0;
                                        3'b011: sample = ((k == 2) && gang_next) ? {7'b0, pin_bit(3, 1)} : 8'b0;
                                        default: sample = {7'b0, pin_bit(k, 0)};
                                    endcase
                                end
                                sh = (op == 3'b011) ? osr[k] : isr[k];
                                sc = (op == 3'b011) ? osr_cnt[k] : isr_cnt[k];
                                bitv = 1'b0;
                                crc_tmp = crc_r[k];
                                for (bi = 0; bi < 8; bi = bi + 1) begin
                                    if (bi < nbits) begin
                                        if (!shift_dir[k]) begin
                                            bitv = (op == 3'b011) ? sh[0] : sample[0];
                                            if (op == 3'b011) sh = {1'b0, sh[7:1]};
                                            else sh = {bitv, sh[7:1]};
                                        end else begin
                                            bitv = (op == 3'b011) ? sh[7] : sample[0];
                                            if (op == 3'b011) sh = {sh[6:0], 1'b0};
                                            else sh = {sh[6:0], bitv};
                                        end
                                        if (sc != 0) sc = sc - 4'd1;
                                        if (crc_mask_r[k] && (op != 3'b011 || (fa != 3'b100 && fa != 3'b101))) begin
                                            crc_tmp = crc_stepf(crc_tmp, bitv);
                                            crc_r[k] <= crc_tmp;
                                        end
                                        if (op == 3'b011) begin
                                            if (fa == 3'b100 || fa == 3'b101) begin
                                                if (!shift_dir[k])
                                                    acc = {bitv, acc[7:1]};
                                                else
                                                    acc = {acc[6:0], bitv};
                                            end else if (fa[2:1] == 2'b00 && fa[0] == 1'b0 || fa[2:1] == 2'b11) begin
                                                p_lvl[k] <= bitv;
                                            end else if (fa == 3'b001) begin
                                                q_lvl[k] <= bitv;
                                            end else if ((k == 2) && gang_next && fa == 3'b010) begin
                                                r_lvl[2] <= bitv; // R = lane 3's P
                                            end else if ((k == 2) && gang_next && fa == 3'b011) begin
                                                s_lvl[2] <= bitv; // S = lane 3's Q
                                            end
                                        end
                                    end
                                end
                                if (op == 3'b011 && !shift_dir[k]) acc = acc >> (4'd8 - nbits);
                                if (op == 3'b011 && fa == 3'b100) xreg[k] <= (xreg[k] & ~mask) | (acc & mask);
                                else if (op == 3'b011 && fa == 3'b101) yreg[k] <= (yreg[k] & ~mask) | (acc & mask);
                                if (op == 3'b011) osr_cnt[k] <= sc;
                                else isr_cnt[k] <= sc;
                                if (op == 3'b011) osr[k] <= sh;
                                else isr[k] <= sh;
                            end else if (op == 3'b100) begin
                                if (fa == 3'b000) p_lvl[k] <= fb[0];
                                else if (fa == 3'b001) begin
                                    if (!p_od[k]) p_dir[k] <= fb[0];
                                end else if (fa == 3'b010) q_lvl[k] <= fb[0];
                                else if (fa == 3'b011) begin
                                    if (!q_od[k]) q_dir[k] <= fb[0];
                                end else if (fa == 3'b100) begin
                                    p_lvl[k] <= fb[0];
                                    q_lvl[k] <= fb[1];
                                end else if ((k == 2) && gang_next && fa == 3'b101) r_lvl[2] <= fb[0]; // R_LVL = lane 3's P
                                else if ((k == 2) && gang_next && fa == 3'b110) s_lvl[2] <= fb[0]; // S_LVL = lane 3's Q
                                else if ((k == 2) && gang_next && fa == 3'b111) begin // RS_LVL
                                    r_lvl[2] <= fb[0];
                                    s_lvl[2] <= fb[1];
                                end
                            end else if (op == 3'b101) begin
                                // SPEC 5.8: dest_old feeds INC/XOR sources.
                                if (fa == 3'b000) dest_old = osr[k];
                                else if (fa == 3'b001) dest_old = isr[k];
                                else if (fa == 3'b010) dest_old = xreg[k];
                                else if (fa == 3'b011) dest_old = yreg[k];
                                else if (fa == 3'b100) dest_old = {6'b0, q_lvl[k], p_lvl[k]};
                                else if (fa == 3'b101) dest_old = (fb[4:3] == 2'b01) ? {2'b0, pc[k]} : crc_r[k][7:0];
                                else if (fa == 3'b110) dest_old = {1'b0, crc_r[k][14:8]};
                                else dest_old = {7'b0, crc_mask_r[k]};
                                sample = 8'b0;
                                if (fb[4:3] == 2'b01) begin
                                    if (fb[2:0] == 3'b000) sample = crc_r[k][14:7];
                                    else if (fb[2:0] == 3'b001) sample = {1'b0, crc_r[k][6:0]};
                                    else if (fb[2:0] == 3'b010) sample = crc_r[k][7:0];
                                    else if (fb[2:0] == 3'b011) sample = 8'b0;
                                    else if (fb[2:0] == 3'b100) sample = dest_old ^ {7'b0, pin_bit(k, 1)};
                                    else if (fb[2:0] == 3'b101) sample = dest_old + 8'd1;
                                    else if (fb[2:0] == 3'b110) sample = dest_old ^ {7'b0, pin_bit(k, 0)};
                                    else sample = 8'b0;
                                end else begin
                                    if (fb[2:0] == 3'b000) sample = osr[k];
                                    else if (fb[2:0] == 3'b001) sample = isr[k];
                                    else if (fb[2:0] == 3'b010) sample = xreg[k];
                                    else if (fb[2:0] == 3'b011) sample = yreg[k];
                                    else if (fb[2:0] == 3'b100) sample = {6'b0, pin_bit(k, 1), pin_bit(k, 0)};
                                    else if (fb[2:0] == 3'b101) sample = dest_old + 8'd1;
                                    else if (fb[2:0] == 3'b110) sample = dest_old ^ {7'b0, pin_bit(k, 0)};
                                    else sample = 8'b0;
                                end
                                if (fa == 3'b000) begin
                                    osr[k] <= sample;
                                    osr_cnt[k] <= 4'd8;
                                    isr_cnt[k] <= 4'd8;
                                end else if (fa == 3'b001) begin
                                    isr[k] <= sample;
                                    isr_cnt[k] <= 4'd8;
                                end else if (fa == 3'b010) xreg[k] <= sample;
                                else if (fa == 3'b011) yreg[k] <= sample;
                                else if (fa == 3'b100) begin
                                    p_lvl[k] <= sample[0];
                                    q_lvl[k] <= sample[1];
                                end else if (fa == 3'b101) begin
                                    if (fb[4:3] == 2'b01) npc = sample[5:0];
                                    else crc_r[k][7:0] <= sample;
                                end else if (fa == 3'b110) begin
                                    crc_r[k][14:8] <= sample[6:0];
                                end else begin
                                    if (fb[4:3] == 2'b00) begin
                                        crc_mask_r[k] <= sample[0];
                                        if (sample[1]) crc_r[k] <= 15'd0;
                                    end else if (fb[4:3] == 2'b01) begin
                                        crc_r[k] <= 15'd0;
                                        crc_mask_r[k] <= 1'b1;
                                    end else if (fb[4:3] == 2'b10) begin
                                        crc_mask_r[k] <= 1'b1;
                                    end else begin
                                        crc_mask_r[k] <= 1'b0;
                                    end
                                end
                            end else if (op == 3'b110) begin
                                if (tx_n[k] != 0) begin
                                    osr[k] <= txm[k][tx_r[k]];
                                    tx_r[k] <= tx_r[k] + 2'd1;
                                    tx_n[k] <= tx_n[k] - 3'd1;
                                end else begin
                                    osr[k] <= xreg[k];
                                end
                                osr_cnt[k] <= 4'd8;
                                isr_cnt[k] <= 4'd8;
                            end else if (op == 3'b111) begin
                                if (rx_n[k] != 4) begin
                                    rxm[k][rx_w[k]] <= isr[k];
                                    rx_w[k] <= rx_w[k] + 2'd1;
                                    rx_n[k] <= rx_n[k] + 3'd1;
                                end
                                isr[k] <= 8'b0;
                                isr_cnt[k] <= 4'd0;
                            end
                            // delay_pc mirrors tapeout pend_pc (updated every
                            // executed instruction) so DFT capture compares.
                            delay_pc[k] <= npc;
                            if (fdelay == 3'd0) begin
                                pc[k] <= npc;
                            end else begin
                                delaying[k] <= 1'b1;
                                delay_left[k] <= fdelay;
                            end
                        end
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
