/*
 * Copyright (c) 2026 Ankit Gupta
 * SPDX-License-Identifier: Apache-2.0
 *
 * One pair-lane. P and Q are its own pads. R and S are extra pins the
 * top connects to lane 3 while gang is on.
 *
 * Side-set (SPEC section 5) has a target and no data bit:
 *   level target writes Q = 1
 *   direction target writes Q direction = 1
 * SET writes a 0 or releases a direction. Open-drain ignores direction.
 */

`default_nettype none

module lane (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        run,
    input  wire        gang_en,
    input  wire [15:0] div_cfg,
    input  wire        shift_dir,
    input  wire        p_od,
    input  wire        q_od,
    input  wire        pin_p,
    input  wire        pin_q,
    input  wire        pin_r,
    input  wire        pin_s,
    input  wire        pc_we,
    input  wire [5:0]  pc_wdata,
    input  wire        imem_we,
    input  wire [5:0]  imem_waddr,
    input  wire [15:0] imem_wdata,
    input  wire        tx_push,
    input  wire [7:0]  tx_wdata,
    input  wire        rx_pop,
    input  wire        clr_ov,
    input  wire        clr_uf,

    // DFT debug scan (SPEC section 10): freeze holds every executor flop;
    // apply loads the executor flops from the shifted-in lane slice.
    // Width 110 is DFT_LANE_W from dft_params.vh (generated; the DFT suite
    // fails if this literal and the generator ever disagree).
    input  wire        dft_freeze,
    input  wire        dft_apply,
    input  wire [109:0] dft_apply_state,
    output wire [109:0] dft_state,

    output wire [5:0]  pc_q,
    output wire        p_level,
    output wire        p_dir,
    output wire        q_level,
    output wire        q_dir,
    output wire        r_level,
    output wire        s_level,
    output wire        stalled,
    output wire        tx_empty,
    output wire        rx_nonempty,
    output wire [3:0]  tx_count,
    output wire [3:0]  rx_count,
    output wire        tx_full,
    output wire        rx_empty,
    output wire        tx_overflow,
    output wire        rx_underflow,
    output wire [7:0]  rx_head
);

    localparam [2:0] OP_JMP  = 3'b000;
    localparam [2:0] OP_WAIT = 3'b001;
    localparam [2:0] OP_IN   = 3'b010;
    localparam [2:0] OP_OUT  = 3'b011;
    localparam [2:0] OP_SET  = 3'b100;
    localparam [2:0] OP_MOV  = 3'b101;
    localparam [2:0] OP_PULL = 3'b110;
    localparam [2:0] OP_PUSH = 3'b111;

`include "dft_params.vh"

    reg [5:0]  pc;
    reg [7:0]  x, y, osr, isr;
    reg [14:0] crc;
    reg        crc_mask;
    reg [3:0]  osr_cnt, isr_cnt;
    reg        p_lvl_r, q_lvl_r, p_dir_r, q_dir_r;
    reg        r_lvl_r, s_lvl_r;
    reg        phase_delay;
    reg [2:0]  delay_left;
    reg        armed;
    reg [5:0]  pend_pc;
    reg [15:0] div_cnt;

    reg [7:0] tx_mem [0:3];
    reg [1:0] tx_wptr, tx_rptr;
    reg [2:0] tx_cnt;
    reg       tx_ov;

    reg [7:0] rx_mem [0:3];
    reg [1:0] rx_wptr, rx_rptr;
    reg [2:0] rx_cnt;
    reg       rx_uf;

    wire [15:0] insn;
    wire [15:0] div_use = (div_cfg == 16'h0) ? 16'd1 : div_cfg;
    wire        tick    = run && (div_cnt <= 16'd1);

    // Decode the incoming PC in parallel with the PC register load.
    // The memory and the executor see the same PC on every cycle.
    reg [5:0] n_pc;
    wire [5:0] fetch_pc = dft_apply  ? dft_apply_state[DFT_L_OFF_PC +: 6] :
                          dft_freeze ? pc :
                          (pc_we && !run) ? pc_wdata : n_pc;

    imem i_imem (
        .clk   (clk),
        .rst_n (rst_n),
        .we    (imem_we),
        .waddr (imem_waddr),
        .wdata (imem_wdata),
        .next_addr (fetch_pc),
        .rdata (insn)
    );

    wire [2:0] op       = insn[15:13];
    wire       side_en  = insn[12];
    wire       side_tgt = insn[11];
    wire [2:0] dly      = insn[10:8];
    wire [2:0] fa       = insn[7:5];
    wire [4:0] fb       = insn[4:0];
    wire [3:0] nbits    = (fb[2:0] == 3'b000) ? 4'd8 : {1'b0, fb[2:0]};

    wire tx_empty_w = (tx_cnt == 3'd0);
    wire rx_full_w  = (rx_cnt == 3'd4);

    function [7:0] isr_shiftn;
        input [7:0] isr_i;
        input       dir;
        input       bit_in;
        input [3:0] n;
        integer k;
        reg [7:0] t;
        begin
            t = isr_i;
            for (k = 0; k < 8; k = k + 1) begin
                if (k < n) begin
                    if (dir == 1'b0)
                        t = {bit_in, t[7:1]};
                    else
                        t = {t[6:0], bit_in};
                end
            end
            isr_shiftn = t;
        end
    endfunction

    // [16] last bit out, [15:8] new OSR, [7:0] bits packed with last in [0]
    function [16:0] osr_shiftn;
        input [7:0] osr_i;
        input       dir;
        input [3:0] n;
        integer k;
        reg [7:0] t;
        reg [7:0] acc;
        reg       b;
        begin
            t   = osr_i;
            acc = 8'h00;
            b   = 1'b0;
            for (k = 0; k < 8; k = k + 1) begin
                if (k < n) begin
                    if (dir == 1'b0) begin
                        b   = t[0];
                        t   = {1'b0, t[7:1]};
                        acc = {b, acc[7:1]};
                    end else begin
                        b   = t[7];
                        t   = {t[6:0], 1'b0};
                        acc = {acc[6:0], b};
                    end
                end
            end
            if (dir == 1'b0)
                acc = acc >> (4'd8 - n);
            osr_shiftn = {b, t, acc};
        end
    endfunction

    function [3:0] satsub;
        input [3:0] c;
        input [3:0] n;
        begin
            if (c > n)
                satsub = c - n;
            else
                satsub = 4'd0;
        end
    endfunction

    // SPEC 5.11 CRC-15 step (poly 15'h4599).
    function [14:0] crc_step;
        input [14:0] c;
        input        b;
        reg          fb;
        reg [14:0]   shifted;
        begin
            fb = c[14] ^ b;
            shifted = {c[13:0], 1'b0};
            crc_step = fb ? (shifted ^ 15'h4599) : shifted;
        end
    endfunction

    // Step CRC over n bits shifted out of OSR (for OUT to a pin destination).
    function [14:0] crc_steps_out;
        input [14:0] c0;
        input [7:0]  osr_i;
        input        dir;
        input [3:0]  n;
        integer k;
        reg [14:0] c;
        reg [7:0]  t;
        reg        b;
        begin
            c = c0;
            t = osr_i;
            for (k = 0; k < 8; k = k + 1) begin
                if (k < n) begin
                    if (dir == 1'b0) begin
                        b = t[0];
                        t = {1'b0, t[7:1]};
                    end else begin
                        b = t[7];
                        t = {t[6:0], 1'b0};
                    end
                    c = crc_step(c, b);
                end
            end
            crc_steps_out = c;
        end
    endfunction

    function wait_ok;
        input [2:0] sel;
        input       p, q, r, s;
        begin
            case (sel)
                3'd0: wait_ok = (p == 1'b0);
                3'd1: wait_ok = (p == 1'b1);
                3'd2: wait_ok = (q == 1'b0);
                3'd3: wait_ok = (q == 1'b1);
                3'd4: wait_ok = (r == 1'b0);
                3'd5: wait_ok = (r == 1'b1);
                3'd6: wait_ok = (s == 1'b0);
                default: wait_ok = (s == 1'b1);
            endcase
        end
    endfunction

    wire wtrue = (fa[2] && !gang_en) ? 1'b0 : wait_ok(fa, pin_p, pin_q, pin_r, pin_s);
    wire exec_stall = run && !phase_delay && (
        (op == OP_WAIT && !wtrue) ||
        (op == OP_PULL && tx_empty_w && fb[0]) ||
        (op == OP_PUSH && rx_full_w  && fb[0])
    );

    reg [7:0] n_x, n_y, n_osr, n_isr;
    reg [14:0] n_crc;
    reg        n_crc_mask;
    reg [3:0] n_osr_cnt, n_isr_cnt;
    reg       n_p_lvl, n_q_lvl, n_p_dir, n_q_dir;
    reg       n_r_lvl, n_s_lvl;
    reg [5:0] n_pend;
    reg       n_phase;
    reg [2:0] n_dleft;
    reg       n_armed;
    reg       n_tx_pop, n_rx_push;
    reg [7:0] n_rx_byte;

    reg       taken;
    reg       pinb;
    reg [16:0] sh;
    reg [7:0] mask;
    reg [7:0] src_val;
    reg [7:0] dest_old;
    reg [14:0] tcrc;
    integer kk;

    always @* begin
        n_x       = x;
        n_y       = y;
        n_osr     = osr;
        n_isr     = isr;
        n_crc     = crc;
        n_crc_mask = crc_mask;
        n_osr_cnt = osr_cnt;
        n_isr_cnt = isr_cnt;
        n_p_lvl   = p_lvl_r;
        n_q_lvl   = q_lvl_r;
        n_p_dir   = p_dir_r;
        n_q_dir   = q_dir_r;
        n_r_lvl   = r_lvl_r;
        n_s_lvl   = s_lvl_r;
        n_pc      = pc;
        n_pend    = pend_pc;
        n_phase   = phase_delay;
        n_dleft   = delay_left;
        n_armed   = armed;
        n_tx_pop  = 1'b0;
        n_rx_push = 1'b0;
        n_rx_byte = isr;
        taken     = 1'b0;
        pinb      = pin_p;
        sh        = 17'h0;
        mask      = 8'h00;
        src_val   = 8'h00;
        dest_old  = 8'h00;
        tcrc      = crc;

        if (tick && phase_delay) begin
            if (delay_left <= 3'd1) begin
                n_phase = 1'b0;
                n_pc    = pend_pc;
                n_armed = 1'b0;
            end else begin
                n_dleft = delay_left - 3'd1;
            end
        end else if (tick && exec_stall) begin
            n_armed = 1'b1;
            if (!armed) begin
                if (side_en && !side_tgt)
                    n_q_lvl = 1'b1;
                else if (side_en && side_tgt && !q_od)
                    n_q_dir = 1'b1;
            end
        end else if (tick) begin
            if (!armed) begin
                if (side_en && !side_tgt)
                    n_q_lvl = 1'b1;
                else if (side_en && side_tgt && !q_od)
                    n_q_dir = 1'b1;
            end

            case (op)
                OP_JMP: begin
                    case (fa)
                        3'd0: taken = 1'b1;
                        3'd1: taken = (x == 8'h00);
                        3'd2: begin
                            taken = (x != 8'h00);
                            n_x   = x - 8'd1;
                        end
                        3'd3: begin
                            taken = (y != 8'h00);
                            n_y   = y - 8'd1;
                        end
                        3'd4: taken = pin_p;
                        3'd5: taken = pin_q;
                        3'd6: taken = (osr_cnt != 4'd0);
                        default: taken = (isr_cnt != 4'd0);
                    endcase
                    n_pend = taken ? {1'b0, fb} : (pc + 6'd1);
                end
                OP_IN: begin
                    case (fa)
                        3'd1: pinb = pin_q;
                        3'd2: pinb = gang_en ? pin_r : 1'b0;
                        3'd3: pinb = gang_en ? pin_s : 1'b0;
                        default: pinb = pin_p;
                    endcase
                    n_isr     = isr_shiftn(isr, shift_dir, pinb, nbits);
                    n_isr_cnt = satsub(isr_cnt, nbits);
                    if (crc_mask) begin
                        tcrc = crc;
                        for (kk = 0; kk < 8; kk = kk + 1) begin
                            if (kk < nbits)
                                tcrc = crc_step(tcrc, pinb);
                        end
                        n_crc = tcrc;
                    end
                    n_pend    = pc + 6'd1;
                end
                OP_OUT: begin
                    sh        = osr_shiftn(osr, shift_dir, nbits);
                    n_osr     = sh[15:8];
                    n_osr_cnt = satsub(osr_cnt, nbits);
                    mask      = 8'hff >> (4'd8 - nbits);
                    if (crc_mask && fa != 3'd4 && fa != 3'd5)
                        n_crc = crc_steps_out(crc, osr, shift_dir, nbits);
                    case (fa)
                        3'd1: n_q_lvl = sh[16];
                        3'd2: n_r_lvl = sh[16];
                        3'd3: n_s_lvl = sh[16];
                        3'd4: n_x = (x & ~mask) | (sh[7:0] & mask);
                        3'd5: n_y = (y & ~mask) | (sh[7:0] & mask);
                        default: n_p_lvl = sh[16];
                    endcase
                    n_pend = pc + 6'd1;
                end
                OP_SET: begin
                    case (fa)
                        3'd0: n_p_lvl = fb[0];
                        3'd1: if (!p_od) n_p_dir = fb[0];
                        3'd2: n_q_lvl = fb[0];
                        3'd3: if (!q_od) n_q_dir = fb[0];
                        3'd4: begin
                            n_p_lvl = fb[0];
                            n_q_lvl = fb[1];
                        end
                        3'd5: n_r_lvl = fb[0];
                        3'd6: n_s_lvl = fb[0];
                        default: begin
                            n_r_lvl = fb[0];
                            n_s_lvl = fb[1];
                        end
                    endcase
                    n_pend = pc + 6'd1;
                end
                OP_MOV: begin
                    // Old destination value, for INC / XOR_P / XOR_Q sources (SPEC 5.8).
                    case (fa)
                        3'd0: dest_old = osr;
                        3'd1: dest_old = isr;
                        3'd2: dest_old = x;
                        3'd3: dest_old = y;
                        3'd4: dest_old = {6'b0, q_lvl_r, p_lvl_r};
                        3'd5: dest_old = (fb[4:3] == 2'b01) ? {2'b0, pc} : crc[7:0];
                        3'd6: dest_old = {1'b0, crc[14:8]};
                        default: dest_old = {7'b0, crc_mask};
                    endcase
                    if (fb[4:3] == 2'b01) begin
                        case (fb[2:0])
                            3'd0: src_val = crc[14:7];
                            3'd1: src_val = {1'b0, crc[6:0]};
                            3'd2: src_val = crc[7:0];
                            3'd3: src_val = 8'h00;
                            3'd4: src_val = dest_old ^ {7'b0, pin_q};
                            3'd5: src_val = dest_old + 8'd1;
                            3'd6: src_val = dest_old ^ {7'b0, pin_p};
                            default: src_val = 8'h00;
                        endcase
                    end else begin
                        case (fb[2:0])
                            3'd0: src_val = osr;
                            3'd1: src_val = isr;
                            3'd2: src_val = x;
                            3'd3: src_val = y;
                            3'd4: src_val = {6'b0, pin_q, pin_p};
                            3'd5: src_val = dest_old + 8'd1;
                            3'd6: src_val = dest_old ^ {7'b0, pin_p};
                            default: src_val = 8'h00;
                        endcase
                    end
                    n_pend = pc + 6'd1;
                    case (fa)
                        3'd0: begin
                            n_osr     = src_val;
                            n_osr_cnt = 4'd8;
                            n_isr_cnt = 4'd8;
                        end
                        3'd1: begin
                            n_isr     = src_val;
                            n_isr_cnt = 4'd8;
                        end
                        3'd2: n_x = src_val;
                        3'd3: n_y = src_val;
                        3'd4: begin
                            n_p_lvl = src_val[0];
                            n_q_lvl = src_val[1];
                        end
                        3'd5: begin
                            if (fb[4:3] == 2'b01)
                                n_pend = src_val[5:0];  // MOV-to-PC long jump
                            else
                                n_crc[7:0] = src_val;
                        end
                        3'd6: n_crc[14:8] = src_val[6:0];
                        default: begin
                            // CRC_CTL: sub-op in fb[4:3] (SPEC 5.8).
                            case (fb[4:3])
                                2'b00: begin
                                    n_crc_mask = src_val[0];
                                    if (src_val[1]) n_crc = 15'd0;
                                end
                                2'b01: begin
                                    n_crc      = 15'd0;
                                    n_crc_mask = 1'b1;
                                end
                                2'b10: n_crc_mask = 1'b1;
                                default: n_crc_mask = 1'b0;
                            endcase
                        end
                    endcase
                end
                OP_PULL: begin
                    if (!tx_empty_w) begin
                        n_osr     = tx_mem[tx_rptr];
                        n_osr_cnt = 4'd8;
                        n_isr_cnt = 4'd8;
                        n_tx_pop  = 1'b1;
                    end else begin
                        n_osr     = x;
                        n_osr_cnt = 4'd8;
                        n_isr_cnt = 4'd8;
                    end
                    n_pend = pc + 6'd1;
                end
                OP_PUSH: begin
                    n_rx_byte = isr;
                    n_isr     = 8'h00;
                    n_isr_cnt = 4'd0;
                    if (!rx_full_w)
                        n_rx_push = 1'b1;
                    n_pend = pc + 6'd1;
                end
                default: begin
                    // WAIT that is no longer stalling.
                    n_pend = pc + 6'd1;
                end
            endcase

            if (dly != 3'd0) begin
                n_phase = 1'b1;
                n_dleft = dly;
                n_armed = 1'b1;
            end else begin
                n_pc    = n_pend;
                n_armed = 1'b0;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc          <= 6'd0;
            x           <= 8'h00;
            y           <= 8'h00;
            osr         <= 8'h00;
            isr         <= 8'h00;
            crc         <= 15'd0;
            crc_mask    <= 1'b0;
            osr_cnt     <= 4'd0;
            isr_cnt     <= 4'd0;
            p_lvl_r     <= 1'b0;
            q_lvl_r     <= 1'b0;
            p_dir_r     <= 1'b0;
            q_dir_r     <= 1'b0;
            r_lvl_r     <= 1'b0;
            s_lvl_r     <= 1'b0;
            phase_delay <= 1'b0;
            delay_left  <= 3'd0;
            armed       <= 1'b0;
            pend_pc     <= 6'd0;
            div_cnt     <= 16'd1;
            tx_wptr     <= 2'd0;
            tx_rptr     <= 2'd0;
            tx_cnt      <= 3'd0;
            tx_ov       <= 1'b0;
            rx_wptr     <= 2'd0;
            rx_rptr     <= 2'd0;
            rx_cnt      <= 3'd0;
            rx_uf       <= 1'b0;
            tx_mem[0]   <= 8'h00;
            tx_mem[1]   <= 8'h00;
            tx_mem[2]   <= 8'h00;
            tx_mem[3]   <= 8'h00;
            rx_mem[0]   <= 8'h00;
            rx_mem[1]   <= 8'h00;
            rx_mem[2]   <= 8'h00;
            rx_mem[3]   <= 8'h00;
        end else if (dft_apply) begin
            // SPEC section 10 apply: load executor flops from the chain
            // slice. FIFO/imem contents are not scanned and keep their
            // values. `armed` is not scanned; derive it from the applied
            // phase so a side-set is not replayed after a delay-phase load.
            pc          <= dft_apply_state[DFT_L_OFF_PC +: 6];
            x           <= dft_apply_state[DFT_L_OFF_X +: 8];
            y           <= dft_apply_state[DFT_L_OFF_Y +: 8];
            osr         <= dft_apply_state[DFT_L_OFF_OSR +: 8];
            isr         <= dft_apply_state[DFT_L_OFF_ISR +: 8];
            crc         <= dft_apply_state[DFT_L_OFF_CRC +: 15];
            crc_mask    <= dft_apply_state[DFT_L_OFF_CRC_MASK];
            osr_cnt     <= dft_apply_state[DFT_L_OFF_OSR_CNT +: 4];
            isr_cnt     <= dft_apply_state[DFT_L_OFF_ISR_CNT +: 4];
            p_lvl_r     <= dft_apply_state[DFT_L_OFF_P_LVL];
            q_lvl_r     <= dft_apply_state[DFT_L_OFF_Q_LVL];
            p_dir_r     <= dft_apply_state[DFT_L_OFF_P_DIR];
            q_dir_r     <= dft_apply_state[DFT_L_OFF_Q_DIR];
            r_lvl_r     <= dft_apply_state[DFT_L_OFF_R_LVL];
            s_lvl_r     <= dft_apply_state[DFT_L_OFF_S_LVL];
            phase_delay <= dft_apply_state[DFT_L_OFF_PHASE_DELAY];
            delay_left  <= dft_apply_state[DFT_L_OFF_DELAY_LEFT +: 3];
            armed       <= dft_apply_state[DFT_L_OFF_PHASE_DELAY];
            pend_pc     <= dft_apply_state[DFT_L_OFF_PEND_PC +: 6];
            div_cnt     <= dft_apply_state[DFT_L_OFF_DIV_CNT +: 16];
            tx_wptr     <= dft_apply_state[DFT_L_OFF_TX_WPTR +: 2];
            tx_rptr     <= dft_apply_state[DFT_L_OFF_TX_RPTR +: 2];
            tx_cnt      <= dft_apply_state[DFT_L_OFF_TX_CNT +: 3];
            tx_ov       <= dft_apply_state[DFT_L_OFF_TX_OVF];
            rx_wptr     <= dft_apply_state[DFT_L_OFF_RX_WPTR +: 2];
            rx_rptr     <= dft_apply_state[DFT_L_OFF_RX_RPTR +: 2];
            rx_cnt      <= dft_apply_state[DFT_L_OFF_RX_CNT +: 3];
            rx_uf       <= dft_apply_state[DFT_L_OFF_RX_UNF];
        end else if (!dft_freeze) begin
            if (!run)
                div_cnt <= div_use;
            else if (div_cnt <= 16'd1)
                div_cnt <= div_use;
            else
                div_cnt <= div_cnt - 16'd1;

            if (pc_we && !run) begin
                pc          <= pc_wdata;
                phase_delay <= 1'b0;
                armed       <= 1'b0;
            end else begin
                pc          <= n_pc;
                phase_delay <= n_phase;
                armed       <= n_armed;
            end

            pend_pc    <= n_pend;
            delay_left <= n_dleft;
            x          <= n_x;
            y          <= n_y;
            osr        <= n_osr;
            isr        <= n_isr;
            crc        <= n_crc;
            crc_mask   <= n_crc_mask;
            osr_cnt    <= n_osr_cnt;
            isr_cnt    <= n_isr_cnt;
            p_lvl_r    <= n_p_lvl;
            q_lvl_r    <= n_q_lvl;
            p_dir_r    <= n_p_dir;
            q_dir_r    <= n_q_dir;
            r_lvl_r    <= n_r_lvl;
            s_lvl_r    <= n_s_lvl;

            if (clr_ov)
                tx_ov <= 1'b0;
            if (clr_uf)
                rx_uf <= 1'b0;

            if (n_tx_pop) begin
                tx_rptr <= tx_rptr + 2'd1;
                tx_cnt  <= tx_cnt - 3'd1;
            end else if (tx_push && tx_cnt < 3'd4) begin
                tx_mem[tx_wptr] <= tx_wdata;
                tx_wptr <= tx_wptr + 2'd1;
                tx_cnt  <= tx_cnt + 3'd1;
            end else if (tx_push) begin
                tx_ov <= 1'b1;
            end

            if (rx_pop && rx_cnt == 3'd0)
                rx_uf <= 1'b1;

            if (n_rx_push && rx_pop && rx_cnt != 3'd0) begin
                rx_mem[rx_wptr] <= n_rx_byte;
                rx_wptr <= rx_wptr + 2'd1;
                rx_rptr <= rx_rptr + 2'd1;
            end else if (n_rx_push && rx_cnt < 3'd4) begin
                rx_mem[rx_wptr] <= n_rx_byte;
                rx_wptr <= rx_wptr + 2'd1;
                rx_cnt  <= rx_cnt + 3'd1;
            end else if (rx_pop && rx_cnt != 3'd0) begin
                rx_rptr <= rx_rptr + 2'd1;
                rx_cnt  <= rx_cnt - 3'd1;
            end
        end
    end

    // DFT capture source: live executor state packed per dft_params.vh.
    assign dft_state[DFT_L_OFF_PC +: 6]          = pc;
    assign dft_state[DFT_L_OFF_X +: 8]           = x;
    assign dft_state[DFT_L_OFF_Y +: 8]           = y;
    assign dft_state[DFT_L_OFF_OSR +: 8]         = osr;
    assign dft_state[DFT_L_OFF_ISR +: 8]         = isr;
    assign dft_state[DFT_L_OFF_CRC +: 15]        = crc;
    assign dft_state[DFT_L_OFF_CRC_MASK]         = crc_mask;
    assign dft_state[DFT_L_OFF_OSR_CNT +: 4]     = osr_cnt;
    assign dft_state[DFT_L_OFF_ISR_CNT +: 4]     = isr_cnt;
    assign dft_state[DFT_L_OFF_P_LVL]            = p_lvl_r;
    assign dft_state[DFT_L_OFF_Q_LVL]            = q_lvl_r;
    assign dft_state[DFT_L_OFF_P_DIR]            = p_dir_r;
    assign dft_state[DFT_L_OFF_Q_DIR]            = q_dir_r;
    assign dft_state[DFT_L_OFF_R_LVL]            = r_lvl_r;
    assign dft_state[DFT_L_OFF_S_LVL]            = s_lvl_r;
    assign dft_state[DFT_L_OFF_PHASE_DELAY]      = phase_delay;
    assign dft_state[DFT_L_OFF_DELAY_LEFT +: 3]  = delay_left;
    assign dft_state[DFT_L_OFF_PEND_PC +: 6]     = pend_pc;
    assign dft_state[DFT_L_OFF_DIV_CNT +: 16]    = div_cnt;
    assign dft_state[DFT_L_OFF_TX_WPTR +: 2]     = tx_wptr;
    assign dft_state[DFT_L_OFF_TX_RPTR +: 2]     = tx_rptr;
    assign dft_state[DFT_L_OFF_TX_CNT +: 3]      = tx_cnt;
    assign dft_state[DFT_L_OFF_TX_OVF]           = tx_ov;
    assign dft_state[DFT_L_OFF_RX_WPTR +: 2]     = rx_wptr;
    assign dft_state[DFT_L_OFF_RX_RPTR +: 2]     = rx_rptr;
    assign dft_state[DFT_L_OFF_RX_CNT +: 3]      = rx_cnt;
    assign dft_state[DFT_L_OFF_RX_UNF]           = rx_uf;

    assign pc_q         = pc;
    assign p_level      = p_lvl_r;
    assign p_dir        = p_dir_r;
    assign q_level      = q_lvl_r;
    assign q_dir        = q_dir_r;
    assign r_level      = r_lvl_r;
    assign s_level      = s_lvl_r;
    assign stalled      = exec_stall;
    assign tx_empty     = tx_empty_w;
    assign rx_nonempty  = (rx_cnt != 3'd0);
    assign tx_count     = {1'b0, tx_cnt};
    assign rx_count     = {1'b0, rx_cnt};
    assign tx_full      = (tx_cnt == 3'd4);
    assign rx_empty     = (rx_cnt == 3'd0);
    assign tx_overflow  = tx_ov;
    assign rx_underflow = rx_uf;
    assign rx_head      = rx_mem[rx_rptr];

endmodule

`default_nettype wire
