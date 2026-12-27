// Exhaustive combinational comparison. Iterate pads and rank requesters
// independently of the DUT's lane loop and indexed output assignments.
module pin_map_spec(
    input wire [7:0] uio_in,
    input wire [3:0] mapped, p_level, p_dir, p_od, q_level, q_dir, q_od,
    input wire [11:0] p_sel, q_sel,
    output wire match
);
    wire [7:0] data, oe;
    wire [3:0] p, q;
    pin_map impl(.uio_in(uio_in), .uio_out(data), .uio_oe(oe),
        .p_level(p_level), .p_dir(p_dir), .p_od(p_od),
        .q_level(q_level), .q_dir(q_dir), .q_od(q_od),
        .lane_en(mapped), .p_sel(p_sel), .q_sel(q_sel),
        .p_sample(p), .q_sample(q));

    reg [7:0] ref_data, ref_oe;
    reg [3:0] ref_p, ref_q;
    integer pad, lane;
    reg [7:0] requests, winner;
    always @* begin
        ref_data = 0;
        ref_oe = 0;
        ref_p = 0;
        ref_q = 0;
        for (pad = 0; pad < 8; pad = pad + 1) begin
            for (lane = 0; lane < 4; lane = lane + 1) begin
                requests[2*lane] = mapped[lane] && p_sel[lane*3+:3] == pad;
                requests[2*lane+1] = mapped[lane] && q_sel[lane*3+:3] == pad;
            end
            // The least significant request wins. P precedes Q in a tie.
            winner = requests & -requests;
            for (lane = 0; lane < 4; lane = lane + 1) begin
                if (winner[2*lane]) begin
                    ref_p[lane] = uio_in[pad];
                    ref_oe[pad] = p_od[lane] ? !p_level[lane] : p_dir[lane];
                    ref_data[pad] = ref_oe[pad] && p_level[lane];
                end
                if (winner[2*lane+1]) begin
                    ref_q[lane] = uio_in[pad];
                    ref_oe[pad] = q_od[lane] ? !q_level[lane] : q_dir[lane];
                    ref_data[pad] = ref_oe[pad] && q_level[lane];
                end
            end
        end
    end
    assign match = {data, oe, p, q} == {ref_data, ref_oe, ref_p, ref_q};
endmodule
