// Abstract instruction store. Each fetch is unconstrained.
module imem(input clk,rst_n,we,input [5:0] waddr,next_addr,input [15:0] wdata,output [15:0] rdata);
    (* anyseq *) reg [15:0] instruction;
    assign rdata = instruction;
endmodule
module properties(input clk,rst_n,run,gang_en,shift_dir,p_od,q_od,pin_p,pin_q,pin_r,pin_s,
    pc_we,tx_push,rx_pop,clr_ov,clr_uf,dft_freeze,input [15:0] div_cfg,
    input [5:0] pc_wdata,input [7:0] tx_wdata,output valid,output hold);
    wire [109:0] dft_state;
    wire [3:0] tx_count,rx_count;
    lane dut(.dft_apply(1'b0),.dft_apply_state(110'b0),.imem_we(1'b0),
        .imem_waddr(6'b0),.imem_wdata(16'b0),.clk(clk),.rst_n(rst_n),.run(run),
        .gang_en(gang_en),.shift_dir(shift_dir),.div_cfg(div_cfg),.pin_p(pin_p),
        .pin_q(pin_q),.pin_r(pin_r),.pin_s(pin_s),.p_od(p_od),.q_od(q_od),
        .pc_we(pc_we),.pc_wdata(pc_wdata),.tx_push(tx_push),.tx_wdata(tx_wdata),
        .rx_pop(rx_pop),.clr_ov(clr_ov),.clr_uf(clr_uf),.dft_freeze(dft_freeze),
        .dft_state(dft_state),.tx_count(tx_count),.rx_count(rx_count));
    assign valid = tx_count<=4 && rx_count<=4;
    // A stopped lane reloads its divider. Exclude just that field.
    wire [93:0] observed={dft_state[109:94],dft_state[77:0]};
    reg [93:0] saved;
    always @(posedge clk) saved<=observed;
    assign hold=(observed==saved);
endmodule
