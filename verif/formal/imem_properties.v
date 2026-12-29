// First access writes an arbitrary address. Next write targets a distinct
// location. Keep reading the first address on both edges.
module imem_properties(input clk,rst_n,input [5:0] address,other,
                       input [15:0] data,other_data,output match,output zero);
    reg [5:0] saved;
    reg [15:0] expected;
    reg second=0;
    always @(posedge clk) begin
        second<=1;
        if (!second) begin saved<=address; expected<=data; end
    end
    wire [5:0] rd=second?saved:address;
    wire [5:0] wr=second?((other==saved)?~saved:other):address;
    wire [15:0] result;
    imem dut(.clk(clk),.rst_n(rst_n),.we(1'b1),.waddr(wr),
        .wdata(second?other_data:data),.next_addr(rd),.rdata(result));
    assign match=result==expected;
    assign zero=result==0;
endmodule
