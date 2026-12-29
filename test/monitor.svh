generate for(genvar k=0;k<4;k=k+1) begin : hits
  reg [7:0] issued=0, blocked=0, delays=0;
  reg [15:0] branches=0;
  wire [2:0] op=user_project.g_lane[k].u_lane.op;
  wire [2:0] delay_bits=user_project.g_lane[k].u_lane.insn[10:8];
  wire [3:0] outcome={user_project.g_lane[k].u_lane.fa,user_project.g_lane[k].u_lane.taken};
  always @(posedge clk) if(rst_n && user_project.g_lane[k].u_lane.tick &&
                           !user_project.g_lane[k].u_lane.phase_delay) begin
    if(user_project.g_lane[k].u_lane.exec_stall) begin
      if(!blocked[op]) $display("BIN %0d blocked %0d",k,op);
      blocked[op]<=1;
    end else begin
      if(!issued[op]) $display("BIN %0d issued %0d",k,op);
      issued[op]<=1;
      if(!delays[delay_bits]) $display("BIN %0d delay %0d",k,delay_bits);
      delays[delay_bits]<=1;
      if(op==0) begin
        if(!branches[outcome]) $display("BIN %0d branch %0d",k,outcome);
        branches[outcome]<=1;
      end
    end
  end
end endgenerate
