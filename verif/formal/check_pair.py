"""Check the top's combinational pairing expressions for arbitrary lane states."""
from pathlib import Path
Path("runs").mkdir(exist_ok=True)
import subprocess,tempfile
src=Path('src/tt_um_pairlane.v').read_text()
def statement(name):
    return next(s for s in src.splitlines() if 'wire' in s and name in s.split('=')[0].split())
assigns='\n'.join(statement(n) for n in ('gang_active','pm_p_level','pm_q_level','pm_p_dir','pm_q_dir','pm_p_od','pm_q_od'))
harness="""module checker_top(input global_en, gang_next, dft_active,r_od_2,s_od_2,
 input [3:0] lane_en,p_level,q_level,p_dir,q_dir,p_od,q_od,r_level,s_level,output pass);
""" + assigns + """
wire [3:0] actual;
genvar gi;
generate for(gi=0;gi<4;gi=gi+1) begin : g
""" + statement('lane_run') + """
assign actual[gi]=lane_run;
end endgenerate
wire pair=gang_next && lane_en[2];
wire [3:0] expected=(!global_en || dft_active) ? 0 : (pair ? lane_en & 7 : lane_en);
wire [5:0] upper={pm_p_level[3],pm_q_level[3],pm_p_dir[3],pm_q_dir[3],pm_p_od[3],pm_q_od[3]};
assign pass=(actual==expected) &&
 ({pm_p_level[2:0],pm_q_level[2:0],pm_p_dir[2:0],pm_q_dir[2:0],pm_p_od[2:0],pm_q_od[2:0]} ==
 {p_level[2:0],q_level[2:0],p_dir[2:0],q_dir[2:0],p_od[2:0],q_od[2:0]}) &&
 upper==(pair ? {r_level[2],s_level[2],2'b10,r_od_2,s_od_2} :
 {p_level[3],q_level[3],p_dir[3],q_dir[3],p_od[3],q_od[3]});
endmodule
"""
out=Path(tempfile.mkdtemp(dir='runs',prefix='pair.'))
p=out/'pair.v'
p.write_text(harness)
subprocess.run(['yosys','-Q','-l',str(out/'proof.log'),'-p',f'read_verilog -sv {p}; prep -top checker_top; check -assert; sat -verify -prove pass 1 -show-inputs'],check=True)
