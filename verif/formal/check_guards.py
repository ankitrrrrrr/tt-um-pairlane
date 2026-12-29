"""Additional formal checks using temporary copies with observation wires."""
from pathlib import Path
Path("runs").mkdir(exist_ok=True)
import subprocess,tempfile
out=Path(tempfile.mkdtemp(dir='runs',prefix='guard.'))
print(out)
def add_probe(name,body):
    original=Path('src',name+'.v').read_text()
    assert original.count('endmodule')==1
    path=out/(name+'.v')
    path.write_text(original.replace('endmodule',body+'\nendmodule'))
    return str(path)
def prove(label,top,files,args):
    cmd=f'read_verilog -formal -sv -Isrc {files}; prep -top {top} -flatten; async2sync; memory_map; opt; check -assert; sat -verify {args}'
    with (out/(label+'.log')).open('w') as f:
        subprocess.run(['yosys','-Q','-p',cmd],stdout=f,stderr=subprocess.STDOUT,check=True)
    assert 'no model found: SUCCESS' in (out/(label+'.log')).read_text()
    print(label,'PASS')
host=add_probe('host_spi',"""
(* keep *) wire legal = (bitcnt <= 32) && (bitcnt!=32 || sck_d || cs_d);
(* keep *) wire no_overrun = !(!cs_fall && sck_rise && bitcnt>=32);
""")
prove('host_reset','host_spi',host,'-seq 2 -set rst_n 0 -prove legal 1')
prove('host_step','host_spi',host,'-seq 2 -set-at 1 legal 1 -prove-skip 1 -prove legal 1 -prove no_overrun 1')
lane=add_probe('lane',"""
(* keep *) wire rx_valid = rx_cnt<=4;
(* keep *) wire rx_safe = !n_rx_push || rx_cnt<4;
""")
prove('rx_capacity','lane',lane+' verif/formal/lane_properties.v','-seq 1 -set rx_valid 1 -prove rx_safe 1')
# Negative control. A deliberately illegal count is outside the reachable-state proof.
with (out/'invalid_count.log').open('w') as f:
    cmd=f'read_verilog -formal -sv -Isrc {lane} verif/formal/lane_properties.v; prep -top lane -flatten; async2sync; memory_map; opt; sat -seq 1 -set rst_n 1 -set dft_freeze 0 -set dft_apply 0 -set rx_cnt 5 -prove rx_safe 1 -show rx_cnt -show n_rx_push'
    subprocess.run(['yosys','-Q','-p',cmd],stdout=f,stderr=subprocess.STDOUT,check=True)
assert 'model found: FAIL' in (out/'invalid_count.log').read_text()
print('Negative control found the expected counterexample for count 5')
# Extract unchanged top-level write decode and run expressions.
src=Path('src/tt_um_pairlane.v').read_text()
block=src[src.index('    always @* begin\n        pc_we'):src.index('    // Read mux')]
run=next(x for x in src.splitlines() if 'wire lane_run' in x)
top=out/'pc.v'
top.write_text("""module interlock(input [3:0] lane_en,h_op,input [1:0] h_lane,
input [7:0] h_addr,input [15:0] h_wdata,input word_done,h_ln_ok,dft_active,global_en,gang_active,output safe);
localparam OP_WR=1, OP_RD=2, OP_WIM=3;
reg [3:0] pc_we,imem_we,tx_push,rx_pop,clr_ov,clr_uf;
""" +block+"""
wire [3:0] running;
genvar gi;
generate for(gi=0;gi<4;gi=gi+1) begin : lane_check
""" +run+"""
assign running[gi]=lane_run;
end endgenerate
assign safe=!(|(running & (pc_we | imem_we | tx_push)));
endmodule
""")
prove('write_interlock','interlock',str(top),'-prove safe 1')
