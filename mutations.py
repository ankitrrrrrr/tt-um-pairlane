"""Run one suite per intentional single change in disposable source copies."""
from pathlib import Path
Path("runs").mkdir(exist_ok=True)
import subprocess,shutil,tempfile,xml.etree.ElementTree as ET
cases=[
 ('misroute','tt_um_pairlane','? gang_active :','? 1\'b0 :','test_qualification','pair_and_restore'),
 ('timing','lane',"div_cnt <= 16'd1);","div_cnt <= 16'd2);",'test_qualification','pair_and_restore'),
 ('alias','lane','n_pend = src_val[5:0]',"n_pend = {1'b0,src_val[4:0]}",'test_differential','test_diff_mov_to_pc_high'),
 ('wrap','lane',"n_pend = pc + 6'd1;\n                end\n                default: begin\n                    // WAIT","n_pend = (pc==63)?2:pc+1;\n                end\n                default: begin\n                    // WAIT",'test_differential','test_diff_pc_wrap'),
 ('early_full','lane',"rx_full_w  = (rx_cnt == 3'd4)","rx_full_w  = (rx_cnt == 3'd3)",'test_qualification','conditional_paths'),
 ('wrong_data','lane','                    n_rx_byte = isr;', '                    n_rx_byte = ~isr;', 'test_qualification','random_mov_120')]
for label,module,before,after,suite,name in cases:
    root=Path(tempfile.mkdtemp(dir='runs',prefix='mutation-'+label+'.'))
    for folder in ['src','driver','verif','test']:
        shutil.copytree(folder,root/folder,ignore=shutil.ignore_patterns('sim_build','__pycache__'))
    p=root/'src'/(module+'.v')
    s=p.read_text()
    assert s.count(before)==1,label
    p.write_text(s.replace(before,after))
    with (root/'simulation.log').open('w') as log:
        r=subprocess.run(['make','COCOTB_TEST_MODULES='+suite,'COCOTB_TEST_FILTER='+name+'$'+'$'],cwd=root/'test',stdout=log,stderr=subprocess.STDOUT,timeout=90)
    items=ET.parse(root/'test/results.xml').findall('.//testcase')
    errors=[t for t in items if t.get('name')==name and t.find('failure') is not None]
    msg=(root/'simulation.log').read_text()
    print(label,name,'DETECTED' if r.returncode and errors and 'AssertionError' in msg else 'REVIEW',root,flush=True)
