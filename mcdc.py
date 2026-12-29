"""Generate simulation-only observers for selected compound RTL decisions."""
from pathlib import Path
import csv,re,sys
D={}
def add(loc,terms,guard='1',mode='and',actual=None):
    D[loc]=(terms.split(';'),guard,mode,actual)
add('host41','cs_d;!cs_l',actual='cs_fall')
add('host42','!sck_d;sck_l;!cs_l',actual='sck_rise')
add('host43','sck_d;!sck_l;!cs_l',actual='sck_fall')
add('host84','sck_rise;bitcnt<32','!cs_fall')
add('top41','dft_mode;ui_in[7]',mode='or',actual='dft_active')
add('top42','dft_active;dft_scan_reg[559]',actual='dft_scan_out')
add('top111','dft_active;ui_in[6];!global_en;!lane_en[0];!lane_en[1];!lane_en[2];!lane_en[3]',actual='dft_apply_ok')
add('top140','lane_en[2];gang_next',actual='gang_active')
add('top189','word_done;h_ln_ok;!dft_active')
valid='word_done && h_ln_ok && !dft_active'
add('top190',"h_op==3;!lane_en[h_lane];h_addr<64",valid)
for line,addr in [(193,20),(195,21),(197,23)]:
    add('top'+str(line),f'h_addr=={addr};!lane_en[h_lane]', valid+' && h_op==1'+''.join(f' && !(h_addr=={a} && !lane_en[h_lane])' for a in [20,21] if a<addr))
add('top201','h_op==2;h_addr==22',valid+' && h_op!=1 && !(h_op==3 && !lane_en[h_lane] && h_addr<64)')
add('top272','word_done;h_op==1','!dft_apply_ok')
for k in range(4):
    add('top336_'+str(k),f'global_en;lane_en[{k}];!dft_active'+(';!gang_active' if k==3 else ''),actual=f'g_lane[{k}].lane_run')
add('lane104','run;div_cnt<=1',actual='tick')
add('lane111','pc_we;!run','!dft_freeze && !dft_apply')
add('lane257','fa[2];!gang_en')
add('lane258','run;!phase_delay;op==1;!wtrue;op==6;tx_empty_w;fb[0];op==7;rx_full_w;fb[0]',mode='stall',actual='exec_stall')
add('lane317','tick;phase_delay')
add('lane325','tick;exec_stall','!(tick && phase_delay)')
for n,kind in [(328,'exec_stall'),(335,'!exec_stall')]:
    g='tick && !phase_delay && !armed && '+kind
    add('lane'+str(n),'side_en;!side_tgt',g)
    add('lane'+str(n+2),'side_en;side_tgt;!q_od',g+' && !(side_en && !side_tgt)')
add('lane385','crc_mask;fa!=4;fa!=5','tick && !phase_delay && op==3')
seq='!dft_freeze && !dft_apply'
add('lane609','pc_we;!run',seq)
add('lane644','tx_push;tx_cnt<4',seq+' && !n_tx_pop')
add('lane652','rx_pop;rx_cnt==0',seq)
add('lane655','n_rx_push;rx_pop;rx_cnt!=0',seq)
seq+=' && !(n_rx_push && rx_pop && rx_cnt!=0)'
add('lane659','n_rx_push;rx_cnt<4',seq)
add('lane663','rx_pop;rx_cnt!=0',seq+' && !(n_rx_push && rx_cnt<4)')
add('pad51','mapped;!p_used')
add('pad62','mapped;q!=p;!q_used')
def prefix(expr,path):
    return re.sub(r'(?<![.])\b[a-z_][a-z_0-9]*',lambda m:path+m[0],expr)
def generate():
    print('integer mc_cycle=0; always @(posedge clk) mc_cycle<=mc_cycle+1;')
    for loc,(terms,guard,mode,actual) in D.items():
        for k in range(4 if loc.startswith(('lane','pad')) else 1):
            root='user_project.'
            if loc.startswith('host'): root+='u_host_spi.'
            if loc.startswith('lane'): root+=f'g_lane[{k}].u_lane.'
            name='mc_'+loc+'_'+str(k)
            if loc.startswith('pad'):
                print('if(1) begin : '+name+'_pad')
                print(f'wire mapped=user_project.pm_mapped[{k}]; wire [2:0] p=user_project.pm_p_sel[{3*k}+:3],q=user_project.pm_q_sel[{3*k}+:3];')
                for x in 'pq':
                    conflict=[f'(user_project.pm_mapped[{j}] && ({x}==user_project.pm_p_sel[{j*3}+:3] || {x}==user_project.pm_q_sel[{j*3}+:3]))' for j in range(k)]
                    print('wire '+x+'_used='+' || '.join(['0']+conflict+(['(mapped && q==p)'] if x=='q' else []))+';')
                root=''
            n=len(terms)
            sig=','.join('('+prefix(t,root)+')' for t in terms)
            print(f'wire [{n-1}:0] {name}={{{sig}}}; reg [{2**n-1}:0] {name}_seen=0;')
            if actual: decision=prefix(actual,root)
            elif mode=='or': decision='|'+name
            else: decision='&'+name
            print(f'always @(posedge clk) if (rst_n && ({prefix(guard,root)}) && !{name}_seen[{name}]) begin')
            print(f' {name}_seen[{name}]<=1; $display("MC {loc} %b %b %0d {k}",{name},{decision},mc_cycle); end')
            if loc.startswith('pad'): print('end')
def analyse(out):
    observed={name:{} for name in D}
    for log in sorted(out.glob('test*.log')):
        txt=log.read_text()
        assert 'FAIL=0 SKIP=0' in txt,log
        for key,bits,res,cycle,k in re.findall(r'MC (\w+) ([01]+) ([01]) (\d+) (\d+)',txt):
            x=list(map(int,bits))
            mode=D[key][2]
            if mode=='stall': y=x[0] and x[1] and (all(x[2:4]) or all(x[4:7]) or all(x[7:10]))
            else: y=any(x) if mode=='or' else all(x)
            assert int(res)==y,(key,x,res)
            observed[key].setdefault(bits,(res,f'{log.stem}@{cycle}.{k}'))
    total=hits=0
    with (out/'pairs.csv').open('w') as f:
        w=csv.writer(f); w.writerow(['decision','terms','position','condition','zero','one','zero_source','one_source'])
        for key,(terms,guard,mode,actual) in D.items():
            samples=observed[key]
            for i,t in enumerate(terms):
                total+=1
                for bits,(r,where) in samples.items():
                    other=bits[:i]+'1'+bits[i+1:]
                    if bits[i]=='0' and other in samples and samples[other][0]!=r:
                        w.writerow([key,';'.join(terms),i+1,t,bits,other,where,samples[other][1]])
                        hits+=1
                        break
                else:
                    print('MISS',key,i+1,t)
                    w.writerow([key,';'.join(terms),i+1,t,'','','',''])
    print('Unique cause',hits,total,'decisions',len(D))
if __name__=='__main__':
    if len(sys.argv)==1: generate()
    else: analyse(Path(sys.argv[1]))
