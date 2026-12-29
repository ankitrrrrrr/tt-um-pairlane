"""Verilator expression point hit counts for production files only."""
from collections import Counter
from pathlib import Path
import sys,xml.etree.ElementTree as ET,csv,re

folders=[Path(arg) for arg in sys.argv[1:]]
out=folders[0]
counts=Counter()
tests=set()
points=None
bins=set()
for folder in folders:
    for p in sorted(folder.glob("test*.dat")):
        suite=ET.parse(p.with_suffix(".xml")).findall(".//testcase")
        if not suite or any(t.find(x) is not None for t in suite for x in ("failure","error","skipped")):
            raise ValueError(f"Missing, skipped or failing test in {p}")
        for t in suite:
            key=(t.get("classname"),t.get("name"))
            if key in tests:
                raise ValueError(f"Duplicate {key}")
            tests.add(key)
        if p.stem=="test_conditions":
            bins.update(re.findall(r"STALL_BIN ([0-3]) (\S+) ([01])",p.with_suffix('.log').read_text()))
        current=Counter()
        for row in p.read_text().splitlines():
            if 'v_expr/' not in row or 'tb.user_project' not in row: continue
            spec,hits=row[3:].rsplit("' ",1)
            d=dict(i.split('\2',1) for i in spec.split('\1') if i)
            f=Path(d['f'])
            if f.resolve().parent!=Path('src').resolve() or d['t']!='expr': continue
            current[f.name,int(d['l']),int(d['n']),d['o'],d['h']]+=int(hits)
        if not current or (points is not None and set(current)!=points):
            raise ValueError(f"Missing or incompatible expression data in {p}")
        points=set(current)
        counts.update(current)
print(len(tests),"tests")
for name in sorted({k[0] for k in counts})+['Total']:
    v=[n for key,n in counts.items() if key[0]==name or name=='Total']
    hit=sum(n>0 for n in v)
    print(f"{name} {hit}/{len(v)} ({100*hit/len(v):.2f}%)")
with (out/'conditions.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow(['file','line','column','expression','hierarchy','hits'])
    for k,n in sorted(counts.items()):
        w.writerow([*k,n])
        if n==0: print('Unhit',*k[:4])
if bins:
    terms=['run','!phase_delay','op_WAIT','!wtrue','op_PULL','tx_empty','pull_block','op_PUSH','rx_full','push_block']
    goal={(k,t,v) for k in "0123" for t in terms for v in "01"}
    assert not bins-goal
    print(f'Stall operands {len(bins)}/{len(goal)}')
    with (out/'stall.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['lane','predicate','value','observed'])
        for b in sorted(goal): w.writerow([*b,b in bins])
