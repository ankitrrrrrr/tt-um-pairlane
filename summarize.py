"""Combine only passing Verilator runs with unique suite names."""
from pathlib import Path
from collections import Counter, defaultdict
import sys, re, csv, xml.etree.ElementTree as ET

coverage=Counter()
seen=defaultdict(set)
suite={}
for folder in map(Path,sys.argv[1:]):
    for dat in sorted(folder.glob("*.dat")):
        xml=ET.parse(dat.with_suffix(".xml"))
        tests=xml.findall(".//testcase")
        assert tests and not any(t.find(x) is not None for t in tests for x in ['failure','error','skipped']),dat
        assert dat.stem not in suite,dat.stem
        suite[dat.stem]=len(tests)
        for row in dat.read_text().splitlines():
            if not row.startswith("C '"): continue
            ident,n=row[3:].rsplit("' ",1)
            cols=dict(k.split('\x02',1) for k in ident.split('\x01') if k)
            if not cols['h'].startswith('tb.user_project.') and cols['h']!='tb.user_project': continue
            f=Path(cols['f'])
            if f.resolve().parent!=Path('src').resolve(): continue
            coverage[(f.name,cols['t'],cols['l'],cols['n'],cols.get('o',''),cols['h'])]+=int(n)
        for k,kind,num in re.findall(r'BIN ([0-3]) (\w+) (\d+)',dat.with_suffix('.log').read_text()):
            seen[kind].add((int(k),int(num)))
print('# Pair-Lane verification results\n')
print(sum(suite.values()),'passing RTL tests across',len(suite),'suites.\n')
for name,n in sorted(suite.items()): print('-',name,n)
print('\n## Functional bins\n')
for kind,values in [('issued',range(8)),('delay',range(8)),('branch',range(1,16)),('blocked',[1,6,7])]:
    goal={(k,v) for k in range(4) for v in values}
    assert not seen[kind]-goal
    print('-',kind,len(seen[kind]),'/',len(goal),'missing',sorted(goal-seen[kind]))
print("""
Bins are per lane. Issued counts accepted instructions. Delay counts the eight encoded values.
Branch counts both outcomes of seven conditional jumps and the unconditional taken case.
Blocked counts WAIT, PULL and PUSH. A hit records observation and does not prove correctness.
These four crosses do not cover all combinations of conditions and operands.

## Verilator coverage

Each point needs at least one hit. Instances are merged as emitted by Verilator.
Only the five production RTL files under tb.user_project are included.
Line points are instrumented blocks. Toggle points count directions separately.

| Source | Line | Branch | Toggle |
|---|---:|---:|---:|""")
for file in sorted({k[0] for k in coverage})+['Total']:
    row=[file]
    for typ in ['line','branch','toggle']:
        counts=[v for k,v in coverage.items() if k[1]==typ and (file=='Total' or k[0]==file)]
        hit=sum(v>0 for v in counts)
        row.append(f'{hit}/{len(counts)} ({100*hit/len(counts):.1f}%)' if counts else '—')
    print('| '+' | '.join(row)+' |')
with open((Path(sys.argv[1]) if len(sys.argv)==2 else Path.cwd()) / 'unhit.csv','w') as f:
    writer=csv.writer(f)
    writer.writerow(['file','kind','line','column','point','instance'])
    writer.writerows(sorted(k for k,v in coverage.items() if v==0))
