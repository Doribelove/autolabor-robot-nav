#!/usr/bin/env python3
"""Reuse independent polygon/actuator replay against all experiment paths."""
import argparse,importlib.util,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);a=ap.parse_args();r=a.root.resolve()
    # Load only definitions, avoiding the previous experiment's top-level writer.
    file=ROOT/'validation/igo_frequency_20261111/verify.py';source=file.read_text().split('\nresults=[]')[0]
    scope={'__file__':str(file)};exec(compile(source,str(file),'exec'),scope)
    original_here=scope['HERE'];scope['HERE']=r
    records=[]
    for path in sorted((r/'closed_loop').glob('**/*/*.json')):
        data=json.loads(path.read_text())
        if 'rows'not in data:continue
        row=scope['check'](path);records.append(row)
    summary=dict(cases=len(records),passed=all(x['passed']for x in records),fine_sweep_samples=sum(x['fine_sweep_samples']for x in records),results=records)
    (r/'closed_loop_verification.json').write_text(json.dumps(summary,indent=2));print(json.dumps({k:v for k,v in summary.items()if k!='results'}))
if __name__=='__main__':main()
