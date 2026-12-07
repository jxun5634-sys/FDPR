"""Compact, chronological best-so-far history from existing timely native events."""
from pathlib import Path
import csv,io,json,math,os

def atomic(path,data):
    p=Path(path);tmp=p.with_name(p.name+'.'+str(os.getpid())+'.tmp')
    tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n');tmp.replace(p)

_cache={}

def record_trace(output,events,budget):
    key=str(output);previous=_cache.get(key)
    if previous is not None and previous['count']==len(events):return previous['rows']
    rows=[];best=math.inf
    for e in sorted(events,key=lambda x:(x.get('producer_optimization_elapsed',float('inf')),x.get('producer_monotonic',0) or 0)):
        c=e.get('producer_cost')
        if e.get('timely') is not True or c is None or not math.isfinite(c) or c>=best-1e-8:continue
        best=c
        rows.append(dict(update=len(rows)+1,elapsed_seconds=e['producer_optimization_elapsed'],
            receipt_elapsed_seconds=e['receipt_optimization_elapsed'],cost=c,phase=e.get('phase','unknown'),
            producer_monotonic=e.get('producer_monotonic'),budget_seconds=budget,
            event_format=e.get('format'),evidence_status='native_incumbent_event_final_witness_audited_separately'))
    if rows and (previous is None or rows!=previous['rows']):atomic(Path(output)/'INCUMBENT_HISTORY.json',rows)
    _cache[key]=dict(count=len(events),rows=rows)
    return rows

def finalize(out,result):
    p=Path(out)/'INCUMBENT_HISTORY.json';rows=json.loads(p.read_text()) if p.exists() else []
    assert rows,'No timely native incumbent history recorded'
    assert all(0<=x['elapsed_seconds']<=result.get('budget',result.get('total_budget')) for x in rows)
    assert all(b['cost']<a['cost']-1e-8 and b['elapsed_seconds']>=a['elapsed_seconds'] for a,b in zip(rows,rows[1:]))
    # Native fast-evaluation values and final physical replay can differ in their
    # final floating-point digits. Preserve both; observation must not reject a
    # run that has already passed the original physical acceptance.
    for row in rows:
        row['certified_final_cost']=result['cost']
        row['final_raw_minus_certified']=rows[-1]['cost']-result['cost']
    atomic(p,rows)
    buf=io.StringIO(newline='');w=csv.DictWriter(buf,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
    (Path(out)/'INCUMBENT_HISTORY.csv').write_text(buf.getvalue())
    return rows
