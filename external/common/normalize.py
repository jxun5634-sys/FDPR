"""Post-run accounting and geometry certificates; never modifies submitted routes."""
import collections
import importlib.util
import json
import math
from pathlib import Path
import re
import subprocess
import sys

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'sa'))
from verify_timed import rows, load_contract, verify as verify_rectangles, VEHICLES


def external(event, orders, distances, own_kernel=False):
    contract=load_contract(orders,distances)
    result=json.loads(json.dumps(event))
    missing=[r for r in result['routes'] if 'rectangles' not in r]
    if missing:
        fixtures=[];fixture_items=[]
        for route in missing:
            _,_,length,width=VEHICLES[route['vehicle_index']]
            items=[]
            for i in route.get('packing_customers',route['customers']):
                c=contract[0][i];items += [(c['length'],c['width'])]*c['quantity']
            fixtures.append(f'{length} {width} {len(items)} '+' '.join(f'{l} {w}' for l,w in items))
            fixture_items.append(items)
        # Existing shared Skyline witness implementation. Only certifies fixed
        # assigned vehicles/items; does not alter route order, assignment or cost.
        proc=subprocess.run([str(ROOT/'bin'/('own_packing_witness' if own_kernel else 'packing_witness'))],input='\n'.join(fixtures)+'\n',
                            capture_output=True,text=True,check=True,timeout=300)
        layouts=[json.loads(line) for line in proc.stdout.splitlines()]
        if len(layouts)!=len(missing):raise ValueError('missing audit layouts')
        for route,layout,fixture,items in zip(missing,layouts,fixtures,fixture_items):
            if own_kernel and not layout['feasible']:
                # Final vehicle downsizing can use the historical block kernel.
                fallback=subprocess.run([str(ROOT/'bin/packing_witness')],input=fixture+'\n',capture_output=True,text=True,check=True,timeout=300)
                layout=json.loads(fallback.stdout)
            if not layout['feasible']:raise ValueError('packing_not_certified')
            route['rectangles']=layout['placements']
            if own_kernel:
                # Decoder dimensions are float32. Check its coordinates with
                # the original nominal item sizes; do not change coordinates.
                remaining=list(items)
                for rectangle in route['rectangles']:
                    for i,(l,w) in enumerate(remaining):
                        if abs(rectangle[2]-w)<2e-6 and abs(rectangle[3]-l)<2e-6:
                            rectangle[2:]=[w,l];remaining.pop(i);break
                        if abs(rectangle[2]-l)<2e-6 and abs(rectangle[3]-w)<2e-6:
                            rectangle[2:]=[l,w];remaining.pop(i);break
                    else:raise ValueError('native witness dimensions mismatch')
    checked=verify_rectangles(result,contract)
    checked['certificate_source']='recorded_native_layout' if not missing else 'post_run_fixed_route_geometry_certificate'
    return result,checked


def own(event,orders,distances):
    raw={row[0]:row for row in rows(orders)}
    fixed,dm=load_contract(orders,distances)
    # Fixed chunks may occur on different routes; match by original ID and
    # quantity, never split a fixed chunk during verification.
    indices=collections.defaultdict(list)
    index=0
    for key,row in raw.items():
        remaining=int(row[5])
        while remaining:
            c=fixed[index];indices[key].append(index);remaining-=c['quantity'];index+=1
    if event['format']=='decoder_detail':
        routes=[]
        pattern=re.compile(r'^route=\d+ vehicle=(\S+) orders=(\d+) wt=\d+% area=\d+% \[(.*)\]$')
        for line in event['detail'].splitlines():
            m=pattern.match(line.strip())
            if not m:raise ValueError('unparseable decoder route detail')
            pairs=re.findall(r'(E\d+)x(\d+)',m[3])
            if len(pairs)!=int(m[2]):raise ValueError('decoder route order count mismatch')
            items=collections.OrderedDict()
            for key,quantity in pairs:items[key]=items.get(key,0)+int(quantity)
            routes.append(dict(vehicle=m[1],items=items))
    else:
        routes=event['solution']['selected_routes']
    normalized=[];rate_names={'7.6':0,'9.6':1,'12.5':2,'16.5':3}
    covered=collections.Counter();total=0.0
    for route in routes:
        vi=rate_names[str(route['vehicle'])]
        items=route['items'];sequence=list(items)
        packing_sequence=sequence
        if route.get('packing_order'):
            packing_items=collections.Counter()
            for key,quantity in route['packing_order']:packing_items[key]+=int(quantity)
            if dict(packing_items)!=dict(items):raise ValueError('packing manifest differs from route items')
            packing_sequence=list(dict.fromkeys(key for key,_ in route['packing_order']))
        remaining=sequence[:];ordered=[];previous=next(iter(raw.values()))[2]
        distance=0.0
        # This is the decoder's specified nearest-neighbour route order, with
        # its existing insertion-order tie convention. No optimization added.
        while remaining:
            j=min(range(len(remaining)),key=lambda j:0 if previous==raw[remaining[j]][3] else dm[previous,raw[remaining[j]][3]])
            key=remaining.pop(j);dest=raw[key][3]
            distance+=0 if previous==dest else dm[previous,dest];previous=dest;ordered.append(key)
        assigned=[];per_key={}
        for key in ordered:
            quantity=int(items[key]);covered[key]+=quantity
            per_key[key]=[]
            while quantity:
                matches=[i for i in indices[key] if fixed[i]['quantity']<=quantity]
                if not matches:raise ValueError('route quantities do not preserve fixed order chunks')
                i=max(matches,key=lambda i:fixed[i]['quantity']);indices[key].remove(i)
                assigned.append(i);quantity-=fixed[i]['quantity']
                per_key[key].append(i)
        if len(assigned)>4:raise ValueError('more than four fixed orders on a route')
        cost=VEHICLES[vi][1]*distance+500*(len(assigned)-1)
        total+=cost;normalized.append(dict(vehicle_index=vi,customers=assigned,
                                          packing_customers=[i for key in packing_sequence for i in per_key[key]]))
    if dict(covered)!={k:int(r[5]) for k,r in raw.items()}:raise ValueError('pallet coverage mismatch')
    if abs(total-event['cost'])>.1:raise ValueError(f'own objective mismatch: {total} vs {event["cost"]}')
    normalized_event=dict(event='incumbent',customers=len(fixed),cost=total,routes=normalized,
                          producer_cost=event['cost'],phase=event.get('phase'))
    result,check=external(normalized_event,orders,distances,own_kernel=True)
    check['producer_cost_delta']=total-event['cost']
    check['numeric_tolerance']=.1
    return result,check


def verify_event(event,orders,distances):
    return own(event,orders,distances) if event.get('format') in ('decoder_detail','route_pool') else external(event,orders,distances)
