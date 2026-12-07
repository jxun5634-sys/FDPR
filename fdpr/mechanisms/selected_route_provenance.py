"""Lazy replay of decoder origins of currently selected route patterns.

Only exact final fixed-order signatures are eligible. Locally generated patterns
without an original decoder route have no decoder history and are not seeded.
"""
import json
import os
import re
import time
from pathlib import Path

from event_pool import PocContext, ROOT, CachedRouteEvaluator, RouteEvaluator, Fragment, read_order_attributes


def signature(items):
    return tuple(sorted((str(i), int(q)) for i, q in items.items()))


def route_signature(route):
    return tuple(sorted((f.order_id, f.quantity) for f in route.items))


def initialize(orders, distance, route_dll, base_pool, output, deadline, order_limit):
    attr = read_order_attributes(orders)
    base = json.loads(Path(base_pool).read_text())
    paths = {Path(p).stem: Path(p) for p in base['result_files']}
    origins, patterns = {}, {}
    for source, path in paths.items():
        for line in path.with_suffix('.txt').read_text(encoding='gbk').splitlines():
            match = re.fullmatch(r'route=(\d+) vehicle=([^ ]+) orders=(\d+) wt=(\d+)% area=(\d+)% \[(.*)\]', line)
            if not match:
                continue
            items = {}
            for oid, quantity in re.findall(r'([A-Za-z0-9_][A-Za-z0-9_.:-]*)x(\d+)', match[6]):
                items[oid] = items.get(oid, 0) + int(quantity)
            key = source, int(match[1])
            sig = signature(items)
            origins[key] = sig
            patterns.setdefault(sig, []).append(key)
    preferred = {}
    for route in base['selected_routes']:
        key = route['source_name'], int(route['source_route'])
        sig = signature(route['items'])
        if origins.get(key) != sig:
            raise ValueError('Initial MIP route origin/signature mismatch')
        preferred[sig] = key
    trace_root = output.parent / 'selected_route_events'
    trace_root.mkdir(exist_ok=False)
    return dict(attr=attr, cache=CachedRouteEvaluator(RouteEvaluator(route_dll, distance, orders,
                max_orders_per_vehicle=order_limit)),
                fragments={i: Fragment(i, a['quantity']) for i, a in attr.items()},
                histories=[], upgrades=[], emitted={}, paths=paths, origins=origins,
                patterns=patterns, preferred=preferred, replayed={}, replay_audits=[],
                distance=distance, orders=orders, trace_root=trace_root, refreshes=[])


def replay(state, source):
    context = PocContext(ROOT.parent/'native/bin/decoder_trace.so', state['distance'], state['orders'])
    context.set_diagnostics(True)
    context.set_dynamic_retype(True)
    path = state['paths'][source]
    trace = state['trace_root']/(source+'.jsonl')
    prior = os.environ.get('FDPR_MECHANISM_TRACE')
    os.environ['FDPR_MECHANISM_TRACE'] = str(trace)
    started = time.perf_counter()
    try:
        permutation = json.loads(path.read_text())['best_permutation']
        cost = context.evaluate(permutation)
        events = [json.loads(line) for line in trace.read_text().splitlines()]
    finally:
        context.close()
        if prior is None:
            os.environ.pop('FDPR_MECHANISM_TRACE', None)
        else:
            os.environ['FDPR_MECHANISM_TRACE'] = prior
    if len(events) != len(state['fragments']) or {e['order'] for e in events} != set(state['fragments']):
        raise ValueError('Replay does not cover every fixed order once')
    last = {}
    for pos, event in enumerate(events):
        if event['position'] != pos or event['quantity'] != state['attr'][event['order']]['quantity']:
            raise ValueError('Replay position/quantity mismatch')
        rid = int(event['route_index'])
        if signature(event['before']) != last.get(rid, ()):
            raise ValueError('Route growth chain is discontinuous')
        after = dict(event['before'])
        if event['order'] in after:
            raise ValueError('Repeated fixed order in growth chain')
        after[event['order']] = event['quantity']
        if signature(after) != signature(event['after']):
            raise ValueError('Growth event changed other fixed orders')
        last[rid] = signature(event['after'])
    expected = {rid: sig for (name, rid), sig in state['origins'].items() if name == source}
    if last != expected:
        raise ValueError('Replay final routes disagree with validated source routes')
    history = len(state['histories'])
    state['histories'].append(events)
    state['replayed'][source] = history
    state['replay_audits'].append(dict(source=source, event_count=len(events), route_count=len(last),
        final_routes_match=True, fixed_quantities_match=True, replay_cost=cost,
        seconds=time.perf_counter()-started))


def refresh(state, working, solution, deadline):
    payload = json.loads(Path(solution).read_text())
    explicit = {}
    for route in payload.get('selected_routes', []):
        name = route.get('source_name', route.get('source'))
        if name in state['paths']:
            key = name, int(route['source_route'])
            sig = signature(route['items'])
            if state['origins'].get(key) != sig:
                raise ValueError('Current MIP origin does not match its route')
            explicit[sig] = key
    selected = []
    for route in working:
        sig = route_signature(route)
        options = state['patterns'].get(sig)
        if not options:
            continue
        # Preserve named MIP provenance; unchanged primal routes recover their
        # known origin by exact signature. Equivalent patterns use one origin.
        key = explicit.get(sig, state['preferred'].get(sig, options[0]))
        state['preferred'][sig] = key
        selected.append(key)
    for source in sorted({name for name, _ in selected}):
        if source not in state['replayed']:
            if time.perf_counter() >= deadline - .5:
                break
            replay(state, source)
    upgrades = []
    for source, rid in selected:
        if source not in state['replayed']:
            continue
        history = state['replayed'][source]
        for position, event in enumerate(state['histories'][history]):
            if int(event['route_index']) == rid and event['kind'] == 'retype' and event['new_vehicle'] > event['old_vehicle']+1e-5:
                event['_final_signature'] = state['origins'][source, rid]
                upgrades.append((history, position))
                state['cache'].evaluate(tuple(state['fragments'][i] for i in event['before']))
    state['upgrades'] = upgrades
    state['refreshes'].append(dict(current_routes=len(working), origin_matched_routes=len(selected),
        no_decoder_origin_routes=len(working)-len(selected), eligible_upgrade_events=len(upgrades),
        source_names=sorted({name for name, _ in selected}), replayed_sources=len(state['replayed'])))
    (state['trace_root']/'AUDIT.json').write_text(json.dumps(dict(
        replay_audits=state['replay_audits'], refreshes=state['refreshes']), indent=2))
