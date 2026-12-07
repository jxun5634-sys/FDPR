"""Actual FD upgrade events seed independent, bounded shadow routes.

Replay and preprocessing occur inside the caller's timed generation stage.
Caps bound the cheapest recognized vehicle, not a fixed-type packing oracle.
Packing failures remain unknown; all recognized evaluated routes are admitted.
"""
import json
import os
import random
import sys
import time
from pathlib import Path

from run_ms_hrpr import (read_solution, read_order_attributes, RouteEvaluator,
                        CachedRouteEvaluator, run_ejection_round as original_round)
from ejection_chain_search import Fragment

ROOT = Path(__file__).resolve().parent
PACKAGE = ROOT.parent / 'native'
sys.path.insert(0, str(PACKAGE / 'own/poc_parallel_eval'))
from parallel_poceval import PocContext

STATE = {}
TYPES = (7.6, 9.6, 12.5, 16.5)


def initialize(orders, distance, route_dll, base_pool, output, deadline, order_limit):
    attr = read_order_attributes(orders)
    cache = CachedRouteEvaluator(RouteEvaluator(
        route_dll, distance, orders, max_orders_per_vehicle=order_limit))
    fragments = {i: Fragment(i, a['quantity']) for i, a in attr.items()}
    sources = json.loads(Path(base_pool).read_text())['result_files'][:5]
    context = PocContext(PACKAGE / 'bin/decoder_trace.so', distance, orders)
    context.set_diagnostics(True)
    context.set_dynamic_retype(True)
    histories, upgrades, audits = [], [], []
    trace_root = output.parent / 'timed_events'
    trace_root.mkdir(exist_ok=False)
    prior = os.environ.get('FDPR_MECHANISM_TRACE')
    try:
        for number, filename in enumerate(sources):
            if time.perf_counter() >= deadline - 0.5:
                break
            data = json.loads(Path(filename).read_text())
            perm = data['best_permutation']
            trace = trace_root / f'source{number}.jsonl'
            os.environ['FDPR_MECHANISM_TRACE'] = str(trace)
            cost = context.evaluate(perm)
            events = [json.loads(x) for x in trace.read_text().splitlines()]
            if len(events) != len(fragments) or {e['order'] for e in events} != set(fragments):
                raise ValueError('Replay does not cover each fixed order once')
            for position, event in enumerate(events):
                if event['position'] != position or event['quantity'] != attr[event['order']]['quantity']:
                    raise ValueError('Replay position or fixed quantity mismatch')
                for field in ('before', 'after'):
                    if any(q != attr[i]['quantity'] for i, q in event[field].items()):
                        raise ValueError('Nonfixed event prefix')
                if event['kind'] == 'retype' and event['new_vehicle'] > event['old_vehicle'] + 1e-5:
                    upgrades.append((number, position))
                    cache.evaluate(tuple(fragments[i] for i in event['before']))
            histories.append(events)
            audits.append(dict(source=filename, replay_cost=cost, event_count=len(events)))
    finally:
        context.close()
        if prior is None:
            os.environ.pop('FDPR_MECHANISM_TRACE', None)
        else:
            os.environ['FDPR_MECHANISM_TRACE'] = prior
    (trace_root / 'AUDIT.json').write_text(json.dumps(audits, indent=2))
    return dict(attr=attr, cache=cache, fragments=fragments, histories=histories,
                upgrades=upgrades, emitted={}, round=0)


def run_event_round(*, solution, output, orders, distance, route_dll, deadline,
                    max_groups, seed, group_size=2, random_groups=True,
                    order_limit=4, strategy='event_shadow', base_pool=None):
    started = time.perf_counter()
    key = str(orders)
    if key not in STATE:
        STATE[key] = initialize(orders, distance, route_dll, base_pool, output,
                                deadline, order_limit)
    state = STATE[key]
    state['round'] += 1
    cache, fragments = state['cache'], state['fragments']
    before_calls = cache.calls
    before_hits = cache.cache_hits
    rng = random.Random(seed)
    routes, reported = read_solution(solution)
    originals = [cache.evaluate(r) for r in routes]
    if any(r is None for r in originals):
        raise ValueError('Unrecognized incumbent')
    # Cost shares provide a cheap ranking only, never an LP-dual certificate.
    prices = {f.order_id: r.cost / len(r.items) for r in originals for f in r.items}
    events = list(state['upgrades'])
    rng.shuffle(events)
    count, traces = 0, []
    baseline_stats = None
    if strategy == 'prefix_a3' and time.perf_counter() < deadline - 0.5:
        baseline_stats = original_round(
            solution=solution, output=output, orders=orders, distance=distance,
            route_dll=route_dll, deadline=deadline, max_groups=max_groups,
            seed=seed, group_size=group_size, random_groups=random_groups,
            order_limit=order_limit)
        count = baseline_stats['groups_evaluated']
    elif strategy != 'prefix_a3':
        for history_index, actual_position in events[:max_groups]:
            if time.perf_counter() >= deadline - 0.35:
                break
            history = state['histories'][history_index]
            event = history[actual_position]
            position = rng.randrange(len(history)) if strategy == 'random_event_shadow' else actual_position
            seed_id = history[position]['order']
            single = cache.evaluate((fragments[seed_id],))
            count += 1
            if single is None:
                continue
            caps = [v for v in TYPES if single.vehicle <= v + 1e-5 and v < event['new_vehicle'] - 1e-5]
            if strategy == 'event_uncapped':
                caps = [16.5]
            if not caps:
                continue
            cap = caps[(count + state['round']) % len(caps)]
            # Layered beam preserves skip choices at each cardinality.
            beam = {1: [(seed_id,)]}
            generated = 0
            for follow in history[position + 1:position + 25]:
                if time.perf_counter() >= deadline - 0.35:
                    break
                j = follow['order']
                proposals = {n: set(xs) for n, xs in beam.items()}
                for n, partials in beam.items():
                    if n >= order_limit:
                        continue
                    for partial in partials:
                        if time.perf_counter() >= deadline - 0.35:
                            break
                        sig = tuple(sorted((*partial, j)))
                        q = cache.evaluate(tuple(fragments[i] for i in sig))
                        if q is not None:
                            generated += 1
                            if q.vehicle <= cap + 1e-5:
                                proposals.setdefault(n + 1, set()).add(sig)
                def score(sig):
                    route = cache.evaluate(tuple(fragments[i] for i in sig))
                    return route.cost - sum(prices[i] for i in sig), sig
                beam = {n: sorted(xs, key=score)[:8] for n, xs in proposals.items()}
            traces.append(dict(history=history_index, upgrade_position=actual_position,
                               seed_position=position, seed_order=seed_id, cap=cap,
                               old_vehicle=event['old_vehicle'], new_vehicle=event['new_vehicle'],
                               generated_recognized=generated))
    candidates = list(baseline_stats['candidate_routes']) if baseline_stats else []
    for sig, route in cache.cache.items():
        if route is None or not route.items:
            continue
        if state['emitted'].get(sig, float('inf')) <= route.cost + 1e-9:
            continue
        candidates.append(dict(items={f.order_id: f.quantity for f in route.items},
                               cost=route.cost, distance=route.distance, vehicle=route.vehicle,
                               packing_order=route.packing_order, skyline_attempts=route.skyline_attempts))
        state['emitted'][sig] = route.cost
    # A nonempty initialization pool must be passed to the master even on a tiny budget.
    stats = dict(method=strategy, reported_source_cost=reported,
                 audited_source_cost=sum(r.cost for r in originals), source_route_count=len(routes),
                 groups_available=len(events), groups_evaluated=max(count, int(bool(candidates))),
                 improving_group_count=0, best_group_gain=0,
                 route_eval_calls=cache.calls-before_calls,
                 route_eval_cache_hits=cache.cache_hits-before_hits,
                 candidate_routes=candidates, skyline_attempts=cache.skyline_attempts,
                 replay_sources=len(state['histories']), actual_upgrades=len(events),
                 ranking='incumbent cost shares; not dual prices',
                 elapsed_seconds=time.perf_counter()-started)
    if baseline_stats:
        stats['baseline_round'] = {k: v for k, v in baseline_stats.items() if k != 'candidate_routes'}
    output.write_text(json.dumps(stats))
    output.with_suffix('.explanations.json').write_text(json.dumps(traces))
    return stats
