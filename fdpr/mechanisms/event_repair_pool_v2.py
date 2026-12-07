"""Exact cover of <=12 fixed orders near actual FD upgrade events.

Exactness is only over the recognized feasible subsets of this local group;
heuristic packing failures are not proofs. A complete improving primal cover
is supplied alongside all recognized columns, avoiding reliance on global MIP
to rediscover a local improvement. Original incumbent membership is retained
unless the complete replacement has strictly lower true cost.
"""
import functools
import itertools
import json
import math
import random
import time

from event_pool import initialize
from run_ms_hrpr import read_solution, read_distances

STATE = {}


class DeadlineReached(Exception):
    pass


def minimum_cover(ids, feasible, incumbent, deadline):
    """Subset DP independently anchored on the first uncovered order."""
    index = {i: n for n, i in enumerate(ids)}
    choices = [[] for _ in ids]
    for route in feasible:
        mask = sum(1 << index[f.order_id] for f in route.items)
        for f in route.items:
            choices[index[f.order_id]].append((mask, route))
    for options in choices:
        options.sort(key=lambda x: (x[1].cost/len(x[1].items), x[0]))
    visits = 0
    @functools.lru_cache(None)
    def solve(mask):
        nonlocal visits
        visits += 1
        if visits % 64 == 1 and time.perf_counter() >= deadline:
            raise DeadlineReached()
        if not mask:
            return 0.0, ()
        first = (mask & -mask).bit_length()-1
        best = float('inf'), ()
        for route_mask, route in choices[first]:
            if route_mask & mask != route_mask:
                continue
            c, tail = solve(mask ^ route_mask)
            if route.cost+c < best[0]:
                best = route.cost+c, (route,)+tail
        return best
    try:
        cost, cover = solve((1 << len(ids))-1)
    except DeadlineReached:
        return math.fsum(r.cost for r in incumbent), list(incumbent), False, visits
    if not cover:
        raise ValueError('Local exact cover lost the incumbent')
    return cost, list(cover), True, visits


def serialized(route):
    return dict(items={f.order_id:f.quantity for f in route.items}, cost=route.cost,
                distance=route.distance, vehicle=route.vehicle,
                packing_order=route.packing_order, skyline_attempts=route.skyline_attempts)


def run_repair_round(*, solution, output, orders, distance, route_dll, deadline,
                     max_groups, seed, group_size=2, random_groups=True,
                     order_limit=4, strategy='event_repair', base_pool=None):
    started = time.perf_counter()
    key = str(orders)
    if key not in STATE:
        st = initialize(orders, distance, route_dll, base_pool, output, deadline, order_limit)
        st['distances'] = read_distances(distance)
        STATE[key] = st
    st = STATE[key]
    cache, fragments, attr = st['cache'], st['fragments'], st['attr']
    calls_before, hits_before = cache.calls, cache.cache_hits
    routes, reported = read_solution(solution)
    working = [cache.evaluate(r) for r in routes]
    if any(r is None for r in working):
        raise ValueError('Incumbent route not recognized')
    initial_cost = math.fsum(r.cost for r in working)
    rng = random.Random(seed)
    events = list(st['upgrades']); rng.shuffle(events)
    gains, groups, traces = [], 0, []
    for history_index, position in events[:max_groups]:
        if time.perf_counter() >= deadline-0.4:
            break
        event = st['histories'][history_index][position]
        seed_id = rng.choice(list(fragments)) if strategy == 'random_repair' else event['order']
        singleton = cache.evaluate((fragments[seed_id],))
        if singleton is None or singleton.vehicle >= event['new_vehicle']-1e-5:
            continue
        owner = next(i for i, r in enumerate(working) if any(f.order_id == seed_id for f in r.items))
        city = attr[seed_id]['destination']
        def proximity(j):
            return min(0.0 if city == attr[f.order_id]['destination'] else
                       st['distances'][city, attr[f.order_id]['destination']]
                       for f in working[j].items)
        # Randomize distance ties before selecting a nearby exchange partner.
        peers = [j for j in range(len(working)) if j != owner]
        rng.shuffle(peers)
        peers.sort(key=proximity)
        if not peers:
            continue
        flexible = [j for j in peers if len(working[j].items) >= 2]
        first_pool = flexible if flexible else peers
        first = rng.choice(first_pool[:8])
        selected = [owner, first]
        # A singleton receiver must at least fit jointly with one order from
        # the two active routes under cheap area/weight estimates. This only
        # schedules groups; it is not a packing infeasibility certificate.
        movable = [f for k in selected for f in working[k].items]
        def useful_receiver(j):
            if len(working[j].items) >= 2:
                return True
            g = working[j].items[0]
            return any(
                attr[g.order_id]['area_per_pallet']*g.quantity +
                attr[f.order_id]['area_per_pallet']*f.quantity <= 40.25+1e-7 and
                attr[g.order_id]['weight_per_pallet']*g.quantity +
                attr[f.order_id]['weight_per_pallet']*f.quantity <= 27000+1e-5
                for f in movable)
        receivers = [j for j in peers if j != first and useful_receiver(j)]
        if receivers:
            # Alternate a nearby repair receiver and a global diverse one.
            selected.append(rng.choice(receivers[:8] if groups % 2 == 0 else receivers))
        original = [working[j] for j in selected]
        ids = sorted(f.order_id for r in original for f in r.items)
        if len(ids) > 12 or len(ids) != len(set(ids)):
            raise ValueError('Local group exceeds 12 fixed orders or has duplicate coverage')
        groups += 1
        result = local_cover(st, ids, original, deadline, order_limit)
        if result is None:
            break
        cost, cover, dp_completed, states, feasible_count, cover_cache_hit = result
        before = math.fsum(r.cost for r in original)
        gain = before-cost
        if dp_completed and gain > 0.01:
            working = [r for j, r in enumerate(working) if j not in selected]+cover
            gains.append(gain)
        traces.append(dict(history=history_index, upgrade_position=position,
                           actual_trigger=event['order'], seed_order=seed_id,
                           old_vehicle=event['old_vehicle'], new_vehicle=event['new_vehicle'],
                           group_orders=ids, recognized_subsets=feasible_count, local_cover_cache_hit=cover_cache_hit,
                           exact_cover_completed=dp_completed, dp_states=states,
                           gain=gain, accepted=dp_completed and gain > .01,
                           before=[serialized(r) for r in original], after=[serialized(r) for r in cover]))
    candidates = []
    for sig, route in cache.cache.items():
        if route is None or not route.items or st['emitted'].get(sig, float('inf')) <= route.cost+1e-9:
            continue
        candidates.append(serialized(route)); st['emitted'][sig] = route.cost
    stats = dict(method=strategy, reported_source_cost=reported, audited_source_cost=initial_cost,
                 source_route_count=len(routes), groups_available=len(events),
                 groups_evaluated=max(groups, int(bool(candidates))), improving_group_count=len(gains),
                 best_group_gain=max(gains, default=0), direct_gain=sum(gains),
                 route_eval_calls=cache.calls-calls_before, route_eval_cache_hits=cache.cache_hits-hits_before,
                 skyline_attempts=cache.skyline_attempts, candidate_routes=candidates,
                 elapsed_seconds=time.perf_counter()-started)
    if gains:
        primal = output.with_suffix('.primal.json')
        primal.write_text(json.dumps(dict(selected_cost=math.fsum(r.cost for r in working), selected_routes=[
            dict(source=str(output.stem), source_route=i, vehicle=f'{float(r.vehicle):g}',
                 items={f.order_id:f.quantity for f in r.items}, route_cost=r.cost,
                 route_distance=r.distance, packing_order=r.packing_order) for i, r in enumerate(working)])))
        stats['primal_solution'] = str(primal)
    output.write_text(json.dumps(stats))
    output.with_suffix('.explanations.json').write_text(json.dumps(traces))
    return stats


def local_cover(state, ids, incumbent, deadline, order_limit):
    """Memoize complete local covers, whose objective depends only on the union.

    The underlying route cache never re-evaluates an identical subset in this
    process, so a completely enumerated union has a stable recognized pool.
    Incomplete enumeration or timed-out DP is never memoized.
    """
    memo = state.setdefault('complete_local_covers', {})
    key = tuple(ids)
    if key in memo:
        cost, cover, count = memo[key]
        return cost, list(cover), True, 0, count, True
    feasible = []
    for n in range(1, min(order_limit, len(ids))+1):
        for subset in itertools.combinations(ids, n):
            if time.perf_counter() >= deadline-0.4:
                return None
            route = state['cache'].evaluate(tuple(state['fragments'][i] for i in subset))
            if route is not None:
                feasible.append(route)
    cost, cover, complete, states = minimum_cover(ids, feasible, incumbent, deadline-0.2)
    if complete:
        memo[key] = cost, tuple(cover), len(feasible)
    return cost, cover, complete, states, len(feasible), False
