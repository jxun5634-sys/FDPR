"""Admit all routes in the three cheapest distinct complete local partitions.

The original routes are always retained. Partial enumeration or incomplete
ranking contributes only the original routes. Cache entries never imply pool
admission. The cheapest partition alone remains the local primal candidate.
"""
import functools
import heapq
import json
import math
import time

import random_anchor_generator as baseline
import uncapped_random_generator as uncapped
from run_selected_route_stage import replaced


def ranked_covers(ids, feasible, incumbent, deadline, limit=3):
    """K-best subset DP with a canonical first-uncovered-order pivot."""
    index = {i: n for n, i in enumerate(ids)}
    choices = [[] for _ in ids]
    seen = set()
    for route in feasible:
        mask = sum(1 << index[f.order_id] for f in route.items)
        if mask in seen:
            raise ValueError('Expected one cheapest evaluated route per order subset')
        seen.add(mask)
        for f in route.items:
            choices[index[f.order_id]].append((mask, route))
    for options in choices:
        # Preserve the existing DP's traversal and tie order.
        options.sort(key=lambda x: (x[1].cost/len(x[1].items), x[0]))
    visits = 0

    class DeadlineReached(Exception):
        pass

    @functools.lru_cache(None)
    def solve(mask):
        nonlocal visits
        visits += 1
        if visits % 64 == 1 and time.perf_counter() >= deadline:
            raise DeadlineReached()
        if not mask:
            return ((0.0, ()),)
        first = (mask & -mask).bit_length()-1
        candidates = []
        for route_mask, route in choices[first]:
            if route_mask & mask != route_mask:
                continue
            for cost, tail in solve(mask ^ route_mask):
                candidates.append((route.cost+cost, (route,)+tail))
        # Each partition has exactly one pivot-ordered representation, so
        # different vehicle ordering or path-list permutations are not ranks.
        return tuple(heapq.nsmallest(limit, candidates, key=lambda x: x[0]))

    try:
        ranked = list(solve((1 << len(ids))-1))
        if not ranked:
            raise ValueError('Local cover lost the incumbent')
        return ranked, True, visits
    except DeadlineReached:
        return [(math.fsum(r.cost for r in incumbent), tuple(incumbent))], False, visits
    finally:
        solve.cache_clear()


def retain_top3(state, incumbent, ranked, complete):
    admitted = {r.items: r for r in incumbent}
    if complete:
        for _, cover in ranked:
            admitted.update((r.items, r) for r in cover)
    state['_admission_current'].update(admitted)
    record = dict(ranking_complete=complete,
        ranked_partition_count=len(ranked) if complete else 0,
        ranked_costs=[cost for cost, _ in ranked] if complete else [],
        ranked_patterns=[[[[f.order_id, f.quantity] for f in route.items]
            for route in cover] for _, cover in ranked] if complete else [],
        original_pattern_count=len(incumbent), retained_unique_count=len(admitted))
    state['_admission_records'].append(record)
    state['_last_admission'] = record


def top3_source():
    source = uncapped.uncapped_source()
    source = replaced(source, '    rng = random.Random(seed)',
        '    rng = random.Random(seed)\n'
        '    st["_admission_current"] = {}\n'
        '    st["_admission_records"] = []\n'
        '    st.setdefault("_top3_complete_covers", {})')
    source = replaced(source, '    for sig, route in cache.cache.items():',
        '    for sig, route in st["_admission_current"].items():')
    source = replaced(source, '        return cost, list(cover), True, 0, count, True',
        '        retain_top3(state, incumbent, state["_top3_complete_covers"][key], True)\n'
        '        return cost, list(cover), True, 0, count, True')
    source = replaced(source, '                return None',
        '                retain_top3(state, incumbent, [], False)\n'
        '                return None')
    source = replaced(source,
        '    cost, cover, complete, states = minimum_cover(ids, feasible, incumbent, deadline-0.2)',
        '    ranked, complete, states = ranked_covers(ids, feasible, incumbent, deadline-0.2)\n'
        '    cost, cover = ranked[0]\n'
        '    cover = list(cover)\n'
        '    retain_top3(state, incumbent, ranked, complete)')
    source = replaced(source, '        memo[key] = cost, tuple(cover), len(feasible)',
        '        memo[key] = cost, tuple(cover), len(feasible)\n'
        '        state["_top3_complete_covers"][key] = ranked')
    source = replaced(source, '                           before=[serialized(r) for r in original],',
        '                           admission=st["_last_admission"],\n'
        '                           before=[serialized(r) for r in original],')
    source = replaced(source, "    stats['group_sampling_policy'] = 'all_current_routes'",
        "    stats['group_sampling_policy'] = 'all_current_routes'\n"
        "    stats['pool_admission_policy'] = 'top3_distinct_complete_partitions'\n"
        "    stats['partition_limit_per_group'] = 3\n"
        "    stats['admission_groups_including_partial'] = len(st['_admission_records'])\n"
        "    stats['retained_unique_this_round_before_emitted_dedup'] = len(st['_admission_current'])\n"
        "    stats['completed_rankings'] = sum(x['ranking_complete'] for x in st['_admission_records'])")
    return source


def build_generator(k=8, third_policy='near'):
    original = baseline.random_source
    baseline.random_source = top3_source
    try:
        generator = baseline.build_generator(k=k, third_policy=third_policy)
    finally:
        baseline.random_source = original
    generator.__globals__.update(ranked_covers=ranked_covers, retain_top3=retain_top3)

    def run_round(**kwargs):
        stats = generator(**kwargs)
        stats['event_limit'] = None
        stats['event_records_considered'] = stats['groups_available']
        kwargs['output'].write_text(json.dumps(stats))
        return stats

    return run_round
