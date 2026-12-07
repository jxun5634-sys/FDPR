"""Controlled G/K and third-route ablations of the adopted provenance repair."""
import types
import json
from pathlib import Path

from run_selected_route_stage import replaced

ROOT = Path(__file__).resolve().parent
POLICIES = ('alternate', 'near', 'global')


def receiver_options(receivers, k, policy, groups):
    if policy not in POLICIES or k <= 0:
        raise ValueError((policy, k))
    near = policy == 'near' or (policy == 'alternate' and groups % 2 == 0)
    return (receivers[:k], 'near') if near else (receivers, 'global')


def source_with_provenance():
    source = (ROOT/'event_repair_pool_v2.py').read_text()
    source = replaced(source, '    rng = random.Random(seed)',
                      '    refresh(st, working, solution, deadline)\n    rng = random.Random(seed)')
    source = replaced(source, "        singleton = cache.evaluate((fragments[seed_id],))",
        "        current_owner = next(r for r in working if any(f.order_id == seed_id for f in r.items))\n"
        "        if route_signature(current_owner) != event['_final_signature']:\n"
        "            continue\n"
        "        singleton = cache.evaluate((fragments[seed_id],))")
    return source


def build_generator(k=8, third_policy='alternate', reference=False):
    if k <= 0 or third_policy not in POLICIES:
        raise ValueError((k, third_policy))
    import selected_route_provenance as provenance
    source = source_with_provenance()
    if not reference:
        source = replaced(source, '        first = rng.choice(first_pool[:8])',
                          '        first = rng.choice(first_pool[:NEIGHBOR_K])')
        source = replaced(source, '        if receivers:\n',
                          "        third_scope = 'none'\n        if receivers:\n")
        source = replaced(source,
            '            selected.append(rng.choice(receivers[:8] if groups % 2 == 0 else receivers))',
            '            options, third_scope = receiver_options(receivers, NEIGHBOR_K, THIRD_POLICY, groups)\n'
            '            selected.append(rng.choice(options))')
        source = replaced(source, '        traces.append(dict(history=history_index, upgrade_position=position,',
            '        traces.append(dict(history=history_index, upgrade_position=position,\n'
            '                           local_group_index=groups, second_eligible_routes=len(first_pool),\n'
            '                           second_sample_size=min(NEIGHBOR_K,len(first_pool)),\n'
            '                           third_eligible_routes=len(receivers), third_sampling_scope=third_scope,')
        source = replaced(source, '                 source_route_count=len(routes), groups_available=len(events),',
            '                 source_route_count=len(routes), groups_available=len(events),\n'
            '                 event_limit=max_groups, event_records_considered=min(max_groups,len(events)),\n'
            '                 neighbor_k=NEIGHBOR_K, third_policy=THIRD_POLICY,')
    module = types.ModuleType('provenance_controlled_generator')
    module.__file__ = str(ROOT/'event_repair_pool_v2.py')
    exec(compile(source, module.__file__, 'exec'), module.__dict__)
    module.initialize = provenance.initialize
    def refresh_and_snapshot(state, working, solution, deadline):
        provenance.refresh(state, working, solution, deadline)
        dest = state['trace_root']/'AUDIT_ATOMIC.json'
        temp = dest.with_suffix('.tmp')
        temp.write_text(json.dumps(dict(replay_audits=state['replay_audits'],
                                        refreshes=state['refreshes']), indent=2))
        temp.replace(dest)
    module.refresh = refresh_and_snapshot
    module.route_signature = provenance.route_signature
    module.receiver_options = receiver_options
    module.NEIGHBOR_K = k
    module.THIRD_POLICY = third_policy
    return module.run_repair_round
