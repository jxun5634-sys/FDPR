"""Pure-random route anchors; retain the frozen hybrid repair machinery."""
import types
from pathlib import Path

import provenance_parametric as base
from run_selected_route_stage import replaced


def random_source():
    source = base.source_with_provenance()
    source = replaced(source, "    events = list(st['upgrades']); rng.shuffle(events)", '''    events = []
    for route in working:
        sig = route_signature(route)
        customer = rng.choice(list(route.items)).order_id
        events.append((-1, -1, dict(order=customer, old_vehicle=0,
                                    new_vehicle=0, _final_signature=sig)))
    rng.shuffle(events)''')
    source = replaced(source, '    for history_index, position in events[:max_groups]:',
                      '    for history_index, position, event in events[:max_groups]:')
    source = replaced(source, "        event = st['histories'][history_index][position]\n", '')
    source = replaced(source, "        if singleton is None or singleton.vehicle >= event['new_vehicle']-1e-5:\n            continue\n", '')
    source = replaced(source, "                           actual_trigger=event['order'], seed_order=seed_id,",
                      '                           anchor_kind="random", anchor_signature=event["_final_signature"],\n'
                      '                           actual_trigger=event["order"], seed_order=seed_id,')
    return source


def build_generator(k=8, third_policy='near'):
    module = types.ModuleType('industrial_random_anchor_builder')
    module.__file__ = base.__file__
    exec(compile(Path(base.__file__).read_text(), base.__file__, 'exec'), module.__dict__)
    module.source_with_provenance = random_source
    return module.build_generator(k=k, third_policy=third_policy)
