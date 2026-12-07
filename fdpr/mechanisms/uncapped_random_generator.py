"""Pure-random current-route anchors with no per-round G cap.

The source route records are still shuffled once per round. Every route is
eligible, and evaluation stops only at the inherited wall-clock deadline.
Candidate admission, local cover, direct primal updates and master calls are
identical to random_anchor_generator.py.
"""
import json
import random_anchor_generator as baseline
from run_selected_route_stage import replaced


BASE_SOURCE = baseline.random_source


def uncapped_source():
    source = BASE_SOURCE()
    source = replaced(source,
        "    for history_index, position, event in events[:max_groups]:",
        "    for history_index, position, event in events:")
    source = replaced(source,
        "    if gains:\n        primal = output.with_suffix('.primal.json')",
        "    stats['group_sampling_policy'] = 'all_current_routes'\n"
        "    if gains:\n        primal = output.with_suffix('.primal.json')")
    return source


def build_generator(k=8, third_policy="near"):
    original = baseline.random_source
    baseline.random_source = uncapped_source
    try:
        run_round = baseline.build_generator(k=k, third_policy=third_policy)
    finally:
        baseline.random_source = original
    def uncapped_round(**kwargs):
        stats = run_round(**kwargs)
        stats['event_limit'] = None
        stats['event_records_considered'] = stats['groups_available']
        kwargs['output'].write_text(json.dumps(stats))
        return stats
    return uncapped_round
