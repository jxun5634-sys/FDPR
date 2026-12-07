"""Frozen TOP3 repair with only the peer-selection block changed."""
import hashlib
import json
import types
from pathlib import Path

import top3_generator as frozen
import selected_route_provenance as provenance

POLICY = 'uniform_two_from_nearest8_no_order_priority_no_receiver_filter'


def choose_peers(rng, peers, k=8):
    return rng.sample(peers[:k], min(2, len(peers[:k])))


def build_generator(k=8, third_policy='near'):
    assert k == 8 and third_policy == 'near'
    source = frozen.top3_source()
    begin = source.index('        flexible = [j for j in peers if len(working[j].items) >= 2]')
    end = source.index('        original = [working[j] for j in selected]', begin)
    removed = source[begin:end]
    assert 'useful_receiver' in removed and 'selected.append(rng.choice(receivers' in removed
    replacement = '''        neighbor_pool = peers[:NEIGHBOR_K]
        chosen_peers = choose_peers(rng, peers, NEIGHBOR_K)
        selected = [owner] + chosen_peers
'''
    source = source[:begin] + replacement + source[end:]
    source = source.replace(
        '        traces.append(dict(history=history_index, upgrade_position=position,',
        '        traces.append(dict(history=history_index, upgrade_position=position,\n'
        '                           selection_policy=SELECTION_POLICY,\n'
        '                           neighbor_pool_indices=list(neighbor_pool),\n'
        '                           selected_peer_indices=list(chosen_peers),\n'
        '                           neighbor_pool_order_counts=[len(working_before_selection[j].items) for j in neighbor_pool],\n'
        '                           selected_peer_order_counts=[len(working_before_selection[j].items) for j in chosen_peers],')
    source = source.replace('        neighbor_pool = peers[:NEIGHBOR_K]',
                            '        working_before_selection = list(working)\n        neighbor_pool = peers[:NEIGHBOR_K]')
    assert 'useful_receiver' not in source and 'flexible = ' not in source
    module = types.ModuleType('random_near2_top3_repair')
    module.__file__ = str(Path(provenance.__file__).with_name('event_repair_pool_v2.py'))
    exec(compile(source, module.__file__, 'exec'), module.__dict__)
    module.initialize = provenance.initialize
    module.route_signature = provenance.route_signature
    module.refresh = provenance.refresh
    module.ranked_covers = frozen.ranked_covers
    module.retain_top3 = frozen.retain_top3
    module.choose_peers = choose_peers
    module.NEIGHBOR_K = 8
    module.SELECTION_POLICY = POLICY

    def run_round(**kwargs):
        kwargs['group_size'] = 3
        stats = module.run_repair_round(**kwargs)
        stats.update(event_limit=None, event_records_considered=stats['groups_available'],
                     neighbor_k=8, third_policy='random_near2', peer_selection_policy=POLICY,
                     second_route_order_priority=False, third_receiver_filter=False)
        kwargs['output'].write_text(json.dumps(stats))
        return stats

    run_round.generated_source_sha256 = hashlib.sha256(source.encode()).hexdigest()
    run_round.changed_block_sha256 = hashlib.sha256(removed.encode()).hexdigest()
    return run_round


def preflight():
    import random
    g = build_generator()
    for size in range(1, 20):
        peers = list(range(size))
        for seed in range(32):
            selected = choose_peers(random.Random(seed), peers)
            assert len(selected) == min(2, size) and len(set(selected)) == len(selected)
            assert set(selected) <= set(peers[:8])
    return {'policy': POLICY, 'compiled': True, 'sampling_checks': 608,
            'generated_source_sha256': g.generated_source_sha256,
            'removed_selection_block_sha256': g.changed_block_sha256}
