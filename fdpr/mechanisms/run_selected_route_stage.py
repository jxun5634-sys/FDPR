"""Run either event policy under the same existing paired-stage driver."""
import functools
import os
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))


def replaced(source, old, new):
    if source.count(old) != 1:
        raise ValueError('Frozen source patch no longer matches: '+old[:80])
    return source.replace(old, new)


def main():
    idx = sys.argv.index('--policy')
    policy = sys.argv[idx+1]
    del sys.argv[idx:idx+2]
    if policy not in ('first5', 'selected_routes'):
        raise ValueError(policy)
    base = Path(sys.argv[sys.argv.index('--base-pool')+1])
    driver = types.ModuleType('stage_driver')
    driver.__file__ = str(ROOT/'paired_primal_driver.py')
    source = (ROOT/'paired_primal_driver.py').read_text()
    source = replaced(source, '    started = time.perf_counter()',
                      '    started = float(os.environ.get("EQ_STARTED", time.perf_counter()))')
    source = replaced(source, '    initial_cost = float(source_payload["selected_cost"])',
                      '    initial_cost = float(source_payload["selected_cost"])\n    publish(source_copy)')
    exec(compile(source, driver.__file__, 'exec'), driver.__dict__)
    import eq_events
    driver.publish = eq_events.pool_solution
    os.environ['PYTHONPATH'] = str(driver.MSHPRP)+os.pathsep+os.environ.get('PYTHONPATH', '')
    if policy == 'first5':
        from event_repair_pool_v2 import run_repair_round
    else:
        import selected_route_provenance as provenance
        module = types.ModuleType('selected_route_repair')
        module.__file__ = str(ROOT/'event_repair_pool_v2.py')
        source = Path(module.__file__).read_text()
        source = replaced(source, '    rng = random.Random(seed)',
                          '    refresh(st, working, solution, deadline)\n    rng = random.Random(seed)')
        source = replaced(source, "        singleton = cache.evaluate((fragments[seed_id],))",
            "        current_owner = next(r for r in working if any(f.order_id == seed_id for f in r.items))\n"
            "        if route_signature(current_owner) != event['_final_signature']:\n"
            "            continue\n"
            "        singleton = cache.evaluate((fragments[seed_id],))")
        exec(compile(source, module.__file__, 'exec'), module.__dict__)
        module.initialize = provenance.initialize
        module.refresh = provenance.refresh
        module.route_signature = provenance.route_signature
        run_repair_round = module.run_repair_round
    def generate(**kwargs):
        stats = run_repair_round(**kwargs, strategy='event_repair', base_pool=base)
        if stats.get('primal_solution'):
            eq_events.pool_solution(Path(stats['primal_solution']))
        return stats
    expand = driver.expand_pool
    def expand_and_publish(**kwargs):
        expand(**kwargs)
        eq_events.pool_solution(kwargs['output'])
    driver.run_ejection_round = generate
    driver.expand_pool = expand_and_publish
    driver.main()


if __name__ == '__main__':
    main()
