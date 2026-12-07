"""One stage-only run, with complete incumbent snapshots for hard-capped audit."""
import json
import os
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent
from run_selected_route_stage import replaced


def pop_option(name, default):
    if name not in sys.argv:
        return default
    idx = sys.argv.index(name)
    value = sys.argv[idx+1]
    del sys.argv[idx:idx+2]
    return value


def main():
    k = int(pop_option('--neighbor-k', '8'))
    policy = pop_option('--third-policy', 'alternate')
    base = Path(sys.argv[sys.argv.index('--base-pool')+1])
    driver = types.ModuleType('parameter_stage_driver')
    driver.__file__ = str(ROOT/'paired_primal_driver.py')
    source = Path(driver.__file__).read_text()
    source = replaced(source, '    started = time.perf_counter()',
                      '    started = float(os.environ.get("EQ_STARTED", time.perf_counter()))')
    source = replaced(source, '    initial_cost = float(source_payload["selected_cost"])',
                      '    initial_cost = float(source_payload["selected_cost"])\n    publish(source_copy)')
    exec(compile(source, driver.__file__, 'exec'), driver.__dict__)
    import eq_events
    from provenance_parametric import build_generator
    generator = build_generator(k=k, third_policy=policy)
    driver.publish = eq_events.pool_solution
    os.environ['PYTHONPATH'] = str(driver.MSHPRP)+os.pathsep+os.environ.get('PYTHONPATH', '')
    def generate(**kwargs):
        stats = generator(**kwargs, strategy='event_repair', base_pool=base)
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
