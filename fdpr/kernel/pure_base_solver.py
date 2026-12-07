"""Base pool adapter to the shared accelerated fixed-order MIP."""
import os,sys,types
from pathlib import Path
from types import SimpleNamespace
from accelerated_mip import sparse_fixed_matrix,DIAGNOSTICS
from shared_generic_adapter import solve
os.environ['FDPR_POOL_KIND']='base'
HERE=Path(__file__).resolve().parent;MS=HERE.parent/'native';SEG=MS/'own/segmented_sequence_search'
sys.path[:0]=[str(MS),str(SEG)]
if os.environ.get('OPTIMIZATION_CLOCK'):
    from budget_clock import BudgetClock,instrument_events
    instrument_events(BudgetClock(os.environ['OPTIMIZATION_CLOCK']))
source=(SEG/'route_pool_milp.py').read_text()
from budget_clock import excluded_verification
begin=source.index('        source_coverage = defaultdict(int)');end=source.index('        pool.extend(source_routes)',begin)
block=source[begin:end];source=source[:begin]+"        with excluded_verification('base_source_metadata_verification'):\n"+''.join('    '+line+'\n' for line in block.splitlines())+source[end:]
begin=source.index('    selected_coverage = matrix[:, selected_indices].sum(axis=1)');end=source.index('    selected_cost = math.fsum',begin)
block=source[begin:end];source=source[:begin]+"    with excluded_verification('base_result_coverage_verification'):\n"+''.join('    '+line+'\n' for line in block.splitlines())+source[end:]

old='    started = time.perf_counter()\n    result = milp('
new="""    best_source = min(source_audits, key=lambda audit: audit['computed_cost'])
    mip_start = np.array([float(route.source_name == Path(best_source['source']).stem) for route in pool])
    started = time.perf_counter()
    def publish_candidate(x):
        eq_events.emit(dict(event='incumbent',format='route_pool',cost=float(costs@x),phase='accelerated_base_mip',
            solution=dict(orders=str(args.orders),distance=str(args.distance),selected_cost=float(costs@x),selected_routes=[asdict(pool[i]) for i in np.flatnonzero(x>.5)])))
    result = accelerated("""
assert source.count(old)==1;source=source.replace(old,new)
source=source.replace('        c=costs,','        c=costs, mip_start=mip_start, on_incumbent=publish_candidate,',1)
source=source.replace('        "elapsed_seconds": elapsed,','        "elapsed_seconds": elapsed,\n        "actual_solver_limit": DIAGNOSTICS["actual_solver_limit"],\n        "accelerated_mip": dict(DIAGNOSTICS),',1)
def accelerated(*,c,mip_start,on_incumbent,integrality,bounds,constraints,options):
    r=solve(costs=c,matrix=constraints.A,requirements=constraints.lb,time_limit=options['time_limit'],mip_gap=options['mip_rel_gap'],mip_start=mip_start,on_incumbent=on_incumbent)
    return SimpleNamespace(x=r['x'],status=r['status'],success=r['success'],message=r['message'],fun=float(c@r['x']),mip_gap=r['mip_gap'],mip_node_count=r['mip_node_count'])
module=types.ModuleType('accelerated_base_rmp');module.__file__=str(SEG/'route_pool_milp.py');module.accelerated=accelerated;module.DIAGNOSTICS=DIAGNOSTICS;module.excluded_verification=excluded_verification
sys.modules[module.__name__]=module;exec(compile(source,module.__file__,'exec'),module.__dict__)
module.fixed_cover.matrix_for=sparse_fixed_matrix
if __name__=='__main__':module.main()
