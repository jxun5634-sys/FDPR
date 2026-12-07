"""Accumulated pool adapter; the same accelerated kernel as base RMP."""
import os,sys,importlib.util,json
from pathlib import Path
from accelerated_mip import sparse_fixed_matrix,DIAGNOSTICS
from shared_generic_adapter import solve
os.environ['FDPR_POOL_KIND']='cumulative'
HERE=Path(__file__).resolve().parent;MS=HERE.parent/'native'
sys.path.insert(0,str(MS))
import types
source_path=MS/'own/route_neighborhood_search/expanded_route_pool_milp.py';source=source_path.read_text()
from budget_clock import excluded_verification
begin=source.index('    coverage = matrix[:, selected_indices].sum(axis=1)');end=source.index('    selected_cost = math.fsum',begin)
block=source[begin:end];source=source[:begin]+"    with excluded_verification('accumulated_result_coverage_verification'):\n"+''.join('    '+line+'\n' for line in block.splitlines())+source[end:]
needle='    started = time.perf_counter()'
new="""    def publish_candidate(x):
        import eq_events
        eq_events.emit(dict(event='incumbent',format='route_pool',cost=float(costs@x),phase='accelerated_accumulated_mip',
            solution=dict(orders=str(args.orders),distance=str(args.distance),selected_cost=float(costs@x),selected_routes=[asdict(columns[i]) for i in np.flatnonzero(x>.5)])))
    started = time.perf_counter()"""
assert source.count(needle)==1;source=source.replace(needle,new)
source=source.replace('            mip_start=mip_start,','            mip_start=mip_start, on_incumbent=publish_candidate,',1)
module=types.ModuleType('accelerated_expanded_rmp');module.__file__=str(source_path);module.excluded_verification=excluded_verification;sys.modules[module.__name__]=module;exec(compile(source,str(source_path),'exec'),module.__dict__)
if os.environ.get('OPTIMIZATION_CLOCK'):
    from budget_clock import BudgetClock,instrument_events
    instrument_events(BudgetClock(os.environ['OPTIMIZATION_CLOCK']))
module.fixed_cover.matrix_for=sparse_fixed_matrix;module.solve_with_highspy=solve
if __name__=='__main__':
    if '--solver' in sys.argv:sys.argv[sys.argv.index('--solver')+1]='highspy'
    else:sys.argv.extend(['--solver','highspy'])
    module.main()
    output=Path(sys.argv[sys.argv.index('--output')+1]);data=json.loads(output.read_text());data['accelerated_mip']=dict(DIAGNOSTICS);output.write_text(json.dumps(data,ensure_ascii=False,indent=2))
