import os,math
from production_kernel import solve as accelerated_solve
from accelerated_mip import DIAGNOSTICS
from budget_clock import BudgetClock

def solve(**kw):
 seconds=kw['time_limit']
 if os.environ.get('OPTIMIZATION_CLOCK') and os.environ.get('RMP_CALL_START_OPT'):
  clock=BudgetClock(os.environ['OPTIMIZATION_CLOCK']);spent=clock.elapsed()-float(os.environ['RMP_CALL_START_OPT']);seconds=max(0.,min(seconds,float(os.environ['RMP_CALL_LIMIT'])-spent-.08))
 os.environ['FDPR_QUICK_METHOD']='production_adaptive'
 r=accelerated_solve(**dict(kw,time_limit=seconds));info=dict(r['diagnostics'],actual_solver_limit=seconds)
 bound=info.get('solver_dual_bound');value=float(kw['costs']@r['x'])
 proven=bool(r.get('success')) and bound is not None and math.isfinite(bound) and abs(value-bound)<=max(1e-5,abs(value)*1e-9)
 info['solver_claimed_optimal']=bool(r.get('success'));info['global_pool_optimal']=proven
 if r.get('success') and not proven:r.update(success=False,status=1,mip_gap=None)
 DIAGNOSTICS.clear();DIAGNOSTICS.update(info);r['diagnostics']=info;return r
