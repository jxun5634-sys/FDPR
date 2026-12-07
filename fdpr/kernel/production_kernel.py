"""One shared T/24 clock: exact pair preheat, small covers, then primal MIP."""
import os,time,sys
from pathlib import Path
import numpy as np
from scipy.sparse import csc_matrix
P=Path(__file__).resolve().parent;sys.path.append(str(P.parent/'N_STALL_AND_MIP_PILOT_20261007'))
from accelerated_mip import DIAGNOSTICS,deadline_limit,local_cover_start,solve as original_solve,valid
from quick_pool_mip import solve as quick_solve
from pool_lns import solve_lns
from budget_clock import excluded_verification

def solve(**kwargs):
 begin=time.monotonic();end=deadline_limit(kwargs['time_limit']);c=np.asarray(kwargs['costs']);a=csc_matrix(kwargs['matrix']);b=np.asarray(kwargs['requirements']);original=np.asarray(kwargs['mip_start']);upper=float(c@original);publish=kwargs.get('on_incumbent');history=[];prior=os.environ.get('FDPR_QUICK_METHOD');kind=os.environ.get('FDPR_POOL_KIND','base')
 def left():return max(0.,end-time.monotonic()-.08)
 def notify(x,phase):
  if time.monotonic()<=end and float(c@x)<upper-1e-6:
   history.append(dict(seconds=time.monotonic()-begin,cost=float(c@x),phase=phase))
   if publish:publish(x)
 try:
  os.environ['FDPR_QUICK_METHOD']='pair_only'
  r=quick_solve(**dict(kwargs,time_limit=left(),on_incumbent=lambda x:notify(x,'pair_matching')));x=r['x'];pair=dict(r['diagnostics']);pair_gain=upper-float(c@x);small_gain=lns_gain=0.
  # Few-source pools are often solved by presolve; larger pools receive extra primal work.
  few_columns=a.shape[1]<=3000
  if kind=='base' and not few_columns and left()>.5:
   before=float(c@x);x,small=local_cover_start(a,c,x,min(end-.2,time.monotonic()+min(3.,kwargs['time_limit']*.08)),lambda v:notify(v,'small_exact_cover'));small_gain=before-float(c@x)
  cp_backend=(kind=='base' and (few_columns or a.shape[0]>=1200)) or (kind=='cumulative' and prior=='production_adaptive' and pair.get('unique_columns',0)<=12000)
  if not cp_backend and left()>2.:
   seconds=min(18.,kwargs['time_limit']*.35,left()*.4);before=float(c@x)
   x,lns=solve_lns(a,c,x,seconds,publish=lambda v:notify(v,'route_block_lns'));lns_gain=before-float(c@x)
  before_backend=float(c@x)
  if left()>.3:
   args=dict(kwargs,mip_start=x,time_limit=left(),on_incumbent=lambda v:notify(v,'cp_mip' if cp_backend else 'highs_mip'))
   if cp_backend:
    os.environ['FDPR_QUICK_METHOD']='cp_opt';r=quick_solve(**args)
   else:
    os.environ['FDPR_POOL_LNS']='0';r=original_solve(**args)
   x=r['x']
  with excluded_verification('shared_rmp_final_verification'):
   if not valid(x,a,b) or float(c@x)>upper+1e-6:raise RuntimeError('shared kernel damaged incumbent')
  tail=dict(r['diagnostics']);info=dict(tail,version='shared_pair_primal_mip_v6',method='production',original_start_cost=upper,pool_kind=kind,pair_preheat=pair.get('pair_matching'),pair_gain=pair_gain,small_exact_cover_gain=small_gain,route_block_lns_gain=lns_gain,final_backend_gain=before_backend-float(c@x),backend_primal_gain=tail.get('pool_primal_gain',0.),final_backend='CP-SAT' if cp_backend else 'HiGHS',selected_cost=float(c@x),elapsed_seconds=time.monotonic()-begin,improvement_history=history,first_improvement_seconds=history[0]['seconds'] if history else None,deadline_exceeded_seconds=max(0.,time.monotonic()-end))
  DIAGNOSTICS.clear();DIAGNOSTICS.update(info);r.update(x=x,diagnostics=info,backend='shared_pair_primal_mip_v6');return r
 finally:
  if prior is None:os.environ.pop('FDPR_QUICK_METHOD',None)
  else:os.environ['FDPR_QUICK_METHOD']=prior
