"""Exact unit-coverage propagation; preserves every feasible fixed-pool cover."""
import time
from collections import deque
import numpy as np
from scipy.sparse import csc_matrix
from accelerated_mip import solve as original_solve,valid,DIAGNOSTICS,deadline_limit

def propagate(a,start):
 a=csc_matrix(a);rows=a.tocsr();sets=[a.indices[a.indptr[j]:a.indptr[j+1]] for j in range(a.shape[1])]
 inverse=[rows.indices[rows.indptr[i]:rows.indptr[i+1]] for i in range(a.shape[0])]
 degree=np.diff(rows.indptr).copy();active=np.ones(a.shape[1],bool);covered=np.zeros(a.shape[0],bool);forced=[];queue=deque(np.flatnonzero(degree==1).tolist())
 while queue:
  row=queue.popleft()
  if covered[row] or degree[row]!=1:continue
  candidate=[int(j) for j in inverse[row] if active[j]]
  if len(candidate)!=1:raise RuntimeError('degree accounting mismatch')
  j=candidate[0]
  if start[j]<.5:raise RuntimeError('forced column conflicts with valid incumbent')
  forced.append(j);covered[sets[j]]=True
  conflict={int(k) for r in sets[j] for k in inverse[r] if active[k]}
  for k in conflict:
   active[k]=False
   for r in sets[k]:
    if not covered[r]:
     degree[r]-=1
     if degree[r]==0:raise RuntimeError('propagation destroyed feasible incumbent')
     if degree[r]==1:queue.append(int(r))
 return np.flatnonzero(~covered),np.flatnonzero(active),np.array(forced,dtype=int)

def solve(**kwargs):
 begin=time.monotonic();end=deadline_limit(kwargs['time_limit']);a=csc_matrix(kwargs['matrix']);c=np.asarray(kwargs['costs']);b=np.asarray(kwargs['requirements']);warm=np.asarray(kwargs['mip_start']);publish=kwargs.get('on_incumbent')
 if not np.all(a.data==1) or not np.all(b==1) or not valid(warm,a,b):raise ValueError('requires feasible binary fixed-order cover')
 rows,cols,forced=propagate(a,warm);fixed=np.zeros(len(c));fixed[forced]=1;constant=float(c@fixed)
 def expand(x):
  y=fixed.copy();y[cols]=x
  if not valid(y,a,b):raise RuntimeError('unsafe reconstructed cover')
  return y
 left=max(0.,end-time.monotonic()-.08)
 if len(rows)==0:
  info=dict(version='safe_unit_propagation_v1',forced_columns=len(forced),remaining_rows=0,remaining_columns=0,elapsed_seconds=time.monotonic()-begin,actual_solver_limit=0.,selected_cost=constant,solver_dual_bound=constant)
  r=dict(x=fixed,status=0,success=True,message='Exact forced cover',mip_gap=0.,mip_node_count=0,diagnostics=info)
 elif left<.2:
  info=dict(version='safe_unit_propagation_v1',forced_columns=len(forced),remaining_rows=len(rows),remaining_columns=len(cols),elapsed_seconds=time.monotonic()-begin,actual_solver_limit=0.,selected_cost=float(c@warm));r=dict(x=warm,status=1,success=False,message='Retained incumbent',mip_gap=None,mip_node_count=0,diagnostics=info)
 else:
  args=dict(kwargs,costs=c[cols],matrix=a[rows,:][:,cols],requirements=np.ones(len(rows)),mip_start=warm[cols],time_limit=left,on_incumbent=(lambda x:publish(expand(x))) if publish else None)
  r=original_solve(**args);r['x']=expand(r['x']);info=dict(r['diagnostics']);lower=info.get('solver_dual_bound')
  if lower is not None:info['solver_dual_bound']=lower+constant;r['mip_gap']=max(0.,(float(c@r['x'])-lower-constant)/max(1.,abs(float(c@r['x']))))
  for h in info.get('improvement_history',[]):h['cost']+=constant
  info.update(version='safe_unit_propagation_v1_plus_v3',forced_columns=len(forced),forced_cost=constant,remaining_rows=len(rows),remaining_columns=len(cols),selected_cost=float(c@r['x']),elapsed_seconds=time.monotonic()-begin)
  r['diagnostics']=info
 DIAGNOSTICS.clear();DIAGNOSTICS.update(info)
 return r
