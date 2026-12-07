"""Incumbent route-block LNS, using only existing whole-order pool columns."""
import time,random
import numpy as np
from scipy.sparse import csc_matrix
from accelerated_mip import highs_model,valid

def solve_lns(a,c,start,seconds,block_sizes=(20,40,80),seed=1,publish=None):
 begin=time.monotonic();end=begin+seconds;a=csc_matrix(a);b=np.ones(a.shape[0]);c=np.asarray(c);x=np.array(start,dtype=float)
 if not valid(x,a,b):raise ValueError('infeasible warm start')
 sets=[frozenset(a.indices[a.indptr[j]:a.indptr[j+1]]) for j in range(len(c))]
 inverse=[[] for _ in b]
 for j,rows in enumerate(sets):
  for row in rows:inverse[row].append(j)
 rng=random.Random(seed);history=[];attempts=[];iteration=0
 while end-time.monotonic()>1.:
  chosen=set(np.flatnonzero(x>.5));owner={row:j for j in chosen for row in sets[j]};size=block_sizes[iteration%len(block_sizes)];iteration+=1
  proposals=[]
  for j,rows in enumerate(sets):
   group={owner[r] for r in rows}
   if len(group)>1:proposals.append((sum(c[k] for k in group)-c[j],j,group))
  if not proposals:break
  proposals.sort(reverse=True,key=lambda t:t[0]);window=min(len(proposals),max(40,len(proposals)//4));_,anchor,group=proposals[rng.randrange(window)]
  group=set(group);freed=set().union(*(sets[k] for k in group))
  # Expand through crossing pool routes rather than unrelated random rows.
  while len(group)<min(size,len(chosen)) and time.monotonic()<end-.7:
   edges={j for r in freed for j in inverse[r]}
   options=[]
   for j in edges:
    add={owner[r] for r in sets[j]}-group
    if add and len(group)+len(add)<=size:
     gain=sum(c[k] for k in {owner[r] for r in sets[j]})-c[j]
     options.append((gain+rng.random()*1000,j,add))
   if not options:break
   _,j,add=max(options,key=lambda t:t[0]);group.update(add);freed.update(*(sets[k] for k in add))
  candidates=sorted(j for j in {j for r in freed for j in inverse[r]} if sets[j]<=freed)
  rows=sorted(freed);la=a[rows,:][:,candidates];lc=c[candidates];warm=x[candidates];before=float(lc@warm)
  remaining=end-time.monotonic()
  if remaining<.5:break
  limit=min(5.,remaining-.15);h,z=highs_model(lc,la,np.ones(len(rows)),True,limit);h.setOptionValue('presolve','on');h.setOptionValue('mip_rel_gap',0.)
  h.setSolution(len(candidates),z,warm);best=warm.copy();value=before;local_end=min(end-.05,time.monotonic()+limit)
  def accept(v):
   nonlocal best,value,x
   if time.monotonic()>local_end or not valid(v,la,np.ones(len(rows))):return
   v=np.rint(v);cost=float(lc@v)
   if cost<value-1e-6:
    trial=x.copy();trial[candidates]=v
    if not valid(trial,a,b):raise RuntimeError('LNS broke complete cover')
    best=v.copy();value=cost;x=trial
    history.append(dict(seconds=time.monotonic()-begin,cost=float(c@x),block_routes=len(group),orders=len(rows),columns=len(candidates)))
    if publish:publish(x.copy())
  h.cbMipImprovingSolution.subscribe(lambda event:accept(np.asarray(event.data_out.mip_solution)))
  h.setOptionValue('time_limit',max(.001,local_end-time.monotonic()-.03));h.run();s=h.getSolution()
  if s.value_valid:accept(np.asarray(s.col_value))
  attempts.append(dict(block_routes=len(group),orders=len(rows),columns=len(candidates),gain=before-value,status=h.modelStatusToString(h.getModelStatus())))
 return x,dict(elapsed_seconds=time.monotonic()-begin,history=history,attempts=attempts,iterations=iteration,scope='existing finite pool, primal heuristic only')
