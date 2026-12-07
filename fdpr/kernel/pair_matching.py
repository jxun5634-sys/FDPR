"""Exact singleton/pair recombination; all incumbent routes of size >=3 stay fixed."""
import sys,time,signal
from pathlib import Path
import numpy as np
from scipy.sparse import csc_matrix
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P/'vendor_common'))
class MatchingDeadline(Exception):pass

def improve(a,c,start,seconds):
 begin=time.monotonic();a=csc_matrix(a);c=np.asarray(c);start=np.asarray(start);sets=[tuple(a.indices[a.indptr[j]:a.indptr[j+1]]) for j in range(len(c))]
 chosen=set(np.flatnonzero(start>.5));fixed={j for j in chosen if len(sets[j])>=3};blocked={r for j in fixed for r in sets[j]};free=set(range(a.shape[0]))-blocked;info=dict(method='exact_pair_matching',free_orders=len(free),fixed_high_cardinality_routes=len(fixed),gain=0.,completed=False)
 if not free or seconds<=.01:return start.copy(),dict(info,elapsed_seconds=time.monotonic()-begin)
 import networkx as nx
 singles={};pairs={}
 for j,rows in enumerate(sets):
  if len(rows)>2 or any(r in blocked for r in rows):continue
  if len(rows)==1:
   r=rows[0]
   if r not in singles or c[j]<c[singles[r]]:singles[r]=j
  elif len(rows)==2:
   key=tuple(sorted(rows))
   if key not in pairs or c[j]<c[pairs[key]]:pairs[key]=j
 weights=np.rint(c*2000).astype(np.int64)
 if np.max(np.abs(c*2000-weights))>1e-4:raise ValueError('matching requires exact integer cost precision')
 upper=int(weights@start.astype(np.int64));penalty=upper+int(np.max(weights))*2+1
 singleton_cost={r:int(weights[singles[r]]) if r in singles else penalty for r in free};g=nx.Graph();g.add_nodes_from(int(r) for r in free)
 for (left,right),j in pairs.items():
  benefit=singleton_cost[left]+singleton_cost[right]-int(weights[j])
  if benefit>0:g.add_edge(int(left),int(right),weight=int(benefit))
 remaining=seconds-(time.monotonic()-begin)
 if remaining<=.01:return start.copy(),dict(info,elapsed_seconds=time.monotonic()-begin)
 old_handler=signal.getsignal(signal.SIGALRM);old_timer=signal.getitimer(signal.ITIMER_REAL)
 def timeout(signum,frame):raise MatchingDeadline()
 try:
  signal.signal(signal.SIGALRM,timeout);signal.setitimer(signal.ITIMER_REAL,remaining)
  matching=nx.max_weight_matching(g,maxcardinality=False,weight='weight')
 except MatchingDeadline:return start.copy(),dict(info,timed_out=True,elapsed_seconds=time.monotonic()-begin)
 finally:
  signal.setitimer(signal.ITIMER_REAL,0);signal.signal(signal.SIGALRM,old_handler)
  if old_timer[0]:signal.setitimer(signal.ITIMER_REAL,max(.001,old_timer[0]-(time.monotonic()-begin)),old_timer[1])
 selected=set(fixed);matched=set()
 for left,right in matching:
  selected.add(pairs[tuple(sorted((left,right)))]);matched.update((left,right))
 for r in free-matched:
  if r not in singles:raise RuntimeError('matching left a mandatory vertex uncovered')
  selected.add(singles[r])
 x=np.zeros(len(c));x[list(selected)]=1
 if np.max(np.abs(a@x-1))>1e-8 or float(c@x)>float(c@start)+1e-6:raise RuntimeError('matching damaged feasible incumbent')
 gain=float(c@start)-float(c@x);info.update(gain=gain,completed=True,edges=g.number_of_edges(),changed_routes=len(chosen-set(np.flatnonzero(x>.5))),elapsed_seconds=time.monotonic()-begin,proof='optimal within singleton/pair subproblem with other incumbent routes fixed')
 return x,info
