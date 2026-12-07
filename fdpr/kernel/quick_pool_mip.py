"""Single-core finite-pool primal solvers with a common hard optimization clock."""
import os,sys,time
from pathlib import Path
import numpy as np
from scipy.sparse import csc_matrix
P=Path(__file__).resolve().parent;OLD=P.parent/'N_STALL_AND_MIP_PILOT_20261007';sys.path.append(str(OLD))
from accelerated_mip import valid,highs_model,deadline_limit,DIAGNOSTICS
from safe_reduction import propagate
from budget_clock import excluded_verification

def solve(*,costs,matrix,requirements,time_limit,mip_gap,mip_start,on_incumbent=None,**unused):
 begin=time.monotonic();end=deadline_limit(time_limit);a=csc_matrix(matrix);a.sort_indices();b=np.asarray(requirements);c=np.asarray(costs,dtype=float);warm=np.asarray(mip_start,dtype=float)
 with excluded_verification('quick_rmp_input_verification'):
  if not np.all(a.data==1) or not np.all(b==1) or not valid(warm,a,b):raise ValueError('requires a feasible frozen whole-order cover')
 original_upper=float(c@warm);representatives={}
 for j in range(a.shape[1]):
  key=tuple(a.indices[a.indptr[j]:a.indptr[j+1]])
  if key not in representatives or c[j]<c[representatives[key]]:representatives[key]=j
 kept=np.array(list(representatives.values()),dtype=int);position={key:j for j,key in enumerate(representatives)};start=np.zeros(len(kept))
 for j in np.flatnonzero(warm>.5):start[position[tuple(a.indices[a.indptr[j]:a.indptr[j+1]])]]=1
 da=a[:,kept];dc=c[kept];rows,columns,forced=propagate(da,start);fixed=np.zeros(len(kept));fixed[forced]=1
 ra=da[rows,:][:,columns];rc=dc[columns];rx=start[columns];best=rx.copy();best_cost=float(rc@best);history=[];raw_method=os.environ.get('FDPR_QUICK_METHOD','cp_gain');method=raw_method.removeprefix('pair_');model_status='not_started';optimal=False;backend_bound=None
 def expand(v):
  y=fixed.copy();y[columns]=v;x=np.zeros(len(c));x[kept]=y;return x
 def accept(v,phase):
  nonlocal best,best_cost
  if time.monotonic()>end-.02:return False
  with excluded_verification('quick_rmp_candidate_verification'):
   if not valid(v,ra,np.ones(len(rows))):return False
  v=np.rint(v);value=float(rc@v)
  if value>=best_cost-1e-6:return False
  best=v.copy();best_cost=value;x=expand(best);history.append(dict(seconds=time.monotonic()-begin,cost=float(c@x),phase=phase))
  if on_incumbent:on_incumbent(x)
  return True
 if float(c@expand(best))<original_upper-1e-6:
  history.append(dict(seconds=time.monotonic()-begin,cost=float(c@expand(best)),phase='coverage_dominance'))
  if on_incumbent:on_incumbent(expand(best))
 info=dict(version='quick_pool_pair_primal_v6' if raw_method.startswith('pair_') else 'quick_pool_primal_v5',method=raw_method,threads=1,original_columns=len(c),unique_columns=len(kept),forced_columns=len(forced),remaining_rows=len(rows),remaining_columns=len(columns),original_start_cost=original_upper,scope='current finite frozen path pool')
 if raw_method.startswith('pair_') and len(rows):
  from pair_matching import improve
  paired,pair_info=improve(ra,rc,best,max(0.,min(4.,time_limit*.12,(end-time.monotonic()-.2)*.12)))
  accept(paired,'pair_matching');info['pair_matching']=pair_info
 if raw_method=='pair_only':model_status='pair_subproblem_optimal' if info.get('pair_matching',{}).get('completed') else 'pair_preheat_retained_source'
 elif not len(rows):model_status='forced_optimum';optimal=True;backend_bound=best_cost
 elif end-time.monotonic()>.4:
  if method.startswith('cp_'):
   sys.path.insert(0,str(P/'vendor_ortools'))
   from ortools.sat.python import cp_model
   weights=np.rint(rc*2000).astype(np.int64);exact=float(np.max(np.abs(rc*2000-weights)))<1e-4
   info['objective_scale']=2000;info['objective_scaling_exact']=exact
   if not exact:raise ValueError('CP-SAT objective scaling is not exact; rejected diagnostic')
   model=cp_model.CpModel();variables=[model.new_bool_var('r%d'%j) for j in range(len(rc))];csr=ra.tocsr()
   for i in range(len(rows)):model.add_exactly_one([variables[int(j)] for j in csr.indices[csr.indptr[i]:csr.indptr[i+1]]])
   objective=sum(int(w)*v for w,v in zip(weights,variables));integer_upper=int(weights@best.astype(np.int64));gain_mode=method!='cp_opt'
   if gain_mode:model.add(objective<=integer_upper-1)
   else:model.minimize(objective)
   if method=='cp_local128':model.add(sum(1-variables[int(j)] for j in np.flatnonzero(best>.5))<=128)
   for j,v in enumerate(best):model.add_hint(variables[j],int(v))
   solver=cp_model.CpSolver();solver.parameters.num_search_workers=1;solver.parameters.max_time_in_seconds=max(.001,end-time.monotonic()-.15);solver.parameters.random_seed=17;solver.parameters.linearization_level=0 if gain_mode else 2
   solver.parameters.log_search_progress=False
   class Callback(cp_model.CpSolverSolutionCallback):
    def on_solution_callback(self):
     v=np.array([self.value(z) for z in variables],float)
     improved=accept(v,method)
     if gain_mode and improved:self.stop_search()
     if time.monotonic()>=end-.1:self.stop_search()
   status=solver.solve(model,Callback());model_status=solver.status_name(status);info['branches']=solver.num_branches;info['conflicts']=solver.num_conflicts
   if status in (cp_model.OPTIMAL,cp_model.FEASIBLE):accept(np.array([solver.value(z) for z in variables],float),method)
   optimal=method=='cp_opt' and status==cp_model.OPTIMAL and time.monotonic()<=end
   if optimal:backend_bound=float(solver.best_objective_bound)/2000
   if gain_mode and status==cp_model.INFEASIBLE and method!='cp_local128':info['no_strict_gain_proved_with_exact_integer_cost']=True
  elif method=='scip_feas':
   sys.path.insert(0,str(P.parent/'A2_LONG_POOL_SOLVE_20261007/vendor_scip'))
   from pyscipopt import Model,quicksum,Eventhdlr,SCIP_EVENTTYPE,SCIP_PARAMEMPHASIS,SCIP_PARAMSETTING
   model=Model('quick_pool');model.hideOutput();model.setEmphasis(SCIP_PARAMEMPHASIS.FEASIBILITY);model.setHeuristics(SCIP_PARAMSETTING.AGGRESSIVE);model.setIntParam('parallel/maxnthreads',1);model.setIntParam('lp/threads',1)
   variables=[model.addVar(name='r%d'%j,vtype='B',obj=float(rc[j])) for j in range(len(rc))];csr=ra.tocsr()
   for i in range(len(rows)):model.addCons(quicksum(variables[int(j)] for j in csr.indices[csr.indptr[i]:csr.indptr[i+1]])==1)
   sol=model.createSol()
   for j,v in enumerate(best):model.setSolVal(sol,variables[j],float(v))
   if not model.addSol(sol,free=True):raise RuntimeError('SCIP rejected feasible source')
   class Events(Eventhdlr):
    def eventinit(self):self.model.catchEvent(SCIP_EVENTTYPE.BESTSOLFOUND|SCIP_EVENTTYPE.NODEFOCUSED|SCIP_EVENTTYPE.LPSOLVED,self)
    def eventexit(self):self.model.dropEvent(SCIP_EVENTTYPE.BESTSOLFOUND|SCIP_EVENTTYPE.NODEFOCUSED|SCIP_EVENTTYPE.LPSOLVED,self)
    def eventexec(self,event):
     if event.getType()==SCIP_EVENTTYPE.BESTSOLFOUND:
      sol=self.model.getBestSol()
      if sol is not None:accept(np.array([self.model.getSolVal(sol,z) for z in variables]),method)
     if time.monotonic()>=end-.12:self.model.interruptSolve()
   model.includeEventhdlr(Events(),'primal','timely source improvement');model.setRealParam('limits/time',max(.001,end-time.monotonic()-.15));model.optimize();model_status=str(model.getStatus());sol=model.getBestSol()
   if sol is not None:accept(np.array([model.getSolVal(sol,z) for z in variables]),method)
   optimal=model_status=='optimal' and time.monotonic()<=end;backend_bound=float(model.getDualbound())
  else:
   import highspy
   left=end-time.monotonic()-.15
   h,z=highs_model(rc,ra,np.ones(len(rows)),True,left)
   h.setOptionValue('presolve','on');h.setOptionValue('mip_heuristic_effort',.8);h.setOptionValue('mip_feasibility_tolerance',1e-8);h.setOptionValue('mip_rel_gap',0.)
   if method=='highs_gain':
    # Feasibility search below the incumbent, retaining the known source outside this model.
    n=len(rc);h.changeColsCost(n,z,np.zeros(n));h.addRow(-highspy.kHighsInf,(best_cost-.005)/100,n,z,rc/100)
   else:h.setSolution(len(rc),z,best)
   h.cbMipImprovingSolution.subscribe(lambda event:accept(np.asarray(event.data_out.mip_solution),method))
   def interrupt(event):
    if time.monotonic()>=end-.12:event.interrupt()
   h.cbMipInterrupt.subscribe(interrupt);h.cbSimplexInterrupt.subscribe(interrupt);h.setOptionValue('time_limit',max(.001,end-time.monotonic()-.15));h.run();model_status=h.modelStatusToString(h.getModelStatus());raw=h.getSolution()
   if raw.value_valid:accept(np.array(raw.col_value),method)
   optimal=method!='highs_gain' and h.getModelStatus()==highspy.HighsModelStatus.kOptimal and time.monotonic()<=end
   if method!='highs_gain':backend_bound=float(h.getInfo().mip_dual_bound)
 x=expand(best)
 with excluded_verification('quick_rmp_final_verification'):
  if not valid(x,a,b) or float(c@x)>original_upper+1e-6:raise RuntimeError('returned invalid or worsening cover')
 lower=backend_bound+float(dc@fixed) if backend_bound is not None and np.isfinite(backend_bound) else None
 gap=max(0.,(float(c@x)-lower)/max(1.,abs(float(c@x)))) if lower is not None else None
 info.update(model_status=model_status,selected_cost=float(c@x),elapsed_seconds=time.monotonic()-begin,actual_solver_limit=max(0.,end-begin),solver_dual_bound=lower,improvement_history=history,first_improvement_seconds=history[0]['seconds'] if history else None,deadline_exceeded_seconds=max(0.,time.monotonic()-end))
 DIAGNOSTICS.clear();DIAGNOSTICS.update(info)
 return dict(x=x,status=0 if optimal else 1,success=optimal,message=model_status,mip_gap=gap,mip_node_count=0,diagnostics=info,backend='quick_pool_v5_'+method)
