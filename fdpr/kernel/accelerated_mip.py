"""Shared fixed-order RMP kernel: sparse normalization, dominance, safe screening, warm start."""
import os,time,math
import numpy as np
from scipy.sparse import csc_matrix
VERSION='fixed_pool_warm_sparse_dedup_primal_v3'
DIAGNOSTICS={}

def sparse_fixed_matrix(columns,orders):
    if os.environ.get('FDPR_FIXED_SUBORDERS')!='1':raise ValueError('Requires frozen fixed-order inputs')
    index={k:i for i,k in enumerate(orders)};rr=[];cc=[]
    for j,col in enumerate(columns):
        if not 1<=len(col.items)<=4:raise ValueError('Invalid order count')
        for key,q in col.items.items():
            row=orders[key]
            if len(row['fixed_chunks'])!=1 or q!=row['fixed_chunks'][0] or q<=0:
                raise ValueError('Partial or changed fixed-order quantity')
            rr.append(index[key]);cc.append(j)
    return csc_matrix((np.ones(len(rr)),(rr,cc)),shape=(len(orders),len(columns))),np.ones(len(orders))

def deadline_limit(seconds):
    end=time.monotonic()+max(0.,seconds)
    if os.environ.get('OPTIMIZATION_CLOCK'):
        from budget_clock import BudgetClock
        end=min(end,BudgetClock(os.environ['OPTIMIZATION_CLOCK']).deadline()-.2)
    return end

def valid(x,a,b):
    return x is not None and np.all(np.isfinite(x)) and np.max(np.abs(x-np.rint(x)))<1e-6 and np.min(x)>=-1e-6 and np.max(x)<=1+1e-6 and np.max(np.abs(a@np.rint(x)-b))<1e-6

def highs_model(cost,a,b,integer,seconds):
    import highspy
    h=highspy.Highs()
    for key,value in [('output_flag',False),('threads',1),('presolve','off'),('time_limit',max(.001,seconds))]:
        if h.setOptionValue(key,value)!=highspy.HighsStatus.kOk:raise RuntimeError('HiGHS option rejected: '+key)
    n=len(cost);z=np.arange(n,dtype=np.int32)
    h.addCols(n,np.asarray(cost,dtype=np.float64),np.zeros(n),np.ones(n) if integer else np.full(n,highspy.kHighsInf),0,np.zeros(n+1,dtype=np.int32),np.array([],dtype=np.int32),np.array([],dtype=np.float64))
    rows=a.tocsr();h.addRows(len(b),b,b,rows.nnz,rows.indptr.astype(np.int32),rows.indices.astype(np.int32),rows.data)
    if integer:h.changeColsIntegrality(n,z,np.full(n,int(highspy.HighsVarType.kInteger),dtype=np.uint8))
    return h,z

def local_cover_start(a,c,start,end,publish=None):
    """Exact small covers using existing pool columns only; bounded primal seeding."""
    from functools import lru_cache
    sets=[tuple(a.indices[a.indptr[j]:a.indptr[j+1]]) for j in range(len(c))]
    inverse=[[] for _ in range(a.shape[0])]
    for j,rows in enumerate(sets):
        for row in rows:inverse[row].append(j)
    chosen=set(np.flatnonzero(start));upper=float(c@start);trials=accepted=0;beg=time.monotonic()
    history=[]
    class Deadline(Exception):pass
    while time.monotonic()<end:
        owner={row:j for j in chosen for row in sets[j]};groups=set()
        for rows in sets:
            group=tuple(sorted({owner[row] for row in rows}))
            if 2<=len(group)<=3 and sum(len(sets[j]) for j in group)<=12:groups.add(group)
        before=accepted
        for group in sorted(groups,key=lambda g:-sum(c[j] for j in g)):
            if time.monotonic()>=end:break
            if not all(j in chosen for j in group):continue
            rows=sorted({row for j in group for row in sets[j]});positions={row:i for i,row in enumerate(rows)};full=(1<<len(rows))-1
            candidates={j for row in rows for j in inverse[row]};options=[[] for _ in rows]
            for j in candidates:
                if any(row not in positions for row in sets[j]):continue
                mask=sum(1<<positions[row] for row in sets[j])
                for row in sets[j]:options[positions[row]].append((mask,float(c[j]),j))
            calls=0
            @lru_cache(None)
            def cover(remaining):
                nonlocal calls
                calls+=1
                if calls%64==1 and time.monotonic()>=end:raise Deadline()
                if not remaining:return (0.,())
                bit=(remaining&-remaining).bit_length()-1;best=(float('inf'),())
                for mask,cost,j in options[bit]:
                    if mask&remaining!=mask:continue
                    tail,indices=cover(remaining^mask);value=cost+tail
                    if value<best[0]-1e-8:best=(value,(j,)+indices)
                return best
            try:value,indices=cover(full)
            except Deadline:break
            trials+=1
            if value<sum(c[j] for j in group)-1e-6:
                chosen.difference_update(group);chosen.update(indices);accepted+=1
                x=np.zeros(len(c));x[list(chosen)]=1;upper=float(c@x)
                history.append(dict(cost=upper,seconds=time.monotonic()-beg,phase='pool_primal_exact_cover'))
                if publish is not None:publish(x)
        if accepted==before:break
    x=np.zeros(len(c));x[list(chosen)]=1
    return x,dict(trials=trials,accepted=accepted,elapsed_seconds=time.monotonic()-beg,history=history)

def solve(*,costs,matrix,requirements,time_limit,mip_gap,mip_start,screen=True,dedup=True,on_incumbent=None):
    import highspy
    begin=time.monotonic();end=deadline_limit(time_limit);a=csc_matrix(matrix);b=np.asarray(requirements,dtype=float);costs=np.asarray(costs,dtype=float)
    if not np.all(a.data==1) or not np.all(b==1):raise ValueError('Kernel requires normalized binary whole-order coverage')
    if not valid(mip_start,a,b):raise ValueError('Missing or infeasible mandatory MIP start')
    original_start=np.rint(mip_start);original_upper=float(costs@original_start)
    # Equivalent coverage has at most one selected column in a whole-order exact cover.
    representatives={};mapping=[]
    for j in range(a.shape[1]):
        sig=tuple(a.indices[a.indptr[j]:a.indptr[j+1]]) if dedup else (j,)
        if sig not in representatives or costs[j]<costs[representatives[sig]]:representatives[sig]=j
        mapping.append(sig)
    kept=np.array(list(representatives.values()),dtype=int);positions={sig:j for j,sig in enumerate(representatives)}
    start=np.zeros(len(kept))
    for j in np.flatnonzero(original_start):start[positions[mapping[j]]]=1
    reduced=a[:,kept];c=costs[kept]
    if not valid(start,reduced,b):raise RuntimeError('Dominance reduction damaged incumbent')
    upper=float(c@start);mask=np.ones(len(c),dtype=bool);lp_support=None;history=[]
    info=dict(version=VERSION,original_columns=len(costs),unique_columns=len(c),dominance_removed=len(costs)-len(c),original_start_cost=original_upper,mapped_start_cost=upper,threads=1,presolve='off',scope='current finite pool',screen_enabled=screen)
    def publish_reduced(x):
        if on_incumbent is not None:
            ox=np.zeros(len(costs));ox[kept]=x;on_incumbent(ox)
    primal_started=time.monotonic()
    if os.environ.get('FDPR_POOL_LNS')=='1':
        from pool_lns import solve_lns
        seconds=max(0.,min(time_limit*.6,(end-primal_started-.3)*.6))
        start,primal=solve_lns(reduced,c,start,seconds,publish=publish_reduced)
        for item in primal['history']:item['phase']='pool_block_lns'
    else:
        start,primal=local_cover_start(reduced,c,start,min(end-.3,primal_started+min(3.,time_limit*.08)),publish_reduced)
    if not valid(start,reduced,b):raise RuntimeError('Local cover damaged feasible start')
    info['pool_primal']=primal;info['pool_primal_gain']=upper-float(c@start);upper=float(c@start)
    history.extend(dict(item,seconds=primal_started-begin+item['seconds']) for item in primal['history'])
    if screen and end-time.monotonic()>1.:
        lp,z=highs_model(c,reduced,b,False,min(2.,(end-time.monotonic())*.15));lp.setOptionValue('time_limit',max(.001,min(2.,(end-time.monotonic())*.15)))
        lp.run();ls=lp.getSolution();info['lp_status']=lp.modelStatusToString(lp.getModelStatus())
        if ls.value_valid:lp_support=np.asarray(ls.col_value)>1e-8
        if ls.dual_valid:
            pi=np.asarray(ls.row_dual);violation=float(np.max(np.asarray(reduced.T@pi).ravel()-c));pi-=max(0.,violation)+1e-7
            rc=c-np.asarray(reduced.T@pi).ravel();lower=float(b@pi);margin=max(1e-4,1e-9*(abs(upper)+abs(lower)))
            if np.all(np.isfinite(rc)) and np.min(rc)>=-1e-7 and upper-lower>=-margin:
                mask=(rc<=upper-lower+margin)|(start>.5);info.update(dual_bound=lower,screen_margin=margin)
    info.update(screen_removed=int((~mask).sum()),mip_columns=int(mask.sum()))
    # Spend a bounded fraction on LP-support + incumbent columns; full-pool MIP follows.
    # Restriction only seeks a primal improvement, never supplies a global optimality certificate.
    if lp_support is not None and end-time.monotonic()>1.:
        small=(lp_support|(start>.5))&mask;limit=min(8.,(end-time.monotonic())*.25)
        info['restricted_columns']=int(small.sum());before=float(c@start);local=start[small].copy();small_a=reduced[:,small];small_c=c[small]
        h,z=highs_model(small_c,small_a,b,True,limit);h.setSolution(len(small_c),z,local)
        best_local=before;local_end=min(end-.2,time.monotonic()+limit)
        def local_incumbent(event):
            nonlocal local,best_local
            x=np.asarray(event.data_out.mip_solution,dtype=float)
            if time.monotonic()<=local_end and valid(x,small_a,b):
                value=float(small_c@np.rint(x))
                if value<best_local-1e-7:
                    local=np.rint(x).copy();best_local=value;history.append(dict(seconds=time.monotonic()-begin,cost=value,phase='restricted_mip'))
                    if on_incumbent is not None:
                        ox=np.zeros(len(costs));ox[kept[small]]=local;on_incumbent(ox)
        h.cbMipImprovingSolution.subscribe(local_incumbent);h.setOptionValue('time_limit',max(.001,local_end-time.monotonic()-.05));h.run()
        raw=h.getSolution()
        if time.monotonic()<=local_end and raw.value_valid and valid(np.asarray(raw.col_value),small_a,b):
            x=np.rint(raw.col_value);value=float(small_c@x)
            if value<best_local-1e-7:local=x;best_local=value;history.append(dict(seconds=time.monotonic()-begin,cost=value,phase='restricted_mip'))
        start=np.zeros(len(c));start[small]=local
        info.update(restricted_mip_status=h.modelStatusToString(h.getModelStatus()),restricted_mip_gain=before-best_local,restricted_mip_limit=limit)
    af=reduced[:,mask];cf=c[mask];sf=start[mask];selected=sf.copy();best=float(cf@sf)
    left=end-time.monotonic()-.12;model_status=None;gap=None;nodes=0;accepted=False;dual_bound=None;completed_in_time=False
    if left>0:
        h,z=highs_model(cf,af,b,True,left);h.setOptionValue('mip_rel_gap',float(mip_gap))
        status=h.setSolution(len(cf),z,sf);accepted=status==highspy.HighsStatus.kOk
        if not accepted:raise RuntimeError('HiGHS rejected complete MIP start')
        def incumbent(event):
            nonlocal selected,best
            x=np.asarray(event.data_out.mip_solution,dtype=float)
            if time.monotonic()<=end and valid(x,af,b):
                value=float(cf@np.rint(x))
                if value<best-1e-7:
                    selected=np.rint(x).copy();best=value;history.append(dict(seconds=time.monotonic()-begin,cost=value,phase='full_mip'))
                    if on_incumbent is not None:
                        ox=np.zeros(len(costs));ox[kept[mask]]=selected;on_incumbent(ox)
        h.cbMipImprovingSolution.subscribe(incumbent)
        def budget_interrupt(event):
            if time.monotonic()>=end-.15:event.interrupt()
        h.cbMipInterrupt.subscribe(budget_interrupt);h.cbSimplexInterrupt.subscribe(budget_interrupt)
        h.setOptionValue('time_limit',max(.001,end-time.monotonic()-.12));h.run()
        model_status=h.getModelStatus();raw=h.getSolution();stats=h.getInfo();completed_in_time=time.monotonic()<=end;dual_bound=float(stats.mip_dual_bound) if np.isfinite(stats.mip_dual_bound) else None;nodes=int(stats.mip_node_count)
        if time.monotonic()<=end and valid(np.asarray(raw.col_value) if raw.value_valid else None,af,b):
            x=np.rint(raw.col_value);value=float(cf@x)
            if value<best-1e-7:selected=x;best=value;history.append(dict(seconds=time.monotonic()-begin,cost=value,phase='full_mip'))
        message=h.modelStatusToString(model_status)
    else:message='Budget exhausted during model preparation; retained warm start'
    x=np.zeros(len(costs));x[kept[mask]]=selected
    if not valid(x,a,b) or float(costs@x)>original_upper+1e-6:raise RuntimeError('Invalid or worsening returned incumbent')
    gap=max(0.,(float(costs@x)-dual_bound)/max(abs(float(costs@x)),1e-10)) if dual_bound is not None else None
    info.update(solver_dual_bound=dual_bound,solver_completed_in_time=completed_in_time,mip_start_submitted=accepted,improvement_history=history,first_improvement_seconds=history[0]['seconds'] if history else None,first_mip_improvement_seconds=next((x['seconds'] for x in history if x['phase'] in ('full_mip','restricted_mip')),None),selected_cost=float(costs@x),elapsed_seconds=time.monotonic()-begin,actual_solver_limit=max(0.,left),deadline_exceeded_seconds=max(0.,time.monotonic()-end))
    DIAGNOSTICS.clear();DIAGNOSTICS.update(info)
    return dict(x=x,status=0 if model_status==highspy.HighsModelStatus.kOptimal and completed_in_time else 1,success=model_status==highspy.HighsModelStatus.kOptimal and completed_in_time,message=message,mip_gap=gap,mip_node_count=nodes,backend='highspy.'+VERSION,diagnostics=info)
