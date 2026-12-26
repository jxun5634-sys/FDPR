"""Fresh equal-time A1/A2/A3, n-stall, and the original six-start dispatcher."""
from pathlib import Path
import json, os, subprocess, sys, time, types
from campaign import ROOT,KERNEL,OLD,F,MS,setup,save,sha
setup()
from budget_clock import BudgetClock,instrument_events

def driver_and_dispatch(clock):
    # Exclude only result verification from the search budget.
    source=(F/'full_primal_driver.py').read_text()
    driver=types.ModuleType('campaign_full_primal_driver');driver.__file__=str(F/'full_primal_driver.py')
    sys.modules[driver.__name__]=driver
    exec(compile(source,driver.__file__,'exec'),driver.__dict__)
    source=(ROOT/'original_rolling_multistart.py').read_text()
    before='    decoder = PocContext(dll, distance, orders, max_orders_per_vehicle=order_limit)'
    assert source.count(before)==1
    source=source.replace(before,'    clock.pause("multistart_source_result_verification")\n'+before)
    assert source.count('    return outputs')==1
    source=source.replace('    return outputs','    clock.resume()\n    return outputs')
    rolling=types.ModuleType('campaign_original_rolling');rolling.__file__=str(ROOT/'original_rolling_multistart.py');rolling.clock=clock
    sys.modules[rolling.__name__]=rolling
    exec(compile(source,rolling.__file__,'exec'),rolling.__dict__)
    return driver,rolling.run_rolling_multistart

def run_search(job,work,clock,driver,dispatch,deadline):
    from parallel_poceval import PocContext
    from seed_stream import stream_seed
    inp=Path(job['input_dir']);sources=work/'sources';sources.mkdir()
    ctx=PocContext(MS/'bin/decoder_fast.so',inp/'distance_need_1.csv',inp/'OrderData_need_3.csv',max_orders_per_vehicle=4)
    n=ctx.order_count;ctx.close()
    assert n==job['fixed_order_count'],(n,job['fixed_order_count'])
    seed_base=stream_seed(job['seed'],domain=8)
    save(work/'SEARCH_RULE.json',dict(stagnation_limit=100,stopping_policy='100',fixed_order_count=n,
         seed_policy='fdpr_root64_domain8_index56_v2',seed_base=seed_base,workers=job['workers'],
         active_starts=job['active_starts'],search_deadline=deadline,max_starts=None,
         original_dispatcher_sha256=sha(ROOT/'original_rolling_multistart.py')))
    outputs=dispatch(case='need3',output_dir=sources,dll=MS/'bin/decoder_fast.so',
        distance=inp/'distance_need_1.csv',orders=inp/'OrderData_need_3.csv',deadline=deadline,
        phase_started=clock.read()['started'],target_starts=job['active_starts'],population_size=50,
        workers=job['workers'],active_starts=job['active_starts'],base_seed=seed_base,
        write_result=driver.write_particle_result,max_starts=None,max_generations_per_start=0,
        stagnation_limit=100,dynamic_retype=True,order_limit=4)
    return outputs

def main():
    job=json.loads(Path(sys.argv[1]).read_text());work=Path(sys.argv[2]);work.mkdir()
    clock=BudgetClock(os.environ['OPTIMIZATION_CLOCK']);instrument_events(clock)
    T=job['budget'];limit=T/24;base_limit=5.;arm=job['arm'];initial=clock.read()['started']
    deadline=(clock.deadline()-.08 if arm=='A1' else clock.deadline()-base_limit-.5 if arm=='A2'
              else initial+.5*T-.08)
    phase=dict(peer_selection_policy=job['peer_selection_policy'],phase='search',arm=arm,budget=T,stopping_policy='100',workers=job['workers'],
        active_starts=job['active_starts'],search_fraction=.5 if arm=='A3' else None,
        checkpoint_every=3,base_requested_limit=base_limit if arm!='A1' else None,
        cumulative_requested_limit=limit if arm=='A3' else None,final_requested_limit=limit if arm=='A3' else None,
        search_deadline_monotonic=deadline,verification_outside_budget=True)
    save(work/'PHASES.json',phase)
    from open_paths import prepare, SCHEMA
    if job["routing"] != SCHEMA:
        raise ValueError("FDPR requires exact open paths")
    inp = Path(job["input_dir"])
    table = prepare(inp / "OrderData_need_3.csv", inp / "distance_need_1.csv")
    table.update(optimization_elapsed_after_build=clock.elapsed(),
                 native_sha256={name: sha(MS / "bin" / name)
                                for name in ("decoder_fast.so", "decoder_trace.so", "routeeval.so")})
    save(work / "OPEN_PATH_TABLE.json", table)
    driver,dispatch=driver_and_dispatch(clock)
    outputs=run_search(job,work,clock,driver,dispatch,deadline)
    phase.update(search_optimization_elapsed=clock.elapsed(),saved_starts=len(outputs))
    if not outputs: raise RuntimeError('No saved feasible source before search cutoff')
    inp=Path(job['input_dir'])
    clock.pause('base_source_result_verification')
    try:
        admission=driver.audit_initial_sources(work/'sources','need3_ms_start*.json',
                   inp/'OrderData_need_3.csv',inp/'distance_need_1.csv',MS/'bin/routeeval.so',4)
    finally: clock.resume()
    validated=Path(admission['validated_sources_dir'])
    import eq_events
    best=min(validated.glob('need3_ms_start*.json'),key=lambda p:json.loads(p.read_text())['best_cost'])
    data=json.loads(best.read_text())
    eq_events.emit(dict(event='incumbent',format='decoder_detail',cost=data['best_cost'],
        permutation=data['best_permutation'],detail=best.with_suffix('.txt').read_text(encoding='gbk'),phase='verified_source'))
    if arm=='A1':
        phase.update(phase='complete',optimization_elapsed=clock.elapsed());save(work/'PHASES.json',phase);return
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    remaining=clock.deadline()-time.monotonic()
    if remaining<=.15: raise RuntimeError('No budget left for base RMP')
    phase.update(phase='base',remaining_before_base=remaining);save(work/'PHASES.json',phase)
    pool=work/'need3_base_pool.json';base_start=clock.elapsed()
    env=dict(os.environ,RMP_CALL_START_OPT=str(base_start),RMP_CALL_LIMIT=str(base_limit))
    cmd=[sys.executable,str(KERNEL/'pure_base_solver.py'),'--orders',str(inp/'OrderData_need_3.csv'),
         '--distance',str(inp/'distance_need_1.csv'),'--results-dir',str(validated),'--glob','need3_ms_start*.json',
         '--time-limit',str(min(base_limit,remaining-.1)),'--mip-gap','0','--output',str(pool),'--report',str(pool.with_suffix('.txt'))]
    with (work/'base.log').open('wb') as log:subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    payload=json.loads(pool.read_text());eq_events.pool_solution(pool)
    phase.update(base_pool_completed=True,base_cost=payload['selected_cost'],base_actual_limit=payload['actual_solver_limit'],
        base_phase_optimization_seconds=clock.elapsed()-base_start,base_pool_sha256=sha(pool))
    if arm=='A2':
        phase.update(phase='complete',optimization_elapsed=clock.elapsed());save(work/'PHASES.json',phase);return
    seconds=clock.deadline()-time.monotonic()
    phase.update(phase='stage',stage_seconds=seconds);save(work/'PHASES.json',phase)
    if seconds<=.5:return
    from seed_stream import stream_seed
    env=dict(os.environ, EQ_STARTED=str(time.monotonic()),
             FDPR_SEARCH_WORKERS=str(job['workers']), FDPR_ACTIVE_STARTS=str(job['active_starts']))
    cmd=[sys.executable,str(ROOT/'run_stage.py'),'--neighbor-k','8','--third-policy','near',
         '--base-pool',str(pool),'--input-dir',str(inp),'--output-dir',str(work/'stage'),'--rule','current_anchor',
         '--seconds',str(seconds),'--seed',str(stream_seed(job['seed'],domain=1)),'--max-groups','0',
         '--checkpoint-every','3','--milp-seconds',str(limit)]
    with (work/'stage.log').open('wb') as log:subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    phase.update(phase='complete',optimization_elapsed=clock.elapsed());save(work/'PHASES.json',phase)

if __name__=='__main__':main()
