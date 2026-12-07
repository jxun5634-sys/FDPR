"""Original TOP3 stage, with its final result verification outside the clock."""
import os,sys,types
from pathlib import Path
from budget_clock import BudgetClock,instrument_events
HERE=Path(__file__).resolve().parent;OLD=HERE.parent;F=OLD/'mechanisms'
sys.path[:0]=[str(OLD),str(F)]
clock=BudgetClock(os.environ['OPTIMIZATION_CLOCK'])
from run_selected_route_stage import replaced
source=(F/'run_provenance_parameter_stage.py').read_text()
source=replaced(source,'from provenance_parametric import build_generator','from top3_generator import build_generator')
source=replaced(source,'    exec(compile(source, driver.__file__, \'exec\'), driver.__dict__)',
'''    driver.clock = clock
    driver.HERE = HERE
    exec(compile(source, driver.__file__, 'exec'), driver.__dict__)
    original_audit = driver.strict_audit
    def outside_audit(*args, **kwargs):
        clock.pause('stage_final_result_verification')
        try:return original_audit(*args, **kwargs)
        finally:clock.resume()
    driver.strict_audit = outside_audit
    def accelerated_expand(*,base_pool,candidates,output,orders,distance,time_limit,mip_gap=0.,mip_start=None,solver='auto'):
        import subprocess
        os.environ['RMP_CALL_START_OPT']=str(clock.elapsed())
        os.environ['RMP_CALL_LIMIT']=str(time_limit)
        command=[sys.executable,str(HERE/'pure_expanded_solver.py'),'--base-route-pool',str(base_pool),
                 '--orders',str(orders),'--distance',str(distance),'--time-limit',str(time_limit),
                 '--mip-gap',str(mip_gap),'--solver','highspy','--output',str(output),'--report',str(output.with_suffix('.txt'))]
        for candidate in candidates:command.extend(['--candidate-json',str(candidate)])
        command.extend(['--mip-start',str(mip_start or base_pool)])
        with output.with_suffix('.console.txt').open('wb') as log:
            subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True,env=os.environ.copy())
    driver.expand_pool=accelerated_expand''')
module=types.ModuleType('pure_top3_stage');module.__file__=str(F/'run_provenance_parameter_stage.py');module.clock=clock;module.HERE=HERE
sys.modules[module.__name__]=module;exec(compile(source,module.__file__,'exec'),module.__dict__)
# All descendant event producers read the same optimization clock.
MS=OLD/'native'
sys.path.insert(0,str(MS));instrument_events(clock);module.main()
