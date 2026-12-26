"""Monotonic optimization clock; only explicit post-result verification pauses it."""
import json,os,time
from pathlib import Path

class BudgetClock:
    def __init__(self,path):self.path=Path(path)
    def read(self):
        # A replace can briefly hide the file from another process on WSL-mounted drives.
        for _ in range(10):
            try:
                return json.loads(self.path.read_text())
            except FileNotFoundError:
                time.sleep(.002)
        return json.loads(self.path.read_text())
    def write(self,d):
        p=self.path.with_name(self.path.name+'.'+str(os.getpid())+'.tmp')
        p.write_text(json.dumps(d));p.replace(self.path)
    def elapsed(self,now=None):
        d=self.read();now=time.monotonic() if now is None else now
        return max(0,(d['paused_at'] if d['paused_at'] is not None else now)-d['started']-d['excluded_seconds'])
    def deadline(self):
        d=self.read();return d['started']+d['budget']+d['excluded_seconds']
    def pause(self,reason):
        d=self.read()
        if d['paused_at'] is not None:return False
        d['paused_at']=time.monotonic();d['pause_reason']=reason;self.write(d);return True
    def resume(self):
        d=self.read();assert d['paused_at'] is not None
        end=time.monotonic();duration=end-d['paused_at']
        d['history'].append(dict(reason=d['pause_reason'],start=d['paused_at'],end=end,seconds=duration))
        d['excluded_seconds']+=duration;d['paused_at']=None;d['pause_reason']=None;self.write(d)

def instrument_events(clock):
    import eq_events
    original=eq_events.emit
    def emit(event):
        original(dict(event,optimization_elapsed=clock.elapsed(),budget_clock_version='pure_optimization_v2'))
    eq_events.emit=emit

def capture(command,env,output,budget):
    import subprocess,signal
    events=output/'events';events.mkdir();path=output/'OPTIMIZATION_CLOCK.json';started=time.monotonic()
    clock=BudgetClock(path);clock.write(dict(started=started,budget=budget,excluded_seconds=0.,paused_at=None,pause_reason=None,history=[]))
    env=dict(env,EQ_EVENTS=str(events),EQ_STARTED=str(started),OPTIMIZATION_CLOCK=str(path))
    seen=set();received=[];budget_stop=False
    def collect():
        before_count=len(received)
        for p in events.glob('*.json'):
            if p.name in seen:continue
            event=json.loads(p.read_text());receipt=time.monotonic();seen.add(p.name)
            producer=float(event.get('optimization_elapsed',float('inf')))
            received.append(dict(path=str(p),receipt_monotonic=receipt,
                receipt_optimization_elapsed=clock.elapsed(receipt),producer_optimization_elapsed=producer,
                timely=0<=producer<=budget and clock.elapsed(receipt)<=budget,
                producer_cost=event.get('cost'),format=event.get('format'),phase=event.get('phase','unknown'),producer_monotonic=event.get('producer_monotonic')))
        if len(received)>before_count:
            from incumbent_trace import record_trace
            record_trace(output,received,budget)
    with (output/'console.log').open('wb') as log:
        p=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        (output/'LIVE.json').write_text(json.dumps(dict(pid=p.pid,controller_pid=os.getpid(),started=started)))
        try:
            while p.poll() is None:
                collect();d=clock.read()
                if d['paused_at'] is None and clock.elapsed()>=budget:
                    budget_stop = p.poll() is None
                    break
                if time.monotonic()-started>budget+1800:raise RuntimeError('verification/infrastructure watchdog')
                time.sleep(.01)
        finally:
            stop=time.monotonic()
            try:
                active_at_stop=clock.elapsed(stop)
            finally:
                try:os.killpg(p.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                p.wait()
    collect();d=clock.read()
    record=dict(returncode=p.returncode,budget_stop=budget_stop,budget=budget,elapsed=min(active_at_stop,budget),
        observed_optimization_elapsed=active_at_stop,deadline_cleanup_overrun=max(0,active_at_stop-budget),
        wall_elapsed=time.monotonic()-started,excluded_verification_seconds=d['excluded_seconds'],
        started_monotonic=started,received=received,command=command,clock=d)
    (output/'CAPTURE.json').write_text(json.dumps(record,indent=2));return record

from contextlib import contextmanager
@contextmanager
def excluded_verification(reason):
    if not os.environ.get('OPTIMIZATION_CLOCK'):
        yield
        return
    clock=BudgetClock(os.environ['OPTIMIZATION_CLOCK']);owner=clock.pause(reason)
    try:yield
    finally:
        if owner:clock.resume()
