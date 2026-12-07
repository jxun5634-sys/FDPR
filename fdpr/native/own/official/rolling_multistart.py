"""Rolling independent DPSO starts sharing one native evaluation process pool."""
import hashlib
import json
import math
import os
import pickle
import random
import struct
import time
from concurrent.futures import FIRST_COMPLETED, Future, ProcessPoolExecutor, wait

import eq_events
from seed_stream import SEED_POLICY, stream_seed
from idpso_poceval import _offspring
from parallel_poceval import PocContext, _evaluate_one, _init_worker, _close_worker


class ImmediateResult:
    """An already completed serial call; never passed to concurrent wait()."""
    __slots__ = ('value', 'exception')

    def __init__(self, value=None, exception=None):
        self.value, self.exception = value, exception

    def done(self):
        return True

    def cancelled(self):
        return False

    def cancel(self):
        return False

    def result(self):
        if self.exception is not None:
            raise self.exception
        return self.value


class SequentialExecutor:
    """Same evaluator and cutoff, without interprocess transfer on one core."""
    def __init__(self, initargs):
        _init_worker(*initargs)
        self.closed = False
        self.fast = os.environ.get('FDPR_FAST_PYTHON') == '1'

    def submit(self, fn, *args):
        if self.fast:
            try:
                return ImmediateResult(value=fn(*args))
            except BaseException as exc:
                return ImmediateResult(exception=exc)
        future = Future()
        try:
            future.set_result(fn(*args))
        except BaseException as exc:
            future.set_exception(exc)
        return future

    def shutdown(self, **kwargs):
        if not self.closed:
            _close_worker()
            self.closed = True


def evaluate_before_deadline(particle, deadline):
    # Queue time is charged to the phase; queued work cannot start after cutoff.
    if time.perf_counter() >= deadline:
        return None
    cost = _evaluate_one(particle)
    return (cost, time.perf_counter())


def run_rolling_multistart(*, case, output_dir, dll, distance, orders,
                          deadline, phase_started, target_starts, population_size,
                          workers, base_seed, write_result, active_starts=6,
                          max_starts=None, max_generations_per_start=0,
                          stagnation_limit=100, dynamic_retype=True, order_limit=4):
    if min(active_starts, workers, population_size) < 1:
        raise ValueError('active starts, workers and population must be positive')
    probe = PocContext(dll, distance, orders, max_orders_per_vehicle=order_limit)
    try:
        probe.set_dynamic_retype(dynamic_retype)
        n = probe.order_count
    finally:
        probe.close()
    outputs, active, completed = [], [], []
    admitted = 0
    metrics = dict(seed_policy=SEED_POLICY, root_seed=base_seed, policy='rolling_shared_pool', active_limit=active_starts,
                   workers=workers, max_active=0, starts=[], phase_deadline=deadline,
                   target_starts_is_legacy_hint=True)
    initargs=(str(dll), str(distance), str(orders), False, dynamic_retype, order_limit)
    inline = os.environ.get('FDPR_INLINE_EVAL') == '1'
    if inline:
        if workers != 1 or active_starts != 1:
            raise ValueError('inline evaluation requires one worker and one active start')
        executor = SequentialExecutor(initargs)
    else:
        executor = ProcessPoolExecutor(max_workers=workers, initializer=_init_worker,
                                       initargs=initargs)
    metrics['evaluation_backend'] = 'in_process_serial' if inline else 'process_pool'

    compact_sequence_cache = os.environ.get('FDPR_FAST_COMPACT_SEQUENCE_CACHE') == '1' and n <= 65536
    sequence_packer = struct.Struct('<' + str(n) + 'H') if compact_sequence_cache else None

    def submit(state, particles):
        state['batch'] = particles
        keys = [tuple(p) for p in particles]
        state['keys'] = keys
        cache_keys = [sequence_packer.pack(*k) for k in keys] if compact_sequence_cache else keys
        state['cache_keys'] = cache_keys
        unseen = {}
        for key, particle in zip(cache_keys, keys):
            if key not in state['cache'] and key not in unseen:unseen[key] = particle
        state['pending'] = {k: executor.submit(evaluate_before_deadline, particle, deadline)
                            for k, particle in unseen.items()}
        state['calls'] += len(unseen)
        state['hits'] += len(keys) - len(unseen)

    def fill():
        nonlocal admitted
        while (len(active) < active_starts and time.perf_counter() < deadline - .2
               and (max_starts is None or admitted < max_starts)):
            admitted += 1
            seed = stream_seed(base_seed, admitted - 1)
            rng = random.Random(seed)
            pop = [rng.sample(range(n), n) for _ in range(population_size)]
            state = dict(index=admitted, seed=seed, rng=rng, population=pop,
                         cache={}, generations=0, stagnation=0, evaluations=0,
                         calls=0, hits=0, best=None, cost=math.inf,
                         started=time.perf_counter(), digest=hashlib.sha256())
            active.append(state)
            submit(state, pop)
            metrics['max_active'] = max(metrics['max_active'], len(active))

    def collect(state, partial=False):
        for key, future in state['pending'].items():
            if future.done() and not future.cancelled():
                result = future.result()
                if result is not None and result[1] <= deadline:
                    state['cache'][key] = result[0]
        keys, cache = state['keys'], state['cache']
        cache_keys = state['cache_keys']
        if partial or any(k not in cache for k in cache_keys):
            # At cutoff, salvage evaluated candidates without pretending a
            # partial generation completed or altering any later trajectory.
            for key, particle in zip(cache_keys, keys):
                if key in cache and cache[key] < state['cost']:
                    state['best'], state['cost'] = list(particle), cache[key]
            return False
        costs = [cache[k] for k in cache_keys]
        serialized = pickle.dumps((keys, costs), protocol=4)
        state['digest'].update(serialized)
        eq_events.record_work(keys, costs, serialized)
        state['evaluations'] += len(keys)
        if state['best'] is None:
            state['fitness'] = costs
            state['personal'] = [p[:] for p in state['population']]
            state['personal_cost'] = costs[:]
            i = min(range(population_size), key=costs.__getitem__)
            state['best'], state['cost'] = state['population'][i][:], costs[i]
        else:
            state['generations'] += 1
            for i, cost in enumerate(costs):
                if cost < state['fitness'][i]:
                    state['population'][i] = state['batch'][i]
                    state['fitness'][i] = cost
                if cost < state['personal_cost'][i]:
                    state['personal'][i] = state['batch'][i][:]
                    state['personal_cost'][i] = cost
            i = min(range(population_size), key=state['fitness'].__getitem__)
            if state['fitness'][i] + 1e-8 < state['cost']:
                state['best'] = state['population'][i][:]
                state['cost'] = state['fitness'][i]
                state['stagnation'] = 0
            else:
                state['stagnation'] += 1
        return True

    def finish(state, reason):
        state['reason'] = reason
        state['ended'] = time.perf_counter()
        state['accepted_calls'] = len(state['cache'])
        for key in ('cache', 'population', 'personal', 'personal_cost', 'fitness', 'batch', 'keys', 'cache_keys', 'pending', 'rng'):
            state.pop(key, None)
        completed.append(state)
        active.remove(state)

    try:
        fill()
        while active and time.perf_counter() < deadline:
            progressed = False
            for state in active[:]:
                if not all(f.done() for f in state['pending'].values()):
                    continue
                progressed = True
                full = collect(state)
                if (not full or time.perf_counter() >= deadline or
                        (max_generations_per_start > 0 and state['generations'] >= max_generations_per_start) or
                        state['stagnation'] >= stagnation_limit):
                    reason = ('deadline' if not full or time.perf_counter() >= deadline
                              else 'stagnation' if state['stagnation'] >= stagnation_limit
                              else 'generation_limit')
                    finish(state, reason)
                    fill()
                else:
                    i = min(range(population_size), key=state['fitness'].__getitem__)
                    submit(state, _offspring(state['population'], state['personal'],
                                            state['best'], state['population'][i],
                                            .5, state['rng']))
            if not progressed and active:
                pending = [f for s in active for f in s['pending'].values() if not f.done()]
                if pending:
                    wait(pending, timeout=max(0, min(.05, deadline-time.perf_counter())),
                         return_when=FIRST_COMPLETED)
        for state in active:
            for future in state['pending'].values():
                future.cancel()
        executor.shutdown(wait=True, cancel_futures=True)
        for state in active[:]:
            collect(state, partial=True)
            finish(state, 'deadline')
    finally:
        executor.shutdown(wait=True, cancel_futures=True)
    metrics['evaluation_drain_overrun_seconds'] = max(0, time.perf_counter()-deadline)
    # Native contexts have process-global state. Audit serially in the parent,
    # after evaluation drains, never from simultaneous coordinator threads.
    decoder = PocContext(dll, distance, orders, max_orders_per_vehicle=order_limit)
    try:
        decoder.set_dynamic_retype(dynamic_retype)
        for state in sorted(completed, key=lambda s: s['index']):
            record = dict(start_index=state['index'], seed=state['seed'],
                          admitted_phase_seconds=state['started']-phase_started,
                          ended_phase_seconds=state['ended']-phase_started,
                          stop_reason=state['reason'], generations=state['generations'],
                          native_calls_completed=state['accepted_calls'],
                          logical_evaluations=state['evaluations'],
                          stagnation=state['stagnation'], work_sha256=state['digest'].hexdigest(),
                          has_incumbent=state['best'] is not None)
            if state['best'] is not None:
                output = write_result(output_dir, case, state['index'], state['seed'],
                                      state['best'], state['cost'], state['evaluations'],
                                      state['generations'], state['ended']-state['started'],
                                      state['calls'], state['hits'], decoder)
                payload = json.loads(output.read_text(encoding='utf-8'))
                payload.update(method='MS-HPRP_rolling_shared_IDPSO', scheduler=record,
                               decoder_calls_submitted=state['calls'])
                output.write_text(json.dumps(payload, indent=2), encoding='utf-8')
                outputs.append(output)
                print(f"start={state['index']} seed={state['seed']} gen={state['generations']} "
                      f"cost={state['cost']:.4f} stop={state['reason']}", flush=True)
            metrics['starts'].append(record)
    finally:
        decoder.close()
    metrics.update(admitted=admitted, saved=len(outputs), refills=max(0,admitted-active_starts),
                   phase_elapsed_seconds=time.perf_counter()-phase_started,
                   audit_and_drain_overrun_seconds=max(0,time.perf_counter()-deadline))
    (output_dir/'multistart_scheduler.json').write_text(json.dumps(metrics, indent=2))
    return outputs
