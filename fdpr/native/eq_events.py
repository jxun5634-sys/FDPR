"""Atomic complete-event publication shared by parent and evaluation workers."""
import itertools
import hashlib
import json
import math
import os
import pickle
from pathlib import Path
import time

_counter = itertools.count()
_best = math.inf
work_digest = hashlib.sha256()


def record_work(permutations,costs, serialized=None):
    if os.environ.get('EQ_EVENTS'):
        # Same-work pairing compares every logical evaluated permutation and
        # returned cost, including cache hits, in deterministic parent order.
        work_digest.update(serialized if serialized is not None else
                           pickle.dumps((permutations,costs),protocol=4))


def emit(event):
    directory = os.environ.get('EQ_EVENTS')
    if not directory:
        return
    event = dict(event, producer_monotonic=time.monotonic())
    dest = Path(directory) / f'{os.getpid()}_py_{next(_counter)}.json'
    tmp = dest.with_suffix('.tmp')
    tmp.write_text(json.dumps(event, ensure_ascii=True, allow_nan=False), encoding='utf-8')
    tmp.replace(dest)


def decoder_solution(context, permutation, cost):
    global _best
    if not os.environ.get('EQ_EVENTS') or not math.isfinite(cost) or cost >= _best - 1e-8:
        return
    # Decoder stores its completed route detail. No second decoding or RNG draw.
    detail = context.last_route_detail()
    if not detail.strip():
        raise RuntimeError('timed decoder requires route detail output')
    emit(dict(event='incumbent', format='decoder_detail', cost=cost,
              permutation=list(permutation), detail=detail, phase='dpso_evaluation'))
    _best = cost


def pool_solution(path):
    if not os.environ.get('EQ_EVENTS'):
        return
    payload = json.loads(Path(path).read_text(encoding='utf-8'))
    if payload.get('selected_routes') and math.isfinite(payload.get('selected_cost', math.inf)):
        emit(dict(event='incumbent', format='route_pool', cost=payload['selected_cost'],
                  solution=payload, phase='route_pool'))
