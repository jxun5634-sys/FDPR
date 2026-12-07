"""IDPSO upper-level search scored directly by LenovoPoc's PocEval.

The particle representation is only a permutation of the shareable orders.
All route construction, vehicle selection and 2-D packing remain in the
user-validated C++ PocEval decoder.  A whole generation is evaluated through
one persistent, process-isolated PocEvalPool.
"""
from __future__ import annotations
import eq_events

import argparse
import csv
import json
import random
import os
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Sequence

from parallel_poceval import PocContext, PocEvalPool

_FAST_SWAPS = os.environ.get('FDPR_FAST_PYTHON') == '1'
_NATIVE_SWAPS = None
if os.environ.get('FDPR_FAST_NATIVE_SWAPS') == '1':
    from _fdpr_native_swaps import guided_swaps as _NATIVE_SWAPS


@dataclass
class Result:
    best_permutation: list[int]
    best_cost: float
    evaluations: int
    generations: int
    elapsed_seconds: float
    history: list[dict]
    decoder_calls: int
    sequence_cache_hits: int


def _guided_swaps(current: Sequence[int], target: Sequence[int], probability: float,
                  rng: random.Random) -> list[int]:
    """Move a permutation towards target using valid swap operations only."""
    if _NATIVE_SWAPS is not None:
        return _NATIVE_SWAPS(current, target, probability, rng)
    result = list(current)
    if _FAST_SWAPS and current == target:
        # Equal permutations trigger no random draws in the original loop.
        return result
    if _FAST_SWAPS:
        # The rolling scheduler constructs permutations of range(n).
        position = [0] * len(result)
        for i, value in enumerate(result):
            position[value] = i
    else:
        position = {value: i for i, value in enumerate(result)}
    for i, wanted in enumerate(target):
        if result[i] != wanted and rng.random() < probability:
            j = position[wanted]
            displaced = result[i]
            result[i], result[j] = result[j], result[i]
            position[wanted], position[displaced] = i, j
    return result


def _offspring(population: Sequence[Sequence[int]], personal_best: Sequence[Sequence[int]],
               global_best: Sequence[int], current_best: Sequence[int], swap_probability: float,
               rng: random.Random) -> list[list[int]]:
    """Paper MSGSUS probabilities: gbest/current-best/pbest/mutation=40/20/20/20."""
    n = len(global_best)
    children: list[list[int]] = []
    for i, parent in enumerate(population):
        selector = rng.random()
        if selector < 0.4:
            child = _guided_swaps(parent, global_best, swap_probability, rng)
        elif selector < 0.6:
            child = _guided_swaps(parent, current_best, swap_probability, rng)
        elif selector < 0.8:
            child = _guided_swaps(parent, personal_best[i], swap_probability, rng)
        else:
            child = list(parent)
            if n >= 2:
                a, b = rng.sample(range(n), 2)
                child[a], child[b] = child[b], child[a]
        children.append(child)
    return children


def _evaluate_cached(pool: PocEvalPool, population: Sequence[Sequence[int]],
                     cache: dict[tuple[int, ...], float]) -> tuple[list[float], int, int]:
    """Score a population, calling C++ at most once for each unseen sequence.

    The cache belongs to the parent process, so it deduplicates equal sequences
    both within a generation and across all worker processes and generations.
    PocEval is deterministic for a fixed sequence and instance.
    """
    keys = [tuple(permutation) for permutation in population]
    unseen: list[tuple[int, ...]] = []
    unseen_affinity: list[int] = []
    pending: set[tuple[int, ...]] = set()
    for particle_index, key in enumerate(keys):
        if key not in cache and key not in pending:
            unseen.append(key)
            unseen_affinity.append(particle_index)
            pending.add(key)
    if unseen:
        for key, cost in zip(
            unseen, pool.evaluate_population(unseen, affinity=unseen_affinity)
        ):
            cache[key] = cost
    eq_events.record_work(keys, [cache[key] for key in keys])
    return [cache[key] for key in keys], len(unseen), len(keys) - len(unseen)


def solve(dll: str | Path, distance_csv: str | Path, order_csv: str | Path,
          population_size: int = 50, max_evaluations: int = 100_000,
          max_stagnation: int = 100, workers: int | None = None,
          swap_probability: float = 0.5, seed: int = 42,
          verbose: bool = True, search_diagnostics: bool = False,
          sticky_workers: bool = False, chunksize: int = 1,
          balanced_batches: bool = False) -> Result:
    """Run IDPSO, evaluating an entire generation through the process pool."""
    if population_size < 1 or max_evaluations < population_size:
        raise ValueError("max_evaluations must be at least population_size")
    rng = random.Random(seed)
    probe = PocContext(dll, distance_csv, order_csv)
    n = probe.order_count
    probe.close()
    if n == 0:
        raise ValueError("PocEval found no shareable orders")
    population = [rng.sample(range(n), n) for _ in range(population_size)]
    started = time.perf_counter()
    with PocEvalPool(dll, distance_csv, order_csv, workers,
                     diagnostics_enabled=search_diagnostics,
                     sticky_workers=sticky_workers, chunksize=chunksize,
                     balanced_batches=balanced_batches) as pool:
        sequence_cache: dict[tuple[int, ...], float] = {}
        fitness, decoder_calls, cache_hits = _evaluate_cached(pool, population, sequence_cache)
        personal_best = [p[:] for p in population]
        personal_cost = fitness[:]
        best_index = min(range(population_size), key=fitness.__getitem__)
        global_best = population[best_index][:]
        global_cost = fitness[best_index]
        evaluations, generations, stagnation = population_size, 0, 0
        history = [{"generation": 0, "evaluations": evaluations, "best_cost": global_cost}]
        if verbose:
            print(f"gen=0 evals={evaluations} best={global_cost:.4f}")
        while evaluations + population_size <= max_evaluations and stagnation < max_stagnation:
            current_index = min(range(population_size), key=fitness.__getitem__)
            children = _offspring(population, personal_best, global_best,
                                  population[current_index], swap_probability, rng)
            child_cost, calls, hits = _evaluate_cached(pool, children, sequence_cache)
            decoder_calls += calls
            cache_hits += hits
            evaluations += population_size
            generations += 1
            for i, cost in enumerate(child_cost):
                if cost < fitness[i]:
                    population[i], fitness[i] = children[i], cost
                if cost < personal_cost[i]:
                    personal_best[i], personal_cost[i] = children[i][:], cost
            generation_index = min(range(population_size), key=fitness.__getitem__)
            generation_cost = fitness[generation_index]
            if generation_cost < global_cost:
                global_best, global_cost, stagnation = population[generation_index][:], generation_cost, 0
            else:
                stagnation += 1
            history.append({"generation": generations, "evaluations": evaluations,
                            "best_cost": global_cost, "stagnation": stagnation})
            if verbose:
                print(f"gen={generations} evals={evaluations} best={global_cost:.4f} "
                      f"stagnation={stagnation}")
    return Result(global_best, global_cost, evaluations, generations,
                  time.perf_counter() - started, history, decoder_calls, cache_hits)


def _write_detail_report(dll: str | Path, distance_csv: str | Path, order_csv: str | Path,
                         result: Result, out_path: Path) -> None:
    """Re-evaluate the best permutation and write a human-readable report."""
    ctx = PocContext(dll, distance_csv, order_csv)
    cost = ctx.evaluate(result.best_permutation)
    routes = ctx.last_route_count()
    validation = {}
    detail = ""
    route_detail = ""
    try:
        validation = ctx.last_validation_statistics()
    except Exception:
        pass
    try:
        detail = ctx.last_validation_detail()
    except Exception:
        pass
    try:
        route_detail = ctx.last_route_detail()
    except Exception:
        pass
    downsize = {}
    try:
        downsize = ctx.last_downsize_statistics()
    except Exception:
        pass
    ctx.close()

    # Read order CSV for details
    orders = []
    with open(order_csv, encoding="gbk") as f:
        reader = list(csv.reader(f))
    for row in reader[1:]:
        if len(row) < 11:
            continue
        orders.append({
            "id": row[0],
            "origin": row[2],
            "dest": row[3],
            "qty": int(row[5]),
            "weight": float(row[7]),
            "len": float(row[8]),
            "width": float(row[9]),
        })

    lines = []
    lines.append("=" * 72)
    lines.append("IDPSO DETAIL REPORT")
    lines.append("=" * 72)
    lines.append(f"Cost           : {cost:.4f}")
    lines.append(f"Routes         : {routes}")
    lines.append(f"Orders (raw)   : {len(orders)}")
    lines.append(f"Permutation len: {len(result.best_permutation)}")
    lines.append(f"Seed           : {result.elapsed_seconds:.2f}s / {result.generations} gen / {result.evaluations} evals")
    lines.append("")
    lines.append("--- Validation ---")
    lines.append(f"Errors         : {validation.get('last_validation_errors', 'N/A')}")
    lines.append(f"Coverage       : {validation.get('last_coverage_errors', 'N/A')}")
    lines.append(f"Weight         : {validation.get('last_weight_errors', 'N/A')}")
    lines.append(f"Packing        : {validation.get('last_packing_errors', 'N/A')}")
    lines.append(f"Order limit    : {validation.get('last_order_limit_errors', 'N/A')}")
    if detail:
        lines.append(f"Detail         : {detail}")
    lines.append("")
    lines.append("--- Downsize ---")
    lines.append(f"Downgraded     : {downsize.get('last_downgraded_routes', 'N/A')}")
    lines.append(f"Weight rejects : {downsize.get('last_downsize_weight_rejects', 'N/A')}")
    lines.append(f"Area rejects   : {downsize.get('last_downsize_area_rejects', 'N/A')}")
    lines.append(f"Skyline checks : {downsize.get('last_downsize_skyline_checks', 'N/A')}")
    lines.append("")
    if route_detail:
        lines.append("--- Route plan (vehicle + orders) ---")
        for rline in route_detail.split("\n"):
            lines.append(rline)
        lines.append("")
    lines.append("--- Order details (by position in best permutation) ---")
    lines.append(f"{'Pos':>4s} {'Order ID':<20s} {'From':<8s} {'To':<8s} {'Qty':>4s} {'Wt/kg':>8s} {'L':>6s} {'W':>6s}")
    for i, idx in enumerate(result.best_permutation):
        if idx < len(orders):
            o = orders[idx]
            lines.append(f"{i:4d} {o['id']:<20s} {o['origin']:<8s} {o['dest']:<8s} "
                         f"{o['qty']:4d} {o['weight']:8.1f} {o['len']:6.2f} {o['width']:6.2f}")
    lines.append("=" * 72)
    out_path.write_text("\n".join(lines), encoding="gbk")
    print(f"Detail report saved to {out_path}")


def main() -> None:
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Parallel-IDPSO using LenovoPoc PocEval")
    parser.add_argument("--dll", default=root / "x64" / "Release" / "poc_eval_bridge.dll")
    parser.add_argument("--distance", required=True)
    parser.add_argument("--orders", required=True)
    parser.add_argument("--population", type=int, default=50)
    parser.add_argument("--max-evals", type=int, default=100_000)
    parser.add_argument("--stagnation", type=int, default=100)
    parser.add_argument("--workers", type=int, default=None)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--search-diagnostics", action="store_true",
        help="keep expensive route validation/audit enabled for every particle",
    )
    parser.add_argument(
        "--sticky-workers", action="store_true",
        help="keep each particle index on one worker to localize packing caches",
    )
    parser.add_argument(
        "--chunksize", type=int, default=1,
        help="number of permutations per process-pool work item (default: 1)",
    )
    parser.add_argument(
        "--balanced-batches", action="store_true",
        help="submit at most one balanced batch per worker per generation",
    )
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--detail", type=Path, default=None,
                        help="optional path for a human-readable detail report")
    args = parser.parse_args()
    result = solve(args.dll, args.distance, args.orders, args.population, args.max_evals,
                   args.stagnation, args.workers, seed=args.seed,
                   search_diagnostics=args.search_diagnostics,
                   sticky_workers=args.sticky_workers, chunksize=args.chunksize,
                   balanced_batches=args.balanced_batches)
    payload = json.dumps(asdict(result), ensure_ascii=False, indent=2)
    print(payload)
    if args.output:
        args.output.write_text(payload, encoding="utf-8")

    # ---------- detail report ----------
    detail_path = args.detail
    if detail_path is None and args.output is not None:
        detail_path = args.output.with_suffix(".txt")
    if detail_path is not None:
        _write_detail_report(args.dll, args.distance, args.orders, result, detail_path)


if __name__ == "__main__":
    main()
