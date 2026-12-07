"""Wall-clock-budgeted Multi-Start Hybrid Route-Pool Recombination.

This driver starts from an empty experiment directory:
  time-sliced multi-start IDPSO -> exact-cover route pool
  -> repeated four-route eject/recreate -> exact-cover recombination.

Historical route pools are never loaded.
"""

from __future__ import annotations
import eq_events
import os

import argparse
import csv
import itertools
import json
import math
import random
import re
import subprocess
import sys
import time
from dataclasses import asdict
from pathlib import Path
from typing import Sequence


SCRIPT_DIR = Path(__file__).resolve().parent.parent / "native/own/official"
sys.path.insert(0, str(SCRIPT_DIR))
from seed_stream import stream_seed

ROOT = SCRIPT_DIR.parent
POC_DIR = ROOT / "poc_parallel_eval"
ROUTE_DIR = ROOT / "route_neighborhood_search"
SEGMENTED_DIR = ROOT / "segmented_sequence_search"
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(ROUTE_DIR))

from idpso_poceval import _evaluate_cached, _offspring  # noqa: E402
from parallel_poceval import PocContext, PocEvalPool  # noqa: E402
from auto_ejection_pool_search import (  # noqa: E402
    generate_groups,
    read_distances,
    read_solution,
)
from ejection_chain_search import (  # noqa: E402
    CachedRouteEvaluator,
    read_order_attributes,
    search_group,
    search_group_exact_pair,
)
from route_eval import RouteEvaluator, RouteEvalError  # noqa: E402


CASE_CONFIG = {
    "need1": {
        "orders": "OrderData_need_1.csv",
        "target_starts": 3,
        "max_groups": 20,
        "checkpoint_every": 3,
        "checkpoint_milp_seconds": 10.0,
        "final_milp_seconds": 4.0,
    },
    "need2": {
        "orders": "OrderData_need_2.csv",
        "target_starts": 5,
        "max_groups": 30,
        "checkpoint_every": 3,
        "checkpoint_milp_seconds": 5.0,
        "final_milp_seconds": 4.0,
    },
    "need3": {
        "orders": "OrderData_need_3.csv",
        "target_starts": 2,
        "max_groups": 20,
        "checkpoint_every": 3,
        "checkpoint_milp_seconds": 20.0,
        "final_milp_seconds": 60.0,
    },
}

ABLATION_MODES = {
    "A0_single": "single IDPSO start; no cross-start route recombination",
    "A1_multistart_best": "multi-start IDPSO; return the best complete source",
    "A2_route_pool": "multi-start IDPSO plus exact-cover route recombination",
    "A3_random_ejection": (
        "A2 plus random four-route whole-fragment eject/recreate, a "
        "checkpoint restricted master every three expansion rounds, "
        "incumbent feedback, and one final full-pool master"
    ),
}

IMPROVEMENT_EPSILON = 0.01


def write_particle_result(
    output_dir: Path,
    case: str,
    start_index: int,
    seed: int,
    best: Sequence[int],
    best_cost: float,
    evaluations: int,
    generations: int,
    elapsed: float,
    decoder_calls: int,
    cache_hits: int,
    decoder: PocContext,
) -> Path:
    audited_cost = decoder.evaluate(best)
    validation = decoder.last_validation_statistics()
    # The optimized decoder constructs mode-2 routes by clearing the vehicle
    # and globally repacking all pallets.  The legacy diagnostic DLL API still
    # replays those routes incrementally in manifest order, so its packing
    # count can be a false positive.  Coverage, weight, and order-limit errors
    # remain hard failures; the legacy packing replay is retained explicitly
    # in the result for audit visibility.
    blocking_validation_errors = sum(
        validation.get(name, 0)
        for name in (
            "last_packing_errors",
            "last_coverage_errors",
            "last_weight_errors",
            "last_order_limit_errors",
        )
    )
    validation["blocking_validation_errors"] = blocking_validation_errors
    validation["combo_packing_replay_errors"] = validation.get(
        "last_packing_errors", 0
    )
    if blocking_validation_errors:
        raise RuntimeError(f"invalid IDPSO result: {validation}")
    detail = decoder.last_route_detail()
    output = output_dir / (
        f"{case}_ms_start{start_index:03d}_seed{seed}.json"
    )
    payload = {
        "method": "MS-HRPR_time_sliced_IDPSO",
        "seed": seed,
        "best_permutation": list(best),
        "best_cost": audited_cost,
        "evaluations": evaluations,
        "generations": generations,
        "elapsed_seconds": elapsed,
        "decoder_calls": decoder_calls,
        "sequence_cache_hits": cache_hits,
        "validation": validation,
    }
    output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    output.with_suffix(".txt").write_text(detail, encoding="gbk")
    if abs(audited_cost - best_cost) > 0.02:
        raise RuntimeError(
            f"particle audit mismatch: {best_cost} vs {audited_cost}"
        )
    return output


def run_multistart_legacy(
    *,
    case: str,
    output_dir: Path,
    dll: Path,
    distance: Path,
    orders: Path,
    deadline: float,
    phase_started: float,
    target_starts: int,
    population_size: int,
    workers: int,
    base_seed: int,
    max_starts: int | None = None,
    max_generations_per_start: int = 2000,
    stagnation_limit: int = 100,
    dynamic_retype: bool = True,
    order_limit: int = 4,
) -> list[Path]:
    probe = PocContext(dll, distance, orders, max_orders_per_vehicle=order_limit)
    probe.set_dynamic_retype(dynamic_retype)
    n = probe.order_count
    probe.close()
    outputs: list[Path] = []
    start_index = 0
    with PocEvalPool(dll, distance, orders, workers,
                         max_orders_per_vehicle=order_limit,
                         dynamic_retype=dynamic_retype) as pool:
        while time.perf_counter() < deadline - 0.2:
            if max_starts is not None and len(outputs) >= max_starts:
                break
            start_index += 1
            now = time.perf_counter()
            remaining = deadline - now
            starts_needed = max(1, target_starts - len(outputs))
            slice_seconds = remaining / starts_needed
            slice_deadline = min(deadline, now + slice_seconds)
            seed = stream_seed(base_seed, start_index - 1)
            rng = random.Random(seed)
            population = [
                rng.sample(range(n), n) for _ in range(population_size)
            ]
            cache: dict[tuple[int, ...], float] = {}
            fitness, calls, hits = _evaluate_cached(pool, population, cache)
            decoder_calls = calls
            cache_hits = hits
            evaluations = population_size
            generations = 0
            personal_best = [particle[:] for particle in population]
            personal_cost = fitness[:]
            best_index = min(
                range(population_size), key=fitness.__getitem__
            )
            global_best = population[best_index][:]
            global_cost = fitness[best_index]
            stagnation = 0
            run_started = time.perf_counter()
            while (
                generations < max_generations_per_start
                and stagnation < stagnation_limit
                and time.perf_counter() < slice_deadline - 0.1
            ):
                current_index = min(
                    range(population_size), key=fitness.__getitem__
                )
                children = _offspring(
                    population,
                    personal_best,
                    global_best,
                    population[current_index],
                    0.5,
                    rng,
                )
                child_cost, calls, hits = _evaluate_cached(
                    pool, children, cache
                )
                decoder_calls += calls
                cache_hits += hits
                evaluations += population_size
                generations += 1
                for index, cost in enumerate(child_cost):
                    if cost < fitness[index]:
                        population[index] = children[index]
                        fitness[index] = cost
                    if cost < personal_cost[index]:
                        personal_best[index] = children[index][:]
                        personal_cost[index] = cost
                generation_best = min(
                    range(population_size), key=fitness.__getitem__
                )
                if fitness[generation_best] + 1e-8 < global_cost:
                    global_best = population[generation_best][:]
                    global_cost = fitness[generation_best]
                    stagnation = 0
                else:
                    stagnation += 1
            detail_decoder = PocContext(dll, distance, orders,
                                        max_orders_per_vehicle=order_limit)
            detail_decoder.set_dynamic_retype(dynamic_retype)
            output = write_particle_result(
                output_dir,
                case,
                start_index,
                seed,
                global_best,
                global_cost,
                evaluations,
                generations,
                time.perf_counter() - run_started,
                decoder_calls,
                cache_hits,
                detail_decoder,
            )
            detail_decoder.close()
            outputs.append(output)
            print(
                f"start={start_index} seed={seed} gen={generations} "
                f"cost={global_cost:.4f} "
                f"phase_t={time.perf_counter() - phase_started:.2f}s",
                flush=True,
            )
    return outputs


def run_multistart(*, active_starts: int = 6, **kwargs) -> list[Path]:
    # Keep the rolling scheduler for one active start. The legacy branch
    # receives max_generations_per_start=0 in A3 and would skip every PSO update.
    if kwargs.get("max_starts") == 1:
        return run_multistart_legacy(**kwargs)
    from rolling_multistart import run_rolling_multistart
    return run_rolling_multistart(
        **kwargs,
        active_starts=active_starts,
        write_result=write_particle_result,
    )


def run_command(command: list[str], log: Path, timeout: float) -> None:
    with log.open("w", encoding="utf-8") as stream:
        subprocess.run(
            command,
            stdout=stream,
            stderr=subprocess.STDOUT,
            check=True,
            timeout=max(2.0, timeout),
        )


def build_initial_pool(
    *,
    case: str,
    output_dir: Path,
    orders: Path,
    distance: Path,
    route_dll: Path,
    order_limit: int,
    time_limit: float,
    glob_pattern: str | None = None,
) -> Path:
    admission = audit_initial_sources(
        output_dir, glob_pattern or f"{case}_ms_start*.json",
        orders, distance, route_dll, order_limit,
    )
    output = output_dir / f"{case}_base_pool.json"
    report = output.with_suffix(".txt")
    run_command(
        [
            sys.executable,
            str(SEGMENTED_DIR / "route_pool_milp.py"),
            "--orders", str(orders),
            "--distance", str(distance),
            "--results-dir", admission["validated_sources_dir"],
            "--glob", glob_pattern or f"{case}_ms_start*.json",
            "--time-limit", str(max(1.0, time_limit)),
            "--mip-gap", "0",
            "--output", str(output),
            "--report", str(report),
        ],
        output_dir / f"{case}_base_pool.console.txt",
        max(5.0, time_limit + 4.0),
    )
    return output


def audit_initial_sources(output_dir, pattern, orders, distance, route_dll,
                          order_limit=4):
    """Reject underestimated vehicles; admit evaluator-priced route copies."""
    started = time.perf_counter()
    cache = {}
    errors = []
    checked = 0
    retyped = []
    validated_dir = output_dir / "validated_sources"
    validated_dir.mkdir(exist_ok=True)
    with orders.open(encoding="gbk", newline="") as stream:
        attributes = {row[0]: row for row in list(csv.reader(stream))[1:]}
    # Inner dimensions and payload capacities of the official vehicle fleet.
    vehicles = {16.5: (16.1, 2.5, 27000), 12.5: (12.1, 2.5, 24000),
                9.6: (9.1, 2.3, 14000), 7.6: (7.2, 2.3, 8000)}
    sources = sorted(output_dir.glob(pattern))
    if not sources:
        raise RuntimeError("no decoder sources to audit")
    with RouteEvaluator(route_dll, distance, orders,
                        max_orders_per_vehicle=order_limit) as evaluator:
        for source in sources:
            source_count = 0
            evaluated_cost = 0.0
            normalized_lines = []
            for line in source.with_suffix(".txt").read_text(encoding="gbk").splitlines():
                if not line.startswith("route="):
                    continue
                match = re.fullmatch(
                    r"route=(\d+) vehicle=([^ ]+) orders=(\d+) wt=(\d+)% area=(\d+)% \[(.*)\]", line)
                if not match:
                    raise RuntimeError(f"malformed source route: {source}: {line}")
                # The decoder may print the same order twice on one route when
                # it splits that order across vehicles: merge the pieces so the
                # route is evaluated (and charged) once for that order, with the
                # summed quantity.  This matches the manuscript rule that the
                # fee and the four-order limit count orders, not pieces.
                merged: dict[str, int] = {}
                for oid, q in re.findall(r"([A-Za-z0-9_][A-Za-z0-9_.:-]*)x(\d+)", match[6]):
                    merged[oid] = merged.get(oid, 0) + int(q)
                items = tuple(merged.items())
                checked += 1
                source_count += 1
                try:
                    if items not in cache:
                        cache[items] = evaluator.evaluate(items, enumerate_packing_orders=True)
                    strict = cache[items]
                    if strict["vehicle"] > float(match[2]) + 1e-5:
                        errors.append({"source": source.name, "route": int(match[1]),
                                       "reported_vehicle": float(match[2]),
                                       "evaluated_vehicle": strict["vehicle"]})
                    label = round(strict["vehicle"], 1)
                    if strict["vehicle"] < float(match[2]) - 1e-5:
                        retyped.append({"source": source.name, "route": int(match[1]),
                                        "from_vehicle": float(match[2]), "to_vehicle": label})
                    length, width, capacity = vehicles[label]
                    weight = sum(float(attributes[oid][7]) * q for oid, q in items)
                    area = sum(float(attributes[oid][8]) * float(attributes[oid][9]) * q
                               for oid, q in items)
                    normalized_lines.append(
                        f"route={match[1]} vehicle={label:g} orders={match[3]} "
                        f"wt={int(weight / capacity * 100)}% area={int(area / (length * width) * 100)}% "
                        f"[{match[6]}]")
                    evaluated_cost += strict["cost"]
                except RouteEvalError as exc:
                    errors.append({"source": source.name, "route": int(match[1]),
                                   "error": str(exc)})
            if not source_count:
                raise RuntimeError(f"no routes in decoder source: {source}")
            payload = json.loads(source.read_text(encoding="utf-8"))
            payload["decoder_reported_cost_before_admission"] = payload["best_cost"]
            payload["best_cost"] = evaluated_cost
            payload["admission_source"] = str(source)
            target = validated_dir / source.name
            target.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
            target.with_suffix(".txt").write_text("\n".join(normalized_lines), encoding="gbk")
    report = {"valid": not errors, "source_count": len(sources),
              "checked_routes": checked, "unique_routes": len(cache),
              "elapsed_seconds_inside_budget": time.perf_counter() - started,
              "geometry_validation": "heuristic_evaluator_consistency",
              "validated_sources_dir": str(validated_dir),
              "retyped_to_smaller_vehicle": retyped,
              "errors": errors}
    (output_dir / "initial_source_audit.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    if errors:
        raise RuntimeError(f"base-pool admission rejected {len(errors)} inconsistent routes; "
                           "see initial_source_audit.json")
    return report


def run_ejection_round(
    *,
    solution: Path,
    output: Path,
    orders: Path,
    distance: Path,
    route_dll: Path,
    deadline: float,
    max_groups: int,
    seed: int,
    group_size: int = 4,
    random_groups: bool = False,
    order_limit: int = 4,
) -> dict:
    reconstruction_rule = os.environ.get("FDPR_A3_RECONSTRUCTION", "current_anchor")
    if reconstruction_rule not in {"current_anchor", "exact_pair"}:
        raise ValueError("FDPR_A3_RECONSTRUCTION must be current_anchor or exact_pair")
    group_search = search_group_exact_pair if reconstruction_rule == "exact_pair" else search_group
    routes, reported_cost = read_solution(solution)
    attributes = read_order_attributes(orders)
    distances = read_distances(distance)
    rng = random.Random(seed)
    if random_groups:
        flexible = [
            index for index, route in enumerate(routes) if len(route) >= 2
        ]
        universe = flexible if len(flexible) >= group_size else list(range(len(routes)))
        possible_count = (
            min(max_groups, math.comb(len(universe), group_size))
            if len(universe) >= group_size
            else 0
        )
        sampled: set[tuple[int, ...]] = set()
        attempts = 0
        while len(sampled) < possible_count and attempts < max_groups * 100:
            sampled.add(tuple(sorted(rng.sample(universe, group_size))))
            attempts += 1
        groups = list(sampled)
        rng.shuffle(groups)
    else:
        groups = generate_groups(
            routes, attributes, distances, group_size, 6, max_groups
        )
    started = time.perf_counter()
    with RouteEvaluator(route_dll, distance, orders,
                         max_orders_per_vehicle=order_limit) as evaluator:
        cached = CachedRouteEvaluator(evaluator)
        evaluated_base = [cached.evaluate(route) for route in routes]
        if any(route is None for route in evaluated_base):
            raise RuntimeError("source solution contains an infeasible route")
        audited_cost = sum(route.cost for route in evaluated_base if route)
        source_payload = json.loads(solution.read_text(encoding="utf-8"))
        if "selected_routes" in source_payload:
            selected = source_payload["selected_routes"]
            if len(selected) != len(evaluated_base):
                raise RuntimeError("source audit route count mismatch")
            stored_costs = [float(route["route_cost"]) for route in selected]
            route_deltas = [
                abs(evaluated.cost - stored)
                for evaluated, stored in zip(evaluated_base, stored_costs)
            ]
            # The route evaluator uses float geometry, while the route-pool
            # costs are serialized independently. Thousands of sub-cent route
            # differences may exceed a fixed whole-solution threshold.
            if (abs(sum(stored_costs) - reported_cost) > 0.01
                    or any(delta > 0.01 for delta in route_deltas)):
                raise RuntimeError(
                    "source audit route mismatch: "
                    f"total={audited_cost - reported_cost}, "
                    f"max_route={max(route_deltas, default=0.0)}"
                )
        elif abs(audited_cost - reported_cost) > 0.1:
            raise RuntimeError(
                f"source audit mismatch: {audited_cost - reported_cost}"
            )
        results = []
        for group in groups:
            if time.perf_counter() >= deadline - 0.25:
                break
            results.append(
                group_search(
                    routes,
                    group,
                    attributes,
                    cached,
                    None,  # All feasible distinct reconstruction states.
                    2,
                    8,
                    2,
                    rng,
                )
            )
        candidate_routes = [
            {
                "items": {
                    fragment.order_id: fragment.quantity
                    for fragment in route.items
                },
                "cost": route.cost,
                "distance": route.distance,
                "vehicle": route.vehicle,
                "packing_order": route.packing_order,
                "skyline_attempts": route.skyline_attempts,
            }
            for route in sorted(
                (
                    route for route in cached.cache.values()
                    if route is not None and route.items
                ),
                key=lambda route: (
                    route.cost,
                    tuple(
                        (fragment.order_id, fragment.quantity)
                        for fragment in route.items
                    ),
                ),
            )
        ]
        stats = {
            "method": (
                "MS-HRPR_random_four_route_ejection"
                if random_groups
                else "MS-HRPR_structured_four_route_ejection"
            ),
            "solution_json": str(solution),
            "reported_source_cost": reported_cost,
            "audited_source_cost": audited_cost,
            "source_route_count": len(routes),
            "group_size": group_size,
            "reconstruction_rule": reconstruction_rule,
            "pair_partition_exact_under_route_evaluator": reconstruction_rule == "exact_pair",
            "reconstruction_state_limit": None,
            "state_retention": "all_feasible_unique",
            "groups_available": len(groups),
            "groups_evaluated": len(results),
            "improving_group_count": sum(
                result["improvement"] > 1e-7 for result in results
            ),
            "best_group_gain": max(
                (result["improvement"] for result in results), default=0.0
            ),
            "route_eval_calls": cached.calls,
            "route_eval_cache_hits": cached.cache_hits,
            "elapsed_seconds": time.perf_counter() - started,
            "candidate_routes": candidate_routes,
        }
    output.write_text(
        json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return stats


def expand_pool(
    *,
    base_pool: Path,
    candidates: list[Path],
    output: Path,
    orders: Path,
    distance: Path,
    time_limit: float,
    mip_gap: float = 0.0,
    mip_start: Path | None = None,
    solver: str = "auto",
) -> None:
    command = [
        sys.executable,
        str(ROUTE_DIR / "expanded_route_pool_milp.py"),
        "--base-route-pool", str(base_pool),
    ]
    for candidate in candidates:
        command.extend(["--candidate-json", str(candidate)])
    command.extend([
        "--orders", str(orders),
        "--distance", str(distance),
        "--time-limit", str(max(0.5, time_limit)),
        "--mip-gap", str(max(0.0, mip_gap)),
        "--solver", solver,
        "--output", str(output),
        "--report", str(output.with_suffix(".txt")),
    ])
    if mip_start is not None:
        command.extend(["--mip-start", str(mip_start)])
    run_command(
        command,
        output.with_suffix(".console.txt"),
        max(5.0, time_limit + 4.0),
    )


def strict_audit(
    solution_path: Path,
    orders: Path,
    distance: Path,
    route_dll: Path,
    order_limit: int = 4,
) -> dict:
    solution = json.loads(solution_path.read_text(encoding="utf-8"))
    with orders.open(encoding="gbk", newline="") as file:
        rows = list(csv.reader(file))[1:]
    expected = {
        row[0]: int(row[5])
        for row in rows if len(row) >= 11 and row[10] == "1"
    }
    coverage = {order_id: 0 for order_id in expected}
    strict_cost = 0.0
    vehicle_mismatches = 0
    evaluation_errors = []
    route_cost_deltas = []
    with RouteEvaluator(route_dll, distance, orders,
                         max_orders_per_vehicle=order_limit) as evaluator:
        for index, route in enumerate(solution["selected_routes"]):
            try:
                strict = evaluator.evaluate(
                    route["items"].items(), enumerate_packing_orders=True
                )
                strict_cost += strict["cost"]
                route_cost_deltas.append(
                    abs(strict["cost"] - float(route["route_cost"]))
                )
                if abs(float(route["vehicle"]) - float(strict["vehicle"])) > 1e-5:
                    vehicle_mismatches += 1
            except (RouteEvalError, KeyError) as exc:
                evaluation_errors.append({"route": index, "error": str(exc)})
            for order_id, quantity in route["items"].items():
                coverage[order_id] = coverage.get(order_id, 0) + int(quantity)
    coverage_errors = {
        order_id: coverage.get(order_id, 0) - expected.get(order_id, 0)
        for order_id in expected.keys() | coverage.keys()
        if coverage.get(order_id, 0) != expected.get(order_id, 0)
    }
    reported = float(solution["selected_cost"])
    stored_cost = sum(float(route["route_cost"])
                      for route in solution["selected_routes"])
    cost_components_valid = (
        len(route_cost_deltas) == len(solution["selected_routes"])
        and abs(stored_cost - reported) <= 0.01
        and all(delta <= 0.01 for delta in route_cost_deltas)
    )
    return {
        "solution": str(solution_path),
        "reported_cost": reported,
        "strict_cost": strict_cost if not evaluation_errors else None,
        "cost_delta": strict_cost - reported if not evaluation_errors else None,
        "max_abs_route_cost_delta": max(route_cost_deltas, default=0.0),
        "stored_cost_delta": stored_cost - reported,
        "cost_components_valid": cost_components_valid,
        "route_count": len(solution["selected_routes"]),
        "coverage_error_count": len(coverage_errors),
        "coverage_errors": coverage_errors,
        "vehicle_mismatches": vehicle_mismatches,
        "evaluation_errors": evaluation_errors,
        "geometry_validation": "heuristic_evaluator_consistency",
        "valid": (
            not evaluation_errors and not coverage_errors
            and vehicle_mismatches == 0
            and cost_components_valid
        ),
    }


def save_final_summary(summary, summary_path):
    valid = summary["strict_audit"]["valid"]
    summary["status"] = "valid" if valid else "validation_failed"
    if not valid:
        summary["final_route_pool_cost"] = None
        summary["improvement_from_route_search"] = None
    summary_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    if not valid:
        raise SystemExit(2)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=CASE_CONFIG, required=True)
    parser.add_argument(
        "--mode", choices=ABLATION_MODES, default="A3_random_ejection"
    )
    parser.add_argument(
        "--budget-policy",
        choices=("structural", "equal_time"),
        default="structural",
        help=(
            "structural keeps the same upper-level allocation across "
            "A1-A3; equal_time reallocates disabled-stage time"
        ),
    )
    parser.add_argument("--time-budget", type=float, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=18)
    parser.add_argument("--active-starts", type=int, default=6)
    parser.add_argument("--order-limit", type=int, default=4,
                        help="max orders per vehicle (0 = unlimited)")
    parser.add_argument("--population", type=int, default=50)
    parser.add_argument("--seed", type=int, default=2026073001)
    parser.add_argument("--input-dir", type=Path, default=None,
                        help="sub-instance input directory (default: frozen inputs)")
    parser.add_argument(
        "--no-dynamic-retype",
        action="store_true",
        help="disable dynamic vehicle retyping (ablation)",
    )
    parser.add_argument(
        "--group-size",
        type=int,
        default=4,
        help="number of routes per eject/recreate group (k scan)",
    )
    parser.add_argument(
        "--max-groups",
        type=int,
        default=None,
        help="override CASE_CONFIG max_groups (G_max scan)",
    )
    parser.add_argument(
        "--checkpoint-every",
        type=int,
        help=(
            "A3 checkpoint frequency in expansion rounds; 0 disables "
            "intermediate masters. Defaults by case."
        ),
    )
    parser.add_argument(
        "--checkpoint-milp-time-limit",
        type=float,
        help="seconds per A3 checkpoint master; defaults by case",
    )
    parser.add_argument(
        "--checkpoint-mip-gap",
        type=float,
        default=0.005,
        help="relative MIP gap accepted at A3 checkpoints",
    )
    parser.add_argument(
        "--final-milp-time-limit",
        type=float,
        help="reserved seconds for the final full-pool master; defaults by case",
    )
    parser.add_argument(
        "--final-mip-gap",
        type=float,
        default=0.001,
        help="relative MIP gap accepted by the final heuristic master",
    )
    parser.add_argument(
        "--master-solver",
        choices=("auto", "highspy", "scipy"),
        default="auto",
    )
    parser.add_argument(
        "--decoder-dll",
        type=Path,
        default=(
            SCRIPT_DIR / "runtime"
            / "decoder_5full_dynamic_legacy_post.dll"
        ),
    )
    parser.add_argument(
        "--route-dll",
        type=Path,
        default=(
            SCRIPT_DIR / "runtime" / "route_eval_aligned.dll"
        ),
    )
    args = parser.parse_args()
    config = CASE_CONFIG[args.case]
    checkpoint_every = (
        config["checkpoint_every"]
        if args.checkpoint_every is None
        else max(0, args.checkpoint_every)
    )
    checkpoint_milp_seconds = (
        config["checkpoint_milp_seconds"]
        if args.checkpoint_milp_time_limit is None
        else max(0.5, args.checkpoint_milp_time_limit)
    )
    final_milp_seconds = (
        config["final_milp_seconds"]
        if args.final_milp_time_limit is None
        else max(0.5, args.final_milp_time_limit)
    )
    frozen_inputs = (
        args.input_dir
        if args.input_dir is not None
        else (
            ROOT / "frozen_versions"
            / "dynamic_vehicle_decoder_v1_20260730" / "inputs"
        )
    )
    distance = frozen_inputs / "distance_need_1.csv"
    orders = frozen_inputs / config["orders"]
    args.output_dir.mkdir(parents=True, exist_ok=True)

    started = float(os.environ.get("EQ_STARTED", time.perf_counter()))
    algorithm_deadline = started + args.time_budget
    if args.budget_policy == "equal_time":
        upper_fraction = {
            "A0_single": 0.94,
            "A1_multistart_best": 0.94,
            "A2_route_pool": 0.88,
            "A3_random_ejection": 0.50,
        }[args.mode]
    else:
        upper_fraction = 0.50
    upper_deadline = started + upper_fraction * args.time_budget
    lower_deadline = started + 0.94 * args.time_budget
    particle_outputs = run_multistart(
        case=args.case,
        output_dir=args.output_dir,
        dll=args.decoder_dll,
        distance=distance,
        orders=orders,
        deadline=upper_deadline,
        phase_started=started,
        target_starts=(
            1 if args.mode == "A0_single"
            else config["target_starts"]
        ),
        population_size=args.population,
        workers=args.workers,
        active_starts=args.active_starts,
        base_seed=args.seed,
        order_limit=args.order_limit,
        max_starts=1 if args.mode == "A0_single" else None,
        max_generations_per_start=(
            1_000_000
            if (
                args.budget_policy == "equal_time"
                and args.mode == "A0_single"
            )
            else 0
        ),
        dynamic_retype=not args.no_dynamic_retype,
        stagnation_limit=(
            1_000_000
            if (
                args.budget_policy == "equal_time"
                and args.mode == "A0_single"
            )
            else 100
        ),
    )
    if not particle_outputs:
        raise RuntimeError("no IDPSO start completed inside the upper budget")
    if args.mode in {"A0_single", "A1_multistart_best"}:
        best_source = min(
            particle_outputs,
            key=lambda path: float(
                json.loads(path.read_text(encoding="utf-8"))["best_cost"]
            ),
        )
        pool_glob = best_source.name
    else:
        pool_glob = None
    remaining = algorithm_deadline - time.perf_counter()
    base_pool = build_initial_pool(
        case=args.case,
        output_dir=args.output_dir,
        orders=orders,
        distance=distance,
        time_limit=min(5.0, max(1.0, remaining * 0.2)),
        route_dll=args.route_dll,
        order_limit=args.order_limit,
        glob_pattern=pool_glob,
    )
    eq_events.pool_solution(base_pool)
    incumbent = base_pool
    incumbent_payload = json.loads(
        incumbent.read_text(encoding="utf-8")
    )
    initial_pool_cost = float(incumbent_payload["selected_cost"])
    best_cost = initial_pool_cost
    best_solution = base_pool
    candidates: list[Path] = []
    round_stats = []
    master_solves = []
    no_improvement = 0
    round_index = 0
    enable_ejection = args.mode == "A3_random_ejection"
    lower_remaining = max(0.0, lower_deadline - time.perf_counter())
    final_reserve = min(
        final_milp_seconds,
        max(0.5, 0.60 * lower_remaining),
    )
    generation_deadline = lower_deadline - final_reserve - 0.5
    while (
        enable_ejection
        and
        time.perf_counter() < generation_deadline - 0.5
        and (
            args.budget_policy == "equal_time"
            or args.mode == "A3_random_ejection"
            or no_improvement < 2
        )
    ):
        round_index += 1
        candidate = args.output_dir / (
            f"{args.case}_ejection_round{round_index}.json"
        )
        now = time.perf_counter()
        usable_generation_time = max(
            0.0, generation_deadline - 0.5 - now
        )
        if checkpoint_every > 0:
            # Divide the remaining block time among its unfinished expansion
            # rounds and one checkpoint-master slot.  The previous 70%-of-
            # remaining rule often exhausted the budget in round one and could
            # never realize the manuscript's three-round feedback schedule.
            completed_in_block = (round_index - 1) % checkpoint_every
            rounds_to_checkpoint = checkpoint_every - completed_in_block
            pricing_slice = usable_generation_time / (
                rounds_to_checkpoint + 1
            )
        else:
            pricing_slice = usable_generation_time * 0.70
        pricing_deadline = min(
            generation_deadline - 0.5,
            now + max(0.5, pricing_slice),
        )
        stats = run_ejection_round(
            solution=incumbent,
            output=candidate,
            orders=orders,
            distance=distance,
            route_dll=args.route_dll,
            deadline=pricing_deadline,
            max_groups=(args.max_groups or config["max_groups"]),
            seed=stream_seed(args.seed, round_index, domain=2),
            group_size=args.group_size,
            random_groups=True,
            order_limit=args.order_limit,
        )
        # Preserve a complete true-cost improving local repair and publish
        # it immediately to the external wall-clock controller.
        if stats.get("primal_solution"):
            primal_path = Path(stats["primal_solution"])
            primal_payload = json.loads(primal_path.read_text())
            primal_cost = float(primal_payload["selected_cost"])
            if primal_cost < best_cost - IMPROVEMENT_EPSILON:
                master_solves.append({"kind": "primal_repair", "round": round_index,
                                      "solution": str(primal_path), "cost": primal_cost,
                                      "gain": best_cost - primal_cost})
                best_cost = primal_cost
                best_solution = primal_path
                incumbent = primal_path
                no_improvement = 0
                eq_events.pool_solution(primal_path)
        if stats["groups_evaluated"] == 0:
            stats = {
                key: value for key, value in stats.items()
                if key != "candidate_routes"
            }
            stats.update({
                "round": round_index,
                "master_solve": "deferred",
                "stop_reason": "no_route_group_evaluated_before_deadline",
            })
            round_stats.append(stats)
            print(
                f"round={round_index} groups=0 master=deferred "
                f"stop=no_time_for_group "
                f"t={time.perf_counter() - started:.2f}s",
                flush=True,
            )
            break
        candidates.append(candidate)
        stats = {
            key: value for key, value in stats.items()
            if key != "candidate_routes"
        }
        stats.update({
            "round": round_index,
            "master_solve": "deferred",
        })
        should_checkpoint = (
            args.mode == "A3_random_ejection"
            and checkpoint_every > 0
            and round_index % checkpoint_every == 0
        )
        if should_checkpoint:
            remaining = generation_deadline - time.perf_counter()
            if remaining >= 1.0:
                expanded = args.output_dir / (
                    f"{args.case}_checkpoint_round{round_index}.json"
                )
                solve_limit = min(
                    checkpoint_milp_seconds, max(0.5, remaining - 0.25)
                )
                try:
                    expand_pool(
                        base_pool=base_pool,
                        candidates=candidates,
                        output=expanded,
                        orders=orders,
                        distance=distance,
                        time_limit=solve_limit,
                        mip_gap=args.checkpoint_mip_gap,
                        mip_start=best_solution,
                        solver=args.master_solver,
                    )
                    eq_events.pool_solution(expanded)
                    payload = json.loads(
                        expanded.read_text(encoding="utf-8")
                    )
                    cost = float(payload["selected_cost"])
                    gain = best_cost - cost
                    stats.update({
                        "master_solve": "checkpoint",
                        "pool_cost": cost,
                        "gain_vs_previous_best": gain,
                        "deduplicated_route_count": payload[
                            "deduplicated_route_count"
                        ],
                        "solver_status": payload["solver_status"],
                        "solver_message": payload["solver_message"],
                        "solver_mip_gap": payload["solver_mip_gap"],
                        "solver_elapsed_seconds": payload[
                            "elapsed_seconds"
                        ],
                    })
                    master_solves.append({
                        "kind": "checkpoint",
                        "round": round_index,
                        "solution": str(expanded),
                        "cost": cost,
                        "gain": gain,
                        "time_limit": solve_limit,
                    })
                    if gain > IMPROVEMENT_EPSILON:
                        best_cost = cost
                        best_solution = expanded
                        incumbent = expanded
                        no_improvement = 0
                    else:
                        incumbent = best_solution
                        no_improvement += 1
                except Exception as exc:
                    stats.update({
                        "master_solve": "checkpoint_failed",
                        "master_error": f"{type(exc).__name__}: {exc}",
                    })
                    incumbent = best_solution
        round_stats.append(stats)
        print(
            f"round={round_index} groups={stats['groups_evaluated']} "
            f"master={stats['master_solve']} "
            f"t={time.perf_counter() - started:.2f}s",
            flush=True,
        )

    if enable_ejection and candidates:
        remaining = lower_deadline - time.perf_counter()
        if remaining >= 1.0:
            final_solution = args.output_dir / (
                f"{args.case}_expanded_final.json"
            )
            solve_limit = min(
                final_milp_seconds, max(0.5, remaining - 0.25)
            )
            try:
                expand_pool(
                    base_pool=base_pool,
                    candidates=candidates,
                    output=final_solution,
                    orders=orders,
                    distance=distance,
                    time_limit=solve_limit,
                    mip_gap=args.final_mip_gap,
                    mip_start=best_solution,
                    solver=args.master_solver,
                )
                eq_events.pool_solution(final_solution)
                payload = json.loads(
                    final_solution.read_text(encoding="utf-8")
                )
                cost = float(payload["selected_cost"])
                gain = best_cost - cost
                master_solves.append({
                    "kind": "final",
                    "round": round_index,
                    "solution": str(final_solution),
                    "cost": cost,
                    "gain": gain,
                    "time_limit": solve_limit,
                    "solver_status": payload["solver_status"],
                    "solver_message": payload["solver_message"],
                    "solver_mip_gap": payload["solver_mip_gap"],
                    "solver_elapsed_seconds": payload["elapsed_seconds"],
                })
                if gain > IMPROVEMENT_EPSILON:
                    best_cost = cost
                    best_solution = final_solution
            except Exception as exc:
                master_solves.append({
                    "kind": "final_failed",
                    "round": round_index,
                    "error": f"{type(exc).__name__}: {exc}",
                    "time_limit": solve_limit,
                })

    algorithm_elapsed = time.perf_counter() - started
    audit_started = time.perf_counter()
    audit = strict_audit(
        best_solution, orders, distance, args.route_dll,
        order_limit=args.order_limit,
    )
    audit_elapsed = time.perf_counter() - audit_started
    summary = {
        "method": "MS-HRPR",
        "ablation_mode": args.mode,
        "ablation_description": ABLATION_MODES[args.mode],
        "budget_policy": args.budget_policy,
        "upper_fraction": upper_fraction,
        "case": args.case,
        "time_budget_seconds": args.time_budget,
        "algorithm_elapsed_seconds": algorithm_elapsed,
        "budget_overshoot_seconds": max(
            0.0, algorithm_elapsed - args.time_budget
        ),
        "audit_elapsed_seconds_outside_budget": audit_elapsed,
        "population": args.population,
        "workers": args.workers,
        "active_start_limit": (
            1 if args.mode == "A0_single" else args.active_starts
        ),
        "scheduler_record": (
            str(args.output_dir / "multistart_scheduler.json")
            if args.mode != "A0_single" and args.active_starts > 1
            else None
        ),
        "multi_start_count": len(particle_outputs),
        "particle_results": [str(path) for path in particle_outputs],
        "best_particle_cost": min(
            json.loads(path.read_text(encoding="utf-8"))["best_cost"]
            for path in particle_outputs
        ),
        "initial_route_pool_cost": initial_pool_cost,
        "final_route_pool_cost": audit["strict_cost"] if audit["valid"] else None,
        "improvement_from_route_search": (
            initial_pool_cost - float(audit["strict_cost"]) if audit["valid"] else None
        ),
        "master_schedule": {
            "checkpoint_every": checkpoint_every,
            "checkpoint_milp_time_limit": checkpoint_milp_seconds,
            "checkpoint_mip_gap": args.checkpoint_mip_gap,
            "final_milp_time_limit": final_milp_seconds,
            "final_mip_gap": args.final_mip_gap,
            "solver": args.master_solver,
            "final_reserved_seconds": final_reserve,
        },
        "master_solves": master_solves,
        "rounds": round_stats,
        "final_solution": str(best_solution),
        "strict_audit": audit,
    }
    summary_path = args.output_dir / f"{args.case}_ms_hrpr_summary.json"
    save_final_summary(summary, summary_path)


if __name__ == "__main__":
    main()
