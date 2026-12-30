"""FDPR search results, route-pool operations, and solution checks."""

from __future__ import annotations

import csv
import json
import math
import os
import random
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent
POC_DIR = ROOT / "poc_parallel_eval"
ROUTE_DIR = ROOT / "route_neighborhood_search"
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(ROUTE_DIR))

from parallel_poceval import PocContext  # noqa: E402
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


def run_command(command: list[str], log: Path, timeout: float) -> None:
    with log.open("w", encoding="utf-8") as stream:
        subprocess.run(
            command,
            stdout=stream,
            stderr=subprocess.STDOUT,
            check=True,
            timeout=max(2.0, timeout),
        )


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
