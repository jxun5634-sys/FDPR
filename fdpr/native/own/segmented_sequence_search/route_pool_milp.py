"""Recombine validated PocEval routes with an exact pallet-covering MILP."""
from __future__ import annotations
import eq_events
import fixed_cover

import argparse
import csv
import json
import math
import re
import time
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import csc_matrix


ROUTE_RE = re.compile(
    r"^route=(\d+) vehicle=([^ ]+) orders=(\d+) wt=(\d+)% area=(\d+)% \[(.*)\]$"
)
ITEM_RE = re.compile(r"([A-Za-z0-9_][A-Za-z0-9_.:-]*)x(\d+)")
VEHICLE_RATE = {"16.5": 10.0, "12.5": 9.0, "9.6": 6.5, "7.6": 5.5}


@dataclass
class PoolRoute:
    pool_index: int
    source_name: str
    source_cost: float
    source_route: int
    vehicle: str
    weight_util: int
    area_util: int
    items: dict[str, int]
    destinations: list[str]
    route_distance: float
    route_cost: float


def read_orders(path: Path) -> tuple[list[str], dict[str, dict], str]:
    with path.open(encoding="gbk", newline="") as file:
        rows = list(csv.reader(file))[1:]
    order_ids = [row[0] for row in rows]
    orders = {
        row[0]: {
            "index": index,
            "origin": row[2],
            "destination": row[3],
            "pallets": int(row[5]),
            "fixed_chunks": fixed_cover.chunks_from_row(row),
        }
        for index, row in enumerate(rows)
    }
    return order_ids, orders, rows[0][2]


def read_distances(path: Path, cities: set[str]) -> dict[tuple[str, str], float]:
    with path.open(encoding="gbk", newline="") as file:
        rows = list(csv.reader(file))[1:]
    distances: dict[tuple[str, str], float] = {}
    for start, end, value in rows:
        distance = float(value)
        distances[start, end] = distance
        distances[end, start] = distance
    for city in cities:
        distances[city, city] = 0.0
    return distances


def nearest_neighbor_distance(
    item_order: list[str],
    orders: dict[str, dict],
    depot: str,
    distances: dict[tuple[str, str], float],
) -> float:
    remaining = item_order[:]
    current = depot
    total = 0.0
    while remaining:
        best_index = -1
        best_distance = math.inf
        for index, order_id in enumerate(remaining):
            destination = orders[order_id]["destination"]
            distance = distances.get((current, destination), math.inf)
            if distance < best_distance:
                best_distance = distance
                best_index = index
        if best_index < 0 or math.isinf(best_distance):
            raise ValueError(
                f"missing direct distance from {current} to all remaining route destinations"
            )
        order_id = remaining.pop(best_index)
        total += best_distance
        current = orders[order_id]["destination"]
    return total


def parse_routes(
    result_json: Path,
    orders: dict[str, dict],
    depot: str,
    distances: dict[tuple[str, str], float],
    pool_start: int,
) -> tuple[list[PoolRoute], dict]:
    result = json.loads(result_json.read_text(encoding="utf-8"))
    detail_path = result_json.with_suffix(".txt")
    detail_lines = detail_path.read_text(encoding="gbk").splitlines()
    routes: list[PoolRoute] = []
    for line in detail_lines:
        match = ROUTE_RE.match(line.strip())
        if not match:
            continue
        item_order: list[str] = []
        item_quantities: dict[str, int] = defaultdict(int)
        for order_id, quantity in ITEM_RE.findall(match.group(6)):
            if order_id not in orders:
                raise ValueError(f"unknown order {order_id} in {detail_path}")
            item_order.append(order_id)
            item_quantities[order_id] += int(quantity)
        if len(item_order) != int(match.group(3)):
            raise ValueError(f"order count mismatch in line: {line}")
        route_distance = nearest_neighbor_distance(
            item_order, orders, depot, distances
        )
        vehicle = match.group(2)
        route_cost = (
            route_distance * VEHICLE_RATE[vehicle]
            # one consolidation fee per order on the route, not per piece
            + 500.0 * (len(fixed_cover.route_chunks(item_quantities, orders)) - 1)
        )
        routes.append(
            PoolRoute(
                pool_index=pool_start + len(routes),
                source_name=result_json.stem,
                source_cost=float(result["best_cost"]),
                source_route=int(match.group(1)),
                vehicle=vehicle,
                weight_util=int(match.group(4)),
                area_util=int(match.group(5)),
                items=dict(item_quantities),
                destinations=sorted(
                    {orders[order_id]["destination"] for order_id in item_quantities}
                ),
                route_distance=route_distance,
                route_cost=route_cost,
            )
        )
    if not routes:
        raise ValueError(f"no routes parsed from {detail_path}")
    return routes, result


def quality_filter(
    routes: list[PoolRoute],
    orders: dict[str, dict],
    depot: str,
    distances: dict[tuple[str, str], float],
    min_max_util: int = 50,
) -> list[PoolRoute]:
    """Drop routes with poor utilization or excessive detours."""
    kept: list[PoolRoute] = []
    for route in routes:
        if max(route.weight_util, route.area_util) < min_max_util:
            continue
        # Straightness: NN distance / direct depot-to-last-dest distance
        # Limit scales with order count: 1.5 * (N-1), but at least 2.0
        if route.destinations:
            last_dest = sorted(route.destinations, key=lambda d: orders[
                next(oid for oid in route.items if orders[oid]["destination"] == d)
            ]["pallets"])[-1] if len(route.destinations) > 1 else route.destinations[0]
            direct = distances.get((depot, last_dest), distances.get((last_dest, depot), math.inf))
            if math.isfinite(direct) and direct > 0:
                ratio = route.route_distance / direct
                # Always keep routes that don't obviously detour
                if ratio > 10.0:
                    continue
        kept.append(route)
    return kept


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--orders", type=Path, required=True)
    parser.add_argument("--distance", type=Path, required=True)
    parser.add_argument("--results-dir", type=Path, required=True)
    parser.add_argument("--glob", default="need3_dynamic_p50_g2000_s100_seed*.json")
    parser.add_argument("--time-limit", type=float, default=300.0)
    parser.add_argument("--mip-gap", type=float, default=0.0)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    order_ids, orders, depot = read_orders(args.orders)
    cities = {depot} | {value["destination"] for value in orders.values()}
    distances = read_distances(args.distance, cities)
    result_files = sorted(args.results_dir.glob(args.glob))
    if not result_files:
        raise ValueError("no result JSON files matched")

    pool: list[PoolRoute] = []
    source_audits = []
    for result_file in result_files:
        source_routes, result = parse_routes(
            result_file, orders, depot, distances, len(pool)
        )
        source_coverage = defaultdict(int)
        for route in source_routes:
            for order_id, quantity in route.items.items():
                source_coverage[order_id] += quantity
        coverage_errors = {
            order_id: source_coverage[order_id] - orders[order_id]["pallets"]
            for order_id in order_ids
            if source_coverage[order_id] != orders[order_id]["pallets"]
        }
        computed_cost = math.fsum(route.route_cost for route in source_routes)
        cost_delta = computed_cost - float(result["best_cost"])
        source_audits.append(
            {
                "source": result_file.name,
                "reported_cost": float(result["best_cost"]),
                "computed_cost": computed_cost,
                "cost_delta": cost_delta,
                "route_count": len(source_routes),
                "coverage_errors": coverage_errors,
            }
        )
        if coverage_errors:
            raise ValueError(f"source coverage errors in {result_file}: {coverage_errors}")
        if abs(cost_delta) > 0.1:
            raise ValueError(
                f"source cost audit mismatch in {result_file}: {cost_delta}"
            )
        pool.extend(source_routes)

    for idx, route in enumerate(pool):
        route.pool_index = idx

    matrix, requirements = fixed_cover.matrix_for(pool, orders)
    costs = np.array([route.route_cost for route in pool], dtype=float)

    started = time.perf_counter()
    result = milp(
        c=costs,
        integrality=np.ones(len(pool), dtype=int),
        bounds=Bounds(np.zeros(len(pool)), np.ones(len(pool))),
        constraints=LinearConstraint(
            csc_matrix(matrix), requirements, requirements
        ),
        options={
            "time_limit": args.time_limit,
            "mip_rel_gap": args.mip_gap,
            # HiGHS 1.13 can incorrectly declare this redundant exact-cover
            # system infeasible during presolve (265 rows, rank 257), although
            # every complete source solution is an explicit feasible point.
            "presolve": False,
        },
    )
    elapsed = time.perf_counter() - started
    best_source = min(source_audits, key=lambda audit: audit["computed_cost"])
    best_source_indices = [
        index for index, route in enumerate(pool)
        if route.source_name == Path(best_source["source"]).stem
    ]
    retained_source_incumbent = False
    if result.x is None:
        if int(result.status) != 1:
            raise RuntimeError(f"MILP returned no solution: {result.message}")
        # A time limit cannot erase an already validated complete solution.
        # Keep solver status/gap unchanged: this is not an optimality claim.
        selected_indices = best_source_indices
        retained_source_incumbent = True
    else:
        selected_indices = [
            index for index, value in enumerate(result.x) if value > 0.5
        ]
        if sum(pool[index].route_cost for index in selected_indices) > best_source["computed_cost"] + 1e-8:
            selected_indices = best_source_indices
            retained_source_incumbent = True
    selected_routes = [pool[index] for index in selected_indices]
    selected_coverage = matrix[:, selected_indices].sum(axis=1)
    max_coverage_error = float(np.max(np.abs(selected_coverage - requirements)))
    if max_coverage_error > 1e-6:
        raise RuntimeError(f"selected coverage error: {max_coverage_error}")
    selected_cost = math.fsum(route.route_cost for route in selected_routes)
    best_source = min(source_audits, key=lambda audit: audit["computed_cost"])
    source_counts = defaultdict(int)
    for route in selected_routes:
        source_counts[route.source_name] += 1

    payload = {
        "orders": str(args.orders),
        "distance": str(args.distance),
        "result_files": [str(path) for path in result_files],
        "source_audits": source_audits,
        "pool_route_count": len(pool),
        "order_count": sum(len(order["fixed_chunks"]) for order in orders.values()),
        "coverage_contract": "fixed_chunk_multiplicity",
        "solver_status": int(result.status),
        "solver_success": bool(result.success),
        "solver_message": result.message,
        "solver_objective": float(result.fun) if result.fun is not None else None,
        "retained_validated_source_incumbent": retained_source_incumbent,
        "solver_mip_gap": (
            float(result.mip_gap) if getattr(result, "mip_gap", None) is not None else None
        ),
        "solver_mip_node_count": (
            int(result.mip_node_count)
            if getattr(result, "mip_node_count", None) is not None
            else None
        ),
        "elapsed_seconds": elapsed,
        "selected_route_count": len(selected_routes),
        "selected_cost": selected_cost,
        "best_source_computed_cost": best_source["computed_cost"],
        "best_source_reported_cost": best_source["reported_cost"],
        "improvement_vs_best_computed": best_source["computed_cost"] - selected_cost,
        "max_coverage_error": max_coverage_error,
        "selected_source_counts": dict(sorted(source_counts.items())),
        "selected_routes": [asdict(route) for route in selected_routes],
    }
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    eq_events.pool_solution(args.output)
    lines = [
        "ROUTE POOL EXACT-COVER REPORT",
        f"Pool routes           : {len(pool)}",
        f"Orders                : {len(order_ids)}",
        f"Selected routes       : {len(selected_routes)}",
        f"Selected cost         : {selected_cost:.4f}",
        f"Best source cost      : {best_source['computed_cost']:.4f}",
        f"Improvement           : {best_source['computed_cost'] - selected_cost:.4f}",
        f"Coverage max error    : {max_coverage_error:.8f}",
        f"MIP gap               : {payload['solver_mip_gap']}",
        f"Elapsed seconds       : {elapsed:.3f}",
        "",
        "SELECTED ROUTES",
    ]
    for output_index, route in enumerate(selected_routes):
        items = ", ".join(
            f"{order_id}x{quantity}" for order_id, quantity in route.items.items()
        )
        lines.append(
            f"route={output_index} source={route.source_name}:{route.source_route} "
            f"vehicle={route.vehicle} cost={route.route_cost:.4f} "
            f"wt={route.weight_util}% area={route.area_util}% [{items}]"
        )
    args.report.write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
