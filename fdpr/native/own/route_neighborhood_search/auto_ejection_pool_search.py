"""Automatically generate fragment ejection-chain route columns."""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import time
from pathlib import Path

from ejection_chain_search import (
    CachedRouteEvaluator,
    Fragment,
    canonical_route,
    parse_route_plan,
    read_order_attributes,
    search_group,
)
from route_eval import RouteEvaluator


def read_solution(path: Path) -> tuple[list[tuple[Fragment, ...]], float]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if "selected_routes" in payload:
        routes = [
            canonical_route(
                {
                    str(order_id): int(quantity)
                    for order_id, quantity in route["items"].items()
                }
            )
            for route in payload["selected_routes"]
        ]
        return routes, float(payload["selected_cost"])
    if "best_cost" in payload:
        return (
            parse_route_plan(path.with_suffix(".txt")),
            float(payload["best_cost"]),
        )
    raise ValueError(
        "solution JSON must contain selected_routes/selected_cost "
        "or best_cost with a matching detail report"
    )


def read_distances(path: Path) -> dict[tuple[str, str], float]:
    distances: dict[tuple[str, str], float] = {}
    with path.open(encoding="gbk", newline="") as file:
        for start, end, value in list(csv.reader(file))[1:]:
            distance = float(value)
            distances[start, end] = distance
            distances[end, start] = distance
    return distances


def pair_features(
    left: tuple[Fragment, ...],
    right: tuple[Fragment, ...],
    attributes: dict[str, dict],
    distances: dict[tuple[str, str], float],
) -> tuple[int, float]:
    left_destinations = {
        attributes[item.order_id]["destination"] for item in left
    }
    right_destinations = {
        attributes[item.order_id]["destination"] for item in right
    }
    shared = len(left_destinations & right_destinations)
    cross_distances = [
        distances.get((left_city, right_city), float("inf"))
        for left_city in left_destinations
        for right_city in right_destinations
    ]
    minimum_distance = min(cross_distances, default=float("inf"))
    return shared, minimum_distance


def generate_groups(
    routes: list[tuple[Fragment, ...]],
    attributes: dict[str, dict],
    distances: dict[tuple[str, str], float],
    group_size: int,
    neighbors: int,
    max_groups: int,
) -> list[tuple[int, ...]]:
    pair_data = {}
    for left in range(len(routes)):
        for right in range(left + 1, len(routes)):
            pair_data[left, right] = pair_features(
                routes[left], routes[right], attributes, distances
            )

    def pair(left: int, right: int) -> tuple[int, float]:
        return pair_data[min(left, right), max(left, right)]

    groups: set[tuple[int, ...]] = set()
    for seed, route in enumerate(routes):
        if len(route) < 2:
            continue
        ranked_neighbors = sorted(
            (index for index in range(len(routes)) if index != seed),
            key=lambda index: (
                -pair(seed, index)[0],
                pair(seed, index)[1],
                -len(routes[index]),
                index,
            ),
        )[:neighbors]
        for selected in itertools.combinations(
            ranked_neighbors, group_size - 1
        ):
            groups.add(tuple(sorted((seed, *selected))))

    def group_score(group: tuple[int, ...]) -> tuple:
        pair_values = [
            pair(left, right)
            for position, left in enumerate(group)
            for right in group[position + 1 :]
        ]
        shared_pairs = sum(shared > 0 for shared, _ in pair_values)
        shared_total = sum(shared for shared, _ in pair_values)
        finite_distance = sum(
            distance if distance != float("inf") else 1e9
            for _, distance in pair_values
        )
        flexibility = sum(max(0, len(routes[index]) - 1) for index in group)
        return (
            -shared_pairs,
            -shared_total,
            finite_distance,
            -flexibility,
            group,
        )

    return sorted(groups, key=group_score)[:max_groups]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--solution-json", type=Path, required=True)
    parser.add_argument("--orders", type=Path, required=True)
    parser.add_argument("--distance", type=Path, required=True)
    parser.add_argument("--dll", type=Path, required=True)
    parser.add_argument("--group-size", type=int, default=4)
    parser.add_argument("--neighbors", type=int, default=6)
    parser.add_argument("--max-groups", type=int, default=40)
    parser.add_argument("--beam-width", type=int, default=None,
                        help="deprecated compatibility option; ignored, all feasible distinct states are retained")
    parser.add_argument("--anchor-choices", type=int, default=2)
    parser.add_argument("--anchor-variants", type=int, default=8)
    parser.add_argument("--random-orders", type=int, default=2)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    if args.group_size < 3 or args.group_size > 5:
        raise ValueError("group-size must be between 3 and 5")

    routes, reported_cost = read_solution(args.solution_json)
    attributes = read_order_attributes(args.orders)
    distances = read_distances(args.distance)
    groups = generate_groups(
        routes,
        attributes,
        distances,
        args.group_size,
        args.neighbors,
        args.max_groups,
    )
    if not groups:
        raise ValueError("no candidate groups generated")

    import random

    rng = random.Random(args.seed)
    started = time.perf_counter()
    with RouteEvaluator(args.dll, args.distance, args.orders) as evaluator:
        cached = CachedRouteEvaluator(evaluator)
        evaluated_base = [cached.evaluate(route) for route in routes]
        if any(route is None for route in evaluated_base):
            raise ValueError("the source solution contains an infeasible route")
        audited_cost = sum(route.cost for route in evaluated_base if route)
        if abs(audited_cost - reported_cost) > 0.1:
            raise ValueError(
                f"source cost audit mismatch: {audited_cost - reported_cost}"
            )

        results = []
        for index, group in enumerate(groups, 1):
            result = search_group(
                routes,
                group,
                attributes,
                cached,
                args.beam_width,
                args.anchor_choices,
                args.anchor_variants,
                args.random_orders,
                rng,
            )
            results.append(result)
            print(
                f"group={index}/{len(groups)} routes={group} "
                f"improvement={result['improvement']:.4f} "
                f"route_calls={cached.calls}",
                flush=True,
            )
        elapsed = time.perf_counter() - started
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
                    route
                    for route in cached.cache.values()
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

    ranked_results = sorted(
        results, key=lambda result: -result["improvement"]
    )
    output = {
        "method": "automatic_fragment_ejection_chain_columns",
        "solution_json": str(args.solution_json),
        "reported_source_cost": reported_cost,
        "audited_source_cost": audited_cost,
        "source_route_count": len(routes),
        "group_size": args.group_size,
        "neighbors": args.neighbors,
        "max_groups": args.max_groups,
        "beam_width": None,
        "state_retention": "all_feasible_unique",
        "ignored_legacy_beam_width": args.beam_width,
        "anchor_choices": args.anchor_choices,
        "anchor_variants": args.anchor_variants,
        "random_orders": args.random_orders,
        "seed": args.seed,
        "elapsed_seconds": elapsed,
        "route_eval_calls": cached.calls,
        "route_eval_cache_hits": cached.cache_hits,
        "skyline_attempts": cached.skyline_attempts,
        "candidate_group_count": len(groups),
        "improving_group_count": sum(
            result["improvement"] > 1e-7 for result in results
        ),
        "best_group": ranked_results[0],
        "top_groups": ranked_results[:20],
        "candidate_routes": candidate_routes,
    }
    args.output.write_text(
        json.dumps(output, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    lines = [
        "AUTOMATIC FRAGMENT EJECTION-CHAIN REPORT",
        f"Source cost           : {audited_cost:.4f}",
        f"Source routes         : {len(routes)}",
        f"Groups evaluated      : {len(groups)}",
        f"Improving groups      : {output['improving_group_count']}",
        f"Best group            : {ranked_results[0]['group_indices']}",
        f"Best group gain       : {ranked_results[0]['improvement']:.4f}",
        f"Candidate routes      : {len(candidate_routes)}",
        f"Route evaluations     : {cached.calls}",
        f"Route cache hits      : {cached.cache_hits}",
        f"Skyline attempts      : {cached.skyline_attempts}",
        f"Elapsed seconds       : {elapsed:.4f}",
        "",
        "TOP GROUPS",
    ]
    for result in ranked_results[:20]:
        lines.append(
            f"group={result['group_indices']} "
            f"baseline={result['baseline_cost']:.4f} "
            f"best={result['best_cost']:.4f} "
            f"gain={result['improvement']:.4f}"
        )
    args.report.write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    main()
