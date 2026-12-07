"""Fragment-level multi-route ruin-and-recreate with strict route evaluation.

The search moves whole decoded fragments between a small group of routes.
Intermediate partial states may be more expensive; only the final group cost
is compared with the incumbent.  Route membership is evaluated by route_eval
using all vehicle types and the frozen skyline packer.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import random
import re
import time
from dataclasses import dataclass
from pathlib import Path

from route_eval import RouteEvalError, RouteEvaluator


ROUTE_RE = re.compile(
    r"^route=(\d+) vehicle=([^ ]+) orders=(\d+) wt=(\d+)% "
    r"area=(\d+)% \[(.*)\]$"
)
ITEM_RE = re.compile(r"([A-Za-z0-9_][A-Za-z0-9_.:-]*)x(\d+)")


@dataclass(frozen=True)
class Fragment:
    order_id: str
    quantity: int


@dataclass
class EvaluatedRoute:
    items: tuple[Fragment, ...]
    cost: float
    distance: float
    vehicle: float
    packing_order: list[tuple[str, int]]
    skyline_attempts: int


@dataclass
class SearchState:
    routes: tuple[tuple[Fragment, ...], ...]
    cost: float


def canonical_route(items: dict[str, int] | list[Fragment]) -> tuple[Fragment, ...]:
    if isinstance(items, dict):
        pairs = items.items()
    else:
        pairs = ((fragment.order_id, fragment.quantity) for fragment in items)
    return tuple(
        Fragment(order_id, int(quantity))
        for order_id, quantity in sorted(pairs)
        if int(quantity) > 0
    )


def canonical_state(
    routes: list[dict[str, int] | tuple[Fragment, ...]],
) -> tuple[tuple[Fragment, ...], ...]:
    canonical = [
        canonical_route(route if isinstance(route, dict) else list(route))
        for route in routes
    ]
    return tuple(sorted(canonical, key=lambda route: tuple(
        (fragment.order_id, fragment.quantity) for fragment in route
    )))


def parse_route_plan(detail_path: Path) -> list[tuple[Fragment, ...]]:
    routes: list[tuple[Fragment, ...]] = []
    for line in detail_path.read_text(encoding="gbk").splitlines():
        match = ROUTE_RE.match(line.strip())
        if not match:
            continue
        items: dict[str, int] = {}
        item_pairs = ITEM_RE.findall(match.group(6))
        for order_id, quantity_text in item_pairs:
            items[order_id] = items.get(order_id, 0) + int(quantity_text)
        if len(item_pairs) != int(match.group(3)):
            raise ValueError(f"route item count mismatch: {line}")
        routes.append(canonical_route(items))
    if not routes:
        raise ValueError(f"no routes parsed from {detail_path}")
    return routes


def read_order_attributes(path: Path) -> dict[str, dict]:
    with path.open(encoding="gbk", newline="") as file:
        rows = list(csv.reader(file))[1:]
    return {
        row[0]: {
            "quantity": int(row[5]),
            "weight_per_pallet": float(row[7]),
            "area_per_pallet": float(row[8]) * float(row[9]),
            "destination": row[3],
        }
        for row in rows
    }


class CachedRouteEvaluator:
    def __init__(self, evaluator: RouteEvaluator) -> None:
        self.evaluator = evaluator
        self.cache: dict[tuple[Fragment, ...], EvaluatedRoute | None] = {}
        self.calls = 0
        self.cache_hits = 0
        self.skyline_attempts = 0

    def evaluate(
        self, items: dict[str, int] | tuple[Fragment, ...]
    ) -> EvaluatedRoute | None:
        key = canonical_route(items if isinstance(items, dict) else list(items))
        if not key:
            return EvaluatedRoute(key, 0.0, 0.0, 0.0, [], 0)
        if key in self.cache:
            self.cache_hits += 1
            return self.cache[key]
        self.calls += 1
        try:
            result = self.evaluator.evaluate(
                [(fragment.order_id, fragment.quantity) for fragment in key],
                enumerate_packing_orders=True,
            )
            route = EvaluatedRoute(
                key,
                float(result["cost"]),
                float(result["distance"]),
                float(result["vehicle"]),
                list(result["packing_order"]),
                int(result["skyline_attempts"]),
            )
            self.skyline_attempts += route.skyline_attempts
            self.cache[key] = route
            return route
        except RouteEvalError:
            self.cache[key] = None
            return None


def fragment_size(fragment: Fragment, attributes: dict[str, dict]) -> float:
    data = attributes[fragment.order_id]
    weight_fraction = (
        fragment.quantity * data["weight_per_pallet"] / 27000.0
    )
    area_fraction = (
        fragment.quantity * data["area_per_pallet"] / (16.1 * 2.5)
    )
    return max(weight_fraction, area_fraction)


def anchor_variants(
    routes: list[tuple[Fragment, ...]],
    attributes: dict[str, dict],
    choices_per_route: int,
    max_variants: int,
    rng: random.Random,
) -> list[tuple[tuple[Fragment, ...], ...]]:
    choices: list[list[tuple[Fragment, ...]]] = []
    for route in routes:
        ranked = sorted(
            route,
            key=lambda fragment: (
                -fragment_size(fragment, attributes),
                fragment.order_id,
            ),
        )
        route_choices = [(fragment,) for fragment in ranked[:choices_per_route]]
        if len(route) <= 2:
            route_choices.append(tuple())
        choices.append(route_choices)

    products = list(itertools.product(*choices))
    rng.shuffle(products)
    # Current FDPR rule: retain every anchor combination.
    return products


def insertion_orders(
    fragments: list[Fragment],
    attributes: dict[str, dict],
    random_orders: int,
    rng: random.Random,
) -> list[list[Fragment]]:
    candidates = [
        sorted(
            fragments,
            key=lambda fragment: (
                -fragment_size(fragment, attributes),
                fragment.order_id,
            ),
        ),
        sorted(
            fragments,
            key=lambda fragment: (
                fragment_size(fragment, attributes),
                fragment.order_id,
            ),
        ),
        sorted(
            fragments,
            key=lambda fragment: (-fragment.quantity, fragment.order_id),
        ),
        sorted(
            fragments,
            key=lambda fragment: (fragment.quantity, fragment.order_id),
        ),
    ]
    for _ in range(random_orders):
        candidate = fragments[:]
        rng.shuffle(candidate)
        candidates.append(candidate)
    unique: list[list[Fragment]] = []
    seen: set[tuple[Fragment, ...]] = set()
    for candidate in candidates:
        key = tuple(candidate)
        if key not in seen:
            seen.add(key)
            unique.append(candidate)
    return unique


def insert_fragment(
    route: tuple[Fragment, ...], fragment: Fragment
) -> tuple[Fragment, ...] | None:
    items = {item.order_id: item.quantity for item in route}
    if fragment.order_id not in items and len(items) >= 4:
        return None
    items[fragment.order_id] = (
        items.get(fragment.order_id, 0) + fragment.quantity
    )
    return canonical_route(items)


def beam_recreate(
    anchors: tuple[tuple[Fragment, ...], ...],
    removed: list[Fragment],
    order: list[Fragment],
    route_evaluator: CachedRouteEvaluator,
    beam_width: int | None,
) -> SearchState | None:
    # Legacy beam_width is accepted for caller compatibility and ignored.
    # Keep every feasible distinct state; sorting only preserves traversal order.
    evaluated_anchors = [route_evaluator.evaluate(route) for route in anchors]
    if any(route is None for route in evaluated_anchors):
        return None
    initial_routes = canonical_state(list(anchors))
    initial_cost = sum(route.cost for route in evaluated_anchors if route)
    beam = [SearchState(initial_routes, initial_cost)]

    for fragment in order:
        next_states: dict[tuple[tuple[Fragment, ...], ...], SearchState] = {}
        for state in beam:
            for route_index, route in enumerate(state.routes):
                candidate_route = insert_fragment(route, fragment)
                if candidate_route is None:
                    continue
                evaluated = route_evaluator.evaluate(candidate_route)
                if evaluated is None:
                    continue
                previous = route_evaluator.evaluate(route)
                assert previous is not None
                candidate_routes = list(state.routes)
                candidate_routes[route_index] = candidate_route
                canonical = canonical_state(candidate_routes)
                candidate_cost = state.cost - previous.cost + evaluated.cost
                incumbent = next_states.get(canonical)
                if incumbent is None or candidate_cost < incumbent.cost:
                    next_states[canonical] = SearchState(
                        canonical, candidate_cost
                    )
        if not next_states:
            return None
        beam = sorted(
            next_states.values(),
            key=lambda state: (
                state.cost,
                tuple(
                    tuple(
                        (fragment.order_id, fragment.quantity)
                        for fragment in route
                    )
                    for route in state.routes
                ),
            ),
        )
    return min(beam, key=lambda state: state.cost)


def search_group(
    all_routes: list[tuple[Fragment, ...]],
    group_indices: tuple[int, ...],
    attributes: dict[str, dict],
    route_evaluator: CachedRouteEvaluator,
    beam_width: int | None,
    choices_per_route: int,
    max_anchor_variants: int,
    random_orders: int,
    rng: random.Random,
) -> dict:
    group_routes = [all_routes[index] for index in group_indices]
    baseline_evaluated = [
        route_evaluator.evaluate(route) for route in group_routes
    ]
    if any(route is None for route in baseline_evaluated):
        raise ValueError("input group contains an infeasible route")
    baseline_cost = sum(route.cost for route in baseline_evaluated if route)
    fragments = [
        fragment for route in group_routes for fragment in route
    ]

    best = SearchState(canonical_state(group_routes), baseline_cost)
    evaluated_variants = 0
    for anchors in anchor_variants(
        group_routes,
        attributes,
        choices_per_route,
        max_anchor_variants,
        rng,
    ):
        anchor_counts = {
            fragment: sum(fragment in route for route in anchors)
            for fragment in fragments
        }
        removed = fragments[:]
        for anchor_route in anchors:
            for anchor in anchor_route:
                removed.remove(anchor)
        for order in insertion_orders(
            removed, attributes, random_orders, rng
        ):
            evaluated_variants += 1
            result = beam_recreate(
                anchors,
                removed,
                order,
                route_evaluator,
                beam_width,
            )
            if result is not None and result.cost + 1e-7 < best.cost:
                best = result

    route_records = []
    for route in best.routes:
        evaluated = route_evaluator.evaluate(route)
        assert evaluated is not None
        if not route:
            continue
        route_records.append(
            {
                "items": {
                    fragment.order_id: fragment.quantity
                    for fragment in route
                },
                "cost": evaluated.cost,
                "distance": evaluated.distance,
                "vehicle": evaluated.vehicle,
                "packing_order": evaluated.packing_order,
                "skyline_attempts": evaluated.skyline_attempts,
            }
        )
    return {
        "group_indices": list(group_indices),
        "baseline_cost": baseline_cost,
        "best_cost": best.cost,
        "improvement": baseline_cost - best.cost,
        "evaluated_variants": evaluated_variants,
        "routes": route_records,
    }


def search_group_exact_pair(
    all_routes: list[tuple[Fragment, ...]],
    group_indices: tuple[int, ...],
    attributes: dict[str, dict],
    route_evaluator: CachedRouteEvaluator,
    beam_width: int | None,
    choices_per_route: int,
    max_anchor_variants: int,
    random_orders: int,
    rng: random.Random,
) -> dict:
    """Find the cheapest feasible one/two-route repartition of two routes.

    Exactness is conditional on the existing route evaluator: every unordered
    bipartition of the fixed fragments is tested, while vehicle choice, route
    distance and loading feasibility retain the production evaluator's rules.
    """
    if len(group_indices) != 2:
        raise ValueError("exact_pair requires exactly two source routes")
    group_routes = [all_routes[index] for index in group_indices]
    baseline_evaluated = [route_evaluator.evaluate(route) for route in group_routes]
    if any(route is None for route in baseline_evaluated):
        raise ValueError("input group contains an infeasible route")
    baseline_cost = sum(route.cost for route in baseline_evaluated if route)
    fragments = sorted(
        (fragment for route in group_routes for fragment in route),
        key=lambda fragment: (fragment.order_id, fragment.quantity),
    )
    if not fragments or len(fragments) > 8:
        raise ValueError("exact_pair expects 1-8 fixed fragments")
    if len({fragment.order_id for fragment in fragments}) != len(fragments):
        raise ValueError("a fixed order occurs in both selected routes")

    best = SearchState(canonical_state(group_routes), baseline_cost)
    partitions_considered = 0
    feasible_partitions = 0
    # Fix the first fragment in the left route to remove left/right symmetry.
    for mask in range(1 << (len(fragments) - 1)):
        left = [fragments[0]]
        right: list[Fragment] = []
        for offset, fragment in enumerate(fragments[1:]):
            (left if mask & (1 << offset) else right).append(fragment)
        if len(left) > 4 or len(right) > 4:
            continue
        partitions_considered += 1
        left_route = canonical_route(left)
        right_route = canonical_route(right)
        left_eval = route_evaluator.evaluate(left_route)
        if left_eval is None:
            continue
        right_eval = route_evaluator.evaluate(right_route)
        if right_eval is None:
            continue
        feasible_partitions += 1
        routes = canonical_state([left_route, right_route])
        cost = left_eval.cost + right_eval.cost
        if cost + 1e-7 < best.cost:
            best = SearchState(routes, cost)

    route_records = []
    for route in best.routes:
        if not route:
            continue
        evaluated = route_evaluator.evaluate(route)
        assert evaluated is not None
        route_records.append({
            "items": {fragment.order_id: fragment.quantity for fragment in route},
            "cost": evaluated.cost,
            "distance": evaluated.distance,
            "vehicle": evaluated.vehicle,
            "packing_order": evaluated.packing_order,
            "skyline_attempts": evaluated.skyline_attempts,
        })
    return {
        "group_indices": list(group_indices),
        "baseline_cost": baseline_cost,
        "best_cost": best.cost,
        "improvement": baseline_cost - best.cost,
        "evaluated_variants": partitions_considered,
        "feasible_partitions": feasible_partitions,
        "routes": route_records,
    }


def parse_group(text: str) -> tuple[int, ...]:
    values = tuple(int(value) for value in text.split(","))
    if len(values) < 2 or len(values) > 5 or len(set(values)) != len(values):
        raise argparse.ArgumentTypeError(
            "group must contain 2-5 distinct comma-separated route indices"
        )
    return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-json", type=Path, required=True)
    parser.add_argument("--orders", type=Path, required=True)
    parser.add_argument("--distance", type=Path, required=True)
    parser.add_argument("--dll", type=Path, required=True)
    parser.add_argument("--group", type=parse_group, action="append", required=True)
    parser.add_argument("--beam-width", type=int, default=None,
                        help="deprecated compatibility option; ignored, all feasible distinct states are retained")
    parser.add_argument("--anchor-choices", type=int, default=2)
    parser.add_argument("--anchor-variants", type=int, default=24)
    parser.add_argument("--random-orders", type=int, default=8)
    parser.add_argument(
        "--include-candidate-routes",
        action="store_true",
        help="store every feasible route evaluated during the beam search",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    source_result = json.loads(args.input_json.read_text(encoding="utf-8"))
    routes = parse_route_plan(args.input_json.with_suffix(".txt"))
    attributes = read_order_attributes(args.orders)
    rng = random.Random(args.seed)
    started = time.perf_counter()
    with RouteEvaluator(args.dll, args.distance, args.orders) as evaluator:
        cached = CachedRouteEvaluator(evaluator)
        results = []
        for group in args.group:
            if min(group) < 0 or max(group) >= len(routes):
                raise ValueError(f"group route index out of range: {group}")
            results.append(
                search_group(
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
            )
        elapsed = time.perf_counter() - started

    best = max(results, key=lambda result: result["improvement"])
    payload = {
        "method": "fragment_ejection_chain_all_states",
        "source_json": str(args.input_json),
        "source_cost": float(source_result["best_cost"]),
        "source_route_count": len(routes),
        "seed": args.seed,
        "beam_width": None,
        "state_retention": "all_feasible_unique",
        "ignored_legacy_beam_width": args.beam_width,
        "anchor_choices": args.anchor_choices,
        "anchor_variants": args.anchor_variants,
        "random_orders": args.random_orders,
        "elapsed_seconds": elapsed,
        "route_eval_calls": cached.calls,
        "route_eval_cache_hits": cached.cache_hits,
        "skyline_attempts": cached.skyline_attempts,
        "results": results,
        "best_group": best,
        "improved_total_cost": (
            float(source_result["best_cost"]) - best["improvement"]
        ),
    }
    if args.include_candidate_routes:
        payload["candidate_routes"] = [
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
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    lines = [
        "FRAGMENT EJECTION-CHAIN REPORT",
        f"Source cost          : {payload['source_cost']:.4f}",
        f"Source routes        : {len(routes)}",
        f"Best group           : {best['group_indices']}",
        f"Group baseline       : {best['baseline_cost']:.4f}",
        f"Group best           : {best['best_cost']:.4f}",
        f"Improvement          : {best['improvement']:.4f}",
        f"Improved total       : {payload['improved_total_cost']:.4f}",
        f"Elapsed seconds      : {elapsed:.4f}",
        f"Route evaluations    : {cached.calls}",
        f"Route cache hits     : {cached.cache_hits}",
        f"Skyline attempts     : {cached.skyline_attempts}",
        "",
        "BEST ROUTES",
    ]
    for index, route in enumerate(best["routes"]):
        items = ", ".join(
            f"{order_id}x{quantity}"
            for order_id, quantity in route["items"].items()
        )
        packing = ", ".join(
            f"{order_id}x{quantity}"
            for order_id, quantity in route["packing_order"]
        )
        lines.append(
            f"route={index} vehicle={route['vehicle']:g} "
            f"cost={route['cost']:.4f} [{items}] "
            f"packing=[{packing}]"
        )
    args.report.write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
