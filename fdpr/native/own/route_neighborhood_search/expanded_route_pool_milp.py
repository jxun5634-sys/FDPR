"""Exact pallet-covering MILP over historical and newly generated routes."""

from __future__ import annotations
import fixed_cover

import argparse
import importlib.util
import json
import math
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import csc_matrix


@dataclass
class RouteColumn:
    source: str
    source_route: int
    vehicle: str
    items: dict[str, int]
    route_distance: float
    route_cost: float
    packing_order: list[list]


def load_route_pool_module():
    path = (
        Path(__file__).resolve().parents[1]
        / "segmented_sequence_search"
        / "route_pool_milp.py"
    )
    spec = importlib.util.spec_from_file_location("base_route_pool", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def route_signature(items: dict[str, int]) -> tuple[tuple[str, int], ...]:
    return tuple(sorted((str(key), int(value)) for key, value in items.items()))


def build_mip_start(
    solution_path: Path,
    columns: list[RouteColumn],
    matrix: np.ndarray,
    requirements: np.ndarray,
) -> tuple[np.ndarray | None, dict]:
    """Map a previously feasible route solution onto the expanded columns."""
    try:
        payload = json.loads(solution_path.read_text(encoding="utf-8"))
        selected_routes = payload["selected_routes"]
    except (OSError, KeyError, TypeError, json.JSONDecodeError) as exc:
        return None, {
            "path": str(solution_path),
            "accepted": False,
            "reason": f"cannot read incumbent: {exc}",
        }

    indices_by_signature: dict[
        tuple[tuple[str, int], ...], list[int]
    ] = {}
    for index, column in enumerate(columns):
        indices_by_signature.setdefault(
            route_signature(column.items), []
        ).append(index)
    for indices in indices_by_signature.values():
        indices.sort(key=lambda index: columns[index].route_cost)

    start = np.zeros(len(columns), dtype=float)
    missing: list[tuple[tuple[str, int], ...]] = []
    used_per_signature: dict[tuple[tuple[str, int], ...], int] = {}
    for route in selected_routes:
        signature = route_signature(route["items"])
        occurrence = used_per_signature.get(signature, 0)
        available = indices_by_signature.get(signature, [])
        if occurrence >= len(available):
            missing.append(signature)
            continue
        start[available[occurrence]] = 1.0
        used_per_signature[signature] = occurrence + 1

    if missing:
        return None, {
            "path": str(solution_path),
            "accepted": False,
            "reason": "incumbent route signatures are absent from the pool",
            "missing_signature_count": len(missing),
        }
    coverage_error = float(np.max(np.abs(matrix @ start - requirements)))
    if coverage_error > 1e-6:
        return None, {
            "path": str(solution_path),
            "accepted": False,
            "reason": "mapped incumbent does not satisfy exact coverage",
            "max_coverage_error": coverage_error,
        }
    return start, {
        "path": str(solution_path),
        "accepted": True,
        "selected_route_count": int(np.sum(start)),
        "cost": float(
            math.fsum(
                columns[index].route_cost
                for index, value in enumerate(start)
                if value > 0.5
            )
        ),
        "max_coverage_error": coverage_error,
    }


def solve_with_scipy(
    *,
    costs: np.ndarray,
    matrix: np.ndarray,
    requirements: np.ndarray,
    time_limit: float,
    mip_gap: float,
) -> dict:
    result = milp(
        c=costs,
        integrality=np.ones(len(costs), dtype=int),
        bounds=Bounds(np.zeros(len(costs)), np.ones(len(costs))),
        constraints=LinearConstraint(
            csc_matrix(matrix), requirements, requirements
        ),
        options={
            "time_limit": time_limit,
            "mip_rel_gap": mip_gap,
            "presolve": False,
        },
    )
    return {
        "x": result.x,
        "status": int(result.status),
        "success": bool(result.success),
        "message": result.message,
        "mip_gap": (
            float(result.mip_gap)
            if getattr(result, "mip_gap", None) is not None
            else None
        ),
        "mip_node_count": (
            int(result.mip_node_count)
            if getattr(result, "mip_node_count", None) is not None
            else None
        ),
        "backend": "scipy.milp",
    }


def solve_with_highspy(
    *,
    costs: np.ndarray,
    matrix: np.ndarray,
    requirements: np.ndarray,
    time_limit: float,
    mip_gap: float,
    mip_start: np.ndarray | None,
) -> dict:
    import highspy

    solver = highspy.Highs()
    solver.setOptionValue("output_flag", False)
    solver.setOptionValue("time_limit", float(time_limit))
    solver.setOptionValue("mip_rel_gap", float(mip_gap))
    # This remains disabled because the redundant equality rows in the
    # industrial split-order master previously triggered false infeasibility.
    solver.setOptionValue("presolve", "off")

    column_count = len(costs)
    solver.addCols(
        column_count,
        costs.astype(np.float64),
        np.zeros(column_count, dtype=np.float64),
        np.ones(column_count, dtype=np.float64),
        0,
        np.zeros(column_count + 1, dtype=np.int32),
        np.array([], dtype=np.int32),
        np.array([], dtype=np.float64),
    )
    sparse_rows = csc_matrix(matrix).tocsr()
    solver.addRows(
        len(requirements),
        requirements.astype(np.float64),
        requirements.astype(np.float64),
        int(sparse_rows.nnz),
        sparse_rows.indptr.astype(np.int32),
        sparse_rows.indices.astype(np.int32),
        sparse_rows.data.astype(np.float64),
    )
    indices = np.arange(column_count, dtype=np.int32)
    solver.changeColsIntegrality(
        column_count,
        indices,
        np.full(
            column_count,
            int(highspy.HighsVarType.kInteger),
            dtype=np.uint8,
        ),
    )
    if mip_start is not None:
        solver.setSolution(
            column_count, indices, mip_start.astype(np.float64)
        )

    solver.run()
    model_status = solver.getModelStatus()
    solution = solver.getSolution()
    info = solver.getInfo()
    status_text = solver.modelStatusToString(model_status)
    optimal = model_status == highspy.HighsModelStatus.kOptimal
    return {
        "x": (
            np.asarray(solution.col_value, dtype=float)
            if solution.value_valid
            else None
        ),
        "status": int(model_status),
        "success": bool(optimal),
        "message": status_text,
        "mip_gap": (
            float(info.mip_gap)
            if np.isfinite(info.mip_gap)
            else None
        ),
        "mip_node_count": int(info.mip_node_count),
        "backend": "highspy",
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-route-pool", type=Path, required=True)
    parser.add_argument(
        "--candidate-json", type=Path, action="append", default=[]
    )
    parser.add_argument("--orders", type=Path, required=True)
    parser.add_argument("--distance", type=Path, required=True)
    parser.add_argument("--time-limit", type=float, default=300.0)
    parser.add_argument("--mip-gap", type=float, default=0.0)
    parser.add_argument(
        "--solver",
        choices=("auto", "highspy", "scipy"),
        default="auto",
        help=(
            "auto prefers highspy so a known feasible route solution can be "
            "used as a MIP start"
        ),
    )
    parser.add_argument(
        "--mip-start",
        type=Path,
        help=(
            "previous feasible solution JSON; defaults to the selected "
            "solution stored in --base-route-pool"
        ),
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    base_module = load_route_pool_module()
    order_ids, orders, depot = base_module.read_orders(args.orders)
    paths = base_module.get_paths(args.orders, args.distance)
    base_payload = json.loads(
        args.base_route_pool.read_text(encoding="utf-8")
    )

    # Base columns are occurrences, not merely distinct route patterns.  In
    # split-order instances the same pattern can be required more than once
    # (for example two separate E200103x12 trips).  Collapsing those columns
    # while keeping binary variables can remove the incumbent A2 solution and
    # make an expanded pool infeasible.  Preserve every base occurrence so
    # adding candidate routes can only enlarge the A2 feasible region.
    columns: list[RouteColumn] = []
    base_indices_by_signature: dict[
        tuple[tuple[str, int], ...], list[int]
    ] = {}
    base_route_count = 0
    for result_path_text in base_payload["result_files"]:
        result_path = Path(result_path_text)
        routes, _ = base_module.parse_routes(
            result_path, orders, paths, base_route_count
        )
        base_route_count += len(routes)
        for route in routes:
            column = RouteColumn(
                source=route.source_name,
                source_route=route.source_route,
                vehicle=route.vehicle,
                items=route.items,
                route_distance=route.route_distance,
                route_cost=route.route_cost,
                packing_order=[
                    [order_id, quantity]
                    for order_id, quantity in route.items.items()
                ],
            )
            signature = route_signature(column.items)
            column_index = len(columns)
            columns.append(column)
            base_indices_by_signature.setdefault(signature, []).append(
                column_index
            )

    candidate_input_count = 0
    rejected_fixed_chunk_candidates = 0
    candidate_columns_by_signature: dict[
        tuple[tuple[str, int], ...], RouteColumn
    ] = {}
    for candidate_path in args.candidate_json:
        payload = json.loads(candidate_path.read_text(encoding="utf-8"))
        for candidate_index, candidate in enumerate(
            payload.get("candidate_routes", [])
        ):
            candidate_input_count += 1
            items = {
                str(order_id): int(quantity)
                for order_id, quantity in candidate["items"].items()
            }
            unknown = set(items) - set(orders)
            if unknown:
                raise ValueError(
                    f"unknown orders in {candidate_path}: {sorted(unknown)}"
                )
            try:
                # One consolidation fee per order on the route, not per piece:
                # route_chunks returns {order: quantity carried by this route}.
                order_count = len(fixed_cover.route_chunks(items, orders))
            except ValueError:
                rejected_fixed_chunk_candidates += 1
                continue
            exact_distance, _ = paths.lookup(items)
            if float(candidate["distance"]) != exact_distance:
                raise ValueError(f"stale candidate route distance in {candidate_path}")
            column = RouteColumn(
                source=candidate_path.stem,
                source_route=candidate_index,
                vehicle=f"{float(candidate['vehicle']):g}",
                items=items,
                route_distance=exact_distance,
                route_cost=exact_distance * base_module.VEHICLE_RATE[f"{float(candidate['vehicle']):g}"] + 500.0 * (order_count - 1),
                packing_order=[
                    [str(order_id), int(quantity)]
                    for order_id, quantity in candidate["packing_order"]
                ],
            )
            signature = route_signature(items)
            incumbent = candidate_columns_by_signature.get(signature)
            if incumbent is None or column.route_cost < incumbent.route_cost:
                candidate_columns_by_signature[signature] = column

    # Candidate duplicates are interchangeable generated alternatives, so one
    # cheapest candidate per pattern is sufficient.  If its pattern already
    # exists in the base pool, replace at most one more-expensive occurrence.
    # This preserves the base pattern multiplicity (and therefore every A2
    # feasible solution) without inventing an additional copy merely because
    # the ejection cache emitted a source route again.
    candidate_new_pattern_count = 0
    candidate_replacement_count = 0
    for signature, candidate in candidate_columns_by_signature.items():
        base_indices = base_indices_by_signature.get(signature)
        if not base_indices:
            columns.append(candidate)
            candidate_new_pattern_count += 1
            continue
        replacement_index = max(
            base_indices, key=lambda index: columns[index].route_cost
        )
        if (
            candidate.route_cost
            < columns[replacement_index].route_cost - 1e-9
        ):
            columns[replacement_index] = candidate
            candidate_replacement_count += 1

    matrix, requirements = fixed_cover.matrix_for(columns, orders)
    costs = np.array([column.route_cost for column in columns], dtype=float)

    mip_start_path = args.mip_start or args.base_route_pool
    mip_start, mip_start_info = build_mip_start(
        mip_start_path, columns, matrix, requirements
    )
    backend = args.solver
    if backend == "auto":
        try:
            import highspy  # noqa: F401
        except ImportError:
            backend = "scipy"
        else:
            backend = "highspy"

    started = time.perf_counter()
    if backend == "highspy":
        result = solve_with_highspy(
            costs=costs,
            matrix=matrix,
            requirements=requirements,
            time_limit=args.time_limit,
            mip_gap=args.mip_gap,
            mip_start=mip_start,
        )
    else:
        result = solve_with_scipy(
            costs=costs,
            matrix=matrix,
            requirements=requirements,
            time_limit=args.time_limit,
            mip_gap=args.mip_gap,
        )
    elapsed = time.perf_counter() - started
    if result["x"] is None:
        raise RuntimeError(
            f"MILP returned no solution: {result['message']}; "
            f"MIP start: {mip_start_info}"
        )
    selected_indices = [
        index for index, value in enumerate(result["x"]) if value > 0.5
    ]
    selected = [columns[index] for index in selected_indices]
    coverage = matrix[:, selected_indices].sum(axis=1)
    max_coverage_error = float(
        np.max(np.abs(coverage - requirements))
    )
    if max_coverage_error > 1e-6:
        raise RuntimeError(
            f"selected coverage error: {max_coverage_error}"
        )
    selected_cost = math.fsum(column.route_cost for column in selected)
    best_source_cost = min(
        float(audit["computed_cost"])
        for audit in base_payload["source_audits"]
    )
    selected_candidate_count = sum(
        column.source
        in {path.stem for path in args.candidate_json}
        for column in selected
    )

    output = {
        "method": "expanded_route_pool_exact_cover",
        "coverage_contract": "fixed_chunk_multiplicity",
        "rejected_fixed_chunk_candidates": rejected_fixed_chunk_candidates,
        "base_route_pool": str(args.base_route_pool),
        "candidate_json": [str(path) for path in args.candidate_json],
        "base_route_count_before_dedup": base_route_count,
        "candidate_input_count": candidate_input_count,
        "candidate_deduplicated_count": len(candidate_columns_by_signature),
        "candidate_new_pattern_count": candidate_new_pattern_count,
        "candidate_replacement_count": candidate_replacement_count,
        "deduplicated_route_count": len(columns),
        "selected_route_count": len(selected),
        "selected_candidate_count": selected_candidate_count,
        "selected_cost": selected_cost,
        "best_source_cost": best_source_cost,
        "improvement_vs_best_source": best_source_cost - selected_cost,
        "max_coverage_error": max_coverage_error,
        "solver_backend": result["backend"],
        "solver_status": result["status"],
        "solver_success": result["success"],
        "solver_message": result["message"],
        "solver_mip_gap": result["mip_gap"],
        "solver_mip_node_count": result["mip_node_count"],
        "mip_start": mip_start_info,
        "elapsed_seconds": elapsed,
        "selected_routes": [asdict(column) for column in selected],
    }
    args.output.write_text(
        json.dumps(output, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    lines = [
        "EXPANDED ROUTE POOL EXACT-COVER REPORT",
        f"Base routes before dedup : {base_route_count}",
        f"Candidate routes input   : {candidate_input_count}",
        f"Unique candidate routes  : {len(candidate_columns_by_signature)}",
        f"New candidate patterns   : {candidate_new_pattern_count}",
        f"Base pattern replacements: {candidate_replacement_count}",
        f"Deduplicated routes      : {len(columns)}",
        f"Selected routes          : {len(selected)}",
        f"Selected new candidates  : {selected_candidate_count}",
        f"Selected cost            : {selected_cost:.4f}",
        f"Best source cost         : {best_source_cost:.4f}",
        f"Improvement              : {best_source_cost - selected_cost:.4f}",
        f"Coverage max error       : {max_coverage_error:.8f}",
        f"MIP gap                  : {output['solver_mip_gap']}",
        f"Elapsed seconds          : {elapsed:.4f}",
        "",
        "SELECTED ROUTES",
    ]
    for index, column in enumerate(selected):
        items = ", ".join(
            f"{order_id}x{quantity}"
            for order_id, quantity in column.items.items()
        )
        lines.append(
            f"route={index} source={column.source}:{column.source_route} "
            f"vehicle={column.vehicle} cost={column.route_cost:.4f} "
            f"[{items}]"
        )
    args.report.write_text("\n".join(lines), encoding="utf-8")
    print(json.dumps(output, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
