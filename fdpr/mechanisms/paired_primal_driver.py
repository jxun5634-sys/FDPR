from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
MSHPRP = ROOT / "native"
OFFICIAL = MSHPRP / "own" / "official"
sys.path.insert(0, str(MSHPRP))
sys.path.insert(0, str(OFFICIAL))

from run_ms_hrpr import (  # noqa: E402
    IMPROVEMENT_EPSILON,
    expand_pool,
    run_ejection_round,
    strict_audit,
)


def atomic_json(path: Path, payload: dict) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)



def same_priced_routes(left, right):
    def mapped(payload):
        return {tuple(sorted(r['items'].items())):
                (float(r['vehicle']),float(r['route_distance']),float(r['route_cost']))
                for r in payload['selected_routes']}
    a,b = mapped(left),mapped(right)
    return a.keys()==b.keys() and all(
        math.isclose(x,y,rel_tol=1e-12,abs_tol=1e-9)
        for key in a for x,y in zip(a[key],b[key]))


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run paired A3 rules from one immutable FDPR base pool."
    )
    parser.add_argument("--base-pool", type=Path, required=True)
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--rule", choices=("current_anchor", "exact_pair"), required=True
    )
    parser.add_argument("--seconds", type=float, default=105.6)
    parser.add_argument("--seed", type=int, default=2026092101)
    parser.add_argument("--max-groups", type=int, default=80)
    parser.add_argument("--checkpoint-every", type=int, default=3)
    parser.add_argument("--milp-seconds", type=float, default=10.0)
    args = parser.parse_args()

    if args.output_dir.exists():
        raise FileExistsError(args.output_dir)
    args.output_dir.mkdir(parents=True)
    source_copy = args.output_dir / "shared_base_pool.json"
    source_copy.write_bytes(args.base_pool.read_bytes())

    orders = args.input_dir / "OrderData_need_3.csv"
    distance = args.input_dir / "distance_need_1.csv"
    route_dll = MSHPRP / "bin" / "routeeval.so"
    os.environ["FDPR_FIXED_SUBORDERS"] = "1"
    os.environ["MSHPRP_FIXED_INPUT"] = "1"
    os.environ["MSHPRP_ORDER_LIMIT"] = "4"
    os.environ["FDPR_A3_RECONSTRUCTION"] = args.rule

    source_payload = json.loads(source_copy.read_text(encoding="utf-8"))
    initial_cost = float(source_payload["selected_cost"])
    best_cost = initial_cost
    best_solution = source_copy
    incumbent = source_copy
    candidates: list[Path] = []
    rounds: list[dict] = []
    masters: list[dict] = []
    started = time.perf_counter()
    deadline = started + args.seconds
    final_reserve = min(args.milp_seconds, max(0.5, 0.60 * args.seconds))
    generation_deadline = deadline - final_reserve - 0.5
    round_index = 0

    while time.perf_counter() < generation_deadline - 0.5:
        round_index += 1
        candidate = args.output_dir / f"ejection_round{round_index}.json"
        now = time.perf_counter()
        usable = max(0.0, generation_deadline - 0.5 - now)
        completed_in_block = (round_index - 1) % args.checkpoint_every
        rounds_to_checkpoint = args.checkpoint_every - completed_in_block
        pricing_slice = usable / (rounds_to_checkpoint + 1)
        pricing_deadline = min(
            generation_deadline - 0.5, now + max(0.5, pricing_slice)
        )
        stats = run_ejection_round(
            solution=incumbent,
            output=candidate,
            orders=orders,
            distance=distance,
            route_dll=route_dll,
            deadline=pricing_deadline,
            max_groups=args.max_groups,
            seed=args.seed + 1000 + round_index,
            group_size=2,
            random_groups=True,
            order_limit=4,
        )
        # A generator may supply a complete improving exact-cover repair.
        # Every selected route also appears in the accumulated candidate pool.
        if stats.get("primal_solution"):
            primal_path = Path(stats["primal_solution"])
            primal_payload = json.loads(primal_path.read_text())
            primal_cost = float(primal_payload["selected_cost"])
            if primal_cost < best_cost - IMPROVEMENT_EPSILON:
                masters.append({"kind": "primal_repair", "round": round_index,
                                "cost": primal_cost, "gain": best_cost - primal_cost})
                best_cost = primal_cost
                best_solution = primal_path
                incumbent = primal_path
        if stats["groups_evaluated"] == 0:
            break
        candidates.append(candidate)
        compact = {k: v for k, v in stats.items() if k != "candidate_routes"}
        compact.update({"round": round_index, "master_solve": "deferred"})
        if round_index % args.checkpoint_every == 0:
            remaining = generation_deadline - time.perf_counter()
            if remaining >= 1.0:
                expanded = args.output_dir / f"checkpoint_round{round_index}.json"
                solve_limit = min(args.milp_seconds, max(0.5, remaining - 0.25))
                try:
                    expand_pool(
                        base_pool=source_copy,
                        candidates=candidates,
                        output=expanded,
                        orders=orders,
                        distance=distance,
                        time_limit=solve_limit,
                        mip_gap=0.0,
                        mip_start=best_solution,
                        solver="highspy",
                    )
                    payload = json.loads(expanded.read_text(encoding="utf-8"))
                    cost = float(payload["selected_cost"])
                    gain = best_cost - cost
                    if same_priced_routes(json.loads(best_solution.read_text()), payload):
                        gain = 0.0
                    compact.update(
                        master_solve="checkpoint",
                        pool_cost=cost,
                        gain_vs_previous_best=gain,
                        deduplicated_route_count=payload["deduplicated_route_count"],
                        solver_status=payload["solver_status"],
                        solver_message=payload["solver_message"],
                        solver_mip_gap=payload["solver_mip_gap"],
                        solver_elapsed_seconds=payload["elapsed_seconds"],
                    )
                    masters.append(
                        {
                            "kind": "checkpoint",
                            "round": round_index,
                            "cost": cost,
                            "gain": gain,
                            "time_limit": solve_limit,
                        }
                    )
                    if gain > IMPROVEMENT_EPSILON:
                        best_cost = cost
                        best_solution = expanded
                        incumbent = expanded
                    else:
                        incumbent = best_solution
                except Exception as exc:
                    compact.update(
                        master_solve="checkpoint_failed",
                        master_error=f"{type(exc).__name__}: {exc}",
                    )
                    incumbent = best_solution
        rounds.append(compact)
        print(
            json.dumps(
                {
                    "rule": args.rule,
                    "round": round_index,
                    "groups": stats["groups_evaluated"],
                    "master": compact["master_solve"],
                    "elapsed": time.perf_counter() - started,
                }
            ),
            flush=True,
        )

    if candidates:
        remaining = deadline - time.perf_counter()
        if remaining >= 1.0:
            final_solution = args.output_dir / "expanded_final.json"
            solve_limit = min(args.milp_seconds, max(0.5, remaining - 0.25))
            try:
                expand_pool(
                    base_pool=source_copy,
                    candidates=candidates,
                    output=final_solution,
                    orders=orders,
                    distance=distance,
                    time_limit=solve_limit,
                    mip_gap=0.0,
                    mip_start=best_solution,
                    solver="highspy",
                )
                payload = json.loads(final_solution.read_text(encoding="utf-8"))
                cost = float(payload["selected_cost"])
                gain = best_cost - cost
                if same_priced_routes(json.loads(best_solution.read_text()), payload):
                    gain = 0.0
                masters.append(
                    {
                        "kind": "final",
                        "round": round_index,
                        "cost": cost,
                        "gain": gain,
                        "time_limit": solve_limit,
                        "solver_status": payload["solver_status"],
                        "solver_message": payload["solver_message"],
                        "solver_mip_gap": payload["solver_mip_gap"],
                        "solver_elapsed_seconds": payload["elapsed_seconds"],
                    }
                )
                if gain > IMPROVEMENT_EPSILON:
                    best_cost = cost
                    best_solution = final_solution
            except Exception as exc:
                masters.append(
                    {
                        "kind": "final_failed",
                        "round": round_index,
                        "error": f"{type(exc).__name__}: {exc}",
                        "time_limit": solve_limit,
                    }
                )

    algorithm_elapsed = time.perf_counter() - started
    audit_started = time.perf_counter()
    audit = strict_audit(best_solution, orders, distance, route_dll, order_limit=4)
    summary = {
        "status": "verified" if audit["valid"] else "validation_failed",
        "rule": args.rule,
        "shared_base_pool_source": str(args.base_pool.resolve()),
        "shared_base_pool_sha256": __import__("hashlib").sha256(
            source_copy.read_bytes()
        ).hexdigest(),
        "initial_cost": initial_cost,
        "final_cost": float(audit["strict_cost"]) if audit["valid"] else None,
        "improvement": (
            initial_cost - float(audit["strict_cost"]) if audit["valid"] else None
        ),
        "a3_budget_seconds": args.seconds,
        "algorithm_elapsed_seconds": algorithm_elapsed,
        "audit_elapsed_seconds_outside_budget": time.perf_counter() - audit_started,
        "rounds": rounds,
        "master_solves": masters,
        "best_solution": str(best_solution),
        "strict_audit": audit,
        "parameters": {
            "workers_in_shared_first_stage": int(os.environ["FDPR_SEARCH_WORKERS"]),
            "active_starts_in_shared_first_stage": int(os.environ["FDPR_ACTIVE_STARTS"]),
            "G_max": args.max_groups,
            "K": 2,
            "checkpoint_every": args.checkpoint_every,
            "mip_gap": 0.0,
        },
    }
    atomic_json(args.output_dir / "SUMMARY.json", summary)
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    if not audit["valid"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
