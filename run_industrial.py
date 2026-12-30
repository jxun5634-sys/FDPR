"""Check or run FDPR and eight comparison methods on 48 industrial cases."""
import argparse
import csv
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time

from fdpr.campaign import REPO, save, setup, sha
from run import METHODS, input_paths

DATA = REPO / "data/industrial"
SEEDS = range(2026092101, 2026092111)


def checked_cases():
    setup()
    from verify_run import Packing, integer_cm
    from verify_timed import VEHICLES, load_contract

    with (DATA / "cases.csv").open(encoding="utf-8-sig", newline="") as f:
        cases = list(csv.DictReader(f))
    if len(cases) != 48 or len({c["case"] for c in cases}) != 48:
        raise ValueError("Expected 48 distinct industrial cases")
    packing = Packing()
    capacity, _, length, width = VEHICLES[-1]
    certified = set()
    for case in cases:
        name = case["case"]
        orders, distances, n = input_paths(DATA / name, "fdpr")
        if sha(orders) != case["orders_sha256"] or sha(distances) != case["distances_sha256"]:
            raise ValueError(f"Input checksum mismatch for {name}")
        if n != int(case["fixed_orders"]) or int(case["time_budget_seconds"]) <= 0:
            raise ValueError(f"Order count or budget mismatch for {name}")
        fixed, matrix = load_contract(orders, distances)
        cities = {city for pair in matrix for city in pair}
        if any(matrix.get((a, b), 0) <= 0 for a in cities for b in cities if a != b):
            raise ValueError(f"Incomplete MDS matrix for {name}")
        for order in fixed:
            shape = integer_cm(order["length"]), integer_cm(order["width"])
            quantity = order["quantity"]
            if order["weight"] > capacity + 1e-6 or not 0 < quantity <= 64:
                raise ValueError(f"Order outside the industrial comparison domain in {name}")
            key = shape, quantity
            if key not in certified:
                if not packing.pack([shape] * quantity, integer_cm(length), integer_cm(width)):
                    raise ValueError(f"No singleton loading certificate for {key} in {name}")
                certified.add(key)
    return cases


def make_plan(cases):
    return [
        dict(id=f"{case['case']}_{method}_r{repeat:02}", case=case["case"], method=method,
             repeat=repeat, seed=seed, budget=int(case["time_budget_seconds"]),
             fixed=int(case["fixed_orders"]), orders_sha=case["orders_sha256"],
             distance_sha=case["distances_sha256"])
        for repeat, seed in enumerate(SEEDS, 1)
        for case in cases
        for method in METHODS
    ]


def physical_cpus():
    cores = {}
    for cpu in sorted(os.sched_getaffinity(0)):
        topology = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology")
        key = tuple((topology / field).read_text().strip() for field in ("physical_package_id", "core_id"))
        cores.setdefault(key, cpu)
    return list(cores.values())


def launch(job, directory, cpu):
    cmd = [sys.executable, str(REPO / "run.py"), job["method"], "--input", str(DATA / job["case"]),
           "--output", str(directory), "--seconds", str(job["budget"]), "--seed", str(job["seed"])]
    return subprocess.Popen(cmd, preexec_fn=lambda: os.sched_setaffinity(0, {cpu}), stdout=subprocess.DEVNULL)


def collect(process, directory, job):
    from verify_run import PACKING_POLICY

    if process.wait():
        raise RuntimeError(f"Run failed. Check {directory}")
    result = json.loads((directory / "RESULT.json").read_bytes())
    run = json.loads((directory / "RUN.json").read_bytes())
    if (result["status"] != "verified" or not result["coordinate_replay"]
            or result["packing_policy"] != PACKING_POLICY or run["packing_policy"] != PACKING_POLICY
            or result["rejected"] or not 0 <= result["best_at"] <= job["budget"]
            or (result["process_returncode"] and not (job["method"] == "fdpr"
                and result["process_returncode"] == -9 and result["budget_stop"]))
            or run["order_sha256"] != job["orders_sha"] or run["distance_sha256"] != job["distance_sha"]
            or run["seed"] != job["seed"] or run["budget"] != job["budget"] or run["method"] != job["method"]):
        raise ValueError(f"Verification or identity mismatch in {directory}")
    paths = result.get("open_paths", {})
    if job["method"] == "fdpr":
        if (result.get("routing") != "exact-open-distinct-b4-fp64-v1"
                or paths.get("orders_sha256") != job["orders_sha"]
                or paths.get("distances_sha256") != job["distance_sha"]):
            raise ValueError(f"FDPR table identity mismatch in {directory}")
        capture = json.loads((directory / "CAPTURE.json").read_bytes())
        selected = result["selected"]
        if (not selected["timely"] or selected["receipt_optimization_elapsed"] > job["budget"]
                or capture["budget"] != job["budget"]):
            raise ValueError(f"Out-of-budget FDPR solution in {directory}")
        if job["repeat"]:
            phase = json.loads((directory / "work/PHASES.json").read_bytes())
            source = directory / "work/stage/shared_base_pool.json"
            if not phase.get("base_pool_completed") or sha(source) != phase["base_pool_sha256"]:
                raise ValueError(f"FDPR did not enter A3 with the audited pool in {directory}")
    elif (result.get("routing") != "native-" + job["method"] or "open_paths" in result
          or (directory / "OPEN_PATH_TABLE.json").exists()):
        raise ValueError(f"Expected the comparison solver's own routing in {directory}")
    if job["method"] == "ils-br" and result.get("visit_order") != "local-permutation-v1":
        raise ValueError(f"Expected independently verified ILS-BR route permutations in {directory}")
    return dict(job, routing=result["routing"], table_sha256=paths.get("table_sha256"),
                build_seconds=paths.get("build_seconds"), cost=result["cost"], vehicles=result["vehicles"], best_at=result["best_at"],
                process_seconds=result["process_elapsed_seconds"], audit_seconds=result["audit_seconds"],
                binary_sha256=result["binary_sha256"], solution_sha256=sha(directory / "BEST_CERTIFIED.json"))


def run_batch(jobs, output, cpus):
    pending = iter(jobs)
    running = {}
    costs = {}
    tables = {}
    fieldnames = [*jobs[0], "routing", "table_sha256", "build_seconds", "cost", "vehicles", "best_at", "process_seconds", "audit_seconds",
                  "binary_sha256", "solution_sha256"]
    with (output / "runs.csv").open("x", newline="") as runs, (output / "summary.csv").open("x", newline="") as summary:
        writer = csv.DictWriter(runs, fieldnames=fieldnames)
        writer.writeheader()
        groups = csv.writer(summary)
        groups.writerow(["case", "method", "best", "mean", "sample_stdev"])
        try:
            while True:
                for cpu in cpus:
                    if cpu in running:
                        job, process = running[cpu]
                        if process.poll() is None:
                            continue
                        row = collect(process, output / job["id"], job)
                        if job["method"] == "fdpr" and tables.setdefault(job["case"], row["table_sha256"]) != row["table_sha256"]:
                            raise ValueError(f"Different tables for {job['case']}")
                        writer.writerow(row)
                        runs.flush()
                        values = costs.setdefault((job["case"], job["method"]), {})
                        values[job["seed"]] = row["cost"]
                        if len(values) == len(SEEDS):
                            ordered = [values[s] for s in SEEDS]
                            groups.writerow([job["case"], job["method"], min(ordered),
                                             statistics.mean(ordered), statistics.stdev(ordered)])
                            summary.flush()
                        del running[cpu]
                    job = next(pending, None)
                    if job:
                        running[cpu] = job, launch(job, output / job["id"], cpu)
                if not running:
                    break
                time.sleep(1)
        finally:
            # Allow already-started trials to finish if a different trial failed.
            for _, process in running.values():
                process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New directory for this batch")
    parser.add_argument("--check", action="store_true", help="Run input and solver checks only")
    parser.add_argument("--jobs", type=int, default=1, help="Maximum concurrent single-core trials (1 to 16)")
    args = parser.parse_args()
    if not 1 <= args.jobs <= 16:
        parser.error("--jobs must be between 1 and 16")
    cpus = physical_cpus()[:args.jobs]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    cases = checked_cases()
    jobs = make_plan(cases)
    save(output / "PLAN.json", jobs)
    samples = []
    for method in METHODS:
        job = dict(next(j for j in jobs if j["method"] == method), seed=314159, budget=30 if method == "fdpr" else 4, id="check_" + method,
                   repeat=0)
        directory = output / "checks" / method
        samples.append(collect(launch(job, directory, cpus[0]), directory, job))
    if [s["method"] for s in samples if s["table_sha256"]] != ["fdpr"]:
        raise ValueError("Only FDPR may use the exact open-path table")
    save(output / "CHECK.json", dict(cases=len(cases), fixed_orders=sum(int(c["fixed_orders"]) for c in cases),
                                    planned=len(jobs), samples=samples))
    print(f"Checked {len(cases)} cases and {len(samples)} solvers. Plan contains {len(jobs)} trials.", flush=True)
    if not args.check:
        print(f"Using {len(cpus)} physical cores.", flush=True)
        run_batch(jobs, output, cpus)


if __name__ == "__main__":
    main()
