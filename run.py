"""Run a fixed-order industrial case with FDPR or a comparison method."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from tempfile import TemporaryDirectory

from fdpr.campaign import REPO, ROOT as FDPR, environment, save, setup, sha

METHODS = ("fdpr", "sa", "ms-br", "ils-br", "ama", "hybrid-psi", "hgs-bc", "ils-sp", "vns")
UNIFIED_METHODS = ("sa", "ms-br", "ils-br", "ama")
BUILD = REPO / "build"


def input_paths(case, method):
    orders, distances = case / "OrderData_need_3.csv", case / "distance_need_1.csv"
    setup()
    from verify_timed import load_contract, rows

    os.environ["FDPR_FIXED_SUBORDERS"] = "1"
    fixed, matrix = load_contract(orders, distances)
    records = rows(orders)
    cities = {order[key] for order in fixed for key in ("start", "end")}
    if len(fixed) != len(records) or not fixed:
        raise ValueError("Each order CSV row must describe one nonempty fixed order")
    if len({row[0] for row in records}) != len(fixed):
        raise ValueError("Fixed order IDs must be unique")
    if method in ("fdpr", *UNIFIED_METHODS) and any(
        row[10].strip() != "1" or not re.fullmatch(r"E[0-9]+", row[0]) for row in records
    ):
        raise ValueError("The fixed-order comparison requires shareable=1 and fixed order IDs such as E000001")
    if len({order["start"] for order in fixed}) != 1:
        raise ValueError("All orders must share a depot")
    if any(not math.isfinite(matrix.get((a, b), math.inf)) or matrix[a, b] <= 0
           for a in cities for b in cities if a != b):
        raise ValueError("Distances must cover all distinct city pairs with positive finite values")
    return orders, distances, len(fixed)


def run_fdpr(args, order_count):
    setup()
    from budget_clock import capture
    from hard_budget_pipeline import audit

    from open_paths import SCHEMA, ENV
    import ctypes
    for binary, entry in (("decoder_fast.so", "poc_context_create_exact"),
                          ("decoder_trace.so", "poc_context_create_exact"),
                          ("routeeval.so", "route_context_create_exact")):
        if not hasattr(ctypes.CDLL(str(FDPR / "native/bin" / binary)), entry):
            raise RuntimeError(f"Stale {binary}. Run python build.py fdpr")
    env = environment(args.workers)
    job = dict(input_dir=str(args.input), fixed_order_count=order_count, budget=args.seconds,
               seed=args.seed, workers=args.workers, active_starts=min(6, args.workers),
               arm="A3", peer_selection_policy="uniform_two_from_nearest8_no_order_priority_no_receiver_filter",
               routing=SCHEMA)
    job_path = args.output / "JOB.json"
    save(job_path, job)
    command = [sys.executable, str(FDPR / "pipeline.py"), str(job_path), str(args.output / "work")]
    with TemporaryDirectory(prefix="fdpr-paths-") as tmp:
        env[ENV] = str(Path(tmp) / "paths.bin")
        record = capture(command, env, args.output, args.seconds)
        os.environ.update(env)
        try:
            audit_start = time.monotonic()
            result = audit(record, args.input, args.output, env)
            if result["status"] == "verified":
                certificate = json.loads((args.output / "BEST_CERTIFIED.json").read_bytes())
                result.update(vehicles=len(certificate["event"]["routes"]),
                              coordinate_replay=True, audit_seconds=time.monotonic() - audit_start,
                              process_elapsed_seconds=record["wall_elapsed"],
                              optimization_seconds=record["elapsed"],
                              excluded_verification_seconds=record["excluded_verification_seconds"],
                              best_at=result["selected"]["producer_optimization_elapsed"],
                              binary_sha256=sha(FDPR / "native/bin/decoder_fast.so"))
        finally:
            os.environ.pop(ENV, None)
    terminated_at_limit = record["budget_stop"] and record["returncode"] == -signal.SIGKILL
    if record["returncode"] and not terminated_at_limit:
        result.update(status="solver_error")
        result["rejected"].append("Unexpected exit of the FDPR pipeline. Check console.log")
    result.update(cost_units="CNY", method="fdpr", routing=SCHEMA,
                  budget_stop=record["budget_stop"], deadline_cleanup_seconds=record["deadline_cleanup_overrun"],
                  process_returncode=record["returncode"])
    receipt = args.output / "work/OPEN_PATH_TABLE.json"
    if receipt.exists():
        result["open_paths"] = json.loads(receipt.read_text())
    return result


def native_command(args, orders, distances):
    name = args.method
    seconds, seed = str(args.seconds), str(args.seed)
    common = [str(BUILD / name), str(orders), str(distances)]
    geometry = args.geometry or distances
    if name == "sa":
        return common + [seed, "10000", seconds]
    if name == "ils-br":
        if getattr(args, "original_packing", False):
            common[0] = str(BUILD / "ils-br-original")
        return common + [seed]
    if name == "ms-br":
        return common + [seed, "0", str(math.ceil(args.seconds)), "1"]
    if name == "ama":
        return common + [seed, "0", "0.8", "-0.2"]
    if name == "hybrid-psi":
        return common + [seed, "100", "100"]
    if name == "hgs-bc":
        return common + ["--seed", seed, "--mds-distance", str(geometry),
                         "--output", str(args.output / "native.json")]
    return common + [seed, "0"]


def run_external(args, orders, distances):
    method = args.method
    command = native_command(args, orders, distances)
    events = args.output / "events"
    events.mkdir()
    env = environment(1)
    env.pop("FDPR_OPEN_PATH_TABLE", None)
    env.update(EQ_EVENTS=str(events), EQ_SECONDS=str(args.seconds),
               EQ_PROGRESS=str(args.output / "PROGRESS.json"),
               EQ_GEOMETRY=str(args.geometry or distances))
    if method in UNIFIED_METHODS:
        from unified_run import run_and_verify

        return run_and_verify(args, command, env, orders, distances)

    started = time.monotonic()
    env.update(EQ_STARTED=str(started), EQ_DEADLINE_MONOTONIC=str(started + args.seconds))
    stdout = args.output / "stdout.log"
    with stdout.open("wb") as log, (args.output / "stderr.log").open("wb") as errors:
        with subprocess.Popen(command, env=env, cwd=args.output, stdout=log, stderr=errors,
                              start_new_session=True) as process:
            try:
                process.wait(timeout=args.seconds + 1)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
    elapsed = time.monotonic() - started
    payloads = (path.read_text(encoding="utf-8") for path in sorted(events.glob("*.json")))
    candidates = []
    for payload in payloads:
        if not payload.lstrip().startswith("{"):
            continue
        event = json.loads(payload)
        timestamp = event.get("solver_elapsed_seconds", event.get("seconds", math.inf))
        if event.get("event") == "incumbent" and math.isfinite(event["cost"]) and 0 <= timestamp <= args.seconds:
            candidates.append(event)

    setup()
    from verify_timed import load_contract
    from verify_run import Packing, certify

    rejected = []
    audit_start = time.monotonic()
    contract = load_contract(orders, distances)
    packing = Packing()
    result = dict(method=method, status="no_verified_incumbent", process_returncode=process.returncode,
                  routing="native-" + method, binary_sha256=sha(command[0]),
                  process_elapsed_seconds=elapsed, incumbent_events=len(candidates), rejected=rejected)
    if process.returncode:
        result.update(status="solver_error", rejected=["Check stderr.log and stdout.log"])
        return result
    for event in sorted(candidates, key=lambda item: item["cost"]):
        try:
            event, audit = certify(event, contract, packing)
        except (ValueError, RuntimeError, IndexError, KeyError) as error:
            rejected.append(str(error))
            continue
        save(args.output / "BEST_CERTIFIED.json", dict(event=event, audit=audit))
        result.update(status="verified", cost=audit["cost"], cost_units="CNY", vehicles=audit["routes"],
                      items=audit["rectangles"], coordinate_replay=True, audit_seconds=time.monotonic() - audit_start,
                      best_at=event.get("solver_elapsed_seconds", event.get("seconds")))
        break
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=METHODS)
    parser.add_argument("--original-packing", action="store_true", help="ILS-BR supplement only, use TP then BF")
    parser.add_argument("--input", type=Path, default=REPO / "data/industrial/G01-class01")
    parser.add_argument("--geometry", type=Path, help="Optional complete road-distance matrix for MDS")
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--seed", type=int, default=2026092101)
    parser.add_argument("--workers", type=int, default=1, help="FDPR CPU count. Comparison methods use one CPU.")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.original_packing and args.method != "ils-br":
        parser.error("--original-packing applies only to ils-br")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    if not 0 <= args.seed <= 2147483647:
        parser.error("--seed must be in 0..2147483647")
    cpus = sorted(os.sched_getaffinity(0))
    if not 1 <= args.workers <= len(cpus) or (args.method != "fdpr" and args.workers != 1):
        parser.error("--workers must fit the current CPU allocation and must be 1 for a comparison method")
    args.input, args.output = args.input.resolve(), args.output.resolve()
    if args.geometry:
        args.geometry = args.geometry.resolve(strict=True)
    orders, distances, count = input_paths(args.input, args.method)
    required = [FDPR / "native/bin/decoder_fast.so"]
    if args.original_packing:
        required = [BUILD / "ils-br-original"]
    elif args.method == "fdpr":
        required.extend(FDPR / "native/bin" / name for name in ("routeeval.so", "decoder_trace.so"))
    else:
        required.append(BUILD / args.method)
    if not args.original_packing:
        required.append(BUILD / "packing/full64/full64.so")
    if missing := [str(path) for path in required if not path.is_file()]:
        target = " ils-br-original" if args.original_packing else ""
        parser.error(f"Missing build artifacts. Run python build.py{target}. " + ", ".join(missing))
    if args.original_packing:
        policy = "ILS_BR_TP_BF_V1"
    else:
        from verify_run import PACKING_POLICY, require_full64
        require_full64(required)
        policy = PACKING_POLICY
    os.sched_setaffinity(0, cpus[:args.workers])
    args.output.mkdir(parents=True, exist_ok=False)
    save(args.output / "RUN.json", dict(method=args.method, seed=args.seed, case=str(args.input),
         budget=args.seconds, workers=args.workers, order_sha256=sha(orders), distance_sha256=sha(distances),
         geometry_sha256=sha(args.geometry or distances), packing_policy=policy,
         native_sha256={str(path.relative_to(REPO)): sha(path) for path in required}))
    result = run_fdpr(args, count) if args.method == "fdpr" else run_external(args, orders, distances)
    result["packing_policy"] = policy
    save(args.output / "RESULT.json", result)
    print(json.dumps(result, indent=2))
    return 0 if result["status"] == "verified" else 1


if __name__ == "__main__":
    raise SystemExit(main())
