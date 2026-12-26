"""Collect in-budget improvements and replay the best fixed assignment in FDPR."""
import json
import math
import re
import subprocess
import time
from pathlib import Path
from tempfile import TemporaryDirectory

from fdpr.campaign import save, sha
from verify_run import Packing, certify
from verify_timed import load_contract, verify


def run_and_verify(args, command, env, orders, distances):
    with TemporaryDirectory(prefix="industrial-paths-") as tmp:
        return _run(args, command, env, orders, distances, Path(tmp) / "paths.bin")


def _run(args, command, env, orders, distances, table_file):
    output = args.output
    use_paths = args.method in {"sa", "ms-br", "ama", "ils-br"}
    if use_paths:
        from open_paths import ENV, OpenPaths
    events = output / "events"
    stdout = output / "stdout.log"
    stderr = output / "stderr.log"
    history = []
    best = None

    def observe(event):
        nonlocal best
        if event.get("event") != "incumbent":
            return
        timestamp = event.get("solver_elapsed_seconds", event.get("seconds", math.inf))
        if not 0 <= timestamp <= args.seconds:
            return
        if not math.isfinite(event["cost"]):
            raise ValueError("Nonfinite incumbent cost")
        history.append(dict(seconds=timestamp, cost=event["cost"], phase=event.get("phase")))
        if best is None or event["cost"] < best["cost"]:
            best = event

    def collect(stream, final=False):
        if args.method in {"sa", "hsa"}:
            while True:
                offset = stream.tell()
                line = stream.readline()
                if not line:
                    break
                if not final and not line.endswith(b"\n"):
                    stream.seek(offset)
                    break
                if line.startswith(b"{"):
                    observe(json.loads(line))
        else:
            # The other solvers atomically rename each completed event. Keep only
            # the best full layout and a compact record of all improvements.
            for path in events.glob("*.json"):
                observe(json.loads(path.read_bytes()))
                path.unlink()

    with stdout.open("wb") as log, stdout.open("rb") as stream, stderr.open("wb") as errors:
        started = time.monotonic()
        if use_paths:
            paths = OpenPaths(orders, distances, table_file, build=True)
            paths.export_index(table_file)
            env[ENV] = str(table_file)
            save(output / "OPEN_PATH_TABLE.json", paths.receipt)
        env.update(EQ_STARTED=str(started), EQ_DEADLINE_MONOTONIC=str(started + args.seconds))
        with subprocess.Popen(command, env=env, cwd=output, stdout=log, stderr=errors) as process:
            try:
                while True:
                    try:
                        process.wait(timeout=1)
                        break
                    except subprocess.TimeoutExpired:
                        collect(stream)
                        if time.monotonic() - started > args.seconds + 15:
                            raise TimeoutError("Solver did not exit after its deadline")
            except BaseException:
                process.kill()
                process.wait()
                raise
        elapsed = time.monotonic() - started
        collect(stream, final=True)

    history.sort(key=lambda row: row["seconds"])
    save(output / "HISTORY.json", history)
    result = dict(method=args.method, status="no_verified_incumbent", process_returncode=process.returncode,
                  process_elapsed_seconds=elapsed, incumbent_events=len(history), rejected=[],
                  packing_policy="FDPR_COMBO", binary_sha256=sha(command[0]))
    if use_paths:
        result.update(routing=paths.receipt["schema"], open_paths=paths.receipt)
    counts = re.findall(r"^COMBO (\d+) (\d+) (\d+) (\d+)$", stderr.read_text(errors="replace"), re.M)
    if process.returncode or len(counts) != 1:
        result.update(status="solver_error", rejected=["Check stderr.log and rebuild the industrial solvers"])
        return result
    queries, packed, unknown, area = map(int, counts[0])
    result["loading"] = dict(queries=queries, packed=packed, unknown=unknown, area_reject=area)
    if best is None:
        return result
    audit_start = time.monotonic()
    try:
        if not packed or queries != packed + unknown + area:
            raise ValueError("Inconsistent packing counters")
        contract = load_contract(orders, distances)
        if use_paths:
            ids = list(paths.order_index)
            for route in best["routes"]:
                actual = [ids[i] for i in route["customers"]]
                _, expected = paths.lookup(actual, verify=True)
                if actual != expected:
                    raise ValueError("incumbent does not use the canonical shortest open path")
        submitted = verify(best, contract)
        replay, audit = certify(best, contract, Packing())
        if submitted["cost"] != audit["cost"] or any(
            a["rectangles"] != b["rectangles"] for a, b in zip(best["routes"], replay["routes"], strict=True)
        ):
            raise ValueError("FDPR cost or coordinate replay mismatch")
    except (ValueError, RuntimeError, IndexError, KeyError, TypeError) as error:
        result["rejected"].append(str(error))
        return result
    save(output / "BEST_CERTIFIED.json", dict(event=replay, audit=audit))
    result.update(status="verified", cost=audit["cost"], cost_units="CNY", vehicles=audit["routes"],
                  items=audit["rectangles"], coordinate_replay=True, audit_seconds=time.monotonic() - audit_start,
                  best_at=best.get("solver_elapsed_seconds", best.get("seconds")))
    return result
