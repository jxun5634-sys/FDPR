"""Collect in-budget improvements and validate layouts under the selected policy."""
import json
import math
import re
import subprocess
import time
from itertools import groupby, permutations

from fdpr.campaign import save, sha
from verify_run import PACKING_POLICY, Packing, certify
from verify_timed import load_contract, verify


def verify_ils_order(event, contract):
    """Check the submitted open path independently, by distinct stops."""
    fixed, distances = contract
    for number, route in enumerate(event["routes"], 1):
        ids = route["customers"]
        depot = fixed[ids[0]]["start"]
        stops = tuple(city for city, _ in groupby(fixed[i]["end"] for i in ids))
        if len(stops) != len(set(stops)):
            raise ValueError(f"ILS-BR route {number} revisits a destination")

        def length(order):
            return sum(distances[a, b] if a != b else 0.0
                       for a, b in zip((depot,) + order, order))

        if length(stops) > min(map(length, permutations(stops))) + 1e-8:
            raise ValueError(f"ILS-BR route {number} has a shorter legal permutation")


def run_and_verify(args, command, env, orders, distances):
    # Comparisons keep their own visit order, even when called from an FDPR environment.
    env.pop("FDPR_OPEN_PATH_TABLE", None)
    output = args.output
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
            # The remaining methods atomically rename each completed event. Keep only
            # the best full layout and a compact record of all improvements.
            for path in events.glob("*.json"):
                observe(json.loads(path.read_bytes()))
                path.unlink()

    with stdout.open("wb") as log, stdout.open("rb") as stream, stderr.open("wb") as errors:
        started = time.monotonic()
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
                  packing_policy=PACKING_POLICY, binary_sha256=sha(command[0]),
                  routing="native-" + args.method)
    diagnostics = stderr.read_text(errors="replace")
    original = args.method == "ils-br" and getattr(args, "original_packing", False)
    if original:
        result["packing_policy"] = "ILS_BR_TP_BF_V1"
        counts = re.findall(r"^ILS_BR_TP_BF_V1" + r" (\d+)" * 12 + "$", diagnostics, re.M)
        if re.search(r"^COMBO ", diagnostics, re.M):
            raise ValueError("Common packer used in original packing experiment")
    else:
        counts = re.findall(r"^COMBO (\d+) (\d+) (\d+) (\d+)$", diagnostics, re.M)
    if process.returncode or len(counts) != 1:
        result.update(status="solver_error", rejected=["Check stderr.log and rebuild the comparison solvers"])
        return result
    queries, packed, unknown, area = map(int, counts[0][:4])
    result["loading"] = dict(queries=queries, packed=packed, unknown=unknown, area_reject=area)
    if original:
        tp, bf, nt, nb, a, b, cut, draws = map(int, counts[0][4:])
        if not (cut <= 1 and tp == packed + unknown + cut and draws == tp + bf
                and packed == a + b and b + unknown <= bf <= tp - a
                and tp <= nt and bf <= nb):
            raise ValueError("Invalid TP/BF accounting")
        result["loading"].update(tp_calls=tp, bf_calls=bf, tp_trials=nt, bf_trials=nb,
                                 tp_ok=a, bf_ok=b, interrupted=cut, beta_draws=draws)
    if best is None:
        return result
    audit_start = time.monotonic()
    try:
        if not packed or queries != packed + unknown + area:
            raise ValueError("Inconsistent packing counters")
        contract = load_contract(orders, distances)
        submitted = verify(best, contract)
        if args.method == "ils-br":
            if "order=local-permutation-v1 " not in diagnostics:
                raise ValueError("Rebuild ILS-BR with local route permutations")
            verify_ils_order(best, contract)
            result["visit_order"] = "local-permutation-v1"
        if original:
            # verify() already checked the submitted coordinates. Retain these
            # exact positions, never replace a loading by a different heuristic.
            replay = best
            audit = dict(submitted, certificate_source="ils_br_original_coordinates")
            for route in replay["routes"]:
                route["packing_policy"] = result["packing_policy"]
        else:
            replay, audit = certify(best, contract, Packing())
        if submitted["cost"] != audit["cost"] or any(
            a["rectangles"] != b["rectangles"] for a, b in zip(best["routes"], replay["routes"], strict=True)
        ):
            raise ValueError("Cost or coordinate replay mismatch")
    except (ValueError, RuntimeError, IndexError, KeyError, TypeError) as error:
        result["rejected"].append(str(error))
        return result
    save(output / "BEST_CERTIFIED.json", dict(event=replay, audit=audit))
    result.update(status="verified", cost=audit["cost"], cost_units="CNY", vehicles=audit["routes"],
                  items=audit["rectangles"], coordinate_replay=True, audit_seconds=time.monotonic() - audit_start,
                  best_at=best.get("solver_elapsed_seconds", best.get("seconds")))
    return result
