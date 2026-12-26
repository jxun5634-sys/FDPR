"""Check the 48 released inputs against exhaustive open-path enumeration."""
import csv
from collections import Counter
import itertools
import json
import math
import os
from pathlib import Path
import random
import re
from tempfile import TemporaryDirectory

from fdpr.campaign import REPO, MS, environment

os.environ.update(environment(1))
from open_paths import ENV, get_paths, prepare
from parallel_poceval import PocContext
from route_eval import RouteEvaluator
from verify_timed import load_contract, rows, VEHICLES


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check_case(case):
    folder = REPO / "data/industrial" / case
    orders, distances = folder / "OrderData_need_3.csv", folder / "distance_need_1.csv"
    records = rows(orders)
    ids = [row[0] for row in records]
    index = {key: i for i, key in enumerate(ids)}
    fixed, matrix = load_contract(orders, distances)
    origin = fixed[0]["start"]
    rng = random.Random(314159)
    receipt = prepare(orders, distances)
    table = get_paths(orders, distances)
    count = Counter()

    def independent(keys):
        cities = sorted({fixed[index[key]]["end"] for key in keys})

        def distance(order):
            previous = origin
            d = 0.0
            for dest in order:
                if dest != previous:
                    d += matrix[previous, dest]
                previous = dest
            return d

        best, sequence = min((distance(p), p) for p in itertools.permutations(cities))
        expected = sorted(keys, key=lambda key: (sequence.index(fixed[index[key]]["end"]), index[key]))
        d, visits = table.lookup(keys)
        require((d, visits) == (best, expected), (case, keys, d, best))
        count["routes"] += 1
        count["permutations"] += math.factorial(len(cities))
        count["same_city"] += int(len(keys) != len(cities))
        return best

    for k in range(1, 5):
        for _ in range(100):
            independent(rng.sample(ids, k))

    # Check the actual fast and trace binaries, not just the table builder.
    order = list(range(len(records)))
    rng.shuffle(order)
    for name in ("decoder_fast.so", "decoder_trace.so"):
        ctx = PocContext(MS / "bin" / name, distances, orders)
        try:
            ctx.set_diagnostics(True)
            total = ctx.evaluate(order)
            lines = ctx.last_route_detail().splitlines()
            cover, costs = {}, []
            for line in lines:
                vehicle = float(re.search(r"vehicle=(\S+)", line)[1])
                items = re.findall(r"(E\d+)x(\d+)", line)
                for key, amount in items:
                    require(key not in cover, (case, name, key))
                    cover[key] = int(amount)
                km = independent([key for key, _ in items])
                v = (7.6, 9.6, 12.5, 16.5).index(vehicle)
                costs.append(km * VEHICLES[v][1] + 500 * (len(items) - 1))
            require(cover == {t[0]: int(t[5]) for t in records}, (case, name, "coverage"))
            require(abs(math.fsum(costs) - total) < 1e-5, (case, name, total, math.fsum(costs)))
            count[name] = len(lines)
        finally:
            ctx.close()

    with RouteEvaluator(MS / "bin/routeeval.so", distances, orders) as evaluator:
        if case == "G02-class06":
            # A greedy tour is 1069.048 km. The optimal tour is 1015.835 km.
            keys = ["E000032", "E000073", "E000011", "E000063"]
            for perm in itertools.permutations(keys):
                result = evaluator.evaluate([(key, int(records[index[key]][5])) for key in perm])
                require(result["distance"] == independent(perm) and
                        abs(result["distance"] - 1015.835) < 1e-8 and
                        abs(result["cost"] - 11658.35) < 1e-7, (case, result))
                count["counterexample"] += 1
        for line in lines:
            items = [(key, int(q)) for key, q in re.findall(r"(E\d+)x(\d+)", line)]
            km = independent([key for key, _ in items])
            result = evaluator.evaluate(items)
            require(result["distance"] == km, (case, items, km, result))
            count["routeeval.so"] += 1
    return dict(case=case, **receipt, checks=dict(count))


def main():
    with (REPO / "data/industrial/cases.csv").open(encoding="utf-8-sig") as file:
        cases = list(csv.DictReader(file))
    require(len(cases) == 48, "expected 48 cases")
    for case in cases:
        with TemporaryDirectory(prefix="check-open-paths-") as tmp:
            os.environ[ENV] = str(Path(tmp) / "table.bin")
            report = check_case(case["case"])
            require(all(report[k] == case[k] for k in ("orders_sha256", "distances_sha256")),
                    "wrong release inputs")
            print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
