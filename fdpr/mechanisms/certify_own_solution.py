"""Verify exact travel, fixed assignments and independent packing geometry."""
import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
R10 = ROOT.parent.parent / 'external/common'
sys.path.insert(0, str(R10))
sys.path.insert(0, str(ROOT.parent))
import verify_run as witness_verifier
from verify_run import Packing, certify
from verify_timed import load_contract, rows, VEHICLES

# Use the locally compatible frozen packing binary whose solutions we audit;
# R10's remote-built binary requires a newer glibc. Rectangle verification is
# still performed by the independent pure-Python verifier imported above.
PACKING_PACKAGE = ROOT.parent / 'native'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--solution', type=Path, required=True)
    ap.add_argument('--input-dir', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    os.environ['FDPR_FIXED_SUBORDERS'] = '1'
    orders = args.input_dir/'OrderData_need_3.csv'
    distance = args.input_dir/'distance_need_1.csv'
    contract = load_contract(orders, distance)
    from open_paths import get_paths
    paths = get_paths(orders, distance)
    fixed, _ = contract
    input_rows = [r for r in rows(orders) if len(r) >= 11 and
                  min(int(r[5]), float(r[6]), float(r[8]), float(r[9])) > 0]
    ids = [r[0] for r in input_rows]
    if len(ids) != len(set(ids)) or len(ids) != len(fixed):
        raise ValueError('Input order mapping is not bijective')
    index = {key: i for i, key in enumerate(ids)}
    solution = json.loads(args.solution.read_text())
    event = dict(customers=len(ids), routes=[], cost=0.0)
    deltas = []
    route_costs = []
    for route in solution['selected_routes']:
        customers = [index[i] for i in route['items']]
        if not 1 <= len(customers) <= 4:
            raise ValueError('Order count outside B=4')
        if any(q != fixed[index[i]]['quantity'] for i, q in route['items'].items()):
            raise ValueError('Changed fixed-order quantity')
        v = next(i for i, label in enumerate((7.6, 9.6, 12.5, 16.5))
                 if abs(float(route['vehicle'])-label) < 1e-4)
        d, ordered = paths.lookup(route["items"], verify=True)
        visits = [index[key] for key in ordered]
        if not math.isclose(d, float(route["route_distance"]), rel_tol=0, abs_tol=1e-8):
            raise ValueError("Submitted route does not have the shortest open distance")
        cost = VEHICLES[v][1]*d+500*(len(visits)-1)
        delta = cost-float(route['route_cost'])
        if not math.isfinite(delta) or abs(delta) > 1e-7:
            raise ValueError('Submitted route cost inconsistent with witness')
        deltas.append(delta)
        event['routes'].append(dict(customers=list(visits), vehicle_index=v))
        route_costs.append(cost)
    event['cost'] = math.fsum(route_costs)
    if not math.isclose(event['cost'], float(solution['selected_cost']), rel_tol=0, abs_tol=1e-5):
        raise ValueError('Incorrect total for the submitted route pool')
    certified, audit = certify(event, contract, Packing())
    report = dict(status='passed', audit=audit, event=certified,
                  submitted_cost=sum(float(r['route_cost']) for r in solution['selected_routes']),
                  recomputed_cost=event['cost'], cost_delta=sum(deltas),
                  maximum_abs_route_cost_delta=max(map(abs, deltas), default=0),
                  witness_source='packing replay; independent rectangle checks; unchanged membership and vehicle',
                  solution=str(args.solution),
                  packing_binary_sha256=hashlib.sha256((PACKING_PACKAGE/'bin/decoder_fast.so').read_bytes()).hexdigest(),
                  solution_sha256=hashlib.sha256(args.solution.read_bytes()).hexdigest(),
                  orders_sha256=hashlib.sha256(orders.read_bytes()).hexdigest())
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps({k:v for k,v in report.items() if k != 'event'}))


if __name__ == '__main__':
    main()
