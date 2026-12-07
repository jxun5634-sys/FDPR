"""Independent verification of the actual packing certificates emitted by SA."""
import csv
import io
import math
import os
from pathlib import Path

VEHICLES = [(8000, 5.5, 7.2, 2.3), (14000, 6.5, 9.1, 2.3),
            (24000, 9, 12.1, 2.5), (27000, 10, 16.1, 2.5)]


def rows(path):
    raw = Path(path).read_bytes()
    for encoding in ('utf-8-sig', 'gb18030'):
        try:
            return list(csv.reader(io.StringIO(raw.decode(encoding))))[1:]
        except UnicodeDecodeError:
            pass
    raise ValueError('unknown input encoding')


def load_contract(orders_path, distance_path):
    fixed = []
    for row in rows(orders_path):
        if len(row) < 11:
            continue
        n, weight, length, width = int(row[5]), float(row[6]), float(row[8]), float(row[9])
        if min(n, weight, length, width) <= 0:
            continue
        if os.environ.get('FDPR_FIXED_SUBORDERS') == '1':
            # The release input has already been split.  Its rows are the
            # fixed orders used for coverage, B=4, and the consolidation fee.
            fixed.append(dict(start=row[2], end=row[3], quantity=n,
                              weight=weight, length=length, width=width))
        else:
            cap = min(math.floor(27000 / (weight / n)),
                      math.floor(16.1 * 2.5 / (length * width)),
                      max(math.floor(16.1 / length) * math.floor(2.5 / width),
                          math.floor(16.1 / width) * math.floor(2.5 / length)))
            if cap < 1:
                raise ValueError('unloadable source order')
            for offset in range(0, n, cap):
                take = min(cap, n - offset)
                fixed.append(dict(start=row[2], end=row[3], quantity=take,
                                  weight=take * weight / n, length=length,
                                  width=width))
    distances = {}
    for row in rows(distance_path):
        if len(row) >= 3:
            distances[row[0], row[1]] = distances[row[1], row[0]] = float(row[2])
    return fixed, distances


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify(event, contract):
    fixed, distances = contract
    require(event['customers'] == len(fixed), 'fixed-order count mismatch')
    cover, total, rectangles = [], 0.0, 0
    for route in event['routes']:
        orders, vi = route['customers'], route['vehicle_index']
        require(type(vi) is int and 0 <= vi < 4, 'invalid vehicle')
        require(1 <= len(orders) <= 4, 'invalid orders per route')
        require(all(type(i) is int and 0 <= i < len(fixed) for i in orders), 'invalid order index')
        cap, rate, length, width = VEHICLES[vi]
        require(sum(fixed[i]['weight'] for i in orders) <= cap + 1e-6, 'overweight')
        previous, distance, items = fixed[orders[0]]['start'], 0.0, []
        for i in orders:
            order = fixed[i]
            dest = order['end']
            # Missing non-diagonal distances are an input/implementation error,
            # not permission to accept the native loader's zero fallback.
            distance += distances.get((previous, dest), 0.0) if previous == dest else distances[previous, dest]
            previous = dest
            items.extend([sorted((order['length'], order['width']))] * order['quantity'])
        positions = route['rectangles']
        require(all(len(p) == 4 and all(math.isfinite(v) for v in p) for p in positions), 'bad rectangle')
        dimensions = sorted(sorted(p[2:]) for p in positions)
        items.sort()
        require(len(items) == len(dimensions), 'packing item count mismatch')
        require(all(math.isclose(a, b, abs_tol=1e-8, rel_tol=1e-10)
                    for want, actual in zip(items, dimensions) for a, b in zip(want, actual)), 'packing dimensions mismatch')
        for j, (x, y, w, l) in enumerate(positions):
            require(min(w, l) > 0 and min(x, y) >= -1e-6 and x + w <= width + 1e-6
                    and y + l <= length + 1e-6, 'packing outside vehicle')
            for xx, yy, ww, ll in positions[:j]:
                require(min(x + w, xx + ww) - max(x, xx) <= 1e-6 or
                        min(y + l, yy + ll) - max(y, yy) <= 1e-6, 'packing overlap')
        cover.extend(orders)
        total += rate * distance + 500 * (len(orders) - 1)
        rectangles += len(positions)
    require(sorted(cover) == list(range(len(fixed))), 'solution coverage mismatch')
    require(math.isfinite(event['cost']) and math.isclose(total, event['cost'], rel_tol=1e-10, abs_tol=1e-5),
            'objective mismatch')
    return dict(status='passed', orders=len(fixed), routes=len(event['routes']), rectangles=rectangles, cost=total)
