"""A run builds one open-path table before search. Workers map it read-only."""
import ctypes as ct
from functools import lru_cache
import hashlib
import itertools
import json
import math
import os
from pathlib import Path
import time

import numpy as np

from verify_timed import rows

SCHEMA = "exact-open-distinct-b4-fp64-v1"
LIB = Path(__file__).resolve().parent / "native/bin"
ENV = "FDPR_OPEN_PATH_TABLE"


class NativePaths(ct.Structure):
    _fields_ = [(name, ct.c_size_t) for name in ("cities", "orders", "entries")] + [
        (name, ct.c_void_p) for name in ("order_cities", "distances", "codes", "matrix")
    ]


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class OpenPaths:
    def __init__(self, orders, distances, file=None, build=False):
        started = time.monotonic()
        order_rows = rows(orders)
        depot, = {row[2] for row in order_rows}
        self.cities = sorted({row[3] for row in order_rows})
        n = len(self.cities)
        ids = {city: i for i, city in enumerate(self.cities)}
        self.order_index = {row[0]: i for i, row in enumerate(order_rows)}
        if len(self.order_index) != len(order_rows):
            raise ValueError("duplicate fixed order ID")
        self.order_cities = np.array([ids[row[3]] for row in order_rows], dtype=np.int32)
        self.offset = {k: sum(math.comb(n, j) for j in range(1, k)) for k in range(1, 6)}
        count = self.offset[5]
        if not n or count > 50_000_000:
            raise ValueError(f"unsupported open-path table size: {count}")
        dm = {}
        for start, end, km in rows(distances):
            if start != end:
                d = float(km)
                if not math.isfinite(d) or d <= 0 or dm.get((start, end), d) != d:
                    raise ValueError(f"invalid or inconsistent distance {start!r} to {end!r}")
                dm[start, end] = dm[end, start] = d
        names = [*self.cities, depot]
        self.matrix = np.array([[0. if x == y else dm[x, y] for y in names]
                                for x in names], dtype=np.float64)
        metadata = dict(schema=SCHEMA, cities=n, entries=count, orders=len(order_rows),
                        bytes=count * 9, orders_sha256=digest(orders), distances_sha256=digest(distances))
        if file is None and not build:
            raise ValueError("a path is required for read-only mapping")
        if file is None:
            storage = np.empty(count * 9, dtype=np.uint8)
        elif build:
            storage = np.memmap(file, dtype=np.uint8, mode="w+", shape=(9 * count,))
        else:
            receipt = json.loads(file.with_suffix(".json").read_text())
            if any(receipt.get(k) != v for k, v in metadata.items()) or file.stat().st_size != 9 * count:
                raise ValueError("open-path table differs from the current input or format")
            storage = np.memmap(file, dtype=np.uint8, mode="r")
            if hashlib.sha256(storage).hexdigest() != receipt["table_sha256"]:
                raise ValueError("damaged open-path table")
            self.receipt = receipt
        self.distances = storage[:8 * count].view(np.float64)
        self.codes = storage[8 * count:]
        if build:
            fill = ct.CDLL(str(LIB / "decoder_fast.so")).fdpr_build_open_paths
            fill.argtypes = [ct.c_void_p, ct.c_int, ct.c_void_p, ct.c_void_p, ct.c_size_t]
            fill.restype = ct.c_int
            status = fill(self.matrix.ctypes.data, n, self.distances.ctypes.data,
                          self.codes.ctypes.data, count)
            if status:
                raise RuntimeError(f"could not construct exact open-path table ({status})")
            if file is not None:
                storage.flush()
            self.receipt = dict(metadata, table_sha256=hashlib.sha256(storage).hexdigest(),
                                build_seconds=time.monotonic() - started)
            if file is not None:
                file.with_suffix(".json").write_text(json.dumps(self.receipt))
        for arr in (self.matrix, self.order_cities, self.distances, self.codes):
            arr.flags.writeable = False
        self.view = NativePaths(n, len(order_rows), count, self.order_cities.ctypes.data,
                                self.distances.ctypes.data, self.codes.ctypes.data,
                                self.matrix.ctypes.data)

    def export_index(self, file):
        """The single-process C++ comparison solvers use the same city IDs."""
        with Path(str(file) + ".index").open("xb") as out:
            np.array([len(self.cities)], dtype=np.int32).tofile(out)
            self.order_cities.tofile(out)
            self.matrix.tofile(out)

    def lookup(self, items, *, verify=False):
        """Return distance and order IDs. Break equal-city ties by input row."""
        items = tuple(items)
        if not 1 <= len(items) <= 4 or len(set(items)) != len(items):
            raise ValueError("expected one to four distinct fixed orders")
        order_city = {key: int(self.order_cities[self.order_index[key]]) for key in items}
        ids = sorted(set(order_city.values()))
        k = len(ids)
        slot = self.offset[k] + sum(math.comb(city, j + 1) for j, city in enumerate(ids))
        d, code = float(self.distances[slot]), int(self.codes[slot])
        stops = tuple(ids[(code >> (2 * j)) & 3] for j in range(k))
        if verify:
            # Independent exhaustive replay is outside the optimization budget.
            def length(perm):
                prev = len(self.cities)
                total = 0.
                for city in perm:
                    total += float(self.matrix[prev, city])
                    prev = city
                return total
            best = min((length(perm), perm) for perm in itertools.permutations(ids))
            if (d, stops) != best:
                raise ValueError("table entry fails independent shortest-path replay")
        visits = sorted(items, key=lambda key: (stops.index(order_city[key]), self.order_index[key]))
        return d, visits


def prepare(orders, distances):
    """Called inside the budget, before workers are started."""
    file = Path(os.environ[ENV])
    if file.exists():
        raise FileExistsError(file)
    return OpenPaths(orders, distances, file, build=True).receipt


def get_paths(orders, distances):
    file = os.environ.get(ENV)
    if not file and os.environ.get("OPTIMIZATION_CLOCK"):
        raise RuntimeError("missing run-specific open-path table")
    # A standalone evaluator also precomputes the entire table on first use.
    paths = [Path(orders).resolve(), Path(distances).resolve()]
    if file:
        paths += [Path(file), Path(file).with_suffix(".json")]
    return _load(*paths[:2], file, tuple((p.stat().st_mtime_ns, p.stat().st_size) for p in paths))


@lru_cache(maxsize=1)
def _load(orders, distances, file, stamps):
    return OpenPaths(orders, distances, Path(file) if file else None, build=not file)
