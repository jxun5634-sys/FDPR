"""Persistent process-pool scoring for LenovoPoc's C++ PocEval.

Each spawned process owns one C++ context and scores tasks serially.  This is
intentional: PocEval uses process-global mutable state.  Parallelism is across
processes, so a population of 50 particles can be submitted at once safely.
"""
from __future__ import annotations
import eq_events

import argparse
import atexit
import ctypes
from open_paths import NativePaths, get_paths
import array
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from random import Random
from typing import Iterable, Sequence

_CONTEXT = None
_DLL = None


class PocEvalError(RuntimeError):
    pass


class PocContext:
    def __init__(self, dll_path: str | Path, distance_csv: str | Path, order_csv: str | Path,
                 max_orders_per_vehicle: int = 4):
        self._dll = ctypes.CDLL(str(dll_path))
        self._dll.poc_context_create_exact.argtypes = [
            ctypes.POINTER(NativePaths), ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int
        ]
        self._dll.poc_context_create_exact.restype = ctypes.c_void_p
        self._dll.poc_context_share_order_count.argtypes = [ctypes.c_void_p]
        self._dll.poc_context_share_order_count.restype = ctypes.c_int
        self._dll.poc_context_evaluate.argtypes = [ctypes.c_void_p,
                                                   ctypes.POINTER(ctypes.c_int), ctypes.c_int,
                                                   ctypes.POINTER(ctypes.c_double),
                                                   ctypes.c_char_p, ctypes.c_int]
        self._dll.poc_context_evaluate.restype = ctypes.c_int
        self._set_diagnostics = getattr(self._dll, "poc_context_set_diagnostics", None)
        if self._set_diagnostics is not None:
            self._set_diagnostics.argtypes = [ctypes.c_void_p, ctypes.c_int]
            self._set_diagnostics.restype = ctypes.c_int
        self._set_dynamic_retype = getattr(self._dll, "poc_context_set_dynamic_retype", None)
        if self._set_dynamic_retype is not None:
            self._set_dynamic_retype.argtypes = [ctypes.c_void_p, ctypes.c_int]
            self._set_dynamic_retype.restype = ctypes.c_int
        self._dll.poc_context_destroy.argtypes = [ctypes.c_void_p]
        self._dll.poc_context_destroy.restype = None
        self._last_route_count = getattr(self._dll, "poc_context_last_route_count", None)
        if self._last_route_count is not None:
            self._last_route_count.argtypes = [ctypes.c_void_p]
            self._last_route_count.restype = ctypes.c_int
        self._downsize_stat_functions = {}
        for name in (
            "last_downgraded_routes",
            "last_downsize_weight_rejects",
            "last_downsize_area_rejects",
            "last_downsize_skyline_checks",
        ):
            function = getattr(self._dll, f"poc_context_{name}", None)
            if function is not None:
                function.argtypes = [ctypes.c_void_p]
                function.restype = ctypes.c_int
                self._downsize_stat_functions[name] = function
        self._validation_stat_functions = {}
        for name in (
            "last_validation_errors",
            "last_coverage_errors",
            "last_weight_errors",
            "last_packing_errors",
            "last_order_limit_errors",
        ):
            function = getattr(self._dll, f"poc_context_{name}", None)
            if function is not None:
                function.argtypes = [ctypes.c_void_p]
                function.restype = ctypes.c_int
                self._validation_stat_functions[name] = function
        self._validation_detail = getattr(
            self._dll, "poc_context_last_validation_detail", None
        )
        if self._validation_detail is not None:
            self._validation_detail.argtypes = [ctypes.c_void_p]
            self._validation_detail.restype = ctypes.c_char_p
        self._route_detail = getattr(
            self._dll, "poc_context_last_route_detail", None
        )
        if self._route_detail is not None:
            self._route_detail.argtypes = [ctypes.c_void_p]
            self._route_detail.restype = ctypes.c_char_p
        error = ctypes.create_string_buffer(2048)
        self._paths = get_paths(order_csv, distance_csv)
        self._handle = self._dll.poc_context_create_exact(
            ctypes.byref(self._paths.view), str(distance_csv).encode(), str(order_csv).encode(), error, len(error)
        )
        if not self._handle:
            raise PocEvalError(error.value.decode(errors="replace"))
        self.order_count = self._dll.poc_context_share_order_count(self._handle)
        self._array_type = ctypes.c_int * self.order_count
        self._fast_array = (os.environ.get('FDPR_FAST_PYTHON') == '1'
                            and array.array('i').itemsize == ctypes.sizeof(ctypes.c_int))
        self._set_order_limit = getattr(
            self._dll, "poc_context_set_max_orders_per_vehicle", None
        )
        if self._set_order_limit is not None:
            self._set_order_limit.argtypes = [ctypes.c_void_p, ctypes.c_int]
            self._set_order_limit.restype = ctypes.c_int
            status = self._set_order_limit(self._handle, max_orders_per_vehicle)
            if status:
                raise PocEvalError(
                    f"failed to set max-orders-per-vehicle={max_orders_per_vehicle}"
                )

    def set_dynamic_retype(self, enabled: bool) -> bool:
        """Enable/disable dynamic vehicle retyping when the DLL supports it."""
        if self._set_dynamic_retype is None:
            return False
        status = self._set_dynamic_retype(self._handle, 1 if enabled else 0)
        if status:
            raise PocEvalError("failed to set dynamic retype mode")
        return True

    def set_diagnostics(self, enabled: bool) -> bool:
        """Enable expensive report/validation work when the DLL supports it.

        Returns False for older DLLs that do not export the optional switch.
        """
        if self._set_diagnostics is None:
            return False
        status = self._set_diagnostics(self._handle, 1 if enabled else 0)
        if status:
            raise PocEvalError("failed to set PocEval diagnostics mode")
        return True

    def evaluate(self, permutation: Sequence[int]) -> float:
        if len(permutation) != self.order_count:
            raise ValueError(f"expected {self.order_count} shareable orders, got {len(permutation)}")
        if self._fast_array:
            try:
                storage = array.array('i', permutation)
                values = self._array_type.from_buffer(storage)
            except OverflowError:
                values = self._array_type(*permutation)
        else:
            values = self._array_type(*permutation)
        cost = ctypes.c_double()
        error = ctypes.create_string_buffer(2048)
        status = self._dll.poc_context_evaluate(self._handle, values, len(permutation),
                                                ctypes.byref(cost), error, len(error))
        if status:
            raise PocEvalError(error.value.decode(errors="replace"))
        eq_events.decoder_solution(self, permutation, cost.value)
        return cost.value

    def last_route_count(self) -> int:
        if self._last_route_count is None:
            raise PocEvalError("this PocEval DLL does not export route-count statistics")
        return int(self._last_route_count(self._handle))

    def last_downsize_statistics(self) -> dict[str, int]:
        if not self._downsize_stat_functions:
            raise PocEvalError("this PocEval DLL does not export downsizing statistics")
        return {
            name: int(function(self._handle))
            for name, function in self._downsize_stat_functions.items()
        }

    def last_validation_statistics(self) -> dict[str, int]:
        if not self._validation_stat_functions:
            raise PocEvalError("this PocEval DLL does not export validation statistics")
        return {
            name: int(function(self._handle))
            for name, function in self._validation_stat_functions.items()
        }

    def last_validation_detail(self) -> str:
        if self._validation_detail is None:
            raise PocEvalError("this PocEval DLL does not export validation details")
        return self._validation_detail(self._handle).decode(errors="replace")

    def last_route_detail(self) -> str:
        if self._route_detail is None:
            raise PocEvalError("this PocEval DLL does not export route details")
        return self._route_detail(self._handle).decode(errors="replace")

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._dll.poc_context_destroy(self._handle)
            self._handle = None


def _close_worker() -> None:
    global _CONTEXT
    if _CONTEXT is not None:
        _CONTEXT.close()
        _CONTEXT = None


def _init_worker(dll_path: str, distance_csv: str, order_csv: str,
                 diagnostics_enabled: bool, dynamic_retype: bool,
                 max_orders_per_vehicle: int = 4) -> None:
    global _CONTEXT
    _CONTEXT = PocContext(
        dll_path, distance_csv, order_csv,
        max_orders_per_vehicle=max_orders_per_vehicle
    )
    _CONTEXT.set_diagnostics(diagnostics_enabled)
    _CONTEXT.set_dynamic_retype(dynamic_retype)
    atexit.register(_close_worker)


def _evaluate_one(permutation: Sequence[int]) -> float:
    if _CONTEXT is None:
        raise RuntimeError("PocEval worker was not initialized")
    return _CONTEXT.evaluate(permutation)


def _evaluate_indexed_batch(
    batch: Sequence[tuple[int, Sequence[int]]],
) -> list[tuple[int, float]]:
    if _CONTEXT is None:
        raise RuntimeError("PocEval worker was not initialized")
    return [(index, _CONTEXT.evaluate(permutation))
            for index, permutation in batch]


class PocEvalPool:
    """Long-lived, process-isolated evaluator for all generations of IDPSO."""
    def __init__(self, dll_path: str | Path, distance_csv: str | Path, order_csv: str | Path,
                 workers: int | None = None, diagnostics_enabled: bool = False,
                 dynamic_retype: bool = True,
                 sticky_workers: bool = False, chunksize: int = 1,
                 balanced_batches: bool = False,
                 max_orders_per_vehicle: int = 4):
        cpu_count = __import__("os").cpu_count() or 1
        self.workers = workers or min(50, max(1, cpu_count - 2))
        self.sticky_workers = sticky_workers
        if chunksize < 1:
            raise ValueError("chunksize must be at least 1")
        self.chunksize = chunksize
        self.balanced_batches = balanced_batches
        self._args = (str(dll_path), str(distance_csv), str(order_csv), diagnostics_enabled,
                      dynamic_retype, max_orders_per_vehicle)
        if sticky_workers:
            # One single-process executor per logical worker makes affinity
            # explicit. Particle i can always return to worker i % workers,
            # keeping the process-local packing cache near its own lineage.
            self._sticky_pools = [
                ProcessPoolExecutor(max_workers=1, initializer=_init_worker,
                                    initargs=self._args)
                for _ in range(self.workers)
            ]
            self._pool = None
        else:
            self._sticky_pools = []
            self._pool = ProcessPoolExecutor(max_workers=self.workers,
                                             initializer=_init_worker, initargs=self._args)

    def evaluate_population(self, population: Iterable[Sequence[int]],
                            affinity: Sequence[int] | None = None) -> list[float]:
        # map preserves population order, so particle i receives fitness[i].
        if not self.sticky_workers:
            assert self._pool is not None
            if self.balanced_batches:
                tasks = list(population)
                if not tasks:
                    return []
                batch_count = min(self.workers, len(tasks))
                batches: list[list[tuple[int, Sequence[int]]]] = [
                    [] for _ in range(batch_count)
                ]
                for index, permutation in enumerate(tasks):
                    batches[index % batch_count].append((index, permutation))
                results: list[float] = [0.0] * len(tasks)
                for completed in self._pool.map(
                    _evaluate_indexed_batch, batches, chunksize=1
                ):
                    for index, cost in completed:
                        results[index] = cost
                return results
            return list(self._pool.map(_evaluate_one, population,
                                       chunksize=self.chunksize))
        tasks = list(population)
        keys = list(range(len(tasks))) if affinity is None else list(affinity)
        if len(keys) != len(tasks):
            raise ValueError("affinity must contain one worker key per permutation")
        futures = [
            self._sticky_pools[key % self.workers].submit(_evaluate_one, permutation)
            for permutation, key in zip(tasks, keys)
        ]
        return [future.result() for future in futures]

    def close(self) -> None:
        if self._pool is not None:
            self._pool.shutdown(wait=True, cancel_futures=False)
        for pool in self._sticky_pools:
            pool.shutdown(wait=True, cancel_futures=False)

    def __enter__(self) -> "PocEvalPool":
        return self

    def __exit__(self, *_unused) -> None:
        self.close()


def main() -> None:
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Smoke-test 50 concurrent PocEval particles")
    parser.add_argument("--dll", default=root / "x64" / "Release" / "poc_eval_bridge.dll")
    parser.add_argument("--distance", required=True)
    parser.add_argument("--orders", required=True)
    parser.add_argument("--particles", type=int, default=50)
    parser.add_argument("--workers", type=int, default=None)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    probe = PocContext(args.dll, args.distance, args.orders)
    n = probe.order_count
    reference = list(range(n))
    reference_cost = probe.evaluate(reference)
    probe.close()
    rng = Random(args.seed)
    population = []
    for _ in range(args.particles):
        permutation = reference[:]
        rng.shuffle(permutation)
        population.append(permutation)
    with PocEvalPool(args.dll, args.distance, args.orders, args.workers) as pool:
        costs = pool.evaluate_population(population)
    print({"share_orders": n, "particles": len(population), "workers": pool.workers,
           "reference_cost": reference_cost, "best_cost": min(costs), "worst_cost": max(costs)})


if __name__ == "__main__":
    main()
