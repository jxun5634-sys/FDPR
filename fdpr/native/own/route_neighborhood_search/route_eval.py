"""ctypes wrapper for the strict arbitrary-route evaluator."""

from __future__ import annotations

import ctypes
from open_paths import NativePaths, get_paths
from pathlib import Path
from typing import Iterable


class RouteEvalError(RuntimeError):
    pass


class RouteEvaluator:
    def __init__(
        self,
        dll: str | Path,
        distance_csv: str | Path,
        order_csv: str | Path,
        max_orders_per_vehicle: int = 4,
    ) -> None:
        self._dll = ctypes.CDLL(str(dll))
        bits = getattr(self._dll, "route_context_distance_precision_bits", None)
        if bits is None:
            raise RouteEvalError("Float64 distance evaluator required")
        bits.restype = ctypes.c_int
        if bits() != 64:
            raise RouteEvalError("Distance precision must be float64")
        self._bind()
        error = ctypes.create_string_buffer(1024)
        self._paths = get_paths(order_csv, distance_csv)
        self._context = self._dll.route_context_create_exact(
            ctypes.byref(self._paths.view),
            str(distance_csv).encode(),
            str(order_csv).encode(),
            error,
            len(error),
        )
        if not self._context:
            raise RouteEvalError(error.value.decode(errors="replace"))
        self.order_count = self._dll.route_context_order_count(self._context)
        setter = getattr(self._dll, "route_context_set_max_orders_per_vehicle", None)
        if setter is not None:
            setter.argtypes = [ctypes.c_void_p, ctypes.c_int]
            setter.restype = ctypes.c_int
            status = setter(self._context, max_orders_per_vehicle)
            if status:
                raise RouteEvalError(
                    f"failed to set max-orders-per-vehicle={max_orders_per_vehicle}"
                )
        self.order_ids = [
            self._dll.route_context_order_id(self._context, index).decode()
            for index in range(self.order_count)
        ]
        self.order_index = {
            order_id: index for index, order_id in enumerate(self.order_ids)
        }

    def _bind(self) -> None:
        dll = self._dll
        dll.route_context_create_exact.argtypes = [
            ctypes.POINTER(NativePaths),
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
        ]
        dll.route_context_create_exact.restype = ctypes.c_void_p
        dll.route_context_order_count.argtypes = [ctypes.c_void_p]
        dll.route_context_order_count.restype = ctypes.c_int
        dll.route_context_order_id.argtypes = [ctypes.c_void_p, ctypes.c_int]
        dll.route_context_order_id.restype = ctypes.c_char_p
        dll.route_context_evaluate.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_int),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_int),
            ctypes.c_char_p,
            ctypes.c_int,
        ]
        dll.route_context_evaluate.restype = ctypes.c_int
        dll.route_context_last_detail.argtypes = [ctypes.c_void_p]
        dll.route_context_last_detail.restype = ctypes.c_char_p
        dll.route_context_destroy.argtypes = [ctypes.c_void_p]
        dll.route_context_destroy.restype = None

    def evaluate(
        self,
        fragments: Iterable[tuple[str, int]],
        *,
        enumerate_packing_orders: bool = True,
    ) -> dict:
        values = [(self.order_index[order_id], int(quantity))
                  for order_id, quantity in fragments]
        n = len(values)
        indices = (ctypes.c_int * n)(*(index for index, _ in values))
        quantities = (ctypes.c_int * n)(*(quantity for _, quantity in values))
        packing_order = (ctypes.c_int * n)()
        cost = ctypes.c_double()
        distance = ctypes.c_double()
        vehicle = ctypes.c_float()
        attempts = ctypes.c_int()
        error = ctypes.create_string_buffer(1024)
        status = self._dll.route_context_evaluate(
            self._context,
            indices,
            quantities,
            n,
            int(enumerate_packing_orders),
            ctypes.byref(cost),
            ctypes.byref(distance),
            ctypes.byref(vehicle),
            packing_order,
            ctypes.byref(attempts),
            error,
            len(error),
        )
        if status:
            raise RouteEvalError(
                f"status={status}: {error.value.decode(errors='replace')}"
            )
        ordered_fragments = [
            (self.order_ids[values[position][0]], values[position][1])
            for position in packing_order
        ]
        detail = self._dll.route_context_last_detail(self._context)
        return {
            "cost": cost.value,
            "distance": distance.value,
            "vehicle": vehicle.value,
            "packing_order": ordered_fragments,
            "skyline_attempts": attempts.value,
            "detail": detail.decode(errors="replace") if detail else "",
        }

    def close(self) -> None:
        if getattr(self, "_context", None):
            self._dll.route_context_destroy(self._context)
            self._context = None

    def __enter__(self) -> "RouteEvaluator":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()
