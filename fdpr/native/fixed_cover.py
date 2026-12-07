"""Exact cover of fixed preprocessing chunks, preserving identical multiplicity."""
from collections import Counter
import math
import os

import numpy as np


def chunks_from_row(row):
    count, weight, length, width = int(row[5]), float(row[6]), float(row[8]), float(row[9])
    if os.environ.get('FDPR_FIXED_SUBORDERS') == '1':
        if count < 1 or weight <= 0 or length <= 0 or width <= 0:
            raise ValueError('unloadable fixed order')
        return [count]
    # A row may be carried in pieces across routes, so the bookkeeping keeps the
    # largest piece the vehicle can hold and one remainder.  The consolidation
    # fee and the four-order limit are NOT taken from this decomposition any
    # more (see route_chunks below): they count the distinct input rows on the
    # route, which is what the decoder charges and what the manuscript defines.
    capacity = min(math.floor(27000 / (weight / count)),
                   math.floor(16.1 * 2.5 / (length * width)),
                   max(math.floor(16.1 / length) * math.floor(2.5 / width),
                       math.floor(16.1 / width) * math.floor(2.5 / length)))
    if capacity < 1:
        raise ValueError('unloadable fixed order')
    capacity = max(1, min(capacity, count))
    pieces = []
    remaining = count
    while remaining > 0:
        take = min(capacity, remaining)
        pieces.append(take)
        remaining -= take
    return pieces


def route_chunks(items, orders):
    """Pieces carried on a route, keyed by (row, piece size).

    A row that is split across routes contributes one entry per route; the
    fee and the four-order limit use the number of distinct rows, so this
    decomposition is used only for the quantity bookkeeping of the MILP.
    """
    assigned = Counter()
    for key, quantity in items.items():
        quantity = int(quantity)
        if quantity <= 0:
            raise ValueError('nonpositive route quantity')
        total = sum(orders[key]['fixed_chunks'])
        if quantity > total:
            raise ValueError('route carries more than the row holds')
        assigned[key] = quantity
    if not 1 <= len(assigned) <= 4:
        raise ValueError('route must contain one to four orders')
    return +assigned


def matrix_for(columns, orders):
    # Coverage is tracked per order (the total quantity the order needs), and a
    # column contributes the amount of that order it actually carries.
    requirements = Counter({key: sum(order['fixed_chunks'])
                            for key, order in orders.items()})
    keys = list(requirements)
    row_index = {key: i for i, key in enumerate(keys)}
    matrix = np.zeros((len(keys), len(columns)), dtype=float)
    for j, column in enumerate(columns):
        for key, quantity in route_chunks(column.items, orders).items():
            matrix[row_index[key], j] = quantity
    return matrix, np.array([requirements[key] for key in keys], dtype=float)
