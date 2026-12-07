"""Repository-relative paths and process environment for FDPR."""
import hashlib
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
KERNEL = ROOT / "kernel"
OLD = ROOT
F = ROOT / "mechanisms"
MS = ROOT / "native"
REPO = ROOT.parent
PATHS = [ROOT, KERNEL, F, MS, REPO / "external/common"]
PATHS += [MS / "own" / name for name in ("official", "poc_parallel_eval", "route_neighborhood_search", "segmented_sequence_search")]


def save(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def setup():
    sys.path[:0] = [str(path) for path in PATHS if str(path) not in sys.path]
    os.environ["PYTHONPATH"] = os.pathsep.join(map(str, PATHS))
    for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ[name] = "1"


def environment(workers):
    setup()
    flags = json.loads((ROOT / "SPECIALIZED_FLAGS.json").read_text(encoding="utf-8"))
    flags.update(
        FDPR_FAST_INPLACE_APPEND=False,
        FDPR_FAST_NATIVE_SWAPS=True,
        FDPR_FAST_ROUTE_CITY_PRICING=False,
        FDPR_FAST_INDEXED_PACK_SUCCESS=False,
        FDPR_FAST_COMPACT_SEQUENCE_CACHE=True,
        FDPR_INLINE_EVAL=workers == 1,
        FDPR_FIXED_SUBORDERS=True,
        MSHPRP_FIXED_INPUT=True,
        FDPR_FAST_PACKING_NATIVE=True,
    )
    environment = {**os.environ, **{name: str(int(value)) for name, value in flags.items()}}
    environment["MSHPRP_ORDER_LIMIT"] = "4"
    environment["MSHPRP_COMBO_DIR"] = str(REPO / "build/packing")
    return environment
