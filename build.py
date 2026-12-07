"""Build the FDPR and comparison executables on Linux."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sysconfig
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parent
EXTERNAL = ROOT / "external"
PACKING = ROOT / "packing"
NATIVE = ROOT / "fdpr" / "native"
BUILD = ROOT / "build"
CXX = os.environ.get("CXX", "g++")


def compile_target(output, sources, flags=(), libraries=()):
    output.parent.mkdir(parents=True, exist_ok=True)
    print(f"Building {output.relative_to(ROOT)}", flush=True)
    with TemporaryDirectory(prefix=".compile-", dir=output.parent) as scratch:
        temporary = Path(scratch) / output.name
        subprocess.run(
            [CXX, *flags, *map(str, sources), *libraries, "-o", str(temporary)],
            check=True,
        )
        temporary.replace(output)


def build_packing():
    flags = ["-std=c++20", "-O3", "-ffp-contract=off", "-shared", "-fPIC", "-DNDEBUG", "-D__declspec(x)="]
    rect = PACKING / "fast_constructive_20260914/vendor/RectangleBinPack"
    jobs = [
        ("need1_tail_20260915/sweep.so", ["need1_tail_20260915/sweep.cpp"]),
        ("native_goal_20260915/shared_only_adapt.so", ["native_goal_20260915/shared_only_adapt.cpp"]),
        ("need1_audit_20260915/need1_maxrects.so", [
            "need1_audit_20260915/maxrects_family_bridge.cpp",
            "native_goal_20260915/workspace_MaxRects.cpp",
            str(rect.relative_to(PACKING) / "Rect.cpp"),
        ]),
    ]
    for library, sources in jobs:
        compile_target(BUILD / "packing" / library, [PACKING / s for s in sources], flags)


def build_external():
    base = ["-O2", "-DNDEBUG", "-pthread"]
    shared = [*base, "-I" + str(EXTERNAL / "common"), "-include", str(EXTERNAL / "common/eq_runtime.hpp")]
    for name, source in (
        ("sa", "sa/sa_cds_2022_timed.cpp"),
        ("ms-br", "ms-br/ms_br.cpp"),
        ("hybrid-psi", "hybrid-psi/hybrid_psi.cpp"),
        ("hsa", "hsa/hsa_zhang_2018.cpp"),
    ):
        compile_target(BUILD / name, [EXTERNAL / source], ["-std=c++20", *(base if name in {"sa", "hsa"} else shared)], ["-ldl"])
    for name, entry, vendor_path, options in (
        ("hgs-bc", "santini_main.cpp", "santini-paper/src", ["-std=c++17", "-DBATCH_MODE"]),
        ("pyvrp", "wouda_main.cpp", "pyvrp-paper/cpp", ["-std=c++20", "-DPYVRP_DOUBLE_PRECISION", "-DPYVRP_NO_TIME_WINDOWS"]),
    ):
        modern = EXTERNAL / name
        vendor = modern / "vendor" / vendor_path
        compile_target(
            BUILD / name, [modern / "src" / entry, *sorted(vendor.rglob("*.cpp"))],
            [*shared, *options, "-I" + str(vendor)], ["-ldl"],
        )
    for name, entry in (
        ("ama", "ama_budget.cpp"),
        ("ils-sp", "modern/src/ils_cycle_main.cpp"),
        ("vns", "modern/src/vns_multistart_main.cpp"),
    ):
        source = EXTERNAL / name
        flags = ["-std=c++17", "-O3", "-ffp-contract=off", "-include", str(source / "eq_runtime.hpp")]
        flags.extend("-I" + str(p) for p in (source, source / "modern/include", source / "packing"))
        compile_target(
            BUILD / name, [source / entry], flags,
            ["-lCbcSolver", "-ldl"] if name == "ils-sp" else ["-ldl"],
        )


def build_trace():
    source = NATIVE / "own/official/build_decoder"
    names = ("poc_eval_bridge_pruned.cpp", "problems_pruned.cpp", "car.cpp", "matrix.cpp", "OrderData.cpp", "PackingStrategy.cpp")
    flags = ["-std=c++20", "-O2", "-DNDEBUG", "-fPIC", "-shared", "-msse4.1", "-D__declspec(x)=", "-DFINAL_SKYLINE_DOWNSIZE"]
    with TemporaryDirectory(prefix="fdpr-trace-") as scratch:
        tree = Path(scratch)
        for original in (*source.iterdir(), *(NATIVE / "trace").iterdir()):
            shutil.copyfile(original, tree / original.name)
        compile_target(
            NATIVE / "bin/decoder_trace.so", [*(tree / name for name in names), NATIVE / "integration/probe.cpp"],
            [*flags, "-I" + str(tree), "-I" + str(NATIVE / "integration")], ["-ldl"],
        )


def build_fdpr():
    flags = [
        "-std=c++20", "-O3", "-flto", "-fno-semantic-interposition",
        "-ffp-contract=off", "-DNDEBUG", "-fPIC", "-shared", "-msse4.1", "-D__declspec(x)=",
    ]
    integration = NATIVE / "integration"
    for binary, bridge, problems, folder in (
        ("decoder_fast.so", "poc_eval_bridge_pruned.cpp", "problems_pruned.cpp", "build_decoder"),
        ("routeeval.so", "route_eval_bridge.cpp", "problems.cpp", "build_routeeval"),
    ):
        source = NATIVE / "own/official" / folder
        sources = [source / n for n in (bridge, problems, "car.cpp", "matrix.cpp", "OrderData.cpp", "PackingStrategy.cpp")]
        extra = ["-DFINAL_SKYLINE_DOWNSIZE"] if folder == "build_decoder" else []
        compile_target(
            NATIVE / "bin" / binary, [*sources, integration / "probe.cpp"],
            [*flags, *extra, "-I" + str(source), "-I" + str(integration)], ["-ldl"],
        )
    build_trace()
    compile_target(
        NATIVE / "own/poc_parallel_eval/_fdpr_native_swaps.so",
        [integration / "native_swaps.cpp"],
        ["-O3", "-fPIC", "-shared", "-I" + sysconfig.get_paths()["include"]],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", choices=("all", "fdpr", "external"), nargs="?", default="all")
    target = parser.parse_args().target
    build_packing()
    if target in {"all", "external"}:
        build_external()
    if target in {"all", "fdpr"}:
        build_fdpr()


if __name__ == "__main__":
    main()
