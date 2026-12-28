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


def build_comparisons(target):
    """Build the industrial comparisons using the FDPR packing interface."""
    methods = [
        ("sa", "sa/sa_cds_2022_timed.cpp"),
        ("hsa", "hsa/hsa_zhang_2018.cpp"),
        ("ms-br", "ms-br/ms_br.cpp"),
        ("ama", "ama/ama_budget.cpp"),
    ]
    if target == "main5":
        methods = [method for method in methods if method[0] != "hsa"]
    if target != "four":
        methods.append(("ils-br", "ils-br/ils_br.cpp"))
    for name, source in methods:
        flags = ["-std=c++20", "-O3" if name == "ama" else "-O2", "-ffp-contract=off",
                 "-pthread", "-DFDPR_FOUR_METHODS", "-include", str(EXTERNAL / "common/combo_items.hpp")]
        if name in {"ama", "ms-br", "ils-br"}:
            headers = "ama" if name == "ama" else "common"
            flags.extend(["-include", str(EXTERNAL / headers / "eq_runtime.hpp")])
        if name != "ama":
            flags.append("-DNDEBUG")
        compile_target(BUILD / name, [EXTERNAL / source], flags, ["-ldl"])


def build_external():
    base = ["-O2", "-DNDEBUG", "-pthread"]
    shared = [*base, "-I" + str(EXTERNAL / "common"), "-include", str(EXTERNAL / "common/eq_runtime.hpp")]
    compile_target(BUILD / "hybrid-psi", [EXTERNAL / "hybrid-psi/hybrid_psi.cpp"],
                   ["-std=c++20", *shared], ["-ldl"])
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


def build_fdpr(decoder_only=False):
    flags = [
        "-std=c++20", "-O3", "-flto", "-fno-semantic-interposition",
        "-ffp-contract=off", "-DNDEBUG", "-fPIC", "-shared", "-msse4.1", "-D__declspec(x)=",
    ]
    if decoder_only:
        flags.remove("-flto")
    integration = NATIVE / "integration"
    for binary, bridge, problems, folder in (
        ("decoder_fast.so", "poc_eval_bridge_pruned.cpp", "problems_pruned.cpp", "build_decoder"),
        ("routeeval.so", "route_eval_bridge.cpp", "problems.cpp", "build_routeeval"),
    ):
        source = NATIVE / "own/official" / folder
        sources = [source / n for n in (bridge, problems, "car.cpp", "matrix.cpp", "OrderData.cpp", "PackingStrategy.cpp")]
        if folder == "build_decoder":
            sources.append(integration / "build_open_paths.cpp")
        extra = ["-DFINAL_SKYLINE_DOWNSIZE"] if folder == "build_decoder" else []
        compile_target(
            NATIVE / "bin" / binary, [*sources, integration / "probe.cpp"],
            [*flags, *extra, "-I" + str(source), "-I" + str(integration)], ["-ldl"],
        )
        if decoder_only:
            return
    build_trace()
    compile_target(
        NATIVE / "own/poc_parallel_eval/_fdpr_native_swaps.so",
        [integration / "native_swaps.cpp"],
        ["-O3", "-fPIC", "-shared", "-I" + sysconfig.get_paths()["include"]],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", choices=("all", "fdpr", "external", "four", "main5", "ils-br-original"), nargs="?", default="all")
    target = parser.parse_args().target
    if target == "ils-br-original":
        flags = ["-std=c++20", "-O2", "-ffp-contract=off", "-pthread", "-DILS_BR_ORIGINAL",
                 "-include", str(EXTERNAL / "common/eq_runtime.hpp"), "-DNDEBUG"]
        compile_target(BUILD / target, [EXTERNAL / "ils-br/ils_br.cpp"], flags)
        return
    build_packing()
    if target in {"all", "external", "four", "main5"}:
        build_comparisons(target)
    if target in {"all", "external"}:
        build_external()
    build_fdpr(decoder_only=target in {"external", "four"})


if __name__ == "__main__":
    main()
