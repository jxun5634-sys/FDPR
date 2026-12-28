# FDPR

FDPR solves the industrial open vehicle routing problem with two-dimensional loading constraints. This repository contains the industrial implementation of FDPR and the industrial comparison methods.

Each method receives the same preprocessed fixed orders. Routes start at one depot and end at the last delivery. Each vehicle can carry up to four orders. The consolidation charge is CNY 500 for each order beyond the first on a route.

## Quick start

Use x86-64 Linux or Ubuntu 22.04 under WSL2. The build requires GCC 11 or newer, Python 3.10 with development headers, and the CBC development library. On WSL2, placing the checkout and virtual environment in the Linux filesystem speeds up installation and compilation.

```bash
sudo apt-get update
sudo apt-get install -y build-essential python3-dev python3-venv coinor-libcbc-dev

git clone https://github.com/jxun5634-sys/FDPR.git
cd FDPR

python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python build.py

python run.py fdpr --seconds 30 --output runs/fdpr-toy
python run.py ms-br --seconds 5 --output runs/ms-br-toy
```

The default input is an [eight-order synthetic case](examples/toy). Use `--input /path/to/case` to select another case and `--seed` to set the random seed. FDPR uses one CPU by default. Set `--workers` to allocate more CPUs, with up to six concurrent starts. Each comparison method uses one CPU. Give each run a new output directory.

`RESULT.json` reports the run status. When a solution passes verification, `BEST_CERTIFIED.json` records the solution and its packing certificate. For FDPR, `work/` contains the multistart results, the initial route pool, and the route-pool recourse records. The command exits with a nonzero status if no candidate from within the run budget passes verification.

## Common packing procedure

FDPR and the comparison methods share the [full64 kernel](packing/full64/full64.cpp) and [plan 9003](packing/full64/frozen_plan.h). Rebuild with `python build.py all` after updating. The runner checks the native packing interface before starting a trial and records `full64_9003` in `RUN.json` and `RESULT.json`. Keep results obtained with the previous budget54 procedure separate. The optional ILS-BR `--original-packing` experiment still uses TP and BF.

The kernel accepts up to 256 rectangles and 64 distinct dimension pairs after rotation normalization. Dimensions are integer centimeters in 1–4096. The schedule tries construction groups G3 and G4, four auxiliary constructions, groups G0 through G2, and five repair steps. It skips absent seed types and redundant square rotations and stops at the first complete layout. A failed search gives no proof of infeasibility.

## Industrial cases

The 48 cases in Section 5.2 and Table S3 are in [`data/industrial/`](data/industrial/). Each case directory uses the paper's case label and contains the two CSV inputs described below. [`cases.csv`](data/industrial/cases.csv) gives the order counts, experimental time budgets in seconds, and SHA-256 hashes of both input files.

```bash
python run.py fdpr --input data/industrial/G01-class01 --seconds 30 --output runs/fdpr-g01-class01
```

## Five-method industrial experiment

Only FDPR builds an exact open-path table at the start of each timed trial. The builder enumerates all visit permutations of each set of one to four distinct destinations from the depot, without a return leg. It stores the shortest FP64 distance and the first minimizing sequence in lexicographic city order. At a shared destination, delivery follows input-row order. The workers, trace decoder, route-pool solver and recourse evaluator share this read-only table. Selected FDPR routes are checked by independent enumeration.

The four comparisons use their own visit orders for search, reporting and verification. AMA prices consecutive segments of its permutation. SA prices its current route sequence. MS-BR evaluates the endpoint order of a savings merge and applies its existing local permutation search and cache to constructed routes. ILS-BR prices the actual endpoint order at each merge and optimizes the order within each constructed route before comparing solutions. The [AMA, SA and MS-BR solver sources](https://github.com/jxun5634-sys/FDPR/tree/0e4e3d37572865bd45175f801e8cd86fd832cd34/external) are unchanged from the shared-loading release. The intervening all-method table experiment at `cd8c170` is excluded from the comparison results.

All five methods use the same fixed orders, fleet, loading routine, open-trip charges, four-order limit and 500 CNY charge for each additional order. The loading routine allows quarter turns, and the verifier checks placements in centimeters. A heuristic packing failure leaves feasibility unresolved. The verifier replays each submitted visit sequence and packing without reordering the comparison routes.

These are industrial adaptations. The earlier FDPR implementation used nearest-neighbor travel costs. Results produced with it belong to a separate protocol. See [the preceding release](https://github.com/jxun5634-sys/FDPR/tree/0e4e3d37572865bd45175f801e8cd86fd832cd34) for that code or [the historical comparison code](https://github.com/jxun5634-sys/FDPR/tree/c954bff6ab35dedfc3e51bfeda3f26db5be90594) for the older method-specific packing routines.

For a five-method build, input validation, independent distance checks and a full run on up to 16 physical cores, use fresh output directories.

~~~bash
python build.py main5
python verify_open_paths.py > open_paths.jsonl
python run_industrial.py --check --output runs/acceptance
python run_industrial.py --jobs 16 --output runs/main5
~~~

The batch verifies the 96 CSV checksums, capacities, distances and individual loads. Each solver first runs a separate check on G01-class01 with seed 314159. Formal runs use seeds 2026092101 through 2026092110 for every method and case, giving 2,400 trials. Each trial uses one physical core and the case time limit in data/industrial/cases.csv. FDPR's clock excludes explicit verification intervals. Final geometry and cost checks run outside search time for every method. The per-run record identifies the routing rule. Only FDPR has a table hash and build time. These fields are empty for all four comparisons. Summary statistics require ten verified seeds.

### ILS-BR

The [ILS-BR implementation](external/ils-br/ils_br.cpp) follows Figures 3 and 4 of [Dominguez et al. (2016)](https://doi.org/10.1057/jors.2015.48). A savings construction starts from the smallest feasible singleton vehicles. A geometric rank with probability 0.30 selects edges without replacement, redrawing ranks beyond the remaining list. An endpoint merge must reduce the complete cost and pass packing. An improving reconstruction replaces the base and sets credit to its gain. A smaller strict deterioration can spend that credit once. The best feasible solution is retained independently.

The paper calls for randomly selected adjacent routes. This implementation orders route centroids by angle around the customer centroid on the same metric MDS map as MS-BR. It samples a uniform start and a uniform block size from two through the route count minus one. Two routes are extracted together when only two remain. MDS only defines adjacency. Road distances determine costs.

The initial solution and reconstructed routes both pass through a per-trial route cache. We implement the order improvement in Figure 3's `applyCache` step using full permutation search, our choice for the `improveNodesOrder` operation in [Juan et al. (2011), Figure 7](https://doi.org/10.1057/jors.2010.29). The papers do not specify an enumeration algorithm. For a packed vehicle we examine at most 4! orders, keep deliveries to each destination consecutive and minimize the open trip from the depot. Ties preserve the incoming order when it is legal and optimal. A cached optimum for the same set of fixed orders can replace a more expensive sequence or one that revisits a destination. This step preserves the vehicle, load and order count. It runs inside the search budget, with no advance table construction. The verifier independently enumerates the distinct destinations of each submitted route after the run.

The main comparison uses the common non-sequential FDPR loading procedure. It caches successful layouts by vehicle and order set.

#### Supplementary experiment with ILS-BR loading

```bash
python build.py ils-br-original
python run.py ils-br --original-packing --input data/industrial/G01-class01 --seconds 30 --seed 2026092101 --output runs/ils-br-original-01
```

This opt-in executable implements the loading procedure in Figure 5 of Dominguez et al. (2016). It checks floor area and looks up successful loads by incoming customer sequence and vehicle type. On a miss, it tries biased-randomized Touching Perimeter (TP) first and calls biased-randomized Best Fit (BF) only if TP fails. Each heuristic call draws a new geometric parameter beta in (0.06, 0.24) and makes at most twice as many attempts as there are items. A failed search remains unresolved. The verifier checks the coordinates produced by the search directly.

This is a reimplementation for unrestricted industrial loading with 90-degree rotation. We draw beta uniformly using a separate stream derived from the trial seed. We sample geometric ranks without replacement within each construction, redrawing out-of-range ranks. TP ranks items by decreasing area and maximizes contact among stable bottom-left placements. Ties favor lower y, lower x, then the input orientation. BF ranks items by fitting width and places the selected item at the left edge of the lowest available gap. These placement and tie-breaking choices specify implementation details left open by the paper. The fixed orders, costs, time limit and route search are the same as in the main ILS-BR comparison.

## Comparison methods

Pass the corresponding command name as the first argument to `run.py`. The five-method batch excludes HSA and PyVRP. Other methods remain available as individual commands.

| Method | Command | Source directory |
| --- | --- | --- |
| SA | `sa` | [`external/sa/`](external/sa/) |
| MS-BR | `ms-br` | [`external/ms-br/`](external/ms-br/) |
| ILS-BR | `ils-br` | [`external/ils-br/`](external/ils-br/) |
| AMA | `ama` | [`external/ama/`](external/ama/) |
| HSA | `hsa` | [`external/hsa/`](external/hsa/) |
| Hybrid PSI | `hybrid-psi` | [`external/hybrid-psi/`](external/hybrid-psi/) |
| HGS-BC | `hgs-bc` | [`external/hgs-bc/`](external/hgs-bc/) |
| PyVRP | `pyvrp` | [`external/pyvrp/`](external/pyvrp/) |
| ILS-SP | `ils-sp` | [`external/ils-sp/`](external/ils-sp/) |
| VNS | `vns` | [`external/vns/`](external/vns/) |

## Input files

| File | Format |
| --- | --- |
| `OrderData_need_3.csv` | CSV with a header and one row per fixed order. Use the column order in the example, unique order IDs, and a common origin. Enter item counts as integers, weights in kilograms, and loading dimensions in meters at whole-centimeter precision. For FDPR, SA, HSA, MS-BR, ILS-BR and AMA, use order IDs such as `E000001`, set the last field `shareable` to `1`, and use LF line endings. |
| `distance_need_1.csv` | CSV with a header and columns for origin, destination, and road distance in kilometers. Supply positive symmetric distances from the depot to each destination and between every pair of distinct destinations. |
| Optional MDS distance matrix | Pass a complete road-distance table via `--geometry` as the input to multidimensional scaling in MS-BR, ILS-BR, HGS-BC, and PyVRP. Route costs use the case distance table. |

Prepare the fixed orders before running a solver. The example is for building and testing the software. The paper's industrial results use the experimental inputs, seeds, time budgets, and hardware specified in the manuscript.

## Repository layout

| Path | Contents |
| --- | --- |
| [`fdpr/`](fdpr/) | Flexible decoding, multistart search, packing certification, route-pool recourse, and set partitioning |
| [`external/`](external/) | Nine adapted methods and shared solution verification |
| [`packing/`](packing/) | Shared two-dimensional packing routines |
| [`data/industrial/`](data/industrial/) | The 48 industrial cases used in the paper |
| [`examples/toy/`](examples/toy/) | Synthetic fixed orders and road distances |
| [`build.py`](build.py), [`run.py`](run.py) | Linux build and single-case run entry points |
| [`run_industrial.py`](run_industrial.py) | Fixed-order checks and five-method batch runner |

The classical benchmark experiments use a separate entry point. Build artifacts and run outputs are generated locally, and solver dependencies are installed through system packages and the Python environment.

## Third-party code

The HGS-BC and PyVRP sources include their upstream licenses. [HGS-BC archive](https://github.com/INFORMSJoC/2022.0048/tree/78340671e48441a8173be6166fc80d7281b44e93) · [PyVRP archive](https://github.com/INFORMSJoC/2023.0055/tree/3c4679e3471461f8f0d07af741daaeecdd71e578)

The shared packing code includes RectangleBinPack with its original notices. CBC, HiGHS, OR-Tools, NumPy, and SciPy are installed under their respective licenses.
