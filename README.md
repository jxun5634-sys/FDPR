# FDPR

FDPR solves the industrial open vehicle routing problem with two-dimensional loading constraints. This repository contains the industrial implementation of FDPR and the nine methods adapted for the paper's industrial comparison.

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

## Industrial cases

The 48 cases in Section 5.2 and Table S1 are in [`data/industrial/`](data/industrial/). Each case directory uses the paper's case label and contains the two CSV inputs described below. [`cases.csv`](data/industrial/cases.csv) gives the order counts, experimental time budgets in seconds, and SHA-256 hashes of both input files.

```bash
python run.py fdpr --input data/industrial/G01-class01 --seconds 30 --output runs/fdpr-g01-class01
```

## Comparison methods

Pass the corresponding command name as the first argument to `run.py`. Section S3 of the supplement documents the industrial adaptations and settings.

| Method | Command | Source directory |
| --- | --- | --- |
| SA | `sa` | [`external/sa/`](external/sa/) |
| MS-BR | `ms-br` | [`external/ms-br/`](external/ms-br/) |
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
| `OrderData_need_3.csv` | CSV with a header and one row per fixed order. Use the column order in the example, unique order IDs, and a common origin. Enter item counts as integers, weights in kilograms, and loading dimensions in meters at whole-centimeter precision. For FDPR, use order IDs such as `E000001`, set the last field `shareable` to `1`, and use LF line endings. |
| `distance_need_1.csv` | CSV with a header and columns for origin, destination, and road distance in kilometers. Supply positive symmetric distances from the depot to each destination and between every pair of distinct destinations. |
| Optional MDS distance matrix | Pass a complete road-distance table via `--geometry` as the input to multidimensional scaling in MS-BR, HGS-BC, and PyVRP. Route costs use the case distance table. |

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

The classical benchmark experiments use a separate entry point. Build artifacts and run outputs are generated locally, and solver dependencies are installed through system packages and the Python environment.

## Third-party code

The HGS-BC and PyVRP sources include their upstream licenses. [HGS-BC archive](https://github.com/INFORMSJoC/2022.0048/tree/78340671e48441a8173be6166fc80d7281b44e93) · [PyVRP archive](https://github.com/INFORMSJoC/2023.0055/tree/3c4679e3471461f8f0d07af741daaeecdd71e578)

The shared packing code includes RectangleBinPack with its original notices. CBC, HiGHS, OR-Tools, NumPy, and SciPy are installed under their respective licenses. This repository is for private research use.
