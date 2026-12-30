# FDPR

This repository contains FDPR, eight comparison heuristics, and [48 industrial cases](data/industrial/) for open vehicle routing with two-dimensional loading constraints.

The nine solvers are `fdpr`, `sa`, `ms-br`, `ils-br`, `ama`, `hybrid-psi`, `hgs-bc`, `ils-sp`, and `vns`. They use the same fixed orders, vehicle fleet, and [packing procedure](packing/full64/full64.cpp). Only FDPR builds an exact open-path table. Each comparison method determines its own visit order.

## Build

Use x86-64 Linux, including Ubuntu 22.04 under WSL2, with GCC 11 or newer, Python 3.10, and CBC. From the repository root, run

```bash
sudo apt-get update
sudo apt-get install -y build-essential python3-dev python3-venv coinor-libcbc-dev
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python build.py
```

## Run one case

```bash
python run.py fdpr --input data/industrial/G01-class01 --seconds 30 --seed 2026092101 --output runs/fdpr
python run.py ms-br --input data/industrial/G01-class01 --seconds 5 --seed 2026092101 --output runs/ms-br
```

The default case is `G01-class01`. Use a new output directory for each run. `RESULT.json` reports the run status and cost in CNY. `BEST_CERTIFIED.json` contains the verified routes and packing layouts.

For the supplementary ILS-BR experiment with its original packing procedure, run `python build.py ils-br-original` and add `--original-packing` to the `python run.py ils-br` command.

## Check and run the industrial cases

[The case list](data/industrial/cases.csv) gives the number of fixed orders, time limit in seconds, and checksums for each case. Each case contains `OrderData_need_3.csv` and `distance_need_1.csv`.

Check the input files and run one short trial per solver.

```bash
python run_industrial.py --check --output runs/check
```

Run all 48 cases with nine solvers and ten seeds per case and solver (4,320 trials).

```bash
python run_industrial.py --jobs 1 --output runs/industrial
```

Each trial uses one physical core. `runs.csv` records individual trials. `summary.csv` reports the best cost, mean cost, and sample standard deviation for each case and solver.

## Third-party code

[HGS-BC source](https://github.com/INFORMSJoC/2022.0048/tree/78340671e48441a8173be6166fc80d7281b44e93) · [HGS-BC license](external/hgs-bc/vendor/santini-paper/LICENSE) · [RectangleBinPack notices](packing/fast_constructive_20260914/vendor/RectangleBinPack/Readme.txt)
