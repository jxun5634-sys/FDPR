# FDPR

FDPR 求解带二维装载约束的工业开放车辆路径问题。本仓库提供工业版 FDPR 和论文工业对比实验中的九种适配算法。各方法从同一份预处理后的固定订单输入求解，路径从同一仓库出发，车辆无需返回仓库。每车至多四单，从第二单起每增加一单收取 500 元合并费用。

## 快速入门

在 x86-64 Linux 或 WSL2 的 Ubuntu 22.04 中运行。需要 GCC 11 或更新版本、Python 3.10、Python 开发头文件和 CBC 开发库。WSL 下可将仓库和虚拟环境放在 Linux 文件系统，以加快构建和安装。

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

默认输入是 [8 单合成案例](examples/toy)。用 `--input /path/to/case` 指定已有案例，用 `--seed` 固定随机种子，用 `--workers` 为 FDPR 选择可用 CPU 数。FDPR 默认使用一个 CPU，至多同时运行六个起点。对照算法均使用一个 CPU。为每次运行指定一个新的输出目录。

`RESULT.json` 报告运行结果。找到通过复核的解时，`BEST_CERTIFIED.json` 保存方案和装载核验结果。FDPR 的 `work/` 含多起点输出、初始路径池和后续路径重组记录。若时限内没有可复核的候选解，程序返回非零状态。

## 对照算法

用下表中的名称替换 `run.py` 的第一个参数。表 S3 中的设置保留在源码和运行入口中。

| 算法 | 命令名 | 本仓库采用的版本 |
| --- | --- | --- |
| SA | `sa` | 固定订单、开放路径与原生二维装箱 |
| MS-BR | `ms-br` | 道路距离的二维嵌入用于角度分区，路径费用使用原始矩阵 |
| AMA | `ama` | AMA-Time，按已用预算比例调度，使用原生装箱 |
| HSA | `hsa` | 人工蜂群与免疫搜索，原生条带装箱允许两种朝向 |
| Hybrid PSI | `hybrid-psi` | 工业目标下的连续 Split 和 2-opt |
| HGS-BC | `hgs-bc` | 作者提交 `78340671` 的非欧氏路线分解适配 |
| PyVRP | `pyvrp` | 作者存档提交 `3c4679e3` 的 CVRP 配置适配 |
| ILS-SP | `ils-sp` | R3 循环版，含路径池、集合划分与逐路径 ILP 精修 |
| VNS | `vns` | VNS-MS-Table，城市最近邻首起点、后续随机起点和共享开放路径表 |

## 输入文件

| 文件 | 内容 |
| --- | --- |
| `OrderData_need_3.csv` | 带表头的固定订单表。每行一个订单，ID 唯一，起点统一。保留示例中的列顺序。数量为整数，重量用 kg，装载尺寸用 m，长和宽应为整数厘米。FDPR 的订单 ID 使用 `E` 加数字，末列 `shareable` 填 `1`，并使用 LF 换行。 |
| `distance_need_1.csv` | 带表头的道路距离表。三列依次为起点、终点和距离（km），不同城市的距离须为正，覆盖仓库与全部目的城市。当前工业方法使用对称距离。 |
| 可选的 MDS 距离表 | 用 `--geometry` 指定完整的道路距离表。MS-BR、HGS-BC、PyVRP 可用它构造坐标。对比费用使用案例距离表。 |

固定订单由使用者在搜索前准备。合成案例供构建检查和快速入门。本文工业结果使用正式的固定输入、种子、预算和硬件设置。

## 目录

| 路径 | 内容 |
| --- | --- |
| [`fdpr/`](fdpr/) | 工业版 FDPR 的柔性解码、多起点搜索、装箱核验、路径重构与集合划分 |
| [`external/`](external/) | 九种对照算法及共用验解组件 |
| [`packing/`](packing/) | 按相同输入复用的公共二维组合装箱内核 |
| [`examples/toy/`](examples/toy/) | 合成固定订单及其道路距离表 |
| [`build.py`](build.py)、[`run.py`](run.py) | Linux 构建入口和单例运行入口 |

仓库从源码构建。求解器依赖通过系统包和 Python 虚拟环境安装。编译产物、历史实验分支、原始工单、集群调度文件和运行结果留在仓库外。范围为工业版 FDPR 及九种工业对照算法，经典基准集实验使用独立入口。

## 第三方代码

HGS-BC 和 PyVRP 分别保留作者归档中的许可。[HGS-BC 归档](https://github.com/INFORMSJoC/2022.0048/tree/78340671e48441a8173be6166fc80d7281b44e93) · [PyVRP 归档](https://github.com/INFORMSJoC/2023.0055/tree/3c4679e3471461f8f0d07af741daaeecdd71e578)

公共装箱使用的 RectangleBinPack 代码保留原作者声明。CBC、HiGHS、OR-Tools、NumPy 和 SciPy 按各自许可安装。本仓库供私有研究使用。
