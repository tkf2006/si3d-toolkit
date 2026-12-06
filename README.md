# SI3D: Spatial Intelligence 3D Geometry Toolkit

多源三维空间几何工具包。发行包名为 `si3d-toolkit`，Python 导入名为 `si3d`，当前版本为 `0.1.0.dev0`。

已实现统一数据对象、Redwood / ETH3D / XYZ-IBD 读取器、深度反投影、刚体变换、ETH3D 激光投影及结果保存。
降采样、去噪、法向估计、几何拟合、配准与 TSDF 融合目前保留接口，尚未实现。

## 仓库结构

```text
SI3D/
├── configs/                   数据集配置与后续任务配置模板
├── data/
│   ├── README.md              数据目录、样本范围与来源说明
│   ├── manifests/             帧/视角清单、元数据及最小样本审查记录
│   ├── raw/                   原始数据位置，仓库仅保留目录占位
│   └── processed/             本地处理数据位置
├── docs/
│   ├── user_guide.md          Python API、调用示例与常见问题
│   ├── implementation_status.md
│   ├── data_log.csv           数据来源与读取核查日志
│   └── audits/                历史读取与几何输出核查记录
├── examples/                  数据对象、读取、反投影、变换与投影示例
├── scripts/                   原始数据审查脚本
├── src/si3d/
│   ├── core/                  统一数据对象、字段校验与异常
│   ├── data/                  数据读取器与输入检查
│   ├── transforms/            深度反投影、刚体变换与图像投影
│   ├── processing/            降采样、去噪与法向估计接口（待实现）
│   ├── geometry/              几何拟合与距离计算接口（待实现）
│   ├── registration/          点云配准接口（待实现）
│   ├── fusion/                TSDF 融合接口（待实现）
│   ├── evaluation/            评估接口与 CSV 记录工具
│   ├── cli.py                 命令行入口
│   ├── config.py              配置加载与输入预检查
│   ├── pipelines.py           已接通的数据处理流程
│   ├── status.py              功能状态记录
│   └── visualization.py       点云、图像与预览保存/显示
├── tests/                     自动化测试
├── outputs/                   结果目录说明；运行产物在本地生成
├── environment.yml            Conda 环境配置
├── pyproject.toml             包信息、依赖与测试配置
└── README.md
```

原始数据、压缩包、生成结果及本地 `reports/` 汇报材料由 `.gitignore` 排除；克隆仓库后需自行准备数据并生成结果。

## 文档入口

| 入口 | 内容 |
|---|---|
| [用户调用指南](docs/user_guide.md) | 安装、数据对象与坐标约定、Python API、调用示例及常见问题 |
| [当前实现状态](docs/implementation_status.md) | 已有能力、验证范围与待实现功能 |
| [数据目录说明](data/README.md) | 本地数据布局、固定样本与标定来源 |
| [数据索引说明](data/manifests/README.md) | 帧/视角清单、元数据和审查记录的用途 |
| [数据日志](docs/data_log.csv) | 数据来源、许可记录与读取核查状态 |
| [读取核查记录](docs/audits/readers_20261125.md) | 三类读取器的历史验收范围 |
| [几何输出核查记录](docs/audits/geometry_20261130.md) | 历史几何结果核查范围 |
| [结果目录说明](outputs/README.md) | 本地生成文件的布局与用途 |

## 安装与数据检查

支持 Python 3.11–3.12，推荐 Python 3.11。以下命令以 PowerShell 为例，均从包含 `pyproject.toml` 的仓库根目录执行。

```powershell
conda env create -f environment.yml
conda activate si3d

python -m si3d --version
python -m si3d status
```

`environment.yml` 会安装工具包及完整运行、开发依赖。已有 Python 环境时，可直接执行：

```powershell
python -m pip install -e ".[full,dev]"
```

仅需核心数组运算可安装 `python -m pip install -e .`；点云保存与可视化示例使用 `full` 依赖，运行测试另需 `dev`。

### 准备本地数据

仓库不附带原始数据，也不在导入或运行时自动下载。按[数据目录说明](data/README.md)放置输入，并核对配置中的 `inputs` 路径。

| 数据集 | 配置 | 默认输入位置 | 已选样本 |
|---|---|---|---|
| Redwood | [redwood.yaml](configs/redwood.yaml) | `data/raw/redwood/SampleRedwoodRGBDImages/` | `00000`–`00004`，5 帧 |
| ETH3D | [eth3d.yaml](configs/eth3d.yaml) | `data/raw/eth3d/pipes/` | pipes 场景的视角 `1`、`2`，以及 clean 扫描 |
| XYZ-IBD | [xyzibd.yaml](configs/xyzibd.yaml) | `data/raw/xyzibd/val/000000/` | Photoneo 的 `000000`–`000002`，3 帧 |

最小样本定义见 [minimal_samples.yaml](data/manifests/minimal_samples.yaml)。配置中的 `project_root` 相对于 YAML 所在目录解析，`inputs` 相对路径再相对于 `project_root` 解析。
其余任务配置为后续开发模板，部分必填输入仍为空，不能据此视为已接通的流程。

准备好数据后检查配置；`inspect` 会实际读取指定样本并打印摘要：

```powershell
python -m si3d check-data --config configs/redwood.yaml
python -m si3d check-data --config configs/eth3d.yaml
python -m si3d check-data --config configs/xyzibd.yaml
python -m si3d inspect --config configs/xyzibd.yaml --frame-id 000000
```

`check-data` 只检查配置的本地路径与必填项，不验证标定或几何计算的正确性。

## 三条数据流程

### Redwood：RGB-D → 彩色点云

```powershell
python examples/rgbd_to_cloud.py --frame-ids 00000 00001 00002 00003 00004
python examples/rgbd_to_cloud.py --frame-id 00000 --show
```

默认保存到 `outputs/redwood/frame_<帧号>/`，包含 `cloud.ply/.npz/.json`、输入预览、三维预览和 `summary.json`。
完整点云保留 RGB；三维 PNG 使用相机 Z 伪彩色，交互窗口显示原 RGB。

### ETH3D：激光扫描 → 相机坐标 → 照片投影

```powershell
foreach ($view in @("1", "2")) {
    python examples/eth3d_transform_chain.py --frame-id $view
    if ($LASTEXITCODE -ne 0) { throw "变换链检查失败" }
    python examples/laser_to_rgb.py --frame-id $view --show
    if ($LASTEXITCODE -ne 0) { throw "投影失败" }
}
```

默认保存到 `outputs/eth3d/view_<ID>/`；变换链与检查样本位于其 `chain/` 子目录。
投影处理完整扫描，生成 `projection.npz`、原图、颜色/深度叠加、掩码、三联图与 `summary.json`。
`chain/camera_sample.ply` 是明确抽样的核对点云，不替代完整扫描。

### XYZ-IBD：Photoneo 深度 → 三维点云

```powershell
python examples/xyzibd_to_cloud.py --frame-ids 000000 000001 000002
python examples/xyzibd_to_cloud.py --frame-id 000000 --show
# 当前 000000 场景、Photoneo 000000 帧的零件区域；其他视角需重选 ROI
python examples/xyzibd_to_cloud.py --frame-id 000000 --roi 480 360 1000 820 --detail --show
```

默认保存到 `outputs/xyzibd/frame_<帧号>/`，文件结构与 Redwood 一致。
逐帧 K、`depth_scale` 和外参由读取器解析；灰度与深度的像素配准未独立验证，因此不按灰度给点云赋色。
`--detail` 额外保存 `point_cloud_detail.png/json`：用局部深度色标及估计法线的明暗显示已有点，空洞保持为空。
`--roi U V WIDTH HEIGHT` 仅裁剪细节图和交互窗口，完整 `cloud.ply/npz` 仍保留全部有效点。
交互窗口默认使用法线明暗、1 像素点径，隐藏远离场景的相机原点坐标轴；可用 `--color-mode depth` 切回深度色彩。
法线估计半径默认为 2.5 mm，只影响明暗，不移动点、不补洞；不表示灰度纹理、实例分割或物理精度验证。

三条线均可通过 `python -m si3d run --config configs/<数据集>.yaml` 处理配置默认帧，其中 `<数据集>` 替换为 `redwood`、`eth3d` 或 `xyzibd`。
批量与 `--show` 使用上述示例；多帧显示时关闭当前窗口再继续。重复运行会替换同目录的同名文件。

## 测试与合成示例

```powershell
python -m pytest -q --junitxml=outputs/checks/tests.xml
python examples/hand_calculations.py
python examples/rigid_transforms.py
```

`tests/` 覆盖统一对象、配置、读取器、反投影、刚体变换、变换链、投影与输出保存；真实样本的处理结果需结合本地数据另行核查。
两份合成示例分别生成手算核对结果与刚体变换演示，保存在 `outputs/checks/` 下。
测试报告在本地生成，不随仓库提交；当前通过数以实际运行结果为准。

## 输出与数值约定

运行后生成的典型目录如下，具体帧号由配置或命令行决定：

```text
outputs/
├── redwood/frame_00000/ ... frame_00004/
├── eth3d/view_1/ ... view_2/
├── xyzibd/frame_000000/ ... frame_000002/
└── checks/                 测试、手算、读取审计和合成变换验证
```

- 点坐标、平移和深度输出使用米；原始深度编码保留在 NPZ，通过显式尺度换算。
- 相机坐标 X 右、Y 下、Z 前；左上像素中心为 `(0, 0)`，像素 `(u, v)` 对应数组 `image[v, u]`。
- 刚体变换采用 `p_target = R @ p_source + t`，明确记录源与目标，不用单位矩阵填补未知位姿。
- 点云 PNG 默认显示抽样的 10 万点，完整 PLY/NPZ 不因此删点。颜色范围裁剪只影响显示。
- 像素恢复误差验证计算一致性，不代表传感器测量精度；离散点 z-buffer 不保证连续表面遮挡。
- 独立参数对照可存入各数据集的 `cases/`，使用独立输出目录保留不同运行结果。

更多接口参数与调用方式见[用户调用指南](docs/user_guide.md)，输出文件的用途见[结果目录说明](outputs/README.md)。
