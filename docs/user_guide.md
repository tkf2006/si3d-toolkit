# SI3D Toolkit 用户调用指南

适用版本：`0.1.0.dev0`。本文面向在自己 Python 脚本中调用 SI3D 的使用者，涵盖数据接入、点云生成、坐标变换、图像投影及结果保存。

发行包名是 **`si3d-toolkit`**，Python 导入名是 **`si3d`**。`examples/` 提供参考脚本；实际功能从 `si3d` 的各模块导入。

## 目录

- [1. 安装与导入](#1-安装与导入)
- [2. 调用方式与数据约定](#2-调用方式与数据约定)
- [3. 快速开始：读取并生成点云](#3-快速开始读取并生成点云)
- [4. 接入自己的数据](#4-接入自己的数据)
- [5. 坐标变换、逆变换与变换链](#5-坐标变换逆变换与变换链)
- [6. 点云投影到图像](#6-点云投影到图像)
- [7. 保存、回读与显示](#7-保存回读与显示)
- [8. 接口速查与功能状态](#8-接口速查与功能状态)
- [9. 命令行与常见问题](#9-命令行与常见问题)

## 1. 安装与导入

支持 Python 3.11–3.12，推荐使用项目基线 Python 3.11。以下以 Windows / PowerShell 为例，将源码路径替换为自己的位置。

```powershell
# 已有 si3d 环境时，跳过创建步骤。
conda create -n si3d python=3.11 pip
conda activate si3d
Set-Location 'D:\path\to\SI3D'
python -m pip install -e ".[full]"

python -c "import si3d; print(si3d.__version__); print(si3d.__file__)"
python -m si3d status
```

`-e` 将当前源码安装到所选 Python 环境，之后可从其他目录导入；源码目录需要保留。`full` 包含 Open3D、Matplotlib 等保存与可视化依赖；仅使用核心数组运算时可安装 `python -m pip install -e .`。参与开发及运行测试时安装 `".[full,dev]"`。也可使用 [environment.yml](../environment.yml) 创建配套环境，详见[环境说明](01_environment.md)。

创建环境与安装工具包是两个步骤。VS Code、终端或 Notebook 需要选择安装了 SI3D 的同一个解释器。导入工具包不会下载数据、执行计算或打开窗口。

## 2. 调用方式与数据约定

典型调用流程为：

```text
文件读取 / 用户已有数组
        ↓
SpatialData
        ↓
反投影、坐标变换、图像投影等接口
        ↓
返回对象 / NumPy 数组 → 用户自己的计算或文件输出
```

- **逐步调用**：使用 `si3d.data`、`si3d.transforms` 等接口，自行控制处理顺序，适合嵌入已有程序。
- **完整流程调用**：使用 `si3d.pipelines`，一次完成读取、计算、检查和文件保存，适合快速生成结果。

主要数据对象：

| 对象 / 字段 | 使用要求 |
|---|---|
| `SpatialData` | 统一输入对象，至少提供 `points` 或 `depth` |
| `points` | `(N, 3)` 数值数组，点坐标单位为米 |
| `point_colors` | 可选的 `(N, 3)` 浮点 RGB 数组，范围为 `[0, 1]` |
| `depth` | `(H, W)` 原始深度数组；另提供 `depth_to_m` 和 `depth_semantics` |
| `CameraIntrinsics` | 图像尺寸、`3×3` 内参矩阵、相机模型及标定来源 |
| `RigidTransform` | `4×4` 刚体矩阵、源/目标坐标系、米制单位及变换来源 |
| `ProjectionResult` | 投影后的深度、有效掩码、输入点行号及相机坐标系 |

点坐标与变换平移统一使用米；原始深度通过 `Z_m = depth * depth_to_m` 换算。相机坐标采用 X 右、Y 下、Z 前；像素 `(u, v)` 对应数组 `image[v, u]`，左上像素中心为 `(0, 0)`。

内参必须对应当前图像的尺寸和像素原点。当前几何接口支持无畸变、零 skew 的 `PINHOLE` 模型及相机 Z 深度；`range` 深度尚不支持。缺失标定保留为未知，不能用单位矩阵代替。完整协议以[统一对象、坐标与单位约定](03_schema_coordinates.md)为准。

## 3. 快速开始：读取并生成点云

下面使用已准备的 Redwood 数据。将代码保存为自己的 `my_analysis.py`，修改 `project`，然后在已激活的环境中运行 `python my_analysis.py`；脚本可放在项目以外。

```python
from pathlib import Path

from si3d.config import load_config
from si3d.data import load_spatial_data
from si3d.transforms import backproject_rgbd
from si3d.visualization import save_point_cloud

project = Path(r"D:\path\to\SI3D")  # 改为包含 pyproject.toml 的源码目录
output = Path(__file__).resolve().parent / "outputs" / "si3d_quickstart"

config = load_config(project / "configs" / "redwood.yaml")
frame = load_spatial_data(config, frame_id="00000")
cloud = backproject_rgbd(frame, max_depth_m=3.0)

print(cloud.points.shape)       # (N, 3)，完整有效点
print(cloud.coordinate_frame)
print(cloud.unit)               # m
save_point_cloud(cloud, output / "cloud.ply")
```

`backproject_rgbd` 返回新的 `SpatialData`，不改写输入帧；默认剔除非有限、非正、掩码无效及来源声明的无效深度。`max_depth_m` 是包含边界的深度上限；省略时不设置额外上限。没有有效深度时，底层接口返回空点云，保存或显示前应检查 `len(cloud.points)`。

工具包不附带自动下载操作。真实数据需要按[数据准备说明](02_datasets.md)放置，并在配置中声明路径：

| 数据 | 配置 | `frame_id` 示例 | 读取结果 |
|---|---|---|---|
| Redwood | `configs/redwood.yaml` | `"00000"` | RGB、深度、内参等 |
| XYZ-IBD Photoneo | `configs/xyzibd.yaml` | `"000000"` | 灰度、深度、逐帧标定等 |
| ETH3D | `configs/eth3d.yaml` | `"1"` | 完整扫描、对应照片、内参和变换链 |

`project_root` 相对于 YAML 文件所在目录解析；`inputs` 中的相对路径相对于该 `project_root` 解析。配置文件本身使用绝对路径，可避免脚本工作目录变化的影响。不同数据集的帧号长度不同，应保留字符串形式。

Redwood 与 XYZ-IBD 可复用同一个反投影接口；ETH3D 的输入已经是点云。XYZ-IBD 的灰度与深度像素配准未独立验证，当前流程不按灰度给点云赋色。

若希望一次生成全部文件，下面的代码续用本节的 `project` 和 `output`：

```python
from si3d.pipelines import run_depth_to_cloud

job = run_depth_to_cloud(
    load_config(project / "configs" / "xyzibd.yaml"),
    frame_id="000000",
    output_dir=output / "xyzibd",
)
xyz_cloud = job["cloud"]
print(job["output_dir"])  # 末级目录为 frame_000000
```

`run_depth_to_cloud` 返回 `cloud`、`summary`、`output_dir`，并保存完整点云、输入/点云预览和检查摘要。批量处理时循环传入帧号；不需保留全部点云时，每轮及时释放返回对象。

## 4. 接入自己的数据

现有数据集之外的输入，可以先由用户自己的读取代码获取 NumPy 数组，再构建 `SpatialData`。这条路径不需要编写数据集 YAML，也不依赖 `examples/`。传感器实时采集仍由相应 SDK 或用户程序负责。

### 4.1 已有点云数组

下面用少量示意点演示接入；实际使用时替换 `points_mm` 及来源信息。声明 `unit="m"` 不会自动缩放数值，需要先完成换算。

```python
import numpy as np
from si3d import DataSource, SpatialData

points_mm = np.array([[0, 0, 1000], [100, 0, 1000], [0, 100, 1200]],
                     dtype=np.float64)
user_cloud = SpatialData(
    source=DataSource(dataset="user_data", sensor="my_sensor"),
    coordinate_frame="sensor_0",
    unit="m",
    points=points_mm * 0.001,
    metadata={
        "original_length_unit": "mm",
        "original_to_m": 0.001,
        "unit_conversion_source": "Input XYZ is expressed in millimetres.",
    },
)
```

已有 PLY/PCD 文件可用用户自己的读取程序或 Open3D 获取 XYZ/RGB，再按上述方式封装。当前 `si3d.data.api.load_point_cloud` 仍为占位接口。若附带颜色，需与点逐行对应，并将 `uint8` RGB 转为浮点 `[0, 1]`。

### 4.2 已有深度图与内参

以下为可独立运行的合成示例，不代表真实相机标定；实际使用时替换深度、内参、尺度和来源。深度值 1000 对应 1 m，0 为无效值。

```python
import numpy as np
from si3d import CameraIntrinsics, DataSource, SpatialData
from si3d.transforms import backproject_rgbd

depth_raw = np.array([[1000, 0, 1500], [2000, 1000, 1000]],
                     dtype=np.uint16)
camera = CameraIntrinsics(
    width=3,
    height=2,
    matrix=np.array([[500, 0, 1], [0, 500, 0.5], [0, 0, 1]],
                    dtype=np.float64),
    model="PINHOLE",
    source="Synthetic calibration for API demonstration",
)
depth_frame = SpatialData(
    source=DataSource(dataset="synthetic", frame_id="0"),
    coordinate_frame="demo_camera",
    unit="m",
    depth=depth_raw,
    depth_to_m=0.001,
    depth_semantics="z",
    intrinsics=camera,
    metadata={"depth_invalid_values": [0]},
)
depth_cloud = backproject_rgbd(depth_frame)
print(depth_cloud.points.shape)  # (5, 3)
```

生成彩色点云时，额外提供 `color_image`（`uint8`、`H×W×3`、RGB 顺序）和已核实的 `rgb_depth_registered=True`。图像同尺寸不等于已配准；未核实配准时，先只提供深度生成几何点云。OpenCV 读取的 BGR 图像需先转为 RGB。

反投影后可通过 `depth_cloud.metadata["pixel_uv"]` 查询每个点的来源像素，通过 `metadata["pixel_to_point"]` 查询像素对应的点行号；无效像素对应 `-1`。

## 5. 坐标变换、逆变换与变换链

下例续用 4.1 节的 `user_cloud`。矩阵明确表示 `sensor_0 → demo_target`，示意平移 0.1 m；实际使用时换成相应标定矩阵。

```python
import numpy as np
from si3d import RigidTransform
from si3d.transforms import transform_point_cloud

matrix = np.eye(4)
matrix[0, 3] = 0.1
transform = RigidTransform(
    matrix=matrix,
    source_frame=user_cloud.coordinate_frame,
    target_frame="demo_target",
    unit="m",
    provenance="Synthetic translation: +0.1 m along target X",
)
moved = transform_point_cloud(user_cloud, transform)
print(moved.coordinate_frame)  # demo_target
```

数学约定为 `p_target = R @ p_source + t`；数组按行存点，批量计算等价于 `points @ R.T + t`。函数返回新对象，保留点的顺序和属性，法向只旋转。

对含深度的点云执行坐标变换后，返回对象只保留点几何，`depth` 等字段置为 `None`；原始深度仍在输入对象中。所附原图和内参仍属于原相机，不会因点云换坐标而成为目标相机图像。

下面继续演示逆变换和第二段平移：

```python
from si3d.transforms import (
    compose_transform_chain, invert_transform, transform_points,
)

inverse = invert_transform(transform)
recovered = transform_point_cloud(moved, inverse)
np.testing.assert_allclose(recovered.points, user_cloud.points, atol=1e-12)

matrix2 = np.eye(4)
matrix2[1, 3] = 0.2
second = RigidTransform(
    matrix2, "demo_target", "demo_world", "m",
    "Synthetic translation: +0.2 m along target Y",
)
combined = compose_transform_chain([transform, second])
in_world = transform_point_cloud(user_cloud, combined)

# 只需要变换单点或数组时，无需构建新的 SpatialData。
point = transform_points(
    [0.0, 0.0, 1.0], transform, source_frame="sensor_0", unit="m",
)
```

变换链按列表顺序执行，组合矩阵为 `T_last @ ... @ T_first`；上一段的目标坐标系必须等于下一段的源坐标系。两段链也可使用 `compose_transforms(first, second)`。

`SpatialData.transforms` 保存可用标定，不表示这些变换已执行。实际点云变换记录位于 `metadata["transform_history"]`。**坐标变换应用已知矩阵；配准根据点云估计矩阵。** 当前配准算法尚未实现。

## 6. 点云投影到图像

`project_to_image` 接收点云、目标相机内参，以及“点云坐标系 → 目标相机坐标系”的变换。下面续用 4.2 节对象，将点云投回原相机；单位矩阵在此表示已知的同一坐标系。

```python
from si3d import RigidTransform
from si3d.transforms import project_to_image

same_camera = RigidTransform(
    np.eye(4), "demo_camera", "demo_camera", "m",
    "Known identity: projecting back to the source camera",
)
projection = project_to_image(
    depth_cloud, camera, same_camera, chunk_size=200_000,
)
depth_m = projection.depth_m         # (H, W)，相机 Z，米
valid = projection.valid_mask        # (H, W)，bool
point_indices = projection.point_indices  # 输入 points 的原始行号
```

相机后方、非有限和图像外的点不参与输出。同像素保留最小正 Z，等深度时保留最早输入行号；无效像素分别为 `NaN / False / -1`。离散点 z-buffer 不填补空洞，也不保证连续表面的完整遮挡。

ETH3D 的完整读取、变换链解析、投影和图像保存可直接调用以下流程，续用第 3 节的路径变量：

```python
from si3d.pipelines import run_laser_to_rgb

job = run_laser_to_rgb(
    load_config(project / "configs" / "eth3d.yaml"),
    frame_id="1",
    output_dir=output / "eth3d_view_1",
    chunk_size=200_000,
    overlay_alpha=0.65,
)
print(job["output_dir"])
```

该流程返回 `output_dir` 和 `summary`，将深度、掩码与点索引保存到 `projection.npz`。希望逐步控制时，先调用 `eth3d_camera_chain(data)` 解析定向链，再组合并传给 `project_to_image`，见 [ETH3D 变换链](09_eth3d_transform_chain.md)。

`chunk_size` 控制投影阶段的临时计算分块；当前 ETH3D 读取器仍载入完整扫描。`overlay_alpha` 只改变叠加图的显示。

## 7. 保存、回读与显示

`save_point_cloud(data, path)` 要求 `.ply` 后缀、非空点云及有限坐标，并自动创建父目录。它同时输出：

| 文件 | 用途 |
|---|---|
| `name.ply` | 三维点及可用的颜色、法向，供外部工具查看 |
| `name.npz` | 完整数值数组；主要键为 `points_m`、可选的 `colors_rgb`、`normals` 等 |
| `name.json` | 单位、坐标系、来源、相机参数、变换和数组清单 |

含深度对象的 NPZ 还可包含 `depth_raw`、`depth_to_m`、有效掩码和像素索引。具体键以对应 JSON 的 `array_keys` 为准。重复保存会替换同路径的三个文件；不同参数实验应使用不同目录。

下面回读第 3 节保存的点云数组：

```python
import numpy as np

with np.load(output / "cloud.npz", allow_pickle=False) as saved:
    points_m = saved["points_m"].copy()
    colors_rgb = saved["colors_rgb"].copy() if "colors_rgb" in saved else None
```

数值分析优先使用 NPZ，并从 JSON 恢复来源和坐标信息；若需重新调用接口，将数组按 4.1 节封装成 `SpatialData`。

交互显示为可选操作：导入 `si3d.visualization.show_point_cloud` 后调用 `show_point_cloud(cloud)`。它需要桌面图形环境，关闭窗口后脚本继续。无图形环境可调用 `save_point_cloud_preview(cloud, path)` 输出 PNG。

PNG 预览的抽样和伪彩色只用于显示，不改变保存的完整点云；数值往返误差检验计算一致性，不代表传感器物理测量精度。各数据流程的完整文件布局见[结果索引](../outputs/README.md)。

## 8. 接口速查与功能状态

以下均按当前版本提供的 Python 导入路径列出。可用接口的主要参数如下；`*` 后参数使用关键字传入。

| 导入模块 | 接口 | 主要参数 → 返回 |
|---|---|---|
| `si3d.config` | `load_config` | `path → RunConfig` |
| `si3d.data` | `load_spatial_data` | `config, *, frame_id=None → SpatialData` |
| `si3d.transforms` | `backproject_rgbd` | `data, *, max_depth_m=None → SpatialData` |
| `si3d.transforms` | `transform_point_cloud` | `data, transform → SpatialData` |
| `si3d.transforms` | `transform_points` | `points, transform, *, source_frame, unit → ndarray` |
| `si3d.transforms` | `invert_transform` | `transform → RigidTransform` |
| `si3d.transforms` | `compose_transforms` | `first, second → RigidTransform` |
| `si3d.transforms` | `compose_transform_chain` | `transforms → RigidTransform` |
| `si3d.transforms` | `project_to_image` | `data, intrinsics, camera_from_data, *, chunk_size=200000 → ProjectionResult` |
| `si3d.transforms` | `eth3d_camera_chain` | `data → tuple[RigidTransform, ...]` |
| `si3d.visualization` | `save_point_cloud` | `data, path → None`；同时写 PLY/NPZ/JSON |
| `si3d.visualization` | `show_point_cloud` | `data, *, axis_size_m=0.25, window_name=... → None` |
| `si3d.visualization` | `save_point_cloud_preview` | `data, path, *, max_display_points=100000 → dict` |
| `si3d.pipelines` | `run_depth_to_cloud` | `config`、帧号、输出目录及深度上限 → `dict`，见第 3 节 |
| `si3d.pipelines` | `run_laser_to_rgb` | `config`、视角、输出目录及显示/分块参数 → `dict`，见第 6 节 |

以下名称虽已有接口定义，**当前调用会抛出 `PendingImplementationError`，不应作为可用算法调用**：

| 模块 | 待实现接口 |
|---|---|
| `si3d.processing` | `voxel_downsample`、`filter_outliers`、`estimate_normals` |
| `si3d.geometry` | `fit_geometry`、`refine_geometry`、`point_model_distances` |
| `si3d.registration` | `register_point_cloud`、`register_multiview`、`global_registration` |

其他扩展功能及最新状态见[实现状态](implementation_status.md)或运行 `python -m si3d status`。当前版本为开发版本，升级后应核对接口签名。

## 9. 命令行与常见问题

命令行适合检查配置或直接运行配置默认帧；Python API 适合用户自行组合功能。下面从源码根目录执行：

```powershell
python -m si3d --version
python -m si3d check-data --config configs/redwood.yaml
python -m si3d inspect --config configs/xyzibd.yaml --frame-id 000000
python -m si3d run --config configs/xyzibd.yaml
```

从其他目录调用时，`--config` 使用配置文件的绝对路径。`check-data` 检查文件与必填字段，不验证标定数学；`run` 会计算并写入输出目录。退出码 `0` 表示成功，`2` 表示配置/输入或执行错误，`3` 表示功能待实现。

| 现象 | 检查与处理 |
|---|---|
| `No module named 'spatial_geometry'` | 导入名为 `si3d` |
| `No module named 'si3d'` | 检查 `python -c "import sys; print(sys.executable)"`，用该解释器执行安装；VS Code/Notebook 同步选择解释器 |
| 缺文件、找不到配置 | 检查配置绝对路径、`project_root`、传入的帧号及文件名 |
| 点云尺度差 1000 倍 | 检查原始深度尺度和原始 XYZ 单位；`unit="m"` 不执行自动换算 |
| `Source frame mismatch` / 变换链不连续 | 核对源、目标坐标系及矩阵方向，使用真实对应的变换 |
| RGB/深度配准检查失败 | 核实像素配准和 RGB 顺序；未知配准时只输入深度，不通过修改标志跳过核查 |
| 不支持 `range` / 畸变模型 | 先按传感器标定转换为支持的无畸变相机 Z 深度与内参 |
| 点云为空或不能保存 | 检查深度无效码、掩码、尺度和 `max_depth_m`；保存前确认非空且坐标有限 |
| `PendingImplementationError` | 当前只有占位接口，查看功能状态，不能通过调整参数启用 |

Python 调用中的输入错误通常为 `DataValidationError` 或 `ConfigurationError`；它们与 `PendingImplementationError` 均派生自 `si3d.core.errors.SI3DError`。文件访问失败还可能抛出 `OSError`。

更多可复跑的调用组合见 [examples](../examples/)，已有测试与验收方法见[验证说明](05_validation.md)。
