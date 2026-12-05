# SI3D: Spatial Intelligence 3D Geometry Toolkit

多源三维空间几何工具包。发行包名为 `si3d-toolkit`，Python 导入名为 `si3d`，当前版本为 `0.1.0.dev0`。

已完成统一数据对象、三类读取器、深度反投影、刚体变换、ETH3D 激光投影及结果保存。
用户于 2026-12-05 保存的[完整测试记录](outputs/checks/tests.xml)为 **221 passed，0 failures/errors/skipped**。
三条线的结果按数据集保存；降采样、去噪、拟合、配准与融合仍按计划开发。

## 文档入口

- [用户调用指南](docs/user_guide.md)：在自己的脚本中接入数据、生成点云、执行变换与投影，以及接口速查和常见问题。
- [统一对象、坐标与单位约定](docs/03_schema_coordinates.md)：字段、尺度、像素原点与变换方向的唯一协议。
- [环境](docs/01_environment.md)、[数据准备](docs/02_datasets.md)、[实际数据目录](data/README.md)。
- [验证与复跑](docs/05_validation.md)、[当前实现状态](docs/implementation_status.md)、[后续路线](docs/04_roadmap.md)。
- [反投影](docs/07_point_cloud_back_projection.md)、[刚体变换](docs/08_rigid_transforms.md)、[ETH3D 变换链](docs/09_eth3d_transform_chain.md)、[投影与遮挡](docs/10_laser_projection.md)、[手算样例](docs/11_hand_calculations_tests.md)。
- [结果目录](outputs/README.md)、[阶段汇报](reports/si3d_report_week12.md)。

## 环境与检查

已有环境直接激活；首次安装使用 `python -m pip install -e ".[full,dev]"`，详见环境文档。

```powershell
conda activate si3d
Set-Location 'D:\SJTU\Study\CVL\SI-3D\SI3D'

python -m si3d check-data --config configs/redwood.yaml
python -m si3d check-data --config configs/eth3d.yaml
python -m si3d check-data --config configs/xyzibd.yaml
python -m pytest -q --junitxml=outputs/checks/tests.xml
```

`check-data` 只检查路径与必填项；数学正确性由测试和真实结果核查支持。包导入不会下载数据或运行实验。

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
```

默认保存到 `outputs/xyzibd/frame_<帧号>/`，文件结构与 Redwood 一致。
逐帧 K、`depth_scale` 和外参由读取器解析；灰度与深度的像素配准未独立验证，因此不按灰度给点云赋色。

三条线均可通过 `python -m si3d run --config configs/<数据集>.yaml` 处理配置默认帧。
批量与 `--show` 使用上述示例；多帧显示时关闭当前窗口再继续。重复运行会替换同目录的同名文件。

## 输出与数值约定

```text
outputs/
├── redwood/frame_00000/ ... frame_00004/
├── eth3d/view_1/ ... view_2/
├── xyzibd/frame_000000/ ... frame_000002/
└── checks/                 测试、手算、读取审计和合成变换验证
```

- 点坐标、平移和深度输出使用米；原始深度编码保留在 NPZ，通过显式尺度换算。
- 相机坐标 X 右、Y 下、Z 前；变换明确记录源与目标，不用单位矩阵填补未知位姿。
- 点云 PNG 默认显示抽样的 10 万点，完整 PLY/NPZ 不因此删点。颜色范围裁剪只影响显示。
- 像素恢复误差验证计算一致性，不代表传感器测量精度；离散点 z-buffer 不保证连续表面遮挡。
- 参数对照存入各数据集的 `cases/`。旧阶段目录已清理，保留项及重复文件哈希见[清理记录](outputs/checks/cleanup_20261205.json)。

原始数据和压缩包位于 `data/`，来源、未知项和许可记录见[数据日志](docs/data_log.csv)。
核心实现位于 `src/si3d/`，示例位于 `examples/`，自动检查位于 `tests/`。
