# 验证与复跑

所有数据流程由用户手动运行。最近一次保存的[完整测试记录](../outputs/checks/tests.xml)
为 2026-12-05 的 **221 passed，0 failures/errors/skipped**。

## 代码与来源检查

从项目根目录、已有 `si3d` 环境执行：

```powershell
python -m pytest -q --junitxml=outputs/checks/tests.xml
python -m si3d check-data --config configs/redwood.yaml
python -m si3d check-data --config configs/eth3d.yaml
python -m si3d check-data --config configs/xyzibd.yaml
```

测试覆盖数据契约、读取、单位、反投影、刚体变换、变换链、投影/z-buffer、输出回读和 CLI。
`check-data` 仅检查路径与必填字段，不能代替标定验证。

## 三条真实数据流程

```powershell
python examples/rgbd_to_cloud.py --frame-ids 00000 00001 00002 00003 00004
python examples/xyzibd_to_cloud.py --frame-ids 000000 000001 000002
python examples/eth3d_transform_chain.py --frame-id 1
python examples/eth3d_transform_chain.py --frame-id 2
python examples/laser_to_rgb.py --frame-id 1
python examples/laser_to_rgb.py --frame-id 2
```

需要窗口时加 `--show`。Redwood 与 XYZ-IBD 分帧保存，ETH3D 分视角保存；目录和文件用途见[输出索引](../outputs/README.md)。

| 检查项 | 验收依据 |
|---|---|
| 来源与尺度 | 读取所选帧原始 K、深度尺度、图像尺寸和坐标系；原文件不覆盖 |
| 深度转点云 | 全部有效深度均有对应点；Z 与原始深度乘尺度一致 |
| 像素索引 | `pixel_uv` 与 `pixel_to_point` 双向对应，无效位置为 -1 |
| 保存回读 | PLY 与 NPZ 坐标、颜色及点数一致 |
| 变换 | 已知旋转/平移与手算一致；顺次与组合结果一致；求逆恢复 |
| ETH3D 投影 | 原始点索引合法；Z>0；无效位置为 NaN/False/-1 |
| 图像核对 | 查看柜子、管道、板边等独立轮廓；不能只靠极小的矩阵往返误差判断标定 |
| 显示范围 | 抽样、伪彩色和透明度只改变显示，不改变完整数值 |

## 合成检查与参数对照

```powershell
python examples/hand_calculations.py
python examples/rigid_transforms.py --show
```

输出分别位于 `outputs/checks/hand_calculations` 和 `outputs/checks/rigid_transforms`。
Redwood 的 2 m 深度上限案例及 ETH3D 的 alpha/分块对照保留在各数据集的 `cases/`。

读取审计可手动运行 `python examples/read_minimal_samples.py`，默认写入 `outputs/checks/readers`。
其记录只证明读取和元数据对应，不应解释为三维重建精度。

## 证据边界

像素恢复和深度差只检查代数一致性；它们不是传感器物理精度或独立标定真值。
XYZ-IBD 灰度与深度的像素配准仍未独立验证；Redwood 轨迹方向和后处理、配准、融合另行验收。
