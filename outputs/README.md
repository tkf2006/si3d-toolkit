# 结果索引

主结果按数据集保存，不再按周次或开发步骤新建目录。

| 目录 | 内容 |
|---|---|
| [redwood](redwood/) | 5 帧 RGB-D 反投影，每帧有完整点云、输入/三维预览及摘要 |
| [eth3d](eth3d/) | 2 视角激光投影，每视角有图像、数值数组及 `chain/` 变换链检查 |
| [xyzibd](xyzibd/) | Photoneo 3 帧深度反投影与三维可视化 |
| [checks](checks/) | 最新测试、读取审计、合成变换、手算和清理记录 |

Redwood/XYZ-IBD 每帧的 `cloud.ply` 用于三维查看，`cloud.npz` 保留完整数值、原始深度和像素索引，
`cloud.json` 记录来源；`input_preview.png`、`point_cloud.png` 用于展示，`summary.json` 记录检查结果。

ETH3D 每视角的 `projection.npz` 保留深度、掩码和原始点索引；`comparison.png` 与叠加图用于轮廓检查。
`chain/camera_sample.ply` 是约 5 万点的明确抽样，不是完整扫描。

独立参数实验放在数据集的 `cases/`：
[Redwood 2 m 上限](redwood/cases/depth_2m/frame_00000/)，
[ETH3D 透明度对照](eth3d/cases/view_1_alpha04/)与[分块对照](eth3d/cases/view_1_chunk100k/)。
ETH3D 对照中与基准完全相同的数组/图像共用 `view_1/`，引用见各自 `summary.json`。

[221 项测试记录](checks/tests.xml)是最新用户运行结果；
[历史读取预览](checks/readers/index.html)、[几何核查](checks/geometry_audit_20261130.json)及
[清理清单](checks/cleanup_20261205.json)保留来源与去重依据。
