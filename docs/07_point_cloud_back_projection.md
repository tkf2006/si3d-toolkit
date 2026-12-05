# 深度图反投影与彩色点云

## 计算约定

$$Z=d_{\mathrm{raw}}s,\qquad X=\frac{(u-c_x)Z}{f_x},\qquad Y=\frac{(v-c_y)Z}{f_y}$$

`u` 是列、`v` 是行，数组访问为 `depth[v,u]`。输出使用米，相机 X 右、Y 下、Z 前。
统一对象与来源约定见[协议](03_schema_coordinates.md)。

核心接口 `transforms/api.py: backproject_rgbd` 接收 `SpatialData`，适用于 Redwood 和 XYZ-IBD；
数据集的文件格式、K 与尺度由读取器解析。携带 RGB 时要求配准标记为 True，
仅有深度时生成无测量颜色的点云；不因灰度图与深度同尺寸就假定已配准。

## 调用与输出

```powershell
python examples/rgbd_to_cloud.py --frame-ids 00000 00001 00002 00003 00004
python examples/xyzibd_to_cloud.py --frame-ids 000000 000001 000002
```

两条入口均调用 `pipelines.run_depth_to_cloud`，执行读取、反投影、有效点/双向索引检查、
像素恢复检查及保存。结果在 `outputs/redwood/frame_<ID>` 和 `outputs/xyzibd/frame_<ID>`。
单帧查看可加 `--show`。

每帧包含 `cloud.ply/.npz/.json`、`input_preview.png`、`point_cloud.png` 和 `summary.json`。
NPZ 保留 `points_m`、原始深度与尺度、`valid_mask`、`pixel_uv`、`pixel_to_point`；
有 RGB 时另有 `colors_rgb`。PNG 的显示抽样不减少完整点数。

## 已有结果

| 数据 | 帧 | 点数 | Z 范围 / m |
|---|---|---:|---|
| Redwood | 00000 | 267129 | 0.955–2.702 |
| Redwood | 00001 | 267728 | 0.982–2.702 |
| Redwood | 00002 | 268183 | 1.007–2.702 |
| Redwood | 00003 | 268620 | 1.029–2.676 |
| Redwood | 00004 | 269051 | 1.052–2.702 |
| XYZ-IBD Photoneo | 000000 | 1706225 | 0.4457–1.4435 |
| XYZ-IBD Photoneo | 000001 | 1758256 | 0.3144–1.3012 |
| XYZ-IBD Photoneo | 000002 | 1780001 | 0.5633–1.0673 |

读取与原始预览见[读取审计](../outputs/checks/readers/index.html)，
最新自动测试见[221 项记录](../outputs/checks/tests.xml)，
Redwood 查看截图见[viewer.png](../outputs/redwood/frame_00000/viewer.png)。

另保留 [2 m 深度上限案例](../outputs/redwood/cases/depth_2m/frame_00000/)：175472 点，Z 为 0.955–1.993 m。
该案例来自原有运行，完整保留数值与来源；重新生成时可使用
`--max-depth-m 2.0 --output-dir outputs/redwood/cases/depth_2m`。

像素恢复误差只验证计算一致性，不代表物理标定或传感器测量精度。
