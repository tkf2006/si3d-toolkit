# 数据索引说明

所有清单中的相对路径均相对于 SI3D 项目根目录。
目录索引记录原文件及标定文本；新增的最小样本审查记录仅覆盖原始数据解码和元数据，
不包含几何算法或实验结果。

| 文件 | 内容 |
|---|---|
| `redwood_frames.csv` | rgbd.match 对应的 5 组深度/RGB 路径与来源信息 |
| `eth3d_views.csv` | 14 个视角及 CAMERA_ID、内参、原始四元数/平移、扫描与 MLP 路径 |
| `eth3d_metadata.json` | 扫描头声明的点数、MLP 原矩阵、坐标链说明；矩阵未应用 |
| `xyzibd_frames.csv` | 本地存在图像及深度的 2250 条可用帧记录，每个传感器 750 条 |
| `xyzibd_calibration_records.csv` | 4695 条完整相机记录；可用性列区分是否附有本地图像/深度 |
| `xyzibd_scenes.csv` | 各场景/传感器的相机条目数、深度文件数和图像文件数 |
| `xyzibd_metadata.json` | 原包外层规范化方式、实际外参字段、选定样例的相机参数和 PNG 头信息 |
| `archives.csv` | 5 个原压缩包的新位置、大小、解压根目录及去除的包外层 |
| `inventory.json` | 本次整理范围、数据目录、原始文件数量和体积 |
| `minimal_samples.yaml` | 本阶段固定的 5 帧 Redwood、2 视角 ETH3D 和 3 帧 Photoneo，及来源/许可记录 |
| `minimal_read_audit.json` | 2026-11-25 的实际解码、无效值统计、PLY 流式读取、标定字段对应、环境及 SHA256 |
| `spatial_data_v01_examples.json` | 统一对象 v0.1 的三个合成实例：数组值、shape/dtype、来源、None 与缺失说明；不是真实数据索引 |

## 使用方式

1. Redwood 按 `frame_id` 选择同一行的 RGB/Depth。
2. ETH3D 按 `image_id` 或 `image_name` 选视角；按行中路径读取原始标定。
3. XYZ-IBD 优先以 `xyzibd_frames.csv` 作为实际可用输入列表。
   `frame_id` 是补齐到六位的文件编号，`camera_record_key` 是 JSON 中的原始键。
4. 以原标定文件为最终数据来源；不要用清单替代完整标定精度或误当独立真值。

XYZ-IBD 的 camera 文件包含多于图像数的记录是本地发布包的结构事实；
不能只遍历 camera JSON 的全部键就认定每个键都有对应图像。
清单中的 depth_to_m 只是源尺度单位换算，未对图像执行任何转换。

原清单的 status 描述 2026-11-24 的索引操作；读取通过状态以
`minimal_read_audit.json` 和数据日志的 `minimal_sample_ids` / `basic_read_status` 为准，
不把最小样本检查外推到全部帧。

重做相同范围的基础核查可手动执行：

```powershell
python scripts/audit_minimal_data.py
```

该脚本不联网，不写原始数据，只更新读取核查 JSON 和现有数据日志。
没有运行 SI3D 的统一读取器、单元测试、check-data、投影、ICP 或实验。

数据对象步骤另行执行了 `tests/test_contracts.py`（52 项通过）和
`examples/data_objects.py`（生成上表中的合成快照），未改写最小数据审查结果。
字段与使用方式统一见 `docs/03_schema_coordinates.md` 第 7 节。

第一周收尾已实现真实适配器，完整测试 86 项通过、2 项第二周验收跳过；
10 份真实样本的统一对象摘要、环境、结构核查和预览在 `outputs/checks/readers/`。
`docs/data_log.csv` 的 `unified_read_*` 列记录新阶段结果，
原来的 `basic_read_*` 与 minimal_read_audit.json 继续保留为独立原始文件审查证据。
