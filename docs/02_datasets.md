# 数据集操作

本页保留手动获取数据的方法。2026-11-24 已根据用户下载的文件完成解压和目录整理，
当前实际结构与默认样例见 [数据目录](../data/README.md)。
后续新增数据仍可按以下步骤操作。框架没有下载器，也不会在导入时获取数据。
先建立最小样本；大型发布包可完整下载，但实验先只选择少量帧和一个场景。

| 数据源 | 第一阶段使用范围 | 本地目录 |
|---|---|---|
| Redwood | 官方 RGB-D 小样例 | `data/raw/redwood/` |
| ETH3D | 一个训练场景、少量视角、配套激光扫描 | `data/raw/eth3d/` |
| XYZ-IBD | 一个真实采集子集、一个传感器、少量帧 | `data/raw/xyzibd/` |
| 激光轮廓扩展 | 与老师确认的真实样例及格式 | `data/raw/profiles/` |
| ABC 扩展 | 1–2 个带解析几何依据的 CAD 样例 | `data/raw/abc/` |

## 1. Redwood

官方说明：
[RGB-D 教程](https://www.open3d.org/docs/0.19.0/tutorial/geometry/rgbd_image.html)；
[样例 API](https://www.open3d.org/docs/0.19.0/python_api/open3d.data.SampleRedwoodRGBDImages.html)。

**手动下载路线：**

1. 从官方发布链接获取
   [SampleRedwoodRGBDImages.zip](https://github.com/isl-org/open3d_downloads/releases/download/20220301-data/SampleRedwoodRGBDImages.zip)。
2. 保留压缩包中的相对目录，解压到 `data/raw/redwood/`。
3. 检查实际的 RGB、深度和轨迹文件，选择同一帧 RGB/Depth。
4. 核查样例内参及其来源、16 位深度编码、尺度和无效值；记录配准假设。
5. 将实际路径和已确认参数填入 `configs/redwood.yaml`。

**可选的 Open3D 获取路线：** 安装完成后，你也可自行执行下面的命令。
此调用会发起下载；我没有执行。

```powershell
python -c "import open3d as o3d; d=o3d.data.SampleRedwoodRGBDImages(data_root='data/raw/redwood'); print(d.color_paths); print(d.depth_paths); print(d.trajectory_log_path)"
```

这条路线会建立 Open3D 自己的下载/解压子目录，按命令打印的真实路径填写配置。
`inputs.trajectory` 在单帧读取阶段可空；多视角和 TSDF 阶段再核查位姿。

## 2. ETH3D

官方入口：[数据下载](https://www.eth3d.net/datasets)；
[格式与标定](https://www.eth3d.net/documentation)。

1. 进入 High-res multi-view 的 Training data，建议从 `pipes` 场景开始。
2. 获取 `pipes_dslr_undistorted.7z` 和 `pipes_scan_clean.7z`。
   官方页面也提供 `pipes_dslr_scan_eval.7z`，可按扫描对齐/验证需要追加。
3. 将同一场景的包解压到统一目录，保留内部文件结构。
4. 定位实际的激光 `.ply`、去畸变 RGB、
   `dslr_calibration_undistorted/cameras.txt` 和 `images.txt`。
5. 选择 `images.txt` 中存在的一张图像；按 NAME 和 CAMERA_ID 找对应参数。
6. 检查扫描包中的 `scan_alignment.mlp` 或其他对齐说明，核实点云是扫描局部坐标
   还是已经应用对齐的世界坐标；不得重复应用对齐矩阵。
7. 核查原始长度单位，再填写 `configs/eth3d.yaml`。
8. 跑通一个视角后再换第二个视角。

相机参数文件、图像和扫描必须属于同一场景及对应版本。
COLMAP 的 `points3D.txt` 是图像重建稀疏点，不作为本任务的激光扫描输入。
四元数是 `QW QX QY QZ`；图像外参是 world-to-camera。
初始范围只处理已核实的去畸变 PINHOLE 图像。
若缩放图像，需要同步变换内参并记录像素坐标规则。

## 3. XYZ-IBD

官方 BOP 数据入口：
[bop-benchmark/xyzibd](https://huggingface.co/datasets/bop-benchmark/xyzibd)；
[目录说明](https://huggingface.co/datasets/bop-benchmark/xyzibd/blob/main/README.md)；
[BOP 格式](https://github.com/thodan/bop_toolkit/blob/master/docs/bop_datasets_format.md)。

1. 阅读当前发布说明和许可，获取 `xyzibd_base.zip` 和 `xyzibd_val.zip`。
2. 参考官方解压说明，把 base 和 val 的内容合并到同一个 `xyzibd` 根目录。
3. 在真实采集的 `val` 中选一个场景，核查
   `depth_photoneo`、`depth_realsense`、`depth_xyz` 及对应相机文件。
4. 先选一个实际可用的传感器，将其 `depth`、逐帧
   `scene_camera_<sensor>.json` 和可用图像路径填入 `configs/xyzibd.yaml`。
5. 从该帧读 `cam_K` 和 `depth_scale`。
   BOP 的换算是 `depth_m = raw_depth * depth_scale / 1000`。
6. 若存在位姿，核实其方向与单位；缺失时保留缺失。
7. 记录实际文件、传感器和许可；不要假设跨传感器图像逐像素对应。

可用下载链接：

- [xyzibd_base.zip](https://huggingface.co/datasets/bop-benchmark/xyzibd/resolve/main/xyzibd_base.zip)
- [xyzibd_val.zip](https://huggingface.co/datasets/bop-benchmark/xyzibd/resolve/main/xyzibd_val.zip)

本阶段核查真实采集输入。`train_pbr` 是合成数据，不能充当真实传感器读取证据。
使用逐帧 `scene_camera_*.json`；根目录 `camera_*.json` 的仿真参数不应直接代替逐帧标定。
遇到下载/许可/缺包问题，在数据日志记录具体事实及可用子集。

## 4. 填写日志和检查路径

每取得一份数据，在 `docs/data_log.csv` 新增记录：
来源、获取日期、发布版本、场景、传感器、格式、许可、单位、内外参依据及未知项。

配置中的 `project_root: ..` 相对于配置文件位置；
`inputs` 中的相对路径统一相对于项目根目录。
实际缺失项保持 `null`，并在日志说明原因。

环境安装和路径填写完成后，你可手动执行：

```powershell
si3d check-data --config configs/redwood.yaml
si3d check-data --config configs/eth3d.yaml
si3d check-data --config configs/xyzibd.yaml
```

这个命令只检查文件存在性和声明的必填项。即使通过，也不代表相机匹配、
尺度或变换链已验证。数据适配器和几何算法仍需按开发顺序实现。

## 5. 选做数据

- 激光轮廓/ToF：先取得老师认可的真实文件、字段定义、坐标和尺度说明，
  再填 `configs/profile.yaml`；格式未确认前保留待定。
- ABC：[官方项目](https://deep-geometry.github.io/abc-dataset/)。
  第 8 周选少量 CAD 与解析几何参考，填写 `configs/abc.yaml`。
  CAD 文件解析后端届时按实际格式选择，当前未引入 CAD 专用依赖。
- 额外场景：复用上述适配器，记录独立配置与数据日志。
