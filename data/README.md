# 当前数据目录

目录整理日期：2026-11-24；最小样本基础读取核查日期：2026-11-25。
已完成解压、目录合并、文件索引、最小样本选择及基础读取/元数据核查。
初始基础核查使用独立文件审查脚本。同日已完成 SI3D 三个真实适配器，
固定的 10 份最小样本均已进入 SpatialData，86 项测试通过。
读取审计见 `../outputs/checks/readers/`。三条几何转换结果见 `../outputs/redwood/`、`../outputs/eth3d/`、`../outputs/xyzibd/`；滤波、配准与融合待后续实现。

| 数据 | 规范位置 | 本地内容 |
|---|---|---|
| Redwood | `raw/redwood/SampleRedwoodRGBDImages/` | 5 对 RGB/深度，内参、配对表及轨迹原文件 |
| ETH3D | `raw/eth3d/pipes/` | 14 个去畸变视角、对应标定、clean/eval 两版扫描及各自 MLP |
| XYZ-IBD | `raw/xyzibd/` | base 元数据和 val；15 场景、3 传感器，共 2250 对可用图像/深度 |
| 原压缩包 | `archives/eth3d/`、`archives/xyzibd/` | 原有 5 个压缩包全部保留 |
| 文件清单 | `manifests/` | 帧、视角、标定记录、归档来源及数据目录记录 |
| 后续处理 | `processed/` | 未生成处理结果 |

## 本阶段固定的最小样本

样本范围统一定义在 `manifests/minimal_samples.yaml`，直接引用原文件，不复制数据。
三份数据配置的 `preparation` 块已关联该清单和实际核查记录。

| 数据 | 本阶段范围 | 基础读取与字段核查结果 |
|---|---|---|
| Redwood | `00000`—`00004`，5 对 RGB/深度 | 全部解码；640×480；RGB uint8 / 深度 uint16；配对与内参对应 |
| ETH3D | pipes 的 `DSC_0634.JPG`、`DSC_0635.JPG`，以及 clean/scan1.ply | 两图均为 6220×4141 RGB；对应 PINHOLE camera 0；完整解码 24,253,058 个顶点 |
| XYZ-IBD | val/000000，Photoneo，`000000`—`000002` | 三对均解码；2064×1544；深度 uint16；逐帧标定与标注键存在 |

当前阶段只选择 XYZ-IBD 的 Photoneo。RealSense 和 XYZ 的现有文件保留，
未将它们的目录清点状态标成读取核查通过。

### 读取中记录的实际情况

- Redwood 五帧零深度数量依次为 40071、39472、39017、38580、38149；
  正有限深度占比约 86.96%—87.58%。无效位置未填补，原始深度未转换写回。
- Photoneo 三帧零深度数量依次为 1480591、1428560、1406815；
  正有限深度占比分别约 53.54%、55.17%、55.86%。
- Photoneo 的 `gray_photoneo` 原 PNG 实际解码为 RGB uint8，
  所选三帧的三个通道完全相同。当前适配器已在核查相等后选取一个通道，
  生成二维 gray_image 并记录原 RGB 编码和转换；未改写原图。
- ETH3D 点云完整数据载荷与 PLY 声明的字节数一致，24,253,058 个顶点的 XYZ
  均为有限值。扫描 MLP 和图像外参只做结构及对应关系核查，没有应用变换。
- 各来源的尺度、原始 K、内部 K、像素原点和标定字段按配置进行了对照。
  这些检查不构成投影精度、配准质量或绝对测量精度验证。

逐文件结果、原始数值统计、核查环境和 SHA256 见
`manifests/minimal_read_audit.json`；数据日志见 `../docs/data_log.csv`。
正有限深度比例是数据概况，不替代完整传感器有效性或置信度定义。

### 来源信息与尚未确认项

- ETH3D 和 XYZ-IBD 的官方许可名称已记为 CC BY-NC-SA 4.0，并保留官方链接与核查日期。
- Redwood 官方 API 可追溯到 living-room1 样例；上游 indoor 页面本次访问超时/502，
  该样例的确切上游许可仍记为待确认，没有套用其他 Redwood 数据集或软件代码的许可。
- 原始下载日期和精确发布版本未从用户下载过程获得，仍明确记为未知。
  原包文件名/大小和所选输入的 SHA256 已保存，作为本地数据身份依据。
- Redwood trajectory.log 的方向解释留给多视角阶段；不影响本阶段单帧图像/深度准备。

XYZ-IBD 的 base 包带 `xyzibd/` 外层，val 包带 `xyzibd_val/` 外层。
整理时分别只去掉这一层，再合并为 `raw/xyzibd/camera_*.json` 和
`raw/xyzibd/val/<scene>/...`，原始内部文件名和内容保持不变。

## 已填写的默认输入

| 配置 | 默认样例 |
|---|---|
| `../configs/redwood.yaml` | `00000`：RGB/Depth、camera_primesense.json、rgbd.match、trajectory.log |
| `../configs/eth3d.yaml` | pipes 的 image ID 1 / DSC_0634.JPG，clean/scan1.ply 及完整标定链 |
| `../configs/xyzibd.yaml` | val/000000 的 photoneo / 000000，灰度、深度及逐帧相机 JSON |

## 必须保留的来源关系

- ETH3D 扫描仍处于 scan-local 坐标。MLP 中有非单位对齐矩阵，
  后续需先 scan-to-world，再应用 images.txt 的 world-to-camera。
  原始点云保持不变，实际投影在输出侧按此链转换坐标。
  原始内参和视角清单保留左上角原点约定；配置另存内部像素中心原点的 K。
  半像素转换规则见 [统一数据对象、坐标与单位约定](../docs/03_schema_coordinates.md)。
- Redwood 内参文件的一维矩阵为列优先存储；配置中的 K 已按常规二维形式排列。
  深度换算为 `raw_depth * 0.001` 米，原始深度图没有改写。
  trajectory.log 已保留，轨迹方向解释留给后续多视角实现。
- XYZ-IBD 逐帧标定优先于根目录仿真相机文件。
  本地外参字段实际叫 `R_w2c` / `t_w2c`，不带 `cam_` 前缀。
  深度按逐帧 `depth_scale / 1000` 换算到米；平移的毫米单位也需单独换算。
- XYZ-IBD 有 4695 条相机记录，但其中只有 2250 条附有本地发布的图像/深度对。
  可用帧清单仅收录这 2250 对；全部 4695 条记录另存标定清单。
  额外 2445 条元数据不作为可读取帧，也未被删除。
- Photoneo 和 XYZ 的图像为灰度，RealSense 为 RGB。
  不把灰度伪装成 RGB，也不假定不同传感器之间像素对齐。

数值数据、图像和原始标定文件均未做重采样、降采样、归一化或数值修正。
基础读取和元数据对应关系核查不代表标定几何正确性或算法工作流已验证。

数据获取日期和具体发布版本未从用户下载过程获得，日志保持未知；
本页日期是整理日期。详细来源见 `../docs/data_log.csv`。
下载方法仍保留在 [数据操作](../docs/02_datasets.md)。
