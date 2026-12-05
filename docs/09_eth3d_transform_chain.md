# 09. ETH3D 点云到相机的完整变换链

代码与来源方向核对已完成。用户已运行视角 1、2 的真实数据样本检查和窗口显示，
保存的报告、样本数组和截图已核对；相关自动测试已包含在
[最新用户完整测试](../outputs/checks/tests.xml)的 221 项全通过结果中。

## 来源及当前输入

依据 [ETH3D 官方文档](https://www.eth3d.net/documentation)：

- 原始 raw/clean 扫描的原点为扫描仪测量原点，clean 表示清理离群点，不表示已经应用扫描对齐。
- `scan_alignment.mlp` 中匹配 MLMesh 的 MLMatrix44 把局部扫描点变成全局点。
- `images.txt` 的外参把全局点变成相机点；四元数为 Hamilton `qw,qx,qy,qz`。
- 图像的 CAMERA_ID 关联 `cameras.txt` 内参块，不能把 IMAGE_ID 当成 CAMERA_ID。

四元数/外参与相机中心的定义也见 [COLMAP 格式说明](https://colmap.github.io/format.html#images-txt)。

当前配置 `configs/eth3d.yaml` 使用：

| 内容 | 文件/约定 |
|---|---|
| 点云 | `data/raw/eth3d/pipes/scan_clean/scan1.ply` |
| 点坐标声明 | `scan_local`，`eth3d_pipes_scan1`，米 |
| 扫描对齐 | 同目录 `scan_alignment.mlp`，按 MLMesh filename 精确匹配 |
| 世界系 | `eth3d_pipes_world` |
| 图像位姿 | `dslr_calibration_undistorted/images.txt`，world-to-camera |
| 图像内参 | 同目录 `cameras.txt`，PINHOLE |
| 默认视角 | IMAGE_ID 1，`dslr_images_undistorted/DSC_0634.JPG`，CAMERA_ID 0 |
| 图像尺寸 | 宽 6220、高 4141；读取时与实际解码尺寸核对 |

默认视角源内参为 `fx=3430.27, fy=3429.23, cx=3119.2, cy=2057.75`。
从来源的图像左上角像素原点转成内部像素中心原点，读取器仅将 cx/cy 减 0.5 一次：
内部主点为 `(3118.7,2057.25)`。外参不因二维像素原点变化而改变。

## 实际采用的方向和链

```text
scan1.ply 原始局部点
  -- T_world_from_scan（MLMatrix44） --> eth3d_pipes_world
  -- T_camera_from_world（当前 IMAGE_ID 外参） --> eth3d_pipes_camera_<IMAGE_ID>
```

因此列向量组合为：

```text
T_camera_from_scan = T_camera_from_world @ T_world_from_scan
```

本地 MLP 的扫描到世界矩阵为：

```text
 1             -1.49012e-08  -1.49012e-08  -0.0440822
 1.49012e-08    1             1.78814e-07   0.106912
 1.49012e-08   -1.78814e-07   1             0.0895982
 0              0             0             1
```

它接近单位旋转但含非零平移，不能因为旋转很小就省略。
IMAGE_ID 1 的源四元数为 `[0.714118,0.695542,-0.0574465,0.0543732]`，
平移为 `[0.841517,0.181774,0.202188] m`。
读取器检查有限性和范数，保留原范数后对接近单位的四元数归一化，再用明确的 wxyz 公式生成 R。
后续脚本会将当前图像对应的完整 4×4 矩阵、组合矩阵和文件来源写入运行报告。

相机在世界中的位置是 `C_world = -R.T @ t`，不是直接使用这条外参中的 t。
图形展示在世界系中放置相机轴时，使用 `invert_transform(T_camera_from_world)`。

另行输入已经对齐的全局点云时，配置必须明确使用：

```yaml
geometry:
  coordinate_frame: eth3d_pipes_world
  point_cloud_coordinate_space: world
  scan_alignment_status: already_aligned_global
```

并把 point_cloud 路径指向实际的全局点云；不能只改声明而继续使用原始局部扫描。
该分支只使用 `T_camera_from_world`，不读取或重复套用 MLP。

## 代码分工与手动验收

| 文件 | 功能 |
|---|---|
| `data/eth3d.py` | 按 IMAGE_ID/CAMERA_ID 选图像与内参，检查尺寸、四元数、局部/全局声明及 MLP |
| `transforms/eth3d.py` | `eth3d_camera_chain` 解析唯一定向链，拒绝缺失、重复或反向标定 |
| `examples/eth3d_transform_chain.py` | 用真实数据输出解释报告、核对样本和同一世界系中的坐标轴 |
| `tests/test_eth3d_transform_chain.py`、`tests/test_readers.py` | 独立手算链、已全局点云分支、错误关联与四元数检查 |

从工程根目录、已有环境执行：

```powershell
python -m pytest tests/test_rigid_transforms.py tests/test_eth3d_transform_chain.py tests/test_readers.py tests/test_point_cloud_output.py -q
python -m pytest -q
python examples/eth3d_transform_chain.py --frame-id 1
python examples/eth3d_transform_chain.py --frame-id 1 --show
python examples/eth3d_transform_chain.py --frame-id 2
```

读取器仍载入完整扫描（第一周记录为 24253058 点）；核对脚本默认只选择最多 50000 个明确的
源行号作为代数检查和显示样本，避免反复保存多个完整大扫描。
样本选取为固定步长，源点云和原始文件不被改写。
用 `--max-check-points` 可调整核对样本上限，报告分别记录完整点数和样本点数。

每个视角默认在 `outputs/eth3d/view_<IMAGE_ID>/chain/` 生成：

- `transform_chain.json`：图像/内参关联、来源、四元数、每段与组合矩阵、相机世界位置和误差。
- `transform_chain.txt`：可直接阅读的实际链及完整矩阵说明。
- `chain_samples.npz`：源行号、源/世界/相机坐标、顺次执行坐标和逆变换恢复坐标。
- `camera_sample.ply/.npz/.json`：明确标为核对样本的相机坐标点云。

程序要求顺次执行与组合计算、逆变换恢复、世界相机中心变换到相机原点的误差均不超过 1e-8 m。
这是代数和数据关联检查；本步不执行像素栅格化或遮挡判断。
相机坐标中 Z 为负的点表示在该相机后方，完整扫描包含这些点是正常的，后续投影步骤再过滤。

图形窗口中全部点和扫描仪、世界、相机轴均表达在同一世界坐标系，终端列出各轴原点位置。
不能把扫描局部点云与相机坐标点云的数值直接叠加来判断配准是否正确。

## 已记录的两个视角结果

用户运行报告在 [view_1](../outputs/eth3d/view_1/chain/transform_chain.json) 和
[view_2](../outputs/eth3d/view_2/chain/transform_chain.json)。
完整扫描为 24253058 点，每个视角核对 49904 点，固定源行步长为 486。
图像分别是 DSC_0634.JPG、DSC_0635.JPG，共用 CAMERA_ID 0；
两个视角的实际图像尺寸和内参尺寸均为 6220×4141。

| 视角 | 顺次/组合最大差异 / m | 逆变换恢复最大误差 / m | 相机世界位置 / m |
|---|---|---|---|
| 1 | 5.329e-15 | 1.341e-13 | `[-0.862459, -0.071814, 0.181878]` |
| 2 | 5.329e-15 | 1.323e-13 | `[-0.286317, -0.080383, 0.181500]` |

现有 chain_samples.npz 已只读核对：两个视角的源行号和世界坐标完全一致，
相机坐标不同；各自的组合/顺次执行及逆变换恢复均满足 1e-8 m 容差。
两个相机中心在世界中的距离约为 0.576206 m。
窗口绘制的是同一世界点云，因此场景形状相同、相机轴位姿不同属于预期行为。

截图证据：
[视角 1 全景](../outputs/eth3d/view_1/chain/scene.png)、
[视角 1 坐标轴](../outputs/eth3d/view_1/chain/axes.png)、
[视角 2 全景](../outputs/eth3d/view_2/chain/scene.png)、
[视角 2 坐标轴](../outputs/eth3d/view_2/chain/axes.png)。

本记录依据用户已有输出，未重跑示例或覆盖点云；相关 pytest 通过情况已据最新测试 XML 补录。
