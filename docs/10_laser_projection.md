# 10. 激光点云投影、z-buffer 与深度图

第 10、11 步已由用户运行并完成验收。完整测试为 216 passed，0 failures/errors/skipped，
手算脚本全部通过，两个真实视角的输出数组和主要图像轮廓已核对。
本次数值和测试证据统一保存在 `outputs/eth3d/`，未量化独立的真实标定像素误差。

## 1. 这一步解决什么问题

第 9 步在世界坐标中展示完整场景和相机坐标轴，窗口观察位置与 DSC_0634.JPG 的拍摄位置不同。
本步把完整激光扫描投到该照片的像素网格，输出可直接并排比较的原图、激光颜色投影和叠加图。
投影颜色来自激光 PLY 自带的 RGB，不从照片相同像素取色，因此可用来独立观察轮廓是否对齐。

使用当前 `configs/eth3d.yaml`，视角 1 对应 DSC_0634.JPG，视角 2 对应 DSC_0635.JPG。
两者按各自 IMAGE_ID 的 CAMERA_ID 读取内参和世界到相机外参。
默认处理原始完整 scan_clean/scan1.ply（第一周记录为 24253058 点），不使用第 9 步的 49904 点样本。

## 2. 各部分代码的职责

| 文件/接口 | 职责 |
|---|---|
| `src/si3d/transforms/api.py: project_to_image` | NumPy 坐标转换、过滤、投影、取整、分块 z-buffer、原始行号索引和统计 |
| `src/si3d/core/models.py: ProjectionResult` | 验证深度/掩码/索引的形状、类型和缺失值约定 |
| `src/si3d/visualization.py: projected_rgb_image` | 按 z-buffer 获胜点的原始索引提取 PLY 颜色 |
| `make_projection_overlay / save_projection_overlay` | 只在有效投影像素进行透明度混合，保留其余原图像素 |
| `colorize_depth / save_projection_outputs` | 保存浮点数组、深度颜色、色条、掩码和比较图 |
| `src/si3d/pipelines.py: run_laser_to_rgb` | 读取 ETH3D、获取真实变换链、投影完整扫描并记录来源/参数 |
| `examples/laser_to_rgb.py` | 独立命令行入口，支持视角、输出位置、分块大小和显示 |
| `tests/test_projection*.py / test_laser_pipeline.py` | 数值边界、保存回读及小型 ETH3D 文件端到端测试 |

## 3. 先到相机坐标，再计算像素

当前原始点在扫描仪局部坐标系，所以先组合：

```text
T_camera_from_scan = T_camera_from_world @ T_world_from_scan
```

每个分块执行：

```python
camera_points = source_points.astype(np.float64) @ R.T + t
```

所有点坐标及平移均为米。拒绝源坐标系不匹配、非法旋转/齐次矩阵、错误单位和非法分块大小。
先剔除原始非有限 XYZ 和输入掩码无效点，再转换坐标；随后剔除转换后非有限 XYZ 和 Z<=0。
不能在转换前直接按原扫描的 Z 正负过滤，因为扫描 Z 不是相机 Z。

对剩余点计算针孔投影：

$$u=f_xX_c/Z_c+c_x,\qquad v=f_yY_c/Z_c+c_y.$$

深度使用相机 Z，区别于点到相机光心的欧氏距离。
ETH3D 读取器已经将 cx/cy 减去 0.5，投影阶段直接使用内部 K，不再减一次。
公式依据见 [ETH3D PINHOLE 说明](https://www.eth3d.net/documentation#camera-models)。

## 4. 像素范围和取整规则

内部像素坐标以左上像素中心为 (0,0)，u 为列、v 为行。
连续坐标的可栅格化范围为：

```text
-0.5 <= u < W-0.5
-0.5 <= v < H-0.5
```

然后使用：

```python
iu = np.floor(u + 0.5).astype(np.int64)
iv = np.floor(v + 0.5).astype(np.int64)
```

代码再次核对整数索引范围。越界点丢弃，不夹到图像边缘。
例如宽为 3，u=-0.5 进入第 0 列，u=0.5 进入第 1 列，u=2.5 被排除。
不用 Python/NumPy 默认 round，避免半整数舍入行为不同。
所有浮点坐标先检查有限性和范围，再转换成整数。

## 5. 同像素冲突和原始点编号

z-buffer 对同一像素只保留最小正 Z；Z 完全相等时保留输入点数组中行号最小的点。
这条规则在同一分块和不同分块之间一致。

每块先用 `np.lexsort((原始行号, Z, 像素编号))` 排序。
lexsort 最后一个键为主键，因此优先按像素分组，再按深度和原始行号排序。
每个像素取第一项后，与已经保存的全局 z-buffer 比较并更新。
参考 [NumPy lexsort](https://numpy.org/doc/1.26/reference/generated/numpy.lexsort.html)。

输入 PLY 的顶点排列不被删除或重排。最终 point_indices 保存原始输入数组的零起始行号，
不是过滤后编号，也不是点云像素数量。完整 ETH3D 示例中，它就是原始 PLY 顶点行号。
默认每次处理 200000 个点，避免额外生成完整的相机坐标点云副本。

## 6. 数值输出与图像输出

`ProjectionResult` 的三个数组均为原图 H×W：

| 字段 | dtype | 有效像素 | 无效像素 |
|---|---|---|---|
| depth_m | float64 | 正的米制相机 Z | NaN |
| valid_mask | bool | True | False |
| point_indices | int64 | 原输入点行号 | -1 |

构造和保存时会检查这些约定。缺失深度不写成 0，也不通过填孔来制造数值。

默认目录：`outputs/eth3d/view_1/` 或 `view_2/`。

| 文件 | 内容 |
|---|---|
| `projection.npz` | 完整精度 depth_m、valid_mask、point_indices；`allow_pickle=False` 读取 |
| `rgb_source.png` | 原图解码后的 uint8 RGB，无损 PNG 副本 |
| `projected_rgb.png` | 获胜激光点的自带颜色，未命中像素为黑色 |
| `rgb_overlay.png` | 原 RGB 与投影点颜色混合；未命中像素不变 |
| `depth_color.png` | 相机 Z 的 turbo 伪彩图，缺失为黑色 |
| `depth_colorbar.png` | 深度颜色与米制 Z 的对应色条 |
| `depth_overlay.png` | 将深度颜色叠到原 RGB，辅助观察轮廓及深度层次 |
| `valid_mask.png` | 可视掩码，有效 255、无效 0 |
| `comparison.png` | 带标题的原图/激光投影/叠加三联预览 |
| `summary.json` | 图像、内参、完整矩阵链、过滤计数、深度范围、显示参数和文件列表 |

原尺寸 PNG 与三个数值数组不缩放。三联预览每栏最多宽 1200 像素，只为方便查看。
深度颜色默认使用有效 Z 的 1%—99% 分位区间，超出部分只裁剪显示颜色，数值数组不变。
`summary.json` 同时保存真实 Z 最小/最大值和显示颜色范围，不能把两者混为一谈。
相同输出目录中的同名文件会覆盖；比较不同参数时使用不同 `--output-dir`。

## 7. 用户手动操作

### 7.1 环境与测试

在 Anaconda PowerShell Prompt 中执行：

```powershell
conda activate si3d
Set-Location 'D:\SJTU\Study\CVL\SI-3D\SI3D'
python -m pytest tests/test_projection.py tests/test_projection_acceptance.py tests/test_projection_output.py tests/test_laser_pipeline.py -q
python -m pytest -q --junitxml=outputs/checks/tests.xml
```

原来跳过的 z-buffer 验收已经启用。安装完整依赖的当前 si3d 环境应实际执行这些检查，
不要再把“投影尚未实现”当作跳过原因；本次记录为 216 项全部通过，没有跳过项。
测试临时目录继续使用工程内 `.pytest_tmp/`。

### 7.2 先验证手算样例

```powershell
python examples/hand_calculations.py
```

预期反投影为 `[0.4,0.2,2] m`、恢复像素为 `(420,290)`、同像素深度 `[3,2,2]` 保留 Z=2 的原始第 1 行。
详见 [第 11 步说明](11_hand_calculations_tests.md)。

### 7.3 投影真实视角 1

```powershell
python examples/laser_to_rgb.py --frame-id 1 --show
```

脚本会打印读取完整扫描、投影、保存等阶段。完成后显示已保存的三联预览。
原图应为 DSC_0634.JPG，尺寸应为 6220×4141，相机系应为 eth3d_pipes_camera_1。
关闭窗口后可以打开原尺寸的 `rgb_overlay.png` 和 `depth_overlay.png` 放大检查。

重点比较灰色柜子的直边、黑色管道的弯头与轮廓、橙色板边缘。
只有“矩阵正逆误差很小”不足以证明与照片对齐，本步需要观察这些独立几何轮廓。
本次实际运行的有效像素数和深度范围见文末验收记录。

### 7.4 投影视角 2

```powershell
python examples/laser_to_rgb.py --frame-id 2 --show
```

应使用 DSC_0635.JPG 和 eth3d_pipes_camera_2，并保存到单独的 view_2 目录。
两视角共享同一原始扫描，但图像投影应分别随相机位姿变化。

### 7.5 可选参数与通用入口

```powershell
python examples/laser_to_rgb.py --frame-id 1 --overlay-alpha 0.4 --output-dir outputs/eth3d/cases/view_1_alpha04
python examples/laser_to_rgb.py --frame-id 1 --chunk-size 100000 --output-dir outputs/eth3d/cases/view_1_chunk100k
python -m si3d run --config configs/eth3d.yaml
```

alpha 只改变叠加外观。chunk-size 只改变分块计算大小，应不改变深度、掩码与点索引。
通用 run 入口按配置默认 IMAGE_ID 运行；多视角使用上述独立示例的 --frame-id。

## 8. 手动查看深度和原始点索引

将以下整段粘贴到工程根目录的 PowerShell：

```powershell
@'
from pathlib import Path
import json
import numpy as np

root = Path("outputs/eth3d/view_1")
report = json.loads((root / "summary.json").read_text(encoding="utf-8"))
with np.load(root / "projection.npz", allow_pickle=False) as data:
    depth, mask, indices = data["depth_m"], data["valid_mask"], data["point_indices"]
    print("Array shapes:", depth.shape, mask.shape, indices.shape)
    print("Array dtypes:", depth.dtype, mask.dtype, indices.dtype)
    print("Valid pixels:", int(mask.sum()))
    print("True Z range / m:", depth[mask].min(), depth[mask].max())
    assert np.isnan(depth[~mask]).all()
    assert (indices[~mask] == -1).all()
    assert ((indices[mask] >= 0) & (indices[mask] < report["source_point_count"])).all()
    # 选一个确有深度的像素；数组索引顺序为 [v,u]。
    v, u = np.argwhere(mask)[0]
    print("Example pixel (u,v):", (int(u), int(v)))
    print("Camera Z / m:", float(depth[v,u]))
    print("Original PLY vertex row:", int(indices[v,u]))
print("Saved numerical depth/index conventions checked.")
'@ | python -
```

深度数值分析使用 NPZ；PNG 为显示用途。mask 中没有深度的位置保持缺失，不当成零距离。

## 9. 遮挡能力的范围与完成标准

本实现为同像素离散点 z-buffer：多个点占据同一像素时剔除较远者。
前景采样有孔时，后方点可能落入邻近的空像素；本实现没有三角网格、点面片或连续表面遮挡模型。
因此局部空洞或穿透需要结合扫描覆盖和采样密度判断，不能将所有像素命中都称为真实可见表面。
ETH3D 官方还提供用于更完整遮挡处理的数据，参见 [官方说明](https://www.eth3d.net/documentation)。

本步验收需要：自动测试通过、两个真实视角生成全部文件、原始行号与缺失值正确、
照片与激光投影主要轮廓对齐。本次证据和实际验收结论记录如下。

## 10. 本次实际验收记录

2026-11-30 用户保存的 [历史测试 XML](../outputs/checks/history/tests_20261130.xml) 包含 216 项，
全部通过，0 失败、0 错误、0 跳过，包含当前的跨分块 z-buffer、Z 与欧氏距离区分、
刚体变换和 ETH3D 变换链测试。
[手算 JSON](../outputs/checks/hand_calculations/hand_calculations.json) 中的明确样例全部通过。

| 视角 | 完整输入点数 | 有效像素数 | 像素覆盖率 | 相机 Z 范围 / m | 同像素淘汰候选数 |
|---|---:|---:|---:|---|---:|
| 1 / DSC_0634.JPG | 24253058 | 2605891 | 10.12% | 1.478167–3.003429 | 57479 |
| 2 / DSC_0635.JPG | 24253058 | 2466915 | 9.58% | 1.528525–2.533458 | 10943 |

现有两组 NPZ 已只读核对：三个数组均为 4141×6220，dtype 分别为 float64/bool/int64；
有效深度有限且为正，无效位置为 NaN/False/-1；点索引在原始输入点数范围内，
数组中的有效像素数和深度范围与各自 summary.json 一致。

已查看 [视角 1 三联图](../outputs/eth3d/view_1/comparison.png) 与
[视角 2 三联图](../outputs/eth3d/view_2/comparison.png)，柜子、管道和橙色板主要轮廓对应可辨。
这是定性图像核对，尚未计算独立的真实像素对应误差。
单独的激光投影在缩小预览中偏暗：只有约 10% 像素有点，其余为黑色背景，缩放时会稀释点的亮度。
可用原尺寸 projected_rgb.png、depth_overlay.png 和 valid_mask.png 辅助观察。

两个基准视角保存的 overlay_alpha 均为 0.65。
用户另已完成 view_1_alpha04 和 view_1_chunk100k 参数对照，现已只读核查：

- alpha=0.4：projection.npz 与基准逐字节一致，两种叠加图逐像素符合新的混合公式。
- chunk_size=100000：projection.npz 及全部 PNG 与默认 200000 分块结果逐字节一致。

本次还将两个视角合计 5072806 个保留点逐一回查原始扫描 PLY，
重算像素不一致数为 0，重算相机 Z 与保存深度的最大差为 0 m。
全部核查方法、最近深度抽查范围、显示效果与结论见
[第二周关键输出核查记录](audits/geometry_20261130.md) 和
[核查 JSON](../outputs/checks/geometry_audit_20261130.json)。
