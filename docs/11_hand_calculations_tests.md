# 11. 可手算的验证样例与边界测试

代码和测试已补齐，原 z-buffer 跳过标记已移除。手算脚本的既有通过记录保存在
`outputs/checks/hand_calculations/`；2026-11-30 的历史测试为 216 项通过，
最新用户测试记录为 [221 项全部通过](../outputs/checks/tests.xml)。投影结果位于 `outputs/eth3d/`。

## 1. 测试怎样覆盖前面各步

| 检查项 | 测试文件/入口 | 检查内容 |
|---|---|---|
| 反投影 | `test_backprojection.py`、`test_projection_acceptance.py` | 内参、行列顺序、原始深度乘换算系数 |
| 刚体变换 | `test_rigid_transforms.py` | 已知旋转和平移，单点与批量，法向及属性 |
| 逆变换 | 同上 | `R.T`、`-R.T @ t`、恢复源坐标 |
| 变换链 | 同上、`test_eth3d_transform_chain.py` | 顺次执行与组合，局部/全局两种输入 |
| 正反投影 | `test_projection.py` | 反投影后返回原像素，深度一致 |
| 单位 | `test_backprojection.py`、`test_projection.py` | raw=2000、scale=0.001 与 raw=2、scale=1 等价 |
| 同像素遮挡 | `test_projection.py`、原 z-buffer 验收 | 最小 Z、相等深度最早原始行号、跨分块冲突 |
| 无效输入 | `test_projection.py` | NaN/Inf、Z<=0、越界、掩码、空输入、坐标系/单位错误 |
| 栅格边界 | 同上 | -0.5 下边界、W-0.5 上边界、floor(uv+0.5)、不夹边 |
| 独立参照 | 同上 | 固定种子的随机点与逐点标量参考 z-buffer 对照 |
| 保存与显示 | `test_projection_output.py` | 原始点颜色、alpha、无效像素不变、浮点回读、PNG 掩码 |
| 端到端 | `test_laser_pipeline.py` | 微型 PLY/MLP/COLMAP/图像文件经过完整流程，含 CLI run |

## 2. 手算反投影：由像素找到三维点

设：

```text
fx = fy = 500 px
cx = 320 px, cy = 240 px
u = 420, v = 290
原始深度 = 2000，depth_to_m = 0.001 m/单位
```

先将深度转为米：`Z = 2000 × 0.001 = 2 m`。
像素距主点的偏移为 `(100,50) px`，所以：

```text
X = (420-320) × 2 / 500 = 0.4 m
Y = (290-240) × 2 / 500 = 0.2 m
Z = 2 m
```

得到 `(0.4,0.2,2.0) m`。数组访问使用 `depth[290,420]`，不是 `[420,290]`。
这是相机 X 向右、Y 向下、Z 向前约定下的坐标。

## 3. 手算投影：由三维点返回像素

```text
u = 500 × 0.4 / 2 + 320 = 420
v = 500 × 0.2 / 2 + 240 = 290
```

取整后仍是第 290 行、第 420 列。输出深度为 Z=2 m。
该点距光心的距离约为 2.049 m，但那是欧氏距离，不写进本步的 Z 深度图。

## 4. 手算旋转、平移和求逆

绕 Z 正向旋转 90°：

```text
R = [ 0 -1  0 ]      t = [1,2,3] m
    [ 1  0  0 ]
    [ 0  0  1 ]
```

源点 `(1,0,0)` 先变成 `(0,1,0)`，再加 t，得到 `(1,3,3)`。
逆运算是先减 t，再乘 R.T：

```text
R.T @ ([1,3,3] - [1,2,3]) = [1,0,0]
```

齐次逆矩阵中的平移因此为 `-R.T @ t = [-2,1,-3]`。
先旋转后平移的总矩阵为 `T_translate @ T_rotate`。
交换顺序会得到不同结果，测试中另用 `(1,0,0) -> (-2,2,3)` 明确区分。

## 5. 手算 z-buffer 与原始行号

三个点在同一条像素射线上：

| 原始输入行号 | 相机点 / m | 投影像素 | Z / m |
|---|---|---|---|
| 0 | `(0.6,0.3,3)` | `(420,290)` | 3 |
| 1 | `(0.4,0.2,2)` | `(420,290)` | 2 |
| 2 | `(0.4,0.2,2)` | `(420,290)` | 2 |

第 290 行、第 420 列应保存：

```text
depth_m[290,420] = 2.0
valid_mask[290,420] = True
point_indices[290,420] = 1
```

近点战胜远点，等深度时原始行号 1 战胜 2。原始行号使用零起始编号。
将分块大小设为 1 后，各点分属不同分块，结果仍必须一致。

## 6. 边界规则怎样讲清楚

以 3×3 图像、fx=fy=1、cx=cy=0、Z=1 为例：

| 连续 u | 处理结果 |
|---|---|
| -0.501 | 越界丢弃 |
| -0.5 | `floor(0)=0`，第 0 列 |
| 0.5 | `floor(1)=1`，第 1 列 |
| 1.5 | `floor(2)=2`，第 2 列 |
| 2.499 | 第 2 列 |
| 2.5 | 到达排除的上边界，丢弃 |

NaN/Inf 先排除，不参与整数转换；Z<=0 在相机坐标中排除。
零点数输入返回全 NaN 深度、全 False 掩码和全 -1 索引，而不是伪造的零深度图。

## 7. 用户手动执行和留存证据

在工程根目录、si3d 环境执行：

```powershell
python -m pytest tests/test_projection.py tests/test_projection_acceptance.py tests/test_projection_output.py tests/test_laser_pipeline.py -q
python -m pytest -q --junitxml=outputs/checks/tests.xml
python examples/hand_calculations.py
```

预期手算脚本输出的关键内容为：

```text
Backprojection: (u,v)=(420,290), raw=2000, s=0.001 -> XYZ=[0.4,0.2,2.0] m
Forward projection: XYZ=[0.4,0.2,2.0] m -> pixel=(420,290), Z=2 m
Rigid transform: [1,0,0] -> [1.0,3.0,3.0]; inverse -> [1.0,0.0,0.0]
Z-buffer: same pixel, Z=[3,2,2] -> Z=2, original point index=1
```

既有手算记录为 `outputs/checks/hand_calculations/hand_calculations.json`，最新用户测试 XML 为 `outputs/checks/tests.xml`。
原有 z-buffer 验收现在实际执行，不能继续以“尚未实现”为由跳过。
真实数据的照片/点云轮廓对齐仍需按 [第 10 步](10_laser_projection.md) 检查，
合成数值测试通过不能替代独立的实际标定观察。

## 8. 汇报时的讲述顺序

1. 先说明所有几何长度和平移统一为米，深度原始编码通过显式系数换算。
2. 用 `(420,290), 2000, 0.001` 手算得到 `(0.4,0.2,2)`。
3. 反向代回投影公式，得到原像素，说明 u 是列、v 是行。
4. 用绕 Z 旋转 90° 再平移说明矩阵顺序和逆平移为什么是 `-R.T @ t`。
5. 用三点同像素例子说明 z-buffer、等深度规则和原始点索引。
6. 展示一个 Z<=0 或越界点被排除的边界案例。
7. 展示真实 ETH3D 三联图，指出柜子、弯管、板边的对应；区分代数一致性与实际视觉对齐。

本节数值已由用户执行的手算脚本确认，见
[手算 JSON](../outputs/checks/hand_calculations/hand_calculations.json) 和
[完整测试 XML](../outputs/checks/history/tests_20261130.xml)。真实图像轮廓核对记录见第 10 步文档。
