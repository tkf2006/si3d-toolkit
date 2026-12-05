# 08. 刚体变换、逆变换与变换链

代码已实现；用户已运行合成示例并提供变换前后截图，保存的数值记录已核对。
相关自动测试已纳入最近一次用户完整测试记录：221 passed，0 failures/errors/skipped，见
[测试 XML](../outputs/checks/tests.xml)。

## 坐标约定与独立接口

统一采用列向量公式 `p_target = R @ p_source + t`，齐次矩阵为 `[R,t;0,1]`。
`RigidTransform` 的 source_frame/target_frame 定义方向，平移和点均用米。
构造和使用时检查 4×4 尺寸、有限值、最后一行、`R.T @ R = I` 和 `det(R) = +1`。
长度的实际单位仍须由调用者根据来源正确声明，数值校验不能识别被错误标成米的毫米数值。

| 接口 | 功能 |
|---|---|
| `transform_points(points, transform, source_frame=..., unit=...)` | `(3,)` 单点或 `(N,3)` 数组，输出新 float64 数组 |
| `transform_point_cloud(data, transform)` | 同时处理点、法向、属性、坐标系与历史 |
| `invert_transform(transform)` | `R_inv=R.T`，`t_inv=-R.T @ t`，交换源/目标名称 |
| `compose_transforms(first, second)` | 先 first 后 second，矩阵为 `second.matrix @ first.matrix` |
| `compose_transform_chain(steps)` | 按传入顺序串联多个变换；空链报错 |

NumPy 按行存点，所以等价批量写法为 `points @ R.T + t`。
实现每次处理至多 200000 点，避免大扫描的整块临时 float64 副本。
单点接口拒绝非有限坐标；点云接口保留原始行号，将非有限 XYZ 行置为 NaN 并标为无效，
不会删除这些行或改变颜色、强度等属性的顺序。法向只执行 `normals @ R.T`。

## 原始深度与变换记录

`SpatialData.transforms` 保留已有标定，不能把它当作“已经全部执行”。
`metadata.transform_history` 按执行顺序记录实际使用的变换、矩阵和来源。
同一标定不会重复加入标定列表，但重复执行会留下独立历史；源坐标系检查可拒绝直接重复套用。

对第 7 步输出的 RGB-D 点云，变换函数返回只含点几何的对象：

- 输出 `coordinate_frame` 更新为目标坐标系。
- 原始 depth 继续留在输入对象，输出 depth/depth_to_m/depth_semantics 为 None。
- `detached_depth_context` 保存原深度的坐标系、形状、尺度和语义。
- 通过 `pixel_uv` 将深度尺寸的 mask/confidence 提取成逐点属性；缺少映射则明确报错。
- 原图、内参和像素映射继续关联原相机，不因点换坐标就被改称为目标相机图像。

## 手动运行与预期结果

在工程根目录、已有 si3d 环境执行：

```powershell
python -m pytest tests/test_rigid_transforms.py tests/test_point_cloud_output.py -q
python examples/rigid_transforms.py
python examples/rigid_transforms.py --show
```

示例使用绕 Z 正向旋转 90°，随后平移 `[1,2,3] m`。
独立手算点 `[1,0,0]` 应变为 `[1,3,3] m`；求逆后恢复原点坐标。
程序要求顺次执行与组合矩阵的差异、变换后求逆的恢复误差均不超过 1e-12 m。

默认生成 `outputs/checks/rigid_transforms/source.{ply,npz,json}`、
`target.{ply,npz,json}` 和 `transform_checks.json`。
合成点云为六个彩色面及已知法向，便于检查逐点颜色与方向。

`--show` 首先显示源坐标中的立方体。关闭第一个窗口后，显示目标坐标中的同一批点：
目标轴在 `[0,0,0]`，源轴在目标系中的原点为 `[1,2,3]`，方向按 R 旋转。
这里是在不同坐标表示之间切换；没有把两个不同坐标系中的点直接叠在一起。

## 已记录的示例结果

来源为用户保存的 [transform_checks.json](../outputs/checks/rigid_transforms/transform_checks.json)，
以及 [变换前](../outputs/checks/rigid_transforms/before.png)、
[变换后](../outputs/checks/rigid_transforms/after.png) 截图。

| 检查项 | 结果 |
|---|---|
| 合成点数 | 2646 |
| 手算点 | `[1,0,0] -> [1,3,3] m` |
| 顺次执行与组合矩阵最大差异 | 0 m |
| 逆变换恢复最大误差 | 2.220446049250313e-16 m |
| 点云文件 | source/target 的 PLY、NPZ、JSON 均已保存 |

示例数值和坐标轴显示符合预期，相关 pytest 已在最新完整测试中通过。
