# SI3D 统一数据对象、坐标与单位约定

版本：v0.1；制定日期：2026-11-24；合并更新：2026-11-25。

本文件统一规定数据对象字段，以及后续读取、变换、投影、配准、拟合与评价接口
共同遵守的坐标、单位和数据表达规则。数据类定义在 `src/si3d/core/models.py`，
数据对象 v0.1 已实现创建时校验。后续实现以本文件为统一依据。
当前数值算法仍为接口模板；本文的公式和手算示例不是已运行的实验结果。

## 1. 约定速查

| 项目 | SI3D 内部约定 |
|---|---|
| 像素坐标 | `(u,v)`，u 向右为列，v 向下为行，单位 px |
| 像素原点 | 左上像素中心为 `(0,0)`；数组访问为 `image[v,u]` |
| 相机坐标 | 光心为原点，X 右、Y 下、Z 前，右手坐标系 |
| 世界坐标 | 当前场景的固定参考系，采用来源给出的原点和方向 |
| 几何长度和平移 | 米，`unit="m"` |
| 深度字段 | 原始数值编码 + `depth_to_m` + `depth_semantics` |
| 内参 | 无畸变、零 skew 的 PINHOLE K；采用上述内部像素原点 |
| 数学点向量 | 列向量；三维点为 3×1，齐次点为 4×1 |
| 变换方向 | `T_target_from_source` 把 source 坐标表示转换到 target |
| 点云数组 | `(N,3)` 按行存点；批量计算写为 `points @ R.T + t` |

“内部统一”由读取适配器在输入边界完成。原始文件、原始参数和转换依据必须保留；
同一项转换只执行一次，后续模块不能凭经验再次乘尺度、翻轴或取逆。

## 2. 三种坐标分别是什么

### 2.1 像素坐标：这个点落在图像哪里

像素坐标 $(u,v)$ 描述图像中的二维位置，不直接表示三维空间距离。

- $u$ 是横坐标，向右增加，对应数组的列。
- $v$ 是纵坐标，向下增加，对应数组的行。
- 连续投影位置可以是小数；数组行列索引才是整数。
- `depth[290,420]` 对应像素 $(u,v)=(420,290)$，不要反过来。

SI3D 规定左上像素中心为 $(0,0)$。
宽 W、高 H 的像素中心整数范围是 $u=0,\ldots,W-1$、
$v=0,\ldots,H-1$。

把连续投影位置写入离散图像时，采用最近像素规则：

$$
i_u=\lfloor u+0.5\rfloor,\qquad
i_v=\lfloor v+0.5\rfloor.
$$

相应的像素覆盖范围是 $-0.5\leq u<W-0.5$、
$-0.5\leq v<H-0.5$。先确认坐标有限，再按此范围及最终整数索引过滤；
不把越界点强行夹到边缘像素。半整数冲突按上述 floor 公式处理，
不依赖不同语言默认 round 的舍入方式。

### 2.2 相机坐标：这个点相对当前相机在哪里

相机坐标 $\mathbf p_c=(X_c,Y_c,Z_c)^\mathsf T$ 的原点是相机光心。

- $X_c>0$：在相机右边。
- $Y_c>0$：在相机下方。
- $Z_c>0$：在相机前方，沿光轴向前。

例如 $(0.4,0.2,2.0)^\mathsf T\,\mathrm m$ 表示：
右侧 0.4 m、下方 0.2 m、光轴方向前方 2 m。
其到光心的直线距离通常大于 2 m。

只有相机坐标中的正 $Z_c$ 才能用于当前相机的正向针孔投影。
世界坐标的 Z 分量不能直接当作当前相机深度。

相机坐标系属于具体传感器和采集帧。相机移动后，不同帧里的同一组数值
不代表同一个物理位置，合并前需要明确的帧间变换。

### 2.3 世界坐标：让多个视角使用一个固定参照

世界坐标 $\mathbf p_w$ 是某个场景选定的固定参考系。
同一个静止点可以有固定的世界坐标，却在不同相机中有不同相机坐标。

世界原点可以是某一扫描位置、第一帧相机位置，或数据集指定的参考位置。
它不自动等于 GPS 坐标，也不要求 Y 向下或 Z 向前。
SI3D 保留来源世界坐标轴方向，并记录来源。

每个场景独立管理世界坐标。Redwood、ETH3D 和 XYZ-IBD 不因为都使用米
就自动共享坐标系；没有明确变换时，不能直接叠加不同来源的点。

`coordinate_frame` 必须结合数据集、场景、传感器和帧标识解释。
读取器在处理多个活动相机帧时，应形成明确的帧名称，
例如 `redwood_primesense_camera_00000` 与 `redwood_primesense_camera_00001`。
当前单样例配置中的短名只在该配置给定的来源/帧上下文中使用。

## 3. 相机内参的含义

对于本阶段使用的无畸变、零 skew 针孔相机：

$$
K=
\begin{bmatrix}
f_x & 0 & c_x\\
0 & f_y & c_y\\
0 & 0 & 1
\end{bmatrix}.
$$

| 参数 | 含义 | 单位 |
|---|---|---|
| $f_x$ | 水平方向的有效焦距，控制 $X_c/Z_c$ 到横向像素偏移的比例 | px |
| $f_y$ | 垂直方向的有效焦距，控制 $Y_c/Z_c$ 到纵向像素偏移的比例 | px |
| $c_x$ | 光轴与图像平面交点的横坐标，即主点横坐标 | px |
| $c_y$ | 主点纵坐标 | px |

$f_x,f_y$ 不是直接填写镜头标签上的毫米焦距。
主点通常接近图像中心，但必须读取真实标定，不用图像中心代替。

相机点投影到图像：

$$
u=f_x\frac{X_c}{Z_c}+c_x,\qquad
v=f_y\frac{Y_c}{Z_c}+c_y,\qquad Z_c>0.
$$

也可写为 $Z_c[u,v,1]^\mathsf T=K[X_c,Y_c,Z_c]^\mathsf T$。
内参说明相机坐标到像素的关系；相机在世界中的位置和朝向由外参说明。

K 必须与正在使用的图像尺寸、去畸变版本和像素原点匹配。
若后续裁剪或缩放图像，应先明确实际二维坐标映射 A，再相应使用 $K'=AK$；
当前阶段不对原始图像做这些操作。

### 3.1 ETH3D/COLMAP 的半像素转换

ETH3D 多视角文档规定 $(0,0)$ 为图像左上角，左上像素中心是 $(0.5,0.5)$。
SI3D 采用中心为 $(0,0)$ 的约定，因此输入边界需：

$$
u_{\mathrm{internal}}=u_{\mathrm{source}}-0.5,\qquad
v_{\mathrm{internal}}=v_{\mathrm{source}}-0.5,
$$

$$
c_{x,\mathrm{internal}}=c_{x,\mathrm{source}}-0.5,\qquad
c_{y,\mathrm{internal}}=c_{y,\mathrm{source}}-0.5.
$$

$f_x,f_y$、图像内容和三维外参不因这个二维原点平移而改变。

pipes 样例的原始主点是 $(3119.2,2057.75)$，
按本约定得到内部主点 $(3118.7,2057.25)$。
`configs/eth3d.yaml` 的 `camera.K_source` 保存原值，
`camera.K` 表达转换后的内部目标值。
原始 cameras.txt 与数据索引中的标定值保持不变。

读取器实现时必须明确选择：
从原标定读取并做一次转换，或直接使用已经转换的内部 K。
不能对内部 K 再减一次 0.5。当前只是把规则写入配置，读取器仍待实现。

## 4. 深度 Z 与到光心的距离 r

两种量都可以用米表示，但物理含义不同。

| 语义 | `depth_semantics` | 定义 |
|---|---|---|
| 光轴深度 | `"z"` | 相机坐标中的 $Z_c$ |
| 射线距离 | `"range"` | $r=\sqrt{X_c^2+Y_c^2+Z_c^2}$ |

图像中心附近二者可能接近，偏离光轴后通常不同。
不能根据 PNG 类型、16 位存储或变量名叫 depth 就判断其语义；
读取器必须依据来源文档、传感器定义或标定说明记录判断依据。

令

$$
x_n=\frac{u-c_x}{f_x},\qquad
y_n=\frac{v-c_y}{f_y}.
$$

若原始值表示光轴深度：

$$
Z_c=d_{\mathrm{raw}}\,s,\qquad
\mathbf p_c=Z_c[x_n,y_n,1]^\mathsf T,
$$

其中 $s=\texttt{depth\_to\_m}$，单位为“米/原始数值单位”。

若原始值表示射线距离，则：

$$
r=d_{\mathrm{raw}}\,s,\qquad
Z_c=\frac{r}{\sqrt{1+x_n^2+y_n^2}}.
$$

这时要先换算 Z，不能直接套用 z-depth 的反投影。
本阶段 `backproject_rgbd` 的实现范围先限定为 `"z"`；
`"range"` 虽可在数据对象中表达，算法支持前应明确报错，不能自动当作 Z。

### 4.1 手算示例

取 $f_x=f_y=500$、$c_x=320$、$c_y=240$，
像素 $(420,290)$，原始光轴深度为 2000，尺度为 0.001 m/单位：

$$
Z_c=2.0\,\mathrm m,\quad
X_c=\frac{(420-320)\times2}{500}=0.4\,\mathrm m,\quad
Y_c=\frac{(290-240)\times2}{500}=0.2\,\mathrm m.
$$

此例只是公式说明，未执行脚本或数值测试。

## 5. 单位与换算依据

| 量 | 内部单位/表达 |
|---|---|
| 点坐标、平移、半径、体素、距离阈值、残差、RMSE | m |
| 像素、主点、有效焦距 | px |
| 旋转矩阵、单位法向、四元数分量 | 无量纲 |
| 函数未特别声明的旋转角 | rad；来源为度时显式换算并记录 |
| 时间戳 | s，并保留来源时基；未提供时留空 |
| 点颜色 | RGB，归一化浮点 [0,1]；原图保留原始编码 |
| 灰度、强度、置信度 | 保留来源定义，不擅自当作米或归一化置信度 |

`SpatialData.unit="m"` 约束度量几何；它不表示原始 depth 数组已经是米。
原始深度和米制点云应明确分开：
`depth` 保存原始编码，`depth_to_m` 保存转换因子，`points` 保存米制点。

| 当前来源 | 输入边界的处理规则 | 换算依据 |
|---|---|---|
| Redwood 小样例 | 原始深度乘 0.001 得到 Z 的米值 | 官方样例深度单位为毫米 |
| ETH3D pipes | 点和平移按米；保留原始数值及扫描对齐来源 | ETH3D 数据/标定定义 |
| XYZ-IBD BOP 深度 | 每帧 `depth_scale / 1000` 为 `depth_to_m` | BOP depth_scale 先得到毫米 |
| XYZ-IBD BOP 平移 | 原始毫米平移乘 0.001，旋转矩阵不缩放 | BOP 位姿单位定义 |

XYZ-IBD 的默认 Photoneo 帧 `depth_scale=0.1`，故 `depth_to_m=0.0001`。
其他传感器或帧仍逐项读取，不能把这个样例值写死为全数据集常量。

Open3D 常用的 `depth_scale` 是除数，即 `z=raw/depth_scale`；
SI3D 的 `depth_to_m` 是乘数。对原始输入二者互为倒数。
若交给后端的数组已经变成米，就应按后端定义声明为米，
不能再次使用原始尺度重复换算。数值相近或字段同名不代表含义相同。

源信息通过原始文件和 `SpatialData.metadata` 保留：

| 建议键 | 内容 |
|---|---|
| `original_length_unit` / `original_to_m` | 原始点坐标单位与到米的乘数 |
| `original_translation_unit` / `translation_to_m` | 外参平移单位与到米的乘数 |
| `unit_conversion_source` / `depth_scale_source` | 文档、文件路径及具体字段/帧 |
| `source_K` / `source_pixel_origin` | 转换前内参和原像素约定 |
| `pixel_origin` / `pixel_offset_to_internal` | 内部原点及二维转换偏移 |
| `normalizations_applied` | 实际已执行的换算记录；未执行不能标记为已应用 |

数据对象会为原始长度单位、到米的乘数、换算依据，以及存在深度时的原始深度单位和
深度尺度依据补上 `None` 与缺失说明；不会自动填入尺度、执行换算或生成标定。
构造含深度的对象时，`depth_to_m` 和 `depth_semantics` 必须已知，否则立即报错。
标定、位姿和原始单位依据仍可缺失；依赖这些信息的函数必须明确拒绝处理，
不能通过默认 K、单位矩阵或猜测来源单位补齐。

## 6. 列向量与刚体变换方向

三维点与齐次点分别记为：

$$
\mathbf p_s=[X_s,Y_s,Z_s]^\mathsf T,\qquad
\bar{\mathbf p}_s=[X_s,Y_s,Z_s,1]^\mathsf T.
$$

本项目只采用以下命名和方向：

$$
T_{\mathrm{target\_from\_source}}=
\begin{bmatrix}
R & \mathbf t\\
\mathbf0^\mathsf T & 1
\end{bmatrix},\qquad
\bar{\mathbf p}_t=T_{\mathrm{target\_from\_source}}\bar{\mathbf p}_s.
$$

等价的非齐次形式为 $\mathbf p_t=R\mathbf p_s+\mathbf t$。
R 是 3×3 的旋转矩阵，t 是目标坐标系中以米表达的平移。
R 满足 $R^\mathsf T R=I$、$\det R=+1$；同一刚体变换不含缩放。

`T_camera_from_world` 表示世界到相机；
`T_world_from_camera` 表示相机到世界，二者互为逆。
单独叫 pose 或 extrinsic 不足以说明方向，必须保留 source/target。

若 $\mathbf p_c=R\mathbf p_w+\mathbf t$，
相机光心在世界中的位置是 $-R^\mathsf T\mathbf t$，
不能直接把这条 world-to-camera 变换中的 t 当作相机世界位置。

### 6.1 求逆与组合

$$
T_{\mathrm{source\_from\_target}}=
\begin{bmatrix}
R^\mathsf T & -R^\mathsf T\mathbf t\\
\mathbf0^\mathsf T & 1
\end{bmatrix}.
$$

已知 A→B 和 B→C：

$$
T_{\mathrm{C\_from\_A}}
=T_{\mathrm{C\_from\_B}}T_{\mathrm{B\_from\_A}}.
$$

与接口 `compose_transforms(first,second)` 对应：
先 first 后 second，输出矩阵为 `second.matrix @ first.matrix`；
`first.target_frame` 必须与 `second.source_frame` 指向同一个物理坐标系。

对 ETH3D 原始扫描：

$$
T_{\mathrm{camera\_from\_scan}}
=T_{\mathrm{camera\_from\_world}}
 T_{\mathrm{world\_from\_scan}}.
$$

右边第一项来自 images.txt，第二项来自扫描的 scan_alignment.mlp。
原点云未应用该扫描对齐；后续读取/变换模块不得漏用或重复使用。

### 6.2 NumPy 存储不改变数学约定

单个数学点是列向量，点云存储仍采用 `(N,3)` 的逐行布局：

```python
# 仅展示等价写法；不是本次要运行的程序
points_target = points_source @ R.T + t
normals_target = normals_source @ R.T
```

法向没有平移项。点云数组的逐行布局、一维文件参数的行/列优先序，
以及数学上的列向量约定是三件不同的事。
Redwood JSON 的 intrinsic_matrix 按列优先读取；
BOP 的 cam_K 按行优先读取；均转换成相同的二维 K 表达。

## 7. 与现有数据对象和接口的衔接

### 7.1 数据对象与字段

配置中的 `dataset.name` 选择适配器。通用 `point_cloud` 配置还要求
`dataset.source_id` 指明真实来源，进入对象的 `DataSource.dataset`；
不要把通用文件格式当成传感器或数据集名称。

| 对象 | 关键字段与约定 |
|---|---|
| `DataSource` | 数据集、传感器、场景、帧、文件、版本、获取时间、许可依据 |
| `CameraIntrinsics` | 图像宽高、K、明确的相机模型、标定来源；初始范围为无畸变零 skew PINHOLE |
| `RigidTransform` | 4×4 矩阵、source_frame、target_frame、平移单位、变换来源 |
| `SpatialData` | 点/深度、RGB/灰度/强度、有效掩码、置信、法向、内参、变换列表、元数据 |
| `ProjectionResult` | 米制相机 Z 深度、有效掩码、原始点索引、相机坐标系 |
| `FitResult` | 模型参数、残差、内点、质量状态、输入数量、来源和配置元数据 |
| `RegistrationResult` | 源到目标的变换对象、Fitness、inlier RMSE、状态、元数据 |

上表配准变换的计算方向始终是 **target-from-source**，即源点变到目标坐标；
`RigidTransform` 中的字段是最终依据，不凭“pose”一词猜测方向。

`DataSource`、`CameraIntrinsics`、`RigidTransform`、`SpatialData` 都在
`__post_init__()` 中自动调用 `validate()`；创建失败统一抛出 `DataValidationError`。
修改数组或字段后需再次显式调用 `validate()`。对象可变，不监控数组的原地修改。
`from si3d import SCHEMA_VERSION` 返回 `"0.1"`，与软件包的开发版本号分开。
`ProjectionResult`、`FitResult`、`RegistrationResult` 仍是后续算法的结果模板，
不属于本次新增的自动校验范围；`valid=None`、`status="not_run"` 不表示成功。

#### 7.1.1 SpatialData 字段说明

构造时必填 `source`、`coordinate_frame`、`unit`，并至少提供 `points` 或 `depth`。
可选数组默认 `None`；字典和列表使用独立的 `default_factory`，对象之间不共享。
以下 H/W 指深度图尺寸，N 指点数。

| 字段 | 类型/形状 | 含义与检查 |
|---|---|---|
| `source` | `DataSource` | 数据来源；创建和重验时检查嵌套对象 |
| `coordinate_frame` | 非空字符串 | 几何数组所属坐标系；相机采用 X 右、Y 下、Z 前 |
| `unit` | `"m"` | 当前点坐标等度量几何的单位；其他值拒绝 |
| `points` | 实数数组 `(N,3)` / None | 米制 XYZ；允许显式空点云 `(0,3)` |
| `depth` | 实数数组 `(H,W)` / None | 非空的原始深度编码，保留 dtype 和数值 |
| `point_colors` | 浮点数组 `(N,3)` / None | 对应点的 RGB [0,1]；检查数量、范围及有限值 |
| `color_image` | 实数数组 `(Hc,Wc,3)` / None | 原始 RGB 图像；不自动归一化或转换 BGR |
| `gray_image` | 实数数组 `(Hg,Wg)` / None | 原始单通道灰度；不把 RGB 编码直接当二维灰度 |
| `intensity` | 实数数组 `(N,)` / None | 逐点强度，保留来源量纲；必须有 points |
| `normals` | 实数数组 `(N,3)` / None | 与点一一对应的法向；本阶段检查形状，不计算或归一化法向 |
| `valid_mask` | 布尔数组 / None | True 表示可用；深度对象为 `(H,W)`，纯点云为 `(N,)` |
| `confidence` | 实数数组 / None | 与 mask 相同形状；保留来源定义，不强制归一化到 [0,1] |
| `intrinsics` | `CameraIntrinsics` / None | 有深度时对应深度；否则对应附带图像；检查尺寸一致 |
| `transforms` | `list[RigidTransform]` | 默认 `[]`；每项有明确源/目标、米制平移与来源 |
| `depth_to_m` | 正的有限数 / None | `depth_m = depth.astype(float) * depth_to_m`；存在 depth 时必填 |
| `depth_semantics` | `"z"` / `"range"` / None | 光轴 Z 或光心射线距离；存在 depth 时必填，不自动互换 |
| `rgb_depth_registered` | bool / None | 仅在 RGB 与深度都存在时可设 bool；True 时检查尺寸一致 |
| `timestamp_s` | 有限数 / None | 秒制时间戳；时基保存在 metadata，帧/视角编号可替代时间戳 |
| `missing_fields` | `dict[str,str]` | 字段路径 → 非空缺失说明，如 `source.sensor`、`intrinsics` |
| `metadata` | `dict[str,Any]` | 原始单位、换算依据、编码、时基、原始标定、处理记录等 |

数值数组接受 NumPy 数组或可转换的规则数值序列；字符串、复数和布尔几何数组拒绝。
K 与变换矩阵保存为 float64，其余输入数组不隐式改变编码或单位。
点云与深度同时存在时，`valid_mask` 和 `confidence` **只对应深度**。
它们不能同时表达两套几何的有效性；需要分别追踪时拆成两个对象。

原始几何中的 0、负深度、NaN、Inf 可以保留供后续处理；
若显式提供 mask，标为 True 的深度必须有限且大于 0，标为 True 的点必须三坐标有限。
没有 mask 不等于全部有效；算法仍需核查来源无效编码、有限性和正深度。
置信度在有效位置必须有限，只有明确无效的位置允许 NaN/Inf；不从 mask 推造 confidence。
原始强度/法向等属性的进一步物理含义与质量检查留给对应算法。

RGB/深度尺寸相同不证明已配准，未知时保留 `rgb_depth_registered=None`。
灰度/深度配准状态用 `metadata.gray_depth_registered` 记录；
明确为 True 时同样检查灰度和深度尺寸。
独立附带图像时须有 `metadata.image_frame`；与深度未配准的图像也应注明自己的相机坐标系。
一个 `intrinsics` 不能代表两套不同相机标定，需要时分别建对象或保留单独的来源标定元数据。

#### 7.1.2 来源、相机和变换子对象

| 对象.字段 | 类型 | 含义 |
|---|---|---|
| `DataSource.dataset` | 非空 str，必填 | 真实数据集标识；合成样例必须明确标为 synthetic |
| `DataSource.sensor` | str / None | 传感器名称或型号 |
| `DataSource.scene` | str / None | 场景编号/名称 |
| `DataSource.frame_id` | str / None | 帧或视角编号，保留前导零；不伪造时间戳 |
| `DataSource.files` | tuple[str,...] | 相关原文件路径，默认 `()`；记录路径，不在对象中检查文件存在性 |
| `DataSource.version` | str / None | 已知发布版本；不以文件修改日期猜版本 |
| `DataSource.acquired_at` | str / None | 获取日期，建议 ISO 8601；未知保持空 |
| `DataSource.license_reference` | str / None | 许可文件或条款网址，不把软件许可当数据许可 |
| `DataSource.missing_fields` | dict[str,str] | 子对象内的缺失理由；合并到根对象时加 `source.` 前缀 |
| `CameraIntrinsics.width / height` | 正整数 | 此标定实际对应的图像宽/高 |
| `CameraIntrinsics.matrix` | float64 `(3,3)` | 有限 K；fx/fy>0，末行为 [0,0,1]，零 skew |
| `CameraIntrinsics.model` | `"PINHOLE"` | v0.1 只接收已去畸变的针孔模型 |
| `CameraIntrinsics.source` | 非空 str | 标定文件/字段或明确的合成定义 |
| `CameraIntrinsics.distortion` | 一维数组 / None | None 表示 PINHOLE 不使用畸变参数；提供时须为有限零向量 |
| `RigidTransform.matrix` | float64 `(4,4)` | 齐次刚体矩阵；有限、末行 [0,0,0,1]，R 正交且 det=+1 |
| `RigidTransform.source_frame` | 非空 str | 被变换坐标所属的源坐标系 |
| `RigidTransform.target_frame` | 非空 str | 结果坐标所属的目标坐标系 |
| `RigidTransform.unit` | `"m"` | 平移单位；不允许把毫米平移直接贴米标签 |
| `RigidTransform.provenance` | 非空 str | 外参/位姿来源及已做的换算；合成单位矩阵也需说明 |

相机主点不强制落在图像内部，避免误拒绝裁剪等合法标定。
本类检查表达是否满足契约，无法从数值证明传感器实际型号、标定正确性或物理配准关系。
K 的像素原点转换及外参平移换算由读取器显式完成，不在构造函数中暗中执行。

#### 7.1.3 元数据与缺失值

| metadata 键 | 内容 |
|---|---|
| `original_length_unit / original_to_m` | 原始点坐标或来源度量单位，以及该单位到米的乘数；不替代 depth_to_m |
| `unit_conversion_source` | 单位约定的文件、文档或合成定义 |
| `original_depth_unit / depth_scale_source` | 深度编码单位，以及 depth_to_m 的出处；可为“0.1 mm/raw count” |
| `depth_invalid_values` | 来源声明的无效编码列表；具体语义由后续读取器/算法处理 |
| `source_K / source_pixel_origin` | 换算前 K 与原始像素约定 |
| `pixel_origin / pixel_offset_to_internal` | 内部像素原点与实际已用偏移 |
| `original_translation_unit / translation_to_m` | 外参原始平移单位与到米乘数 |
| `image_frame / gray_depth_registered` | 附带图像的坐标系、灰度与深度的配准状态 |
| `timestamp_reference` | 时间戳时基，如设备启动时间、Unix epoch；未知保持 None 并说明 |
| `intensity_semantics / confidence_semantics` | 强度/置信的来源定义、量纲和范围 |
| `normalizations_applied` | 已经执行的单位、颜色、内参转换；未执行不能声称完成 |

`metadata.original_to_m` 若提供，必须是正的有限数；标准的单位和出处键若提供，必须是非空字符串。
例如原始深度一格为 0.1 mm，`original_to_m=0.001` 描述 mm→m，
而 `depth_to_m=0.0001` 描述 raw count→m，二者不可混用。

缺失标量/数组保持 `None`；缺少文件、位姿分别用 `()`、`[]` 表达。
调用者应传入具体缺失原因；未给原因时自动记录
`Not supplied by caller; the source-specific reason is not yet verified.`，
表示“本次未提供，具体来源原因待核实”，不声称上游一定没有该字段。
不适用的字段、用帧编号替代的时间戳和未知 RGB 配准另有明确说明。
已有的非空理由会保留；字段变为有值后重新 validate 会清理对应的已知缺失标记。
这些理由不能替代深度尺度/语义等必需信息；缺关键输入时构造仍会失败。

#### 7.1.4 创建和读取示例

`examples/data_objects.py` 提供 `build_example_objects()`，返回三个已通过构造校验的
合成实例：`rgbd_frame`、`point_cloud`、`gray_depth_frame`。
它们分别演示 RGB-D、带颜色/强度/置信的点云，以及 0.1 mm 编码的灰度/深度。
它们是合成示例；三类真实数据由 `data/` 内的独立适配器读取，结果见第一周读取报告。

`data/manifests/spatial_data_v01_examples.json` 是这些实例的可读快照，
包括数组值、shape/dtype 描述、None、来源和缺失说明。
JSON 将数组写成列表，不是通用数据集存储或自动反序列化接口；运行时仍使用 NumPy 数据类。

```python
import numpy as np
from si3d import CameraIntrinsics, DataSource, SpatialData

frame = SpatialData(
    source=DataSource("synthetic_demo", "synthetic_depth", "demo_scene", "00000"),
    coordinate_frame="demo_camera", unit="m",
    depth=np.array([[1000, 0]], dtype=np.uint16),
    valid_mask=np.array([[True, False]]),
    intrinsics=CameraIntrinsics(
        width=2, height=1,
        matrix=np.array([[500., 0., 0.5], [0., 500., 0.], [0., 0., 1.]]),
        model="PINHOLE", source="Explicit synthetic K",
    ),
    depth_to_m=0.001, depth_semantics="z",
    missing_fields={"confidence": "本合成样例未模拟置信度"},
    metadata={
        "original_depth_unit": "mm",
        "depth_scale_source": "合成定义：每个原始计数为 1 mm",
    },
)
# 构造完成时已校验。depth 仍为原始 uint16，不会就地变成米。
depth_m = frame.depth.astype(np.float64) * frame.depth_to_m
```

可在项目根目录重新生成示例快照：

```powershell
python examples/data_objects.py
python -m pytest tests/test_contracts.py -q
```

### 7.2 函数接口与输出

| 位置 | 必须遵守的规则 |
|---|---|
| `CameraIntrinsics.matrix` | 内部像素中心约定下的 K，与 width/height 对应 |
| `SpatialData.points` | `(N,3)` 米制点，并有明确 coordinate_frame |
| `SpatialData.depth` | `(H,W)` 原始深度，带 depth_to_m 和 depth_semantics |
| `SpatialData.source` | 数据集、传感器、场景、帧与文件来源不丢失 |
| `RigidTransform` | matrix 为 4×4；源/目标明确；平移米制；有 provenance |
| `backproject_rgbd` | 初始仅接受已明确语义的 z 深度和内部 K |
| `transform_point_cloud` | 核对输入坐标系与源坐标系，输出更新目标名称与来源记录 |
| `project_to_image` | 先到相机坐标，再用内部 K 投影，只保留有限的正 Z |
| `ProjectionResult.depth_m` | 米制相机 Z；不是原始传感器编码或射线距离 |

原图按原始类型保留，点颜色另存 `(N,3)` RGB [0,1]。
灰度是灰度，强度是强度，不把它们默认为 RGB 或传感器置信度。
RGB 与深度同尺寸不等于已配准；只有确认在同一像素几何下，
才能直接用相同 `[v,u]` 取颜色。

无效深度包括来源声明的无效编码、非正值、非有限值与无效掩码位置。
未知的特殊编码由适配器根据来源填写；不要猜测所有数据都使用同一个哨兵值。
投影无对应像素输出 NaN 深度、false 掩码和 -1 点索引。
同一像素保留最近的正 Z；相等深度保留最先出现的原始点索引。
稀疏点云的 z-buffer 只解决离散点的像素冲突，不能保证完整表面遮挡推理。
深度伪彩图单独保存，不能作为数值深度输入。

本文定义后续处理规则，不代表这些数值函数已经实现或测试通过。
可视化翻轴只可用于显示副本，不修改参与科学计算的坐标。

### 7.3 已实现的读取边界

统一入口为 `load_spatial_data(config, frame_id=None)`，返回 `SpatialData`。
Redwood、ETH3D、XYZ-IBD 分别在 `data/redwood.py`、`data/eth3d.py`、
`data/xyzibd.py` 解析来源格式；后续几何函数无需识别 JSON、PLY 或数据集目录。
`DataSource.files` 优先记录项目相对路径，以 `metadata.project_root` 为基准；
`intrinsics.source` 和 `transforms[].provenance` 指明文件及记录/字段。

| 来源 | 进入统一对象的内容 | 坐标与换算处理 |
|---|---|---|
| Redwood | RGB、原始 uint16 深度、配对表、源 JSON 内参、帧号 | 相机坐标按帧编号限定；深度不就地换算；未核实轨迹不生成位姿 |
| ETH3D | 完整激光点、RGB 点颜色、对应图像、COLMAP K/外参、扫描 MLP | 点保留扫描坐标；K 的 cx/cy 减 0.5；显式保留扫描→世界、世界→相机两段变换 |
| XYZ-IBD | 当前传感器的逐帧深度、K、depth_scale、外参，以及可选灰度/RGB | depth_to_m=depth_scale/1000；平移 mm→m；世界坐标按场景/传感器限定 |

配置中的 `geometry.coordinate_frame_template` 可用 `{frame_id}` 生成唯一帧坐标名称；
未配置模板时使用明确的 `geometry.coordinate_frame`。
XYZ-IBD 的 K 与尺度以所选帧原 JSON 为准，不使用默认帧的配置快照覆盖其他帧。
像素配准未知时继续保留 None；同尺寸不能作为配准依据。
读取器创建真实对象时仍保留未知日期/版本、缺少置信和未验证位姿等说明。

## 8. 资料依据

- [OpenCV 针孔相机与内外参](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)。
- [COLMAP 像素原点与 OpenCV 转换](https://colmap.github.io/faq.html)。
- [ETH3D PINHOLE、像素原点及外参格式](https://www.eth3d.net/documentation)。
- [Open3D 0.19.0 Redwood 深度格式](https://www.open3d.org/docs/0.19.0/tutorial/geometry/rgbd_image.html)。
- [Open3D 深度尺度 API](https://www.open3d.org/docs/0.19.0/python_api/open3d.geometry.PointCloud.html)。
- [BOP 内参、深度尺度与位姿单位](https://github.com/thodan/bop_toolkit/blob/master/docs/bop_datasets_format.md)。

以上资料说明来源格式；SI3D 的内部命名、元数据键和接口边界以本文为准。
