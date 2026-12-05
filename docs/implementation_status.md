# 当前实现状态

2026-12-05：三条数据线的结果已按数据集整理。最近一次用户保存的测试记录为
[221 项通过，0 失败、错误或跳过](../outputs/checks/tests.xml)。本次目录清理未重跑数据处理或 pytest。

| 部分 | 已有能力与证据 | 边界或后续工作 |
|---|---|---|
| 统一对象与字段校验 | `SpatialData`、内参、刚体变换、来源及缺失字段 | 遵循[统一协议](03_schema_coordinates.md) |
| 三类读取器 | Redwood 5 帧、ETH3D 2 视角、XYZ-IBD Photoneo 3 帧 | 读取审计仅覆盖所选最小样本 |
| Redwood 反投影 | RGB-D → 米制彩色点云；[结果](../outputs/redwood/) | 轨迹方向与多帧融合待验证 |
| XYZ-IBD 反投影 | 深度 → 米制点云、像素索引和预览；[结果](../outputs/xyzibd/) | 灰度/深度配准与物理测量精度未独立验证 |
| 刚体变换与变换链 | 旋转、平移、求逆、组合、法向与属性传播 | [合成检查](../outputs/checks/rigid_transforms/)与 ETH3D 真实链 |
| ETH3D 激光投影 | 完整扫描 → 相机像素、z-buffer、深度/索引与叠加；[结果](../outputs/eth3d/) | 离散点遮挡；未测独立真实像素标定误差 |
| 示例和 CLI | 三条转换流程已接通，支持指定输出与显示 | 实现状态与运行验收分开记录 |
| 后处理、拟合、配准、融合 | 保留接口与开发计划 | 尚未完成，按[路线](04_roadmap.md)推进 |

历史[读取验收](audits/readers_20261125.md)和[几何输出核查](audits/geometry_20261130.md)保留原核查范围；
当前结果入口为 `outputs/redwood`、`outputs/eth3d`、`outputs/xyzibd`。
