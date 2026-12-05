# 开发顺序

依据上一级目录中的任务书、arrangement.md 和 outline_v1.md。
读取、反投影、刚体变换与激光投影已完成；实际状态见 [实现状态](implementation_status.md)。后三至八周条目继续按计划推进。

| 阶段 | 实现位置 | 交付目标 |
|---|---|---|
| W1 | core、config、data | 工程环境、统一对象、Redwood/ETH3D 读取、XYZ-IBD 核查 |
| W2 | transforms、visualization、pipelines | 反投影、刚体变换、激光投影、两条示例和数值验收 |
| W3 | processing、evaluation | 降采样、SOR/Radius、PCA 法向、评测记录基础 |
| W4 | geometry、evaluation | 平面/圆柱/圆/圆弧、最小二乘、距离和测量示例 |
| W5 | registration | 两种 ICP、有可靠初值的多视角流程 |
| W6 | evaluation、examples、tests | 三类敏感性实验、Profiling、必做功能集成 |
| W7 | registration、fusion | FPFH + RANSAC、TSDF |
| W8 | data、reports、docs | 激光轮廓/ABC/额外场景、复跑、交接、报告演示 |

## 前两周的执行顺序

1. 按环境文档安装，确认项目可导入。
2. 阅读 schema/坐标约定，核查与你取得的数据是否一致。
3. 下载最小样本，填数据日志，保留真实原始结构。
4. 完善统一对象的缺失信息及数组字段定义。
5. 由 data/api.py 统一分发，三个独立适配器分别实现 Redwood、ETH3D、XYZ-IBD 读取。
6. 补充各来源读取检查，记录输入尺寸、点数、单位与标定依据。
7. 在 transforms/api.py 实现 NumPy 反投影。
8. 实现刚体变换、求逆和组合，传播坐标与来源信息。
9. 核对 ETH3D 扫描到世界、世界到相机的完整变换链。
10. 实现投影、视锥外点过滤、z-buffer 和可视化保存。
11. 启用并扩展数值验收，核对手算样例及边界情况。
12. 接通 pipelines.py 中前两条工作流，整理第一次汇报。

## 继续开发时如何改框架

- 每次优先实现一个小模块，再接通对应工作流。
- 接口模板中的 PendingImplementationError 在实现完成后替换为实际逻辑。
- 每项功能应说明输入、输出、单位、坐标方向、异常及后端依赖。
- 更新 implementation_status.md；区分“实现完成”和“运行验证通过”。
- 配置阈值目前只是起始示例；应结合点间距、噪声和场景重新选择。
- 完成必做四类模块后再增加选做，保留每两周可展示的具体交付。
