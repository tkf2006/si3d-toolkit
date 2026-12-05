# 环境操作

以下命令由你手动执行。本框架搭建过程中未执行这些命令。

2026-11-25 第一周收尾直接使用了已有的 si3d 环境，没有安装或升级依赖。
项目外导入成功，运行版本记录在 `outputs/checks/readers/read_report.json`，
具体导入位置见 external_import.json。

## 建议方式：新建 conda 环境

```powershell
Set-Location 'D:\SJTU\Study\CVL\SI-3D\SI3D'
conda create -n si3d python=3.11 pip -y
conda activate si3d
python -m pip install -e ".[full,dev]"
```

`-e` 表示编辑安装，后续修改 `src/si3d/` 后仍调用当前源码。
VSCode 中用 “Python: Select Interpreter” 选择 `si3d` 环境。
本项目不需要先配置 PyTorch、深度学习训练或 GPU 计算环境。

项目基线选择 Python 3.11 和 Open3D 0.19.0。官方该版本支持 Python
3.8–3.12 及 Windows 64 位；本项目主动把 Python 范围限定为 3.11–3.12。

来源：[Open3D 0.19.0 安装文档](https://www.open3d.org/docs/0.19.0/getting_started.html)。

## 替代方式：environment.yml

与上面的方式二选一。从项目根目录执行：

```powershell
conda env create -f environment.yml
conda activate si3d
```

如果已有 `si3d` 同名环境，先检查其用途再决定更新，不要覆盖其他项目环境。

## 安装后，由你手动检查

```powershell
python -m pip check
python -c "import si3d; print(si3d.__version__); print(si3d.__file__)"
python -c "import open3d as o3d; print(o3d.__version__)"
python -m si3d status
```

从其他目录使用已安装的软件包时，`import si3d` 也应该有效。
`python -m si3d` 可用于没有刷新 PATH 的新安装终端。

## 固定实际环境

安装并检查成功后保存实际解析的依赖，而不是把版本范围当作已验证锁文件：

```powershell
python -m pip freeze --all | Out-File -Encoding utf8 requirements-lock.txt
conda env export --no-builds | Out-File -Encoding utf8 environment-resolved.yml
```

`requirements-lock.txt` 的编辑安装行可能含本机路径；跨机器复现时，
先核查该行，再在目标机器的源码目录执行 `pip install -e ".[full,dev]"`。
目前仓库提供的是安装约束和环境模板，未声称已经解析或验证全部依赖。
