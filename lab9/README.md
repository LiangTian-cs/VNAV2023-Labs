# VNAV2023 Lab9：关键代码与运行结果

本目录包含 AutoDL Docker 容器内运行使用的参数、兼容补丁、运行/转换/评估代码，以及 MH_01_easy 的已保存轨迹、日志、误差和结果图。未包含实验报告、PDF、TeX、理论答案、数据集图像、bag、词袋、二进制或环境。上游 SLAM 系统按 `provenance/source-lock.txt` 的完整 commit 锁定，不在本目录重复存放大型第三方仓库。

## 文件入口

| 路径 | 用途 |
|---|---|
| `scripts/run_baselines.py` | 调用现有 ORB-SLAM3/Kimera-VIO 二进制；输出必须使用新目录 |
| `scripts/trajectory_io.py` | 纳秒转秒、四元数顺序/归一化、TUM 导出 |
| `scripts/evaluate.py` | 共同时间窗、5ms 时间关联、SE3 对齐及 APE/ATE/结果图 |
| `scripts/verify_results.py` | 离线检查文件哈希、原始输出、时间戳、误差复算和成功日志 |
| `config/`、`patches/` | 实际参数与单独保存的兼容补丁 |
| `results/baseline/` | 原始系统输出、运行记录及完整评估结果 |
| `SOURCE_MAP.json` | 每个来源文件、原始 SHA256 与打包适配说明 |
| `SHA256_MANIFEST.json` | 本目录提交文件的 SHA256 清单 |

`results/baseline/evaluation/` 中保留两套原始/对齐 TUM、逐样本误差 CSV、`EVALUATION.json`，以及 `TRAJECTORIES_RAW.png`、`TRAJECTORIES_ALIGNED.png`、`ERRORS_ALIGNED.png`。`groundtruth.tum` 是约4MB的评价参考，使检查和重新评估无需下载图像数据集。运行日志以 `runtime.txt` 保存，字节与源日志一致。相机时间戳索引用于核对序列覆盖。

## 已保存运行的数值

两套课程配置运行均自然退出并返回0。输入3682对双目图像；ORB导出3678个位姿，Kimera导出815个后台关键帧位姿。共同评价窗口180.43秒，分别关联3609与809个样本。

| 系统 | 位置 ATE RMSE | 姿态 APE RMSE |
|---|---:|---:|
| ORB-SLAM3 | 0.04395567944 m | 1.364317° |
| Kimera-VIO | 0.24379820736 m | 2.899549° |

对齐分别拟合 SE3，尺度固定1，没有优化时间偏移。Kimera `use_lcd=0`、`initial_k=50`、`autoInitialize=0`；关键帧输出不能与ORB逐帧输出直接比较成功率。四元数归一化警告保留。开发和运行都在 AutoDL 已提供的 Ubuntu 22.04 Docker 容器中完成，systemd-detect-virt --container 返回 docker，且存在 /.dockerenv。容器内以独立前缀安装各系统，未另行构建课程 Docker 镜像。本段为原始双系统基准记录。新增的完整原生LDSO与三系统比较见 `optional/`，不据此宣称全部课程评分项通过。

## 无数据集离线检查与重新评估

以下从仓库根目录执行。已验证版本：Python3.10.21、evo1.23.1、NumPy1.24.4、SciPy1.11.1、Matplotlib3.7.2。请在独立Python环境中安装 `lab9/requirements-evaluation.txt`；不要升级已有实验环境。

```bash
python lab9/scripts/verify_results.py

export VNAV_ROOT=/root/autodl-tmp/vnav2023
python lab9/scripts/evaluate.py \
  --run-dir lab9/results/baseline \
  --output-dir "$VNAV_ROOT/lab9/reruns/eval-from-git"
```

输出目录必须不存在，避免覆盖结果。默认使用随包的秒制TUM真值；也可用 `--groundtruth` 指定原始EuRoC纳秒CSV。旧 `RUN.json`/`VERIFICATION.json` 中的服务器绝对路径为原始运行记录，不是本包离线检查的依赖。

## 在原服务器重新运行系统

需事先具备已锁定的上游源码、编译后的二进制、`lab9/prefixes/` 动态库、词袋和MH_01_easy；这些大型资源不随Git提交。运行器沿用现有数据盘布局，通过 `VNAV_ROOT` 指定根目录。参数使用本目录固定副本，不混入学生算法答案。

```bash
export VNAV_ROOT=/root/autodl-tmp/vnav2023
python lab9/scripts/run_baselines.py \
  --output "$VNAV_ROOT/lab9/reruns/run-from-git"
```

本次打包验证复算了已有轨迹，没有重跑SLAM或修改源实验。`SOURCE_MAP.json` 标注了三个脚本的路径/命令行适配；时间关联、对齐和误差计算逻辑保留。

课程来源：https://vnav.mit.edu/labs_2023/lab9/exercises.html 。上游仓库、版本及补丁来源见 `provenance/source-lock.txt`，数据来源和校验见 `provenance/dataset-manifest.txt`。本目录自有工作为集成、兼容、运行与评估，不冒称自行实现上游SLAM算法。

## 选做补充材料

新增 [optional/](optional/)：D7 官方 LDSO 的完整 MH_01_easy 运行、三系统原始/对齐轨迹与结果图，以及 D5 的60组数值验证程序和结果。该目录提供相同685个时间点、cam0参考点的补充评估；单目LDSO使用Sim3，ORB/Kimera保留SE3尺度1。D4理论答案、D5完整证明、PDF和实验报告按上传范围要求未提交。复算入口为 `python lab9/optional/scripts/verify_results.py`，详细运行指令见该目录README。历史基准轨迹与数值保持不变。

## 二维激光 SLAM

[laser/](laser/) 包含 Intel Research Lab 的扫描匹配与建图代码、逐帧轨迹和按时间间隔分组的误差。13631 帧输入，2984 条参考关系。整组平移 RMSE 从里程计的 16.131 m 降至 0.567 m。激光记录与上面的视觉实验使用不同数据集，误差不能直接排名。
