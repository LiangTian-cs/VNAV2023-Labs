# Lab9 选做：关键代码与运行结果

本目录新增 D7 的 LDSO 原生运行及三系统对比材料，并提供 D5 消元公式的数值验证程序。按上传范围要求，D4 理论答案、D5 完整证明、PDF、实验报告和文献原文留在服务器，未提交。这里的 D5 程序只验证代数等价性，不能代替证明或宣称非线性 SLAM 达到了全局最优。

## 材料入口

- `scripts/`：LDSO 构建/运行、相机参考点统一、三系统评估、共同时间点评估、D5 数值验证。
- `config/`、`patches/`、`provenance/`：实际相机参数、兼容/帧计数补丁、官方源码及词典锁定信息、上游许可证。
- `results/ldso/`：原始关键帧轨迹、回环前轨迹、运行记录、验证结果和原始日志。runtime.txt 与服务器 runtime.log 字节一致。
- `results/evaluation/001_full/`：原始/对齐轨迹、逐点误差、评估记录，以及 THREE_SYSTEMS_RAW.png、THREE_SYSTEMS_ALIGNED.png、THREE_SYSTEMS_ERRORS.png。
- `results/evaluation/common_samples/`：三系统使用相同 685 个时间点的补充比较。
- `results/d5/`：固定随机种子、60 组连通/非连通图的数值验证结果。
- `SOURCE_MAP.json`：来源、原始哈希及路径适配；`CHECKSUMS.json`：本目录文件哈希。

LDSO 完整处理 3682/3682 帧，正常返回0，无重置、跳帧或跟踪丢失，导出711个优化关键帧。共同时间点的位置 RMSE：ORB-SLAM3 0.0458233735 m，Kimera-VIO 0.2512601497 m，LDSO 0.0221050628 m。前两者只拟合 SE3；单目 LDSO 拟合 Sim3，尺度约1.56260143。评价统一使用 cam0 参考点。原基准的机体参考点指标仍保留在 `../results/baseline/`。

这是不同输入和配置下的一次序列比较，不能据此声称某类算法普遍更优。LDSO 导出关键帧而非每帧位姿；Kimera 回环关闭、沿用已有初始化。此目录不宣称完成 Docker 或 GUI 评分项。原始记录中的绝对路径只用于溯源，不是离线复算的依赖。

## 无图像数据集的复算

从仓库根目录执行，使用 `../requirements-evaluation.txt` 固定版本的独立 Python 环境。以下输出路径必须尚不存在；换名称可以再次复算，不覆盖保存结果。

```bash
export VNAV_ROOT=/root/autodl-tmp/vnav2023
python lab9/optional/scripts/verify_results.py
python lab9/optional/scripts/evaluate_three.py --output-dir "$VNAV_ROOT/lab9/reruns/optional-native-from-git"
python lab9/optional/scripts/common_samples.py --output-dir "$VNAV_ROOT/lab9/reruns/optional-common-from-git"
python lab9/optional/scripts/verify_elimination.py --output "$VNAV_ROOT/lab9/reruns/optional-d5-from-git.json"
```

默认读取随仓库保存的轨迹、日志和标定文件。--run-dir、--baseline-dir、--sensor 和 --input-dir 可指定其他同格式输入。数值评价和插值方法与源实验一致。

## 原服务器上的构建与新运行

需已有 Lab9 隔离依赖、标准 ORBvoc.txt 和 MH_01_easy 图像数据，均不随 Git 提交。构建脚本锁定官方 LDSO `9b0c48cfd3b3ee95a8dbf1aef2371ed4fca6f81a`，使用已有前缀；不会安装或升级系统软件。源码不存在时只从官方仓库取所需目录。转换后词典的 Git blob 必须与官方相同。

```bash
export VNAV_ROOT=/root/autodl-tmp/vnav2023
bash lab9/optional/scripts/build_ldso.sh
python lab9/optional/scripts/run_ldso.py --vocabulary "$VNAV_ROOT/lab9/assets/ldso/orbvoc.dbow3" --output-dir "$VNAV_ROOT/lab9/reruns/ldso-from-git"
```

本次发布仅复算已有输出，不重跑 SLAM。构建辅助脚本做语法检查；锁定源码、兼容补丁与原生全序列运行已经在源实验验证。来源为 https://github.com/tum-vision/LDSO ，上游修改遵循所附 GPLv3 许可证；自有工作为集成、兼容、运行和评估。
