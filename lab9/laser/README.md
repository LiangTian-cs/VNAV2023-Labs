# Intel Research Lab 二维激光 SLAM

使用 Dirk Hähnel 的 [Freiburg SLAM 基准记录](http://ais.informatik.uni-freiburg.de/slamevaluation/datasets.php)。来自 datasets/intel.clf 的完整激光记录在此命名为 full.clf，参考关系文件为 intel.relations。原始下载使用 HTTP，INPUTS.sha256 记录实际输入指纹。这里不重新分发数据集。

laser.py 按日志顺序处理 13631 帧 FLASER 记录，以轮式里程计作初值，采用粗细两级相关扫描匹配，在局部端点地图上估计位姿并更新地图 5730 次。参考关系仅在建图后读取。没有独立回环检测和全局位姿图优化。

| 2984 条参考关系 | 平移中位数 (m) | 平移 RMSE (m) | 旋转 RMSE (°) |
|---|---:|---:|---:|
| 轮式里程计 | 0.0500 | 16.131 | 66.54 |
| 扫描匹配 | 0.0393 | 0.567 | 2.90 |

laser_poses.csv 逐行保存时刻、里程计 x/y/yaw 和估计 x/y/yaw，位置为米，角度为弧度。日志存在 631 次时间倒序，关联时使用唯一时间戳。strata.txt 中 1 和 4 分别指两套轨迹在 CSV 内的起始列（从 0 起），各自按小于 60 s、至少 60 s、全体三组列出样本数、平移中位数与 P95、平移和旋转 RMSE。短间隔平移中位数从 18.2 mm 升至 20.0 mm。

## 复核与复现

在仓库根目录执行。需要 Python、NumPy，完整建图另需 SciPy、OpenCV 和 Matplotlib。把原始数据放在独立工作目录中，避免覆盖本仓库的实验结果。

    work=$(mktemp -d)
    cp lab9/laser/{laser.py,stratify.py,laser_poses.csv,INPUTS.sha256} "$work/"
    cd "$work"
    data=/root/autodl-tmp/vnav2023/lab9/experiments/006_report_review
    ln -s "$data/full.clf" "$data/intel.relations" .
    sha256sum -c INPUTS.sha256
    python stratify.py
    python laser.py

只复核分组统计需要已保存的轨迹和 intel.relations。最后一条重新进行扫描匹配，生成新的 CSV、JSON 和地图图像。视觉系统 LDSO 的独立记录见 ../optional/。
