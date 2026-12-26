# Lab6 补充实验 024

## 仅用仓库中的数据复核

从仓库根目录运行。需要 NumPy，绘图另需 Matplotlib。

    python lab6/versions/024/plots.py
    python lab6/versions/024/paired.py lab6/evidence/024/recorded lab6/evidence/024/stereo

第一条根据归档的 single.csv 绘制单抽样图及 3889 对 Arun 结果。单次抽样使用 OpenGV NISTER 的 5+3 点，种子 20261027，保留 3 次失败。3884 对共同有效方向误差的中位数为 0.6474 和 0.2704。若要重新抽样，原服务器可执行 bash lab6/versions/024/single.sh，需保留的 013 前端 ros_evidence.bag 和 OpenGV。新输出写入脚本旁，归档记录不变。

## 自采数据

MIT Lab6 更新版仿真器采集同步双目、深度和里程计，采集配置和桥接修正见 record.launch、bridge_compat.py。自采使用已有 Lab4 控制器与参考路径。仿真器、控制器、原始 bag 和图形环境未打包。

- recorded 中 162 组同步图去除里程计范围外的首组后形成 160 对。五点、八点、已知旋转两点、Arun 分别有解 116、105、130、117 对。事件表保留初始化和失败。录制在终点保持阶段中断，centers.json 只按先前门平面判断路线覆盖。
- stereo 保留相同 RGB，使用 stereo.py 从左右图计算深度。在共同有解的 115 对上，Arun 误差中位数从 1.021 m 降到 0.596 m，99 对改善。重建深度仍含估计误差。
- partial 为降速对照，过第 3 门后中止。103 帧形成 102 对，覆盖范围不同，不能用来单独估计速度影响。

在原服务器已构建 017 后，可在仓库根目录设置 VNAV_RGBD 为某个输入 bag 的绝对路径并回放。下面只启动独立的估计回放，不启动仿真器。

    source /root/autodl-tmp/vnav2023/scripts/activate_lab6.sh
    source lab6/versions/017/workspace/devel/setup.bash
    export VNAV_RGBD=/root/autodl-tmp/vnav2023/lab6/versions/024/run_20261226_170122_RGBD/flight.bag
    python lab6/versions/024/race_eval.py --limit 0 --label rgbd

race_stats.py 接受新运行的输出目录并读取原始 bag。仓库中的精简版证据仅供离线统计。
