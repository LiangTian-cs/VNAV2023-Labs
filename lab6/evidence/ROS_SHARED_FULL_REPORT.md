# Lab6 013：锁定新算法的完整 ROS 集成与公平对照

日期：2026-10-27。

## 结论

**ROS_FULL_SEQUENCE_PASS / INDEPENDENT_VERIFICATION_PASS**。
实际 ROS 节点完整处理 3890 帧、3889 对相邻帧，八个分支均有3889条相对位姿和
同数量世界位姿，无输入丢失、失败结果行或候选求解异常。
混合分支3889/3889正常收敛。它确实明显改善旧二维方法，但不是每帧正确、不是实时
性能通过，也不是自主连续VO/飞行成绩。7对大于90°的方向错误仍保留。

版本：`/root/autodl-tmp/vnav2023/lab6/versions/013/`
整段结果：`/root/autodl-tmp/vnav2023/lab6/results/office-shared013-full-36y8tynz/`
短段结果：`/root/autodl-tmp/vnav2023/lab6/results/office-shared013-smoke-62ryktn2/`

## 实际结构与公平性

原ROS1 RGB/深度/标定、插值GT → C++共享SIFT+LK前端 → ROS对应点包 →
旧四方法初始化/对照 + Python锁定012引擎 → 八个分支的相对/世界位姿与状态。
所有旧、新方法使用同一批射线，未改变门槛、帧间隔、标定或匹配规则。

013/robust_pose.py 与012 MODEL_LOCK 的SHA256完全一致，没有重调Cauchy、MAGSAC、
迭代次数或模型选择参数。源文件和候选均保留，旧006/008/009–012未覆盖。
旧C++数值求解器逐字节沿用009；新混合不是纯五点/八点法，明确单列。

本次共享前端的旧0/1/2/3方法，与此前008的完整结果逐帧比对平移指标，最大差分别
为4.44e-16、2.22e-16、4.44e-16、3.47e-18，均为浮点舍入量级。
因此本轮收益不依赖于悄悄更换前端输入或换一组更容易的相邻帧。

图像原包：`/root/autodl-tmp/vnav2023/lab6/data/office_ros1/office.bag`。
仍为用户提供ROS2 office ZIP转换的数据，不宣称与旧官方ROS1文件逐字节相同。

## 主要完整结果

以下主表沿用既定“基线≥1mm”口径，共3887对；另两对仍运行、记录并计入全帧统计，
没有删除。二维平移均为单位方向L2（不是米）。旧方法的“返回模型”不等同NLP收敛。

| 未知旋转方法 | 方向中位数 | 均值 | P95 | 最大 | >90° |
| --- | ---: | ---: | ---: | ---: | ---: |
| 旧Nister5pt | 0.270839 | 0.434008 | 1.319556 | 1.998768 | 154 |
| 旧8pt+refit | 0.158644 | 0.260415 | 0.882522 | 1.998455 | 49 |
| 旧5pt初始化+稳健精化 | 0.038822 | 0.216596 | 1.116881 | 1.888824 | 61 |
| 旧8pt初始化+稳健精化 | 0.032648 | 0.121926 | 0.745297 | 1.888824 | 29 |
| **MAGSAC混合新方法** | **0.030406** | **0.074341** | **0.255160** | **1.888824** | **7** |

混合相对旧8pt，中位数降低80.83%、P95降低71.09%、均值降低71.45%。
但最坏值只小幅下降，不能把平均改善解释为消除了所有几何退化。
全3889对逐对比较：3484对改善、405对变差，没有删掉变差样本。
全3889对包含小基线样本时：旧8pt中位数0.158908/P950.886082/>90°51对，
混合中位数0.030443/P950.256074/>90°7对。该全帧口径也保存在SUMMARY中。

旋转角误差（全部3889对）：

| 方法 | 中位数 ° | 最大 ° |
| --- | ---: | ---: |
| 旧5pt | 0.132672 | 1.961235 |
| 旧8pt | 0.065854 | 1.671241 |
| 混合新方法 | 0.013694 | 1.342959 |

## 有额外信息的方法必须单列

| 方法 | 方向中位数 | 方向P95 | 最大方向误差 |
| --- | ---: | ---: | ---: |
| 旧Known-R2pt | 0.053806 | 0.350951 | 1.533170 |
| 固定R+稳健方向优化 | 0.010132 | 0.063792 | 0.624184 |

这两条使用GT相对旋转，不是未知旋转方法的公平替代。
RGB-D Arun另有深度，米制平移中位数0.002495m、P950.011178m、最大0.025092m。
不得把这一列与二维方向L2混在同一数值单位轴上。

## 收敛与覆盖率

全部分支均产生3889个有效模型。新分支的正常优化收敛数：

- robust_0：3878/3889，11次未正常收敛；
- robust_1：3881/3889，8次未正常收敛；
- robust_2：3889/3889；
- hybrid：3889/3889。

单独初始化分支的未收敛结果仍保留在指标内，不冒充正常收敛，不为了表格更好而删掉。
非收敛清单、失败行清单均有独立JSON；失败行和候选异常清单本轮为空。
混合最终来源为旧5pt初始化1074次、旧8pt初始化1423次、MAGSAC初始化1392次，
没有偷偷采用Known-R或Arun分支来得到未知旋转方法的成绩。

## 尚存最差帧

最差混合输入stamp=103504900000，方向L2=1.888824，正常数值收敛。
GT相邻位移约7.10mm，所选模型中位视差约0.01470°，像素残差中位数约0.0217px，
但方向仍严重错误：**低残差、求解器收敛不能保证方向可观测或正确。**
该模型来自旧8pt初始化的新稳健精化，没有用GT选方向。

全部7个>90°错误的位移范围约1.40–17.00mm，其中6个被低视差标记捕获，另1个未捕获。
低视差标记总计1027对、候选歧义10对；不能据此删掉1027对来制造“全通过”。
这些证据支持弱视差是重要因素，但不能将每个错误未经进一步检查都归为同一原因。
完整最差10对的质量、矩阵来源、优化状态见 HYBRID_WORST10.json 与对应候选JSON。

## 独立验收

- 3890个ROS对应点包、31112条相对位姿、31112条世界位姿逐项核对。
- 从原bag GT插值独立重算RPE和世界位姿组合；角误差acos近单位阵的数值病态
  单独允许原有1e-6rad核对阈值，同时严格检查chordal误差。
- 最大chordal计算差1.25e-15；方向误差差8.48e-12；世界矩阵差1.42e-14。
- Python/C++旧指标最大差4.44e-16。
- 六个记录包直接离线重放，不传入Known-R输入，仍复现新ROS结果，矩阵最大差7.77e-16。
- 原008代码校验未变，012估计器锁定哈希未变。没有降低原数值核对标准。

后处理汇总脚本最初有文档拼接造成的语法错误，已修复并重跑统计；没有改估计器或
重跑实验，失败日志留在013/build/final_audit_syntax_failure.log。
实际ROS整段和独立位姿核对均已在此之前完成，最终审计现已通过。

## 速度边界

实际处理约1183.61秒（约19.73分钟），对应原数据约236.95秒。
端到端约3.29帧/秒，原数据平均约16.41帧/秒。
Python后端处理时间中位数约0.0847秒、P95约0.1214秒、最大约0.9850秒。

这是等待确认的受控回放，不是1倍速实时测试。当前不能声称原速播放无丢帧；
普通回放还需降速或另做性能工程，不能把排队/丢帧掩盖为算法成功。

## 核验材料绝对路径

结果根目录：
`/root/autodl-tmp/vnav2023/lab6/results/office-shared013-full-36y8tynz/`

其中保存：

- ros_evidence.bag（约156MiB）：实际对应点包、位姿、状态、时钟；
- SUMMARY.json、INDEPENDENT_VERIFICATION.json、FINAL_AUDIT.json；
- backend/metrics.csv、backend/<stamp>.json（全部候选和优化状态）；
- frontend/legacy_0.csv 至 legacy_3.csv；
- input_stamps.csv、STATUS_EVENTS.json、NONCONVERGED.json、FAILED_ROWS.json；
- HYBRID_WORST10.json、FINAL_SOURCE_SHA256.json；
- ROS_COMPARISON.png、HYBRID_AND_ARUN_ERRORS.png。

启动/验证日志：`/root/autodl-tmp/vnav2023/lab6/versions/013/build/`。
协议与复现：`/root/autodl-tmp/vnav2023/lab6/versions/013/README.md`、RUN_PROTOCOL.md。

```bash
cd /root/autodl-tmp/vnav2023
bash lab6/versions/013/build.sh
bash lab6/versions/013/run.sh --limit 120 --label smoke
# 使用新打印的目录，不覆盖旧记录：
source scripts/activate_lab6.sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python lab6/versions/013/verify_ros.py /absolute/path/to/new/smoke --expected-frames 120
bash lab6/versions/013/run.sh --limit 0 --label full
python lab6/versions/013/verify_ros.py /absolute/path/to/new/full --expected-frames 3890
python lab6/versions/013/analyze_run.py /absolute/path/to/new/full
```

## 操作边界与后续

所有ROS实验进程已按所属进程组安全结束，未清理用户原有11311 master。
没有启动Unity/飞行控制器、电机接口，没有修改Lab3/4、冻结X4或共享环境，没有Git推送。
世界位姿显示仍使用GT尺度和上一帧GT，不能宣称自主累积VO或实飞通过。
相机外参仍沿用课程配置，未从包内TF独立标定；原数据身份限制见OFFICE_DATA_REPORT.md。

013是经过完整ROS验证的独立WORKING研究版本，旧正式启动入口和CURRENT006保留。
原课程包pose_estimation.cpp/launch交付整合及最终PDF仍未因此自动完成。
若继续研究尾部，优先考虑真实的多帧/运动信息，而不是删除7个坏帧或继续针对它们调参；
若引入IMU/深度，必须另立传感器辅助方法，不能冒充纯二维方法的改进。
