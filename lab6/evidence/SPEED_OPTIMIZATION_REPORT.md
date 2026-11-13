# Lab6 混合位姿流水线加速报告

日期：2026-10-27。结论：采用独立015加速版，整段吞吐约提高5.22倍；数值结果不变。**尚未达到全程实时**。

## 全序列结果

| 流程 | 输入帧/相邻对 | 整段耗时 s | 帧/秒 | hybrid 收敛 | 数值核验 |
|---|---:|---:|---:|---:|---|
| 原013，八路对照及完整记录 |3890/3889|1183.614610|3.286543|3889/3889|冻结参考|
| 015，无人为回放限速 |3890/3889|226.756479|17.154967|3889/3889|PASS|
| 015，原始时间戳1倍速回放 |3890/3889|241.653035|16.097460|3889/3889|PASS|

两次015均无丢帧、重复或乱序。所有3889对对应点与K的SHA256均与013完全一致；初始化矩阵、相对位姿矩阵最大差为0，显示位姿矩阵最大差为4.44e-16。独立GT误差与显示组合核验通过。未放宽1e-7验收阈值。正式013源文件全部SHA256保持不变。

误差统计保持：有效3887对（其余2对基线<1mm仍处理并记录），方向L2中位数0.0304055494、P95 0.2551604252、7对方向误差>90°。加速未修复这些误差，也未删掉坏帧。显示位姿仍使用GT尺度及上一帧GT姿态作评估，不是自主累积VO。

## 实际加速改动

- 将SIFT分开detect/compute改为融合detectAndCompute，并缓存上一帧特征，避免每对帧重复计算。20张图上关键点字段/顺序和描述子完全一致，整段对应点哈希进一步核验。
- OpenCV前端8线程；4个独立数值工作进程，窗口8，有界背压及严格按帧顺序发布。未跳帧。
- 只计算hybrid实际使用的legacy0/1初始化及MAGSAC初始化，三路候选的稳健优化均保留。省去旧的known-R/Arun及八路对照发布，不再每帧写大型pretty JSON。
- robust_pose.py保持锁定012版本，loss、像素尺度、80次预算、RANSAC阈值/概率/次数、特征数量和收敛精度均未降低。
- 仅发布hybrid相对位姿、显示位姿与状态。bag记录这些及clock；CSV/JSONL保留误差、输入哈希、初始化矩阵、候选收敛/成本和获胜候选。完整原013输入bag继续保留用于逐帧核验。

因此5.22倍是完整流程的吞吐收益，同时包含前端复用、并行流水和省去不用的对照输出；不能将其全部归因于数值求解器更快。

## 性能定位

014前120帧profiling中位数：SIFT188.18ms、匹配/LK23.77ms、legacy23.68ms、前端合计236.22ms；后端求解77.30ms、写盘0.964ms。主要瓶颈是重复SIFT，而非日志。

015整段前端阶段中位数：SIFT29.98ms、匹配/LK10.51ms、legacy11.77ms、前端合计53.07ms。014是前120帧，015此处为整段，阶段数值不可当作严格同样本消融。

同样前120帧：014约2.776fps；015单worker/窗口1约5.348fps；015四worker前300帧13.154fps。最终整段为17.155fps，不能用前缀测试替代全序列结果。

服务器可见208逻辑CPU，但cgroup配额25核；未安装软件或改变共享环境。015数值worker各用1个OpenCV/BLAS线程。

## 原速回放与延迟

原序列跨度236.950020s，平均16.416964帧/秒。原速回放实际耗时241.653035s，全部帧保留，复杂片段采用背压而非丢帧。

| 延迟类型 | 中位数 s | P95 s | 最大 s |
|---|---:|---:|---:|
| 无回放限速：已发送输入到位姿回调 |0.444108|0.661603|0.889321|
| 原速：已发送输入到位姿回调 |0.393551|0.653987|0.875869|
| 原速：输入相对计划时刻的排队滞后 |0.544817|5.705689|6.242167|
| 原速：计划输入到结果状态回调的总年龄 |1.025958|6.203950|6.704518|

最后一行由input_stamps.csv和STATUS_EVENTS.json逐帧计算；状态回调与位姿回调不是同一个回调，不冒充精确位姿端到端延迟。只报已发送后的0.39s会漏掉输入排队，不能因此宣称实时。整个序列的最坏排队超过6s。

整段无回放限速计时不含独立master/节点/worker预热约12.574s，原013也从节点就绪后计时。原速预热约13.076s。

## 失败尝试

016同时尝试16线程SIFT和两个legacy初始化并发。前300帧能运行，但初始化矩阵最大差3.2169569269，相对位姿矩阵差8.56e-7超过不变的1e-7阈值，未采用。两项改动未做独立消融，不能断言具体哪项导致变化。运行SUMMARY success=true只表示流程跑完，不表示数值等价通过。保留失败代码、日志及结果。

## 复现

```bash
cd /root/autodl-tmp/vnav2023
bash lab6/versions/015/build.sh
bash lab6/versions/015/run.sh --limit 0 --workers 4 --window 8 --label full
bash lab6/versions/015/run.sh --limit 0 --rate 1 --workers 4 --window 8 --label source1x
source scripts/activate_lab6.sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python lab6/versions/015/verify_fast.py <本次输出目录>
```

每次运行创建新结果目录和专用ROS master。015/run.sh已指向run_fast.py；旧run_ros.py保留作参考。历史CURRENT006、原013、Lab3/4和共享环境保持不变。本轮未提交/推送Git。

## 证据绝对路径

- 整段：/root/autodl-tmp/vnav2023/lab6/results/office-speed015-full-oopdfdbc
- 原速回放：/root/autodl-tmp/vnav2023/lab6/results/office-speed015-source1x-j2nec0l_
- 以上各含SUMMARY.json、INDEPENDENT_VERIFICATION.json、ros_evidence.bag、input_stamps.csv、STATUS_EVENTS.json、backend/metrics.csv、input_hashes.jsonl、hybrid_candidates.jsonl。
- 原始参考：/root/autodl-tmp/vnav2023/lab6/results/office-shared013-full-36y8tynz
- profiling：/root/autodl-tmp/vnav2023/lab6/results/office-profile014-baseline-ukxxccwc
- 失败016：/root/autodl-tmp/vnav2023/lab6/results/office-speed016-parallel-4uztwrji
- 代码与运行/核验日志：/root/autodl-tmp/vnav2023/lab6/versions/015；build/full.log、full_verify.log、source1x.log、source1x_verify.log。
- 数值比较及原速总年龄统计：/root/autodl-tmp/vnav2023/lab6/SPEED_COMPARISON.json。
- 各版本源文件校验和：versions/014、015、016/SOURCE_SHA256.json；每次运行SUMMARY另保留运行时源码哈希。

后续如果目标是严格实时，应继续处理复杂帧的前端尾延迟、初始化计算和ROS序列化/拷贝；不能靠丢帧或隐藏发送滞后来声称达标。本轮已完成保持数值结果的显著加速。
