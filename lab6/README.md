# MIT VNAV2023 Lab6

本目录包含Lab6课程ROS包、额外混合算法、实验报告和复现证据。

## 动态演示

在现有AutoDL环境的本仓库根目录执行。

```bash
bash lab6/versions/019/build.sh
DISPLAY=:99 bash lab6/run_demo.sh
# 可选短段：DISPLAY=:99 bash lab6/run_demo.sh --limit 120
```

窗口展示office录制场景的相机图像、SIFT对应点、三维机体运动、GT辅助估计和误差读数。图像与位姿按源时间戳对齐。空格或Pause/Resume控制暂停，3D/top view切换投影，Esc或Ctrl+C退出。桌面沿用VNC :99。显示需要现有环境中的Pillow/Tk。

![Lab6可视化演示](evidence/visual_demo/preview.png)

代码与说明在 `versions/019/`，实际验证在 `evidence/visual_demo/`。原数值入口 `run_best.sh` 保留，用于独立跑完整估计及性能评估。

## 报告与结果

- 正式报告 `report/autumn_lab6_report.pdf`，5页ICRA双栏。
- LaTeX源稿 `report/report.tex`，模板 `report/ieeeconf.cls`，图表和统计 `report/assets/`。
- 课程四方法 `versions/017/lab_6/`，ROS包名 `lab_6`。
- 最佳混合方法 `versions/015/`，日常入口 `run_best.sh`。
- 四方法整段统计和逐帧RPE `evidence/office_four_methods/`。
- 混合方法整段及原速回放验证 `evidence/hybrid_full/`、`evidence/hybrid_source1x/`。
- 课程包实际launch接口验证 `evidence/course_package_smoke/`。
- 理论推导背景笔记 `theory/D1_D2_NOTES.md`，整理后的理论回答在正式报告第II节。

## 在现有AutoDL环境复现

在本仓库根目录执行。

```bash
# 构建课程包并运行四方法短测
bash lab6/versions/017/build.sh
bash lab6/versions/017/run.sh --limit 120 --label submission

# 构建并运行最佳混合算法
bash lab6/versions/015/build.sh
bash lab6/run_best.sh --limit 120 --label submission
# 完整序列可省略--limit 120，原速回放可加--rate 1
```

上述脚本使用已配置AutoDL环境的 `/root/autodl-tmp/vnav2023/scripts/activate_lab6.sh`，ROS1 Noetic、OpenCV4、OpenGV、Eigen、NumPy和SciPy由现有环境提供。数据默认位于 `/root/autodl-tmp/vnav2023/lab6/data/office_ros1/office.bag`。其他机器需先配置等效依赖并调整激活与数据路径。数据集、conda环境、编译产物及完整rosbag留在服务器。

四方法运行器使用原RGB/depth时间戳及GT插值，逐帧确认处理。课程launch名为 `video_tracking.launch`，pose_estimator=0/1/2/3对应5pt/8pt/已知旋转2pt/Arun。cameraCallback实现在 `src/camera_callback.inc`，由 `src/pose_estimation.cpp`包含；calibrateKeypoints和evaluateRPE在该cpp中。底层OpenGV算法和内点重估在include中。

精确ROS输出核验依赖服务器保留的原参考bag。`verify_package.py`和`verify_fast.py`可在同一AutoDL环境中核对新运行。独立判定JSON和逐帧指标已随本目录提供。

## 无需重跑数据的图表复现

```bash
python lab6/tools/plot_results.py
```

此脚本从 evidence 生成办公室基准图表和统计。单抽样及全样本 Arun 图另用 python lab6/versions/024/plots.py。Python 环境需 NumPy 和 Matplotlib。

## 已验证的范围

- office转换数据3890帧，四种课程方法各3889对，全部保存并独立核对ROS输出。
- 混合算法3889/3889收敛，方向L2中位0.03040555、P95 0.25516043；7对方向误差超过90度仍计入结果。
- 加速混合流程226.756秒、17.155帧/秒；原速回放仍有最大6.24秒输入积压。
- 017课程包实际launch回放120帧，952条相对/显示位姿和CSV与旧完整运行同段一致。完整实验来自保留的008/013/015，新包120帧验证范围单独记录。
- RGB-D平移误差采用米，2D方法采用单位方向L2，旋转曲线采用chordal距离。两种平移单位分开呈现。
- 两点法使用课程允许的GT相对旋转。世界位姿显示使用上一帧GT和单目GT尺度。
- 数据来自用户提供ROS2 office ZIP转换，原ROS1课程下载文件的字节身份无法确认。
- [024 补充实验](versions/024/) 包含单次抽样与共识估计、自采穿门与立体深度诊断。逐对结果见 [evidence/024](evidence/024/)，包括估计失败事件和未跑完的降速对照。

SOURCE_MAP.json记录原服务器文件来源，SHA256_MANIFEST.json记录本提交文件校验和。024 的打包改动只涉及文件位置和运行入口。方向误差排除不足 1 mm 的基线，Arun 米制统计使用全部 3889 对。
