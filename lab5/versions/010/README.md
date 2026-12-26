# Lab5 补充比较

controls 保留两段原始 SIFT 和 LK 的逐对统计。evidence 保存 box、RealSense（0）和 TESSE（1）的比较结果及两段序列各 4 对的稠密光流统计，另附第 400 对的图。flow 文件中的四列依次为图像对序号、时间戳（ns）、位移中位数和 P95（px）。这两项是位移幅度。

在仓库根目录执行 python lab5/versions/010/check.py 可用 NumPy 检查逐对时间戳和内点计数。重新计算时，在已有 AutoDL 环境内从本目录执行以下命令。

    bash build.sh
    for mode in SURF ORB FAST_BRIEF flow; do bash run.sh "$mode"; done

驱动从原服务器 lab5/data/official 读取两个 bag。复算输出在新目录 rerun，首次运行前该目录应为空。SURF 的上游代码由本机 OpenCV contrib 提供，未打包分发。build.sh 校验原实验使用的 surf.cpp 和 surf.hpp 指纹，拼入本实验的接口并链接已安装的 OpenCV 4.13。可用 OPENCV_XFEATURES_SRC 指定同一上游源码目录。这里独立比较描述子，ROS 课程模板入口保持原状。
