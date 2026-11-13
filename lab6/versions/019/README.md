# Lab6 展示窗口

本窗口回放office场景录制数据，并通过ROS实时执行已验证的015混合位姿估计。

```bash
DISPLAY=:99 bash /root/autodl-tmp/vnav2023/scripts/run_lab6_demo.sh
# 原速目标是默认值，也可显式指定
DISPLAY=:99 bash /root/autodl-tmp/vnav2023/scripts/run_lab6_demo.sh --rate 1
# 短段展示
DISPLAY=:99 bash /root/autodl-tmp/vnav2023/scripts/run_lab6_demo.sh --limit 120
```

窗口内容包括实时SIFT对应点、相机图像、固定等轴三维视图、GT与估计机体轨迹，以及旋转RPE、单位平移方向误差、GT辅助机体位置差、高度和速度。图像与当前显示位姿使用同一源时间戳。估计相机位姿通过TBC转换到机体系用于绘图。

点击Pause/Resume或按空格暂停/继续。点击3D/top view切换投影。Esc、Exit、关闭窗口或终端Ctrl+C结束本次演示。暂停时已提交的少量帧会先处理完。

## VNC

沿用Lab5的:99桌面，服务器VNC端口5999。需要从Mac建立隧道时执行：

```bash
ssh -N -L 15999:127.0.0.1:5999 -p 30917 root@connect.westd.seetacloud.com
```

屏幕共享连接vnc://127.0.0.1:15999，使用已有VNC密码。保持隧道窗口开启。

## 数据解释

Lab6显示位姿采用课程约定，使用上一帧GT位姿和GT平移尺度。窗口脚注明确该辅助信息。旋转RPE在界面转换为度，单位平移方向L2与机体位置差的米制量分开呈现。

播放目标倍率由--rate指定。计算量较大时，输入采用有界背压，显示层选取最新的时间戳匹配结果。窗口显示实际绘制帧率和后端队列耗时。源图像与数学估计的顺序和内容保持验证口径。

## 输出与验证

每次运行创建lab6/results/gui019-*，含run.log、GUI_SUMMARY.json和窗口几何信息。对应office-demo019-*包含ROS结果bag、逐帧CSV、SUMMARY.json及输入哈希。

中途退出时，数值运行记录stopped_by_user=true及已处理范围。完整运行成功由该次SUMMARY.success和实际帧数确认。

完整3890帧/3889对可视化验证已经通过：输入射线哈希、初始化和相对位姿与原013参考一致，3889对均正常收敛。界面选取3361个最新对齐样本，平均显示13.475fps；数值运行252.507秒。另有120帧检查确认界面误差读数与后端CSV一致。暂停/恢复和主动运行中Ctrl+C均已实测，所属进程正常清理。完整可视化验证在build/FULL_DEMO_VERIFICATION.json中记录，Git发布时存入evidence/visual_demo。

数值模块robust_pose.py与015锁定哈希相同。新增C++绘图使用独立图像和固定颜色，向私有ROS master发布覆盖图。相机图不经PNG轮询。当前文件目录为独立019版本。
