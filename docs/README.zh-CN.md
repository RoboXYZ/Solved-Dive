# Solved-Dive

**用两幅 RGB 画面和一只鼠标，控制仿真机械臂。**

[English](../README.md) · [开发与测试](development.md) · [下载原速录像](https://github.com/RoboXYZ/Solved-Dive/releases/download/v0.1.0/drawer-cheese.mp4)

在俯视图选平面位置，在侧视图定高度。遇到障碍物，可以画出绕行的轨迹。对准抽屉把手时，可以锁住夹爪中心，只改变朝向。

![转腕抓住把手，拉开中层抽屉，回正后抓取奶酪并放入抽屉](drawer.gif)

动图以 4 倍速播放。原录像约 67 秒，仿真运行在 2× 档位。我们用浏览器脚本在种子 41 的同一场景连续操作，两次转腕均一次完成，方向误差分别为 0.06° 和 0.07°。奶酪是否入屉由最后的俯视图确认。这是自定义组合任务，不能作为 LIBERO 官方成绩或模型自主操作成功率。

## 第一次运行

使用 Linux、Python 3.11、可用 EGL 的 NVIDIA 显卡和支持 WebGL 2 的浏览器。默认界面无需模型账号。依赖包含 PyTorch，全新环境可能需要数 GB 空间。第一次启动可能下载约 400 MB 的场景资源。

```bash
git clone https://github.com/RoboXYZ/Solved-Dive.git
cd Solved-Dive
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python dive.py
```

终端出现 `RGB ready` 后打开 [操作台](http://127.0.0.1:8805/)。远程运行时，先在本地执行 `ssh -N -L 8805:127.0.0.1:8805 用户名@服务器`。多卡机器可以用 `MUJOCO_EGL_DEVICE_ID=1 python dive.py` 指定显卡。

## 从第一次移动到抓取

1. **点选**。关闭「点完即走」，左图点桌面空处，右图点桌面上方，确认蓝色预览后按回车。单独点右图可原地升降。
2. **画轨迹**。从夹爪白圈出发，在左图画路径。拖动蓝线修改中间位置或高度。「抬起搬运」会补上抬升、平移和下降段。
3. **指向**。在内圆双击方向，夹爪中心保持原位。双击圆心恢复竖直向下。外环调整绕射线的自转，双击外环归零。也可以用双图模式选取第二个空间点来确定方向。
4. **夹紧和松开**。切回点选或画轨迹，执行或清空待执行路径，双击任一视图中的白圈。熟悉后可以打开「点完即走」。
5. **观察结果**。Ghost 仅表示机器人模型预测的姿态，无法保证路径没有碰撞。打开[带帧率的操作台](http://127.0.0.1:8805/?stats=1)可以查看每段动作的浏览器更新率。

默认任务是 `drawer_cheese`。按 Ctrl+C 停止后，用 `python dive.py --task drawer --speed 1` 单独练习开抽屉。其他选项见 `python dive.py --help`。

RGB 模式使用两路标定视角、全景相机和机器人自身状态。页面不接收物体位姿、深度、接触标签或奖励。可选的深度实验与 Skydive 接入见[开发文档](development.md)。本项目仅在仿真中验证。

基于 [RoboParty 的 skydive-RUA](https://github.com/Roboparty/skydive-RUA)。代码按 [GPL-3.0-only](../LICENSE) 发布，详见[第三方声明](../THIRD_PARTY_NOTICES.md)。
