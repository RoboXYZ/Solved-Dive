# Solved-Dive

**从操作电脑到操控机器人 · CUA → RUA**

[English](../README.md) · [开发与测试](development.md) · [下载原速录像](https://github.com/RoboXYZ/Solved-Dive/releases/download/v0.1.0/skydive-drawer.mp4)

Solved-Dive 提出一种连接 CUA 与 RUA 的新交互方式。人和智能体共用同一个浏览器界面，看两幅 RGB 画面，用熟悉的点击、拖动和双击操控仿真机械臂。系统将手势转换为三维运动，再通过相机画面反馈结果。

**两次点击确定一个三维航点。** 俯视图点中抽屉把手，侧视图确定高度。需要绕开抽屉边缘时，直接拖动轨迹。双击转盘原地转腕，双击夹爪中心完成抓放。

[![Skydive 重新抓住把手，拉开中层抽屉，放入奶酪后撤离](assets/drawer.gif)](https://github.com/RoboXYZ/Solved-Dive/releases/download/v0.1.0/skydive-drawer.mp4)

**Skydive 拉开中层抽屉，把奶酪放进去** · [下载完整的 89 秒录像](https://github.com/RoboXYZ/Solved-Dive/releases/download/v0.1.0/skydive-drawer.mp4)

第一次没拉开，Skydive 松开夹爪，重新对准把手，第二次成功拉开抽屉。随后它抓起奶酪，放进抽屉，撤开夹爪。全程由 Skydive 根据浏览器画面和操作提示选择落点，共 **30 次单击、8 次双击**。

动图和录像均按原速播放，保留了规划等待和重试过程。仿真机械臂运行在极速档。这是一次 LIBERO 自定义任务实录，最后的俯视画面可见奶酪留在抽屉内。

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

安装后也可以直接运行 `solved-dive`。只需要 RGB 和深度操作台时，可以用 `python -m pip install -e .` 单独安装主包。

默认任务是 `drawer_cheese`。按 Ctrl+C 停止后，用 `python dive.py --task drawer --speed 1` 单独练习开抽屉。其他选项见 `python dive.py --help`。

RGB 模式使用两路标定视角、全景相机和机器人自身状态。页面不接收物体位姿、深度、接触标签或奖励。可选的深度实验与 Skydive 接入见[开发文档](development.md)。本项目仅在仿真中验证。

基于 [RoboParty 的 skydive-RUA](https://github.com/Roboparty/skydive-RUA)。代码按 [GPL-3.0-only](../LICENSE) 发布，详见[第三方声明](../THIRD_PARTY_NOTICES.md)。
