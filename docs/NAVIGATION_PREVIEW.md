# 导航输入与路径预览

```bash
bash ~/embuddy_ws/scripts/navigation_preview.sh
```

先用Ctrl+C退出原定位终端和地图查看器。新入口自动加载配对地图、检查传感器、全局定位、启动实时障碍预览和RViz。
定位成功后，在RViz工具栏选择 **2D Goal Pose**，点击目的地并拖动朝向。青线表示候选路径，红色表示实时点云障碍。
Ctrl+C退出本次进程。此入口没有速度、运动状态、关节命令发布者，不会驱动机器人。

## 本轮完成的范围

- 参考现有Odin传感器位置的二维A*路径预览；尚非机体路径，也不执行目标朝向调整。
- 地图未知区域及边界禁止通行；障碍与未知区按0.45米预览半径膨胀。这个半径尚未由T800整机包络及停止距离验收。
- 使用原始`cloud/slam`，依照时间匹配的`map_to_odom`转换到地图；点云已经在Odin世界系，不再乘当前Odin位姿。
- 相对地图地面高度0.10～2.10米、距传感器XY小于8米的回波投影成障碍，每格至少2点，最近2秒标记并集。
- 没有可靠自体模型时保留近身回波，可能把机器人手臂/身体算成障碍；不为生成路径而自动清空起点或移到附近可用格。
- 定位失效、地图版本不匹配、点云/位姿/变换过期或时间不匹配：立即发布空路径，取消旧路线显示。
- 当前是验证导航输入的独立预览，不是Nav2执行栈；机上尚未安装Nav2。正式规划/控制层拟接Nav2 Humble，复用这些数据核验成果。

当前障碍保持/衰减仅供预览。2秒后消失不证明空间已清空；未做可靠遮挡射线清空、负障碍、透明物体检测，也不保证低矮障碍或传感器盲区覆盖。
地图`navigation_ready`继续为false，不因存在候选路径而改变。

## 诊断

```bash
source /app/applications/install/bringup/ros_env.sh
source ~/embuddy_ws/install/setup.bash
ros2 topic echo /embuddy/navigation/preview_status
```

`PATH_AVAILABLE`：存在预览路径；`READY`：等待选目标；`BLOCKED`：查看reason。
起点间隙不足可能来自自体回波、附近家具、未知地面或传感器位置并非机体中心。
不应通过缩小半径或删除障碍来掩盖失败，应检查红色回波和真实地面。

只读运动接口/坐标/时间检查：

```bash
python3 ~/embuddy_ws/scripts/navigation_readiness.py
```

报告位于`data/navigation_readiness/<时间>/report.json`，包含原厂运动状态、接口订阅数、25维关节与参考安装矩阵、时间域观测。
参考正运动学公式已实现，但物理外参及头腰运动补偿没有实测验收；不把“最新关节”与“较早Odin位姿”拼成有效机体TF。

## 接通行走前的剩余工作

1. 用可信时间映射对齐Odin与运控关节采样时刻，进行插值和失效保护。
2. 固定机体、人工安全转头/转腰，验证补偿后的机体位置基本不动；短程遥控验证连续性。
3. 测量机体/手臂/步态扫掠包络、近地感知覆盖、停止距离，处理自体过滤与盲区。
4. 接Nav2 Humble规划与局部控制，加入最终速度仲裁、定位/感知失效停车、人工接管及上游指令过期置零。
5. 有现场看护时验证运动接口与低速短距离闭环。

官方速度接口：`BodyVelCmd`，frame=`body`，前进/左移m/s、偏航rad/s，建议100Hz、至少50Hz，显式发送零速度停车。接收端2秒超时不是应用层安全停车策略。
出处：[众擎机体速度控制](https://engineai.com.cn/open/docs/t800/ros2-interface/04?entry=home)。
后续三维障碍层参考：[Nav2 Humble VoxelLayer](https://api.nav2.org/nav2-humble/html/classnav2__costmap__2d_1_1VoxelLayer.html)。

## 验证脚本

- `validate_navigation_geometry.py`：未知区、障碍阻断、膨胀、禁止斜穿墙角、无效起终点、地面/高度裁剪。
- `validate_navigation_preview_ros.py`：隔离域79，非单位变换，路径发布，障碍封路，定位/输入失效清路径。
- `validate_localization_live.py --auto --gui --preview`：真实点云、无初值定位、RViz障碍/路径订阅及退出检查；不发送目标或运动命令。

本轮结果：几何单元测试与隔离ROS端到端测试通过（81点路径，加入障碍封住通道后清空路径；定位/数据失效清空路径）。
实机预览窗口成功启动，但用户确认当时机器人坐着、低头或附近有遮挡；全局搜索仅有约253个有效粗体素，未达到几何门槛，实机路径/障碍叠加验收未完成。测试等待超时后正常关闭自有进程。
只读审计末次状态为`pd_sitdown`，速度话题0发布者、1原厂订阅者，25维关节可读取；关节头时间与Odin启动时间不同域，未宣称同步完成。
