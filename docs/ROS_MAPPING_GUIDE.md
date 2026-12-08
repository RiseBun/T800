# T800 首轮遥控建图

## 地图容量补充（2026-11-27）

网页建图和mapping_session已改为完整地图分块存储，取消100万点的全图截断；预览仍最多60,000点。内存缓存默认256MiB，磁盘至少保留10GiB，会话最长15分钟；处理积压或存储失败会明确结束采集并保留原始录包。

采集中save服务请求异步分块检查点；结束stop后才完成全图PCD和轨迹导出。恢复地图名称末尾为`recovered_v1`，原始地图仍保留。详见[MAPPING_CAPACITY_FIX_20261127.md](MAPPING_CAPACITY_FIX_20261127.md)。下文早期点云累计工具的独立参数不代表网页建图容量。

运行位置：机器人 Orin `/home/ubuntu/embuddy_ws`，Ubuntu 22.04 / ROS2 Humble。
只采集传感器、保存地图与估计定位，不发送走路、转头或关节指令。

## 推荐入口：一个终端建图和可视化

MobaXterm 自带 X server。SSH 会话开启 X11-forwarding 后重新连接，在机器人终端运行：

```bash
bash ~/embuddy_ws/scripts/mapping.sh
```

脚本自动加载环境、复用或启动建图节点、检查 Odin2 感知驱动、打开已配置的 RViz，再开始录制。
机器人重启后，若 Odin2 驱动未运行，默认实机域69下会自动启动它；已有驱动时直接复用，不启动运动控制。
每3秒输出当前等待阶段，区分建图节点、实时传感器和 RViz 的等待。
准备检查通过才开始录制：

- 实机检查原始/世界点云、里程计和 IMU 持续收到至少1秒的有效数据；不以话题存在作为就绪。
- 点云与里程计至少5Hz，IMU至少100Hz，数据最近1秒内仍在更新；设备时间戳递增，跨流时间差不超过2秒。
- 检查点云XYZ字段与采样点、世界坐标名称、位姿有限值与有效四元数。
- 确认保存目录可写、剩余磁盘不少于节点配置（默认10GiB）、MCAP组件和开始/停止/新会话服务可用。
- RViz进程存活且已订阅地图；开窗等待期间传感器仍须保持有效。

检查失败显示具体缺失项，不开始录制；检查结果记录在本轮控制日志目录的 `preflight.json` / `console_result.json`。
检查通过后启动录包，确认MCAP文件实际增长，再显示“建图已开始，可以遥控移动”。
这些是建图软件与输入数据检查，不表示机体起身、运动状态、全局定位或导航已经验收。
看到“建图已开始，可以遥控移动”后再遥控。先遥控停稳，按 Ctrl+C，等待“地图已保存”与实际路径出现。
脚本会停止采集、完成原始录包元数据写入并关闭自己启动的 RViz；不会停止物理机器人。
已有采集正在进行时拒绝接管；上一轮已结束时会自动创建新会话，不覆盖旧地图。
关闭 RViz 窗口也会结束并保存；不要在保存过程中强制结束进程或断电。

如果显示 DISPLAY 为空，先执行 `echo "$DISPLAY"`。正常 X11 转发通常类似 `localhost:10.0`；
空值时检查 MobaXterm 的 SSH 会话设置并重新连接，不要手动设成 `:0`。
机上已经安装 RViz2、xauth，且 SSH 配置为 X11Forwarding yes。
首次登录的 `.Xauthority does not exist` 不足以判断转发失败；检查文件后续是否生成和 DISPLAY 是否正确。
RViz 启动失败时脚本不开始录制，终端显示诊断与日志位置。
诊断保存在 `~/embuddy_ws/data/operation/mapping_console/<时间>/`。
若 RViz 闪退，保留 `rviz.log`、`rviz_diagnostics.json` 和 `console_result.json`。
诊断记录退出码/信号、退出发生阶段、显示环境和配置哈希；不能仅凭 `Stereo is NOT SUPPORTED` 判断故障。

采集结束后保留已正常工作的 Odin2 驱动，便于下一轮快速启动和地图定位；机器人重启后再按需启动。
若不希望脚本启动感知驱动，可使用 `--existing-driver-only`，此时须自行确保驱动已运行。
离线域79或其他话题前缀不会自动启动实机驱动。

无图形采集或隔离测试可用 `bash ~/embuddy_ws/scripts/mapping.sh --no-rviz`。
X11 说明见 [MobaXterm 官方文档](https://mobaxterm.mobatek.net/documentation.html)。

## 这次先验证什么

用 Odin2 自带里程计和已经处于世界坐标的 `cloud/slam` 生成三维 PCD，保留完整原始录包。
这版没有回环优化；走回起点后检查墙面重影、轨迹闭合和漂移，再决定是否引入其他 SLAM 后端。
PCD 是三维地图，不是 Nav2 的二维占据栅格。

## 连接和准备

Windows PowerShell：

```powershell
ssh ubuntu@192.168.137.43
```

进入机器人后：

```bash
cd ~/embuddy_ws
source /app/applications/install/bringup/ros_env.sh
source install/setup.bash
python3 scripts/mapping_control.py status
```

若已有建图节点，直接使用它，不要重复启动。
只有提示服务不存在时，另开 SSH 终端启动并保留该终端：

```bash
cd ~/embuddy_ws
source /app/applications/install/bringup/ros_env.sh
source install/setup.bash
ros2 launch embuddy_bringup mapping.launch.py
```

状态应为 `READY`。若为 `STOPPED`，先创建下一轮空会话，再等 `READY`：

```bash
python3 scripts/mapping_control.py new_session
```

由现场确认机器人原厂系统和遥控器就绪。感知就绪不代表电机就绪。
视野应覆盖房间、墙面和家具；如果大部分画面都是地面或自身腿部，先由现场安全调整观察方向。

## 开始、移动、保存

开始后，确认输出 `success: true`、状态 `RECORDING`，且 `frames` / `voxels` 增长：

```bash
python3 scripts/mapping_control.py start
python3 scripts/mapping_control.py status
```

然后使用原遥控器：

1. 固定头和腰，先走约 2–3 分钟的小范围路线。
2. 缓慢直行、缓慢转向，尽量保持相邻观察区域重叠。
3. 经过墙角和家具，最后回到起点附近，保持静止几秒。

中途保存一个检查点，采集继续：

```bash
python3 scripts/mapping_control.py save
```

结束时先用原遥控器停稳机器人，再执行：

```bash
python3 scripts/mapping_control.py stop
```

这里的 `stop` 只结束采集，不会使物理机器人停止。收到成功响应后，地图和录包元数据已完成写入。
如果返回失败，应检查状态和 recorder.log；不要以为文件夹已出现就已经保存完成。

## 输出与查看

`status` 返回本轮的 `session_dir`，例如：

```text
/home/ubuntu/embuddy_ws/data/mapping/<本轮时间>/
  map.pcd          三维彩色点云，4cm体素
  trajectory.csv   Odin IMU轨迹，保留设备时间
  session.json     状态、参数、异常与点数
  raw_bag/         原始点云、世界点云、IMU、位姿、双目图像、关节、TF
  recorder.log
```

完整地图最多 100 万体素；预览最多 6 万点。`capacity_drops > 0` 表示地图达到容量上限。
默认每 30 秒保存，开始后最多采集 15 分钟，磁盘保留 10GiB；异常会保存已有结果并报告。
一轮结束后使用 `new_session` 创建独立目录，不追加到上轮地图。

在具备 ROS2 Humble 和 RViz2 的图形环境中：

```bash
rviz2 -d ~/embuddy_ws/install/embuddy_bringup/share/embuddy_bringup/rviz/mapping.rviz
```

固定显示坐标 `embuddy_mapping_odom`；地图 `/embuddy/mapping/cloud`，轨迹 `/embuddy/mapping/path`。
预览使用主机发布时间，原始记录保留设备时间；预览的时间处理不代表已完成物理时间同步。

完成第一轮后，检查地图是否具有房间结构、墙面是否重影、返回起点是否漂移。
这三个问题会决定后续 SLAM 与重定位是否需要更换算法，不能用静止点云推断移动精度。

## 保存后加载地图并尝试重定位

这一版实现有初值的局部 ICP 定位。不是任意位置的全局自动找回，也没有回环优化。
算法基于保存的 PCD 与新收到的世界坐标点云，求 `T_map_odom`；不会把世界点云再乘一次里程计。

```bash
source /app/applications/install/bringup/ros_env.sh
source ~/embuddy_ws/install/setup.bash
OPENBLAS_NUM_THREADS=1 ros2 launch embuddy_bringup localization.launch.py \
  map_path:=/home/ubuntu/embuddy_ws/data/mapping/<已保存会话>/map.pcd
```

默认状态 `WAITING_FOR_INITIAL_POSE`，不会默认声称地图原点与新里程计原点相同。
通过 `/embuddy/localization/initial_sensor_pose` 发布 `geometry_msgs/PoseWithCovarianceStamped`，
`header.frame_id=embuddy/map`；它是**当前 Odin IMU 在旧地图中的大致完整位姿**，不是脚底位置。
四元数必须有效；坐标及高度应来自实际地图，不能直接套下面的示例数字。

```bash
ros2 topic pub --once /embuddy/localization/initial_sensor_pose \
  geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: "embuddy/map"}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}'
```

只有确认新旧世界坐标大致一致、准备做同一上电周期对照时，才显式使用单位变换初值：

```bash
OPENBLAS_NUM_THREADS=1 ros2 run embuddy_mapping map_localizer --ros-args \
  -p map_path:=/home/ubuntu/embuddy_ws/data/mapping/<已保存会话>/map.pcd \
  -p initialize_from_guess:=true \
  -p 'initial_map_to_odom:=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'
```

初值数组是 `T_map_odom` 的 x/y/z/roll/pitch/yaw，角度单位弧度。
默认至少连续 3 帧通过重叠率、残差、几何退化与修正幅度检查，才发布有效定位。
平坦地面、重叠不足、初值太远时会拒绝；这时应改善视野或初值，而不是先调低阈值。

| 输出 | 含义 |
|---|---|
| `/embuddy/localization/status` | `LOCALIZED` 且 `valid=true` 才表示本次局部配准有效 |
| `/embuddy/localization/map` | 已加载参考地图，frame=`embuddy/map` |
| `/embuddy/localization/aligned_cloud` | 配准后的当前点云 |
| `/embuddy/localization/sensor_pose` | Odin IMU 在参考地图中的位姿，不是机器人骨盆 |
| `/embuddy/localization/map_to_odom` | 单独发布的变换消息，不写原厂 `/tf` |

数据超过 2 秒不新鲜时停止有效位姿输出；设备时间回跳或里程计突跳要求重新给初值。
定位位姿保留设备时间，不伪装成已完成跨板同步的导航位姿。
当前始终输出 `navigation_ready=false`。移动地图质量、实际重启重定位、机体外参与时间同步通过后，才能接导航。

## 复验

```bash
OPENBLAS_NUM_THREADS=1 python3 scripts/validate_registration.py
env -u CYCLONEDDS_URI ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 \
  python3 scripts/validate_localization_ros.py
env -u CYCLONEDDS_URI ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 \
  python3 scripts/validate_mapping_session.py
```

定位测试使用已知真值的合成场景和 ROS 消息，不等价于实机移动精度验收。
建图测试回放真实 Odin 录包，验证保存、结束、元数据落盘和新会话隔离。
算法参考：[PCL ICP](https://pointclouds.org/documentation/tutorials/iterative_closest_point.html)、
[PCL 法向估计](https://pointclouds.org/documentation/tutorials/normal_estimation.html)。实现使用机上已有 NumPy / SciPy，无固件变更。
