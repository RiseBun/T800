# 三维重定位、二维显示

入口：

```bash
bash ~/embuddy_ws/scripts/localize.sh
```

默认加载二维地图包 `~/embuddy_ws/data/maps/room_20261126_v2`，自动找到其对应的三维 PCD。
三维地图使用点云进行配准，二维图只显示同一map坐标中的XY位置与偏航角。
程序不发布速度、关节、站立或模式切换指令。

## 操作

1. 先退出其他地图查看器或定位终端，保持机器人稳定、头部固定。
2. 运行入口，等待PCD与二维地图哈希/版本校验、传感器就绪和地图加载。
3. 默认无需点击位置；启动后直接用当前三维点云搜索已保存的三维地图。
4. 状态由 `GLOBAL_SEARCH` → `VERIFYING` → `LOCALIZED`。
5. 连续3帧匹配质量通过才出现绿色位置/朝向箭头；失效、过期或地图不匹配时删除箭头，并显示状态。
6. Ctrl+C关闭本次定位和窗口。健康Odin驱动保留，不改变机器人运动状态。

全局流程：3D FPFH特征 → 4次RANSAC候选 → 3D ICP精配准 → 同层其他位置/朝向的歧义检查 → 连续3帧确认。
初始位置、朝向、里程计原点均无需人工提供。全局搜索不使用旧位置、单位变换或建图参考高度作为位置初值。
二维底图只用于显示；匹配和候选精验均使用三维XYZ点云。丢失局部跟踪或设备时间重置后会重新全局搜索。
首次搜索需要等待：当前实机一次完整测试全局匹配约58秒，随后连续帧确认；耗时随地图、场景和计算负载变化。
观察场景不足、只有地面、重复空间、与地图差别过大时保持搜索，不显示有效箭头。
歧义检查在已找到的地面高度附近搜索地图平面位置和24个朝向；这是室内单层的有限搜索，不能证明所有六自由度对称场景唯一。
当前不支持跨楼层唯一性保证。机器人自身不主动运动寻找特征。

人工初值作为可选退路保留：

```bash
bash ~/embuddy_ws/scripts/localize.sh --manual
```

此时在RViz选择 **2D Pose Estimate**，点击Odin大致位置并拖向传感器朝向。
人工二维初始化的高度参考建图轨迹，俯仰/横滚参考当前Odin姿态；坐姿/头部姿态大幅改变时需要核对该人工初值。

全局候选程序已在实机编译，源码变动后重建：

```bash
bash ~/embuddy_ws/scripts/build_global_registration.sh
```

依赖实机现有PCL 1.12、Eigen3、g++、OpenMP；缺少程序会明确报错，不静默退回单位变换。

## 导入其他地图

```bash
bash ~/embuddy_ws/scripts/localize.sh /home/ubuntu/embuddy_ws/data/maps/另一地图目录
```

地图包须包含 `map.yaml`、`map.pgm`、`map_bundle.json`，并能访问匹配的源PCD。
PCD移动位置后可以指定路径，程序仍要求其哈希完全匹配：
新地图包内保存了初始化参考高度，定位不依赖原始录包；原轨迹CSV缺失时不显示历史轨迹。

```bash
bash ~/embuddy_ws/scripts/localize.sh /home/ubuntu/embuddy_ws/data/maps/另一地图目录 \
  --pcd /home/ubuntu/embuddy_ws/data/对应地图.pcd
```

不支持将任意二维图片与无坐标对应关系的PCD拼接。地图版本不匹配时不显示有效位置。

## 输出

- `/embuddy/localization/sensor_pose`：PCD地图中的Odin IMU三维位姿，保留源设备时间。
- `/embuddy/localization/status`：匹配质量、地图ID/版本、有效性、失败原因；navigation_ready仍为false。
- `/embuddy/localization/display`：仅用于二维显示的箭头与状态，使用主机显示时间，不更改原始定位时间。
- `/embuddy/localization/initial_pose_2d`：RViz二维初值，单位米，frame=`embuddy/map`。
- 日志：`~/embuddy_ws/data/operation/localization_console/<时间>/`。

箭头是传感器的位置与朝向，尚不是经头腰运动补偿的T800机体位置。导航前必须完成机体坐标和时间适配。
验证脚本：`validate_global_registration.py`（真实录包+未知坐标变换）、`validate_global_ros.py`（无初值ROS流程+二维显示+时间重置恢复）、`validate_global_rejection.py`（退化/重复场景）、`validate_global_live.py`（新实时点云全局配准）。
原人工初值ROS测试保留。配准残差、人工变换恢复误差都不是实际物理定位精度。
实际设备重启后的重定位与人工遥控移动一致性仍须现场验收。

仅在确认设备里程计未重置、做同一上电周期对照时，可显式使用单位变换初值：

```bash
bash ~/embuddy_ws/scripts/localize.sh --same-odom
```

这条路径不作为真实重启重定位验收。
