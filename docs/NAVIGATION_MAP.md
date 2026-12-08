# 二维底图第一阶段

源数据：`/home/ubuntu/embuddy_ws/data/mapping/20261126_175353_070847`。
输出：`/home/ubuntu/embuddy_ws/data/maps/room_20261126_v2`。

在已开启X11转发的MobaXterm中查看：

```bash
bash ~/embuddy_ws/scripts/view_map.sh
```

Ctrl+C仅关闭查看器；不录制、不发送运动指令。
白色是重复观测到地面的栅格，黑色是障碍投影，灰色是未知。
橙线为录制时的Odin IMU轨迹，不是当前机器人位置。

## 生成方式与限制

- 5cm分辨率，原始Odin世界XY保持不变；地图平面高度不冒充真实地面坐标。
- 在三维地图低处估计近水平地面，按到该平面的距离分类。
- 从原始MCAP按设备时间插值传感器轨迹，每3帧取一帧；时间无覆盖或轨迹间隔大于250ms时丢弃。
- 点云按12m距离裁剪，排除传感器XY附近0.6m区域；这不是完整机体运动学自体过滤。
- 每个栅格须至少3个独立帧观测到地面，才可标空闲；障碍始终覆盖地面证据。
- 地面带外、障碍高度阈值内的模糊低矮点反复出现时，保持未知。
- 不做没有观测依据的白色填充，不从缺少点云推断空闲，不从近似IMU原点执行射线清除。
- 未完成回环、真实重启重定位、动态机体TF、精确时间同步、低矮/负障碍和全身通行验收。

输出明确标记 `navigation_ready=false`。底图用于检查和后续编辑，不直接接运动控制。

## 文件与接口

| 文件/话题 | 用途 |
|---|---|
| map.pgm + map.yaml | 标准二维占据地图，包含分辨率和原点 |
| map_bundle.json | 来源、PCD哈希、地图ID、版本、参数与未验证项 |
| evidence.npz | 各栅格地面、障碍、模糊高度证据计数 |
| points.yaml / routes.yaml | 绑定地图ID及版本的空点位/路线配置，尚无编辑界面 |
| /embuddy/map/grid | 标准nav_msgs/OccupancyGrid |
| /embuddy/map/grid_preview | 与已知栅格一一对应的兼容几何预览 |
| /embuddy/map/recorded_path | 录制轨迹，非实时位置 |

RViz默认使用兼容方格预览。实测该机器X11环境的标准Map插件出现indexed_8bit_image着色器错误；
标准栅格发布仍保留，导航接口不依赖预览显示方式。不修改系统图形库。

## 复现

```bash
source /app/applications/install/bringup/ros_env.sh
source ~/embuddy_ws/install/setup.bash
cd ~/embuddy_ws
OPENBLAS_NUM_THREADS=1 python3 scripts/build_floor_map.py \
  data/mapping/20261126_175353_070847 --output data/maps/room_20261126_v3
OPENBLAS_NUM_THREADS=1 python3 scripts/validate_floor_map.py
```

脚本拒绝覆盖已有输出目录。新增版本后须同时保留其地图版本与点位/路线版本绑定。

下一步是验证新地图的真实重定位并建立机体位姿，再接单点导航；当前不执行自动行走。
