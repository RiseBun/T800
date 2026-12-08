# 实机导航执行层：开发与验收边界

后续已完成有人看护的首次约2m直线目标，停稳位置误差5.53cm、朝向误差4.66°，用户现场确认无异常。新增显式 `--attended-trial` 有界测试入口，普通自动路线和验收记录仍未开放；具体限制及实测证据见[ATTENDED_POINT_NAVIGATION_20261127.md](ATTENDED_POINT_NAVIGATION_20261127.md)。下文保留最初开发阶段的范围与参数，普通配置不等于本次专项测试配置。

后续手柄基线：已完成311秒只读录制，前向策略输出门槛约0.20m/s，松杆后前向指令约0.31—0.84秒才清零；头部基本保持，腰实际偏差峰值约4.46°，超过原固定容差。未生成真机执行验收记录，见[MANUAL_MOTION_BASELINE_20261127.md](MANUAL_MOTION_BASELINE_20261127.md)。这些结果不等于ROS显式零速的制动验收。

后续现场准备：连接恢复后实测仍为pd_stand、速度发布者0。已备份Nezha的rl_basic/default.yaml，并仅把head_shake_enable从true改成false（备份后缀embuddy_before_1795776392113833600）；未改死区/滤波/增益、未重启运控、未发送模式或速度。文件修改已读回核对，运行进程是否重载及固定效果尚待进入rl_basic后观察。任务配置实际按键为LB+B进入rl_basic、LB+A返回pd_stand；这是模式切换，可能引起姿态调整，须由现场持手柄人员执行。下文“未改参数”描述的是此前开发阶段。

2026-11-27，T800 Pro `192.168.137.158:/home/ubuntu/embuddy_ws`。

## 本轮范围

用户确认有人持手柄看护，后续明确先完成执行层，地图/实际导航稍后验收。因此本轮不切换步态、不发真实速度、不改原厂运控参数、不启用工作台自动导航按钮。新增默认无运动发布者的单点执行入口，后续通过实机运控验收后再开放。

## 实际底层发现

通过Orin只读访问Nezha `192.168.0.163`，实际运行 `/apps/engineai_robotics/_install` 的 `src_executor t800pro`，安装包 `robotics-engineai-t800pro 2026.10.21-rc1-teleop-default`。这才是底层版本，不能用Orin应用包版本代替。

只读采样时当前状态为 `pd_stand`，可直接切换列表为 `passive`、`rl_basic`、`joint_bridge`、`rl_mjlab`、`rl_mjlab_parallel`、`rl_mjlab_vel`、`rl_mjlab_vel_parallel`。本轮没有发切换请求。

Nezha `assets/config/t800pro/ros2_bridge/default.yaml`启用 `locomotion_interface_node` 并订阅 `/motion/body_vel_cmd`。Orin实际速度接收QoS仍是BEST_EFFORT、VOLATILE、KEEP_LAST(1)。多个遥操作节点存在，外部控制权优先级尚未通过实测。

`rl_basic/default.yaml`含：

```yaml
enable_remote_command_lpf: true
remote_command_cut_off_frequency: 0.1
command_deadband: 0.2
head_shake_enable: true
head_joint_names: [J41_HEAD_PITCH, J42_HEAD_YAW]
```

自动摇头与项目头腰固定要求冲突；死区/滤波可能影响低速和短脉冲，但不能仅凭配置推断ROS指令是否走相同滤波分支，也未测得真实制动响应。原厂配置本轮原样保留，后续须备份、确认加载时机与作用域，再按实际效果验收；不通过增大指令或强杀运控来绕过。

## 代码结构

- `point_follower.py`：机体地图坐标上的单点/最终朝向控制；根据当前静态地图和动态障碍重规划，位置/朝向均达标且反馈速度接近零并保持0.8秒才完成。
- `navigation_executor.py`：真实ROS传感器/定位订阅、Pro参考链补偿、控制权检查、独立100Hz输出线程和数据新鲜度门控，调用原厂BodyVelCmd。
- `navigation_execute.sh`：加载原厂环境及本工作空间后启动，默认只预演。
- `motion_jog_guard.py` / `motion_jog.py`：加入显式PRODUCT选择的43维Pro反馈检查，头腰索引12/41/42；25维旧机仍用12/23/24。没有把Pro手部23/24当作颈部。

执行器自己用机体起点规划，不直接跟随原预览里按雷达位置生成的路径。未知区、障碍、边界均膨胀；实机配置中的停止距离额外加入净空，起点不足就拒绝，不吸附到附近自由栅格。

## 启动与门控

已有可靠定位时，用当前地图和明确地图目标做无速度预演：

```bash
bash ~/embuddy_ws/scripts/navigation_execute.sh \
  /home/ubuntu/embuddy_ws/data/maps/你的地图目录 \
  --goal 地图X 地图Y 朝向弧度 --seconds 20
```

该入口是单点执行器，不是未验收路线的一键放行。需要运行定位/地图到里程计变换、原始世界点云、关节/指令反馈、步态、手柄，并通过持续准备窗口。目标最长60秒，前向上限0.12m/s、转向上限0.3rad/s；不自动倒退、侧移或切换步态。

只有 `--execute --profile <本机验收记录.json>` 才创建真实速度发布者。验收记录绑定本机 `/etc/machine-id` SHA256和PRODUCT，必须记录速度响应、显式零速停止、头腰保持、人工接管已验证，以及测得包络与停止距离。当前没有为真实Pro创建该记录，不能复制测试夹具中的合成记录用于真机。实机配置中的速度死区尚未核定，当前速度上限不代表一定能迈步。

监控话题为 `/embuddy/navigation/execution_status`，每次日志存 `data/navigation_execution/`。输入失效、坐标/地图版本不符、头腰变化、并发控制、手柄动作、执行线程延迟会锁定中止，需要新请求才能恢复。可通行路径暂时堵住时零速等待，通路恢复后重规划，但仍受整体时限限制。停止目标是发零速而非关闭运控或切到下使能模式。

独立线程无法抵御整进程强杀、网络或底层故障；底层超时停车和手柄仲裁必须另外实测。本轮仍使用官方参考机体外参、固定头腰接收时刻配对，关节header为0的问题未消除。它不是已标定的实机导航安全系统。

## 验证

`validate_point_follower.py`做软件闭环：位置到达、最终朝向、停稳保持、限速、堵路及恢复、未知起点拒绝、超时和失效锁定。

`validate_navigation_executor_ros.py`只在域79和本机通信且清除原厂CYCLONEDDS_URI时运行，合成控制器订阅BodyVelCmd、反馈机体移动，验证执行器完整到点闭环、最终归零以及点云掉流中止。合成验收记录仅在测试数据目录；测试不能证明双足步态、脚边盲区和真实停止距离。

后续：先解决并实测原厂头部保持与输入死区/制动，再在正式地图可靠定位、机体起点具有净空后验收低速单点。通过后才把工作台按钮和多点路线接到该执行层。
