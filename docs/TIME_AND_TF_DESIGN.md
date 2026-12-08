# T800 / Odin2 时间与坐标适配分析

日期：2026-11-26。结论基于官网、官方模型、机上SDK和实机只读取数。

## 1. 已确认的安装关系

官方模型固定版本：

https://github.com/engineai-robotics/engineai_robotics_description/blob/1d2d7601f520f716863c32a83abe9c77b26ee06c/t800/urdf/serial_t800.urdf

官网安装说明：

https://engineai.com.cn/open/docs/t800/05/04?entry=home

两处均给出 HEAD_YAW 到 O2S_IMU 的参考安装参数：

```text
xyz = [0.051259, -0.029880, 0.031395] m
rpy = [0, 0.139630, 0] rad
```

这是官方参考值，不是对当前机器逐台标定后的结果。机上 joint_state 是25维数组，本轮腰与头部两轴均为0，尚无动态转头数据用于物理验证。

完整上身链路来自 URDF：

| 关节/索引 | 父 → 子 | 原点xyz/m | 轴 |
|---|---|---|---|
| J12_TORSO_YAW / 12 | LINK_BASE → LINK_WAIST_YAW | 0, 0, 0.10384 | Z |
| J23_HEAD_PITCH / 23 | LINK_WAIST_YAW → LINK_HEAD_PITCH | -0.0113, 0, 0.38604 | Y |
| J24_HEAD_YAW / 24 | LINK_HEAD_PITCH → LINK_HEAD_YAW | 0, 0, 0.040199 | Z |
| LINK_O2S_IMU_Joint / fixed | LINK_HEAD_YAW → LINK_O2S_IMU | 0.051259, -0.02988, 0.031395 | 固定，pitch=0.13963 |

三个关节均为0时，LINK_BASE 到 Odin2 IMU 的位置为：

```text
[0.039959, -0.029880, 0.561474] m
```

LINK_BASE 是机器人模型的机体/骨盆参考，不是地面中心。不能将上述0.561474m当成传感器离地高度。

原厂接口文档与URDF可能有不同关节命名；这里按URDF的J编号关联数组索引。执行动态补偿前仍要核对当前批次关节排列、正方向和零点。

## 2. 必须使用的坐标计算

约定 T_A_B 把B坐标中的点转换到A坐标。

```text
W：Odin2里程计世界
B：LINK_BASE
I：Odin2 IMU

T_B_I(q) = 腰部变换 × 头俯仰变换 × 头偏航变换 × 安装外参
T_W_B(t) = T_W_I(t) × inverse(T_B_I(q(t)))
```

只有 HEAD_YAW→IMU 是静态外参。不能直接把 sensor→body 整段发布为静态TF；应使用与位姿同一时间的关节角，移除头/腰运动带来的假机体运动。

原厂SDK头文件说明低/高频位姿均为 odom→IMU；driver将child命名为device0/base_link，但它不是T800的LINK_BASE。

cloud/slam 已在SDK中变换到世界系，保持世界坐标即可；原始点云仍需核对传感器坐标定义。官网的 T_imu2lidar 按 P_lidar=T_imu2lidar×P_imu 定义，因此若要发布父IMU、子LiDAR的TF，应使用其逆矩阵，不能只按变量名判断方向。单机实际标定/在线外参优先于典型值。当前 lidar2imu/lidar2cam 话题虽可发现，本轮6秒订阅未收到数据，不能用其存在代替测量结果。

## 3. 推荐TF所有权

我们自己的输出全部放在embuddy命名空间，不覆盖原厂TF：

```text
embuddy/map
  └─ embuddy/odom                  地图定位模块；当前未启用
      └─ embuddy/base_link         位姿适配：T_W_B
          └─ embuddy/waist         关节运动学：q12
              └─ embuddy/head_pitch   关节运动学：q23
                  └─ embuddy/head_yaw  关节运动学：q24
                      └─ embuddy/odin_imu   固定安装外参
```

每个child只有一个TF发布者；不要再把原厂device0/base_link静态连接成同一个child，避免双父/重复发布。原厂话题与TF保留用于对照；适配数据使用一致的新frame_id。

Odin-Nav-Stack2给移动底盘的安装方案使用static TF：
https://github.com/ManifoldTechLtd/Odin-Nav-Stack2/blob/main/docs/usage/03_integrate_your_robot.md

这适用于其固定安装假设，不能直接复制到可转头、转腰的T800。后续导航的地面投影base_footprint还需结合机体姿态/离地高度建模，不能从单条头部外参推定。

## 4. 时间域实测

本轮约22秒采样：

| 流 | 消息头时间 | 主机接收时间减消息头时间 |
|---|---|---|
| 关节状态 | Unix秒，约1795678261 | p50约0.16052秒 |
| 机体IMU | Unix秒 | p50约0.16040秒 |
| Odin2高频位姿 | 启动秒，约4113 | p50约1795674148.391秒 |
| Odin2低频位姿 | 启动秒 | p50约1795674148.534秒 |

这些是单向接收观测，包含时钟偏差、算法排队和通信延迟，不能把160ms直接称为网络延迟或精确时钟偏差。高低频位姿也不能分别按各自接收时差独立平移，否则会破坏设备内时间关系。

前一份录包高频时间偏移约1795674148.286秒，新采样约1795674148.391秒，相差约105ms；可能包含漂移与接收条件变化。旧录包估计的常数不能直接用作永久在线参数。

## 5. 官方同步能力与本机边界

厂商资料：

- Odin1公开驱动参数：https://github.com/manifoldsdk/odin_ros_driver
- Odin1Lite PTP说明：https://manifoldtechltd.github.io/wiki/odin_series/odin1lite/14.%20Time%20Synchronization.html

Odin1驱动有内部时间、接收时间、NTP-like对齐等模式；Odin1Lite较新驱动提供set_sync_mode/get_ptp_sync_status等PTP服务。它们不能直接证明当前Odin2Special固件2.0.9/驱动0.11可用。

实机Orin eno1网口支持hardware transmit/receive timestamp、PHC0，可见/dev/ptp0；但未发现已安装ptp4l/chronyc或运行中的PTP进程。当前Odin2驱动未发现时间同步ROS服务/参数。主机网卡能力只是必要条件，不能据此断言设备同步已具备或已开启。

## 6. 实时统一时间域的实施顺序

1. 统一应用基准为Orin系统时间，传感器采样时间与接收时间分别记录。
2. 先确认Nezha与Orin的时钟关系；需双向对时观测或同一可信时间源。不要把关节头时间直接当作Orin时间，也不要通过每帧now覆盖掩盖偏差。前轮Nezha SSH主机密钥不匹配问题尚待可信核对。
3. 优先获取适配本机固件的官方同步接口；确认Odin2Special的PTP/同步模式后，单独测试时钟，不同时升级驱动/固件/建图算法。
4. 若只能做软件时间映射，Odin2所有数据流共用同一个仿射映射 t_host=a*t_device+b，锚定低延迟高频流，并监测残差、重启、回跳、漂移和主机时间跳变。该方法仍有单向延迟偏置，必须标记精度未知。
5. 位姿到达时从关节缓冲区按对应采样时刻插值；没有时间覆盖、关节过期或同步质量不合格时，不发布有效机体位姿。不要用最新关节角替代历史时刻角度。
6. 统一时间后的点云、IMU、里程计、CameraInfo和TF保留原始来源与映射状态，避免重复对齐。前端位姿映射重置时清空相关缓冲并建立新的会话，不允许静默跨设备重启拼图。

位姿位置/姿态补偿不等于速度补偿。机体速度还需考虑传感器杆臂和头部角速度；不能把Odin2原始twist原样复制到机体Odometry。协方差也不能直接照搬。

## 7. 已纳入embuddy_ws的成果与未完成项

- 已加入固定版本官方URDF参考及t800_head_chain.json。
- head_mount_audit可计算25维关节角下的参考T_BASE_IMU及逆矩阵；不发布TF，不控制机器人。
- time_domain_audit可重复采集关节/Odin2时间域数据，不改系统时钟或设备配置。
- 本轮不宣称物理外参标定完成，也不宣称PTP或跨板精确时间同步完成。

正式启用机体TF的验收：固定机体、人工安全转头/转腰时，计算出的机体位姿应基本不动；短程移动返回起点时检查机体轨迹；模拟缺帧、时间回跳、设备重启时输出应失效而非产生跳变。静止零关节数据只能验证公式和参考配置，不能完成上述验收。
