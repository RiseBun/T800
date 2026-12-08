# T800 Pro / Embuddy 系统架构说明

本文档说明众擎 T800 Pro 机器人上原厂服务、`embuddy_ws`（本仓库）、私有 Nav2 运行时以及语音对话模块的边界与调用关系。

## 1. 分层全景

| 层级 | 路径 | 职责 | 托管方式 |
| :--- | :--- | :--- | :--- |
| 原厂底座 | `/app/applications` | `robot_manager`、`sound_hub`、`system_monitor`、`dashboard(:9002)`、`caddy(:8090)`、`foxglove(:8765)`、`code-server(:9004)` | `supervisord` |
| 原厂 SDK | `~/source/engineai_workspace` | `interface_protocol` 消息与服务协议源码 | 静态源码（由 `ros_env.sh` 注入） |
| Odin2 驱动 | `~/odin` | `odin_ros_driver_rev1`，输出点云、里程计与 IMU | 按需由建图/定位/重置拉起 |
| Embuddy 主干 | `~/embuddy_ws`（本仓库） | 建图、定位、示教、模拟、Nav2 导览、动作编排、语音对话及 Web 工作台（`:8088`） | `systemd --user`（`embuddy-web` + `embuddy-cloud-filter`） |
| 私有 Nav2 环境 | `~/embuddy_nav2_overlay` | 独立解包的 Humble Nav2 依赖（避免改动系统 apt 依赖） | 导航执行时临时 `source env.sh` |
| 隔离发令实验室 | `~/embuddy_navigation_lab` | C++ `embuddy_command_writer` 独立编译区（强制 `ROS_DOMAIN_ID=79`） | `scripts/navigation_lab.sh` |

## 2. 控制流与数据流

```mermaid
flowchart TB
    Browser["浏览器 / 手机 / 平板"] -->|":8088 HTTP API"| WebConsole["scripts/web_console.py"]
    WebConsole -->|"建图"| Mapping["mapping.sh -> embuddy_mapping.mapping_session"]
    WebConsole -->|"定位/预览/采点"| Localize["localize.sh -> map_localizer + teach_points_node"]
    WebConsole -->|"路线导览"| RouteExec["route_execution.py -> nav2_live_executor.py"]
    WebConsole -->|"单次动作/即时播报/思考手势"| Gestures["tour_guide_gestures.py + unified_speech.py"]
    WebConsole -->|"语音启停"| VoiceNode["t800_voice_ros2.py -> voice/run_voice.sh -> voice/t800_voice.py"]
    RouteExec -->|"到站讲解"| Gestures
    RouteExec -->|"到站免唤醒问答"| VoiceNode
    VoiceNode -.->|"HTTP 127.0.0.1:8088/api/action (voice/thinking)"| WebConsole
    Odin["Odin2 雷达"] --> CloudFilter["embuddy_mapping.cloud_filter_node"]
    CloudFilter --> Mapping
    CloudFilter --> Localize
    CloudFilter --> RouteExec
    RouteExec -->|"/motion/body_vel_cmd"| Factory["众擎底层运控 (ROS_DOMAIN_ID=69)"]
    Gestures -->|"/motion/joint_motion_plan/request"| Factory
    WebConsole -->|"/hardware/led_control"| Factory
```

## 3. 关键设计约束

1. **不污染原厂系统**：不覆盖 `/opt/ros/humble` 或 `/app/applications`；原厂 80/8090 端口与 Embuddy 8088 端口完全隔离。
2. **明确的安全门控**：所有实机导航必须由操作员勾选看护确认（`attended=true`）并显式触发；停止指令优先无锁发信号（`request_stop`）。
3. **离线可用的工作台**：`web/` 下所有 HTML/CSS/JS 均为本机静态资源，严格 CSP（`default-src 'self'`），无任何外网字体或 CDN 依赖。
4. **配置与源码分离**：API 密钥、地图点云、TTS 缓存和运行日志均留在 `data/` 或用户主目录中，不进入 Git。
