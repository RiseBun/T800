# EngineAI T800 Pro — Embuddy 导览机器人系统

面向众擎（EngineAI）**T800 Pro（43-DOF）** 人形导览机器人的完整二开工程，集成 **Odin2 点云建图与三维重定位**、**Nav2 实机平滑避障导览**、**上肢+灵巧手讲解动作编排**、**语音唤醒与多模态实时对话（Sherpa-ONNX + 百炼 Realtime + 本地/Zenative 知识库）**，以及离线零依赖的 **Embuddy 网页现场控制台（端口 8088）**。

---

## 目录结构

```text
T800/
├── src/                               # ROS2 Humble 功能包（colcon 构建）
│   ├── embuddy_mapping/               # 点云盲区过滤、建图会话、磁盘体素存储、全局/ICP 重定位
│   ├── embuddy_perception/            # Odin2 感知健康、时间域与 43-DOF 头部外参审计
│   ├── embuddy_bringup/               # 建图/定位 launch 与 RViz 配置
│   ├── embuddy_navigation_interfaces/ # CommandLease.msg 租约消息（隔离发令契约）
│   └── embuddy_command_writer/        # 独立 C++ 租约安全发令器（ROS_DOMAIN_ID=79 隔离实验）
├── web/                               # Embuddy 网页现场控制台前端（纯静态、离线零 CDN）
│   ├── index.html                     # 建图 / 定位 / 路线 / 互动四模块工作台
│   ├── style.css                      # 桌面/平板/手机响应式设计系统
│   ├── app.js                         # 画布交互、实时轮询、路线模拟、语音与动作编排
│   └── embuddy-web.service            # systemd --user 服务模板
├── scripts/                           # 运行时调度、Nav2 实机执行器、动作库与运维 CLI
│   ├── web_console.py / .sh           # Embuddy 控制台后端中枢（HTTP :8088 + ROS2 桥接）
│   ├── route_execution.py             # 路线任务状态机与子进程回收
│   ├── nav2_live_executor.py          # Nav2 (SmacPlanner2D + RPP) 实机导览执行器
│   ├── t800_vel_adapter.py            # Nav2 速度 → T800 Pro rl_basic 底层速度适配器
│   ├── tour_guide_gestures.py         # 43-DOF 上肢+灵巧手动作库与统一语音播报
│   ├── t800_voice_ros2.py / .sh       # 语音 ROS2 节点封装（/t800/voice/*）
│   ├── voice_config.py                # 控制台与语音运行时共享配置存储
│   ├── unified_speech.py              # 统一流式 TTS 渲染与本地缓存
│   └── mapping.sh / localize.sh / ... # 建图、定位、点云过滤、示教与点动入口
├── voice/                             # 语音对话运行时（已统一收编进仓库）
│   ├── run_voice.sh                   # PulseAudio 增益校准与语音主启动脚本
│   ├── t800_voice.py                  # 唤醒词监听 + 实时降噪 + 百炼 Realtime / MiniMax 调度
│   ├── minimax_voice.py               # MiniMax 中国大陆流式对话 + WebSocket TTS 引擎
│   ├── local_knowledge.py             # 本地 Markdown 知识库检索
│   ├── zenative_agent.py              # Zenative Agent Invocations API 客户端
│   ├── audio_enhancement.py           # 16 kHz 实时人声降噪增强
│   ├── rnnoise_audio.py               # 48 kHz RNNoise ctypes 封装
│   └── recording_voice_boost.py       # 联调录音响度增强与限幅
├── config/                            # 现场可调参数与脱敏配置模板
│   ├── nav2_tour_params.yaml          # Nav2 代价地图、RPP 控制器与 T800 速度/语音参数
│   ├── cloud_exclusion.json           # 点云盲区剔除盒配置
│   ├── live_navigation.json           # 实机看护导航开关
│   ├── navigation_obstacles.json      # 低矮障碍过滤策略
│   └── voice_config.example.json      # 语音 API 与唤醒词配置模板（无密钥）
├── tools/                             # 独立 C++ 工具（PCL FPFH 全局配准回退）
├── docs/                              # 架构说明与现场操作手册
└── tests/                             # 自动化回归测试（offline 单元测试 + ros 隔离测试）
    ├── run_offline_tests.py           # 一键离线测试运行器
    ├── offline/                       # 零硬件依赖单元测试与 HTTP 契约测试
    └── ros/                           # ROS2 隔离域集成验证
```

---

## 核心架构

详见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。核心运行链路如下：

1. **原厂底座（`/app/applications`）**：`supervisord` 托管 `robot_manager`、`sound_hub`、`dashboard` 等原厂节点，`ROS_DOMAIN_ID=69`，CycloneDDS；所有脚本先 `source /app/applications/install/bringup/ros_env.sh`。
2. **Embuddy 常驻服务（`systemd --user`）**：
   - `embuddy-web.service`：运行 `scripts/web_console.sh`，监听 **`0.0.0.0:8088`**，提供建图、定位、示教、路线模拟、Nav2 实机导览、语音与动作编排、机身灯效控制。
   - `embuddy-cloud-filter.service`：运行 `scripts/cloud_filter.sh`，发布去盲区后的共享点云话题。
3. **语音对话闭环**：工作台或 Nav2 到站问答环节通过 `scripts/run_voice_ros2.sh` → `scripts/t800_voice_ros2.py` → `voice/run_voice.sh` → `voice/t800_voice.py` 启动语音，支持在控制台实时切换 **阿里云百炼（Direct Omni）** 或 **MiniMax（流式 LLM + WS TTS）** 并监控实时延迟与链路健康。

---

## 快速构建与部署（机器人端 Ubuntu 22.04 / ROS2 Humble）

```bash
# 1. 拉取代码到机器人工作空间
git clone https://github.com/RiseBun/T800.git ~/embuddy_ws
cd ~/embuddy_ws

# 2. 编译 ROS2 包与全局配准工具
source /app/applications/install/bringup/ros_env.sh
colcon build --symlink-install --packages-ignore embuddy_command_writer embuddy_navigation_interfaces
source install/setup.bash
bash scripts/build_global_registration.sh

# 3. 兼容旧入口（可选）：将 ~/run_voice.sh 指向仓库内 voice/run_voice.sh
ln -sf ~/embuddy_ws/voice/run_voice.sh ~/run_voice.sh

# 4. 启动 / 重启 Embuddy 工作台
systemctl --user daemon-reload
systemctl --user restart embuddy-cloud-filter.service embuddy-web.service
```

访问控制台：
- 机器人热点：`http://192.168.0.162:8088`
- 开发局域网：`http://<机器人IP>:8088`

---

## 密钥与私有数据安全说明

本仓库**不包含任何 API Key、Client Secret、地图点云、录音或私有知识库**：
- 语音凭据优先由工作台保存至本机 `data/web_console/voice_config.json`（已纳入 `.gitignore`），或放置在 `~/.dashscope_key`、`~/.zenative_env`（权限 `600`）。
- 离线唤醒模型位于 `~/.local/share/t800-wake/model`，RNNoise 动态库位于 `~/.local/lib/libxiaobai-rnnoise.so`。

---

## 运行离线自动化测试

```bash
python3 tests/run_offline_tests.py
```
