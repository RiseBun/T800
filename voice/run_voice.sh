#!/bin/bash
# T800 语音联调：默认喊「小科」唤醒（可在网页控制台自定义），自动保存当次录音。
# 优先读取网页控制台配置（T800_VOICE_CONFIG_PATH），回退到 ~/.dashscope_key 与 ~/.zenative_env。
set -u

VOICE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$VOICE_DIR" || exit 1
export EMBUDDY_WS_ROOT="${EMBUDDY_WS_ROOT:-$(cd -- "$VOICE_DIR/.." && pwd)}"
WAKE_MODEL_DIR="${T800_WAKE_MODEL_DIR:-$HOME/.local/share/t800-wake/model}"

# 确保从 systemd / 网页控制台非交互启动时也能连上本机 PulseAudio
: "${XDG_RUNTIME_DIR:=/run/user/$(id -u)}"
: "${PULSE_SERVER:=unix:${XDG_RUNTIME_DIR}/pulse/native}"
export XDG_RUNTIME_DIR PULSE_SERVER

if [ -z "${DASHSCOPE_API_KEY:-}" ] && [ -r "$HOME/.dashscope_key" ]; then
  export DASHSCOPE_API_KEY="$(cat "$HOME/.dashscope_key")"
fi
if [ -z "${MINIMAX_API_KEY:-}" ] && [ -r "$HOME/.minimax_key" ]; then
  export MINIMAX_API_KEY="$(cat "$HOME/.minimax_key")"
fi

# 可选加载 Zenative Agent 环境变量（6 个 ZENATIVE_* 字段，权限建议 600，不入 git）。
# 若网页控制台已配置，优先使用控制台传入的环境变量；文件不存在时自动降级为纯百炼模式。
if [ -z "${ZENATIVE_API_HOST:-}" ] && [ -r "$HOME/.zenative_env" ]; then
  set -a
  # shellcheck disable=SC1090
  . "$HOME/.zenative_env"
  set +a
fi

# 扬声器拉满：T800 的 USB DAC 硬件满格 56 只有 -8dB，PulseAudio 设 150%(+10.5dB) 补足音量。
if [ "${1:-}" != "--calibrate-noise" ]; then
  amixer -c 0 sset 'PCM' 100% unmute >/dev/null 2>&1
  pactl set-sink-mute @DEFAULT_SINK@ 0 2>/dev/null
  pactl set-sink-volume @DEFAULT_SINK@ 200% 2>/dev/null
fi

# 麦克风拉到 153%。出厂只有 33%(-28.6dB)，等于把声音压掉约 27 倍，
# 不拉满就必须贴着机器人说话。实测 ch3 说话峰值：
#   100% -> 4545，153% -> 4545 附近，250% -> 32015（已顶满量程，出现削顶失真）
# 所以 153% 是"够响且不失真"的取值，不要再往上调。
# PulseAudio 重启会回落到 33%，所以每次都设。
MIC=alsa_input.usb-XF_AIUI-USB-MC_000000MCB_1.2.2-00.multichannel-input
pactl set-source-volume "$MIC" 153% 2>/dev/null
pactl set-default-source "$MIC" 2>/dev/null

echo "麦克风：$(pactl get-source-volume "$MIC" 2>/dev/null | head -1 | sed 's/.*: //')"
echo "扬声器：$(pactl get-sink-volume @DEFAULT_SINK@ 2>/dev/null | head -1 | sed 's/.*: //')"

exec python3 -u "$VOICE_DIR/t800_voice.py" \
  --wake-model-dir "$WAKE_MODEL_DIR" \
  --shared-endpoint \
  --no-barge-in \
  "$@"

