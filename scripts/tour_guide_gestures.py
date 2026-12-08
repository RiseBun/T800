#!/usr/bin/env python3
"""
T800 Pro (43-DOF) 导览讲解动作库 + 灵巧手手势 + 语音播报循环脚本

包含可独立执行的导览动作（整合上肢 13 关节 + 双灵巧手 14 关节），
循环展示时每个动作前自动通过百炼 qwen3-tts-flash 播报“下一个是XX动作”，
退出或 Ctrl+C 时自动平滑复位并切回 rl_basic 恢复正常行走。
"""

import argparse
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import urllib.request
import wave
from pathlib import Path
from typing import Callable, List, Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from interface_protocol.msg import (
    JointMotionPlanRequest,
    JointMotionPlanState,
    MotionState,
    MotionStateRequest,
)

# =====================================================================
# 关节索引与默认增益（与官方 t800pro 配置严格一致）
# =====================================================================
# [12:腰Yaw, 13..17:左臂5轴, 27..31:右臂5轴, 41:头Pitch, 42:头Yaw]
UPPER_INDICES = [12, 13, 14, 15, 16, 17, 27, 28, 29, 30, 31, 41, 42]
LEFT_HAND_INDICES = list(range(20, 27))   # 7 DOF
RIGHT_HAND_INDICES = list(range(34, 41))  # 7 DOF
HAND_INDICES = LEFT_HAND_INDICES + RIGHT_HAND_INDICES  # 14 DOF
ALL_TOUR_INDICES = UPPER_INDICES + HAND_INDICES        # 27 DOF 同步规划

DEFAULT_UPPER_STIFFNESS = [
    500.0,                        # 12: waist
    40.0, 40.0, 20.0, 40.0, 20.0, # 13..17: left arm
    40.0, 40.0, 20.0, 40.0, 20.0, # 27..31: right arm
    100.0, 100.0,                 # 41..42: head
]
DEFAULT_UPPER_DAMPING = [
    10.0,
    1.6, 1.6, 1.6, 1.6, 1.6,
    1.6, 1.6, 1.6, 1.6, 1.6,
    3.5, 3.5,
]

HAND_STIFFNESS = [5.0] * 14
HAND_DAMPING = [0.2] * 14

ALL_STIFFNESS = DEFAULT_UPPER_STIFFNESS + HAND_STIFFNESS
ALL_DAMPING = DEFAULT_UPPER_DAMPING + HAND_DAMPING

# =====================================================================
# 灵巧手基础手势预设（左/右各 7 维，严格处于官方 loose_fist 安全限位内）
# 关节参考：0:拇指侧摆, 1:拇指近节, 2:拇指远节, 3~4:食/中指组, 5~6:无名/小指组
# =====================================================================
LEFT_HAND_OPEN = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
RIGHT_HAND_OPEN = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

LEFT_HAND_RELAXED = [-0.20, 0.18, 0.15, -0.22, -0.18, -0.28, -0.22]
RIGHT_HAND_RELAXED = [0.20, 0.18, 0.15, 0.22, 0.18, 0.28, 0.22]

LEFT_HAND_LOOSE_FIST = [-0.85, 0.62, 0.48, -0.80, -0.58, -0.80, -0.58]
RIGHT_HAND_LOOSE_FIST = [0.85, 0.62, 0.48, 0.80, 0.58, 0.80, 0.58]

LEFT_HAND_SHAKE_GRIP = [-0.45, 0.35, 0.25, -0.45, -0.35, -0.48, -0.35]
RIGHT_HAND_SHAKE_GRIP = [0.45, 0.35, 0.25, 0.45, 0.35, 0.48, 0.35]

# 食指指向 / 强调（前指伸直，拇指与后指微收）
LEFT_HAND_POINT = [-0.70, 0.50, 0.35, 0.0, 0.0, -0.80, -0.58]
RIGHT_HAND_POINT = [0.70, 0.50, 0.35, 0.0, 0.0, 0.80, 0.58]

# 点赞（拇指伸直，四指轻握）
LEFT_HAND_THUMBS_UP = [0.0, 0.0, 0.0, -0.80, -0.58, -0.80, -0.58]
RIGHT_HAND_THUMBS_UP = [0.0, 0.0, 0.0, 0.80, 0.58, 0.80, 0.58]

# 讲解捏合/重点强调（拇指与前指微聚，后指自然微展）
LEFT_HAND_EXPLAIN = [-0.35, 0.28, 0.20, -0.25, -0.15, -0.12, -0.10]
RIGHT_HAND_EXPLAIN = [0.35, 0.28, 0.20, 0.25, 0.15, 0.12, 0.10]

# 比耶 / 两点强调（前指组全展，拇指与后指组收拢）
LEFT_HAND_VICTORY = [-0.75, 0.55, 0.40, 0.0, 0.0, -0.80, -0.58]
RIGHT_HAND_VICTORY = [0.75, 0.55, 0.40, 0.0, 0.0, 0.80, 0.58]

# 自然站立中立上肢姿态（官方 t800pro/motion_plan_shake_hand.yaml）
POSE_NEUTRAL = [
    0.0,                                 # waist
    0.024, 0.081, -0.001, -0.069, 0.000, # left arm
    0.028, -0.084, 0.001, -0.066, 0.000, # right arm
    0.000, 0.000,                        # head
]

try:
    from t800_vel_adapter import load_nav2_tour_config as _load_tour_cfg
    _SPEECH_CFG = _load_tour_cfg().get("speech", {})
except Exception:
    _SPEECH_CFG = {}

TTS_CACHE_DIR = Path(_SPEECH_CFG.get("cache_dir", "/home/ubuntu/embuddy_ws/data/tts_cache"))
SPEAKING_LOCK_FILE = Path("/tmp/embuddy_tour_speaking.lock")
_PLAY_LOCK = threading.Lock()


class _SpeechFinished(Exception):
    """内部控制信号：语音播报结束，立即优雅收手归位"""


class _StopRequested(Exception):
    """内部控制信号：收到外部停止信号，立即中断播报与动作，平滑归位并切回 rl_basic"""


def _boost_wav_loudness(wav_path: Path, gain: float = 2.6) -> None:
    """对 16-bit PCM WAV 做软限幅响度增强，兼顾展厅大音量与防破音"""
    try:
        with wave.open(str(wav_path), "rb") as wf:
            params = wf.getparams()
            if params.sampwidth != 2:
                return
            raw = wf.readframes(params.nframes)
        samples = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
        if samples.size == 0:
            return
        rms = float(np.sqrt(np.mean(samples * samples)))
        # 动态目标 RMS ~0.34（响亮清晰），配合 tanh 软限幅杜绝硬削波爆音
        auto_gain = min(4.2, max(gain, 0.34 / max(rms, 0.02)))
        boosted = np.tanh(samples * auto_gain) * 0.96
        out = np.clip(boosted * 32767.0, -32768, 32767).astype(np.int16)
        tmp = wav_path.with_suffix(".loud.tmp")
        with wave.open(str(tmp), "wb") as wf:
            wf.setparams(params)
            wf.writeframes(out.tobytes())
        tmp.replace(wav_path)
    except Exception as exc:
        print(f"[TTS] 响度增强跳过: {exc}", flush=True)


def _normalize_tts_pronunciation(text: str) -> str:
    """修正专有名词英文读音（仅用于 TTS 合成，不改变控制台展示台词）。
    Syensqo 官方读音为 /ˈsaɪ.əns.koʊ/，拆为标准英文词 "Science Co" 确保首音节精准读作拼音 sai。
    """
    s = str(text or "")
    s = re.sub(r"\bXiaoke\b", "小科", s, flags=re.IGNORECASE)
    s = re.sub(r"\bSyensqo['’]s\b", "Science Co's", s, flags=re.IGNORECASE)
    s = re.sub(r"\bSyensqo\b", "Science Co", s, flags=re.IGNORECASE)
    s = re.sub(r"\bScien\b", "Scion", s)
    return s


class VoiceSpeaker:
    """百炼 qwen3-tts-flash 语音播报（固定清晰男声 Ethan，满音量 + 响度增强 + 本地缓存）"""

    FIXED_VOICE = "Ethan"

    def __init__(self, voice: str = "Ethan", enabled: bool = True):
        self.voice = self.FIXED_VOICE
        self.enabled = enabled
        self.api_key = ""
        self.tts_url = "https://dashscope.aliyuncs.com/api/v1/services/aigc/multimodal-generation/generation"
        self.tts_model = "qwen3-tts-flash"
        if enabled:
            try:
                from voice_config import load_voice_config
                vcfg = load_voice_config()
                if vcfg.get("dashscope_api_key"):
                    self.api_key = str(vcfg["dashscope_api_key"]).strip()
                if vcfg.get("dashscope_tts_url"):
                    self.tts_url = str(vcfg["dashscope_tts_url"]).strip()
                if vcfg.get("dashscope_tts_model"):
                    self.tts_model = str(vcfg["dashscope_tts_model"]).strip()
            except Exception:
                pass
            if not self.api_key:
                key_file = Path.home() / ".dashscope_key"
                if key_file.is_file():
                    self.api_key = key_file.read_text(encoding="utf-8").strip()
                else:
                    self.api_key = os.environ.get("DASHSCOPE_API_KEY", "").strip()
            TTS_CACHE_DIR.mkdir(parents=True, exist_ok=True)
            subprocess.run(["amixer", "-c", "0", "sset", "PCM", "100%", "unmute"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.run(["pactl", "set-sink-mute", "@DEFAULT_SINK@", "0"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.run(["pactl", "set-sink-volume", "@DEFAULT_SINK@", "200%"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _synthesize_segment(self, raw_text: str) -> Optional[Path]:
        tts_text = _normalize_tts_pronunciation(raw_text)
        digest = hashlib.md5(f"v5_pron:{self.tts_model}:{self.voice}:{tts_text}".encode("utf-8")).hexdigest()[:12]
        wav_path = TTS_CACHE_DIR / f"{digest}.wav"
        if wav_path.is_file() and wav_path.stat().st_size > 1000:
            return wav_path
        if not self.api_key:
            print(f"[TTS] 缺少 DASHSCOPE_API_KEY，跳过语音: {raw_text}", flush=True)
            return None
        url = self.tts_url
        body = json.dumps({
            "model": self.tts_model,
            "input": {"text": tts_text, "voice": self.voice},
        }).encode("utf-8")
        req = urllib.request.Request(
            url,
            data=body,
            headers={
                "Authorization": f"Bearer {self.api_key}",
                "Content-Type": "application/json",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=10) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            audio_url = data.get("output", {}).get("audio", {}).get("url", "")
            if not audio_url:
                print(f"[TTS] 返回无音频地址: {data}", flush=True)
                return None
            tmp_path = wav_path.with_suffix(".tmp")
            urllib.request.urlretrieve(audio_url, tmp_path)
            _boost_wav_loudness(tmp_path)
            tmp_path.replace(wav_path)
            return wav_path
        except Exception as exc:
            print(f"[TTS] 合成失败 ({raw_text}): {exc}", flush=True)
            return None

    def _synthesize_to_file(self, text: str) -> Optional[Path]:
        from unified_speech import load_policy, synthesize_cached
        policy = load_policy()
        if policy is not None:
            from voice_config import load_voice_config
            cfg = load_voice_config()
            return synthesize_cached(text, self.api_key, cfg.get("dashscope_ws_url") or "wss://dashscope.aliyuncs.com/api-ws/v1/realtime", policy)
        segments = [seg.strip() for seg in re.split(r"\n\s*\n", str(text or "").strip()) if seg.strip()]
        if not segments:
            return None
        if len(segments) == 1:
            return self._synthesize_segment(segments[0])

        # 多段落文本（例如英文讲解词 + 空行 + 结尾中文互动提示）：逐段合成并在段间插入 1.0 秒自然停顿
        full_key = "\n\n".join(_normalize_tts_pronunciation(seg) for seg in segments)
        digest = hashlib.md5(f"v5_pause10:{self.tts_model}:{self.voice}:{full_key}".encode("utf-8")).hexdigest()[:12]
        out_path = TTS_CACHE_DIR / f"{digest}.wav"
        if out_path.is_file() and out_path.stat().st_size > 1000:
            return out_path

        seg_wavs = []
        for seg in segments:
            w = self._synthesize_segment(seg)
            if w is not None and w.is_file():
                seg_wavs.append(w)
        if not seg_wavs:
            return None
        if len(seg_wavs) == 1:
            return seg_wavs[0]

        try:
            with wave.open(str(seg_wavs[0]), "rb") as wf0:
                params = wf0.getparams()
                sr = params.framerate
                nch = params.nchannels
                sw = params.sampwidth
            silence = b"\x00" * (int(sr * 1.0) * nch * sw)
            chunks = []
            for idx, wp in enumerate(seg_wavs):
                with wave.open(str(wp), "rb") as wf:
                    chunks.append(wf.readframes(wf.getnframes()))
                if idx + 1 < len(seg_wavs):
                    chunks.append(silence)
            tmp = out_path.with_suffix(".tmp")
            with wave.open(str(tmp), "wb") as wf:
                wf.setnchannels(nch)
                wf.setsampwidth(sw)
                wf.setframerate(sr)
                wf.writeframes(b"".join(chunks))
            tmp.replace(out_path)
            return out_path
        except Exception as exc:
            print(f"[TTS] 段落拼接失败，回退首段: {exc}", flush=True)
            return seg_wavs[0]

    def prepare(self, text: str) -> Optional[Path]:
        if not self.enabled or not text.strip():
            return None
        return self._synthesize_to_file(text.strip())

    def _play_wav_pausable(
        self,
        wav_path: Path,
        cancel_event: Optional[threading.Event],
        pause_event: threading.Event,
    ) -> None:
        """支持中途即时暂停（释放播放锁让路给「请让一下」）并在恢复后从断点续播的 WAV 播放。"""
        with wave.open(str(wav_path), "rb") as wf:
            nch = wf.getnchannels()
            sw = wf.getsampwidth()
            sr = wf.getframerate()
            pcm = wf.readframes(wf.getnframes())
        if sw != 2 or not pcm:
            self.play_wav(wav_path, cancel_event=cancel_event, pause_event=None)
            return

        frame_bytes = max(2, nch * sw)
        bytes_per_sec = max(frame_bytes, sr * frame_bytes)
        chunk_bytes = max(frame_bytes, (bytes_per_sec // 12 // frame_bytes) * frame_bytes)  # ~83ms
        rewind_bytes = (int(bytes_per_sec * 0.30) // frame_bytes) * frame_bytes
        pos = 0
        total = len(pcm)
        broken_pipe_retries = 0

        while pos < total:
            if cancel_event is not None and cancel_event.is_set():
                return
            if pause_event.is_set():
                time.sleep(0.05)
                continue

            with _PLAY_LOCK:
                if cancel_event is not None and cancel_event.is_set():
                    return
                if pause_event.is_set():
                    continue
                try:
                    SPEAKING_LOCK_FILE.write_text(str(os.getpid()), encoding="utf-8")
                except OSError:
                    pass
                proc = None
                paused_midway = False
                try:
                    proc = subprocess.Popen(
                        [
                            "pacat",
                            "--playback",
                            "--raw",
                            "--format=s16le",
                            f"--rate={sr}",
                            f"--channels={nch}",
                            "--volume=65536",
                        ],
                        stdin=subprocess.PIPE,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        bufsize=0,
                    )
                    seg_start_pos = pos
                    seg_started_at = time.monotonic()
                    while pos < total:
                        if cancel_event is not None and cancel_event.is_set():
                            proc.kill()
                            proc.wait(timeout=1.0)
                            return
                        if pause_event.is_set():
                            paused_midway = True
                            proc.kill()
                            try:
                                proc.wait(timeout=1.0)
                            except subprocess.TimeoutExpired:
                                pass
                            # 按真实已播放时间回算断点并轻回退 0.30s，续播不吞字
                            played_sec = max(0.0, time.monotonic() - seg_started_at)
                            played_bytes = (int(played_sec * bytes_per_sec) // frame_bytes) * frame_bytes
                            pos = max(0, min(pos, seg_start_pos + played_bytes) - rewind_bytes)
                            break
                        end = min(total, pos + chunk_bytes)
                        try:
                            proc.stdin.write(pcm[pos:end])
                        except BrokenPipeError:
                            broken_pipe_retries += 1
                            if broken_pipe_retries >= 3:
                                return
                            break
                        broken_pipe_retries = 0
                        pos = end
                        # 保持 1x 实时节流（仅预留 ~0.18s 缓冲），确保暂停即时响应且断点精确
                        target_t = seg_started_at + (pos - seg_start_pos) / float(bytes_per_sec) - 0.18
                        while time.monotonic() < target_t:
                            if cancel_event is not None and cancel_event.is_set():
                                proc.kill()
                                proc.wait(timeout=1.0)
                                return
                            if pause_event.is_set():
                                paused_midway = True
                                proc.kill()
                                try:
                                    proc.wait(timeout=1.0)
                                except subprocess.TimeoutExpired:
                                    pass
                                played_sec = max(0.0, time.monotonic() - seg_started_at)
                                played_bytes = (int(played_sec * bytes_per_sec) // frame_bytes) * frame_bytes
                                pos = max(0, min(pos, seg_start_pos + played_bytes) - rewind_bytes)
                                break
                            time.sleep(0.025)
                        if paused_midway:
                            break

                    if not paused_midway and proc.poll() is None:
                        try:
                            proc.stdin.close()
                        except OSError:
                            pass
                        while proc.poll() is None:
                            if cancel_event is not None and cancel_event.is_set():
                                proc.kill()
                                proc.wait(timeout=1.0)
                                return
                            if pause_event.is_set():
                                paused_midway = True
                                proc.kill()
                                try:
                                    proc.wait(timeout=1.0)
                                except subprocess.TimeoutExpired:
                                    pass
                                played_sec = max(0.0, time.monotonic() - seg_started_at)
                                played_bytes = (int(played_sec * bytes_per_sec) // frame_bytes) * frame_bytes
                                pos = max(0, min(total, seg_start_pos + played_bytes) - rewind_bytes)
                                break
                            time.sleep(0.03)
                finally:
                    if proc is not None and proc.poll() is None:
                        try:
                            proc.kill()
                        except OSError:
                            pass
                    try:
                        SPEAKING_LOCK_FILE.unlink(missing_ok=True)
                    except OSError:
                        pass

    def play_wav(
        self,
        wav_path: Optional[Path],
        cancel_event: Optional[threading.Event] = None,
        pause_event: Optional[threading.Event] = None,
    ) -> None:
        if wav_path is None or not wav_path.is_file():
            return
        if cancel_event is not None and cancel_event.is_set():
            return
        if pause_event is not None:
            self._play_wav_pausable(wav_path, cancel_event=cancel_event, pause_event=pause_event)
            return
        with _PLAY_LOCK:
            if cancel_event is not None and cancel_event.is_set():
                return
            try:
                SPEAKING_LOCK_FILE.write_text(str(os.getpid()), encoding="utf-8")
            except OSError:
                pass
            proc = None
            try:
                proc = subprocess.Popen(
                    ["paplay", str(wav_path)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                while proc.poll() is None:
                    if cancel_event is not None and cancel_event.is_set():
                        proc.terminate()
                        try:
                            proc.wait(timeout=1.0)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait(timeout=1.0)
                        break
                    time.sleep(0.05)
            finally:
                if proc is not None and proc.poll() is None:
                    try:
                        proc.kill()
                    except OSError:
                        pass
                try:
                    SPEAKING_LOCK_FILE.unlink(missing_ok=True)
                except OSError:
                    pass

    def speak(
        self,
        text: str,
        cancel_event: Optional[threading.Event] = None,
        pause_event: Optional[threading.Event] = None,
    ) -> None:
        print(f"[语音播报] {text}", flush=True)
        if not self.enabled or (cancel_event is not None and cancel_event.is_set()):
            return
        wav_path = self._synthesize_to_file(text)
        self.play_wav(wav_path, cancel_event=cancel_event, pause_event=pause_event)


class TourGestureController(Node):
    """T800 Pro 上肢 + 灵巧手同步动作规划器封装"""

    def __init__(self, speaker: VoiceSpeaker, stop_event: Optional[threading.Event] = None):
        super().__init__("tour_guide_gesture_controller")
        self.speaker = speaker
        self.stop_event: Optional[threading.Event] = stop_event
        self._in_recovery: bool = False
        self.speech_done_event: Optional[threading.Event] = None
        self.suppress_neutral: bool = False
        self.is_neutral: bool = True

        req_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._plan_pub = self.create_publisher(
            JointMotionPlanRequest, "/motion/joint_motion_plan/request", req_qos
        )
        self._mode_pub = self.create_publisher(
            MotionStateRequest, "/motion/set_motion_state", req_qos
        )
        self._plan_state: Optional[JointMotionPlanState] = None
        self._motion_state: Optional[MotionState] = None

        self.create_subscription(
            JointMotionPlanState,
            "/motion/joint_motion_plan/state",
            self._on_plan_state,
            state_qos,
        )
        self.create_subscription(
            MotionState,
            "/motion/motion_state",
            self._on_motion_state,
            state_qos,
        )

    def _on_plan_state(self, msg: JointMotionPlanState):
        self._plan_state = msg

    def _on_motion_state(self, msg: MotionState):
        self._motion_state = msg

    def _check_stop(self) -> None:
        if not self._in_recovery and self.stop_event is not None and self.stop_event.is_set():
            raise _StopRequested()

    def switch_mode(self, target_mode: str, timeout_sec: float = 6.0) -> None:
        if self._motion_state is not None and self._motion_state.current_motion_task == target_mode:
            return
        print(f"[运控] 正在切换到 {target_mode}...", flush=True)
        req = MotionStateRequest()
        req.target_motion_name = target_mode
        self._mode_pub.publish(req)
        last_pub = time.monotonic()
        deadline = last_pub + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self._motion_state is not None and self._motion_state.current_motion_task == target_mode:
                print(f"[运控] 已切换到 {target_mode}", flush=True)
                return
            now = time.monotonic()
            if now - last_pub >= 0.8:
                self._mode_pub.publish(req)
                last_pub = now
        raise RuntimeError(f"切换模式 {target_mode} 超时")

    def wait_ready(self, timeout_sec: float = 8.0) -> None:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            self._check_stop()
            rclpy.spin_once(self, timeout_sec=0.02)
            if (
                self._motion_state is not None
                and self._plan_state is not None
                and self._plan_pub.get_subscription_count() > 0
            ):
                break
        if self._motion_state is None or self._plan_state is None:
            raise RuntimeError("未收到 /motion/motion_state 或 /motion/joint_motion_plan/state")

        if self._motion_state.current_motion_task != "lower_body_balance":
            avail = list(self._motion_state.available_transition_motions)
            if "lower_body_balance" not in avail:
                raise RuntimeError(
                    f"当前模式为 {self._motion_state.current_motion_task}，无法直接切换到 lower_body_balance (可用: {avail})"
                )
            self.switch_mode("lower_body_balance")

        idle_deadline = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < idle_deadline:
            self._check_stop()
            rclpy.spin_once(self, timeout_sec=0.02)
            if self._plan_state.status == JointMotionPlanState.IDLE:
                return
        raise RuntimeError(f"上肢规划器未就绪，当前 status={self._plan_state.status}")

    def execute_segment(
        self,
        joint_indices: List[int],
        target_positions: List[float],
        duration: float,
        stiffness: List[float],
        damping: List[float],
        use_gravity_compensation: bool = True,
    ) -> None:
        """下发单段关节轨迹并同步等待执行完成"""
        self._check_stop()
        if not self._in_recovery and self.speech_done_event is not None and self.speech_done_event.is_set():
            raise _SpeechFinished()
        t0 = time.monotonic()
        while rclpy.ok() and (self._plan_state is None or self._plan_state.status != JointMotionPlanState.IDLE):
            rclpy.spin_once(self, timeout_sec=0.02)
            self._check_stop()
            if not self._in_recovery and self.speech_done_event is not None and self.speech_done_event.is_set():
                raise _SpeechFinished()
            if time.monotonic() - t0 > 5.0:
                raise RuntimeError("等待规划器 IDLE 超时")

        self.is_neutral = False
        next_id = int(self._plan_state.request_id) + 1
        msg = JointMotionPlanRequest()
        msg.request_id = next_id
        msg.request_type = JointMotionPlanRequest.REQUEST_PLAN_EXECUTE
        msg.use_gravity_compensation = bool(use_gravity_compensation)
        msg.joint_indices = [int(i) for i in joint_indices]
        msg.target_positions = [float(x) for x in target_positions]
        msg.target_velocities = []
        msg.execution_time = float(duration)
        msg.stiffness = [float(x) for x in stiffness]
        msg.damping = [float(x) for x in damping]
        self._plan_pub.publish(msg)

        seen_exec = False
        deadline = time.monotonic() + max(duration * 2.5 + 3.0, 5.0)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            st = self._plan_state.status
            if st == JointMotionPlanState.EXECUTING:
                seen_exec = True
            elif seen_exec and st == JointMotionPlanState.IDLE:
                self._check_stop()
                if not self._in_recovery and self.speech_done_event is not None and self.speech_done_event.is_set():
                    raise _SpeechFinished()
                return
        if not seen_exec:
            raise RuntimeError(f"规划器未进入 EXECUTING (request_id={next_id})")

    def move_upper(self, pose: List[float], duration: float = 1.6) -> None:
        self.execute_segment(
            UPPER_INDICES,
            pose,
            duration=duration,
            stiffness=DEFAULT_UPPER_STIFFNESS,
            damping=DEFAULT_UPPER_DAMPING,
            use_gravity_compensation=True,
        )

    def move_hands(
        self,
        left_hand: List[float],
        right_hand: List[float],
        duration: float = 1.0,
    ) -> None:
        self.execute_segment(
            HAND_INDICES,
            list(left_hand) + list(right_hand),
            duration=duration,
            stiffness=HAND_STIFFNESS,
            damping=HAND_DAMPING,
            use_gravity_compensation=False,
        )

    def move_pose(
        self,
        upper: List[float],
        left_hand: List[float] = LEFT_HAND_OPEN,
        right_hand: List[float] = RIGHT_HAND_OPEN,
        duration: float = 1.6,
    ) -> None:
        """同步移动上肢 13 关节 + 双灵巧手 14 关节（共 27 关节）"""
        self.execute_segment(
            ALL_TOUR_INDICES,
            list(upper) + list(left_hand) + list(right_hand),
            duration=duration,
            stiffness=ALL_STIFFNESS,
            damping=ALL_DAMPING,
            use_gravity_compensation=True,
        )

    def hold(self, seconds: float) -> None:
        # 语音同步模式下适度压缩静态停顿，动作过渡更自然连贯
        effective = seconds * 0.55 if self.suppress_neutral else seconds
        end = time.monotonic() + effective
        while rclpy.ok() and time.monotonic() < end:
            self._check_stop()
            if not self._in_recovery and self.speech_done_event is not None and self.speech_done_event.is_set():
                raise _SpeechFinished()
            rclpy.spin_once(self, timeout_sec=0.02)


# =====================================================================
# 基础手部 / 复位函数
# =====================================================================

def action_open_hands(ctrl: TourGestureController, duration: float = 1.2) -> None:
    """张开双手灵巧手"""
    ctrl.move_hands(LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=duration)


def action_relax_hands(ctrl: TourGestureController, duration: float = 1.2) -> None:
    """双手自然微曲放松"""
    ctrl.move_hands(LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=duration)


def action_neutral(ctrl: TourGestureController, duration: float = 1.2, force: bool = False) -> None:
    """回到自然站立中立姿（组合动作连续期间自动跳过，避免垂手顿挫）"""
    if ctrl.suppress_neutral and not force:
        return
    prev_ev = ctrl.speech_done_event
    ctrl.speech_done_event = None
    try:
        ctrl.move_pose(POSE_NEUTRAL, LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=duration)
        ctrl.is_neutral = True
    finally:
        ctrl.speech_done_event = prev_ev


# =====================================================================
# 导览动作函数库
# =====================================================================

def action_welcome_wave(ctrl: TourGestureController) -> None:
    """1. 迎宾挥手动作：举起左手全张手掌挥手 3 次 + 微笑抬头致意"""
    raise_pose = [
        0.0,
        -1.25, 1.12, 0.08, -1.08, -0.09,
        0.028, -0.15, 0.02, -0.10, 0.0,
        -0.05, 0.0,
    ]
    wave_in = [
        0.0,
        -1.08, 1.10, 0.16, -1.78, -0.08,
        0.028, -0.15, 0.02, -0.10, 0.0,
        -0.05, 0.06,
    ]
    wave_out = [
        0.0,
        -1.25, 1.12, 0.08, -1.08, -0.09,
        0.028, -0.15, 0.02, -0.10, 0.0,
        -0.05, -0.06,
    ]
    ctrl.move_pose(raise_pose, LEFT_HAND_OPEN, RIGHT_HAND_RELAXED, duration=2.0)
    for _ in range(3):
        ctrl.move_pose(wave_in, LEFT_HAND_OPEN, RIGHT_HAND_RELAXED, duration=0.55)
        ctrl.move_pose(wave_out, LEFT_HAND_OPEN, RIGHT_HAND_RELAXED, duration=0.55)
    action_neutral(ctrl, duration=1.8)


def action_explain(ctrl: TourGestureController) -> None:
    """2. 讲解动作：双手胸前展开托举 + 讲解捏合/舒展手势交替强调与环视"""
    explain_base = [
        0.0,
        -0.45, 0.25, 0.18, -1.05, -0.35,
        -0.45, -0.25, -0.18, -1.05, 0.35,
        0.0, 0.0,
    ]
    explain_left = [
        0.06,
        -0.60, 0.38, 0.10, -0.85, -0.45,
        -0.40, -0.22, -0.18, -1.12, 0.30,
        -0.03, 0.18,
    ]
    explain_right = [
        -0.06,
        -0.40, 0.22, 0.18, -1.12, -0.30,
        -0.60, -0.38, -0.10, -0.85, 0.45,
        -0.03, -0.18,
    ]
    ctrl.move_pose(explain_base, LEFT_HAND_EXPLAIN, RIGHT_HAND_EXPLAIN, duration=1.6)
    ctrl.move_pose(explain_left, LEFT_HAND_OPEN, RIGHT_HAND_EXPLAIN, duration=1.1)
    ctrl.hold(0.4)
    ctrl.move_pose(explain_right, LEFT_HAND_EXPLAIN, RIGHT_HAND_OPEN, duration=1.3)
    ctrl.hold(0.4)
    ctrl.move_pose(explain_base, LEFT_HAND_EXPLAIN, RIGHT_HAND_EXPLAIN, duration=1.0)
    action_neutral(ctrl, duration=1.6)


def action_present_left(ctrl: TourGestureController) -> None:
    """3. 左侧指引动作：腰头微左转 + 左臂斜前左侧摊掌全张指引"""
    pose_left = [
        0.14,
        -0.55, 0.65, -0.15, -0.45, -0.50,
        0.028, -0.084, 0.001, -0.066, 0.0,
        0.0, 0.28,
    ]
    ctrl.move_pose(pose_left, LEFT_HAND_OPEN, RIGHT_HAND_RELAXED, duration=1.8)
    ctrl.hold(1.2)
    action_neutral(ctrl, duration=1.8)


def action_present_right(ctrl: TourGestureController) -> None:
    """4. 右侧指引动作：腰头微右转 + 右臂斜前右侧摊掌全张指引"""
    pose_right = [
        -0.14,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.55, -0.65, 0.15, -0.45, 0.50,
        0.0, -0.28,
    ]
    ctrl.move_pose(pose_right, LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=1.8)
    ctrl.hold(1.2)
    action_neutral(ctrl, duration=1.8)


def action_welcome_open_arms(ctrl: TourGestureController, *, waist_yaw: float = 0.0) -> None:
    """5. 双手欢迎动作：双臂同步斜前方敞开 + 双手全张欢迎参观"""
    pose_open = [
        0.0,
        -0.52, 0.55, -0.10, -0.55, -0.45,
        -0.52, -0.55, 0.10, -0.55, 0.45,
        -0.04, 0.0,
    ]
    left_hand, right_hand = LEFT_HAND_OPEN, RIGHT_HAND_OPEN
    if waist_yaw > 0.0:
        pose_open[6:11] = POSE_NEUTRAL[6:11]
        right_hand = RIGHT_HAND_RELAXED
    elif waist_yaw < 0.0:
        pose_open[1:6] = POSE_NEUTRAL[1:6]
        left_hand = LEFT_HAND_RELAXED
    ctrl.move_pose(pose_open, left_hand, right_hand, duration=1.8)
    if waist_yaw:
        # 手臂展开后，只改变腰关节目标。
        pose_turned = [waist_yaw, *pose_open[1:]]
        ctrl.move_pose(pose_turned, left_hand, right_hand, duration=2.0)
    ctrl.hold(1.2)
    action_neutral(ctrl, duration=1.8)


def action_welcome_open_right(ctrl: TourGestureController) -> None:
    """右手侧展，腰顺时针转 30 度。"""
    action_welcome_open_arms(ctrl, waist_yaw=math.radians(-30))


def action_welcome_open_left(ctrl: TourGestureController) -> None:
    """左手侧展，腰逆时针转 30 度。"""
    action_welcome_open_arms(ctrl, waist_yaw=math.radians(30))


def action_handshake(ctrl: TourGestureController) -> None:
    """6. 礼仪握手动作：伸出张开的右手 → 柔和轻握 → 松开收回"""
    pose_shake = [
        0.0,
        0.024, 0.081, -0.001, -0.069, 0.000,
        -0.47, 0.255, 0.161, -0.731, 0.028,
        0.0, 0.0,
    ]
    ctrl.move_pose(pose_shake, LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=1.8)
    ctrl.move_hands(LEFT_HAND_RELAXED, RIGHT_HAND_SHAKE_GRIP, duration=0.7)
    ctrl.hold(0.8)
    ctrl.move_hands(LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=0.6)
    action_neutral(ctrl, duration=1.8)


def action_point_left(ctrl: TourGestureController) -> None:
    """7. 左手重点指向动作：左臂指向左侧展品 + 左手食指指向手势"""
    pose_pt_left = [
        0.16,
        -0.75, 0.55, -0.10, -0.25, -0.15,
        0.028, -0.084, 0.001, -0.066, 0.0,
        -0.04, 0.30,
    ]
    ctrl.move_pose(pose_pt_left, LEFT_HAND_POINT, RIGHT_HAND_RELAXED, duration=1.8)
    ctrl.hold(1.2)
    action_neutral(ctrl, duration=1.8)


def action_point_right(ctrl: TourGestureController) -> None:
    """8. 右手重点指向动作：右臂指向右侧展品 + 右手食指指向手势"""
    pose_pt_right = [
        -0.16,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.75, -0.55, 0.10, -0.25, 0.15,
        -0.04, -0.30,
    ]
    ctrl.move_pose(pose_pt_right, LEFT_HAND_RELAXED, RIGHT_HAND_POINT, duration=1.8)
    ctrl.hold(1.2)
    action_neutral(ctrl, duration=1.8)


def action_point_up(ctrl: TourGestureController) -> None:
    """9. 上方大屏指引动作：抬头 + 右臂斜上方指向 + 食指指向手势"""
    pose_up = [
        -0.08,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -1.35, -0.30, 0.05, -0.30, 0.10,
        -0.22, -0.12,
    ]
    ctrl.move_pose(pose_up, LEFT_HAND_RELAXED, RIGHT_HAND_POINT, duration=2.0)
    ctrl.hold(1.3)
    action_neutral(ctrl, duration=2.0)


def action_thumbs_up(ctrl: TourGestureController) -> None:
    """10. 右手点赞动作：右臂胸前抬起竖大拇指 + 轻微点头肯定"""
    pose_thumb = [
        0.0,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.55, -0.12, -0.15, -1.25, 0.20,
        -0.04, 0.0,
    ]
    pose_nod = list(pose_thumb)
    pose_nod[11] = 0.12  # 轻轻点头
    ctrl.move_pose(pose_thumb, LEFT_HAND_RELAXED, RIGHT_HAND_THUMBS_UP, duration=1.6)
    ctrl.move_pose(pose_nod, LEFT_HAND_RELAXED, RIGHT_HAND_THUMBS_UP, duration=0.5)
    ctrl.move_pose(pose_thumb, LEFT_HAND_RELAXED, RIGHT_HAND_THUMBS_UP, duration=0.5)
    ctrl.hold(0.6)
    action_neutral(ctrl, duration=1.6)


def action_double_thumbs_up(ctrl: TourGestureController) -> None:
    """11. 双手点赞动作：双臂胸前抬起 + 双手竖大拇指点赞"""
    pose_both = [
        0.0,
        -0.55, 0.15, 0.15, -1.25, -0.20,
        -0.55, -0.15, -0.15, -1.25, 0.20,
        -0.05, 0.0,
    ]
    ctrl.move_pose(pose_both, LEFT_HAND_THUMBS_UP, RIGHT_HAND_THUMBS_UP, duration=1.7)
    ctrl.hold(1.2)
    action_neutral(ctrl, duration=1.7)


def action_count_points(ctrl: TourGestureController) -> None:
    """12. 分点计数讲解动作：右手依次做“第一点 → 第二点 → 全面展开”手势"""
    pose_c1 = [
        0.0,
        -0.30, 0.18, 0.12, -0.85, -0.20,
        -0.55, -0.18, -0.10, -1.15, 0.15,
        0.0, 0.10,
    ]
    pose_c2 = [
        0.0,
        -0.30, 0.18, 0.12, -0.85, -0.20,
        -0.62, -0.28, -0.08, -1.05, 0.25,
        0.0, -0.10,
    ]
    pose_c3 = [
        0.0,
        -0.45, 0.35, 0.05, -0.85, -0.35,
        -0.50, -0.35, -0.05, -0.85, 0.35,
        -0.03, 0.0,
    ]
    ctrl.move_pose(pose_c1, LEFT_HAND_RELAXED, RIGHT_HAND_POINT, duration=1.4)
    ctrl.hold(0.7)
    ctrl.move_pose(pose_c2, LEFT_HAND_RELAXED, RIGHT_HAND_VICTORY, duration=1.0)
    ctrl.hold(0.7)
    ctrl.move_pose(pose_c3, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=1.1)
    ctrl.hold(0.7)
    action_neutral(ctrl, duration=1.6)


def action_bow_greet(ctrl: TourGestureController) -> None:
    """13. 礼仪致意动作：双手腹前自然微合 + 头部温和前倾致意"""
    pose_ready = [
        0.0,
        -0.25, 0.05, 0.35, -0.75, -0.20,
        -0.25, -0.05, -0.35, -0.75, 0.20,
        0.0, 0.0,
    ]
    pose_bow = list(pose_ready)
    pose_bow[11] = 0.26  # 温和低头致意
    ctrl.move_pose(pose_ready, LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=1.5)
    ctrl.move_pose(pose_bow, LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=1.0)
    ctrl.hold(0.9)
    ctrl.move_pose(pose_ready, LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=1.0)
    action_neutral(ctrl, duration=1.5)


def action_hand_on_chest(ctrl: TourGestureController) -> None:
    """14. 抚胸致谢动作：右手张掌轻放左胸前 + 微微点头表达感谢"""
    pose_chest = [
        0.0,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.48, 0.28, -0.45, -1.45, 0.30,
        0.10, 0.0,
    ]
    ctrl.move_pose(pose_chest, LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=1.8)
    ctrl.hold(1.3)
    action_neutral(ctrl, duration=1.8)


def action_please_follow(ctrl: TourGestureController) -> None:
    """15. 请跟我来动作：右手向前展臂示意路径，再向怀侧轻招手邀请跟随"""
    pose_forward = [
        -0.12,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.75, -0.25, 0.05, -0.35, 0.45,
        0.0, -0.18,
    ]
    pose_beckon_in = [
        -0.06,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.55, -0.20, 0.05, -1.15, 0.45,
        0.0, 0.0,
    ]
    ctrl.move_pose(pose_forward, LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=1.6)
    for _ in range(2):
        ctrl.move_pose(pose_beckon_in, LEFT_HAND_RELAXED, RIGHT_HAND_EXPLAIN, duration=0.7)
        ctrl.move_pose(pose_forward, LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=0.7)
    action_neutral(ctrl, duration=1.6)


def action_please_wait(ctrl: TourGestureController) -> None:
    """16. 请稍等示意动作：右手胸前立掌全张微前推，柔和示意请稍候"""
    pose_wait = [
        0.0,
        0.024, 0.081, -0.001, -0.069, 0.0,
        -0.68, -0.10, 0.05, -1.05, -0.10,
        0.0, 0.0,
    ]
    ctrl.move_pose(pose_wait, LEFT_HAND_RELAXED, RIGHT_HAND_OPEN, duration=1.5)
    ctrl.hold(1.3)
    action_neutral(ctrl, duration=1.6)


def action_listen_attentive(ctrl: TourGestureController) -> None:
    """17. 专注倾听动作：头部微微侧倾并轻点头，双手腹前自然微合"""
    pose_listen_1 = [
        0.04,
        -0.28, 0.12, 0.25, -0.82, -0.15,
        -0.28, -0.12, -0.25, -0.82, 0.15,
        0.08, 0.14,
    ]
    pose_listen_2 = [
        -0.04,
        -0.28, 0.12, 0.25, -0.82, -0.15,
        -0.28, -0.12, -0.25, -0.82, 0.15,
        0.14, -0.10,
    ]
    ctrl.move_pose(pose_listen_1, LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=1.4)
    ctrl.hold(0.6)
    ctrl.move_pose(pose_listen_2, LEFT_HAND_RELAXED, RIGHT_HAND_RELAXED, duration=1.0)
    ctrl.hold(0.6)
    action_neutral(ctrl, duration=1.5)


def action_thinking(ctrl: TourGestureController) -> None:
    """Left forearm across the chest, with the right hand below the chin."""
    pose_think = [
        0.0,
        -0.6862, -0.3397, -1.3552, -1.1328, -0.3040,
        -0.8403, 0.3700, 0.6688, -1.6359, 0.2526,
        0.0, 0.0,
    ]
    # Extend the thumb and the coupled index/middle group.
    right_hand_thinking = [0.0, 0.0, 0.0, 0.0, 0.0, 0.80, 0.58]
    ctrl.move_pose(pose_think, LEFT_HAND_RELAXED, right_hand_thinking, duration=1.8)
    ctrl.hold(1.5)
    action_neutral(ctrl, duration=1.8)


def action_applause(ctrl: TourGestureController) -> None:
    """19. 鼓掌欢迎动作：双手全张在胸前轻快合掌-微开 3 次"""
    clap_open = [
        0.0,
        -0.55, 0.12, 0.35, -1.15, 0.35,
        -0.55, -0.12, -0.35, -1.15, -0.35,
        -0.04, 0.0,
    ]
    clap_close = [
        0.0,
        -0.55, -0.04, 0.45, -1.25, 0.40,
        -0.55, 0.04, -0.45, -1.25, -0.40,
        -0.04, 0.0,
    ]
    ctrl.move_pose(clap_open, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=1.5)
    for _ in range(3):
        ctrl.move_pose(clap_close, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=0.45)
        ctrl.move_pose(clap_open, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=0.45)
    action_neutral(ctrl, duration=1.6)


def action_victory_photo(ctrl: TourGestureController) -> None:
    """20. 比耶合影动作：右手举至肩侧比耶剪刀手 + 头部俏皮微偏"""
    pose_v = [
        0.0,
        -0.20, 0.18, 0.05, -0.45, 0.0,
        -1.05, -0.55, -0.10, -1.45, 0.10,
        -0.06, 0.14,
    ]
    ctrl.move_pose(pose_v, LEFT_HAND_RELAXED, RIGHT_HAND_VICTORY, duration=1.8)
    ctrl.hold(1.8)
    action_neutral(ctrl, duration=1.8)


def action_farewell_wave(ctrl: TourGestureController) -> None:
    """21. 双手挥手告别动作：双臂高举全张手掌同步挥手 3 次送客"""
    both_out = [
        0.0,
        -1.20, 1.05, 0.08, -1.08, -0.08,
        -1.20, -1.05, -0.08, -1.08, 0.08,
        -0.05, 0.0,
    ]
    both_in = [
        0.0,
        -1.05, 1.02, 0.15, -1.70, -0.08,
        -1.05, -1.02, -0.15, -1.70, 0.08,
        -0.05, 0.0,
    ]
    ctrl.move_pose(both_out, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=2.0)
    for _ in range(3):
        ctrl.move_pose(both_in, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=0.55)
        ctrl.move_pose(both_out, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=0.55)
    action_neutral(ctrl, duration=2.0)


def action_cheer_fist(ctrl: TourGestureController) -> None:
    """22. 握拳加油动作：双臂胸前有力收拢 + 双手轻握拳加油鼓劲"""
    pose_cheer = [
        0.0,
        -0.65, 0.25, 0.10, -1.45, 0.0,
        -0.65, -0.25, -0.10, -1.45, 0.0,
        -0.08, 0.0,
    ]
    pose_pump = [
        0.0,
        -0.50, 0.25, 0.10, -1.60, 0.0,
        -0.50, -0.25, -0.10, -1.60, 0.0,
        -0.05, 0.0,
    ]
    ctrl.move_pose(pose_cheer, LEFT_HAND_LOOSE_FIST, RIGHT_HAND_LOOSE_FIST, duration=1.5)
    for _ in range(2):
        ctrl.move_pose(pose_pump, LEFT_HAND_LOOSE_FIST, RIGHT_HAND_LOOSE_FIST, duration=0.5)
        ctrl.move_pose(pose_cheer, LEFT_HAND_LOOSE_FIST, RIGHT_HAND_LOOSE_FIST, duration=0.5)
    action_neutral(ctrl, duration=1.6)


def _ensure_ultraman_sfx_wav() -> Optional[Path]:
    """优先使用已下载的迪迦奥特曼原声战吼 WAV；若文件缺失则回退本地合成音效，零网络延迟。"""
    try:
        TTS_CACHE_DIR.mkdir(parents=True, exist_ok=True)
        tiga_wav = TTS_CACHE_DIR / "ultraman_tiga_shout.wav"
        if tiga_wav.is_file() and tiga_wav.stat().st_size > 10000:
            return tiga_wav
        wav_path = TTS_CACHE_DIR / "ultraman_beam_sfx_v1.wav"
        if wav_path.is_file() and wav_path.stat().st_size > 10000:
            return wav_path
        sr = 24000
        dur = 3.6
        t = np.linspace(0.0, dur, int(sr * dur), endpoint=False, dtype=np.float64)
        sig = np.zeros_like(t)

        # 1) 0.00~0.90s：双臂展开蓄力——上升能量频率扫频 + 泛音
        m1 = t < 0.90
        t1 = t[m1]
        f1 = 260.0 + 1150.0 * (t1 / 0.90) ** 1.6
        phase1 = 2.0 * np.pi * np.cumsum(f1) / sr
        env1 = np.sin(np.pi * (t1 / 0.90)) ** 0.6 * (0.35 + 0.65 * (t1 / 0.90))
        sig[m1] += 0.55 * env1 * (np.sin(phase1) + 0.45 * np.sin(2.0 * phase1) + 0.2 * np.sin(3.0 * phase1))

        # 2) 0.85~1.25s：双臂交叉锁定的瞬间爆发冲击（类似“恰/咻！”能量击发）
        m2 = (t >= 0.85) & (t < 1.30)
        t2 = t[m2] - 0.85
        f2 = 1600.0 * np.exp(-t2 * 4.5) + 420.0
        phase2 = 2.0 * np.pi * np.cumsum(f2) / sr
        env2 = np.exp(-t2 * 6.5) * np.minimum(1.0, t2 / 0.015)
        sig[m2] += 0.85 * env2 * (np.sin(phase2) + 0.5 * np.sin(1.5 * phase2))

        # 3) 0.95~3.55s：经典斯派修姆光线持续颤音（22Hz 昭和光线调制 + 泛音脉冲）
        m3 = (t >= 0.95) & (t < 3.55)
        t3 = t[m3] - 0.95
        env3 = np.minimum(1.0, t3 / 0.08) * np.minimum(1.0, np.maximum(0.0, (2.60 - t3) / 0.45))
        warble = 1.0 + 0.14 * np.sin(2.0 * np.pi * 22.0 * t3)
        am = 0.72 + 0.28 * np.sin(2.0 * np.pi * 19.0 * t3)
        f_base = 580.0 * warble
        ph3 = 2.0 * np.pi * np.cumsum(f_base) / sr
        beam = (
            0.55 * np.sin(ph3)
            + 0.35 * np.sin(2.0 * ph3 + 0.4)
            + 0.22 * np.sin(3.0 * ph3 + 1.1)
            + 0.15 * np.sin(4.5 * ph3)
        )
        # 叠加高频能量嘶鸣质感
        rng = np.random.default_rng(42)
        noise = rng.standard_normal(t3.shape)
        # 简单一阶差分高通 + 柔和权重
        hiss = np.diff(noise, prepend=0.0) * 0.12
        sig[m3] += 0.70 * env3 * am * (beam + hiss)

        # 软限幅响度归一化，确保展厅清晰响亮不破音
        peak = float(np.max(np.abs(sig))) or 1.0
        sig = np.tanh((sig / peak) * 2.2) * 0.94
        pcm = np.clip(sig * 32767.0, -32768, 32767).astype(np.int16)

        tmp = wav_path.with_suffix(".tmp")
        with wave.open(str(tmp), "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes(pcm.tobytes())
        tmp.replace(wav_path)
        return wav_path
    except Exception as exc:
        print(f"[SFX] 生成奥特曼音效失败: {exc}", flush=True)
        return None


def action_ultraman_beam(ctrl: TourGestureController) -> None:
    """23. 奥特曼光线动作（迪迦哉佩利敖光线）：双臂侧展蓄力 -> 右小臂竖直向上 + 左小臂水平横置右肘下方的经典 L 型光线，同步播放奥特曼音效"""
    # 蓄力起手：双臂向两侧平展聚能（迪迦经典起手式）
    pose_charge = [
        0.08,
        -0.85, 0.85, 0.0, -0.35, 0.0,
        -0.85, -0.85, 0.0, -0.35, 0.0,
        -0.05, 0.0,
    ]
    # 经 T800 URDF 正运动学精确验证的迪迦 L 型光线姿态：
    # 右小臂竖直向上 (R_dir ≈ [0, -0.12, +0.99])，左小臂水平横跨胸前托于右肘正下方 4.7cm 处 (L_dir ≈ [0.16, -0.99, 0])
    pose_beam = [
        0.08,
        -0.80, -0.30, -1.40, -1.10, 0.0,   # 左臂：水平横置胸前，掌心向下/伸展承托右肘下方
        -1.05, 0.22, -0.08, -2.02, 0.0,    # 右臂：大臂前伸、小臂99%竖直朝上发射光线
        -0.04, -0.08,                      # 头部微向右侧光线方向注视
    ]
    sfx_thread = None
    if ctrl.speaker.enabled and ctrl.speech_done_event is None:
        sfx_wav = _ensure_ultraman_sfx_wav()
        if sfx_wav is not None:
            sfx_thread = threading.Thread(target=ctrl.speaker.play_wav, args=(sfx_wav,), daemon=True)
            sfx_thread.start()
    ctrl.move_pose(pose_charge, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=0.85)
    ctrl.move_pose(pose_beam, LEFT_HAND_OPEN, RIGHT_HAND_OPEN, duration=0.80)
    ctrl.hold(2.5)
    if sfx_thread is not None:
        sfx_thread.join(timeout=1.5)
    action_neutral(ctrl, duration=1.5)


# =====================================================================
# 动作注册表：(英文标识, 中文播报名称, 函数)
# =====================================================================
def action_early_farewell(ctrl):
    """One wave followed by one bow; no walking or repeated gesture cycle."""
    action_farewell_wave(ctrl)
    action_bow_greet(ctrl)

TOUR_ACTIONS: List[Tuple[str, str, Callable[[TourGestureController], None]]] = [
    ("wave", "迎宾挥手动作", action_welcome_wave),
    ("explain", "讲解动作", action_explain),
    ("present_left", "左侧指引动作", action_present_left),
    ("present_right", "右侧指引动作", action_present_right),
    ("welcome_open", "双手欢迎动作", action_welcome_open_arms),
    ("handshake", "礼仪握手动作", action_handshake),
    ("point_left", "左手重点指向动作", action_point_left),
    ("point_right", "右手重点指向动作", action_point_right),
    ("point_up", "上方大屏指引动作", action_point_up),
    ("thumbs_up", "右手点赞动作", action_thumbs_up),
    ("double_thumbs_up", "双手点赞动作", action_double_thumbs_up),
    ("count_points", "分点计数讲解动作", action_count_points),
    ("bow_greet", "礼仪致意动作", action_bow_greet),
    ("hand_on_chest", "抚胸致谢动作", action_hand_on_chest),
    ("please_follow", "请跟我来动作", action_please_follow),
    ("please_wait", "请稍等示意动作", action_please_wait),
    ("listen", "专注倾听动作", action_listen_attentive),
    ("thinking", "思考动作", action_thinking),
    ("applause", "鼓掌欢迎动作", action_applause),
    ("victory", "比耶合影动作", action_victory_photo),
    ("farewell_wave", "双手挥手告别动作", action_farewell_wave),
    ("early_farewell", "提前结束导览欢送", action_early_farewell),
    ("cheer_fist", "握拳加油动作", action_cheer_fist),
    ("ultraman", "奥特曼光线动作", action_ultraman_beam),
    ("welcome_open_right", "右手侧展·右转腰30度（顺时针）", action_welcome_open_right),
    ("welcome_open_left", "左手侧展·左转腰30度（逆时针）", action_welcome_open_left),
]


FOLLOWUP_COMBO = {
    "wave": ["explain", "welcome_open"],
    "welcome_open": ["explain", "wave"],
    "welcome_open_right": [],
    "welcome_open_left": [],
    "present_right": ["explain", "point_right"],
    "present_left": ["explain", "point_left"],
    "point_right": ["explain", "present_right"],
    "point_left": ["explain", "present_left"],
    "point_up": ["explain", "point_up"],
    "explain": ["count_points", "explain"],
    "count_points": ["explain", "count_points"],
    "farewell_wave": ["hand_on_chest", "farewell_wave"],
    "bow_greet": ["hand_on_chest", "explain"],
    "hand_on_chest": ["explain", "welcome_open"],
}


def _run_action_synced_with_speech(
    ctrl: TourGestureController,
    key: str,
    cn_name: str,
    fn: Callable[[TourGestureController], None],
    speech_text: str,
    action_map: dict,
) -> None:
    """先起手动作 -> 0.45s 后开始播报 -> 动作自动组合/重复匹配语音时长 -> 语音结束立刻平滑收手归位"""
    wav_path = ctrl.speaker.prepare(speech_text)
    if wav_path is None:
        print(f"[执行动作] {key} ({cn_name})（无音频，仅执行主动作）", flush=True)
        fn(ctrl)
        return

    speech_done = threading.Event()

    def _play_worker():
        try:
            # 先让手臂起手 0.45s，再响起清晰男声讲解
            if ctrl.stop_event is not None:
                if ctrl.stop_event.wait(0.45):
                    return
            else:
                time.sleep(0.45)
            print(f"[语音播报] {speech_text}", flush=True)
            ctrl.speaker.play_wav(wav_path, cancel_event=ctrl.stop_event)
        finally:
            speech_done.set()

    combo_keys = [key] + FOLLOWUP_COMBO.get(key, ["explain", key])
    combo_fns = [(k, action_map[k]) for k in combo_keys if k in action_map]

    ctrl.speech_done_event = speech_done
    ctrl.suppress_neutral = True
    player = threading.Thread(target=_play_worker, daemon=True)
    player.start()
    stopped = False
    try:
        idx = 0
        while rclpy.ok() and not speech_done.is_set():
            ctrl._check_stop()
            ckey, cfn = combo_fns[idx % len(combo_fns)]
            print(f"[同步动作] {ckey} (第 {idx + 1} 段)", flush=True)
            cfn(ctrl)
            idx += 1
    except _SpeechFinished:
        print("[同步停止] 讲解词播报结束，动作同步收手归位", flush=True)
    except _StopRequested:
        stopped = True
        raise
    finally:
        ctrl.speech_done_event = None
        ctrl.suppress_neutral = False
        player.join(timeout=2.0)
        if not stopped:
            action_neutral(ctrl, duration=0.8, force=True)


def _run_farewell_once(ctrl, fn, speech_text):
    """One wave/bow sequence while speaking, without repeating to fill the audio."""
    wav_path = ctrl.speaker.prepare(speech_text) if speech_text else None
    if wav_path is None:
        fn(ctrl)
        return
    done = threading.Event()
    errors = []
    def play():
        try:
            if ctrl.stop_event is not None:
                if ctrl.stop_event.wait(0.45):
                    return
            else:
                time.sleep(0.45)
            ctrl.speaker.play_wav(wav_path, cancel_event=ctrl.stop_event)
        except Exception as exc:
            errors.append(exc)
        finally:
            done.set()
    player = threading.Thread(target=play, daemon=True)
    player.start()
    try:
        fn(ctrl)
        while rclpy.ok() and not done.is_set():
            ctrl.hold(0.05)
        if errors:
            raise RuntimeError("欢送播报失败") from errors[0]
    finally:
        player.join(timeout=2.0)


def run_tour_loop(
    ctrl: TourGestureController,
    actions: List[Tuple[str, str, Callable[[TourGestureController], None]]],
    loops: int = 0,
    pause_sec: float = 0.8,
    announce: bool = True,
    speech_text: str = "",
) -> None:
    """循环执行导览动作；带自定义台词时自动与语音时长同步（先动作后发声、说完同步收手）"""
    action_map = {k: f for k, _, f in TOUR_ACTIONS}
    # 带自定义讲解词的单次站点表演：省略开头多余回中，切入模式后直接起手，过渡更丝滑
    if not speech_text:
        action_neutral(ctrl, duration=1.2, force=True)
    round_idx = 0
    while rclpy.ok():
        ctrl._check_stop()
        round_idx += 1
        print(f"\n========== 第 {round_idx} 轮导览动作展示 ==========", flush=True)
        for key, cn_name, fn in actions:
            if not rclpy.ok():
                return
            ctrl._check_stop()
            if key == "early_farewell":
                _run_farewell_once(ctrl, fn, speech_text)
            elif speech_text:
                _run_action_synced_with_speech(ctrl, key, cn_name, fn, speech_text, action_map)
            else:
                if announce:
                    ctrl.speaker.speak(f"下一个是{cn_name}", cancel_event=ctrl.stop_event)
                    ctrl._check_stop()
                print(f"[执行动作] {key} ({cn_name})", flush=True)
                fn(ctrl)
                ctrl.hold(pause_sec)
        if loops > 0 and round_idx >= loops:
            break


def _recover_to_rl_basic(ctrl: TourGestureController, *, force_neutral: bool = False, keep_balance: bool = False) -> None:
    """在 rclpy 仍存活时优雅收尾：等待当前段结束 -> 上肢平滑回到中立姿 -> 切回 rl_basic 行走模式。"""
    ctrl._in_recovery = True
    ctrl.speech_done_event = None
    ctrl.suppress_neutral = False
    try:
        # 补读一次最新运控与规划状态，并等待发布者完成 DDS 匹配
        wait_state_end = time.monotonic() + 3.0
        while (
            rclpy.ok()
            and (
                ctrl._motion_state is None
                or ctrl._plan_state is None
                or ctrl._plan_pub.get_subscription_count() == 0
                or ctrl._mode_pub.get_subscription_count() == 0
            )
            and time.monotonic() < wait_state_end
        ):
            rclpy.spin_once(ctrl, timeout_sec=0.02)
        cur_mode = ctrl._motion_state.current_motion_task if ctrl._motion_state is not None else None
        if cur_mode == "lower_body_balance":
            # 若上肢规划器仍在执行前一段，先等其到达 IDLE 再下发回中指令
            idle_end = time.monotonic() + 4.5
            while rclpy.ok() and ctrl._plan_state is not None and ctrl._plan_state.status != JointMotionPlanState.IDLE and time.monotonic() < idle_end:
                rclpy.spin_once(ctrl, timeout_sec=0.02)
            if force_neutral or not ctrl.is_neutral:
                try:
                    print("[复位] 正在将上肢平滑归位至自然中立姿...", flush=True)
                    action_neutral(ctrl, duration=1.0, force=True)
                    print("[复位] 上肢已归位", flush=True)
                except Exception as exc:
                    print(f"[复位] 上肢归位异常（仍继续尝试切回行走模式）: {exc}", flush=True)
        if not keep_balance:
            try:
                ctrl.switch_mode("rl_basic", timeout_sec=6.0)
            except Exception as exc:
                print(f"[运控] 自动切回 rl_basic 失败: {exc}", flush=True)
    finally:
        ctrl._in_recovery = False


def _probe_current_motion_mode(timeout_sec: float = 1.2) -> Optional[str]:
    """只读探测当前 /motion/motion_state（不创建任何发布者，避免产生 DDS 竞争者）。"""
    probe = Node("tour_gesture_mode_probe")
    state_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    latest = [None]
    probe.create_subscription(MotionState, "/motion/motion_state", lambda m: latest.__setitem__(0, m.current_motion_task), state_qos)
    try:
        end = time.monotonic() + timeout_sec
        while rclpy.ok() and latest[0] is None and time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.02)
        return latest[0]
    finally:
        probe.destroy_node()


def main():
    parser = argparse.ArgumentParser(description="T800 Pro 导览讲解动作库（上肢 + 灵巧手 + 语音循环）")
    parser.add_argument("--list", action="store_true", help="仅列出全部动作，不连接机器人")
    parser.add_argument("--loops", type=int, default=0, help="循环轮数，0 表示无限循环（默认 0）")
    parser.add_argument(
        "--action",
        type=str,
        default="all",
        choices=["all", "none", "reset"] + [a[0] for a in TOUR_ACTIONS],
        help="执行全部循环、仅语音(none)、仅复位回行走模式(reset)或指定单个动作",
    )
    parser.add_argument("--speech", type=str, default="", help="自定义语音台词（设置后与动作时长同步）")
    parser.add_argument("--voice", type=str, default="Ethan", help="TTS 音色（默认 Ethan 男声）")
    parser.add_argument("--no-announce", action="store_true", help="不播报默认的“下一个是XX动作”")
    parser.add_argument("--pause", type=float, default=0.8, help="动作间隔停顿秒数")
    parser.add_argument("--no-voice", action="store_true", help="禁用语音播报")
    parser.add_argument(
        "--keep-balance",
        action="store_true",
        help="退出后保持在 lower_body_balance（默认退出时自动切回 rl_basic 恢复正常行走）",
    )
    args = parser.parse_args()

    if args.list:
        for i, (key, cn_name, fn) in enumerate(TOUR_ACTIONS, 1):
            print(f"{i:2d}. {key:<18s} | {cn_name:<12s} | {fn.__name__}")
        return

    stop_event = threading.Event()

    def _on_stop_signal(signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _on_stop_signal)
    signal.signal(signal.SIGTERM, _on_stop_signal)

    speaker = VoiceSpeaker(voice=args.voice, enabled=(not args.no_voice and args.action != "reset"))

    # 仅语音播报模式（不连接 ROS2 运控，不移动机器人）
    if args.action == "none":
        if args.speech.strip():
            speaker.speak(args.speech.strip(), cancel_event=stop_event)
        return

    # 必须使用 SignalHandlerOptions.NO，防止 SIGINT 立刻关闭 rclpy 导致上肢无法复位、无法切回 rl_basic！
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    # 仅复位回行走模式：若已在 rl_basic 则只读探测后立即退出，不创建任何控制发布者
    if args.action == "reset":
        try:
            cur_mode = _probe_current_motion_mode(timeout_sec=1.2)
            if cur_mode == "rl_basic":
                print("[运控] 已处于 rl_basic 运动模式，无需复位", flush=True)
                return
            ctrl = TourGestureController(speaker, stop_event=stop_event)
            try:
                _recover_to_rl_basic(ctrl, force_neutral=(cur_mode == "lower_body_balance"), keep_balance=False)
            finally:
                ctrl.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        return

    selected = [a for a in TOUR_ACTIONS if a[0] != "early_farewell"] if args.action == "all" else [a for a in TOUR_ACTIONS if a[0] == args.action]

    ctrl = TourGestureController(speaker, stop_event=stop_event)
    interrupted = False
    try:
        ctrl.wait_ready()
        run_tour_loop(
            ctrl,
            selected,
            loops=args.loops,
            pause_sec=args.pause,
            announce=not args.no_announce,
            speech_text=args.speech.strip(),
        )
    except (_StopRequested, KeyboardInterrupt):
        interrupted = True
        print("\n[停止] 收到中断信号，正在停止播报、平滑复位上肢并切回 rl_basic...", flush=True)
    finally:
        stop_event.set()
        _recover_to_rl_basic(ctrl, force_neutral=interrupted, keep_balance=args.keep_balance)
        ctrl.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
