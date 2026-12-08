#!/usr/bin/env python3
"""T800 语音对话 ROS2 节点封装（t800_voice_node）。

暴露标准 ROS2 话题与服务，统一管理唤醒词对话模式（wake）与免唤醒持续问答模式（direct_qa）：
- 话题 `/t800/voice/status`  (std_msgs/String, JSON)：实时发布运行状态、模式、Zenative 开关与就绪状态
- 话题 `/t800/voice/command` (std_msgs/String)：支持 start_wake / start_qa / stop / restart
- 服务 `/t800/voice/set_enabled` (std_srvs/SetBool)：启停唤醒词语音对话
- 服务 `/t800/voice/set_qa_mode` (std_srvs/SetBool)：启停免唤醒现场问答（--direct-qa）
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from voice_config import (
    default_config_path,
    load_voice_config,
    stop_competing_voice_processes,
    voice_process_env,
)


class T800VoiceNode(Node):
    """将 t800_voice.py 封装为标准 ROS2 节点，支持话题与服务统一启停与模式切换。"""

    def __init__(
        self,
        *,
        workspace_root: Path,
        auto_start: str = "none",
        exit_on_child_exit: bool = False,
    ) -> None:
        super().__init__("t800_voice_node")
        self.workspace_root = Path(workspace_root)
        self.voice_config_path = default_config_path(self.workspace_root)
        self.run_voice_sh = self._resolve_voice_script(self.workspace_root)
        self.exit_on_child_exit = bool(exit_on_child_exit)

        self._lock = threading.RLock()
        self._proc: Optional[subprocess.Popen] = None
        self._mode: str = "idle"  # idle | wake | direct_qa
        self._started_at: Optional[float] = None
        self._last_detail: str = "ROS2 语音节点待命"
        self._should_exit = False

        self._status_pub = self.create_publisher(String, "/t800/voice/status", 10)
        self._cmd_sub = self.create_subscription(String, "/t800/voice/command", self._on_command, 10)
        self._srv_enabled = self.create_service(SetBool, "/t800/voice/set_enabled", self._on_set_enabled)
        self._srv_qa = self.create_service(SetBool, "/t800/voice/set_qa_mode", self._on_set_qa_mode)
        self._timer = self.create_timer(1.0, self._on_timer)

        self.get_logger().info(
            f"t800_voice_node 已启动（config={self.voice_config_path}, auto_start={auto_start}）"
        )
        if auto_start == "wake":
            self.start_voice("wake")
        elif auto_start == "qa":
            self.start_voice("direct_qa")
        else:
            self._publish_status()

    @staticmethod
    def _resolve_voice_script(workspace_root: Path) -> Path:
        candidates = [
            workspace_root / "voice" / "run_voice.sh",
            Path.home() / "run_voice.sh",
            workspace_root.parent / "run_voice.sh",
        ]
        for candidate in candidates:
            if candidate.is_file():
                return candidate
        return candidates[0]

    def _build_env(self) -> dict:
        env = os.environ.copy()
        uid = os.getuid() if hasattr(os, "getuid") else 1000
        env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{uid}")
        env.setdefault("PULSE_SERVER", f"unix:/run/user/{uid}/pulse/native")
        cfg = load_voice_config(self.voice_config_path)
        return voice_process_env(cfg, env, config_path=self.voice_config_path)

    def _is_running_locked(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def _stop_locked(self) -> None:
        proc = self._proc
        self._proc = None
        self._mode = "idle"
        self._started_at = None
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except OSError:
            try:
                proc.terminate()
            except OSError:
                pass
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except OSError:
                try:
                    proc.kill()
                except OSError:
                    pass
            try:
                proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                pass

    def start_voice(self, mode: str = "wake") -> tuple[bool, str]:
        target = "direct_qa" if mode in ("qa", "direct_qa") else "wake"
        with self._lock:
            if self._is_running_locked():
                if self._mode == target:
                    return True, f"语音节点已在 {target} 模式运行"
                self._stop_locked()
            if not self.run_voice_sh.is_file():
                self._last_detail = f"未找到启动脚本: {self.run_voice_sh}"
                self._publish_status()
                return False, self._last_detail

            stopped = stop_competing_voice_processes()
            if stopped:
                self.get_logger().info(f"启动前已平滑停止其他语音进程 pid={stopped}")

            cmd = ["bash", str(self.run_voice_sh)]
            if target == "direct_qa":
                cmd.append("--direct-qa")
            env = self._build_env()
            # 直接继承 stdout/stderr，方便 web_console.py 进度条解析与日志查看
            self._proc = subprocess.Popen(
                cmd,
                cwd=str(self.run_voice_sh.parent),
                env=env,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
            )
            self._mode = target
            self._started_at = time.time()
            self._last_detail = "免唤醒持续问答运行中" if target == "direct_qa" else "唤醒词语音对话运行中"
            self.get_logger().info(f"已启动语音子进程 pid={self._proc.pid} mode={target}")
            self._publish_status()
            return True, self._last_detail

    def stop_voice(self) -> tuple[bool, str]:
        with self._lock:
            was_running = self._is_running_locked()
            self._stop_locked()
            self._last_detail = "语音对话已停止" if was_running else "语音对话未运行"
            self.get_logger().info(self._last_detail)
            self._publish_status()
            return True, self._last_detail

    def restart_voice(self) -> tuple[bool, str]:
        with self._lock:
            mode = self._mode if self._is_running_locked() else "wake"
            self._stop_locked()
        return self.start_voice(mode)

    def _publish_status(self) -> None:
        with self._lock:
            active = self._is_running_locked()
            if not active and self._mode != "idle":
                self._mode = "idle"
                self._proc = None
                self._started_at = None
                self._last_detail = "语音子进程已退出"
                if self.exit_on_child_exit:
                    self._should_exit = True
            cfg = load_voice_config(self.voice_config_path)
            payload = {
                "node": "t800_voice_node",
                "active": active,
                "mode": self._mode,
                "pid": self._proc.pid if active and self._proc is not None else None,
                "started_at": self._started_at,
                "voice_provider": str(cfg.get("voice_provider") or "dashscope"),
                "primary_language": str(cfg.get("primary_language") or "en"),
                "zenative_enabled": bool(cfg.get("zenative_enabled", True)),
                "voice": str(cfg.get("minimax_voice_id") if cfg.get("voice_provider") == "minimax" else (cfg.get("dashscope_voice") or "Ethan")),
                "wake_words": cfg.get("wake_words") or [],
                "detail": self._last_detail,
                "updated_at": time.time(),
            }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _on_timer(self) -> None:
        self._publish_status()

    def _on_command(self, msg: String) -> None:
        raw = str(msg.data or "").strip()
        cmd = raw
        if raw.startswith("{"):
            try:
                parsed = json.loads(raw)
                cmd = str(parsed.get("cmd") or parsed.get("action") or "").strip()
            except ValueError:
                cmd = raw
        cmd = cmd.lower()
        if cmd in ("start", "start_wake", "wake"):
            self.start_voice("wake")
        elif cmd in ("start_qa", "qa", "direct_qa"):
            self.start_voice("direct_qa")
        elif cmd in ("stop", "off", "disable"):
            self.stop_voice()
        elif cmd == "restart":
            self.restart_voice()
        else:
            self.get_logger().warning(f"收到未知语音指令: {raw}")

    def _on_set_enabled(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        ok, message = self.start_voice("wake") if request.data else self.stop_voice()
        response.success = ok
        response.message = message
        return response

    def _on_set_qa_mode(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        ok, message = self.start_voice("direct_qa") if request.data else self.stop_voice()
        response.success = ok
        response.message = message
        return response

    def shutdown(self) -> None:
        with self._lock:
            self._stop_locked()


def main() -> None:
    parser = argparse.ArgumentParser(description="T800 语音对话 ROS2 节点（t800_voice_node）")
    parser.add_argument(
        "--workspace-root",
        type=Path,
        default=SCRIPT_DIR.parent,
        help="embuddy_ws 根目录（默认自动定位）",
    )
    parser.add_argument(
        "--auto-start",
        choices=("none", "wake", "qa"),
        default="none",
        help="节点启动时是否自动拉起语音对话（none / wake / qa）",
    )
    parser.add_argument(
        "--exit-on-child-exit",
        action="store_true",
        help="当底层语音进程退出时节点一并退出（便于控制台进程管理）",
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = T800VoiceNode(
        workspace_root=args.workspace_root,
        auto_start=args.auto_start,
        exit_on_child_exit=args.exit_on_child_exit,
    )

    stop_ev = threading.Event()

    def _handle_sig(_signum, _frame):
        stop_ev.set()

    signal.signal(signal.SIGTERM, _handle_sig)
    signal.signal(signal.SIGINT, _handle_sig)

    try:
        while rclpy.ok() and not stop_ev.is_set() and not node._should_exit:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
