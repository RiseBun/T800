#!/usr/bin/env python3
"""T800 Linux 现场联调。使用 PulseAudio 采集和播放，WebSocket 直连百炼。"""

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import getpass
import json
import math
import os
from pathlib import Path
from queue import Queue, Empty, Full
import re
import select
import signal
import subprocess
import sys
from tempfile import NamedTemporaryFile
from threading import Event, Thread, Lock
import time
import wave
import zlib
from contextlib import ExitStack, contextmanager
from uuid import uuid4

from local_knowledge import cloud_fallback_requested, tool_output as local_knowledge_output

try:
    import fcntl
except ImportError:
    fcntl = None

VOICE_INSTANCE_LOCK = Path("/tmp/t800_voice_instance.lock")
TOUR_SPEAKING_LOCK = Path("/tmp/embuddy_tour_speaking.lock")
TOUR_QA_ACTIVE_FLAG = Path("/tmp/embuddy_qa_active.flag")
TOUR_SPEAKING_ECHO_TAIL_SEC = 0.8


def _proc_state_and_ppid(pid):
    try:
        stat_text = Path(f"/proc/{int(pid)}/stat").read_text(encoding="utf-8", errors="ignore")
        rparen = stat_text.rfind(")")
        if rparen < 0:
            return None, None
        fields = stat_text[rparen + 2:].split()
        return fields[0], int(fields[1])
    except (OSError, ValueError, IndexError):
        return None, None


def _ancestor_pids(pid=None):
    ancestors = set()
    cur = os.getpid() if pid is None else int(pid)
    while cur > 1 and cur not in ancestors:
        ancestors.add(cur)
        _, ppid = _proc_state_and_ppid(cur)
        if not ppid or ppid <= 1 or ppid == cur:
            break
        cur = ppid
    return ancestors


def _find_other_voice_pids():
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return []
    my_uid = os.getuid() if hasattr(os, "getuid") else None
    protected = _ancestor_pids()
    found = []
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid in protected:
            continue
        state, _ = _proc_state_and_ppid(pid)
        if state in (None, "Z", "X"):
            continue
        try:
            if my_uid is not None and entry.stat().st_uid != my_uid:
                continue
            raw_cmd = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        if not raw_cmd:
            continue
        argv = [part.decode("utf-8", errors="ignore") for part in raw_cmd.split(b"\x00") if part]
        if any(Path(arg).name == "t800_voice.py" for arg in argv):
            found.append(pid)
    return found


def _terminate_pids(pids, *, grace_sec=2.5):
    alive = []
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
            alive.append(pid)
        except OSError:
            pass
    if not alive:
        return
    deadline = time.monotonic() + grace_sec
    while alive and time.monotonic() < deadline:
        remaining = []
        for pid in alive:
            state, _ = _proc_state_and_ppid(pid)
            if state in (None, "Z", "X"):
                continue
            try:
                os.kill(pid, 0)
                remaining.append(pid)
            except OSError:
                pass
        alive = remaining
        if alive:
            time.sleep(0.08)
    for pid in alive:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    if alive:
        time.sleep(0.15)


@contextmanager
def single_voice_instance():
    """跨进程单例锁：保证全机同一时刻只运行一个 t800_voice.py 实例。

    新实例启动时会自动温和终止旧实例并接管独占锁，杜绝双路同时收音与回答。
    """
    if fcntl is None:
        yield
        return

    fd = os.open(str(VOICE_INSTANCE_LOCK), os.O_CREAT | os.O_RDWR, 0o666)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            holder_pids = []
            try:
                os.lseek(fd, 0, os.SEEK_SET)
                raw = os.read(fd, 64).decode("utf-8", errors="ignore").strip()
                if raw.isdigit():
                    pid = int(raw)
                    if pid not in _ancestor_pids():
                        holder_pids.append(pid)
            except OSError:
                pass
            for pid in _find_other_voice_pids():
                if pid not in holder_pids:
                    holder_pids.append(pid)
            if holder_pids:
                print(f"检测到已有语音实例（pid={holder_pids}），正在平滑接管…", flush=True)
                _terminate_pids(holder_pids, grace_sec=2.5)
            deadline = time.monotonic() + 4.0
            while True:
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise RuntimeError("等待旧语音实例退出超时，请先手动停止已有语音进程。")
                    time.sleep(0.1)

        stray = _find_other_voice_pids()
        if stray:
            print(f"清理未持锁的旧语音实例（pid={stray}）…", flush=True)
            _terminate_pids(stray, grace_sec=2.5)

        try:
            os.ftruncate(fd, 0)
            os.lseek(fd, 0, os.SEEK_SET)
            os.write(fd, f"{os.getpid()}\n".encode("ascii"))
            os.fsync(fd)
        except OSError:
            pass

        yield
    finally:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        except OSError:
            pass
        try:
            os.close(fd)
        except OSError:
            pass


MODEL = "qwen3.8-omni-flash-realtime"
SHARED_MODEL = "qwen3.5-omni-plus-realtime"
DASHSCOPE_WS_URL = "wss://dashscope.aliyuncs.com/api-ws/v1/realtime"
VOICE_NAME = "Ethan"
INPUT_RATE = 16000
OUTPUT_RATE = 24000
UPLINK_GAIN = 6.0
KEYWORD_GAIN = 6.0
WAKE_KEYWORD_THRESHOLD = 0.20
# 播报时提高关键词门槛，降低扬声器回声触发打断的概率。
BARGE_KEYWORD_THRESHOLD = 0.50
VAD_THRESHOLD = 0.30
def _resolve_vad_silence_ms() -> int:
    try:
        raw = int(os.environ.get("T800_VAD_SILENCE_MS", "750"))
    except ValueError:
        raw = 750
    return max(400, min(2000, raw))
VAD_SILENCE_MS = _resolve_vad_silence_ms()
RECORD_LIMIT = 20
WAKE_IDLE_LIMIT = 30
REPLY_LIMIT = 25
# 一轮对话的绝对上限：服务端一直不收句尾（只发了 speech_started）时，
# 原来的代码会把 deadline 置成 None，然后无限等下去，表现就是"卡住没反应"。
TURN_LIMIT = 90
# 已经收句尾、在等回复时，超过这么久没有任何事件就判定这次回复丢了。
# 正常流式回复的间隔是几十毫秒，10 秒空档只可能是连接或服务端出了问题。
EVENT_STALL = 10
# 单次读事件的等待时长。它同时也是上行 send 的阻塞上限，别设太小。
RECV_POLL = 0.5
TURN_ACK_WAIT = 2.0
# 等 input_audio_buffer.cleared / session.updated 的上限。
HANDSHAKE_TIMEOUT = 8
ECHO_TAIL_SECONDS = 0.30
# 被打断后补一句提示语，让用户确认机器人已经停嘴、轮到他说。
INTERRUPT_PROMPT = "你好"
MIN_AUDIO_BYTES = INPUT_RATE * 2 // 5
ROBOT_NAME = "小科"
PRIMARY_LANGUAGE = (os.environ.get("T800_PRIMARY_LANGUAGE") or "en").strip().lower()
if PRIMARY_LANGUAGE not in ("zh", "en"):
    PRIMARY_LANGUAGE = "en"
WAKE_KEYWORDS = ("小科",)
WAKE_PROMPT = "或".join(f"「{word}」" for word in WAKE_KEYWORDS)
ZENATIVE_TOOL_NAME = "ask_syensqo_advisor"
ZENATIVE_TIMEOUT = 35
WEB_SEARCH_TOOL_NAME = "web_search"
ROUTE_RECOMMEND_TOOL_NAME = "recommend_tour_route"
STOP_CONFIRM_TOOL_NAME = "request_stop_confirmation"
WEB_SEARCH_TIMEOUT = 15
WEB_SEARCH_MODELS = ("qwen-flash", "qwen-plus")
WEB_SEARCH_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
MAX_TOOL_CALLS_PER_TURN = 2
ZENATIVE_FALLBACK_OUTPUT = "知识库查询暂时失败，请使用与用户提问相同的语言，简短礼貌地告诉用户当前资料查询暂时不可用，请稍后再试。"
WEB_SEARCH_FALLBACK_OUTPUT = "联网查询暂时失败，请使用与用户提问相同的语言，简短礼貌地告诉用户当前网络查询暂时不可用，请稍后再试。"
SYSTEM_PROMPT_ZENATIVE = (
    "你叫小科，是一台众擎 T800 导览机器人。"
    "请始终使用与用户提问相同的语言回答（例如用户用英语提问就用自然简短的英语回答，用中文提问就用简短自然的中文口语回答）。"
    "打招呼、自我介绍和日常闲聊直接回答。"
    "凡涉及世索科（Syensqo）、公司、材料、产品、技术参数、应用领域、展会或展台相关问题，"
    "以及任何不确定的专业事实，禁止自行编造，必须调用 ask_syensqo_advisor 工具查询。"
    "拿到工具结果后，请忠实于工具返回内容，使用用户提问的语言，用 2 到 4 句简短自然的口语总结回答，不要念出任何符号或 Markdown 标记。"
)
SYSTEM_PROMPT_BASIC = (
    "你叫小科，是一台众擎 T800 导览机器人。"
    "请始终使用与用户提问相同的语言简短自然地回答（如英语提问用英语回复，中文提问用中文回复）。"
    "打招呼、自我介绍和日常闲聊直接用 1 到 3 句口语回答。"
    "凡涉及世索科（Syensqo）、公司、材料、产品、技术参数、最新资讯或任何不确定的事实问题，"
    "请直接调用 web_search 工具联网查询，不要编造，拿到结果后用用户提问的语言以 2 到 4 句自然口语总结回答，不要念出任何符号或 Markdown 标记。"
)
def _resolve_workspace_root() -> Path:
    env_root = os.environ.get("EMBUDDY_WS_ROOT", "").strip()
    if env_root:
        return Path(env_root)
    here = Path(__file__).resolve().parent
    if (here.parent / "scripts").is_dir():
        return here.parent
    if (here / "embuddy_ws" / "scripts").is_dir():
        return here / "embuddy_ws"
    return Path.home() / "embuddy_ws"


WORKSPACE_ROOT = _resolve_workspace_root()
SCRIPTS_DIR = WORKSPACE_ROOT / "scripts"
TTS_CACHE_DIR = WORKSPACE_ROOT / "data" / "tts_cache"


def _ensure_scripts_on_path() -> str:
    scripts_dir = str(SCRIPTS_DIR)
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    return scripts_dir


def _resolve_audio_asset(filename: str) -> Path:
    for base in (
        WORKSPACE_ROOT / "data" / "audio",
        Path(__file__).resolve().parent / "audio",
        Path.home() / "audio",
    ):
        candidate = base / filename
        if candidate.is_file():
            return candidate
    return Path.home() / "audio" / filename


SEARCHING_WAV = _resolve_audio_asset("searching.wav")
WEB_SEARCH_TOOLS = [
    {
        "type": "function",
        "name": WEB_SEARCH_TOOL_NAME,
        "description": (
            "Search the live internet for factual, up-to-date, or professional information—including Syensqo (世索科) company, "
            "materials, products, applications, news, or any topic requiring online verification."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "question": {
                    "type": "string",
                    "description": "The complete, self-contained search query in the user's language (resolve pronouns like 'it'/'this'/'它'/'这个').",
                },
            },
            "required": ["question"],
        },
    },
]
ZENATIVE_TOOLS = [
    {
        "type": "function",
        "name": ZENATIVE_TOOL_NAME,
        "description": (
            "查询世索科（Syensqo）公司、产品、材料、技术参数、应用领域、展会与展台相关的所有专业问题。"
            "凡涉及上述专业内容或任何需要查资料的事实问题，都必须调用此工具获取权威答案。"
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "question": {
                    "type": "string",
                    "description": "整理后的完整问题（保持用户提问的语言或使用清晰准确的表达）；如用户用了代词（如“它”“这个”/“it”“this”），请结合上下文补全具体指代。",
                },
            },
            "required": ["question"],
        },
    },
]
ROUTE_RECOMMEND_TOOL = {
    "type": "function",
    "name": ROUTE_RECOMMEND_TOOL_NAME,
    "description": (
        "Recommend a saved exhibition tour route from the robot's current map and display a route confirmation "
        "popup on the operator web console. Call this whenever a visitor asks to recommend a route, introduce the "
        "exhibition/hall, show them around, plan a visit, or asks what tour routes or areas are available."
    ),
    "parameters": {
        "type": "object",
        "properties": {
            "question": {
                "type": "string",
                "description": "The visitor's route recommendation or exhibition introduction request.",
            },
        },
        "required": ["question"],
    },
}
_ROUTE_RECOMMEND_RE = re.compile(
    r"(?:"
    r"推荐.{0,6}路线|路线.{0,6}推荐|导览.{0,4}路线|参观.{0,4}路线|游览.{0,4}路线|规划.{0,4}路线"
    r"|怎么逛|逛展|介绍.{0,4}展厅|展厅.{0,4}介绍|展区.{0,4}介绍|有哪些展区|带我参观|带我们参观|带我逛|带我们逛|带路参观"
    r"|recommend\b.{0,24}\broute|tour\s+route|guided\s+tour|show\s+(?:me|us)\s+around"
    r"|introduce\b.{0,24}\b(?:exhibition|hall|center|booth)|exhibition\s+overview|plan\b.{0,16}\bvisit|tour\s+the\s+hall"
    r")",
    re.IGNORECASE,
)


def matches_route_recommend_intent(text):
    return bool(_ROUTE_RECOMMEND_RE.search(str(text or "").strip()))


def request_console_route_recommendation(query, console_base=None, timeout=2.5):
    """Ask the local Embuddy web console to score saved routes on the current map and trigger UI confirmation."""
    import urllib.request

    base = (console_base or os.environ.get("EMBUDDY_CONSOLE_URL") or "http://127.0.0.1:8088").rstrip("/")
    with urllib.request.urlopen(base + "/api/state", timeout=timeout) as resp:
        state = json.load(resp)
    csrf = state.get("csrf") or ""
    payload = {"action": "route/recommend", "payload": {"query": str(query or "").strip(), "source": "voice"}}
    req = urllib.request.Request(
        base + "/api/action",
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        headers={
            "Origin": base,
            "Content-Type": "application/json",
            "X-CSRF-Token": csrf,
            "Idempotency-Key": uuid4().hex,
        },
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        action_resp = json.load(resp)
    job_id = action_resp.get("job")
    with urllib.request.urlopen(base + "/api/state", timeout=timeout) as resp:
        updated = json.load(resp)
    if job_id:
        for job in reversed(updated.get("jobs") or []):
            if job.get("id") == job_id:
                rec = (job.get("result") or {}).get("recommendation")
                if rec is not None:
                    return rec
                break
    return updated.get("route_recommendation")


def format_route_recommendation_output(rec, lang="en"):
    """Format the console's dynamic route recommendation for spoken LLM summarization."""
    lang_name = LANG_DISPLAY_NAMES.get(lang, "English")
    if not rec:
        return (
            f"[IMPORTANT: Respond strictly in natural spoken {lang_name} in 1 to 2 concise sentences.] "
            "No saved tour route is currently available on the active map. Politely let the visitor know "
            "and invite the operator to select a map with saved routes on the console."
        )
    route_name = rec.get("route_name") or "Tour"
    stop_count = rec.get("stop_count") or len(rec.get("stops") or [])
    stops = rec.get("stops") or []
    highlights = []
    for st in stops[:6]:
        label = str(st.get("name") or st.get("index") or "").strip()
        summary = str(st.get("summary") or "").strip()
        highlights.append(f"{label} ({summary})" if summary else label)
    candidates = [c.get("name") for c in (rec.get("candidates") or []) if c.get("name")]
    other_note = f" Other available routes: {', '.join(candidates[1:4])}." if len(candidates) > 1 else ""
    popup_note = (
        "Tell the visitor about this recommended exhibition route and mention that the confirmation button "
        "has popped up on the operator console so we can start right after confirmation."
        if rec.get("popup_shown", True)
        else "Briefly introduce the exhibition route and highlights to the visitor naturally (a guided tour is already in progress, so do not mention popping up a start confirmation button)."
    )
    return (
        f"[IMPORTANT: Respond strictly in natural spoken {lang_name}, 2 to 4 concise sentences, no Markdown or symbols.]\n"
        f"Recommended tour route from the current map: '{route_name}' ({stop_count} stops). "
        f"Match reason: {rec.get('reason') or 'complete exhibition route'}. "
        f"Key stops/highlights: {'; '.join(highlights)}.{other_note} "
        f"{popup_note}"
    )


STOP_CONFIRM_TOOL = {
    "type": "function",
    "name": STOP_CONFIRM_TOOL_NAME,
    "description": (
        "Pop up a stop confirmation dialog on the operator web console when a visitor asks to stop, pause, "
        "cancel, or finish the tour or voice Q&A. Never stop hardware directly; always ask for operator confirmation."
    ),
    "parameters": {
        "type": "object",
        "properties": {
            "question": {
                "type": "string",
                "description": "The visitor's stop or end-tour utterance.",
            },
        },
        "required": ["question"],
    },
}
_STOP_INTENT_IGNORE_RE = re.compile(
    r"(?:不要停|别停|不能停|不用停|先别停|不停机|不停歇|不停留|停不下|不停"
    r"|\bdon['’]?t\s+stop\b|\bdo\s+not\s+stop\b|\bnever\s+stop\b"
    r"|\bnon[- ]?stop\b|\bnext\s+stop\b|\bfirst\s+stop\b|\blast\s+stop\b"
    r"|\bbus\s+stop\b|\bpit\s+stop\b|\bstop\s+by\b|\bone[- ]?stop\b|\bfull\s+stop\b)",
    re.IGNORECASE,
)
_STOP_INTENT_RE = re.compile(
    r"(?:"
    r"^(?:停|算了)[。！？!.,，\s]*$"
    r"|停止|停一下|停下来|停下|停一停|先停|停吧|暂停"
    r"|结束导览|结束参观|结束讲解|结束问答|结束对话|到此结束|就到这里|结束吧"
    r"|不用继续|不用走了|别走了|不要走了|不走了|取消导览"
    r"|\bstop\b"
    r"|\b(?:end|finish|cancel|terminate|quit|halt|pause)\s+(?:the\s+|this\s+|our\s+)?(?:tour|visit|guide|guiding|session|qa|q&a|dialogue|conversation|talking|walking)\b"
    r"|\bthat['’]?s\s+(?:all|enough)(?:\s+for\s+(?:today|now))?\b"
    r")",
    re.IGNORECASE,
)


def matches_stop_intent(text):
    cleaned = _STOP_INTENT_IGNORE_RE.sub(" ", str(text or "").strip())
    return bool(_STOP_INTENT_RE.search(cleaned.strip()))


def request_console_stop_confirmation(query, console_base=None, timeout=2.5):
    """Ask the local Embuddy web console to pop up a stop confirmation dialog (never stops hardware directly)."""
    import urllib.request

    base = (console_base or os.environ.get("EMBUDDY_CONSOLE_URL") or "http://127.0.0.1:8088").rstrip("/")
    with urllib.request.urlopen(base + "/api/state", timeout=timeout) as resp:
        state = json.load(resp)
    csrf = state.get("csrf") or ""
    payload = {"action": "tour/stop_confirm_request", "payload": {"query": str(query or "").strip(), "source": "voice"}}
    req = urllib.request.Request(
        base + "/api/action",
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        headers={
            "Origin": base,
            "Content-Type": "application/json",
            "X-CSRF-Token": csrf,
            "Idempotency-Key": uuid4().hex,
        },
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        action_resp = json.load(resp)
    job_id = action_resp.get("job")
    with urllib.request.urlopen(base + "/api/state", timeout=timeout) as resp:
        updated = json.load(resp)
    if job_id:
        for job in reversed(updated.get("jobs") or []):
            if job.get("id") == job_id:
                conf = (job.get("result") or {}).get("confirmation")
                if conf is not None:
                    return conf
                break
    return updated.get("stop_confirmation")


def format_stop_confirmation_output(req, lang="en"):
    """Format stop-confirmation status for concise spoken reply."""
    lang_name = LANG_DISPLAY_NAMES.get(lang, "English")
    if req and req.get("mode") == "tour_finish":
        detail = (
            "A stop confirmation dialog has popped up on the operator console. "
            "Once staff confirms, the robot will safely end the tour early and give a farewell in place."
        )
    elif req:
        detail = (
            "A stop confirmation dialog has popped up on the operator console. "
            "Once staff confirms, the current voice dialogue will stop."
        )
    else:
        detail = "Please ask on-site staff to confirm stopping on the operator console."
    return (
        f"[IMPORTANT: Respond strictly in natural spoken {lang_name}, 1 to 2 concise polite sentences, no Markdown or symbols.]\n"
        f"{detail}"
    )
_ACTIVE_VOICE_CONFIG = None
_ACTIVE_CONFIG_PATH = None


def _import_voice_config():
    _ensure_scripts_on_path()
    import voice_config
    return voice_config


def is_wake_match(result):
    if not result:
        return False
    lowered = str(result).strip().lower()
    return lowered in {str(word).strip().lower() for word in WAKE_KEYWORDS if str(word).strip()}


def apply_runtime_config(config_path=None):
    """从控制台配置文件加载唤醒词、API 与全部语音对话提示词。"""
    global ROBOT_NAME, PRIMARY_LANGUAGE, WAKE_KEYWORDS, WAKE_PROMPT, VOICE_NAME, DASHSCOPE_WS_URL
    global INTERRUPT_PROMPT, ZENATIVE_TOOL_NAME, ZENATIVE_FALLBACK_OUTPUT
    global SYSTEM_PROMPT_ZENATIVE, SYSTEM_PROMPT_BASIC, ZENATIVE_TOOLS
    global _ACTIVE_VOICE_CONFIG, _ACTIVE_CONFIG_PATH, _HELLO_AUDIO_CACHE

    vc = _import_voice_config()
    cfg_path = Path(config_path) if config_path else vc.default_config_path(WORKSPACE_ROOT)
    cfg = vc.load_voice_config(cfg_path)
    _ACTIVE_VOICE_CONFIG = cfg
    _ACTIVE_CONFIG_PATH = cfg_path

    ROBOT_NAME = str(cfg.get("robot_name") or ROBOT_NAME).strip() or ROBOT_NAME
    lang = str(cfg.get("primary_language") or PRIMARY_LANGUAGE).strip().lower()
    PRIMARY_LANGUAGE = "zh" if lang == "zh" else "en"
    _HELLO_AUDIO_CACHE = None
    wake_words = vc.parse_wake_words(cfg.get("wake_words"))
    WAKE_KEYWORDS = tuple(wake_words)
    WAKE_PROMPT = "或".join(f"「{word}」" for word in WAKE_KEYWORDS)
    # 音色统一固定为 Ethan，不随配置或上下文漂移
    VOICE_NAME = "Ethan"
    DASHSCOPE_WS_URL = str(cfg.get("dashscope_ws_url") or DASHSCOPE_WS_URL).strip() or DASHSCOPE_WS_URL
    INTERRUPT_PROMPT = str(cfg.get("interrupt_prompt") or "")
    ZENATIVE_TOOL_NAME = str(cfg.get("zenative_tool_name") or ZENATIVE_TOOL_NAME).strip() or ZENATIVE_TOOL_NAME
    ZENATIVE_FALLBACK_OUTPUT = str(cfg.get("zenative_fallback_prompt") or ZENATIVE_FALLBACK_OUTPUT).strip() or ZENATIVE_FALLBACK_OUTPUT
    SYSTEM_PROMPT_ZENATIVE = str(cfg.get("system_prompt_zenative") or SYSTEM_PROMPT_ZENATIVE).strip() or SYSTEM_PROMPT_ZENATIVE
    SYSTEM_PROMPT_BASIC = str(cfg.get("system_prompt_basic") or SYSTEM_PROMPT_BASIC).strip() or SYSTEM_PROMPT_BASIC

    tool_desc = str(cfg.get("zenative_tool_description") or ZENATIVE_TOOLS[0]["description"]).strip()
    param_desc = str(
        cfg.get("zenative_question_param_description")
        or ZENATIVE_TOOLS[0]["parameters"]["properties"]["question"]["description"]
    ).strip()
    ZENATIVE_TOOLS = [
        {
            "type": "function",
            "name": ZENATIVE_TOOL_NAME,
            "description": tool_desc,
            "parameters": {
                "type": "object",
                "properties": {
                    "question": {
                        "type": "string",
                        "description": param_desc,
                    },
                },
                "required": ["question"],
            },
        },
    ]
    return cfg


def exhibition_leadership_prompt():
    roster = (_ACTIVE_VOICE_CONFIG or {}).get("exhibition_leaders", "")
    if not roster:
        return ""
    return (
        "EXHIBITION LEADERSHIP: The current exhibition roster below supplements the Syensqo corpus "
        "for on-site attendance and roles. Check the local corpus first for Syensqo questions, including listed people. "
        "Use the roster for event-specific details and for identities or titles missing from local excerpts. "
        "Use the user's language and preserve the listed spelling of names. If a name matches multiple people, ask which person the user means.\n"
        f"{roster}"
    )


@contextmanager
def audio_process(command, **pipes):
    with subprocess.Popen(command, **pipes) as process:
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()


def microphone_command(source, channels=1):
    command = ["parec", "--raw", "--format=s16le", f"--rate={INPUT_RATE}",
               f"--channels={channels}", "--latency-msec=50"]
    if channels == ARRAY_CHANNELS:
        command.append(f"--channel-map={ARRAY_CHANNEL_MAP}")
    if source:
        command.append(f"--device={source}")
    return command


ARRAY_SOURCE_PREFIX = "alsa_input.usb-XF_AIUI-USB-MC_"
ARRAY_CHANNELS = 12
ARRAY_CHANNEL_MAP = "front-left,front-right,rear-left,rear-right,front-center,lfe,side-left,side-right,aux0,aux1,aux2,aux3"
# 153% 下的 1 米和 2 米录音里，ch0 和 ch3 分别识别出了不同的唤醒词。
WAKE_CHANNELS = (0, 3)
AEC_MASTER_CHANNEL = "rear-right"  # AIUI 的 ch3。


def is_aiui_array(source, channels):
    return bool(source and source.startswith(ARRAY_SOURCE_PREFIX) and channels == ARRAY_CHANNELS)


def split_pcm_frames(pcm, channels):
    frame_bytes = 2 * channels
    usable = len(pcm) // frame_bytes * frame_bytes
    return pcm[:usable], pcm[usable:]


def capture_noise_profiles(source, channels, indexes):
    import numpy as np
    from audio_enhancement import LiveSpeechEnhancer, NOISE_END

    size = round(INPUT_RATE * NOISE_END) * 2 * channels
    pcm = bytearray()
    with audio_process(microphone_command(source, channels), stdout=subprocess.PIPE) as process:
        fd = process.stdout.fileno()
        deadline = time.monotonic() + NOISE_END + 5
        while len(pcm) < size:
            ready, _, _ = select.select([fd], [], [], max(0, deadline - time.monotonic()))
            if not ready:
                raise RuntimeError(f"采集底噪超时：{source}")
            block = os.read(fd, size - len(pcm))
            if not block:
                raise RuntimeError(f"采集底噪时麦克风断开：{source}")
            pcm.extend(block)
    frames = np.frombuffer(pcm, dtype="<i2").reshape(-1, channels)
    return {index: LiveSpeechEnhancer.calibrate(frames[:, index]) for index in indexes}


def tour_noise_profile_path(config_path=None):
    default = WORKSPACE_ROOT / "data" / "web_console" / "voice_config.json"
    path = config_path or os.environ.get("T800_VOICE_CONFIG_PATH", "").strip() or default
    return Path(path).with_name("tour_noise_profile.json")


def noise_profile_key(source, device, channels):
    # PulseAudio 虚拟设备每次启动都会换 PID，保留实际输入和处理链作为缓存键。
    if device != source:
        device = device.removeprefix(f"t800_{os.getpid()}_")
    return json.dumps([source, device, channels], ensure_ascii=False)


def calibrate_tour_noise(path, source, sink, *, barge_aec):
    print("正在采集环境底噪，请安静约 3 秒。", flush=True)
    with echo_cancel_devices(source, sink, barge_aec=barge_aec) as (source, mic, _, _):
        array = is_aiui_array(source, audio_channels(source))
        channels = ARRAY_CHANNELS if array else 1
        wake_key = noise_profile_key(source, source, channels)
        mic_key = noise_profile_key(source, mic, 1)
        with ThreadPoolExecutor(max_workers=2) as pool:
            wake = pool.submit(capture_noise_profiles, source, channels, WAKE_CHANNELS if array else (0,))
            uplink = wake if wake_key == mic_key else pool.submit(capture_noise_profiles, mic, 1, (0,))
            profiles = {wake_key: wake.result(), mic_key: uplink.result()}

    payload = {
        key: {index: [profile.power.ravel().tolist(), profile.reference_level, profile.speech_level]
              for index, profile in entries.items()}
        for key, entries in profiles.items()
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False)
    temp_path = Path(temporary.name)
    try:
        with temporary:
            json.dump(payload, temporary, allow_nan=False)
        temp_path.replace(path)
    finally:
        temp_path.unlink(missing_ok=True)
    print("环境底噪采集完成。", flush=True)


def load_tour_noise_profiles(path, source, mic, *, wake=False):
    try:
        cached = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None, None

    import numpy as np
    from audio_enhancement import FFT_SIZE, NoiseProfile

    def load_profiles(key, indexes):
        try:
            entries = cached[key]
            profiles = {}
            for index in indexes:
                power, reference, speech = entries[str(index)]
                power = np.asarray(power, dtype=float)
                if power.shape != (FFT_SIZE // 2 + 1,) or not np.all(np.isfinite(power) & (power >= 0)):
                    return {}
                if not all(math.isfinite(level) and level >= 0 for level in (reference, speech)):
                    return {}
                profiles[index] = NoiseProfile(power[:, None], reference, speech)
            return profiles
        except (KeyError, IndexError, TypeError, ValueError, OverflowError):
            return {}

    wake_profiles = None
    if wake:
        array = is_aiui_array(source, audio_channels(source))
        channels = ARRAY_CHANNELS if array else 1
        wake_profiles = load_profiles(noise_profile_key(source, source, channels), WAKE_CHANNELS if array else (0,))
    mic_profile = load_profiles(noise_profile_key(source, mic, 1), (0,)).get(0)
    return wake_profiles or None, mic_profile


def record_session_audio(source, output, stop, errors, *, raw=False, profile=None):
    import numpy as np
    from audio_enhancement import CONTEXT, OUTPUT_BLOCK, LiveSpeechEnhancer

    pending = b""
    sample_count = 0
    try:
        enhancer = LiveSpeechEnhancer(profile, neural=True) if profile is not None and not raw else None
        # 由主进程统一停录，避免终端 Ctrl+C 先结束录音子进程。
        with audio_process(microphone_command(source), stdout=subprocess.PIPE, start_new_session=True) as process:
            fd = process.stdout.fileno()
            while not stop.is_set():
                ready, _, _ = select.select([fd], [], [], 0.2)
                if not ready:
                    continue
                block = os.read(fd, 3200)
                if not block:
                    raise RuntimeError("录音麦克风已断开。")
                pcm, pending = split_pcm_frames(pending + block, 1)
                if not pcm:
                    continue
                if enhancer is None:
                    output.writeframes(pcm)
                    continue
                sample_count += len(pcm) // 2
                samples = enhancer.process(np.frombuffer(pcm, dtype="<i2"))
                output.writeframes(np.rint(samples * 32767).astype("<i2").tobytes())

        if enhancer is not None:
            # 写完频谱窗口尚未输出的句尾，录音长度以实际采样数为准。
            remaining = sample_count - output.tell()
            tail = enhancer.process(np.zeros(CONTEXT + OUTPUT_BLOCK, dtype="<i2"))[:remaining]
            output.writeframes(np.rint(tail * 32767).astype("<i2").tobytes())
    except Exception as error:
        errors.put(error)
        print(f"联调录音失败：{error}", file=sys.stderr, flush=True)


def _prune_recordings(directory, max_files=30, max_total_mb=500):
    """自动清理过旧的联调录音，防止长时间导览占满磁盘影响建图。"""
    try:
        files = sorted(
            (p for p in directory.glob("xiaobai_*.wav") if p.is_file()),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        total = 0
        limit_bytes = max_total_mb * 1024 * 1024
        for idx, path in enumerate(files):
            size = path.stat().st_size
            if idx >= max_files or total + size > limit_bytes:
                try:
                    path.unlink()
                except OSError:
                    pass
            else:
                total += size
    except OSError:
        pass


@contextmanager
def diagnostic_recording(source, directory, *, raw=False, profile=None):
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    _prune_recordings(directory)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stop = Event()
    errors = Queue()
    recording_path = None
    label = "打断通道录音" if raw else "联调录音"
    try:
        with NamedTemporaryFile(dir=directory, prefix=f"xiaobai_{stamp}_", suffix=".wav", delete=False) as file:
            recording_path = Path(file.name)
            with wave.open(file, "wb") as output:
                output.setnchannels(1)
                output.setsampwidth(2)
                output.setframerate(INPUT_RATE)
                worker = Thread(target=record_session_audio, args=(source, output, stop, errors),
                                kwargs={"raw": raw, "profile": profile}, daemon=True)
                worker.start()
                print(f"{label}已开始：{recording_path}", flush=True)
                try:
                    yield
                finally:
                    stop.set()
                    worker.join()
    finally:
        if recording_path is not None and errors.empty():
            if not raw:
                try:
                    from recording_voice_boost import boost_recording
                    boost_recording(recording_path)
                except (OSError, ValueError, wave.Error) as error:
                    print(f"录音人声增强失败，已保存录音：{error}", file=sys.stderr, flush=True)
            print(f"{label}已保存：{recording_path}", flush=True)


def record(source):
    with audio_process(microphone_command(source), stdout=subprocess.PIPE) as process:
        fd = process.stdout.fileno()
        ready, _, _ = select.select([fd], [], [], 5)
        if not ready or not os.read(fd, 6400):
            raise RuntimeError("读不到麦克风，请用 --list-devices 检查音源。")

        print(f"请说话。说完按回车，最长录音 {RECORD_LIMIT} 秒。", flush=True)
        deadline = time.monotonic() + RECORD_LIMIT
        audio = bytearray()
        listeners = [fd, sys.stdin]
        while time.monotonic() < deadline:
            ready, _, _ = select.select(listeners, [], [],
                                        max(0, deadline - time.monotonic()))
            if fd in ready:
                chunk = os.read(fd, 6400)
                if not chunk:
                    raise RuntimeError("录音设备断开。")
                audio.extend(chunk)
            if sys.stdin in ready:
                if not sys.stdin.readline():
                    raise EOFError
                # 留一点时间接收仍在音频设备缓冲区里的句尾。
                listeners = [fd]
                deadline = min(deadline, time.monotonic() + 0.15)
    return bytes(audio[:len(audio) - len(audio) % 2])


@contextmanager
def playback_process(sink, rate, interrupted=None):
    # 不强行指定 --latency-msec（PCM2704C USB 声卡底层 ALSA period_size=44100/918ms，
    # 指定小于硬件周期的 latency-msec 会触发 PulseAudio tsched 反复欠载/重绕导致逐字卡顿）
    command = ["pacat", "--playback", "--raw", "--format=s16le", f"--rate={rate}",
               "--channels=1", "--volume=65536"]
    if sink:
        command.append(f"--device={sink}")
    with audio_process(command, stdin=subprocess.PIPE, bufsize=0) as process:
        yield process
        process.stdin.close()
        status = process.wait(timeout=30)
        if status and not (interrupted and interrupted.is_set()):
            raise RuntimeError("扬声器播放失败，请用 --list-devices 检查输出。")


@contextmanager
def player(sink, rate):
    with playback_process(sink, rate) as process:
        yield process.stdin


def _boost_playback_pcm(pcm: bytes, gain: float = 2.6) -> bytes:
    """与导览讲解词保持一致的软限幅响度增强（防止爆音同时统一大音量）。"""
    if not pcm or len(pcm) < 2:
        return pcm
    try:
        import numpy as np
        samples = np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768.0
        boosted = np.tanh(samples * gain) * 0.96
        return np.clip(boosted * 32767.0, -32768, 32767).astype("<i2").tobytes()
    except Exception:
        return pcm


def write_audio(output, pcm, interrupted=None, boost=True):
    if boost:
        pcm = _boost_playback_pcm(pcm)
    pending = memoryview(pcm)
    while pending and not (interrupted and interrupted.is_set()):
        try:
            written = output.write(pending)
        except BrokenPipeError:
            if interrupted and interrupted.is_set():
                return
            raise
        pending = pending[written:]


def watch_playback(spotter, source, profiles, stopping, interrupted, process, errors):
    try:
        keyword = wait_for_keyword(spotter, source, stopping, profiles=profiles)
        if keyword and not stopping.is_set():
            interrupted.set()
            if process.poll() is None:
                # 丢弃客户端待播放的 PCM。正常播完才关闭 stdin 并等待缓冲排空。
                process.kill()
            print(f"\n听到「{keyword}」，已打断当前播报。", flush=True)
    except Exception as error:
        if not stopping.is_set():
            errors.put(error)


@contextmanager
def interruptible_player(sink, rate, watcher, interrupted, errors):
    spotter, source, profiles = watcher
    stopping = Event()
    worker = None
    try:
        with playback_process(sink, rate, interrupted) as process:
            worker = Thread(target=watch_playback,
                            args=(spotter, source, profiles, stopping, interrupted, process, errors),
                            daemon=True)
            worker.start()
            yield process.stdin
    finally:
        stopping.set()
        if worker is not None:
            worker.join(timeout=3)


class AsyncAudioPlayer:
    """独立异步音频播放线程：将 WebSocket 收包与 pacat 写声卡彻底解耦，并自带 300ms 抗抖动预缓冲。"""

    def __init__(self, sink, rate, watcher, interrupted, errors, prebuf_sec=0.30, boost=True):
        self.sink = sink
        self.rate = rate
        self.watcher = watcher
        self.interrupted = interrupted
        self.errors = errors
        self.prebuf_bytes = int(rate * 2 * prebuf_sec)
        self.boost = boost
        self._queue = Queue()
        self._thread = Thread(target=self._run, daemon=True)
        self._closed = False
        self.has_audio = False

    def __enter__(self):
        self._thread.start()
        return self

    def push(self, pcm: bytes):
        if pcm and not self._closed and not self.interrupted.is_set():
            self.has_audio = True
            self._queue.put(pcm)

    def _run(self):
        prebuf = bytearray()
        try:
            while not self.interrupted.is_set():
                chunk = self._queue.get()
                if chunk is None:
                    break
                prebuf.extend(chunk)
                if len(prebuf) >= self.prebuf_bytes:
                    break
            if not prebuf or self.interrupted.is_set():
                return
            ctx = (
                player(self.sink, self.rate)
                if self.watcher is None
                else interruptible_player(self.sink, self.rate, self.watcher, self.interrupted, self.errors)
            )
            with ctx as output:
                write_audio(output, bytes(prebuf), self.interrupted, boost=self.boost)
                prebuf.clear()
                while not self.interrupted.is_set():
                    chunk = self._queue.get()
                    if chunk is None:
                        break
                    write_audio(output, chunk, self.interrupted, boost=self.boost)
        except Exception as error:
            if not self.interrupted.is_set():
                self.errors.put(error)

    def __exit__(self, exc_type, exc, tb):
        if exc_type is not None:
            self.interrupted.set()  # Do not drain a failed turn's old response.
        if not self._closed:
            self._closed = True
            self._queue.put(None)
        self._thread.join(timeout=35)
        return False


def unified_speech_policy():
    # File is absent/disabled by default. Invalid enabled configuration fails clearly.
    _ensure_scripts_on_path()
    try:
        from unified_speech import load_policy
    except ModuleNotFoundError:
        return None
    return load_policy(WORKSPACE_ROOT)


def unified_cached_path(text):
    policy = unified_speech_policy()
    if policy is None:
        return None
    from unified_speech import cache_path
    return cache_path(text, policy)


_HELLO_AUDIO_CACHE = None
WAKE_HELLO_WAV = TTS_CACHE_DIR / "wake_hello_xiaoke_english_ethan.wav"
WAKE_HELLO_WAV_ZH = TTS_CACHE_DIR / "wake_hello_xiaoke_zh_ethan.wav"
TURN_ACK_CACHE_DIR = TTS_CACHE_DIR


def _hello_text(lang=None):
    active_lang = (lang or PRIMARY_LANGUAGE or "en").strip().lower()
    if active_lang == "zh":
        return f"你好，我是{ROBOT_NAME}，请问有什么可以帮您？"
    return f"Hello, I'm {ROBOT_NAME}. How can I help you?"


def _get_hello_audio():
    global _HELLO_AUDIO_CACHE
    if _HELLO_AUDIO_CACHE is None:
        text = _hello_text(PRIMARY_LANGUAGE)
        default_wav = WAKE_HELLO_WAV_ZH if PRIMARY_LANGUAGE == "zh" else WAKE_HELLO_WAV
        hello_path = unified_cached_path(text) or default_wav
        if hello_path.is_file() and hello_path.stat().st_size > 1000:
            with wave.open(str(hello_path), "rb") as audio_file:
                # 已经由 tour_guide_gestures 统一做过 Ethan 男声 + 响度增强
                _HELLO_AUDIO_CACHE = (
                    audio_file.getframerate(),
                    audio_file.readframes(audio_file.getnframes()),
                    False,
                )
        elif PRIMARY_LANGUAGE == "zh":
            # 中文欢迎语尚未缓存时，使用内置零延迟「你好」PCM
            _HELLO_AUDIO_CACHE = (INPUT_RATE, zlib.decompress(base64.b64decode(HELLO_PCM)), True)
        else:
            print("小科英文欢迎语缓存尚未就绪，跳过旧名字欢迎语。", flush=True)
            return OUTPUT_RATE, b"", False
    return _HELLO_AUDIO_CACHE


def say_hello(sink, watcher=None):
    rate, pcm, need_boost = _get_hello_audio()
    if not pcm:
        return
    if watcher is None:
        with player(sink, rate) as output:
            write_audio(output, pcm, boost=need_boost)
        return
    interrupted = Event()
    errors = Queue()
    with interruptible_player(sink, rate, watcher, interrupted, errors) as output:
        write_audio(output, pcm, interrupted, boost=need_boost)
    if not errors.empty():
        raise errors.get_nowait()


REPEAT_REQUEST_WAV = TTS_CACHE_DIR / "repeat_request_english_ethan.wav"
REPEAT_REQUEST_WAV_ZH = TTS_CACHE_DIR / "repeat_request_zh_ethan.wav"


def say_repeat_request(sink):
    """Local cached audio; failure recovery never asks the cloud to answer old input."""
    is_zh = PRIMARY_LANGUAGE == "zh"
    text = "抱歉，刚才没听清，能请您再说一次吗？" if is_zh else "Could you please repeat that?"
    fallback_wav = REPEAT_REQUEST_WAV_ZH if is_zh else REPEAT_REQUEST_WAV
    print(f"恢复提示：{text}", flush=True)
    try:
        repeat_path = unified_cached_path(text) or fallback_wav
        if not repeat_path.is_file() and is_zh:
            return
        with wave.open(str(repeat_path), "rb") as audio_file:
            rate = audio_file.getframerate()
            pcm = audio_file.readframes(audio_file.getnframes())
        with player(sink, rate) as output:
            write_audio(output, pcm, boost=False)
        time.sleep(ECHO_TAIL_SECONDS)
    except (OSError, RuntimeError, wave.Error) as error:
        print(f"重说提示播放失败：{error}；继续重新听。", flush=True)


def say_interrupt_prompt(sink, prompt=INTERRUPT_PROMPT):
    """被打断后补一句提示语，让用户确认机器人已经停嘴。

    用内置的「你好」录音（HELLO_PCM），不依赖云端 TTS，播报延迟为零；
    提示语本身失败不能影响后续对话，所以只打印不抛。
    """
    if not prompt:
        return
    try:
        say_hello(sink)
    except (OSError, RuntimeError) as error:
        print(f"打断提示语播放失败：{error}", file=sys.stderr, flush=True)


TURN_ACK_PHRASES = {
    "zh": "听到了，我想一下。",
    "en": "Let me think.",
    "ja": "はい、少し考えますね。",
    "ko": "네, 잠시 생각해 볼게요.",
    "fr": "D'accord, je réfléchis.",
    "de": "Verstanden. Ich überlege kurz.",
    "es": "Entendido. Déjame pensar.",
    "th": "เข้าใจแล้วครับ ขอคิดสักครู่นะครับ",
}
LANG_DISPLAY_NAMES = {
    "zh": "Chinese",
    "en": "English",
    "ja": "Japanese",
    "ko": "Korean",
    "fr": "French",
    "de": "German",
    "es": "Spanish",
    "th": "Thai",
}


def detect_utterance_lang(text):
    """根据控制台主语言设置返回回答语种（中文 zh / 英文 en）。"""
    return "zh" if PRIMARY_LANGUAGE == "zh" else "en"


def _read_turn_ack_pcm(path):
    try:
        with wave.open(str(path), "rb") as audio:
            if (audio.getnchannels(), audio.getsampwidth(), audio.getframerate()) == (1, 2, OUTPUT_RATE):
                return audio.readframes(audio.getnframes())
    except (OSError, EOFError, wave.Error):
        pass
    return b""


TURN_PROMPT_VARIANTS_BY_LANG = {
    "en": {
        "received": ("Got it.", "Understood.", "I hear you.", "Thanks for asking."),
        "waiting": ("Let me see.", "Let me think.", "One moment, please.", "I'm working on that."),
    },
    "zh": {
        "received": ("好的。", "明白了。", "收到。", "您请稍等。"),
        "waiting": ("我想一下。", "我查一下。", "请稍等一下。", "马上为您解答。"),
    },
}
TURN_PROMPT_VARIANTS = TURN_PROMPT_VARIANTS_BY_LANG["en"]
_PROMPT_CYCLE_POS = {"received": 0, "waiting": 0}
_PROMPT_CYCLE_LOCK = Lock()


def prompt_cache_path(group, index, lang=None):
    active_lang = "zh" if (lang or PRIMARY_LANGUAGE) == "zh" else "en"
    return TURN_ACK_CACHE_DIR / f"turn_{group}_{index}_{active_lang}_{VOICE_NAME}.wav"


def next_turn_prompt(group):
    """Round robin over cached phrases for the active primary language."""
    active_lang = "zh" if PRIMARY_LANGUAGE == "zh" else "en"
    phrases = TURN_PROMPT_VARIANTS_BY_LANG[active_lang][group]
    with _PROMPT_CYCLE_LOCK:
        start = _PROMPT_CYCLE_POS[group]
        for offset in range(len(phrases)):
            index = (start + offset) % len(phrases)
            path = unified_cached_path(phrases[index]) or prompt_cache_path(group, index, active_lang)
            pcm = _read_turn_ack_pcm(path)
            if pcm:
                _PROMPT_CYCLE_POS[group] = (index + 1) % len(phrases)
                return pcm, phrases[index]
    return b"", ""


def get_turn_ack_audio(lang):
    return next_turn_prompt("waiting")[0]


def prepare_xiaoke_greeting():
    """Prepare the active-language greeting once in the background; never use a stale-name greeting."""
    target_wav = WAKE_HELLO_WAV_ZH if PRIMARY_LANGUAGE == "zh" else WAKE_HELLO_WAV
    if target_wav.is_file():
        return
    try:
        import shutil
        _ensure_scripts_on_path()
        from tour_guide_gestures import VoiceSpeaker
        path = VoiceSpeaker(voice=VOICE_NAME, enabled=True).prepare(_hello_text(PRIMARY_LANGUAGE))
        if path:
            temp = target_wav.with_suffix(".tmp")
            shutil.copy2(path, temp)
            temp.replace(target_wav)
    except (OSError, RuntimeError) as error:
        print(f"小科欢迎语准备失败：{type(error).__name__}", flush=True)


def prepare_turn_ack_audio(api_key):
    """在后台生成缺失的固定确认语（跟随主语言 zh/en）。"""
    active_lang = "zh" if PRIMARY_LANGUAGE == "zh" else "en"
    lang_variants = TURN_PROMPT_VARIANTS_BY_LANG[active_lang]
    repeat_text = "抱歉，刚才没听清，能请您再说一次吗？" if active_lang == "zh" else "Could you please repeat that?"
    policy = unified_speech_policy()
    if policy is not None:
        from unified_speech import synthesize_cached
        cfg = _ACTIVE_VOICE_CONFIG or {}
        texts = [phrase for phrases in lang_variants.values() for phrase in phrases]
        texts += [_hello_text(active_lang), repeat_text]
        for text in texts:
            try:
                synthesize_cached(text, api_key, cfg.get("dashscope_ws_url") or DASHSCOPE_WS_URL, policy)
            except Exception as error:
                print(f"Unified prompt cache unavailable: {type(error).__name__}", flush=True)
        return
    prepare_xiaoke_greeting()
    import urllib.request

    vc = _import_voice_config()
    cfg = _ACTIVE_VOICE_CONFIG or {}
    tts_url = cfg.get("dashscope_tts_url") or vc.DEFAULT_DASHSCOPE_TTS_URL
    tts_model = cfg.get("dashscope_tts_model") or vc.DEFAULT_DASHSCOPE_TTS_MODEL
    variants = [(group, index, phrase) for group, phrases in lang_variants.items()
                for index, phrase in enumerate(phrases)]
    for group, index, phrase in variants:
        wav_path = prompt_cache_path(group, index, active_lang)
        if _read_turn_ack_pcm(wav_path):
            continue
        try:
            TURN_ACK_CACHE_DIR.mkdir(parents=True, exist_ok=True)
            request = urllib.request.Request(
                tts_url,
                data=json.dumps({"model": tts_model, "input": {"text": phrase, "voice": VOICE_NAME}}).encode(),
                headers={"Authorization": f"Bearer {api_key}", "Content-Type": "application/json"},
            )
            with urllib.request.urlopen(request, timeout=10) as reply:
                audio_url = json.load(reply)["output"]["audio"]["url"]
            with urllib.request.urlopen(audio_url, timeout=10) as reply:
                wav = reply.read()
            output = NamedTemporaryFile(dir=TURN_ACK_CACHE_DIR, delete=False)
            temporary = Path(output.name)
            try:
                with output:
                    output.write(wav)
                if not _read_turn_ack_pcm(temporary):
                    raise ValueError("音频格式无效")
                temporary.replace(wav_path)
            finally:
                temporary.unlink(missing_ok=True)
        except (OSError, KeyError, ValueError) as error:
            print(f"确认语缓存准备失败（{group}/{index}）：{type(error).__name__}", file=sys.stderr, flush=True)


def parse_tool_question(arguments, fallback=""):
    """从 Function Calling 的 JSON 参数里提取中文问题。"""
    if isinstance(arguments, dict):
        question = str(arguments.get("question", "")).strip()
        return question or fallback.strip()
    raw = str(arguments or "").strip()
    if raw:
        try:
            parsed = json.loads(raw)
        except ValueError:
            parsed = None
        if isinstance(parsed, dict):
            question = str(parsed.get("question", "")).strip()
            if question:
                return question
        return raw
    return fallback.strip()


def run_zenative_tool(zenative_agent, question, interrupted=None, user_text="", waiting_callback=None):
    """调用 Zenative Agent，清洗 Markdown，并附带同语种播报指令。"""
    from zenative_agent import ZenativeCancelled, strip_markdown

    lang = detect_utterance_lang(user_text or question)
    lang_name = LANG_DISPLAY_NAMES.get(lang, "English")
    flag = interrupted if interrupted is not None else Event()
    result_box = {}
    leadership_prompt = exhibition_leadership_prompt()
    request_text = f"{leadership_prompt}\n\nVisitor question: {question}" if leadership_prompt else question

    def worker():
        try:
            result_box["reply"] = zenative_agent.ask(
                request_text, timeout=ZENATIVE_TIMEOUT, cancel_event=flag,
            )
        except BaseException as error:  # noqa: BLE001
            result_box["error"] = error

    thread = Thread(target=worker, daemon=True)
    thread.start()

    while thread.is_alive():
        if waiting_callback is not None:
            waiting_callback()
        if flag.is_set():
            thread.join(timeout=1.0)
            return None
        thread.join(timeout=0.1)

    if flag.is_set():
        return None

    error = result_box.get("error")
    if error is not None:
        if isinstance(error, ZenativeCancelled):
            return None
        print(f"Zenative 查询失败：{error}", file=sys.stderr, flush=True)
        return f"[Respond strictly in {lang_name}] {ZENATIVE_FALLBACK_OUTPUT}"

    cleaned = _normalize_spoken_brands(strip_markdown(result_box.get("reply", "")), lang=lang)
    if not cleaned:
        print("Zenative 返回内容为空，使用兜底话术。", file=sys.stderr, flush=True)
        return f"[Respond strictly in {lang_name}] {ZENATIVE_FALLBACK_OUTPUT}"
    return (
        f"[IMPORTANT: The user asked in {lang_name}. Summarize the following answer strictly in natural spoken {lang_name}, "
        f"2 to 4 concise sentences, no symbols or Markdown. Keep your steady male voice unchanged.]\n{cleaned}"
    )


def _normalize_spoken_brands(text, lang="en"):
    """在英文口语播报中将 Syensqo / Scien 规范为标准英文词（Science Co / Scion），确保首音节精准读作拼音 sai。"""
    s = str(text or "")
    if lang == "en":
        s = re.sub(r"\b(?:Syensqo|Science Co)\s*[\(（]\s*(?:Syensqo|Science Co)\s*[\)）]", "Science Co", s, flags=re.IGNORECASE)
        s = re.sub(r"\bSyensqo['’]s\b", "Science Co's", s, flags=re.IGNORECASE)
        s = re.sub(r"\bSyensqo\b", "Science Co", s, flags=re.IGNORECASE)
        s = re.sub(r"\bScien\b", "Scion", s)
    return s


def _strip_plain_markdown(text):
    """清洗联网检索结果中的 Markdown、链接与多余空白，适合语音播报。"""
    s = str(text or "")
    s = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", s)
    s = re.sub(r"https?://\S+", "", s)
    s = re.sub(r"[#*`_~>|]+", " ", s)
    s = re.sub(r"\s+", " ", s).strip()
    return s


def run_web_search_tool(question, api_key, sink, watcher=None, interrupted=None, user_text="", waiting_callback=None):
    """关闭微信 Agent 后，使用百炼联网搜索（qwen-turbo + enable_search）快速查询并并行播报同语种垫话。"""
    import urllib.request

    lang = detect_utterance_lang(user_text or question)
    lang_name = LANG_DISPLAY_NAMES.get(lang, "English")
    flag = interrupted if interrupted is not None else Event()
    result_box = {}

    def worker():
        try:
            key = str(api_key or "").strip()
            if not key:
                raise RuntimeError("缺少百炼 API Key")
            last_err = None
            for search_model in WEB_SEARCH_MODELS:
                body = json.dumps({
                    "model": search_model,
                    "messages": [
                        {
                            "role": "system",
                            "content": (
                                f"You are a fast, accurate online search assistant. Search the live web and answer strictly in {lang_name} "
                                f"in 2 to 4 concise, natural spoken sentences. No Markdown, no bullet points, no URLs."
                            ),
                        },
                        {"role": "user", "content": question},
                    ],
                    "enable_search": True,
                    "search_options": {"forced_search": True, "search_strategy": "turbo"},
                }).encode("utf-8")
                req = urllib.request.Request(
                    WEB_SEARCH_URL,
                    data=body,
                    headers={"Authorization": f"Bearer {key}", "Content-Type": "application/json"},
                )
                try:
                    t_search = time.monotonic()
                    with urllib.request.urlopen(req, timeout=WEB_SEARCH_TIMEOUT) as resp:
                        data = json.loads(resp.read().decode("utf-8"))
                    choices = data.get("choices") or []
                    content = ""
                    if choices and isinstance(choices[0], dict):
                        content = str((choices[0].get("message") or {}).get("content") or "").strip()
                    if content:
                        print(f"[WEB_SEARCH] model={search_model} elapsed={time.monotonic()-t_search:.3f}s", flush=True)
                        result_box["reply"] = content
                        return
                except BaseException as err:  # noqa: BLE001
                    print(f"[WEB_SEARCH] model={search_model} failed ({time.monotonic()-t_search:.3f}s): {type(err).__name__}: {err}", file=sys.stderr, flush=True)
                    last_err = err
                    continue
            if last_err is not None:
                result_box["error"] = last_err
        except BaseException as error:  # noqa: BLE001
            result_box["error"] = error

    thread = Thread(target=worker, daemon=True)
    thread.start()

    while thread.is_alive():
        if waiting_callback is not None:
            waiting_callback()
        if flag.is_set():
            thread.join(timeout=1.0)
            return None
        thread.join(timeout=0.1)

    if flag.is_set():
        return None

    error = result_box.get("error")
    if error is not None:
        print(f"百炼联网查询失败：{error}", file=sys.stderr, flush=True)
        return f"[Respond strictly in {lang_name}] {WEB_SEARCH_FALLBACK_OUTPUT}"

    cleaned = _normalize_spoken_brands(_strip_plain_markdown(result_box.get("reply", "")), lang=lang)
    if not cleaned:
        print("百炼联网查询返回为空，使用兜底话术。", file=sys.stderr, flush=True)
        return f"[Respond strictly in {lang_name}] {WEB_SEARCH_FALLBACK_OUTPUT}"
    return (
        f"[IMPORTANT: The user asked in {lang_name}. Summarize the following online search result strictly in natural spoken {lang_name}, "
        f"2 to 4 concise sentences, no symbols or Markdown. Keep your steady male voice unchanged.]\n{cleaned}"
    )


def send(socket, kind, **fields):
    """发事件。网络层异常统一转成 RuntimeError，交给单轮恢复逻辑处理。"""
    from websocket import WebSocketException, WebSocketTimeoutException

    payload = json.dumps({"type": kind, **fields}, ensure_ascii=False)
    try:
        socket.send(payload)
    except WebSocketTimeoutException:
        # 超时可能只发出去半个帧，继续用这条连接会串包，只能结束本轮。
        raise RuntimeError(f"往上行发 {kind} 超时，网络卡了。") from None
    except WebSocketException as error:
        raise RuntimeError(f"百炼连接异常（发送 {kind}）：{error}") from None


def receive(socket):
    """读一个事件。

    WebSocketTimeoutException 原样上抛，由调用方决定继续轮询还是收尾；
    连接断开、报文损坏、业务错误都统一转成 RuntimeError，避免裸的
    websocket 异常穿透到主循环把整个进程带走（原来的"卡住"就有这一路）。
    """
    from websocket import WebSocketException, WebSocketTimeoutException

    try:
        message = socket.recv()
    except WebSocketTimeoutException:
        raise
    except WebSocketException as error:
        raise RuntimeError(f"百炼连接异常：{error}") from None
    if not message:
        raise RuntimeError("百炼已关闭连接。")
    try:
        event = json.loads(message)
        kind = event["type"]
    except (KeyError, TypeError, ValueError):
        raise RuntimeError("百炼返回了无法解析的消息。") from None
    if kind == "error":
        error = event.get("error", {})
        message = str(error.get("message", ""))
        inactive = ("no active response", "no ongoing response", "no response to cancel",
                    "response_cancel_not_active", "没有正在进行的回复")
        if any(phrase in (str(error.get("code", "")) + " " + message).lower() for phrase in inactive):
            return event
        raise RuntimeError(f"百炼错误 {error.get('code', '')} {message}")
    return event


def wait_for(socket, kind, timeout=HANDSHAKE_TIMEOUT):
    """等到指定事件。超时明确报错，不再抛裸的 WebSocketTimeoutException。"""
    from websocket import WebSocketTimeoutException

    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f"等待百炼 {kind} 超时。")
        socket.settimeout(remaining)
        try:
            event = receive(socket)
        except WebSocketTimeoutException:
            raise RuntimeError(f"等待百炼 {kind} 超时。") from None
        if event["type"] == kind:
            return event


def drain_events(socket, window=0.3):
    """丢掉上一轮遗留的事件（取消后残余的音频帧等），免得混进下一轮。

    只要出现一小段空档就认为排空了；任何异常都直接收手，
    后面的 clear/send 会把真正的连接问题报出来。
    """
    from websocket import WebSocketException

    socket.settimeout(0.05)
    end = time.monotonic() + window
    try:
        while time.monotonic() < end:
            try:
                socket.recv()
            except (WebSocketException, RuntimeError):
                return
    finally:
        socket.settimeout(RECV_POLL)


def cancel_response(socket):
    """请求云端取消本轮回复。

    拿不到确认不算失败：下一轮开头的 drain + clear 会把残余事件清掉。
    原实现在这里等不到确认就会抛 WebSocketTimeoutException 把进程带走。
    """
    from websocket import WebSocketTimeoutException

    try:
        send(socket, "response.cancel", event_id=f"t800_cancel_{uuid4().hex}")
        deadline = time.monotonic() + 5
        while (remaining := deadline - time.monotonic()) > 0:
            socket.settimeout(remaining)
            try:
                if receive(socket)["type"] in ("response.done", "error"):
                    return
            except WebSocketTimeoutException:
                return
    except RuntimeError:
        return
    finally:
        socket.settimeout(RECV_POLL)


def _strip_legacy_english_only_prefix(prompt_text: str) -> str:
    """When primary language is switched to Chinese, strip legacy hardcoded English-only prefixes."""
    s = str(prompt_text or "")
    s = re.sub(
        r"HIGHEST PRIORITY:\s*Always speak English only\.[^\n]*?(?:Latin letters\.\s*)?",
        "",
        s,
        flags=re.IGNORECASE,
    )
    s = re.sub(
        r"All other words remain English\.?",
        "",
        s,
        flags=re.IGNORECASE,
    )
    return s.strip()


def build_instructions(*, enable_zenative=False, enable_web_search=False, primary_language=None):
    """Build full system instructions for DashScope Realtime dialogue."""
    lang = (primary_language or PRIMARY_LANGUAGE or "en").strip().lower()
    is_zh = (lang == "zh")

    if enable_zenative:
        instructions = SYSTEM_PROMPT_ZENATIVE
    else:
        instructions = SYSTEM_PROMPT_BASIC
        if enable_web_search and WEB_SEARCH_TOOL_NAME not in instructions:
            instructions = (
                f"{instructions}\n"
                f"ONLINE SEARCH RULE: For any factual, up-to-date, or professional question—including anything about "
                f"Syensqo (世索科), its company, materials, products, technology, or news—call the {WEB_SEARCH_TOOL_NAME} tool "
                f"to search the live internet, and summarize the result concisely in 2 to 4 spoken sentences."
            )

    if is_zh:
        instructions = _strip_legacy_english_only_prefix(instructions)
        instructions = (
            f"{instructions}\n"
            "语音播报一致性规则：始终保持自然、沉稳、亲切的男声导览口吻，语速适中，不要念出 Markdown 符号、星号或网址。"
        )
    else:
        instructions = (
            f"{instructions}\n"
            "PRONUNCIATION & VOICE CONSISTENCY RULE: Whenever saying the brand name 'Syensqo' in English, ALWAYS pronounce it as "
            "the two standard English words 'Science Co' (/ˈsaɪ.əns koʊ/, starting clearly with 'sai' like 'Science'), and 'Scien' as 'Scion' (/ˈsaɪ.ən/). "
            "In each spoken reply, say the company name at most once as Science Co. Skip the original spelling and any pronunciation in parentheses. Use a pronoun or omit later mentions. "
            "Always maintain one fixed, steady, natural male tour-guide voice timbre across every turn and across language switches; "
            "Keep the same English accent and pronunciation as your opening greeting for the entire conversation, including tool summaries and fallback replies. Never imitate a visitor accent or switch accents based on a name, topic, or language. Keep the same vocal persona and pitch style."
        )

    if enable_zenative or enable_web_search:
        lookup_tool = ZENATIVE_TOOL_NAME if enable_zenative else WEB_SEARCH_TOOL_NAME
        instructions += (
            f"\nSYENSQO LOOKUP RULE: Before answering every question about Syensqo (世索科), including its people, "
            f"business, products, and follow-ups about them, call {lookup_tool} to check the on-device corpus first. "
            "Send a self-contained question and resolve pronouns from context. "
            "Give relevant local excerpts precedence. For details missing from the local excerpts, call the same tool "
            "with cloud_fallback set to true once; preserve the established local facts. "
        )
    leadership_prompt = exhibition_leadership_prompt()
    if leadership_prompt:
        instructions = f"{instructions}\n\n{leadership_prompt}"
    instructions += (
        f"\nROUTE RECOMMENDATION RULE: Whenever a visitor asks to recommend a route, introduce the exhibition hall, "
        f"show them around, plan a tour, or asks what routes/stops are available, ALWAYS call {ROUTE_RECOMMEND_TOOL_NAME} "
        "to retrieve the live saved routes on the current map and pop up the route confirmation button on the console. "
        "Then summarize the recommended route concisely in spoken language."
        f"\nSTOP CONFIRMATION RULE: Whenever a visitor asks to stop, pause, cancel, or end the tour or Q&A (in Chinese or English), "
        f"ALWAYS call {STOP_CONFIRM_TOOL_NAME} to pop up a stop confirmation dialog on the operator console, "
        "and politely inform the visitor that confirmation is pending on the operator console."
    )

    if is_zh:
        instructions += (
            f"\nROBOT IDENTITY: 你叫{ROBOT_NAME}，是一台众擎 T800 导览机器人。普通问答请直接作答，不要每次重复打招呼或自我介绍，除非访客明确问你是谁或你叫什么。"
            "\nHIGHEST PRIORITY LANGUAGE RULE: 无论访客用中文还是英文提问，默认一律使用自然、简洁的中文普通话口语回答（1 到 4 句短句），包括问候语、查询总结与兜底提示。覆盖上文中任何仅限英文的要求。专业英文专有名词可保留并自然用中文解释。"
        )
    else:
        instructions += f'\nROBOT IDENTITY: Your name is {ROBOT_NAME}. When the visitor explicitly asks your name, write it using exactly these characters, including in English replies. Speak the proper name {ROBOT_NAME} in Mandarin, xiǎo kē. All other words in your replies must be English. Do not transliterate your name into Latin letters. '
        instructions += "\nHIGHEST PRIORITY: Always speak English only, including greetings, waiting prompts, tool summaries, errors and replies to non-English questions. Override any earlier instruction to match the user language."
        instructions += f'\nNAME EXCEPTION (HIGHEST PRIORITY): The robot name must always be written and pronounced as {ROBOT_NAME} in Mandarin. Keep every other word of the response in English. Never render the robot name in Latin letters.'
        instructions += f'\nCONVERSATION FLOW (HIGHEST PRIORITY): A local welcome has already greeted the visitor. For every ordinary question, answer it immediately without a greeting or self-introduction. Do not prepend Hi, Hello, I am {ROBOT_NAME}, I am your tour guide, or a description of your job. Do not repeat your name unless the visitor explicitly asks who you are, asks your name, or asks for a self-introduction. This remains true after reconnecting and when summarizing tool results. When explicitly asked your identity, answer briefly using the name {ROBOT_NAME}. All other words remain English.'
    return instructions


def configure(socket, model, *, enable_zenative=False, enable_web_search=False):
    wait_for(socket, "session.created")
    input_format = {"type": "pcm", "sample_rate": INPUT_RATE}
    output = {"format": {"type": "pcm", "sample_rate": OUTPUT_RATE}}
    instructions = build_instructions(enable_zenative=enable_zenative, enable_web_search=enable_web_search)
    session = {
        "modalities": ["text"] if unified_speech_policy() else ["text", "audio"],
        "turn_detection": {"type": "server_vad", "threshold": VAD_THRESHOLD, "silence_duration_ms": VAD_SILENCE_MS},
        "instructions": instructions,
        "input_audio_transcription": {"model": "qwen3-asr-flash-realtime"},
        "audio": {"input": {"format": input_format}, "output": output},
    }
    tools = []
    if enable_zenative or enable_web_search:
        tool = (ZENATIVE_TOOLS if enable_zenative else WEB_SEARCH_TOOLS)[0]
        parameters = tool["parameters"]
        properties = dict(parameters["properties"])
        properties["cloud_fallback"] = {
            "type": "boolean",
            "description": "True only after local excerpts were returned for this turn and lack requested facts.",
        }
        tools.append({
            **tool,
            "description": "Checks the robot's local Syensqo corpus first. " + tool["description"],
            "parameters": {**parameters, "properties": properties},
        })
    tools.append(ROUTE_RECOMMEND_TOOL)
    tools.append(STOP_CONFIRM_TOOL)
    session["tools"] = tools
    if model == SHARED_MODEL:
        session["voice"] = VOICE_NAME
    else:
        input_format.update(sample_format="s16le", channels=1, packing="interleaved", channel_layout="mono")
        output["voice"] = VOICE_NAME
    send(socket, "session.update", session=session)
    wait_for(socket, "session.updated")
    print(f"[SPEECH_BACKEND] {'unified_streaming_tts' if unified_speech_policy() else 'direct_omni'} voice=Ethan lang={PRIMARY_LANGUAGE} vad_silence_ms={VAD_SILENCE_MS}", flush=True)


def amplified_samples(pcm, max_gain):
    """在增益上限内放大，保留波形的峰值余量。"""
    import numpy as np

    samples = np.frombuffer(pcm, dtype="<i2").astype(np.float32)
    peak = max(float(np.max(np.abs(samples))), 1.0)

    return samples * min(max_gain, 32767 / peak)


class WarmMicrophone:
    """One continuously drained capture process for the whole no-wake QA session.

    Muted frames are discarded, never buffered for later upload. Only fresh frames
    received after begin() may enter the bounded queue.
    """
    def __init__(self, source, profile=None):
        self.source, self.profile = source, profile
        self.stop = Event()
        self.ready = Event()
        self.errors = Queue()
        self.frames = Queue(maxsize=100)
        self.lock = Lock()
        self.accepting = False
        self.epoch = 0
        self.thread = Thread(target=self.run, daemon=True)

    def __enter__(self):
        self.thread.start()
        if not self.ready.wait(8):
            self.close()
            raise RuntimeError("预启动麦克风超时，未播放问答邀请")
        try:self.check_error()
        except Exception:
            self.close()
            raise
        print("[QA_AUDIO] capture ready; muted until invitation ends", flush=True)
        return self

    def check_error(self):
        if not self.errors.empty():
            raise RuntimeError(f"持续收音失败：{self.errors.get_nowait()}")

    def discard(self):
        while True:
            try:self.frames.get_nowait()
            except Empty:return

    def begin(self):
        self.check_error()
        with self.lock:
            if self.accepting:
                return  # Preserve the next question already captured after playback.
            self.discard()
            self.epoch += 1
            self.accepting = True
        print(f"[QA_AUDIO] listening gate opened at={time.monotonic():.3f}", flush=True)

    def mute(self):
        with self.lock:
            self.accepting = False
            self.epoch += 1
            self.discard()

    def read(self):
        self.check_error()
        try:
            frames = [self.frames.get(timeout=.2)]
            # Keep 20ms capture boundaries but batch about 100ms per cloud send.
            deadline = time.monotonic() + .08
            while len(frames) < 5:
                remaining = deadline - time.monotonic()
                if remaining <= 0:break
                try:frames.append(self.frames.get(timeout=remaining))
                except Empty:break
            self.check_error()
            return b"".join(frames)
        except Empty:
            self.check_error()
            return None

    def run(self):
        import numpy as np
        try:
            enhancer = None
            if self.profile is not None:
                from audio_enhancement import LiveSpeechEnhancer
                enhancer = LiveSpeechEnhancer(self.profile, neural=True)
            with audio_process(microphone_command(self.source), stdout=subprocess.PIPE) as process:
                fd = process.stdout.fileno()
                pending = b""
                while not self.stop.is_set():
                    ready, _, _ = select.select([fd], [], [], .2)
                    if not ready:continue
                    # A 20ms read bounds frames straddling the playback boundary.
                    audio = os.read(fd, 640)
                    if not audio:raise RuntimeError("持续麦克风采集已退出")
                    with self.lock:
                        epoch, accepting = self.epoch, self.accepting
                    pcm, pending = split_pcm_frames(pending + audio, 1)
                    if not pcm:continue
                    samples = (amplified_samples(pcm, UPLINK_GAIN) if enhancer is None
                               else enhancer.process(np.frombuffer(pcm, dtype="<i2")) * 32767)
                    self.ready.set()
                    if not samples.size:continue
                    payload = samples.astype("<i2").tobytes()
                    with self.lock:
                        if not accepting or not self.accepting or epoch != self.epoch:continue
                        if TOUR_SPEAKING_LOCK.exists():continue
                        try:self.frames.put_nowait(payload)
                        except Full:raise RuntimeError("上行积压超过2秒，丢弃本轮而非继续旧录音")
        except Exception as error:
            if not self.stop.is_set():self.errors.put(error)
            self.ready.set()

    def close(self):
        self.stop.set()
        self.mute()
        if self.thread.is_alive():self.thread.join(timeout=4)

    def __exit__(self, *args):
        self.close()
        return False


def upload_audio(socket, source, stop, errors, profile=None, capture=None):
    import numpy as np

    if capture is not None:
        try:
            first_chunk = True
            while not stop.is_set():
                payload = capture.read()
                if payload is None:continue
                if stop.is_set():break
                send(socket, "input_audio_buffer.append", audio=base64.b64encode(payload).decode("ascii"))
                if first_chunk:
                    print(f"[QA_AUDIO] first upload at={time.monotonic():.3f}", flush=True)
                    first_chunk = False
        except Exception as error:
            if not stop.is_set():errors.put(error)
        finally:
            capture.mute()
        return

    try:
        enhancer = None
        if profile is not None:
            from audio_enhancement import LiveSpeechEnhancer
            enhancer = LiveSpeechEnhancer(profile, neural=True)

        with audio_process(microphone_command(source), stdout=subprocess.PIPE) as process:
            fd = process.stdout.fileno()
            first_chunk = True
            pending = b""
            while not stop.is_set():
                ready, _, _ = select.select([fd], [], [], 0.2)
                if not ready or stop.is_set():
                    continue
                audio = os.read(fd, 3200)
                if not audio:
                    raise RuntimeError("读不到麦克风，请用 --list-devices 检查音源。")
                pcm, pending = split_pcm_frames(pending + audio, 1)
                if not pcm:
                    continue
                if enhancer is None:
                    samples = amplified_samples(pcm, UPLINK_GAIN)
                else:
                    samples = enhancer.process(np.frombuffer(pcm, dtype="<i2")) * 32767
                if not samples.size:
                    continue
                if Path("/tmp/embuddy_tour_speaking.lock").exists():
                    continue
                payload = samples.astype("<i2").tobytes()
                if stop.is_set():
                    return
                send(socket, "input_audio_buffer.append", audio=base64.b64encode(payload).decode("ascii"))
                if first_chunk:
                    print("正在上传，请说话。说完停一下即可。", flush=True)
                    first_chunk = False
    except Exception as error:
        if not stop.is_set():
            errors.put(error)


def turn_error(errors):
    """取出上行线程的错误，统一成可恢复的异常类型。"""
    if errors.empty():
        return None
    error = errors.get_nowait()
    if isinstance(error, (OSError, RuntimeError)):
        return error
    return RuntimeError(f"上行线程异常：{error}")


def listen_and_reply(socket, source, sink, idle_deadline=None, watcher=None, profile=None,
                     prompt=INTERRUPT_PROMPT, *, zenative_agent=None, dashscope_key="", audio_buffer_prepared=False, capture=None, persistent=False):
    """听一轮、答一轮。

    只负责"这一轮"：网络抖动、服务端不收句尾、只回文字不回语音、被唤醒词
    打断，都在本轮收尾后返回或抛 RuntimeError，由 wake_dialogue 决定继续听
    还是重连，不再让一次异常把整个会话和进程一起带走。
    """
    from websocket import WebSocketTimeoutException

    if idle_deadline is not None and time.monotonic() >= idle_deadline:
        return None

    if not audio_buffer_prepared:
        socket.settimeout(HANDSHAKE_TIMEOUT)
        # 先把上一轮取消后残余的事件（迟到的音频帧）排掉，再清缓冲区。
        drain_events(socket)
        send(socket, "input_audio_buffer.clear")
        try:
            wait_for(socket, "input_audio_buffer.cleared", timeout=HANDSHAKE_TIMEOUT)
        except RuntimeError as error:
            # 缓冲区本来就空时服务端可能不回 cleared，不值得把整轮作废。
            print(f"（{error}继续）", flush=True)
    socket.settimeout(RECV_POLL)

    if capture is not None:
        capture.begin()
    stop = Event()
    errors = Queue()
    uploader = Thread(target=upload_audio, args=(socket, source, stop, errors, profile, capture), daemon=True)
    uploader.start()
    started_at = time.monotonic()
    deadline = None if persistent else (idle_deadline if idle_deadline is not None else started_at + RECORD_LIMIT)
    # 绝对上限：speech_started 之后 deadline 会被置 None（等句尾、等回复），
    # 万一服务端再也不发事件，这里保证最多 TURN_LIMIT 秒就退出，
    # 不会再出现"终端停在已检测到讲话、机器人一声不吭也不再退出"。
    hard_deadline = None if persistent else started_at + TURN_LIMIT
    last_event_at = started_at
    speech_finished_at = None
    heard_speech = False
    output = None
    reply_audio_started = False
    turn_acknowledged = False
    received_acknowledged = False
    text_started = False
    response_started = False
    response_nudged = False
    response_finished = False
    interrupted = Event()
    user_transcript = ""
    turn_language = ""
    reply_language = ""
    pending_tool_call = None
    tool_calls_used = 0
    local_answer_returned = False
    route_rec_lock = Lock()
    route_rec_state = {"triggered": False, "rec": None, "done": Event()}
    stop_confirm_lock = Lock()
    stop_confirm_state = {"triggered": False, "req": None, "done": Event()}

    def trigger_route_recommendation_async(query_text):
        with route_rec_lock:
            if route_rec_state["triggered"]:
                return
            route_rec_state["triggered"] = True
        def _worker():
            try:
                rec = request_console_route_recommendation(query_text)
                route_rec_state["rec"] = rec
                if rec:
                    print(f"[ROUTE_RECOMMEND] route={rec.get('route_name')} stops={rec.get('stop_count')} id={rec.get('id')}", flush=True)
            except Exception as exc:
                print(f"[ROUTE_RECOMMEND] skipped: {type(exc).__name__}: {exc}", flush=True)
            finally:
                route_rec_state["done"].set()
        Thread(target=_worker, daemon=True).start()

    def trigger_stop_confirmation_async(query_text):
        with stop_confirm_lock:
            if stop_confirm_state["triggered"]:
                return
            stop_confirm_state["triggered"] = True
        def _worker():
            try:
                req = request_console_stop_confirmation(query_text)
                stop_confirm_state["req"] = req
                if req:
                    print(f"[STOP_CONFIRM] mode={req.get('mode')} id={req.get('id')}", flush=True)
            except Exception as exc:
                print(f"[STOP_CONFIRM] skipped: {type(exc).__name__}: {exc}", flush=True)
            finally:
                stop_confirm_state["done"].set()
        Thread(target=_worker, daemon=True).start()

    live_speech = None
    clause_buffer = None
    policy = unified_speech_policy()
    if policy is not None:
        from unified_speech import LiveSpeech, Clauses
        clause_buffer = Clauses()
        def rendered_audio(pcm):
            nonlocal reply_audio_started
            if output is None:
                raise RuntimeError("Unified renderer started before playback was ready")
            output.push(pcm)
            reply_audio_started = True
        cfg = _ACTIVE_VOICE_CONFIG or {}
    def start_live_speech():
        nonlocal live_speech
        if policy is not None and live_speech is None:
            live_speech = LiveSpeech(cfg.get("dashscope_ws_url") or DASHSCOPE_WS_URL, dashscope_key, policy,
                                     rendered_audio, errors)

    def enqueue_audio(pcm, playback):
        nonlocal output
        if output is None:
            uploader.join(timeout=3)
            if uploader.is_alive():
                raise RuntimeError("麦克风上行未停止，已取消本轮播报。")
            error = turn_error(errors)
            if error is not None:
                raise error
            output = playback.enter_context(AsyncAudioPlayer(sink, OUTPUT_RATE, watcher, interrupted, errors, boost=(live_speech is None)))
        output.push(pcm)

    def acknowledge_turn(playback, lang):
        nonlocal turn_acknowledged
        if (turn_acknowledged or interrupted.is_set() or reply_audio_started or text_started
                or speech_finished_at is None or time.monotonic() - speech_finished_at < TURN_ACK_WAIT):
            return
        turn_acknowledged = True
        pcm, phrase = next_turn_prompt("waiting")
        if pcm:
            enqueue_audio(pcm, playback)
            print(f"[TURN_PROMPT] waiting: {phrase}", flush=True)

    try:
        with ExitStack() as playback:
            while True:
                if interrupted.is_set():
                    break
                now = time.monotonic()
                if deadline is not None and now >= deadline:
                    break
                if hard_deadline is not None and now >= hard_deadline:
                    print(f"\n这一轮超过 {TURN_LIMIT} 秒没有收尾，先放弃。", flush=True)
                    break
                error = turn_error(errors)
                if error is not None:
                    raise error
                if speech_finished_at is not None and now - speech_finished_at >= TURN_ACK_WAIT:
                    acknowledge_turn(playback, turn_language or reply_language or "zh")
                try:
                    event = receive(socket)
                except WebSocketTimeoutException:
                    # 收句尾后若服务端未自动触发回复，2.5 秒后主动补发一次 response.create，避免 15 秒空等。
                    if (stop.is_set() and not response_started and not response_nudged
                            and speech_finished_at is not None and time.monotonic() - speech_finished_at >= 2.5):
                        response_nudged = True
                        try:
                            send(socket, "response.create")
                        except RuntimeError:
                            pass
                        continue
                    # 已经收句尾、在等回复却长时间一个字都没有：这次回复丢了，
                    # 赶紧收尾让用户重说，别在这里干等。
                    if stop.is_set() and time.monotonic() - last_event_at >= EVENT_STALL:
                        raise RuntimeError(f"百炼 {EVENT_STALL} 秒没有回应。") from None
                    continue
                last_event_at = time.monotonic()

                kind = event["type"]
                if kind in ("input_audio_buffer.speech_started", "input_audio_buffer.speech_stopped", "input_audio_buffer.committed", "response.created", "conversation.item.input_audio_transcription.completed", "response.done"):
                    print(f"[TURN {started_at:.3f} +{time.monotonic()-started_at:.3f}s] {kind} audio_end_ms={event.get('audio_end_ms')} item_id={event.get('item_id')}", flush=True)
                if kind in ("response.created", "response.audio.delta", "response.audio_transcript.delta"):
                    response_started = True
                if kind == "response.done":
                    response_finished = True
                if interrupted.is_set():
                    break
                if kind == "input_audio_buffer.speech_started" and not stop.is_set():
                    heard_speech = True
                    start_live_speech()  # Preconnect during speech and the 1.3s end silence, not idle.
                    print("已检测到讲话。", flush=True)
                    if idle_deadline is not None or persistent:
                        deadline = None
                    if hard_deadline is None:
                        hard_deadline = time.monotonic() + TURN_LIMIT
                if (kind in ("input_audio_buffer.speech_stopped", "input_audio_buffer.committed",
                             "response.created", "response.audio.delta") and not stop.is_set()):
                    stop.set()
                    speech_finished_at = time.monotonic()
                    deadline = speech_finished_at + REPLY_LIMIT
                    print("上传完成，等待千问回复…", flush=True)

                if (heard_speech and not received_acknowledged and
                        kind in ("input_audio_buffer.speech_stopped", "input_audio_buffer.committed")):
                    received_acknowledged = True
                    pcm, phrase = next_turn_prompt("received")
                    if pcm:
                        enqueue_audio(pcm, playback)
                        print(f"[TURN_PROMPT] received: {phrase}", flush=True)

                if kind == "conversation.item.input_audio_transcription.delta":
                    reported_language = str(event.get("language") or "").lower().split("-", 1)[0]
                    partial = f"{event.get('text') or ''}{event.get('stash') or ''}".strip()
                    if reported_language in TURN_ACK_PHRASES:
                        turn_language = reported_language
                    elif partial:
                        turn_language = detect_utterance_lang(partial)
                elif kind == "conversation.item.input_audio_transcription.completed":
                    transcript = str(event.get("transcript", "")).strip()
                    if transcript:
                        user_transcript = transcript
                        turn_language = detect_utterance_lang(transcript)
                        print(f"用户：{transcript}", flush=True)
                        if matches_stop_intent(transcript):
                            trigger_stop_confirmation_async(transcript)
                        elif matches_route_recommend_intent(transcript):
                            trigger_route_recommendation_async(transcript)
                elif kind == "response.function_call_arguments.done":
                    call_id = event.get("call_id")
                    name = event.get("name")
                    if call_id and name:
                        pending_tool_call = (call_id, name, event.get("arguments", ""))
                elif kind == "response.audio.delta":
                    if live_speech is not None:
                        raise RuntimeError("Unified text backend unexpectedly returned native audio")
                    try:
                        audio = base64.b64decode(event["delta"], validate=True)
                    except ValueError:
                        raise RuntimeError("千问返回的音频数据无法解析。") from None
                    if audio:
                        if not reply_audio_started and speech_finished_at is not None:
                            print(f"[TIMING] direct_omni_first_audio_sec={time.monotonic()-speech_finished_at:.3f}", flush=True)
                        if deadline is not None:
                            deadline = max(deadline, time.monotonic() + 15)
                        enqueue_audio(audio, playback)
                        reply_audio_started = True
                elif kind in ("response.text.delta", "response.output_text.delta") and policy is not None:
                    start_live_speech()
                    delta = str(event.get("delta") or "")
                    if delta:
                        print(("回复：" if not text_started else "") + delta, end="", flush=True)
                        text_started = True
                        for chunk in clause_buffer.feed(delta):
                            enqueue_audio(b"", playback)  # Create player in this thread before callbacks.
                            live_speech.feed(chunk)
                elif kind == "response.audio_transcript.delta":
                    if not reply_language and any(char.isalpha() for char in event["delta"]):
                        reply_language = detect_utterance_lang(event["delta"])
                    print(("回复：" if not text_started else "") + event["delta"], end="", flush=True)
                    text_started = True
                elif kind == "response.audio_transcript.done" and not text_started and event.get("transcript"):
                    print("回复：" + event["transcript"], end="", flush=True)
                    text_started = True
                elif kind == "response.done":
                    if pending_tool_call is None:
                        for item in event.get("response", {}).get("output") or ():
                            if item.get("type") == "function_call" and item.get("call_id") and item.get("name"):
                                pending_tool_call = (item["call_id"], item["name"], item.get("arguments", ""))
                                break
                    if (pending_tool_call is not None and (zenative_agent is not None or bool(dashscope_key))
                            and tool_calls_used < MAX_TOOL_CALLS_PER_TURN):
                        call_id, tool_name, raw_args = pending_tool_call
                        pending_tool_call = None
                        tool_calls_used += 1
                        stop.set()
                        uploader.join(timeout=3)
                        if uploader.is_alive():
                            raise RuntimeError("麦克风上行未停止，已取消本轮查询。")
                        error = turn_error(errors)
                        if error is not None:
                            raise error
                        question = parse_tool_question(raw_args, fallback=user_transcript)
                        skip_local = local_answer_returned and cloud_fallback_requested(raw_args)
                        tool_output = None
                        if tool_name in (ZENATIVE_TOOL_NAME, WEB_SEARCH_TOOL_NAME) and not skip_local and not interrupted.is_set():
                            tool_output = local_knowledge_output(question)
                        local_answer_returned = tool_output is not None
                        if tool_output is None and not interrupted.is_set():
                            if tool_name == ROUTE_RECOMMEND_TOOL_NAME:
                                trigger_route_recommendation_async(question or user_transcript)
                                route_rec_state["done"].wait(timeout=3.0)
                                tool_output = format_route_recommendation_output(
                                    route_rec_state["rec"],
                                    lang=(turn_language or detect_utterance_lang(question or user_transcript)),
                                )
                            elif tool_name == STOP_CONFIRM_TOOL_NAME:
                                trigger_stop_confirmation_async(question or user_transcript)
                                stop_confirm_state["done"].wait(timeout=3.0)
                                tool_output = format_stop_confirmation_output(
                                    stop_confirm_state["req"],
                                    lang=(turn_language or detect_utterance_lang(question or user_transcript)),
                                )
                            elif tool_name == ZENATIVE_TOOL_NAME and zenative_agent is not None:
                                acknowledge_turn(playback, turn_language or detect_utterance_lang(question))
                                print(f"分流至 Zenative：{question}", flush=True)
                                tool_output = run_zenative_tool(
                                    zenative_agent, question, interrupted=interrupted,
                                    user_text=user_transcript, waiting_callback=lambda: acknowledge_turn(playback, "en"),
                                )
                            elif tool_name == WEB_SEARCH_TOOL_NAME:
                                acknowledge_turn(playback, turn_language or detect_utterance_lang(question))
                                print(f"百炼联网查询：{question}", flush=True)
                                tool_output = run_web_search_tool(
                                    question, dashscope_key, sink, watcher=watcher, interrupted=interrupted,
                                    user_text=user_transcript, waiting_callback=lambda: acknowledge_turn(playback, "en"),
                                )
                            else:
                                tool_output = f"未知工具：{tool_name}"
                        if interrupted.is_set() or tool_output is None:
                            interrupted.set()
                            break
                        send(socket, "conversation.item.create", item={
                            "type": "function_call_output",
                            "call_id": call_id,
                            "output": tool_output,
                        })
                        send(socket, "response.create")
                        # 外部查询耗时不计入百炼 EVENT_STALL；回传结果后重新开始等语音回复。
                        now = time.monotonic()
                        last_event_at = now
                        deadline = now + REPLY_LIMIT
                        hard_deadline = max(hard_deadline, now + REPLY_LIMIT + 15)
                        response_finished = False
                        continue
                    status = str(event.get("response", {}).get("status", ""))
                    if live_speech is not None and status == "completed":
                        for chunk in clause_buffer.feed("", final=True):
                            enqueue_audio(b"", playback)
                            live_speech.feed(chunk)
                        live_speech.finish()
                        print(f"[UNIFIED_TTS] first_audio_from_first_clause={live_speech.first_audio-live_speech.started:.3f}s", flush=True)
                    if speech_finished_at is not None:
                        acknowledge_turn(playback, turn_language or reply_language or "zh")
                    if status != "completed" or not reply_audio_started:
                        raise RuntimeError(f"本轮回复无完整音频，状态 {status}；丢弃本轮并请求重说")
                    if live_speech is not None:
                        live_speech.close()
                    break
        playback_ended_at = time.monotonic()
    finally:
        if live_speech is not None:
            live_speech.close()
        stop.set()
        uploader.join(timeout=3)
        if capture is not None:
            capture.mute()

    if text_started:
        print(flush=True)
    error = turn_error(errors)
    if error is not None:
        raise error
    if interrupted.is_set():
        if not response_finished:
            cancel_response(socket)
        time.sleep(max(0, playback_ended_at + ECHO_TAIL_SECONDS - time.monotonic()))
        # 被打断后补一句提示语：确认"我已经停嘴了"，用户听到就知道可以接着问。
        say_interrupt_prompt(sink, prompt)
        return time.monotonic()
    if response_finished:
        if capture is not None:
            capture.begin()
        else:
            time.sleep(max(0, playback_ended_at + ECHO_TAIL_SECONDS - time.monotonic()))
        return time.monotonic()
    if speech_finished_at is not None:
        raise RuntimeError("等待千问回复超时。")
    if heard_speech:
        raise RuntimeError("没等到百炼确认你说完，请再说一次。")
    if idle_deadline is not None:
        return None
    raise RuntimeError("这一轮没听到完整的一句话。")


def create_keyword_spotter(model_dir, keywords="keywords_all.txt", *, threshold=WAKE_KEYWORD_THRESHOLD):
    global WAKE_KEYWORDS, WAKE_PROMPT
    import sherpa_onnx

    keywords_path = None
    if _ACTIVE_VOICE_CONFIG is not None:
        try:
            vc = _import_voice_config()
            compiled_path, lines, warnings = vc.write_runtime_keywords_file(
                _ACTIVE_VOICE_CONFIG,
                config_path=_ACTIVE_CONFIG_PATH,
                tokens_path=model_dir / "tokens.txt",
            )
            for warn in warnings:
                print(f"[唤醒词] {warn}", file=sys.stderr, flush=True)
            if lines:
                keywords_path = compiled_path
                tags = vc.extract_wake_tags(lines, _ACTIVE_VOICE_CONFIG.get("wake_words") or WAKE_KEYWORDS)
                WAKE_KEYWORDS = tuple(tags)
                WAKE_PROMPT = "或".join(f"「{word}」" for word in WAKE_KEYWORDS)
        except Exception as exc:
            print(f"[唤醒词] 编译控制台唤醒词失败，回退默认词表：{exc}", file=sys.stderr, flush=True)

    if keywords_path is None:
        for candidate in (
            Path(__file__).resolve().parent / keywords,
            Path.home() / keywords,
            model_dir / keywords,
            model_dir / "keywords.txt",
        ):
            if candidate.exists():
                keywords_path = candidate
                break
        if keywords_path is None:
            keywords_path = model_dir / "keywords.txt"
    return sherpa_onnx.KeywordSpotter(
        tokens=str(model_dir / "tokens.txt"),
        encoder=str(model_dir / "encoder.int8.onnx"),
        decoder=str(model_dir / "decoder.onnx"),
        joiner=str(model_dir / "joiner.int8.onnx"),
        keywords_file=str(keywords_path),
        num_threads=1,
        max_active_paths=8,
        keywords_score=2.0,
        keywords_threshold=threshold,
        provider="cpu",
    )


def wait_for_keyword(spotter, source, stopping=None, *, profiles=None):
    """逐麦识别，实时降噪前后的信号各自保留唤醒机会。"""
    import numpy as np

    array = is_aiui_array(source, audio_channels(source))
    channels = ARRAY_CHANNELS if array else 1
    indexes = WAKE_CHANNELS if array else (0,)
    inputs = []
    if profiles is not None:
        from audio_enhancement import LiveSpeechEnhancer
        # ch0 的新增益拾取远处的弱音，ch3 与播报打断保留原识别支路。
        inputs.extend((index, spotter.create_stream(),
                       LiveSpeechEnhancer(profiles[index], keyword_reference=not array or index == 3))
                      for index in indexes)
    # 现场回放中，原始支路能听到降噪后变弱的 2 米口令。
    inputs.extend((index, spotter.create_stream(), None) for index in indexes)
    block = INPUT_RATE * 2 * channels // 20
    pending = b""
    mute_until = 0.0
    was_muted = False
    with audio_process(microphone_command(source, channels),
                       stdout=subprocess.PIPE) as process:
        fd = process.stdout.fileno()
        if stopping is None:
            if array:
                print("阵列唤醒：ch0、ch3 独立识别。", flush=True)
            print(f"待唤醒：喊{WAKE_PROMPT}。按 Ctrl+C 退出。", flush=True)
        while stopping is None or not stopping.is_set():
            ready, _, _ = select.select([fd], [], [], 5 if stopping is None else 0.15)
            if not ready:
                if stopping is None:
                    raise RuntimeError("麦克风没有输出音频，请用 --list-devices 检查音源。")
                continue
            audio = os.read(fd, block)
            if not audio:
                raise RuntimeError("麦克风采集已停止。")
            pcm, pending = split_pcm_frames(pending + audio, channels)
            if not pcm:
                continue
            if stopping is None:
                now = time.monotonic()
                if TOUR_SPEAKING_LOCK.exists() or TOUR_QA_ACTIVE_FLAG.exists():
                    mute_until = now + TOUR_SPEAKING_ECHO_TAIL_SEC
                    if not was_muted:
                        was_muted = True
                        inputs = [(index, spotter.create_stream(), enhancer)
                                  for index, _, enhancer in inputs]
                    continue
                if now < mute_until:
                    continue
                if was_muted:
                    was_muted = False
                    inputs = [(index, spotter.create_stream(), enhancer)
                              for index, _, enhancer in inputs]
            frames = np.frombuffer(pcm, dtype="<i2").reshape(-1, channels)
            for index, stream, enhancer in inputs:
                if enhancer is not None:
                    samples = enhancer.process(frames[:, index])
                else:
                    samples = amplified_samples(frames[:, index].tobytes(), KEYWORD_GAIN) / 32768.0
                if not samples.size:
                    continue
                stream.accept_waveform(INPUT_RATE, samples)
                while spotter.is_ready(stream):
                    spotter.decode_stream(stream)
                    result = spotter.get_result(stream)
                    if is_wake_match(result):
                        return result
    return None


def audio_channels(device):
    """读取 pactl 里某设备的声道数，读不到按 1 处理。

    先查 sources 再查 sinks：回声消除/重映射生成的虚拟源名字里
    不含 "input"，不能靠名字猜类型。
    """
    for kind in ("sources", "sinks"):
        try:
            output = subprocess.check_output(["pactl", "list", "short", kind], text=True)
        except subprocess.CalledProcessError:
            continue
        for line in output.splitlines():
            fields = line.split("\t")
            if len(fields) > 3 and fields[1] == device:
                match = re.search(r"(\d+)ch", fields[3])
                if match:
                    return int(match.group(1))
    return 1


def load_module(*args):
    """加载 pulse 模块，失败返回 None 而不是抛异常。"""
    try:
        result = subprocess.check_output(["pactl", "load-module", *args], text=True).strip()
    except subprocess.CalledProcessError as error:
        detail = (error.output or "").strip()
        print(f"（音频模块 {args[0]} 加载失败：{detail}）", flush=True)
        return None
    return result if result.isdigit() else None


def ensure_mic_volume(source):
    """把麦克风输入音量拉到 153%。

    T800 出厂默认只有 33%（-28.6 dB），等于把采集信号压低约 27 倍，
    表现出来就是"必须贴着机器人说话才能唤醒"。

    实测 ch3 说话峰值：100% 约 4545；153% 仍有余量、不失真；
    250% 会顶到 32015~32767 满量程并出现削顶破音（人耳可闻），
    所以 153% 是"够响且干净"的上限。PulseAudio 重启会回落到 33%，
    因此每次启动都要重设。
    """
    try:
        subprocess.run(["pactl", "set-source-volume", source, "153%"],
                       check=False, capture_output=True)
        output = subprocess.check_output(["pactl", "get-source-volume", source],
                                         text=True, stderr=subprocess.DEVNULL)
    except (subprocess.CalledProcessError, FileNotFoundError):
        return
    match = re.search(r"(\d+)%", output)
    if match:
        print(f"麦克风音量 {match.group(1)}%（{source}）", flush=True)
        if int(match.group(1)) < 120:
            print("警告：麦克风音量偏低，远距离说话可能唤不醒。"
                  "手动执行 pactl set-source-volume 后可提升。", flush=True)


def _cleanup_stale_pulse_modules():
    """清理之前异常退出残留的 t800_<已死PID>_* 虚拟回声消除模块，防止多次启停堆积。"""
    try:
        output = subprocess.check_output(["pactl", "list", "short", "modules"], text=True, stderr=subprocess.DEVNULL)
    except (subprocess.CalledProcessError, FileNotFoundError):
        return
    stale_ids = []
    for line in output.splitlines():
        parts = line.split("\t")
        if len(parts) < 3:
            continue
        mod_id, _, args = parts[0], parts[1], parts[2]
        match = re.search(r"t800_(\d+)_", args)
        if not match:
            continue
        pid = int(match.group(1))
        if pid == os.getpid():
            continue
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            stale_ids.append(mod_id)
        except PermissionError:
            pass
    for mod_id in reversed(stale_ids):
        subprocess.run(["pactl", "unload-module", mod_id], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if stale_ids:
        print(f"已清理 {len(stale_ids)} 个残留的音频回声消除模块。", flush=True)


@contextmanager
def echo_cancel_devices(source, sink, *, barge_aec="webrtc"):
    """为对话和播报打断准备单声道回声消除源。"""
    _cleanup_stale_pulse_modules()
    source = source or subprocess.check_output(["pactl", "get-default-source"], text=True).strip()
    sink = sink or subprocess.check_output(["pactl", "get-default-sink"], text=True).strip()
    ensure_mic_volume(source)
    mic = f"t800_{os.getpid()}_mic"
    speaker = f"t800_{os.getpid()}_speaker"
    loaded = []
    try:
        master = source
        channels = audio_channels(source)
        if channels > 1:
            mono = f"t800_{os.getpid()}_mono"
            mapping = ()
            if is_aiui_array(source, channels):
                mapping = (f"master_channel_map={AEC_MASTER_CHANNEL}", "channel_map=mono", "remix=no")
            module = load_module("module-remap-source", f"master={source}",
                                 f"source_name={mono}", "channels=1", *mapping)
            if module:
                loaded.append(module)
                master = mono
                if mapping:
                    subprocess.run(["pactl", "set-source-volume", mono, "75%"], check=True)
        if barge_aec is None:
            # --no-barge-in 模式下播报期间麦克风已停传，无需在 USB 声卡上挂载 16kHz module-echo-cancel 虚拟流
            print(f"播报直出硬件声卡（未挂载回声消除虚拟流）：{master} / {sink}", flush=True)
            yield source, master, sink, None
            return
        module = load_module("module-echo-cancel", "aec_method=webrtc", "rate=16000",
                             f"source_master={master}", f"sink_master={sink}",
                             f"source_name={mic}", f"sink_name={speaker}",
                             "aec_args=analog_gain_control=0")
        if module:
            loaded.append(module)
            print(f"回声消除已启用：{mic} / {speaker}", flush=True)
            barge_mic = mic if barge_aec is not None else None
            if barge_aec == "speex":
                speex_mic = f"t800_{os.getpid()}_barge"
                speex_speaker = f"t800_{os.getpid()}_barge_speaker"
                # 让同一段播放样本经过两个虚拟输出，为两条麦克风链路供参考。
                speex = load_module(
                    "module-echo-cancel", "aec_method=speex", "rate=16000", "channels=1",
                    f"source_master={master}", f"sink_master={speaker}",
                    f"source_name={speex_mic}", f"sink_name={speex_speaker}",
                    # SpeexDSP 需要启用 denoise 才会应用包含残余回声的频域增益。
                    'aec_args="frame_size_ms=10 filter_size_ms=200 agc=0 denoise=1 dereverb=0 '
                    'echo_suppress=1 echo_suppress_attenuation=-35 echo_suppress_attenuation_active=-8"',
                )
                if speex:
                    loaded.append(speex)
                    barge_mic, speaker = speex_mic, speex_speaker
                    print("播报打断使用 SpeexDSP 回声消除与残余回声抑制。", flush=True)
                else:
                    print("SpeexDSP 不可用，播报打断使用 WebRTC。", flush=True)
            playback_sink = sink if barge_aec is None else speaker
            yield source, mic, playback_sink, barge_mic
            return
        print("回声消除不可用。", flush=True)
        yield source, source, sink, None
    finally:
        for module in reversed(loaded):
            subprocess.run(["pactl", "unload-module", module], check=False)


@contextmanager
def cloud_session(url, model, key, *, enable_zenative=False, enable_web_search=False):
    import socket as socket_mod
    import websocket

    try:
        t0 = time.monotonic()
        sockopt = [
            (socket_mod.SOL_SOCKET, socket_mod.SO_KEEPALIVE, 1),
            (socket_mod.IPPROTO_TCP, socket_mod.TCP_NODELAY, 1),
        ]
        socket = websocket.create_connection(
            url,
            header=[f"Authorization: Bearer {key}"],
            timeout=12,
            sockopt=sockopt,
        )
        connected_at = time.monotonic()
        print(f"[CLOUD] connected in {connected_at - t0:.3f}s monotonic={connected_at:.3f}", flush=True)
        try:
            configure(socket, model, enable_zenative=enable_zenative, enable_web_search=enable_web_search)
            yield socket
        finally:
            print(f"[CLOUD] closing age_sec={time.monotonic()-connected_at:.3f}", flush=True)
            socket.close(timeout=1)
    except (RuntimeError, websocket.WebSocketException) as error:
        raise RuntimeError(str(error).replace(key, "[redacted]")) from None


def report_dialogue_noise(profile):
    if profile is None:
        print("当前麦克风没有匹配的底噪档案，使用基础收音。", flush=True)
        return

    from rnnoise_audio import load_rnnoise
    neural = "和 RNNoise" if load_rnnoise() is not None else ""
    print(f"实时降噪已启用，复用已采集的底噪档案{neural}。", flush=True)


def wake_dialogue(model_dir, url, model, key, source, sink, record_dir, allow_cloud=True, *,
                  barge_aec="webrtc", interrupt_prompt=INTERRUPT_PROMPT, zenative_agent=None,
                  enable_recording=False):
    print("正在加载本地唤醒词模型…", flush=True)
    wake_spotter = create_keyword_spotter(model_dir)
    with ExitStack() as devices:
        source, mic, speaker, barge_mic = devices.enter_context(echo_cancel_devices(source, sink, barge_aec=barge_aec))
        wake_profiles, mic_profile = load_tour_noise_profiles(tour_noise_profile_path(_ACTIVE_CONFIG_PATH), source, mic, wake=True)
        report_dialogue_noise(mic_profile)
        if enable_recording:
            devices.enter_context(diagnostic_recording(mic, record_dir, profile=mic_profile))
            if barge_mic is not None and barge_mic != mic:
                devices.enter_context(diagnostic_recording(barge_mic, record_dir / "barge-in", raw=True))
        else:
            print("后台联调录音已关闭（减少 CPU 与 USB 带宽占用，需要留存录音可加 --enable-recording）。", flush=True)
        watcher = None
        if barge_mic is not None:
            barge_spotter = create_keyword_spotter(model_dir, threshold=BARGE_KEYWORD_THRESHOLD)
            barge_profiles = {0: mic_profile} if barge_mic == mic and mic_profile is not None else None
            watcher = (barge_spotter, barge_mic, barge_profiles)
        while True:
            keyword = wait_for_keyword(wake_spotter, source, profiles=wake_profiles)
            if not is_wake_match(keyword):
                continue
            print(f"已唤醒「{keyword}」。", flush=True)
            if zenative_agent is not None:
                # 每次重新唤醒都开启新会话，避免不同观众的上下文串在一起。
                zenative_agent.reset_conversation()
            say_hello(speaker, watcher)

            if not allow_cloud:
                print("（--no-cloud）唤醒链路正常，未连接百炼。", flush=True)
                continue

            # 一次唤醒内可以连续提问：单轮出错只丢这一轮，连接断了才重连，
            # 重连多次仍失败才回到待唤醒。原来任何一次异常都直接退到待唤醒，
            # 用户看到的就是"问了一句、机器人不说话、还卡在那儿"。
            reconnects = 0
            repeat_pending = False
            while True:
                try:
                    print("正在连接百炼…", flush=True)
                    session_ctx = cloud_session(
                        url, model, key,
                        enable_zenative=(zenative_agent is not None),
                        enable_web_search=(zenative_agent is None),
                    )
                    with session_ctx as socket:
                        reconnects = 0
                        if repeat_pending:
                            if zenative_agent is not None:
                                zenative_agent.reset_conversation()
                            say_repeat_request(speaker)
                            repeat_pending = False
                        barge_hint = f"播报时喊{WAKE_PROMPT}可打断。" if watcher else ""
                        print(f"可以连续提问。{barge_hint}"
                              "保持连续对话，直到手动结束。", flush=True)
                        idle_deadline = None
                        turn_failures = 0
                        back_to_standby = False
                        while True:
                            # 用回声消除后的 mic 上云：原始麦克风会把喇叭里的
                            # 播报声一起送上去，容易被误判成用户在说话。
                            try:
                                listen_kwargs = dict(
                                    idle_deadline=idle_deadline,
                                    watcher=watcher,
                                    profile=mic_profile,
                                    prompt=interrupt_prompt,
                                    dashscope_key=key,
                                    persistent=True,
                                )
                                if zenative_agent is not None:
                                    listen_kwargs["zenative_agent"] = zenative_agent
                                speech_finished_at = listen_and_reply(
                                    socket, mic, speaker, **listen_kwargs)
                            except (OSError, RuntimeError) as error:
                                repeat_pending = True
                                print(f"本轮失败：{error}；丢弃本轮及旧会话，恢复后请重说。", flush=True)
                                raise
                            turn_failures = 0
                            if speech_finished_at is not None:
                                print(f"[TURN_DONE] elapsed_sec={time.monotonic()-speech_finished_at:.3f}", flush=True)
                            # No silence timeout returns the session to wake-word mode.
                            idle_deadline = None
                except (OSError, RuntimeError) as error:
                    reconnects += 1
                    print(f"[CLOUD_RECONNECT] count={reconnects} reason={type(error).__name__}: {error}", flush=True)
                    print(f"{error} 正在重新连接百炼…", flush=True)
                    time.sleep(min(8.0, 2.0 ** min(reconnects - 1, 3)))


def direct_qa_dialogue(url, model, key, source, sink, record_dir, *,
                       barge_aec=None, interrupt_prompt="", zenative_agent=None,
                       enable_recording=False):
    """免唤醒持续问答模式（用于导览点位讲解后的现场问答，直到收到 SIGINT/SIGTERM 结束）。"""
    with ExitStack() as devices:
        source, mic, speaker, _ = devices.enter_context(echo_cancel_devices(source, sink, barge_aec=barge_aec))
        _, mic_profile = load_tour_noise_profiles(tour_noise_profile_path(_ACTIVE_CONFIG_PATH), source, mic)
        report_dialogue_noise(mic_profile)
        if enable_recording:
            devices.enter_context(diagnostic_recording(mic, record_dir, profile=mic_profile))
        else:
            print("免唤醒问答：后台联调录音已关闭。", flush=True)
        print("免唤醒持续问答已就绪，请直接提问。", flush=True)
        if zenative_agent is not None:
            zenative_agent.reset_conversation()
        capture = devices.enter_context(WarmMicrophone(mic, mic_profile))
        invitation_pending = bool(os.environ.get("T800_QA_START_PROMPT"))
        repeat_pending = False
        reconnects = 0
        while True:
            try:
                print("正在连接百炼…", flush=True)
                session_ctx = cloud_session(
                    url, model, key,
                    enable_zenative=(zenative_agent is not None),
                    enable_web_search=(zenative_agent is None),
                )
                with session_ctx as socket:
                    send(socket, "input_audio_buffer.clear")
                    wait_for(socket, "input_audio_buffer.cleared")
                    first_qa_turn = True
                    reconnects = 0
                    if repeat_pending:
                        if zenative_agent is not None:
                            zenative_agent.reset_conversation()
                        say_repeat_request(speaker)
                        repeat_pending = False
                        invitation_pending = False
                    if invitation_pending:
                        _ensure_scripts_on_path()
                        from tour_guide_gestures import VoiceSpeaker
                        VoiceSpeaker(voice=VOICE_NAME, enabled=True).speak(os.environ["T800_QA_START_PROMPT"])
                        invitation_pending = False
                    capture.begin()
                    print("免唤醒问答已连接，可以持续提问。", flush=True)
                    turn_failures = 0
                    while True:
                        try:
                            listen_kwargs = dict(
                                idle_deadline=None,
                                persistent=True,
                                watcher=None,
                                profile=mic_profile,
                                prompt=interrupt_prompt,
                                dashscope_key=key,
                                audio_buffer_prepared=first_qa_turn,
                                capture=capture,
                            )
                            if zenative_agent is not None:
                                listen_kwargs["zenative_agent"] = zenative_agent
                            first_qa_turn = False
                            speech_finished_at = listen_and_reply(socket, mic, speaker, **listen_kwargs)
                        except (OSError, RuntimeError) as error:
                            capture.mute()
                            repeat_pending = True
                            print(f"本轮失败：{error}；丢弃本轮及旧会话，恢复后请重说。", flush=True)
                            raise
                        turn_failures = 0
                        if speech_finished_at is None:
                            # 长静默后主动刷新连接，保持随时可问
                            capture.mute()
                            break
                        print(f"[TURN_DONE] elapsed_sec={time.monotonic()-speech_finished_at:.3f}", flush=True)
            except (OSError, RuntimeError) as error:
                capture.mute()
                reconnects += 1
                print(f"[CLOUD_RECONNECT] count={reconnects} reason={type(error).__name__}: {error}", flush=True)
                print(f"{error} 正在重新连接百炼…", flush=True)
                time.sleep(min(8.0, 2.0 ** min(reconnects - 1, 3)))


def main():
    def _handle_sigterm(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, _handle_sigterm)

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=None,
                        help="控制台语音配置文件路径（默认读取 T800_VOICE_CONFIG_PATH 或 embuddy_ws/data/web_console/voice_config.json）")
    parser.add_argument("--workspace-id", default=os.getenv("DASHSCOPE_WORKSPACE_ID"),
                        help="百炼业务空间 ID（北京地域）")
    parser.add_argument("--shared-endpoint", action="store_true", help="使用已联调的百炼北京共享接口")
    parser.add_argument("--wake-model-dir", type=Path, help=f"使用本地{ROBOT_NAME}唤醒，指定关键词识别模型目录")
    parser.add_argument("--record-dir", type=Path, default=Path.home() / "voice-recordings",
                        help="联调 WAV 的保存目录（默认 ~/voice-recordings）")
    parser.add_argument("--barge-aec", choices=("webrtc", "speex"), default="webrtc",
                        help="播报中识别打断口令的回声消除方案（默认 webrtc）")
    parser.add_argument("--no-barge-in", action="store_true", help="关闭播报中的语音打断")
    parser.add_argument("--no-interrupt-prompt", action="store_true",
                        help=f"被打断后不补那句提示语（默认回一句「{INTERRUPT_PROMPT}」）")
    parser.add_argument("--key-fd", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--source", help="pactl 显示的麦克风名称")
    parser.add_argument("--sink", help="pactl 显示的扬声器名称")
    audio_modes = parser.add_mutually_exclusive_group()
    audio_modes.add_argument("--list-devices", action="store_true", help="列出麦克风和扬声器")
    audio_modes.add_argument("--check-audio", action="store_true", help="本地录音并回放一次")
    audio_modes.add_argument("--hello-only", action="store_true", help="只播放启动提示‘你好’")
    audio_modes.add_argument("--calibrate-noise", action="store_true", help="采集一次环境底噪，供后续导览问答和语音对话复用")
    parser.add_argument("--no-cloud", action="store_true", help="只测唤醒链路，不连接百炼")
    parser.add_argument("--no-zenative", action="store_true", help="禁用 Zenative Agent 分流，仅使用百炼")
    parser.add_argument("--direct-qa", action="store_true", help="免唤醒持续问答模式（用于导览点位现场问答）")
    parser.add_argument("--enable-recording", action="store_true", help="开启后台联调录音与降噪保存（默认关闭以降低 CPU/USB 占用）")
    args = parser.parse_args()

    barge_aec = None if args.no_barge_in else args.barge_aec
    if args.calibrate_noise:
        try:
            calibrate_tour_noise(tour_noise_profile_path(args.config), args.source, args.sink, barge_aec=barge_aec)
        except KeyboardInterrupt:
            raise SystemExit(130) from None
        return

    voice_cfg = None
    try:
        voice_cfg = apply_runtime_config(args.config)
    except Exception as exc:
        print(f"（读取控制台语音配置失败，使用脚本内置默认：{exc}）", file=sys.stderr, flush=True)

    # 提示语固定用内置的「你好」录音（HELLO_PCM），改文案需要另外提供音频。
    interrupt_prompt = "" if args.no_interrupt_prompt else INTERRUPT_PROMPT

    if args.list_devices:
        for label, kind in (("麦克风 sources", "sources"), ("扬声器 sinks", "sinks")):
            print(label, flush=True)
            subprocess.run(["pactl", "list", "short", kind], check=True)
        return

    if args.hello_only or not (args.check_audio or args.wake_model_dir or args.no_cloud or args.direct_qa):
        print("脚本已启动，正在播放‘你好’。", flush=True)
        say_hello(args.sink)
    if args.hello_only:
        return

    if args.no_cloud:
        if not args.wake_model_dir:
            parser.error("--no-cloud 需要同时指定 --wake-model-dir")
        with single_voice_instance():
            wake_dialogue(args.wake_model_dir, None, None, None,
                          args.source, args.sink, args.record_dir, allow_cloud=False,
                          barge_aec=barge_aec, interrupt_prompt=interrupt_prompt)
        return

    # 免手动模式（唤醒词驱动或免唤醒问答）全程靠语音, 不需要键盘;
    # 只有需要按回车的手动测试才要求交互式终端。
    if not sys.stdin.isatty() and not args.wake_model_dir and not args.direct_qa:
        parser.error("请在 T800 交互式终端运行。SSH 可用 ssh -t 分配终端。")

    if args.check_audio:
        input("按回车开始设备测试。")
        audio = record(args.source)
        if len(audio) < MIN_AUDIO_BYTES:
            raise RuntimeError("录音过短，请说完一句再按回车。")
        print("正在播放刚才的录音。", flush=True)
        with player(args.sink, INPUT_RATE) as output:
            write_audio(output, audio)
        return

    if args.shared_endpoint:
        model = str((voice_cfg or {}).get("dashscope_model") or SHARED_MODEL).strip() or SHARED_MODEL
        ws_base = str((voice_cfg or {}).get("dashscope_ws_url") or DASHSCOPE_WS_URL).strip() or DASHSCOPE_WS_URL
        if "model=" in ws_base:
            url = ws_base
        else:
            sep = "&" if "?" in ws_base else "?"
            url = f"{ws_base}{sep}model={model}"
    else:
        workspace_id = (args.workspace_id or input("百炼业务空间 ID（北京地域）：")).strip()
        if not re.fullmatch(r"[a-zA-Z0-9-]+", workspace_id):
            parser.error("请用 --workspace-id 填写北京地域百炼业务空间 ID。")
        host, model = f"{workspace_id}.cn-beijing.maas.aliyuncs.com", MODEL
        url = f"wss://{host}/api-ws/v1/realtime?model={model}"

    if args.key_fd is not None:
        with os.fdopen(args.key_fd, encoding="ascii") as secret:
            key = secret.readline().strip()
    else:
        cfg_key = str((voice_cfg or {}).get("dashscope_api_key") or "").strip()
        key = (cfg_key or os.getenv("DASHSCOPE_API_KEY") or "").strip()
        if not key:
            key = getpass.getpass("百炼测试 API Key（输入不显示） ").strip()
    if not key or "\r" in key or "\n" in key:
        parser.error("请提供有效的百炼 API Key（可在网页控制台配置或设置 DASHSCOPE_API_KEY）。")

    zenative_agent = None
    env_zen_flag = os.getenv("ZENATIVE_ENABLED", "").strip().lower()
    zenative_allowed = (
        (not args.no_zenative)
        and (env_zen_flag not in ("0", "false", "no", "off"))
        and bool((voice_cfg or {}).get("zenative_enabled", True))
    )
    if zenative_allowed:
        from zenative_agent import ZenativeAgent
        zen_env = dict(os.environ)
        if voice_cfg:
            for cfg_key, env_key in (
                ("zenative_api_host", "ZENATIVE_API_HOST"),
                ("zenative_client_id", "ZENATIVE_CLIENT_ID"),
                ("zenative_client_secret", "ZENATIVE_CLIENT_SECRET"),
                ("zenative_agent_id", "ZENATIVE_AGENT_ID"),
                ("zenative_channel_id", "ZENATIVE_CHANNEL_ID"),
                ("zenative_end_user_id", "ZENATIVE_END_USER_ID"),
            ):
                val = str(voice_cfg.get(cfg_key) or "").strip()
                if val:
                    zen_env[env_key] = val
        zenative_agent = ZenativeAgent.from_env_optional(zen_env)
        if zenative_agent is not None:
            print("Zenative Agent 已启用（专业问题自动分流）。", flush=True)
        else:
            missing = ", ".join(ZenativeAgent.missing_env(zen_env))
            print(f"（未配置 Zenative 环境变量：{missing}；仅使用百炼模式）", flush=True)
    else:
        print("（微信 Agent / Zenative 分流已关闭，已启用百炼联网搜索模式）", flush=True)

    with single_voice_instance():
        Thread(target=prepare_turn_ack_audio, args=(key,), daemon=True).start()
        if args.direct_qa:
            direct_qa_dialogue(url, model, key, args.source, args.sink, args.record_dir,
                               barge_aec=None, interrupt_prompt="", zenative_agent=zenative_agent,
                               enable_recording=args.enable_recording)
            return

        if args.wake_model_dir:
            wake_dialogue(args.wake_model_dir, url, model, key, args.source, args.sink, args.record_dir,
                          barge_aec=barge_aec, interrupt_prompt=interrupt_prompt,
                          zenative_agent=zenative_agent, enable_recording=args.enable_recording)
            return

        while True:
            try:
                with cloud_session(
                    url, model, key,
                    enable_zenative=(zenative_agent is not None),
                    enable_web_search=(zenative_agent is None),
                ) as socket:
                    print(f"已连接 {model}。录音将发送至阿里云百炼。Ctrl+C 退出。", flush=True)
                    while True:
                        input("按 Enter 开始说话 > ")
                        listen_and_reply(socket, args.source, args.sink, prompt=interrupt_prompt,
                                         zenative_agent=zenative_agent, dashscope_key=key)
            except (OSError, RuntimeError) as error:
                print(f"{error} 正在重新连接。", flush=True)


# 预生成的启动提示，16 kHz、单声道、16 bit PCM。随脚本传输即可。
HELLO_PCM = (
    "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"
    "nzkjbU3KxZdTUialKeZuzKv/5hjtCg8Y6fhK/5THiXbGRU8XT5jnphEgz+AltkP9Uk3nc5SObCCiHCN6SZUiaA+0ovzyMCvKu+qX"
    "nGGuckG/hFwMyGibKfW0pi++eDz6fsKjai8uu4+qmGFAlkq5XLmGxw7N8EKNTC0Rf/Nu9Vvt7xSP/yD1Emsc5IjumrVD1srRF0O2"
    "6HON2JfTnuVMuPS0RPKmdMC2tnYBXYO2Bg8M2Go7xqPET0ZFTz33RW9rqya2ZnWUjuoTPpny52KUuwVbE6wTsinrrZTV1ur59fxq"
    "I35XfmHO8x5wZ/XM8L42j+MmflX70n7R7rJt0IYol+RR82uvzXPQs8N70NwkP+ealk27r2fVryinuAuzi7GWMAqYn1pJohGeYtN4"
    "B55FHcErsDj4WS6RURKkU3plFAulaL4ovw892A78EA/hbTGNbGso9mKr9RwBZQNjM1wOax403bEGT6cefJ774Zf3jLigp3NS+/Cp"
    "oXViK+UZlfdgdj3TUbvTW+RZpbtZbnxw88n9xMQqpsN1MqJKVlt2GbswsrmrGbZKDU/c/yT0yeXncSm5zUlqN8ecoLKh14Ok42Pt"
    "MMSaJ92Yfs7d0IgUGyGXMk+dpn2oVGVjMMG6Zc41clrbpYmRylBtnN5a96rb+W8ora+8izw7PA88s80q8girqO3XG9t22M7rHysJ"
    "+J1YZcZ6e3psRpT5TGSleDNcm6Ot1mqpXMnGX8qeor2Vz7pldaTccBthogX7gpXlv/IRrAesgvuUj3jkabmb4pAr2Ahv4jaYjytx"
    "Dj7DRtCP7MlyytwkTKLYZS/kga8okxoPndTWtnRHeuCHIZ8GGY48ygNjwCvl2eJHwY9uJOx5+Z0xwV4w46LYmBxK9oUxv4U05JNT"
    "MzydFTfydv97i59EvTLkTwFbI4plHp8lZ0zrsJmOuvJB6qIXORJcCfkTl6U886isu/1A4OiQK8EfBI51rlU7Sd2M9NRNX5VeztPG"
    "uChuwXl2UDmqTlMu8+vsPOwkO3AHb1AutgxWsvHQC2sB5b2irFgiPhOPxPeYCE7+k9JPuaPkUq+wKdAbr4qZ1hfmGXObdVH8ID+F"
    "1nyIMlF5RvGrl/eB6nhB1pHnrS+tVaKJLI/bcBFliBW4mx1kQygjKg6RlL8EUt42RkZTlN8GS1JclwkuUkxdkaLTVBhImTCQx7mA"
    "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"
)


def stop_demo(signum, frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    for shutdown_signal in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(shutdown_signal, stop_demo)
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\n已退出。")
    except Exception as error:
        print(f"运行失败：{error}", file=sys.stderr)
        sys.exit(1)
