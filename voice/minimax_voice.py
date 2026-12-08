#!/usr/bin/env python3
"""MiniMax CN streaming voice dialogue backend for EngineAI T800.

Reuses t800_voice.py audio capture (RNNoise + AEC + WarmMicrophone), local wake-word
detection, AsyncAudioPlayer (24 kHz PCM with barge-in interrupt), local knowledge lookup,
and optional Zenative Agent routing while running MiniMax streaming LLM + MiniMax WebSocket
TTS (`wss://api.minimaxi.com/ws/v1/t2a_v2`, ~200 ms TTFA).
"""

from __future__ import annotations

import base64
from collections import deque
from contextlib import ExitStack
import io
import json
import os
import queue
import re
import socket as pysocket
import sys
import threading
import time
import urllib.error
import urllib.request
from urllib.parse import urlsplit
import wave

DEFAULT_MINIMAX_HOST = "https://api.minimaxi.com"
DEFAULT_MINIMAX_LLM_MODEL = "MiniMax-M2.7-highspeed"
DEFAULT_MINIMAX_TTS_MODEL = "speech-2.8-turbo"
DEFAULT_MINIMAX_VOICE_ID = "male-qn-qingse"
DASHSCOPE_ASR_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
DASHSCOPE_ASR_MODEL = "qwen3-asr-flash"

OUTPUT_RATE = 24000
INPUT_RATE = 16000
MAX_HISTORY_TURNS = 8


def minimax_ws_tts_url(api_host: str) -> str:
    host = (api_host or DEFAULT_MINIMAX_HOST).strip().rstrip("/")
    parsed = urlsplit(host if "://" in host else f"https://{host}")
    scheme = "ws" if parsed.scheme == "http" else "wss"
    netloc = parsed.netloc or parsed.path.split("/")[0] or "api.minimaxi.com"
    return f"{scheme}://{netloc}/ws/v1/t2a_v2"


def minimax_chat_url(api_host: str) -> str:
    host = (api_host or DEFAULT_MINIMAX_HOST).strip().rstrip("/")
    if not host.startswith(("http://", "https://")):
        host = "https://" + host
    if host.endswith("/v1/chat/completions"):
        return host
    return f"{host}/v1/chat/completions"


def clean_spoken_text(text: str) -> str:
    s = str(text or "")
    s = re.sub(r"<think>.*?</think>", "", s, flags=re.DOTALL)
    s = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", s)
    s = re.sub(r"https?://\S+", "", s)
    s = re.sub(r"[*`_~]+", "", s)
    s = re.sub(r"[#>|]+", " ", s)
    s = re.sub(r"\s+", " ", s).strip()
    return s


class MiniMaxClauseBuffer:
    """Split streaming Chinese/English tokens into low-latency spoken clauses."""

    _STRONG_RE = re.compile(r"(?:[。！？；]|[.!?;](?:\s|$))")
    _SOFT_RE = re.compile(r"(?:[，、]|,(?:\s|$))")

    def __init__(self) -> None:
        self.pending = ""

    def feed(self, text: str, final: bool = False) -> list[str]:
        self.pending += text or ""
        chunks: list[str] = []
        while self.pending:
            cut = None
            for m in self._STRONG_RE.finditer(self.pending):
                if m.end() >= 8:
                    cut = m.end()
                    break
            if cut is None and len(self.pending) >= 22:
                for m in self._SOFT_RE.finditer(self.pending):
                    if m.end() >= 18:
                        cut = m.end()
                        break
            if cut is None and len(self.pending) >= 84:
                space = self.pending.rfind(" ", 0, 84)
                cut = (space + 1) if space >= 24 else 84
            if cut is None:
                break
            piece = clean_spoken_text(self.pending[:cut])
            self.pending = self.pending[cut:]
            if piece:
                chunks.append(piece)
        if final and self.pending.strip():
            piece = clean_spoken_text(self.pending)
            self.pending = ""
            if piece:
                chunks.append(piece)
        return chunks


class MiniMaxWsTts:
    """Preconnected streaming MiniMax WebSocket TTS producing 24 kHz 16-bit mono PCM."""

    def __init__(
        self,
        api_host: str,
        api_key: str,
        model: str = DEFAULT_MINIMAX_TTS_MODEL,
        voice_id: str = DEFAULT_MINIMAX_VOICE_ID,
        on_audio=None,
        errors: queue.Queue | None = None,
    ) -> None:
        self.ws_url = minimax_ws_tts_url(api_host)
        self.api_key = api_key
        self.model = model or DEFAULT_MINIMAX_TTS_MODEL
        self.voice_id = voice_id or DEFAULT_MINIMAX_VOICE_ID
        self.on_audio = on_audio
        self.errors = errors
        self.ws = None
        self.ready_sec: float | None = None
        self.first_audio_at: float | None = None
        self.chunks_sent = 0
        self.audio_bytes = 0
        self.cancel = threading.Event()
        self._cmd_q: queue.Queue = queue.Queue(maxsize=64)
        self._done = threading.Event()
        self._err: Exception | None = None
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _connect(self):
        import websocket

        t0 = time.monotonic()
        ws = websocket.create_connection(
            self.ws_url,
            header=[f"Authorization: Bearer {self.api_key}"],
            timeout=12,
            enable_multithread=True,
        )
        try:
            ws.sock.setsockopt(pysocket.IPPROTO_TCP, pysocket.TCP_NODELAY, 1)
            ws.sock.setsockopt(pysocket.SOL_SOCKET, pysocket.SO_KEEPALIVE, 1)
        except OSError:
            pass
        ev0 = json.loads(ws.recv())
        if ev0.get("event") not in ("connected_success", "task_started"):
            br = ev0.get("base_resp") or {}
            raise RuntimeError(f"MiniMax TTS 握手失败：{br.get('status_msg') or ev0}")
        ws.send(json.dumps({
            "event": "task_start",
            "model": self.model,
            "voice_setting": {
                "voice_id": self.voice_id,
                "speed": 1.0,
                "vol": 1.0,
                "pitch": 0,
            },
            "audio_setting": {
                "sample_rate": OUTPUT_RATE,
                "bitrate": 128000,
                "format": "pcm",
                "channel": 1,
            },
        }, ensure_ascii=False))
        ev1 = json.loads(ws.recv())
        if ev1.get("event") != "task_started":
            br = ev1.get("base_resp") or {}
            raise RuntimeError(f"MiniMax TTS task_start 失败：{br.get('status_msg') or ev1}")
        self.ready_sec = time.monotonic() - t0
        return ws

    def _run(self) -> None:
        from websocket import WebSocketTimeoutException

        try:
            self.ws = self._connect()
            self.ws.settimeout(12)
            while not self.cancel.is_set():
                try:
                    item = self._cmd_q.get(timeout=0.1)
                except queue.Empty:
                    continue
                if item is None:
                    break
                text = str(item).strip()
                if not text:
                    continue
                self.chunks_sent += 1
                self.ws.send(json.dumps({"event": "task_continue", "text": text}, ensure_ascii=False))
                deadline = time.monotonic() + 18.0
                while not self.cancel.is_set() and time.monotonic() < deadline:
                    try:
                        raw = self.ws.recv()
                    except WebSocketTimeoutException:
                        continue
                    if not raw:
                        raise RuntimeError("MiniMax TTS 连接提前断开")
                    ev = json.loads(raw)
                    br = ev.get("base_resp") or {}
                    if br.get("status_code") not in (None, 0):
                        raise RuntimeError(f"MiniMax TTS 错误 {br.get('status_code')}: {br.get('status_msg')}")
                    hex_audio = (ev.get("data") or {}).get("audio") or ""
                    if hex_audio:
                        pcm = bytes.fromhex(hex_audio)
                        if pcm:
                            if self.first_audio_at is None:
                                self.first_audio_at = time.monotonic()
                            self.audio_bytes += len(pcm)
                            if self.on_audio and not self.cancel.is_set():
                                self.on_audio(pcm)
                    if ev.get("is_final") or ev.get("event") in ("task_finished", "task_failed"):
                        if ev.get("event") == "task_failed":
                            raise RuntimeError(f"MiniMax TTS 合成失败：{ev}")
                        break
            if self.ws is not None and not self.cancel.is_set():
                try:
                    self.ws.send(json.dumps({"event": "task_finish"}))
                except Exception:
                    pass
        except Exception as err:
            safe_msg = str(err).replace(self.api_key, "[redacted]") if self.api_key else str(err)
            self._err = RuntimeError(safe_msg)
            if not self.cancel.is_set() and self.errors is not None:
                self.errors.put(self._err)
        finally:
            self._close_ws()
            self._done.set()

    def _close_ws(self) -> None:
        ws = self.ws
        self.ws = None
        if ws is not None:
            try:
                ws.close(timeout=1)
            except Exception:
                pass

    def feed(self, text: str) -> None:
        if self._err is not None:
            raise self._err
        if not self.cancel.is_set() and text and text.strip():
            self._cmd_q.put(text.strip())

    def finish(self, timeout: float = 25.0) -> None:
        if not self.cancel.is_set():
            self._cmd_q.put(None)
        if not self._done.wait(timeout):
            self.close()
            raise RuntimeError("MiniMax TTS 播报完成超时")
        if self._err is not None:
            raise self._err
        if self.chunks_sent > 0 and self.audio_bytes == 0 and not self.cancel.is_set():
            raise RuntimeError("MiniMax TTS 未返回有效音频")

    def close(self) -> None:
        self.cancel.set()
        try:
            self._cmd_q.put_nowait(None)
        except queue.Full:
            pass
        self._close_ws()
        if self._thread.is_alive():
            self._thread.join(timeout=2)


def pcm_to_wav_bytes(pcm_16k: bytes, sample_rate: int = INPUT_RATE) -> bytes:
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(pcm_16k)
    return buf.getvalue()


def transcribe_pcm_dashscope(pcm_16k: bytes, dashscope_key: str, timeout: float = 15.0) -> str:
    """Transcribe 16 kHz mono PCM using DashScope qwen3-asr-flash (fast bilingual ASR)."""
    key = str(dashscope_key or "").strip()
    if not key:
        raise RuntimeError("MiniMax 语音模式需要百炼 API Key 用于语音识别（qwen3-asr-flash），请在控制台配置。")
    wav_b64 = base64.b64encode(pcm_to_wav_bytes(pcm_16k, INPUT_RATE)).decode("ascii")
    payload = {
        "model": DASHSCOPE_ASR_MODEL,
        "messages": [{
            "role": "user",
            "content": [{
                "type": "input_audio",
                "input_audio": {"data": f"data:audio/wav;base64,{wav_b64}", "format": "wav"},
            }],
        }],
    }
    req = urllib.request.Request(
        DASHSCOPE_ASR_URL,
        data=json.dumps(payload).encode("utf-8"),
        headers={"Authorization": f"Bearer {key}", "Content-Type": "application/json"},
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", errors="replace")[:180]
        raise RuntimeError(f"语音识别失败 HTTP {err.code}: {detail}") from None
    except OSError as err:
        raise RuntimeError(f"语音识别网络异常：{err}") from None
    choices = data.get("choices") or []
    if not choices:
        return ""
    return str((choices[0].get("message") or {}).get("content") or "").strip()


def stream_minimax_chat(
    messages: list[dict],
    api_key: str,
    api_host: str = DEFAULT_MINIMAX_HOST,
    model: str = DEFAULT_MINIMAX_LLM_MODEL,
    on_delta=None,
    on_clause=None,
    interrupted: threading.Event | None = None,
    timeout: float = 28.0,
) -> tuple[str, float | None]:
    """Stream a MiniMax CN chat completion, stripping reasoning tokens and emitting clean spoken clauses."""
    url = minimax_chat_url(api_host)
    payload = {
        "model": model or DEFAULT_MINIMAX_LLM_MODEL,
        "messages": messages,
        "stream": True,
        "reasoning_split": True,
        "max_tokens": 1024,
        "temperature": 0.6,
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        headers={"Authorization": f"Bearer {api_key}", "Content-Type": "application/json"},
    )
    t0 = time.monotonic()
    ttft_answer: float | None = None
    in_think = False
    reply_parts: list[str] = []
    clauses = MiniMaxClauseBuffer()

    def _emit(piece: str) -> None:
        nonlocal ttft_answer
        if not piece:
            return
        if ttft_answer is None and piece.strip():
            ttft_answer = time.monotonic() - t0
        reply_parts.append(piece)
        if on_delta is not None:
            on_delta(piece)
        if on_clause is not None:
            for cl in clauses.feed(piece):
                on_clause(cl)

    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            for raw_line in resp:
                if interrupted is not None and interrupted.is_set():
                    break
                line = raw_line.decode("utf-8", errors="replace").strip()
                if not line.startswith("data:"):
                    continue
                data_str = line[5:].strip()
                if data_str == "[DONE]":
                    break
                ev = json.loads(data_str)
                br = ev.get("base_resp") or {}
                if br.get("status_code") not in (None, 0):
                    raise RuntimeError(f"MiniMax 对话错误 {br.get('status_code')}: {br.get('status_msg')}")
                choices = ev.get("choices") or []
                if not choices:
                    continue
                delta = choices[0].get("delta") or {}
                content = delta.get("content") or ""
                if not content:
                    continue
                # Guard against inline <think>...</think> tags if reasoning_split is ignored by a model.
                while content:
                    if in_think:
                        if "</think>" in content:
                            _, content = content.split("</think>", 1)
                            in_think = False
                        else:
                            content = ""
                    else:
                        if "<think>" in content:
                            before, rest = content.split("<think>", 1)
                            if before:
                                _emit(before)
                            in_think = True
                            content = rest
                        else:
                            _emit(content)
                            content = ""
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", errors="replace")[:200]
        raise RuntimeError(f"MiniMax 对话请求失败 HTTP {err.code}: {detail}") from None
    except OSError as err:
        raise RuntimeError(f"MiniMax 对话网络异常：{err}") from None

    if on_clause is not None and not (interrupted is not None and interrupted.is_set()):
        for cl in clauses.feed("", final=True):
            on_clause(cl)
    return clean_spoken_text("".join(reply_parts)), ttft_answer


def record_utterance_vad(
    capture,
    silence_ms: int = 750,
    min_speech_sec: float = 0.35,
    max_utterance_sec: float = 18.0,
    idle_timeout: float | None = None,
) -> tuple[bytes | None, float | None]:
    """Capture one spoken utterance from WarmMicrophone (~100 ms batched chunks) using adaptive RMS VAD."""
    import numpy as np

    capture.begin()
    pre_roll: deque[bytes] = deque(maxlen=4)  # ~400 ms pre-roll at ~100 ms/chunk
    frames: list[bytes] = []
    started = False
    speech_hits = 0
    speech_started_at: float | None = None
    last_voice_at: float | None = None
    noise_floor = 180.0
    wait_started = time.monotonic()
    silence_sec = max(0.35, float(silence_ms) / 1000.0)
    print("正在聆听，请说话。说完停一下即可。", flush=True)

    try:
        while True:
            now = time.monotonic()
            if not started and idle_timeout is not None and now - wait_started >= idle_timeout:
                return None, None
            chunk = capture.read()
            if chunk is None:
                if started and last_voice_at is not None and (now - last_voice_at) >= silence_sec:
                    break
                continue
            arr = np.frombuffer(chunk, dtype="<i2").astype(np.float32)
            if not arr.size:
                continue
            rms = float(np.sqrt(np.mean(arr * arr)))
            threshold = max(460.0, noise_floor * 3.0)

            if not started:
                pre_roll.append(chunk)
                if rms >= threshold:
                    speech_hits += 1
                    if speech_hits >= 2:
                        started = True
                        speech_started_at = now
                        last_voice_at = now
                        frames.extend(pre_roll)
                        pre_roll.clear()
                        print("已检测到讲话。", flush=True)
                else:
                    speech_hits = 0
                    noise_floor = 0.90 * noise_floor + 0.10 * min(rms, 600.0)
            else:
                frames.append(chunk)
                if rms >= max(340.0, noise_floor * 2.2):
                    last_voice_at = now
                if last_voice_at is not None and (now - last_voice_at) >= silence_sec:
                    break
                if speech_started_at is not None and (now - speech_started_at) >= max_utterance_sec:
                    break
    finally:
        capture.mute()

    pcm = b"".join(frames)
    duration = len(pcm) / float(INPUT_RATE * 2)
    if duration < min_speech_sec:
        return None, None
    speech_finished_at = time.monotonic()
    print("上传完成，等待 MiniMax 回复…", flush=True)
    return pcm, speech_finished_at


def _build_minimax_system_prompt(tv, enable_zenative: bool) -> str:
    base = tv.build_instructions(enable_zenative=enable_zenative, enable_web_search=False)
    extra = (
        "\nIMPORTANT FOR MINIMAX VOICE OUTPUT: Reply directly with 1 to 3 concise spoken sentences. "
        "Do NOT output tool names, JSON, Markdown, bullet points, or internal thoughts."
    )
    return base + extra


def _run_minimax_turn(
    tv,
    capture,
    sink,
    voice_cfg: dict,
    history: list[dict],
    *,
    watcher=None,
    prompt: str = "",
    zenative_agent=None,
    dashscope_key: str = "",
    idle_timeout: float | None = None,
) -> float | None:
    mm_key = str(voice_cfg.get("minimax_api_key") or os.environ.get("MINIMAX_API_KEY") or "").strip()
    mm_host = str(voice_cfg.get("minimax_api_host") or DEFAULT_MINIMAX_HOST).strip()
    mm_llm = str(voice_cfg.get("minimax_llm_model") or DEFAULT_MINIMAX_LLM_MODEL).strip()
    mm_tts = str(voice_cfg.get("minimax_tts_model") or DEFAULT_MINIMAX_TTS_MODEL).strip()
    mm_voice = str(voice_cfg.get("minimax_voice_id") or DEFAULT_MINIMAX_VOICE_ID).strip()

    pcm, speech_finished_at = record_utterance_vad(
        capture,
        silence_ms=tv.VAD_SILENCE_MS,
        idle_timeout=idle_timeout,
    )
    if pcm is None or speech_finished_at is None:
        return None

    interrupted = threading.Event()
    errors: queue.Queue = queue.Queue()
    output = None
    first_audio_logged = False
    tts = None
    playback_ended_at = time.monotonic()

    with ExitStack() as playback:
        def ensure_player():
            nonlocal output
            if output is None:
                output = playback.enter_context(
                    tv.AsyncAudioPlayer(sink, OUTPUT_RATE, watcher, interrupted, errors, boost=True)
                )
            return output

        def on_audio(pcm_24k: bytes) -> None:
            nonlocal first_audio_logged
            if interrupted.is_set():
                return
            if not first_audio_logged:
                first_audio_logged = True
                print(
                    f"[TIMING] minimax_first_audio_sec={time.monotonic() - speech_finished_at:.3f}",
                    flush=True,
                )
            ensure_player().push(pcm_24k)

        # Step 1: Preconnect MiniMax WS TTS in parallel with ASR to hide WS handshake latency!
        tts = MiniMaxWsTts(mm_host, mm_key, mm_tts, mm_voice, on_audio=on_audio, errors=errors)
        try:
            # Optional quick received ack sound if cached
            ack_pcm, phrase = tv.next_turn_prompt("received")
            if ack_pcm:
                ensure_player().push(ack_pcm)
                print(f"[TURN_PROMPT] received: {phrase}", flush=True)

            # Step 2: Fast bilingual ASR
            t_asr = time.monotonic()
            transcript = transcribe_pcm_dashscope(pcm, dashscope_key)
            if not transcript:
                print("（未识别到有效语音内容，请再说一次）", flush=True)
                tts.close()
                return None
            print(f"用户：{transcript}", flush=True)
            print(f"[TIMING] asr_sec={time.monotonic() - t_asr:.3f}", flush=True)

            if interrupted.is_set():
                tts.close()
                return time.monotonic()

            # Step 3: Check local exhibition knowledge first, then optional Zenative advisor
            local_hit = tv.local_knowledge_output(transcript)
            context_note = ""
            if local_hit:
                context_note = local_hit
            elif zenative_agent is not None:
                print(f"分流至 Zenative：{transcript}", flush=True)
                zen_out = tv.run_zenative_tool(
                    zenative_agent,
                    transcript,
                    interrupted=interrupted,
                    user_text=transcript,
                )
                if interrupted.is_set() or zen_out is None:
                    interrupted.set()
                    tts.close()
                    return time.monotonic()
                context_note = zen_out

            # Step 4: Build MiniMax messages & stream reply into preconnected MiniMax WS TTS
            sys_prompt = _build_minimax_system_prompt(tv, enable_zenative=(zenative_agent is not None))
            messages = [{"role": "system", "content": sys_prompt}]
            messages.extend(history[-(MAX_HISTORY_TURNS * 2):])
            user_content = transcript if not context_note else f"{transcript}\n\n[Reference facts]\n{context_note}"
            messages.append({"role": "user", "content": user_content})

            text_started = False

            def on_delta(piece: str) -> None:
                nonlocal text_started
                print(("回复：" if not text_started else "") + piece, end="", flush=True)
                text_started = True

            def on_clause(clause: str) -> None:
                if not interrupted.is_set():
                    ensure_player()
                    tts.feed(clause)

            reply, ttft = stream_minimax_chat(
                messages,
                api_key=mm_key,
                api_host=mm_host,
                model=mm_llm,
                on_delta=on_delta,
                on_clause=on_clause,
                interrupted=interrupted,
            )
            if text_started:
                print(flush=True)
            if ttft is not None:
                print(f"[TIMING] minimax_llm_ttft_sec={ttft:.3f}", flush=True)

            if not interrupted.is_set():
                if not reply:
                    raise RuntimeError("MiniMax 本轮未返回有效回复文本")
                tts.finish(timeout=25.0)
                history.append({"role": "user", "content": transcript})
                history.append({"role": "assistant", "content": reply})
                if len(history) > MAX_HISTORY_TURNS * 2:
                    del history[: len(history) - MAX_HISTORY_TURNS * 2]
        finally:
            if tts is not None:
                tts.close()
        playback_ended_at = time.monotonic()

    if not errors.empty():
        err = errors.get_nowait()
        raise err if isinstance(err, (OSError, RuntimeError)) else RuntimeError(str(err))

    if interrupted.is_set():
        time.sleep(max(0.0, playback_ended_at + tv.ECHO_TAIL_SECONDS - time.monotonic()))
        tv.say_interrupt_prompt(sink, prompt)
        return time.monotonic()

    time.sleep(max(0.0, playback_ended_at + tv.ECHO_TAIL_SECONDS - time.monotonic()))
    return speech_finished_at


def _probe_minimax_startup(voice_cfg: dict) -> None:
    mm_host = str(voice_cfg.get("minimax_api_host") or DEFAULT_MINIMAX_HOST).strip()
    mm_llm = str(voice_cfg.get("minimax_llm_model") or DEFAULT_MINIMAX_LLM_MODEL).strip()
    mm_tts = str(voice_cfg.get("minimax_tts_model") or DEFAULT_MINIMAX_TTS_MODEL).strip()
    mm_lang = str(voice_cfg.get("primary_language") or os.environ.get("T800_PRIMARY_LANGUAGE") or "en").strip().lower()
    mm_key = str(voice_cfg.get("minimax_api_key") or os.environ.get("MINIMAX_API_KEY") or "").strip()
    if not mm_key:
        raise RuntimeError("未配置 MiniMax API Key（请在控制台设置 MINIMAX_API_KEY）。")
    parsed = urlsplit(mm_host if "://" in mm_host else f"https://{mm_host}")
    host = parsed.hostname or "api.minimaxi.com"
    port = parsed.port or (80 if parsed.scheme == "http" else 443)
    t0 = time.monotonic()
    sock = pysocket.create_connection((host, port), timeout=8)
    sock.close()
    print(f"[CLOUD] connected in {time.monotonic() - t0:.3f}s", flush=True)
    print(
        f"[SPEECH_BACKEND] minimax_stream llm={mm_llm} tts={mm_tts} lang={mm_lang} vad_silence_ms={os.environ.get('T800_VAD_SILENCE_MS', '750')}",
        flush=True,
    )


def run_wake_dialogue(
    tv,
    wake_model_dir,
    voice_cfg: dict,
    dashscope_key: str,
    source,
    sink,
    record_dir,
    *,
    barge_aec=None,
    interrupt_prompt: str = "",
    zenative_agent=None,
    enable_recording: bool = False,
) -> None:
    """Wake-word continuous dialogue loop backed by MiniMax streaming LLM + WS TTS."""
    print("正在加载本地唤醒词模型…", flush=True)
    wake_spotter = tv.create_keyword_spotter(wake_model_dir)
    with ExitStack() as devices:
        source, mic, speaker, barge_mic = devices.enter_context(
            tv.echo_cancel_devices(source, sink, barge_aec=barge_aec)
        )
        wake_profiles, mic_profile = tv.load_tour_noise_profiles(
            tv.tour_noise_profile_path(tv._ACTIVE_CONFIG_PATH), source, mic, wake=True
        )
        tv.report_dialogue_noise(mic_profile)
        if enable_recording:
            devices.enter_context(tv.diagnostic_recording(mic, record_dir, profile=mic_profile))
            if barge_mic is not None and barge_mic != mic:
                devices.enter_context(tv.diagnostic_recording(barge_mic, record_dir / "barge-in", raw=True))
        else:
            print("唤醒语音对话（MiniMax）：后台联调录音已关闭。", flush=True)
        watcher = None
        if barge_mic is not None:
            barge_spotter = tv.create_keyword_spotter(wake_model_dir, threshold=tv.BARGE_KEYWORD_THRESHOLD)
            barge_profiles = {0: mic_profile} if barge_mic == mic and mic_profile is not None else None
            watcher = (barge_spotter, barge_mic, barge_profiles)
        capture = devices.enter_context(tv.WarmMicrophone(mic, mic_profile))
        print(
            f"MiniMax 语音对话引擎已就绪（LLM={voice_cfg.get('minimax_llm_model')}, TTS={voice_cfg.get('minimax_tts_model')}）。",
            flush=True,
        )

        while True:
            keyword = tv.wait_for_keyword(wake_spotter, source, profiles=wake_profiles)
            if not tv.is_wake_match(keyword):
                continue
            print(f"已唤醒「{keyword}」。", flush=True)
            if zenative_agent is not None:
                zenative_agent.reset_conversation()
            tv.say_hello(speaker, watcher)

            history: list[dict] = []
            reconnects = 0
            repeat_pending = False
            while True:
                try:
                    print("正在连接 MiniMax…", flush=True)
                    _probe_minimax_startup(voice_cfg)
                    reconnects = 0
                    if repeat_pending:
                        if zenative_agent is not None:
                            zenative_agent.reset_conversation()
                        tv.say_repeat_request(speaker)
                        repeat_pending = False
                    barge_hint = f"播报时喊{tv.WAKE_PROMPT}可打断。" if watcher else ""
                    print(f"可以连续提问。{barge_hint}保持连续对话，直到手动结束。", flush=True)
                    while True:
                        try:
                            speech_finished_at = _run_minimax_turn(
                                tv,
                                capture,
                                speaker,
                                voice_cfg,
                                history,
                                watcher=watcher,
                                prompt=interrupt_prompt,
                                zenative_agent=zenative_agent,
                                dashscope_key=dashscope_key,
                            )
                        except (OSError, RuntimeError) as error:
                            repeat_pending = True
                            print(f"本轮失败：{error}；丢弃本轮，恢复后请重说。", flush=True)
                            raise
                        if speech_finished_at is not None:
                            print(f"[TURN_DONE] elapsed_sec={time.monotonic() - speech_finished_at:.3f}", flush=True)
                except (OSError, RuntimeError) as error:
                    reconnects += 1
                    print(f"[CLOUD_RECONNECT] count={reconnects} reason={type(error).__name__}: {error}", flush=True)
                    print(f"{error} 正在重新连接 MiniMax…", flush=True)
                    time.sleep(min(8.0, 2.0 ** min(reconnects - 1, 3)))


def run_direct_qa_dialogue(
    tv,
    voice_cfg: dict,
    dashscope_key: str,
    source,
    sink,
    record_dir,
    *,
    barge_aec=None,
    interrupt_prompt: str = "",
    zenative_agent=None,
    enable_recording: bool = False,
) -> None:
    """Wake-free continuous station Q&A loop backed by MiniMax streaming LLM + WS TTS."""
    with ExitStack() as devices:
        source, mic, speaker, _ = devices.enter_context(
            tv.echo_cancel_devices(source, sink, barge_aec=barge_aec)
        )
        _, mic_profile = tv.load_tour_noise_profiles(
            tv.tour_noise_profile_path(tv._ACTIVE_CONFIG_PATH), source, mic
        )
        tv.report_dialogue_noise(mic_profile)
        if enable_recording:
            devices.enter_context(tv.diagnostic_recording(mic, record_dir, profile=mic_profile))
        else:
            print("免唤醒问答（MiniMax）：后台联调录音已关闭。", flush=True)
        print("免唤醒持续问答（MiniMax）已就绪，请直接提问。", flush=True)
        if zenative_agent is not None:
            zenative_agent.reset_conversation()
        capture = devices.enter_context(tv.WarmMicrophone(mic, mic_profile))
        invitation_pending = bool(os.environ.get("T800_QA_START_PROMPT"))
        history: list[dict] = []
        repeat_pending = False
        reconnects = 0
        while True:
            try:
                print("正在连接 MiniMax…", flush=True)
                _probe_minimax_startup(voice_cfg)
                reconnects = 0
                if repeat_pending:
                    if zenative_agent is not None:
                        zenative_agent.reset_conversation()
                    tv.say_repeat_request(speaker)
                    repeat_pending = False
                    invitation_pending = False
                if invitation_pending:
                    tv._ensure_scripts_on_path()
                    from tour_guide_gestures import VoiceSpeaker

                    VoiceSpeaker(voice=tv.VOICE_NAME, enabled=True).speak(os.environ["T800_QA_START_PROMPT"])
                    invitation_pending = False
                print("免唤醒问答已连接，可以持续提问。", flush=True)
                while True:
                    try:
                        speech_finished_at = _run_minimax_turn(
                            tv,
                            capture,
                            speaker,
                            voice_cfg,
                            history,
                            watcher=None,
                            prompt=interrupt_prompt,
                            zenative_agent=zenative_agent,
                            dashscope_key=dashscope_key,
                        )
                    except (OSError, RuntimeError) as error:
                        capture.mute()
                        repeat_pending = True
                        print(f"本轮失败：{error}；丢弃本轮，恢复后请重说。", flush=True)
                        raise
                    if speech_finished_at is not None:
                        print(f"[TURN_DONE] elapsed_sec={time.monotonic() - speech_finished_at:.3f}", flush=True)
            except (OSError, RuntimeError) as error:
                capture.mute()
                reconnects += 1
                print(f"[CLOUD_RECONNECT] count={reconnects} reason={type(error).__name__}: {error}", flush=True)
                print(f"{error} 正在重新连接 MiniMax…", flush=True)
                time.sleep(min(8.0, 2.0 ** min(reconnects - 1, 3)))
