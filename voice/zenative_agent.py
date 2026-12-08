#!/usr/bin/env python3
"""调用主办方在 Zenative 上发布的 Agent（Agent Invocations API）。只用标准库。

需要的环境变量（都由主办方提供）：
  ZENATIVE_API_HOST        组织专属 API 域名，如 https://xxx.example.com（不带 /api/v1）
  ZENATIVE_CLIENT_ID       带 agent.invoke 权限的 API Client 凭据 ID（cred_...）
  ZENATIVE_CLIENT_SECRET   对应的 clientSecret
  ZENATIVE_AGENT_ID        已发布 Agent 的 ID
  ZENATIVE_CHANNEL_ID      绑定在该 Agent 上、处于启用状态的 Web Channel Connection ID
  ZENATIVE_END_USER_ID     已存在且 Active 的 Agent End User ID
                           （2026-11-28 已用本 API Client 创建机器人专用用户：384957952614498304，
                            sourceSystem=t800-robot, externalReference=t800-robot-001）

联调：python3 zenative_agent.py --raw "你好"     # 打印原始 SSE 事件，先确认 delta 字段名
多轮：python3 zenative_agent.py                  # 交互式，自动带 conversationId
"""

import argparse
import base64
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
from uuid import uuid4

TERMINAL_EVENTS = ("run.completed", "run.failed")
REQUIRED_ENV_VARS = (
    "ZENATIVE_API_HOST",
    "ZENATIVE_CLIENT_ID",
    "ZENATIVE_CLIENT_SECRET",
    "ZENATIVE_AGENT_ID",
    "ZENATIVE_CHANNEL_ID",
    "ZENATIVE_END_USER_ID",
)


def strip_markdown(text):
    """去掉 Markdown 语法标记，保留适合语音播报的纯文本。"""
    if not text:
        return ""
    cleaned = text.replace("\r\n", "\n")
    # 代码块与行内代码
    cleaned = re.sub(r"```[\s\S]*?```", lambda m: re.sub(r"^```[^\n]*\n?|\n?```$", "", m.group(0)), cleaned)
    cleaned = re.sub(r"`([^`]*)`", r"\1", cleaned)
    # 图片与链接：![alt](url) / [text](url) -> alt / text
    cleaned = re.sub(r"!\[([^\]]*)\]\([^)]*\)", r"\1", cleaned)
    cleaned = re.sub(r"\[([^\]]+)\]\([^)]*\)", r"\1", cleaned)
    # 标题、引用、无序列表前缀
    cleaned = re.sub(r"(?m)^\s{0,3}#{1,6}\s+", "", cleaned)
    cleaned = re.sub(r"(?m)^\s*>\s?", "", cleaned)
    cleaned = re.sub(r"(?m)^\s*[-*•]\s+", "", cleaned)
    # 分隔线与表格分隔行
    cleaned = re.sub(r"(?m)^\s*[-*_]{3,}\s*$", "", cleaned)
    cleaned = re.sub(r"(?m)^\s*\|?(?:\s*:?-+:?\s*\|)+\s*$", "", cleaned)
    cleaned = cleaned.replace("|", " ")
    # 粗体 / 斜体 / 删除线
    cleaned = re.sub(r"\*\*(.+?)\*\*", r"\1", cleaned)
    cleaned = re.sub(r"__(.+?)__", r"\1", cleaned)
    cleaned = re.sub(r"~~(.+?)~~", r"\1", cleaned)
    cleaned = re.sub(r"(?<!\w)\*([^*\n]+)\*(?!\w)", r"\1", cleaned)
    cleaned = cleaned.replace("**", "").replace("__", "")
    # 压缩多余空行和空格
    lines = [re.sub(r"[ \t]+", " ", line).strip() for line in cleaned.splitlines()]
    return "\n".join(line for line in lines if line).strip()


class ZenativeCancelled(RuntimeError):
    """本地主动取消（如播报被打断）时抛出。"""


class ZenativeError(RuntimeError):
    def __init__(self, status, body):
        self.status = status
        try:
            info = json.loads(body)
        except ValueError:
            info = {}
        self.error_code = info.get("errorCode", "")
        self.correlation_id = info.get("correlationId", "")
        super().__init__(f"HTTP {status} {self.error_code} correlationId={self.correlation_id} "
                         f"{info.get('detail') or info.get('title') or body[:200]}")


class ZenativeAgent:
    def __init__(self, host, client_id, client_secret, agent_id, channel_id, end_user_id,
                 time_zone="Asia/Shanghai"):
        self.host = host.rstrip("/")
        self._basic = base64.b64encode(f"{client_id}:{client_secret}".encode()).decode()
        # 文档要求所有 ID 都是十进制字符串，别转成 int。
        self.ids = {"agentId": str(agent_id), "channelConnectionId": str(channel_id),
                    "agentEndUserId": str(end_user_id)}
        self.time_zone = time_zone
        self.conversation_id = None
        self._token = None
        self._token_expires = 0.0

    @classmethod
    def missing_env(cls, env=None):
        source = os.environ if env is None else env
        return [name for name in REQUIRED_ENV_VARS if not (source.get(name) or "").strip()]

    @classmethod
    def from_env(cls):
        env = os.environ
        return cls(env["ZENATIVE_API_HOST"], env["ZENATIVE_CLIENT_ID"], env["ZENATIVE_CLIENT_SECRET"],
                   env["ZENATIVE_AGENT_ID"], env["ZENATIVE_CHANNEL_ID"], env["ZENATIVE_END_USER_ID"])

    @classmethod
    def from_env_optional(cls, env=None):
        """环境变量齐全时返回实例，缺失时返回 None，方便无配置降级。"""
        source = os.environ if env is None else env
        if cls.missing_env(source):
            return None
        return cls(
            source["ZENATIVE_API_HOST"].strip(),
            source["ZENATIVE_CLIENT_ID"].strip(),
            source["ZENATIVE_CLIENT_SECRET"].strip(),
            source["ZENATIVE_AGENT_ID"].strip(),
            source["ZENATIVE_CHANNEL_ID"].strip(),
            source["ZENATIVE_END_USER_ID"].strip(),
        )

    def reset_conversation(self):
        """清空会话 ID，下次 ask() 自动开启新会话（如重新唤醒时调用）。"""
        self.conversation_id = None

    @staticmethod
    def _sleep_or_cancel(seconds, cancel_event):
        if cancel_event is None:
            time.sleep(seconds)
            return
        if cancel_event.wait(seconds):
            raise ZenativeCancelled("Zenative 查询已取消。")

    def _request(self, method, path, *, body=None, auth=None, accept="application/json", timeout=30):
        data = None if body is None else json.dumps(body, ensure_ascii=False).encode()
        request = urllib.request.Request(self.host + path, data=data, method=method)
        request.add_header("Accept", accept)
        request.add_header("Authorization", auth or f"Bearer {self.token()}")
        if data is not None:
            request.add_header("Content-Type", "application/json")
        try:
            return urllib.request.urlopen(request, timeout=timeout)
        except urllib.error.HTTPError as error:
            raise ZenativeError(error.code, error.read().decode("utf-8", "replace")) from None

    def token(self, force=False):
        # 令牌有效期以返回的 expiresIn 为准（示例是 900 秒），提前 60 秒换新。
        if force or not self._token or time.time() > self._token_expires - 60:
            for attempt in range(3):
                try:
                    with self._request("POST", "/api/v1/api-client-tokens",
                                       auth=f"Basic {self._basic}") as response:
                        info = json.load(response)
                    break
                except (urllib.error.URLError, TimeoutError, ConnectionError):
                    if attempt == 2:
                        raise
                    time.sleep(1 + attempt)
            self._token = info["accessToken"]
            self._token_expires = time.time() + int(info.get("expiresIn", 300))
        return self._token

    def _invoke(self, text, idempotency_key):
        body = {**self.ids, "text": text, "idempotencyKey": idempotency_key,
                "clientTimeZone": self.time_zone}
        if self.conversation_id:
            body["conversationId"] = self.conversation_id
        for attempt in range(3):
            try:
                with self._request("POST", "/api/v1/agent-invocations", body=body) as response:
                    return json.load(response)  # 202 Accepted，只代表已受理
            except ZenativeError as error:
                if error.status == 401 and attempt == 0:
                    self.token(force=True)
                    continue
                if error.status == 429 and attempt < 2:
                    time.sleep(2 * (attempt + 1))
                    continue
                raise
            except (urllib.error.URLError, TimeoutError, ConnectionError):
                # 没收到 202 就超时：用同一个 idempotencyKey、同样字段重发，服务端会 replay 原 run。
                if attempt == 2:
                    raise
                time.sleep(1)

    def _events(self, stream_url, after=None, timeout=60, cancel_event=None):
        path = stream_url + (f"?afterSequenceNumber={after}" if after is not None else "")
        with self._request("GET", path, accept="text/event-stream", timeout=timeout) as response:
            event = {}
            for raw in response:
                if cancel_event is not None and cancel_event.is_set():
                    raise ZenativeCancelled("Zenative 查询已取消。")
                line = raw.decode("utf-8").rstrip("\r\n")
                if not line:
                    if "data" in event:
                        yield event
                    event = {}
                elif line.startswith(":"):
                    continue
                else:
                    field, _, value = line.partition(":")
                    value = value[1:] if value.startswith(" ") else value
                    event[field] = event.get(field, "") + ("\n" if field == "data" and field in event else "") + value

    @staticmethod
    def _delta_text(payload):
        # 实测：正文增量在 payload.delta；"正在检索知识库"等状态块的 delta 为空串，自然被跳过。
        # 正文是 markdown（含 **加粗**），送 TTS 前要去掉标记。
        delta = payload.get("delta")
        return delta if isinstance(delta, str) else ""

    def ask(self, text, on_delta=None, raw=False, timeout=120, cancel_event=None):
        """发一句话，流式回调增量文本，返回完整回复。支持 cancel_event 本地中断读流。"""
        if cancel_event is not None and cancel_event.is_set():
            raise ZenativeCancelled("Zenative 查询已取消。")
        accepted = self._invoke(text, f"t800-{uuid4().hex}")
        self.conversation_id = accepted["conversation"]["id"]
        stream_url = accepted["streamUrl"]  # 相对路径，要拼 host
        last_seq, parts = None, []
        deadline = time.monotonic() + timeout
        failures = 0
        # 实测：服务端发完当前已落库的事件就会关闭连接，需要带 afterSequenceNumber 反复重连，
        # 直到拿到 run.completed / run.failed。
        while time.monotonic() < deadline:
            if cancel_event is not None and cancel_event.is_set():
                raise ZenativeCancelled("Zenative 查询已取消。")
            remaining = max(1.0, deadline - time.monotonic())
            try:
                for event in self._events(stream_url, last_seq, timeout=min(remaining, 15.0),
                                          cancel_event=cancel_event):
                    if cancel_event is not None and cancel_event.is_set():
                        raise ZenativeCancelled("Zenative 查询已取消。")
                    message = json.loads(event["data"])
                    kind = event.get("event") or message.get("type")
                    if raw:
                        print(f"[{kind}] {event['data']}", file=sys.stderr, flush=True)
                    last_seq = message.get("sequenceNumber", last_seq)
                    payload = message.get("payload") or {}
                    if kind == "message.delta":
                        delta = self._delta_text(payload)
                        if delta:
                            parts.append(delta)
                            if on_delta:
                                on_delta(delta)
                    elif kind == "run.failed":
                        error = payload.get("error") or {}
                        raise RuntimeError(f"run.failed {error.get('errorCode')} "
                                           f"{error.get('errorMessage')} retryable={error.get('retryable')}")
                    elif kind == "run.completed":
                        return "".join(parts)
                failures = 0
                self._sleep_or_cancel(0.2, cancel_event)
            except ZenativeCancelled:
                raise
            except (urllib.error.URLError, TimeoutError, ConnectionError):
                # 断线只重连原 stream，不要重新发起调用。
                failures += 1
                if failures > 5:
                    raise
                self._sleep_or_cancel(failures, cancel_event)
            except ZenativeError as error:
                failures += 1
                if error.status == 401 and failures <= 2:
                    self.token(force=True)
                    continue
                raise
        raise RuntimeError(f"{timeout} 秒内没有等到 run 结束，run 结果未知。")


def main():
    parser = argparse.ArgumentParser(description="Zenative Agent 联调")
    parser.add_argument("text", nargs="?", help="只问一句；省略则进入多轮交互")
    parser.add_argument("--raw", action="store_true", help="把原始 SSE 事件打到 stderr")
    args = parser.parse_args()
    agent = ZenativeAgent.from_env()
    agent.token()
    print("Access Token 换取成功。", flush=True)
    questions = [args.text] if args.text else iter(lambda: input("\n你：").strip(), "")
    for question in questions:
        print("Agent：", end="", flush=True)
        agent.ask(question, on_delta=lambda d: print(d, end="", flush=True), raw=args.raw)
        print(f"\n（conversationId={agent.conversation_id}）", flush=True)


if __name__ == "__main__":
    main()
