#!/usr/bin/env python3
"""Shared voice dialogue & API configuration store for T800 web console and voice runtime."""

from __future__ import annotations

import copy
import json
import os
import re
import signal
import stat
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

DEFAULT_ROBOT_NAME = "小科"
DEFAULT_WAKE_WORDS = ["小科"]

DEFAULT_VOICE_PROVIDER = "dashscope"
VALID_VOICE_PROVIDERS = ("dashscope", "minimax")
DEFAULT_PRIMARY_LANGUAGE = "en"
VALID_PRIMARY_LANGUAGES = ("zh", "en")

DEFAULT_DASHSCOPE_WS_URL = "wss://dashscope.aliyuncs.com/api-ws/v1/realtime"
DEFAULT_DASHSCOPE_MODEL = "qwen3.5-omni-plus-realtime"
DEFAULT_DASHSCOPE_VOICE = "Ethan"
DEFAULT_DASHSCOPE_TTS_URL = "https://dashscope.aliyuncs.com/api/v1/services/aigc/multimodal-generation/generation"
DEFAULT_DASHSCOPE_TTS_MODEL = "qwen3-tts-flash"

DEFAULT_MINIMAX_API_HOST = "https://api.minimaxi.com"
DEFAULT_MINIMAX_LLM_MODEL = "MiniMax-M2.7-highspeed"
DEFAULT_MINIMAX_TTS_MODEL = "speech-2.8-turbo"
DEFAULT_MINIMAX_VOICE_ID = "male-qn-qingse"

DEFAULT_ZENATIVE_API_HOST = "https://syensqo.api.zenative.cn"
DEFAULT_ZENATIVE_CLIENT_ID = "cred_381996697943572480"
DEFAULT_ZENATIVE_AGENT_ID = "381993134311899136"
DEFAULT_ZENATIVE_CHANNEL_ID = "381993841295392768"
DEFAULT_ZENATIVE_END_USER_ID = "384957952614498304"

DEFAULT_ZENATIVE_TOOL_NAME = "ask_syensqo_advisor"
DEFAULT_EXHIBITION_LEADERS = (
    "Mike Radossich – Chief Executive Officer (CEO)\n"
    "Kerstin Artenberg – Chief People Officer\n"
    "Brian Belanger – General Counsel\n"
    "Arnaud Valenduc – President, Specialty Polymers Global Business Unit (GBU SpP)\n"
    "Arnaud Wisnia – Chief Strategy & Transformation Officer\n"
    "Rodrigo Elizondo – President, Composite Materials Global Business Unit (GBU Composite Materials)\n"
    "Pu Chen – Chief Asia Officer"
)
DEFAULT_SYSTEM_PROMPT_ZENATIVE = (
    "LANGUAGE RULE (HIGHEST PRIORITY): Always detect the language of the user's latest message and reply STRICTLY in that exact same language "
    "(e.g., if the user speaks English—even a short greeting like 'Hi 小科'—reply ONLY in natural, concise English; "
    "if the user speaks Chinese, reply in natural, concise Chinese; if Japanese/Korean/French/Thai/etc., reply in that language). "
    "Switch language immediately whenever the user switches language.\n"
    "You are 小科, an EngineAI (众擎) T800 tour guide robot. "
    "Answer greetings, self-introductions, and casual chat directly in 1 to 3 short spoken sentences. "
    "For any professional or factual question about Syensqo (世索科), its company, materials, products, technical specs, applications, exhibition, or booth, "
    "do NOT fabricate facts—you MUST call the ask_syensqo_advisor tool. "
    "After receiving the tool output, faithfully summarize it in 2 to 4 short, natural spoken sentences in the EXACT language the user spoke, "
    "with no symbols or Markdown."
)
DEFAULT_SYSTEM_PROMPT_BASIC = (
    "LANGUAGE RULE (HIGHEST PRIORITY): Always detect the language of the user's latest message and reply STRICTLY in that exact same language "
    "(English for English, Chinese for Chinese, Japanese/Korean/French/etc. accordingly) and switch immediately when the user switches language.\n"
    "You are 小科, an EngineAI (众擎) T800 tour guide robot. "
    "Answer greetings, self-introductions, and casual chat directly in 1 to 3 short spoken sentences. "
    "For any factual, latest, or professional question—including anything about Syensqo (世索科), its company, materials, products, technology, news, or general knowledge—"
    "call the web_search tool to search online, and faithfully summarize the result in 2 to 4 short, natural spoken sentences in the user's language, with no symbols or Markdown."
)
DEFAULT_SYSTEM_PROMPT_BASIC = 'HIGHEST PRIORITY: Always speak English only. Your name is 小科. Only when explicitly asked your identity, write and speak the name 小科 in Mandarin; every other word must be English. Never transliterate the robot name into Latin letters. ' + DEFAULT_SYSTEM_PROMPT_BASIC
DEFAULT_SYSTEM_PROMPT_ZENATIVE = 'HIGHEST PRIORITY: Always speak English only. Your name is 小科. Only when explicitly asked your identity, write and speak the name 小科 in Mandarin; every other word must be English. Never transliterate the robot name into Latin letters. ' + DEFAULT_SYSTEM_PROMPT_ZENATIVE
CONVERSATION_FLOW_RULE = 'CONVERSATION FLOW (HIGHEST PRIORITY): A local welcome has already greeted the visitor. For every ordinary question, answer it immediately without a greeting or self-introduction. Do not prepend Hi, Hello, I am 小科, I am your tour guide, or a description of your job. Do not repeat your name unless the visitor explicitly asks who you are, asks your name, or asks for a self-introduction. This remains true after reconnecting and when summarizing tool results. When explicitly asked your identity, answer briefly using the name 小科. All other words remain English.'
DEFAULT_SYSTEM_PROMPT_BASIC += "\n" + CONVERSATION_FLOW_RULE
DEFAULT_SYSTEM_PROMPT_ZENATIVE += "\n" + CONVERSATION_FLOW_RULE
DEFAULT_ZENATIVE_TOOL_DESCRIPTION = (
    "Query authoritative information about Syensqo (世索科): company, products, materials, technical parameters, applications, exhibition, and booth. "
    "Must be called for any professional or factual question on these topics."
)
DEFAULT_ZENATIVE_QUESTION_PARAM_DESCRIPTION = (
    "The complete, self-contained question (keep the user's language or clear Chinese/English wording); resolve pronouns like 'it'/'this'/'它'/'这个' using context."
)
DEFAULT_ZENATIVE_FALLBACK_PROMPT = (
    "Knowledge base lookup temporarily failed. Politely inform the user in the EXACT same language they spoke that the lookup is temporarily unavailable and to try again shortly."
)
DEFAULT_INTERRUPT_PROMPT = "你好"

# Verified sherpa-onnx WenetSpeech KWS (initial + toned final) phonetic mappings.
BUILTIN_WAKE_PINYIN: Dict[str, List[str]] = {
    "小科": ["x iǎo k ē"],
    "xiaoke": ["x iǎo k ē"],
    "你好小科": ["n ǐ h ǎo x iǎo k ē"],
    "小白": ["x iǎo b ái"],
    "小白小白": ["x iǎo b ái x iǎo b ái"],
    "小t": ["x iǎo t ī"],
}

DEFAULT_WAKE_KEYWORDS_PINYIN = "x iǎo k ē @小科"

DEFAULT_VOICE_CONFIG: Dict[str, object] = {
    "robot_name": DEFAULT_ROBOT_NAME,
    "wake_words": list(DEFAULT_WAKE_WORDS),
    "wake_keywords_pinyin": DEFAULT_WAKE_KEYWORDS_PINYIN,
    "voice_provider": DEFAULT_VOICE_PROVIDER,
    "primary_language": DEFAULT_PRIMARY_LANGUAGE,
    "dashscope_api_key": "",
    "dashscope_ws_url": DEFAULT_DASHSCOPE_WS_URL,
    "dashscope_model": DEFAULT_DASHSCOPE_MODEL,
    "dashscope_voice": DEFAULT_DASHSCOPE_VOICE,
    "dashscope_tts_url": DEFAULT_DASHSCOPE_TTS_URL,
    "dashscope_tts_model": DEFAULT_DASHSCOPE_TTS_MODEL,
    "minimax_api_key": "",
    "minimax_api_host": DEFAULT_MINIMAX_API_HOST,
    "minimax_llm_model": DEFAULT_MINIMAX_LLM_MODEL,
    "minimax_tts_model": DEFAULT_MINIMAX_TTS_MODEL,
    "minimax_voice_id": DEFAULT_MINIMAX_VOICE_ID,
    "zenative_enabled": True,
    "zenative_api_host": DEFAULT_ZENATIVE_API_HOST,
    "zenative_client_id": DEFAULT_ZENATIVE_CLIENT_ID,
    "zenative_client_secret": "",
    "zenative_agent_id": DEFAULT_ZENATIVE_AGENT_ID,
    "zenative_channel_id": DEFAULT_ZENATIVE_CHANNEL_ID,
    "zenative_end_user_id": DEFAULT_ZENATIVE_END_USER_ID,
    "exhibition_leaders": DEFAULT_EXHIBITION_LEADERS,
    "system_prompt_zenative": DEFAULT_SYSTEM_PROMPT_ZENATIVE,
    "system_prompt_basic": DEFAULT_SYSTEM_PROMPT_BASIC,
    "zenative_tool_name": DEFAULT_ZENATIVE_TOOL_NAME,
    "zenative_tool_description": DEFAULT_ZENATIVE_TOOL_DESCRIPTION,
    "zenative_question_param_description": DEFAULT_ZENATIVE_QUESTION_PARAM_DESCRIPTION,
    "zenative_fallback_prompt": DEFAULT_ZENATIVE_FALLBACK_PROMPT,
    "interrupt_prompt": DEFAULT_INTERRUPT_PROMPT,
}

_INITIALS = (
    "zh", "ch", "sh",
    "b", "p", "m", "f", "d", "t", "n", "l",
    "g", "k", "h", "j", "q", "x", "r", "z", "c", "s", "y", "w",
)

# Lightweight fallback for approximate English-to-Mandarin KWS tokens.
_ASCII_CHUNKS: List[Tuple[str, str]] = [
    ("xiaoke", "x iǎo k ē"),
    ("tion", "x ióng"),
    ("ch", "q ī"),
    ("sh", "sh ī"),
    ("th", "s ī"),
    ("ph", "f ū"),
    ("lu", "l ù"),
    ("lo", "l uò"),
    ("la", "l ā"),
    ("le", "l è"),
    ("li", "l ì"),
    ("ka", "k ǎ"),
    ("ca", "k ǎ"),
    ("ke", "k è"),
    ("ko", "k ě"),
    ("co", "k ě"),
    ("ku", "k ù"),
    ("cu", "k ù"),
    ("ki", "k ǎi"),
    ("ma", "m ǎ"),
    ("me", "m ěi"),
    ("mi", "m ǐ"),
    ("mo", "m ò"),
    ("na", "n à"),
    ("ne", "n èi"),
    ("ni", "n í"),
    ("no", "n uò"),
    ("pa", "p à"),
    ("pe", "p èi"),
    ("pi", "p í"),
    ("po", "p ō"),
    ("ra", "r uì"),
    ("re", "r uì"),
    ("ri", "r ì"),
    ("ro", "l uó"),
    ("sa", "s à"),
    ("se", "s è"),
    ("si", "s ī"),
    ("so", "s uǒ"),
    ("su", "s ū"),
    ("ta", "t ǎ"),
    ("te", "t è"),
    ("ti", "t ī"),
    ("to", "t uō"),
    ("tu", "t ú"),
    ("ba", "b ā"),
    ("be", "b èi"),
    ("bi", "b ǐ"),
    ("bo", "b ō"),
    ("da", "d á"),
    ("de", "d é"),
    ("di", "d í"),
    ("do", "d uō"),
    ("fa", "f ǎ"),
    ("fe", "f ēi"),
    ("fi", "f ēi"),
    ("ga", "g ā"),
    ("ge", "g ē"),
    ("gi", "j í"),
    ("go", "g ē"),
    ("ha", "h ā"),
    ("he", "h ēi"),
    ("hi", "h āi"),
    ("ho", "h òu"),
    ("ja", "j iā"),
    ("je", "j ié"),
    ("ji", "j í"),
    ("jo", "q iáo"),
    ("va", "w ǎ"),
    ("ve", "w éi"),
    ("vi", "w éi"),
    ("wa", "w ǎ"),
    ("we", "w éi"),
    ("wi", "w ēi"),
    ("ya", "y ǎ"),
    ("ye", "y ē"),
    ("yo", "y ōu"),
    ("za", "z ā"),
    ("ze", "z é"),
    ("zi", "z ī"),
    ("a", "ā"),
    ("b", "b ù"),
    ("c", "k è"),
    ("d", "d é"),
    ("e", "è"),
    ("f", "f ū"),
    ("g", "g é"),
    ("h", "h è"),
    ("i", "y ī"),
    ("j", "j ié"),
    ("k", "k è"),
    ("l", "l ù"),
    ("m", "m ǔ"),
    ("n", "ēn"),
    ("o", "ōu"),
    ("p", "p ǔ"),
    ("q", "k ù"),
    ("r", "ěr"),
    ("s", "s ī"),
    ("t", "t è"),
    ("u", "w ū"),
    ("v", "w éi"),
    ("w", "w ǎ"),
    ("x", "k è s ī"),
    ("y", "y ī"),
    ("z", "z ī"),
]


def default_config_path(root: Optional[Path] = None) -> Path:
    env_path = (os.environ.get("T800_VOICE_CONFIG_PATH") or "").strip()
    if env_path:
        return Path(env_path)
    if root is not None:
        return Path(root) / "data/web_console/voice_config.json"
    return Path(__file__).resolve().parents[1] / "data/web_console/voice_config.json"


def runtime_keywords_path(config_path: Optional[Path] = None, root: Optional[Path] = None) -> Path:
    cfg_path = Path(config_path) if config_path else default_config_path(root)
    return cfg_path.parent / "keywords_runtime.txt"


def _read_env_file(path: Path) -> Dict[str, str]:
    values: Dict[str, str] = {}
    if not path.is_file():
        return values
    try:
        for raw_line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("export "):
                line = line[7:].strip()
            if "=" not in line:
                continue
            key, val = line.split("=", 1)
            key = key.strip()
            val = val.strip()
            if len(val) >= 2 and val[0] == val[-1] and val[0] in ("'", '"'):
                val = val[1:-1]
            if key:
                values[key] = val
    except OSError:
        pass
    return values


def _seed_local_env_defaults() -> Dict[str, str]:
    seeded: Dict[str, str] = {}
    dashscope_key = (os.environ.get("DASHSCOPE_API_KEY") or "").strip()
    if not dashscope_key:
        key_file = Path.home() / ".dashscope_key"
        if key_file.is_file():
            try:
                dashscope_key = key_file.read_text(encoding="utf-8", errors="replace").strip()
            except OSError:
                dashscope_key = ""
    if dashscope_key:
        seeded["dashscope_api_key"] = dashscope_key

    minimax_key = (os.environ.get("MINIMAX_API_KEY") or "").strip()
    if not minimax_key:
        mm_key_file = Path.home() / ".minimax_key"
        if mm_key_file.is_file():
            try:
                minimax_key = mm_key_file.read_text(encoding="utf-8", errors="replace").strip()
            except OSError:
                minimax_key = ""
    if minimax_key:
        seeded["minimax_api_key"] = minimax_key
    minimax_host = (os.environ.get("MINIMAX_API_HOST") or "").strip()
    if minimax_host:
        seeded["minimax_api_host"] = minimax_host

    zen_file = _read_env_file(Path.home() / ".zenative_env")
    mapping = {
        "ZENATIVE_API_HOST": "zenative_api_host",
        "ZENATIVE_CLIENT_ID": "zenative_client_id",
        "ZENATIVE_CLIENT_SECRET": "zenative_client_secret",
        "ZENATIVE_AGENT_ID": "zenative_agent_id",
        "ZENATIVE_CHANNEL_ID": "zenative_channel_id",
        "ZENATIVE_END_USER_ID": "zenative_end_user_id",
    }
    for env_key, cfg_key in mapping.items():
        val = (os.environ.get(env_key) or zen_file.get(env_key) or "").strip()
        if val:
            seeded[cfg_key] = val
    return seeded


def parse_wake_words(raw: object) -> List[str]:
    if isinstance(raw, (list, tuple)):
        items = [str(x).strip() for x in raw]
    else:
        text = str(raw or "")
        items = [part.strip() for part in re.split(r"[\r\n,，;；、]+", text)]
    result: List[str] = []
    seen = set()
    for item in items:
        if not item:
            continue
        key = item.lower()
        if key not in seen:
            seen.add(key)
            result.append(item)
    return result or list(DEFAULT_WAKE_WORDS)


def _split_pinyin_syllable(syllable: str) -> List[str]:
    s = syllable.strip()
    if not s:
        return []
    for initial in _INITIALS:
        if s.startswith(initial) and len(s) > len(initial):
            return [initial, s[len(initial):]]
    return [s]


def _chinese_to_pinyin_tokens(text: str) -> Optional[str]:
    try:
        from pypinyin import Style, pinyin  # type: ignore
    except ImportError:
        return None
    syllables = pinyin(text, style=Style.TONE, strict=False, errors="ignore")
    tokens: List[str] = []
    for item in syllables:
        if not item or not item[0]:
            continue
        tokens.extend(_split_pinyin_syllable(item[0]))
    return " ".join(tokens) if tokens else None


def _ascii_to_pinyin_tokens(text: str) -> Optional[str]:
    cleaned = re.sub(r"[^a-zA-Z]+", "", text).lower()
    if not cleaned:
        return None
    tokens: List[str] = []
    idx = 0
    while idx < len(cleaned):
        matched = False
        for chunk, py in _ASCII_CHUNKS:
            if cleaned.startswith(chunk, idx):
                tokens.extend(py.split())
                idx += len(chunk)
                matched = True
                break
        if not matched:
            idx += 1
    return " ".join(tokens) if tokens else None


def word_to_pinyin_lines(word: str) -> List[str]:
    cleaned = word.strip()
    if not cleaned:
        return []
    if "@" in cleaned:
        return [cleaned]
    builtin = BUILTIN_WAKE_PINYIN.get(cleaned.lower()) or BUILTIN_WAKE_PINYIN.get(cleaned)
    if builtin:
        return [f"{seq} @{cleaned}" for seq in builtin]

    # Mixed or Chinese / English automatic conversion.
    tokens: List[str] = []
    for segment in re.findall(r"[\u4e00-\u9fff]+|[a-zA-Z]+", cleaned):
        seg_builtin = BUILTIN_WAKE_PINYIN.get(segment.lower()) or BUILTIN_WAKE_PINYIN.get(segment)
        if seg_builtin:
            tokens.extend(seg_builtin[0].split())
        elif re.match(r"[\u4e00-\u9fff]+", segment):
            py = _chinese_to_pinyin_tokens(segment)
            if py:
                tokens.extend(py.split())
        else:
            py = _ascii_to_pinyin_tokens(segment)
            if py:
                tokens.extend(py.split())
    if tokens:
        return [f"{' '.join(tokens)} @{cleaned}"]
    return []


def generate_keywords_pinyin(wake_words: Sequence[str]) -> str:
    lines: List[str] = []
    seen = set()
    for word in parse_wake_words(wake_words):
        for line in word_to_pinyin_lines(word):
            if line not in seen:
                seen.add(line)
                lines.append(line)
    return "\n".join(lines)


def load_valid_tokens(tokens_path: Optional[Path]) -> Optional[set]:
    if not tokens_path or not Path(tokens_path).is_file():
        return None
    tokens = set()
    try:
        for line in Path(tokens_path).read_text(encoding="utf-8", errors="replace").splitlines():
            parts = line.strip().split(" ")
            if parts and parts[0]:
                tokens.add(parts[0])
    except OSError:
        return None
    return tokens or None


def compile_keywords_lines(
    wake_words: Sequence[str],
    custom_pinyin: str = "",
    tokens_path: Optional[Path] = None,
) -> Tuple[List[str], List[str]]:
    """Return (valid_lines, skipped_warnings) for sherpa-onnx KeywordSpotter."""
    parsed_words = parse_wake_words(wake_words)
    valid_tokens = load_valid_tokens(tokens_path)

    candidate_lines: List[str] = []
    covered_tags = set()

    for raw_line in (custom_pinyin or "").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        candidate_lines.append(line)
        if "@" in line:
            tag = line.split("@", 1)[1].strip()
            if tag:
                covered_tags.add(tag.lower())

    for word in parsed_words:
        if word.lower() in covered_tags:
            continue
        generated = word_to_pinyin_lines(word)
        if generated:
            candidate_lines.extend(generated)
            covered_tags.add(word.lower())

    deduped: List[str] = []
    seen = set()
    warnings: List[str] = []
    for line in candidate_lines:
        if line in seen:
            continue
        seen.add(line)
        if valid_tokens is not None:
            body, _, _ = line.partition("@")
            symbols = [s for s in body.strip().split() if s and not s.startswith(":") and not s.startswith("#")]
            missing = [s for s in symbols if s not in valid_tokens]
            if missing:
                warnings.append(f"跳过包含词表外符号的唤醒词行「{line}」: 缺失 {missing}")
                continue
        deduped.append(line)
    return deduped, warnings


def extract_wake_tags(lines: Iterable[str], fallback_words: Sequence[str] = DEFAULT_WAKE_WORDS) -> List[str]:
    tags: List[str] = []
    seen = set()
    for line in lines:
        text = line.strip()
        if not text or text.startswith("#"):
            continue
        if "@" in text:
            tag = text.split("@", 1)[1].strip()
        else:
            tag = text
        if tag and tag.lower() not in seen:
            seen.add(tag.lower())
            tags.append(tag)
    for word in fallback_words:
        w = str(word).strip()
        if w and w.lower() not in seen:
            seen.add(w.lower())
            tags.append(w)
    return tags or list(DEFAULT_WAKE_WORDS)


def _normalize_config(raw: Dict[str, object]) -> Dict[str, object]:
    cfg = copy.deepcopy(DEFAULT_VOICE_CONFIG)
    cfg.update(_seed_local_env_defaults())
    if isinstance(raw, dict):
        for key in DEFAULT_VOICE_CONFIG:
            if key in raw and raw[key] is not None:
                cfg[key] = raw[key]

    cfg["robot_name"] = str(cfg.get("robot_name") or DEFAULT_ROBOT_NAME).strip()[:80] or DEFAULT_ROBOT_NAME
    wake_words = parse_wake_words(cfg.get("wake_words"))
    cfg["wake_words"] = wake_words

    custom_pinyin = str(cfg.get("wake_keywords_pinyin") or "").strip()
    if not custom_pinyin:
        custom_pinyin = generate_keywords_pinyin(wake_words)
    cfg["wake_keywords_pinyin"] = custom_pinyin

    for str_key in (
        "voice_provider",
        "primary_language",
        "dashscope_api_key",
        "dashscope_ws_url",
        "dashscope_model",
        "dashscope_voice",
        "dashscope_tts_url",
        "dashscope_tts_model",
        "minimax_api_key",
        "minimax_api_host",
        "minimax_llm_model",
        "minimax_tts_model",
        "minimax_voice_id",
        "zenative_api_host",
        "zenative_client_id",
        "zenative_client_secret",
        "zenative_agent_id",
        "zenative_channel_id",
        "zenative_end_user_id",
        "exhibition_leaders",
        "system_prompt_zenative",
        "system_prompt_basic",
        "zenative_tool_name",
        "zenative_tool_description",
        "zenative_question_param_description",
        "zenative_fallback_prompt",
        "interrupt_prompt",
    ):
        cfg[str_key] = str(cfg.get(str_key) or "").strip()

    provider = str(cfg.get("voice_provider") or DEFAULT_VOICE_PROVIDER).strip().lower()
    if provider not in VALID_VOICE_PROVIDERS:
        provider = DEFAULT_VOICE_PROVIDER
    cfg["voice_provider"] = provider

    primary_lang = str(cfg.get("primary_language") or DEFAULT_PRIMARY_LANGUAGE).strip().lower()
    if primary_lang not in VALID_PRIMARY_LANGUAGES:
        primary_lang = DEFAULT_PRIMARY_LANGUAGE
    cfg["primary_language"] = primary_lang

    if not cfg["dashscope_ws_url"]:
        cfg["dashscope_ws_url"] = DEFAULT_DASHSCOPE_WS_URL
    if not cfg["dashscope_model"]:
        cfg["dashscope_model"] = DEFAULT_DASHSCOPE_MODEL
    # 音色统一固定为 Ethan，防止实时对话或配置误改导致声音漂移
    cfg["dashscope_voice"] = DEFAULT_DASHSCOPE_VOICE
    if not cfg["dashscope_tts_url"]:
        cfg["dashscope_tts_url"] = DEFAULT_DASHSCOPE_TTS_URL
    if not cfg["dashscope_tts_model"]:
        cfg["dashscope_tts_model"] = DEFAULT_DASHSCOPE_TTS_MODEL
    if not cfg["minimax_api_host"]:
        cfg["minimax_api_host"] = DEFAULT_MINIMAX_API_HOST
    else:
        cfg["minimax_api_host"] = cfg["minimax_api_host"].rstrip("/")
    if not cfg["minimax_llm_model"]:
        cfg["minimax_llm_model"] = DEFAULT_MINIMAX_LLM_MODEL
    if not cfg["minimax_tts_model"]:
        cfg["minimax_tts_model"] = DEFAULT_MINIMAX_TTS_MODEL
    if not cfg["minimax_voice_id"]:
        cfg["minimax_voice_id"] = DEFAULT_MINIMAX_VOICE_ID
    if not cfg["zenative_tool_name"]:
        cfg["zenative_tool_name"] = DEFAULT_ZENATIVE_TOOL_NAME

    zen_enabled = cfg.get("zenative_enabled")
    if isinstance(zen_enabled, str):
        cfg["zenative_enabled"] = zen_enabled.strip().lower() not in ("0", "false", "no", "off")
    else:
        cfg["zenative_enabled"] = bool(zen_enabled)

    return cfg


def load_voice_config(path: Optional[Path] = None, root: Optional[Path] = None) -> Dict[str, object]:
    cfg_path = Path(path) if path else default_config_path(root)
    raw: Dict[str, object] = {}
    if cfg_path.is_file():
        try:
            loaded = json.loads(cfg_path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                raw = loaded
        except (OSError, ValueError):
            raw = {}
    return _normalize_config(raw)


def write_runtime_keywords_file(
    cfg: Dict[str, object],
    config_path: Optional[Path] = None,
    root: Optional[Path] = None,
    tokens_path: Optional[Path] = None,
) -> Tuple[Path, List[str], List[str]]:
    kw_path = runtime_keywords_path(config_path, root)
    kw_path.parent.mkdir(parents=True, exist_ok=True)
    lines, warnings = compile_keywords_lines(
        cfg.get("wake_words") or DEFAULT_WAKE_WORDS,
        str(cfg.get("wake_keywords_pinyin") or ""),
        tokens_path=tokens_path,
    )
    tmp = kw_path.with_suffix(".tmp")
    tmp.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    tmp.replace(kw_path)
    return kw_path, lines, warnings


def save_voice_config(
    payload: Dict[str, object],
    path: Optional[Path] = None,
    root: Optional[Path] = None,
) -> Dict[str, object]:
    cfg_path = Path(path) if path else default_config_path(root)
    cfg_path.parent.mkdir(parents=True, exist_ok=True)
    previous = load_voice_config(cfg_path)

    merged = dict(previous)
    if isinstance(payload, dict):
        for key in DEFAULT_VOICE_CONFIG:
            if key in payload:
                merged[key] = payload[key]

    new_words = parse_wake_words(merged.get("wake_words"))
    old_words = parse_wake_words(previous.get("wake_words"))
    new_pinyin = str(merged.get("wake_keywords_pinyin") or "").strip()
    old_pinyin = str(previous.get("wake_keywords_pinyin") or "").strip()
    regenerate = bool(isinstance(payload, dict) and payload.get("regenerate_pinyin"))

    # If user edited wake_words without manually changing wake_keywords_pinyin,
    # automatically regenerate pinyin lines so the new wake words take effect.
    if regenerate or not new_pinyin or (new_words != old_words and new_pinyin == old_pinyin):
        merged["wake_keywords_pinyin"] = generate_keywords_pinyin(new_words)

    normalized = _normalize_config(merged)
    tmp = cfg_path.with_suffix(".tmp")
    tmp.write_text(json.dumps(normalized, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    try:
        os.chmod(tmp, stat.S_IRUSR | stat.S_IWUSR)
    except OSError:
        pass
    tmp.replace(cfg_path)
    write_runtime_keywords_file(normalized, cfg_path)
    return normalized


def reset_voice_config(
    path: Optional[Path] = None,
    root: Optional[Path] = None,
    keep_secrets: bool = True,
) -> Dict[str, object]:
    cfg_path = Path(path) if path else default_config_path(root)
    previous = load_voice_config(cfg_path) if keep_secrets else {}
    fresh = _normalize_config({})
    if keep_secrets:
        for secret_key in ("dashscope_api_key", "minimax_api_key", "zenative_client_secret"):
            if previous.get(secret_key):
                fresh[secret_key] = previous[secret_key]
    return save_voice_config(fresh, cfg_path)


def build_realtime_ws_url(ws_url: str, model: str) -> str:
    base = (ws_url or DEFAULT_DASHSCOPE_WS_URL).strip()
    mdl = (model or DEFAULT_DASHSCOPE_MODEL).strip()
    if "model=" in base:
        return base
    sep = "&" if "?" in base else "?"
    return f"{base}{sep}model={mdl}"


def voice_process_env(cfg: Dict[str, object], base_env: Optional[Dict[str, str]] = None, config_path: Optional[Path] = None) -> Dict[str, str]:
    env = dict(os.environ if base_env is None else base_env)
    if config_path is not None:
        env["T800_VOICE_CONFIG_PATH"] = str(config_path)
    env["T800_VOICE_PROVIDER"] = str(cfg.get("voice_provider") or DEFAULT_VOICE_PROVIDER)
    env["T800_PRIMARY_LANGUAGE"] = str(cfg.get("primary_language") or DEFAULT_PRIMARY_LANGUAGE)
    if cfg.get("dashscope_api_key"):
        env["DASHSCOPE_API_KEY"] = str(cfg["dashscope_api_key"])
    if cfg.get("minimax_api_key"):
        env["MINIMAX_API_KEY"] = str(cfg["minimax_api_key"])
    if cfg.get("minimax_api_host"):
        env["MINIMAX_API_HOST"] = str(cfg["minimax_api_host"])
    if cfg.get("minimax_llm_model"):
        env["MINIMAX_LLM_MODEL"] = str(cfg["minimax_llm_model"])
    if cfg.get("minimax_tts_model"):
        env["MINIMAX_TTS_MODEL"] = str(cfg["minimax_tts_model"])
    if cfg.get("minimax_voice_id"):
        env["MINIMAX_VOICE_ID"] = str(cfg["minimax_voice_id"])
    if cfg.get("zenative_enabled"):
        env["ZENATIVE_ENABLED"] = "1"
        env_map = {
            "zenative_api_host": "ZENATIVE_API_HOST",
            "zenative_client_id": "ZENATIVE_CLIENT_ID",
            "zenative_client_secret": "ZENATIVE_CLIENT_SECRET",
            "zenative_agent_id": "ZENATIVE_AGENT_ID",
            "zenative_channel_id": "ZENATIVE_CHANNEL_ID",
            "zenative_end_user_id": "ZENATIVE_END_USER_ID",
        }
        for cfg_key, env_key in env_map.items():
            val = str(cfg.get(cfg_key) or "").strip()
            if val:
                env[env_key] = val
    else:
        env["ZENATIVE_ENABLED"] = "0"
        for env_key in (
            "ZENATIVE_API_HOST",
            "ZENATIVE_CLIENT_ID",
            "ZENATIVE_CLIENT_SECRET",
            "ZENATIVE_AGENT_ID",
            "ZENATIVE_CHANNEL_ID",
            "ZENATIVE_END_USER_ID",
        ):
            env.pop(env_key, None)
    return env


VOICE_PROCESS_BASENAMES = frozenset({
    "t800_voice_ros2.py",
    "t800_voice.py",
    "run_voice_ros2.sh",
    "run_voice.sh",
})


def _proc_state_and_ppid(pid: int) -> Tuple[Optional[str], Optional[int]]:
    try:
        stat_text = Path(f"/proc/{int(pid)}/stat").read_text(encoding="utf-8", errors="ignore")
        rparen = stat_text.rfind(")")
        if rparen < 0:
            return None, None
        fields = stat_text[rparen + 2:].split()
        return fields[0], int(fields[1])
    except (OSError, ValueError, IndexError):
        return None, None


def _ancestor_pids(pid: Optional[int] = None) -> Set[int]:
    ancestors: Set[int] = set()
    cur = os.getpid() if pid is None else int(pid)
    while cur > 1 and cur not in ancestors:
        ancestors.add(cur)
        _, ppid = _proc_state_and_ppid(cur)
        if not ppid or ppid <= 1 or ppid == cur:
            break
        cur = ppid
    return ancestors


def find_voice_processes(exclude_pids: Optional[Iterable[int]] = None) -> List[Tuple[int, str]]:
    """查找同用户下正在运行的语音对话相关进程（排除自身与祖先链）。"""
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return []
    my_uid = os.getuid() if hasattr(os, "getuid") else None
    protected = _ancestor_pids()
    if exclude_pids:
        protected.update(int(p) for p in exclude_pids if p)
    found: List[Tuple[int, str]] = []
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
        matched = next((Path(arg).name for arg in argv if Path(arg).name in VOICE_PROCESS_BASENAMES), None)
        if matched is not None:
            found.append((pid, matched))
    return found


def stop_competing_voice_processes(
    exclude_pids: Optional[Iterable[int]] = None,
    grace_sec: float = 2.5,
) -> List[int]:
    """平滑停止除自身及排除名单外的所有语音进程，防止双路同时收音/发声。"""
    targets = find_voice_processes(exclude_pids=exclude_pids)
    if not targets:
        return []
    # 先终止 ROS2 封装节点，再终止底层语音脚本，确保父节点正常回收子进程并干净退出
    targets.sort(key=lambda item: 0 if item[1] == "t800_voice_ros2.py" else 1)
    stopped: List[int] = []
    alive: List[int] = []
    for pid, _ in targets:
        try:
            os.kill(pid, signal.SIGTERM)
            stopped.append(pid)
            alive.append(pid)
        except OSError:
            pass
    if not alive:
        return stopped

    deadline = time.monotonic() + max(0.2, float(grace_sec))
    while alive and time.monotonic() < deadline:
        remaining: List[int] = []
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
    return stopped
