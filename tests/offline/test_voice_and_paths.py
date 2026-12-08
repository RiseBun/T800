"""Unit tests for voice runtime path unification, config store, and T800 velocity adapter."""
import json
import tempfile
from pathlib import Path

import voice_config
import t800_vel_adapter
import t800_voice
import minimax_voice
import local_knowledge


def main():
    root = Path(__file__).resolve().parents[2]
    assert t800_voice.WORKSPACE_ROOT == root, f"Expected {root}, got {t800_voice.WORKSPACE_ROOT}"
    assert (t800_voice.SCRIPTS_DIR / "voice_config.py").is_file()
    assert not (t800_voice.SCRIPTS_DIR / "voice_thinking.py").exists()
    assert not (t800_voice.SCRIPTS_DIR / "voice_thinking_action.py").exists()
    assert (root / "voice" / "run_voice.sh").is_file()
    assert (root / "voice" / "minimax_voice.py").is_file()
    assert 400 <= t800_voice.VAD_SILENCE_MS <= 1000
    assert t800_voice.WEB_SEARCH_MODELS[0] == "qwen-flash"

    # Verify voice_config roundtrip (DashScope + MiniMax) without leaking secrets
    with tempfile.TemporaryDirectory() as tmp:
        cfg_path = Path(tmp) / "voice_config.json"
        saved = voice_config.save_voice_config(
            {
                "robot_name": "小科",
                "wake_words": "小科\n你好小科",
                "voice_provider": "minimax",
                "primary_language": "zh",
                "minimax_api_key": "dummy-test-key",
                "minimax_llm_model": "MiniMax-M2.7-highspeed",
                "minimax_tts_model": "speech-2.8-turbo",
                "zenative_enabled": False,
            },
            cfg_path,
        )
        assert saved["robot_name"] == "小科"
        assert saved["wake_words"] == ["小科", "你好小科"]
        assert saved["voice_provider"] == "minimax"
        assert saved["primary_language"] == "zh"
        assert saved["minimax_api_host"] == "https://api.minimaxi.com"
        assert saved["zenative_enabled"] is False
        reloaded = voice_config.load_voice_config(cfg_path)
        assert reloaded["voice_provider"] == "minimax"
        assert reloaded["primary_language"] == "zh"
        assert reloaded["wake_words"] == ["小科", "你好小科"]
        assert reloaded["zenative_enabled"] is False
        env = voice_config.voice_process_env(reloaded, base_env={}, config_path=cfg_path)
        assert env["T800_VOICE_PROVIDER"] == "minimax"
        assert env["T800_PRIMARY_LANGUAGE"] == "zh"
        assert env["MINIMAX_API_KEY"] == "dummy-test-key"
        zh_prompt = t800_voice.build_instructions(enable_zenative=False, enable_web_search=True, primary_language="zh")
        en_prompt = t800_voice.build_instructions(enable_zenative=False, enable_web_search=True, primary_language="en")
        assert "中文普通话" in zh_prompt and "Always speak English only" not in zh_prompt
        assert "Always speak English only" not in t800_voice._strip_legacy_english_only_prefix(
            voice_config.DEFAULT_SYSTEM_PROMPT_BASIC
        )
        assert "Always speak English only" in en_prompt
        reset_cfg = voice_config.reset_voice_config(cfg_path, keep_secrets=True)
        assert reset_cfg["voice_provider"] == "dashscope"
        assert reset_cfg["minimax_api_key"] == "dummy-test-key"

    # Verify MiniMax helper utilities offline
    assert minimax_voice.minimax_ws_tts_url("https://api.minimaxi.com") == "wss://api.minimaxi.com/ws/v1/t2a_v2"
    assert minimax_voice.minimax_chat_url("https://api.minimaxi.com") == "https://api.minimaxi.com/v1/chat/completions"
    assert minimax_voice.clean_spoken_text("<think>internal</think>Hello **world**!") == "Hello world!"
    cb = minimax_voice.MiniMaxClauseBuffer()
    parts = cb.feed("你好，我是小科。请问有什么可以帮您？") + cb.feed("", final=True)
    assert len(parts) >= 2 and "小科" in parts[0]
    wav_bytes = minimax_voice.pcm_to_wav_bytes(b"\x00\x00" * 160)
    assert wav_bytes[:4] == b"RIFF"

    # Verify nav2_tour_params.yaml loads cleanly
    nav_cfg = t800_vel_adapter.load_nav2_tour_config(root / "config" / "nav2_tour_params.yaml")
    assert nav_cfg["speech"]["voice"] == "Ethan"
    assert nav_cfg["adapter"]["max_cmd_x"] >= nav_cfg["adapter"]["min_cmd_x"]

    # Verify local_knowledge path resolver returns a Path object cleanly
    assert isinstance(local_knowledge.CORPUS_PATH, Path)

    print(json.dumps({"success": True, "checks": ["workspace_root", "voice_config", "minimax_voice", "no_qa_gesture", "nav2_tour_config", "local_knowledge"]}))


if __name__ == "__main__":
    main()
