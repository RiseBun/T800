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

    # Verify MiniMax helper utilities & t800_voice attribute contracts offline
    import re
    mm_src = (root / "voice" / "minimax_voice.py").read_text(encoding="utf-8")
    for attr in sorted(set(re.findall(r"\btv\.([A-Za-z_][A-Za-z0-9_]*)", mm_src))):
        assert hasattr(t800_voice, attr), f"minimax_voice references missing t800_voice.{attr}"
    assert minimax_voice.minimax_ws_tts_url("https://api.minimaxi.com") == "wss://api.minimaxi.com/ws/v1/t2a_v2"
    assert minimax_voice.minimax_chat_url("https://api.minimaxi.com") == "https://api.minimaxi.com/v1/chat/completions"
    assert minimax_voice.clean_spoken_text("<think>internal</think>Hello **world**!") == "Hello world!"
    cb = minimax_voice.MiniMaxClauseBuffer()
    parts = cb.feed("你好，我是小科。请问有什么可以帮您？") + cb.feed("", final=True)
    assert len(parts) >= 2 and "小科" in parts[0]
    wav_bytes = minimax_voice.pcm_to_wav_bytes(b"\x00\x00" * 160)
    assert wav_bytes[:4] == b"RIFF"

    # Verify nav2_tour_params.yaml loads cleanly (including avoidance & bilingual yield prompts)
    nav_cfg = t800_vel_adapter.load_nav2_tour_config(root / "config" / "nav2_tour_params.yaml")
    assert nav_cfg["speech"]["voice"] == "Ethan"
    assert nav_cfg["speech"]["blocked_prompt"] and nav_cfg["speech"]["blocked_prompt_en"]
    assert nav_cfg["adapter"]["max_cmd_x"] >= nav_cfg["adapter"]["min_cmd_x"]
    assert nav_cfg["avoidance"]["enabled"] is True

    # Verify PedestrianAvoidanceState two-stage stability & anti-deadlock behavior
    av = t800_vel_adapter.PedestrianAvoidanceState(nav_cfg["avoidance"])
    # 1. Transient 2-frame lidar noise must NOT pause walking
    assert av.update(1.00, True)["paused"] is False
    assert av.update(1.08, True)["paused"] is False
    assert av.update(1.16, False)["paused"] is False
    # 2. 3 consecutive hits pause forward walking cleanly
    assert av.update(2.00, True)["paused"] is False
    assert av.update(2.08, True)["paused"] is False
    st = av.update(2.16, True)
    assert st["paused"] is True and st["trigger_bypass"] is False
    assert av.filter_velocity((0.60, 0.0, 0.25), 2.16) == t800_vel_adapter.ZERO
    # 3. Persistent block >= 3.0s triggers bypass; during bypass window in-place pivot is allowed while vx stays 0
    st_bp = av.update(5.25, True)
    assert st_bp["paused"] is True and st_bp["trigger_bypass"] is True
    av.activate_bypass(5.25)
    assert av.update(5.40, True)["trigger_bypass"] is False  # respects bypass_retry_sec
    assert av.filter_velocity((0.55, 0.10, -0.45), 5.40) == (0.0, 0.0, -0.45)
    # 4. Corridor clears for 4 frames -> resumes normal velocity, then clears ghost costmap after bypass window
    for t in (6.00, 6.08, 6.16):
        assert av.update(t, False)["paused"] is True
    st_clr = av.update(6.24, False)
    assert st_clr["paused"] is False
    assert av.filter_velocity((0.55, 0.0, 0.10), 6.24) == (0.55, 0.0, 0.10)
    st_post = av.update(16.0, False)
    assert st_post["clear_costmap_after_bypass"] is True
    assert av.update(16.1, False)["clear_costmap_after_bypass"] is False

    # Verify local_knowledge path resolver returns a Path object cleanly
    assert isinstance(local_knowledge.CORPUS_PATH, Path)

    print(json.dumps({"success": True, "checks": ["workspace_root", "voice_config", "minimax_voice", "no_qa_gesture", "nav2_tour_config", "pedestrian_avoidance", "local_knowledge"]}))


if __name__ == "__main__":
    main()
