"""Unit tests for voice runtime path unification, config store, and T800 velocity adapter."""
import json
import tempfile
from pathlib import Path

import voice_config
import t800_vel_adapter
import t800_voice
import local_knowledge


def main():
    root = Path(__file__).resolve().parents[2]
    assert t800_voice.WORKSPACE_ROOT == root, f"Expected {root}, got {t800_voice.WORKSPACE_ROOT}"
    assert (t800_voice.SCRIPTS_DIR / "voice_config.py").is_file()
    assert (root / "voice" / "run_voice.sh").is_file()
    assert 400 <= t800_voice.VAD_SILENCE_MS <= 1000
    assert t800_voice.WEB_SEARCH_MODELS[0] == "qwen-flash"

    # Verify voice_config roundtrip without leaking secrets
    with tempfile.TemporaryDirectory() as tmp:
        cfg_path = Path(tmp) / "voice_config.json"
        saved = voice_config.save_voice_config(
            {"robot_name": "小科", "wake_words": "小科\n你好小科", "zenative_enabled": False},
            cfg_path,
        )
        assert saved["robot_name"] == "小科"
        assert saved["wake_words"] == ["小科", "你好小科"]
        assert saved["zenative_enabled"] is False
        reloaded = voice_config.load_voice_config(cfg_path)
        assert reloaded["wake_words"] == ["小科", "你好小科"]
        assert reloaded["zenative_enabled"] is False

    # Verify nav2_tour_params.yaml loads cleanly
    nav_cfg = t800_vel_adapter.load_nav2_tour_config(root / "config" / "nav2_tour_params.yaml")
    assert nav_cfg["speech"]["voice"] == "Ethan"
    assert nav_cfg["adapter"]["max_cmd_x"] >= nav_cfg["adapter"]["min_cmd_x"]

    # Verify local_knowledge path resolver returns a Path object cleanly
    assert isinstance(local_knowledge.CORPUS_PATH, Path)

    print(json.dumps({"success": True, "checks": ["workspace_root", "voice_config", "nav2_tour_config", "local_knowledge"]}))


if __name__ == "__main__":
    main()
