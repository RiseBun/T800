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
    assert not (t800_voice.SCRIPTS_DIR / "voice_thinking.py").exists()
    assert not (t800_voice.SCRIPTS_DIR / "voice_thinking_action.py").exists()
    assert not (root / "voice" / "minimax_voice.py").exists()
    assert (root / "voice" / "run_voice.sh").is_file()
    assert 400 <= t800_voice.VAD_SILENCE_MS <= 1000
    assert t800_voice.WEB_SEARCH_MODELS[0] == "qwen-flash"

    # Verify voice_config roundtrip (DashScope + primary language) without leaking secrets
    with tempfile.TemporaryDirectory() as tmp:
        cfg_path = Path(tmp) / "voice_config.json"
        saved = voice_config.save_voice_config(
            {
                "robot_name": "小科",
                "wake_words": "小科\n你好小科",
                "primary_language": "zh",
                "dashscope_api_key": "dummy-ds-key",
                "zenative_enabled": False,
            },
            cfg_path,
        )
        assert saved["robot_name"] == "小科"
        assert saved["wake_words"] == ["小科", "你好小科"]
        assert saved["primary_language"] == "zh"
        assert saved["zenative_enabled"] is False
        reloaded = voice_config.load_voice_config(cfg_path)
        assert reloaded["primary_language"] == "zh"
        assert reloaded["wake_words"] == ["小科", "你好小科"]
        assert reloaded["zenative_enabled"] is False
        env = voice_config.voice_process_env(reloaded, base_env={}, config_path=cfg_path)
        assert env["T800_PRIMARY_LANGUAGE"] == "zh"
        assert env["DASHSCOPE_API_KEY"] == "dummy-ds-key"
        zh_prompt = t800_voice.build_instructions(enable_zenative=False, enable_web_search=True, primary_language="zh")
        en_prompt = t800_voice.build_instructions(enable_zenative=False, enable_web_search=True, primary_language="en")
        assert "中文普通话" in zh_prompt and "Always speak English only" not in zh_prompt
        assert "Always speak English only" not in t800_voice._strip_legacy_english_only_prefix(
            voice_config.DEFAULT_SYSTEM_PROMPT_BASIC
        )
        assert "Always speak English only" in en_prompt
        reset_cfg = voice_config.reset_voice_config(cfg_path, keep_secrets=True)
        assert reset_cfg["primary_language"] == "en"
        assert reset_cfg["dashscope_api_key"] == "dummy-ds-key"

    # Verify nav2_tour_params.yaml loads cleanly (including 5s pedestrian hold & continuous '请让一下' prompt)
    nav_cfg = t800_vel_adapter.load_nav2_tour_config(root / "config" / "nav2_tour_params.yaml")
    assert nav_cfg["speech"]["voice"] == "Ethan"
    assert nav_cfg["speech"]["blocked_prompt"] == "请让一下" and nav_cfg["speech"]["blocked_prompt_en"] == "请让一下"
    assert nav_cfg["speech"]["blocked_prompt_cooldown_sec"] <= 2.0
    assert nav_cfg["adapter"]["max_cmd_x"] >= nav_cfg["adapter"]["min_cmd_x"]
    assert nav_cfg["avoidance"]["enabled"] is True
    assert nav_cfg["avoidance"]["bypass_after_sec"] == 5.0

    # Verify PedestrianAvoidanceState two-stage stability & 5s minimum stop wait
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
    # 3. Still blocked at 4.0s (< 5.0s): must keep holding in place without triggering bypass
    st_hold = av.update(6.16, True)
    assert st_hold["paused"] is True and st_hold["trigger_bypass"] is False
    # 4. Persistent block >= 5.0s triggers bypass; rejected attempt paces retry without arming pivot window
    st_bp = av.update(7.25, True)
    assert st_bp["paused"] is True and st_bp["trigger_bypass"] is True
    av.note_bypass_attempt(7.25)
    assert av.update(7.40, True)["trigger_bypass"] is False
    assert av.filter_velocity((0.55, 0.10, -0.45), 7.40) == t800_vel_adapter.ZERO
    av.activate_bypass(7.25)
    assert av.update(7.40, True)["trigger_bypass"] is False  # respects bypass_retry_sec
    assert av.filter_velocity((0.55, 0.10, -0.45), 7.40) == (0.0, 0.0, -0.45)
    # 5. Corridor clears for 4 frames -> resumes normal velocity, then clears ghost costmap after bypass window
    for t in (8.00, 8.08, 8.16):
        assert av.update(t, False)["paused"] is True
    st_clr = av.update(8.24, False)
    assert st_clr["paused"] is False
    assert av.filter_velocity((0.55, 0.0, 0.10), 8.24) == (0.55, 0.0, 0.10)
    st_post = av.update(18.0, False)
    assert st_post["clear_costmap_after_bypass"] is True
    assert av.update(18.1, False)["clear_costmap_after_bypass"] is False

    # Verify tight-turn velocity adapter & detour wall clearance guard
    assert nav_cfg["global_costmap"]["robot_radius"] >= 0.55
    assert nav_cfg["controller"]["lookahead_dist"] <= 0.90
    assert nav_cfg["controller"]["rotate_to_heading_min_angle"] <= 0.50
    sharp_cmd = t800_vel_adapter.adapt_nav2_cmd(0.20, 0.40, 3.0, 0.10, adapter_cfg=nav_cfg["adapter"])
    assert sharp_cmd[0] == 0.0 and abs(sharp_cmd[2]) >= nav_cfg["adapter"]["turn_min_cmd_z"], sharp_cmd
    cruise_cmd = t800_vel_adapter.adapt_nav2_cmd(0.50, 0.05, 3.0, 0.40, adapter_cfg=nav_cfg["adapter"])
    assert cruise_cmd[0] >= 0.60, cruise_cmd
    import numpy as np
    edt = np.full((60, 60), 1.0, dtype=np.float32)
    edt[:, 20:25] = 0.30  # narrow wall strip near x = 1.0..1.25m
    cmap = (edt, 0.0, 0.0, 0.05)
    assert t800_vel_adapter.path_min_clearance([(0.5, 1.5), (1.1, 1.5), (1.8, 1.5)], cmap) < 0.48
    assert t800_vel_adapter.path_min_clearance([(0.5, 1.5), (0.5, 2.2), (0.5, 2.8)], cmap) >= 0.90

    # Verify route recommendation intent matcher & output formatter
    assert t800_voice.matches_route_recommend_intent("你好，能不能推荐一条参观路线？") is True
    assert t800_voice.matches_route_recommend_intent("可以介绍一下展厅吗") is True
    assert t800_voice.matches_route_recommend_intent("Can you recommend a tour route and show me around?") is True
    assert t800_voice.matches_route_recommend_intent("PEEK材料的耐温性能怎么样") is False
    rec_text = t800_voice.format_route_recommendation_output(
        {"route_name": "展厅全景", "stop_count": 3, "reason": "标准路线", "popup_shown": True, "stops": [{"index": 1, "name": "入口", "summary": "欢迎参观"}], "candidates": [{"name": "展厅全景"}]},
        lang="zh",
    )
    assert "展厅全景" in rec_text and "Chinese" in rec_text and "confirmation button" in rec_text
    rec_mid_tour = t800_voice.format_route_recommendation_output(
        {"route_name": "展厅全景", "stop_count": 3, "reason": "标准路线", "popup_shown": False, "stops": [{"index": 1, "name": "入口", "summary": "欢迎参观"}], "candidates": [{"name": "展厅全景"}]},
        lang="zh",
    )
    assert "already in progress" in rec_mid_tour

    # Verify bilingual stop-intent matcher (with false-positive guards) & output formatter
    for positive in (
        "停",
        "停！",
        "请停止导览",
        "停一下，先不用走了",
        "到此结束吧，谢谢",
        "暂停一下",
        "Stop",
        "Please stop the tour",
        "Can we end the tour here?",
        "Finish the visit please",
        "That's all for today",
    ):
        assert t800_voice.matches_stop_intent(positive) is True, f"Expected stop match for {positive!r}"
    for negative in (
        "不要停，继续讲",
        "设备可以不停机运行吗",
        "What is the next stop?",
        "Please don't stop",
        "You can stop by our booth anytime",
        "nonstop chemical production",
        "PEEK材料的耐温性能怎么样",
        "请推荐一条参观路线",
    ):
        assert t800_voice.matches_stop_intent(negative) is False, f"Unexpected stop match for {negative!r}"
    sc_tour = t800_voice.format_stop_confirmation_output({"mode": "tour_finish"}, lang="zh")
    assert "farewell in place" in sc_tour and "Chinese" in sc_tour
    sc_voice = t800_voice.format_stop_confirmation_output({"mode": "voice_stop"}, lang="en")
    assert "voice dialogue will stop" in sc_voice and "English" in sc_voice
    assert t800_voice.STOP_CONFIRM_TOOL_NAME in zh_prompt and t800_voice.STOP_CONFIRM_TOOL_NAME in en_prompt

    # Verify gesture interrupt & rl_basic recovery contracts (no mid-air freeze on stop)
    tgg_src = (root / "scripts" / "tour_guide_gestures.py").read_text(encoding="utf-8")
    assert "SignalHandlerOptions.NO" in tgg_src
    assert "_recover_to_rl_basic" in tgg_src
    assert '"reset"' in tgg_src
    nav2_src = (root / "scripts" / "nav2_live_executor.py").read_text(encoding="utf-8")
    assert "if cur_mode != 'rl_basic' and not quit_ev.is_set():" not in nav2_src
    assert "if cur_mode != 'rl_basic':" in nav2_src
    assert "_play_wav_pausable" in tgg_src and "pause_event" in tgg_src
    assert "enroute_pause_ev.set()" in nav2_src and "enroute_pause_ev.clear()" in nav2_src

    # Verify local_knowledge path resolver returns a Path object cleanly
    assert isinstance(local_knowledge.CORPUS_PATH, Path)

    print(json.dumps({"success": True, "checks": ["workspace_root", "voice_config", "no_qa_gesture", "nav2_tour_config", "pedestrian_avoidance", "route_recommend", "stop_confirm", "gesture_stop_recovery", "local_knowledge"]}))


if __name__ == "__main__":
    main()
