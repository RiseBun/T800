"""保存联调录音前，提响较轻的人声并限制峰值。"""

from pathlib import Path
from tempfile import NamedTemporaryFile
import wave

import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d, uniform_filter1d
from scipy.signal import butter, sosfiltfilt

from audio_enhancement import RATE, soft_limit


HOP = RATE // 100
RMS_WINDOW = RATE // 25
BLOCK = 20 * RATE
CONTEXT = RATE // 4
PRESENCE_FILTER = butter(2, (650, 3300), btype="bandpass", fs=RATE, output="sos")


def read_block(source, start, end):
    first = max(0, start - CONTEXT)
    last = min(source.getnframes(), end + CONTEXT)
    source.setpos(first)
    samples = np.frombuffer(source.readframes(last - first), dtype="<i2")
    if len(samples) != last - first:
        raise ValueError("联调 WAV 数据不完整。")
    return samples / 32768.0, first


def gain_envelope(source):
    levels = []
    for start in range(0, source.getnframes(), BLOCK):
        end = min(start + BLOCK, source.getnframes())
        audio, first = read_block(source, start, end)
        energy = uniform_filter1d(audio**2, size=RMS_WINDOW, mode="nearest")
        levels.append(10 * np.log10(np.maximum(energy[start - first:end - first:HOP], 1e-12)))

    level = np.concatenate(levels)
    noise = np.clip(np.percentile(level, 30), -65, -38)
    activity = np.clip((level - noise - 7) / 10, 0, 1)
    activity = activity**2 * (3 - 2 * activity)
    activity = gaussian_filter1d(maximum_filter1d(activity, size=11), sigma=3)
    desired = np.clip(5 + 0.52 * (-26 - level), 0, 12)
    return activity, gaussian_filter1d(activity * desired, sigma=4)


def boost_recording(path):
    path = Path(path)
    temporary = None
    try:
        with wave.open(str(path), "rb") as source:
            if (source.getframerate(), source.getnchannels(), source.getsampwidth()) != (RATE, 1, 2):
                raise ValueError("人声增强需要 16 kHz 单声道 PCM WAV。")
            total = source.getnframes()
            if not total:
                return
            activity, boost = gain_envelope(source)
            sampled_at = np.arange(len(activity)) * HOP

            # 先完整写出增强版，再替换原文件，保留可读的录音直至写入成功。
            with NamedTemporaryFile(dir=path.parent, suffix=".boost.tmp", delete=False) as output_file:
                temporary = Path(output_file.name)
                with wave.open(output_file, "wb") as output:
                    output.setparams(source.getparams())
                    for start in range(0, total, BLOCK):
                        end = min(start + BLOCK, total)
                        audio, first = read_block(source, start, end)
                        positions = np.arange(start, end)
                        active = np.interp(positions, sampled_at, activity)
                        gain = 10 ** (np.interp(positions, sampled_at, boost) / 20)
                        voice = sosfiltfilt(PRESENCE_FILTER, audio) if len(audio) > 15 else audio
                        core = slice(start - first, end - first)
                        enhanced = soft_limit((audio[core] + 0.10 * active * voice[core]) * gain)
                        output.writeframesraw(np.rint(enhanced * 32767).astype("<i2").tobytes())

        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
