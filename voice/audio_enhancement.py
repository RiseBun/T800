"""16 kHz 人声降噪，供录音处理和实时语音交互共用。"""

from collections import deque
from typing import NamedTuple

import numpy as np
from scipy.ndimage import uniform_filter
from scipy.signal import butter, istft, sosfilt, sosfiltfilt, stft


RATE = 16000
NOISE_START = 0.3
NOISE_END = 3.0
NOISE_STRENGTH = 1.55
MASK_FLOOR = 0.20
TARGET_LEVEL = 10 ** (-19 / 20)
BANDPASS = butter(2, (105, 7000), btype="bandpass", fs=RATE, output="sos")
FFT_SIZE = 512
HOP = 128
CONTEXT = 8 * HOP
OUTPUT_BLOCK = 4 * HOP
FREQUENCIES = np.fft.rfftfreq(FFT_SIZE, 1 / RATE)
STRENGTH = NOISE_STRENGTH * np.interp(FREQUENCIES, [3800, 6200], [1.0, 0.86])
LIVE_STRENGTH = 1.20 * np.interp(FREQUENCIES, [3200, 6100], [1.0, 0.81])
# 每个频段至少保留一半振幅，高频多保留一些，以免吞掉轻声和辅音。
LIVE_MASK_FLOOR = np.interp(FREQUENCIES, [1800, 4500], [0.50, 0.65])[:, None]
LIVE_SPEECH_LEVEL = 10 ** (-15 / 20)
LIVE_QUIET_LEVEL = 10 ** (-34 / 20)
LIVE_MAX_GAIN = 16
GAIN_RAMP = np.arange(OUTPUT_BLOCK) / OUTPUT_BLOCK
RNNOISE_MIX = 0.65


def spectrum(audio):
    return stft(audio, fs=RATE, nperseg=FFT_SIZE, noverlap=FFT_SIZE - HOP)


def noise_power(frame_times, frames):
    sample = (frame_times >= NOISE_START) & (frame_times < NOISE_END)
    power = (np.abs(frames[:, sample]) ** 2).mean(axis=1, keepdims=True)
    return uniform_filter(power, size=(3, 1), mode="nearest")


def denoise(frames, noise, length, *, strength=STRENGTH, floor=MASK_FLOOR):
    power = uniform_filter(np.abs(frames) ** 2, size=(3, 5), mode="nearest")
    ratio = power / np.maximum(noise, 1e-12)
    mask = np.sqrt(np.clip(1 - strength[:, None] / np.maximum(ratio, 1e-12), floor**2, 1))
    mask = uniform_filter(mask, size=(1, 3), mode="nearest")
    _, clean = istft(frames * mask, fs=RATE, nperseg=FFT_SIZE, noverlap=FFT_SIZE - HOP)
    return clean[:length]


def soft_limit(audio):
    threshold, ceiling = 10 ** (-4 / 20), 10 ** (-1 / 20)
    magnitude = np.abs(audio)
    excess = np.maximum(magnitude - threshold, 0)
    limited = np.minimum(magnitude, threshold) + (ceiling - threshold) * np.tanh(excess / (ceiling - threshold))
    return np.sign(audio) * limited


def frame_levels(audio):
    frame_samples = RATE // 20
    usable = len(audio) // frame_samples * frame_samples
    return np.sqrt(np.mean(audio[:usable].reshape(-1, frame_samples)**2, axis=1))


def estimate_noise_level(audio):
    levels = frame_levels(audio)
    return np.percentile(levels[round(NOISE_START * 20):round(NOISE_END * 20)], 90)


def enhance_recording(audio):
    filtered = sosfiltfilt(BANDPASS, audio)
    _, times, frames = spectrum(filtered)
    clean = denoise(frames, noise_power(times, frames), len(audio))
    levels = frame_levels(clean)[round((NOISE_END + 0.5) * 20):]
    speech_levels = levels[levels > max(2 * estimate_noise_level(clean), 0.001)]
    if speech_levels.size:
        clean *= min(TARGET_LEVEL / np.percentile(speech_levels, 60), 10)
    return soft_limit(clean)


class NoiseProfile(NamedTuple):
    power: np.ndarray
    reference_level: float
    speech_level: float


class LiveSpeechEnhancer:
    # 两次正向滤波提供和离线双向滤波相同的幅频响应。
    live_bandpass = np.concatenate((BANDPASS, BANDPASS))

    @classmethod
    def calibrate(cls, pcm):
        audio = sosfilt(cls.live_bandpass, pcm / 32768.0)
        _, times, frames = spectrum(audio)
        noise = noise_power(times, frames)
        reference = denoise(frames, noise, len(audio))
        clean = denoise(frames, noise, len(audio), strength=LIVE_STRENGTH, floor=LIVE_MASK_FLOOR)
        return NoiseProfile(noise, estimate_noise_level(reference), estimate_noise_level(clean))

    def __init__(self, profile, *, keyword_reference=False, neural=False):
        self.noise = profile.power
        self.keyword_reference = keyword_reference
        self.noise_level = profile.reference_level if keyword_reference else max(profile.speech_level, 0.0008)
        self.strength = STRENGTH if keyword_reference else LIVE_STRENGTH
        self.floor = MASK_FLOOR if keyword_reference else LIVE_MASK_FLOOR
        minimum_gain = 1 if keyword_reference else 1.2
        self.speech_gain = np.clip(10 ** (-31 / 20) / max(self.noise_level, 0.001), minimum_gain, 6)
        self.quiet_gain = np.clip(LIVE_QUIET_LEVEL / max(self.noise_level, 0.0008), minimum_gain, 6)
        self.applied_gain = self.quiet_gain
        self.speech_activity = 0.0
        self.levels = deque(maxlen=12)
        self.filtered_history = np.zeros(CONTEXT)
        self.filter_state = np.zeros((len(self.live_bandpass), 2))
        self.rnnoise = None
        self.neural_gain = 6.0
        if neural:
            from rnnoise_audio import RNNoiseStream, load_rnnoise
            library = load_rnnoise()
            if library is not None:
                self.rnnoise = RNNoiseStream(library)

    def _apply_gain(self, clean):
        level = np.sqrt(np.mean(clean**2))
        if self.keyword_reference:
            if level > max(2 * self.noise_level, 0.001):
                self.levels.append(level)
                target = min(TARGET_LEVEL / np.percentile(self.levels, 60), 10)
                self.speech_gain += 0.25 * (target - self.speech_gain)
            return soft_limit(clean * self.speech_gain)

        confidence = np.clip((level / self.noise_level - 1) / 0.22, 0, 1)
        if confidence >= 0.6:
            self.levels.append(level)
            target = min(LIVE_SPEECH_LEVEL / np.percentile(self.levels, 60), LIVE_MAX_GAIN)
            step = 0.35 if target < self.speech_gain else 0.33
            self.speech_gain += step * (target - self.speech_gain)
        # 在短暂停顿和辅音处缓慢回落，安静时逐步降回底噪增益。
        self.speech_activity = max(confidence, self.speech_activity * 0.90)
        target = self.quiet_gain + self.speech_activity * (self.speech_gain - self.quiet_gain)
        gain = self.applied_gain + (target - self.applied_gain) * GAIN_RAMP
        self.applied_gain = target
        return soft_limit(clean * gain)

    def _mix_neural(self, light):
        wet = self.rnnoise.take(len(light))
        wet_level = np.sqrt(np.mean(wet**2))
        previous_gain = self.neural_gain
        if self.speech_activity >= 0.65 and wet_level >= 0.0015:
            light_level = np.sqrt(np.mean(light**2))
            target = np.clip(light_level / wet_level, 1, LIVE_MAX_GAIN)
            self.neural_gain += 0.18 * (target - self.neural_gain)
        gain = previous_gain + (self.neural_gain - previous_gain) * GAIN_RAMP
        return soft_limit(RNNOISE_MIX * soft_limit(wet * gain) + (1 - RNNOISE_MIX) * light)

    def process(self, pcm):
        audio, self.filter_state = sosfilt(self.live_bandpass, pcm / 32768.0, zi=self.filter_state)
        if self.rnnoise is not None:
            self.rnnoise.feed(audio)
        history = np.concatenate((self.filtered_history, audio))
        output = []
        offset = 0
        # 保留两侧频谱上下文，每次只提交中部已经确定的 32 ms。
        while offset + 2 * CONTEXT + OUTPUT_BLOCK <= len(history):
            window = history[offset:offset + 2 * CONTEXT + OUTPUT_BLOCK]
            _, _, frames = spectrum(window)
            clean = denoise(frames, self.noise, len(window), strength=self.strength, floor=self.floor)
            light = self._apply_gain(clean[CONTEXT:CONTEXT + OUTPUT_BLOCK])
            output.append(self._mix_neural(light) if self.rnnoise is not None else light)
            offset += OUTPUT_BLOCK
        self.filtered_history = history[offset:]
        return np.concatenate(output) if output else np.empty(0)
