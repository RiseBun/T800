"""给 16 kHz 收音流连续使用 48 kHz 的 RNNoise。"""

import ctypes
from functools import lru_cache
from pathlib import Path
from weakref import finalize

import numpy as np
from scipy.signal import firwin, lfilter


def _resolve_rnnoise_library() -> Path:
    candidates = [
        Path.home() / ".local" / "lib" / "libxiaobai-rnnoise.so",
        Path.home() / "libxiaobai-rnnoise.so",
        Path(__file__).resolve().parent / "libxiaobai-rnnoise.so",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return candidates[0]


LIBRARY_PATH = _resolve_rnnoise_library()
FRAME_SIZE = 480
RESAMPLE_RATIO = 3
INPUT_FRAME = FRAME_SIZE // RESAMPLE_RATIO
# 两个 RNNoise 帧，加上两个 61 点 FIR 的总群延迟。
DELAY = (2 * FRAME_SIZE + 60) // RESAMPLE_RATIO
RESAMPLE_FILTER = firwin(61, 1 / RESAMPLE_RATIO, window=("kaiser", 5))
INTERPOLATE_FILTER = RESAMPLE_FILTER * RESAMPLE_RATIO
FLOAT_POINTER = ctypes.POINTER(ctypes.c_float)


@lru_cache(maxsize=1)
def load_rnnoise():
    try:
        library = ctypes.CDLL(str(LIBRARY_PATH))
        library.rnnoise_create.argtypes = [ctypes.c_void_p]
        library.rnnoise_create.restype = ctypes.c_void_p
        library.rnnoise_destroy.argtypes = [ctypes.c_void_p]
        library.rnnoise_destroy.restype = None
        library.rnnoise_get_frame_size.argtypes = []
        library.rnnoise_get_frame_size.restype = ctypes.c_int
        library.rnnoise_process_frame.argtypes = [ctypes.c_void_p, FLOAT_POINTER, FLOAT_POINTER]
        library.rnnoise_process_frame.restype = ctypes.c_float
        if library.rnnoise_get_frame_size() == FRAME_SIZE:
            return library
    except (AttributeError, OSError):
        return None
    return None


class RNNoiseStream:
    def __init__(self, library):
        self.library = library
        self.state = library.rnnoise_create(None)
        if not self.state:
            raise RuntimeError("无法初始化 RNNoise。")
        finalize(self, library.rnnoise_destroy, self.state)
        self.interpolation_state = np.zeros(len(RESAMPLE_FILTER) - 1)
        self.decimation_state = np.zeros(len(RESAMPLE_FILTER) - 1)
        self.pending = np.empty(0)
        self.ready = np.empty(0)
        self.delay = DELAY
        self.expanded = np.zeros(FRAME_SIZE)
        self.filtered = np.empty(FRAME_SIZE, dtype=np.float32)

    def feed(self, audio):
        samples = np.concatenate((self.pending, audio))
        usable = len(samples) // INPUT_FRAME * INPUT_FRAME
        blocks = []
        for index in range(0, usable, INPUT_FRAME):
            self.expanded[::RESAMPLE_RATIO] = samples[index:index + INPUT_FRAME] * 32768
            upsampled, self.interpolation_state = lfilter(
                INTERPOLATE_FILTER, [1], self.expanded, zi=self.interpolation_state)
            upsampled = upsampled.astype(np.float32)
            self.library.rnnoise_process_frame(
                self.state, self.filtered.ctypes.data_as(FLOAT_POINTER),
                upsampled.ctypes.data_as(FLOAT_POINTER))
            filtered, self.decimation_state = lfilter(
                RESAMPLE_FILTER, [1], self.filtered, zi=self.decimation_state)
            output = filtered[::RESAMPLE_RATIO] / 32768
            skipped = min(self.delay, len(output))
            self.delay -= skipped
            blocks.append(output[skipped:])
        self.pending = samples[usable:]
        if blocks:
            self.ready = np.concatenate([self.ready, *blocks])

    def take(self, count):
        if len(self.ready) < count:
            raise RuntimeError("RNNoise 输出与实时收音不同步。")
        audio = self.ready[:count]
        self.ready = self.ready[count:]
        return audio
