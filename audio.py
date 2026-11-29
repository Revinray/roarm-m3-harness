"""Webcam microphones: record, loudness, tempo (BPM) estimate. Windows Python (sounddevice)."""
import os, time, wave
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CAPS = os.path.join(HERE, "captures", "audio")


def _device(name_hint="Web Camera"):
    import sounddevice as sd
    for i, d in enumerate(sd.query_devices()):
        if d["max_input_channels"] > 0 and name_hint in d["name"] \
                and sd.query_hostapis(d["hostapi"])["name"] == "Windows WASAPI":
            return i, int(d["default_samplerate"])
    d = sd.query_devices(kind="input"); return None, int(d["default_samplerate"])


def _mics(name_hint="Web Camera"):
    import sounddevice as sd
    return [(i, int(d["default_samplerate"])) for i, d in enumerate(sd.query_devices())
            if d["max_input_channels"] > 0 and name_hint in d["name"]
            and sd.query_hostapis(d["hostapi"])["name"] == "Windows WASAPI"]


def loudest_mic(probe_s=0.6, name_hint="Web Camera"):
    """Pick the webcam mic that currently hears the most (e.g. the one nearest the speaker)."""
    import sounddevice as sd
    best = None
    for i, sr in _mics(name_hint):
        try:
            x = sd.rec(int(probe_s * sr), samplerate=sr, channels=1, device=i, blocking=True)[:, 0]
            r = float(np.sqrt((x ** 2).mean()))
            if best is None or r > best[2]: best = (i, sr, r)
        except Exception:
            continue
    return (best[0], best[1]) if best else _device(name_hint)


def record(seconds=5.0, name_hint="Web Camera", device=None):
    import sounddevice as sd
    dev, sr = device if device else loudest_mic(name_hint=name_hint)
    x = sd.rec(int(float(seconds) * sr), samplerate=sr, channels=1, device=dev, blocking=True)[:, 0]
    os.makedirs(CAPS, exist_ok=True)
    path = os.path.join(CAPS, time.strftime("listen_%H%M%S.wav"))
    with wave.open(path, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype(np.int16).tobytes())
    return x, sr, path


def tempo(x, sr, lo=60, hi=180):
    """BPM from onset-strength autocorrelation (spectral flux on ~23 ms frames)."""
    hop = int(sr * 0.0116); win = hop * 2
    n = (len(x) - win) // hop
    if n < 50: return None, 0.0
    frames = np.stack([x[i * hop:i * hop + win] * np.hanning(win) for i in range(n)])
    mag = np.abs(np.fft.rfft(frames, axis=1))
    flux = np.maximum(np.diff(np.log1p(mag), axis=0), 0).sum(1)
    flux = flux - flux.mean()
    ac = np.correlate(flux, flux, "full")[len(flux) - 1:]
    fps = sr / hop
    lags = np.arange(int(fps * 60 / hi), int(fps * 60 / lo) + 1)
    if lags[-1] >= len(ac): return None, 0.0
    k = lags[np.argmax(ac[lags])]
    conf = float(ac[k] / (ac[0] + 1e-9))
    return round(60.0 * fps / k, 1), round(conf, 3)


def bass(x, sr, lo=40.0, hi=180.0):
    """Keep only the kick-drum band: in a loud hall, voices swamp the raw signal (venue test: raw 66-157 BPM at
    conf ~0.1, bass band 112.6 BPM on all 3 mics at conf up to 0.48 for a 112 BPM track)."""
    X = np.fft.rfft(x); f = np.fft.rfftfreq(len(x), 1.0 / sr)
    X[(f < lo) | (f > hi)] = 0
    return np.fft.irfft(X, len(x))


def listen(seconds=5.0):
    x, sr, path = record(seconds)
    rms = float(np.sqrt((x ** 2).mean()))
    b_raw, c_raw = tempo(x, sr)
    b_bass, c_bass = tempo(bass(x, sr), sr)
    bpm, conf, band = (b_bass, c_bass, "bass") if (c_bass or 0) >= (c_raw or 0) else (b_raw, c_raw, "raw")
    return {"path": path, "seconds": float(seconds), "rms": round(rms, 4),
            "loudness_db": round(20 * np.log10(rms + 1e-9), 1),
            "tempo_bpm": bpm, "tempo_confidence": conf,
            "music_likely": bool(bpm and conf > 0.15 and rms > 0.01), "tempo_band": band,
            "tempo_raw": [b_raw, c_raw], "tempo_bass": [b_bass, c_bass]}
