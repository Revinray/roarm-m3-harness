"""Play a test beat in its own process: python play_beat.py <bpm> <secs> <clicks|drums>"""
import sys, numpy as np, sounddevice as sd
bpm, secs, kind = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3]
sr = 48000; y = np.zeros(int(secs * sr)); beat = 60 / bpm
for k in range(int(secs / beat)):
    i = int(k * beat * sr)
    if kind == "clicks":
        n = int(0.04 * sr); tt = np.arange(n) / sr; c = np.sin(2 * np.pi * 3000 * tt) * np.exp(-tt * 80)
    else:
        n = int(0.12 * sr); tt = np.arange(n) / sr; c = np.sin(2 * np.pi * (120 * np.exp(-tt * 25)) * tt) * np.exp(-tt * 18)
    y[i:i + n] += c[:len(y[i:i + n])]
sd.play((y / np.abs(y).max() * 0.95).astype(np.float32), sr, blocking=True)
