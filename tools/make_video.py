"""Assemble the draft 60 s submission video from captures/rec clips with ffmpeg.

  python3 tools/make_video.py [--out captures/video/draft.mp4]

Each segment: cut from a clip (prefer *_with_audio.mp4), scale to 1280x720@30, burn a caption band (PNG made with
Windows OpenCV - this ffmpeg build has no drawtext), normalise audio to 48 kHz stereo AAC; then concat.
Edit SEGMENTS to re-cut. Captions are pitch lines; keep them true.
"""
import json, os, subprocess, sys, argparse

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FF = os.path.expanduser("~/bin/ffmpeg") if os.path.exists(os.path.expanduser("~/bin/ffmpeg")) else "ffmpeg"
WINPY = "/mnt/c/Users/rammd/AppData/Local/Programs/Python/Python312/python.exe"
REC = os.path.join(HERE, "captures", "rec")
OUT_DIR = os.path.join(HERE, "captures", "video")

SEGMENTS = [  # folder, cam, start s, duration s, caption, audio ('clip' | 'drums112' | 'silent')
    ("20261129_143827_calib_touch2", "cam3", 0.5, 6.5, "New venue, no tape measure: it finds the table by touch", "clip"),
    ("20261129_143827_calib_touch2", "cam3", 30.5, 5.0, "Contact = position lag + load spike  ->  0.5 mm table plane", "clip"),
    ("20261129_142447_ladder1", "cam3", 0.0, 6.0, "An LLM asks for a known task: try the top level first", "clip"),
    ("20261129_142447_ladder1", "cam3", 66.5, 5.5, "Missed -> self-healing: look again, try another grip", "clip"),
    ("20261129_142447_ladder1", "cam3", 254.5, 6.5, "Task failed -> drop down a level, step by step", "clip"),
    ("20261129_142447_ladder1", "cam3", 380.5, 7.0, "Scored by cameras + sensors, not the LLM - and remembered", "clip"),
    ("20261129_144201_ladder2", "cam3", 52.0, 5.0, "Next time: solved at the top level, first try", "clip"),
    ("20261129_145200_victory", "cam3", 0.2, 9.0, "4 of 5 real runs succeed -> promoted to a trusted skill", "clip"),
    ("20261129_135521_dance2", "cam3", 21.0, 5.0, "It even hears the beat in a loud hall, and dances to it", "drums112"),
]
TITLE = ("LLM improvisations  ->  verified, repeatable robot skills",
         "self-calibrating harness  |  tool levels L0-L2  |  promote on success, fall back on failure  |  Hebbian RUA")


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"FAILED: {' '.join(cmd)}\n{r.stderr[-1500:]}")
    return r


def winpath(p):
    return subprocess.run(["wslpath", "-w", p], capture_output=True, text=True).stdout.strip()


def make_assets(tmp):
    """Caption PNGs + title PNG + 112 BPM drum WAV, rendered with Windows Python (OpenCV/numpy)."""
    spec = {"captions": [s[4] for s in SEGMENTS], "title": TITLE, "dir": winpath(tmp)}
    script = os.path.join(tmp, "assets.py")
    open(script, "w").write(r'''
import json, sys, os, numpy as np, cv2, wave
spec = json.load(open(sys.argv[1])); d = spec["dir"]
def band(text, path):
    img = np.zeros((720, 1280, 4), np.uint8)
    img[610:690, :, :3] = 0; img[610:690, :, 3] = 165
    scale = 1.0 if len(text) < 60 else 0.85
    (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, scale, 2)
    cv2.putText(img, text, ((1280 - w) // 2, 650 + h // 2), cv2.FONT_HERSHEY_DUPLEX, scale, (255, 255, 255, 255), 2, cv2.LINE_AA)
    cv2.imwrite(path, img)
for i, t in enumerate(spec["captions"]):
    band(t, os.path.join(d, f"cap{i}.png"))
img = np.full((720, 1280, 3), 18, np.uint8)
for j, (t, y, sc) in enumerate(((spec["title"][0], 330, 1.25), (spec["title"][1], 410, 0.62))):
    (w, h), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_DUPLEX, sc, 2)
    cv2.putText(img, t, ((1280 - w) // 2, y), cv2.FONT_HERSHEY_DUPLEX, sc, (255, 255, 255), 2, cv2.LINE_AA)
cv2.imwrite(os.path.join(d, "title.png"), img)
sr = 48000; secs = 12; bpm = 112; y = np.zeros(int(secs * sr)); beat = 60 / bpm
for k in range(int(secs / beat)):
    i = int(k * beat * sr); n = int(0.12 * sr); tt = np.arange(n) / sr
    c = np.sin(2 * np.pi * (120 * np.exp(-tt * 25)) * tt) * np.exp(-tt * 18); y[i:i + n] += c[:len(y[i:i + n])]
y = (y / np.abs(y).max() * 0.8 * 32767).astype(np.int16)
with wave.open(os.path.join(d, "drums112.wav"), "wb") as w:
    w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr); w.writeframes(y.tobytes())
''')
    sp = os.path.join(tmp, "spec.json"); json.dump(spec, open(sp, "w"))
    run([WINPY, winpath(script), winpath(sp)])


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.join(OUT_DIR, "draft.mp4"))
    a = ap.parse_args()
    tmp = os.path.join(OUT_DIR, "_parts"); os.makedirs(tmp, exist_ok=True)
    make_assets(tmp)
    parts = []
    vf = "scale=1280:720,fps=30,format=yuv420p"
    for i, (folder, cam, ss, dur, cap, audio) in enumerate(SEGMENTS):
        d = os.path.join(REC, folder)
        src = os.path.join(d, f"{cam}_with_audio.mp4")
        has_audio = os.path.exists(src) and audio == "clip"
        if not os.path.exists(src):
            src = os.path.join(d, f"{cam}.mp4")
        out = os.path.join(tmp, f"part{i:02d}.mp4")
        cmd = [FF, "-y", "-ss", str(ss), "-t", str(dur), "-i", src, "-i", os.path.join(tmp, f"cap{i}.png")]
        if audio == "drums112":
            cmd += ["-i", os.path.join(tmp, "drums112.wav")]
        elif not has_audio:
            cmd += ["-f", "lavfi", "-t", str(dur), "-i", "anullsrc=r=48000:cl=stereo"]
        cmd += ["-filter_complex", f"[0:v]{vf}[v0];[v0][1:v]overlay=0:0[v]", "-map", "[v]"]
        cmd += ["-map", "0:a" if has_audio else "2:a"]
        cmd += ["-t", str(dur), "-c:v", "libx264", "-preset", "veryfast", "-crf", "21", "-c:a", "aac", "-ar", "48000",
                "-ac", "2", "-b:a", "160k", out]
        run(cmd); parts.append(out); print("segment", i, folder, ss, dur, "->", os.path.basename(out), flush=True)
    title = os.path.join(tmp, "part99.mp4")
    run([FF, "-y", "-loop", "1", "-t", "4", "-i", os.path.join(tmp, "title.png"), "-f", "lavfi", "-t", "4", "-i",
         "anullsrc=r=48000:cl=stereo", "-vf", vf, "-c:v", "libx264", "-preset", "veryfast", "-crf", "21", "-c:a", "aac",
         "-ar", "48000", "-ac", "2", "-shortest", title])
    parts.append(title)
    lst = os.path.join(tmp, "list.txt"); open(lst, "w").write("".join(f"file '{p}'\n" for p in parts))
    run([FF, "-y", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", a.out])
    r = run([os.path.join(os.path.dirname(FF), "ffprobe") if os.path.exists(os.path.join(os.path.dirname(FF), "ffprobe")) else "ffprobe",
             "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", a.out])
    print("VIDEO", a.out, "duration", r.stdout.strip(), "s")


if __name__ == "__main__":
    main()
