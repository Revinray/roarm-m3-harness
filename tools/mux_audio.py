#!/usr/bin/env python3
"""Lay the robot's own audio (say / narrate / music, logged by audiolog.py) over a silent camhub recording.

  python3 tools/mux_audio.py captures/rec/<YYYYmmdd_HHMMSS>_<tag> [--cam cam3] [--out file.mp4] [--h264]

For each cam*.mp4 (or just --cam) writes <cam>_audio.wav (the mixed track) and <cam>_with_audio.mp4 next to it.
Recording start = markers.jsonl (t - since_rec_s) if present, else the dir name (Asia/Singapore local time).
Needs ffmpeg (PATH, ~/bin, or pip imageio-ffmpeg). numpy is used if available, else a pure-Python mixer.
"""
import argparse, array, glob, json, os, re, shutil, subprocess, sys, wave
from datetime import datetime, timedelta, timezone

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVENTS = os.path.join(ROOT, "captures", "audio_log", "events.jsonl")
SR = 48000


def find_ffmpeg():
    for c in (shutil.which("ffmpeg"), os.path.expanduser("~/bin/ffmpeg")):
        if c and os.path.exists(c):
            return c
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        sys.exit("mux_audio: no ffmpeg found (install it or `pip install imageio-ffmpeg`)")


def video_duration(ff, mp4):
    probe = os.path.join(os.path.dirname(ff), "ffprobe" + (".exe" if ff.endswith(".exe") else ""))
    if os.path.exists(probe):
        r = subprocess.run([probe, "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", mp4],
                           capture_output=True, text=True)
        try:
            return float(r.stdout.strip())
        except ValueError:
            pass
    r = subprocess.run([ff, "-i", mp4], capture_output=True, text=True)
    m = re.search(r"Duration: (\d+):(\d+):([\d.]+)", r.stderr)
    if not m:
        raise RuntimeError(f"cannot read duration of {mp4}")
    return int(m[1]) * 3600 + int(m[2]) * 60 + float(m[3])


def rec_start(rec_dir):
    mk = os.path.join(rec_dir, "markers.jsonl")
    starts = []
    if os.path.exists(mk):
        for line in open(mk, encoding="utf-8"):
            try:
                m = json.loads(line)
                if m.get("since_rec_s") is not None:
                    starts.append(float(m["t"]) - float(m["since_rec_s"]))
            except Exception:
                pass
    if starts:
        starts.sort()
        return starts[len(starts) // 2], "markers.jsonl"
    stamp = re.match(r"(\d{8}_\d{6})", os.path.basename(os.path.normpath(rec_dir)))
    if not stamp:
        sys.exit(f"mux_audio: cannot get start time for {rec_dir} (no markers, dir name not YYYYmmdd_HHMMSS)")
    sgt = timezone(timedelta(hours=8))                       # Asia/Singapore, no DST
    return datetime.strptime(stamp[1], "%Y%m%d_%H%M%S").replace(tzinfo=sgt).timestamp(), "dir name (1 s resolution)"


def load_events():
    out = []
    if os.path.exists(EVENTS):
        for line in open(EVENTS, encoding="utf-8"):
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def wav_path(p):
    p = p.replace("\\", "/")
    if "/home/" in p and not os.path.exists(p):
        p = "/home/" + p.split("/home/", 1)[1]
    return p if os.path.isabs(p) else os.path.join(ROOT, p)


def wav_seconds(p):
    try:
        with wave.open(wav_path(p)) as w:
            return w.getnframes() / float(w.getframerate())
    except Exception:
        return 0.0


def decode(ff, path):
    """Any audio file -> mono float32 samples at 48 kHz (ffmpeg does the resampling)."""
    r = subprocess.run([ff, "-v", "error", "-i", path, "-ac", "1", "-ar", str(SR), "-f", "f32le", "-"],
                       capture_output=True, check=True)
    a = array.array("f"); a.frombytes(r.stdout[: len(r.stdout) // 4 * 4])
    return a


def mix(ff, events, t0, n_total, scale):
    try:
        import numpy as np
    except ImportError:
        np = None
    track = np.zeros(n_total, np.float32) if np is not None else array.array("f", bytes(4 * n_total))
    for ev in events:
        s = decode(ff, wav_path(ev["wav"]))
        i0 = int(round((ev["t"] - t0) * scale * SR))
        if i0 >= n_total or i0 + len(s) <= 0:
            continue
        a, b = max(0, -i0), min(len(s), n_total - i0)
        if np is not None:
            track[i0 + a:i0 + b] += np.frombuffer(s, np.float32)[a:b]
        else:
            for k in range(a, b):
                track[i0 + k] += s[k]
    peak = float(np.abs(track).max()) if np is not None else max((abs(x) for x in track), default=0.0)
    g = 0.9 / peak if peak > 0 else 1.0
    if np is not None:
        pcm = (np.clip(track * g, -1, 1) * 32767).astype("<i2").tobytes()
    else:
        pcm = array.array("h", (int(max(-1.0, min(1.0, x * g)) * 32767) for x in track))
        if sys.byteorder == "big":
            pcm.byteswap()
        pcm = pcm.tobytes()
    return pcm, peak


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec_dir")
    ap.add_argument("--cam", help="e.g. cam3 (default: every cam*.mp4 in the dir)")
    ap.add_argument("--out", help="output mp4 (only with a single cam)")
    ap.add_argument("--h264", action="store_true", help="re-encode video to H.264 (plays everywhere; default copies mp4v)")
    ap.add_argument("--no-scale", action="store_true",
                    help="don't stretch offsets when the video's duration differs from the wall-clock recording time")
    a = ap.parse_args()
    ff = find_ffmpeg()
    rec = os.path.abspath(a.rec_dir)
    cams = [os.path.join(rec, a.cam if a.cam.endswith(".mp4") else a.cam + ".mp4")] if a.cam else \
        sorted(p for p in glob.glob(os.path.join(rec, "cam*.mp4")) if "_with_audio" not in p)
    if not cams or not all(os.path.exists(c) for c in cams):
        sys.exit(f"mux_audio: no matching cam*.mp4 in {rec}")
    if a.out and len(cams) > 1:
        sys.exit("mux_audio: --out needs --cam")
    t0, src = rec_start(rec)
    if src.startswith("dir"):
        guess = os.path.getmtime(cams[0]) - video_duration(ff, cams[0])
        if t0 - 0.5 <= guess <= t0 + 1.5:
            t0, src = guess, "mp4 mtime - duration (dir name agrees)"
    print(f"recording start {datetime.fromtimestamp(t0).isoformat(timespec='milliseconds')} (from {src})")
    all_ev = [e for e in load_events() if "t" in e and e.get("wav") and os.path.exists(wav_path(e["wav"]))]
    made = []
    for mp4 in cams:
        name = os.path.splitext(os.path.basename(mp4))[0]
        dur = video_duration(ff, mp4)
        wall = os.path.getmtime(mp4) - t0                   # file is last written when recording stops
        scale = 1.0
        if not a.no_scale and wall > 1 and abs(dur / wall - 1) > 0.03:
            scale = dur / wall
        evs = [e for e in all_ev if e["t"] + wav_seconds(e["wav"]) > t0 and (e["t"] - t0) * scale < dur]
        print(f"{name}: video {dur:.2f} s, wall {wall:.2f} s, offset scale {scale:.3f}, {len(evs)} audio event(s)")
        if not evs:
            print(f"  {name}: no logged say/narrate/music inside this recording -> skipped (nothing to overlay)")
            continue
        for e in evs:
            print(f"  +{(e['t'] - t0) * scale:7.2f} s  {e.get('kind'):8s} {e.get('text') or e.get('bpm', '')}")
        pcm, peak = mix(ff, evs, t0, int(dur * SR), scale)
        track = os.path.join(rec, f"{name}_audio.wav")
        with wave.open(track, "wb") as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR); w.writeframes(pcm)
        out = os.path.abspath(a.out) if a.out else os.path.join(rec, f"{name}_with_audio.mp4")
        vcodec = ["-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p"] if a.h264 else ["-c:v", "copy"]
        subprocess.run([ff, "-y", "-v", "error", "-i", mp4, "-i", track, "-map", "0:v:0", "-map", "1:a:0", *vcodec,
                        "-c:a", "aac", "-b:a", "192k", "-t", f"{dur:.3f}", "-movflags", "+faststart", out], check=True)
        print(f"  -> {out}  (track {track}, peak {peak:.2f} normalised to 0.9)")
        made.append(out)
    if not made:
        print("mux_audio: nothing produced (no audio events in the recording window).")


if __name__ == "__main__":
    main()
