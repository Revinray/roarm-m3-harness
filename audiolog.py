"""Audio overlay log: everything the robot says / plays is also written to a WAV under captures/audio_log/
with a wall-clock start time in captures/audio_log/events.jsonl, so tools/mux_audio.py can lay a clean
soundtrack over the (silent) camhub recordings. Works from Windows Python and from WSL python.
Every function here is best-effort: callers must never fail because logging failed."""
import json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(HERE, "captures", "audio_log")
EVENTS = os.path.join(LOG_DIR, "events.jsonl")


def _winpath(p):
    """Path as PowerShell/.NET on Windows sees it (UNC \\\\wsl.localhost\\... when running in WSL)."""
    if sys.platform.startswith("win"):
        return p
    try:
        return subprocess.run(["wslpath", "-w", p], capture_output=True, text=True, timeout=5).stdout.strip() or p
    except Exception:
        return p


def new_wav(kind):
    """-> (abs path, path relative to repo) for a fresh captures/audio_log/<unix_ms>_<kind>.wav"""
    os.makedirs(LOG_DIR, exist_ok=True)
    name = f"{int(time.time() * 1000)}_{kind}.wav"
    return os.path.join(LOG_DIR, name), "captures/audio_log/" + name


def log_event(**ev):
    try:
        os.makedirs(LOG_DIR, exist_ok=True)
        with open(EVENTS, "a", encoding="utf-8") as f:
            f.write(json.dumps(ev) + "\n")
    except Exception:
        pass


def speech_ps(text, volume, kind, rate=1):
    """PowerShell script that (1) renders `text` to a WAV at Volume 100, (2) prints the unix-ms time,
    (3) speaks it live at `volume`. Returns (ps_script, meta); meta is None if logging can't be set up
    (the script then just speaks, exactly as before)."""
    t = str(text).replace("'", " ")
    speak = f"$s.Rate = {rate}; $s.Volume = {volume}; $s.Speak('{t}')"
    head = "Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
    try:
        absp, rel = new_wav(kind)
        wp = _winpath(absp).replace("'", "''")
        ps = (head + f"try {{ $s.Rate = {rate}; $s.Volume = 100; $s.SetOutputToWaveFile('{wp}'); $s.Speak('{t}') }} catch {{}}; "
              "$s.SetOutputToDefaultAudioDevice(); "
              "Write-Output ('T0=' + [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()); " + speak)
        return ps, {"kind": kind, "text": t, "abs": absp, "wav": rel, "t_py": time.time()}
    except Exception:
        return head + speak, None


def finish_speech(meta, stdout):
    """Append the event for a speech_ps() run once PowerShell has exited."""
    if not meta:
        return
    try:
        if not os.path.exists(meta["abs"]) or os.path.getsize(meta["abs"]) < 100:
            return
        t = meta["t_py"]
        for line in (stdout or "").splitlines():
            if line.strip().startswith("T0="):
                t = int(line.strip()[3:]) / 1000.0
        log_event(t=t, kind=meta["kind"], text=meta["text"], wav=meta["wav"])
    except Exception:
        pass


def write_wav(path, y, sr):
    """Float array (-1..1) -> 16-bit mono WAV (stdlib wave; y may be a numpy array)."""
    import wave, numpy as np
    pcm = (np.clip(np.asarray(y, dtype=np.float32), -1, 1) * 32767).astype("<i2").tobytes()
    with wave.open(path, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(int(sr)); w.writeframes(pcm)
