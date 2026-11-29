"""Self-explaining 60 s pitch: one cube, one story. Runs under Windows Python; renders frames + voice-over, then muxes.
Every number on screen comes from logs/server_calls.jsonl (runs 14:24-14:52). Sped-up footage is labelled."""
import os, sys, math, wave, subprocess, numpy as np, cv2
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); REC = os.path.join(HERE, "captures", "rec")
OUT = os.path.join(HERE, "captures", "video", "_v2"); os.makedirs(OUT, exist_ok=True)
W, H, FPS, SR = 1280, 720, 30, 48000
BG, FG, DIM, OK, BAD, ACC = (24, 20, 18), (245, 245, 245), (135, 130, 125), (120, 205, 90), (90, 95, 235), (235, 175, 70)
F = cv2.FONT_HERSHEY_DUPLEX
L1, L2, CAL, D2 = "20261129_142447_ladder1", "20261129_144201_ladder2", "20261129_143827_calib_touch2", "20261129_135521_dance2"
CR3, CR2 = (430, 130, 800, 450), (120, 20, 800, 450)
ease = lambda u: 0.5 - 0.5 * math.cos(math.pi * min(1, max(0, u)))
def text(im, s, x, y, sc=1.0, c=FG, th=2, center=True):
    (w, h), _ = cv2.getTextSize(s, F, sc, th); cv2.putText(im, s, (int(x - w / 2) if center else int(x), int(y)), F, sc, c, th, cv2.LINE_AA)
def box(im, x, y, w, h, c, label, on=True, sc=.8):
    cv2.rectangle(im, (int(x), int(y)), (int(x + w), int(y + h)), c if on else (60, 56, 52), -1 if on else 2, cv2.LINE_AA)
    text(im, label, x + w / 2, y + h / 2 + 9, sc, (20, 20, 20) if on else DIM)
class Clip:
    def __init__(s, d, cam, crop, t0, speed=1): s.p = os.path.join(REC, d, cam + ".mp4"); s.crop, s.t0, s.speed, s.c, s.k = crop, t0, speed, None, -1
    def at(s, t):
        if s.c is None: s.c = cv2.VideoCapture(s.p); s.fps = s.c.get(5) or 30; s.k = int(s.t0 * s.fps); s.c.set(1, s.k); _, s.f = s.c.read()
        want = int((s.t0 + t * s.speed) * s.fps)
        while s.k < want:
            ok, f = s.c.read(); s.k += 1
            if not ok: break
            s.f = f
        x, y, w, h = s.crop; f = cv2.resize(s.f[y:y + h, x:x + w], (W, H), interpolation=cv2.INTER_CUBIC)
        f = (np.power(f / 255.0, 1 / 1.22) * 1.08 * 255).clip(0, 255).astype(np.uint8)
        if s.speed != 1: cv2.rectangle(f, (W - 130, 24), (W - 24, 70), (0, 0, 0), -1); text(f, f"{s.speed:g}x", W - 77, 57, .9)
        return f
def cap(f, s, c=FG):
    o = f.copy(); cv2.rectangle(o, (0, H - 110), (W, H), (0, 0, 0), -1); f = cv2.addWeighted(o, .62, f, .38, 0); text(f, s, W / 2, H - 45, 1.05, c); return f
def blank(): return np.full((H, W, 3), BG, np.uint8)
def footage(clips, s, c=FG):
    def fn(t, d):
        n = len(clips); i = min(n - 1, int(t / d * n)); return cap(clips[i].at(t - i * d / n), s, c)
    return fn
def s_problem(t, d):
    im = blank(); text(im, "Ask an LLM to use a robot: it improvises.", W / 2, 130, 1.2)
    for i in range(5):
        u = ease((t - .5 - i * .55) / .5)
        if u <= 0: continue
        x = 190 + i * 225; y = 360 + (1 - u) * 60
        cv2.circle(im, (x, int(y)), 62, BAD, 3, cv2.LINE_AA); a = -math.pi / 2 + (t * 2.2) % (2 * math.pi)
        cv2.line(im, (x, int(y)), (int(x + 42 * math.cos(a)), int(y + 42 * math.sin(a))), FG, 3, cv2.LINE_AA); text(im, f"try {i + 1}", x, y + 110, .8, DIM)
        if t > d * .62: fade = ease((t - d * .62) / .9); cv2.circle(im, (x, int(y)), 70, BG, -1) if fade > .2 + i * .15 else None
    if t > d * .6: text(im, "Slow. And nothing is kept.", W / 2, 600, 1.3, BAD)
    return im
def s_loop(t, d):
    im = blank(); text(im, "The idea: a loop that keeps what works", W / 2, 90, 1.2)
    P = [(330, 250, "LLM plans", ACC), (950, 250, "arm tries", FG), (950, 510, "code measures", OK), (330, 510, "keep what works", OK)]
    for i, (x, y, l, c) in enumerate(P):
        if t > .4 + i * .7: box(im, x - 150, y - 48, 300, 96, c, l)
    if t > 3.2:
        u = ((t - 3.2) / 2.6) % 1 * 4; i = int(u); a, b = P[i], P[(i + 1) % 4]; e = ease(u - i)
        cv2.circle(im, (int(a[0] + (b[0] - a[0]) * e), int(a[1] + (b[1] - a[1]) * e)), 20, (60, 200, 255), -1, cv2.LINE_AA)
    if t > 2.2: text(im, "cameras  +  touch  +  motor load", W / 2, 655, .9, DIM)
    return im
def s_ladder(t, d):
    im = blank(); text(im, "Start at the top. Fail? Drop a level.", W / 2, 90, 1.2)
    R = [("TASK", "move the cube"), ("SKILLS", "find / pick / place"), ("PRIMITIVES", "LLM composes moves")]
    step = 0 if t < d * .42 else 1
    for i, (a, b) in enumerate(R):
        y = 170 + i * 165; on = i == step; box(im, 260, y, 760, 120, OK if on and step == 1 else ACC, "", on); col = (20, 20, 20) if on else DIM
        text(im, a, 400, y + 72, .95, col); text(im, b, 770, y + 72, .85, col)
    y0, y1 = 230, 395; u = ease((t - d * .42) / .8); cv2.circle(im, (190, int(y0 + (y1 - y0) * u)), 24, (60, 200, 255), -1, cv2.LINE_AA)
    if d * .25 < t < d * .5: text(im, "X  missed", 1140, 240, .9, BAD)
    if t > d * .6: text(im, "look again,", 1150, 385, .75, OK); text(im, "new grip", 1150, 420, .75, OK)
    return im
def s_time(t, d):
    im = blank(); text(im, "It keeps the grip that worked.", W / 2, 100, 1.2); full = 900
    for i, (l, secs, c) in enumerate((("run 1", 459, BAD), ("run 2", 123, OK))):
        y = 240 + i * 165; u = ease((t - .5 - i * 1.6) / 1.6); v = secs * u
        text(im, l, 130, y + 55, 1, FG); cv2.rectangle(im, (230, y), (230 + int(full * v / 459), y + 80), c, -1)
        if u > 0: text(im, f"{int(v) // 60}:{int(v) % 60:02d}", 270 + int(full * v / 459) if i else 620, y + 55, 1.2, FG if i else (20, 20, 20), 2, bool(not i))
    text(im, "move_cube, two real runs", W / 2, 655, .72, DIM); return im
def s_score(t, d):
    im = blank(); text(im, "And the score stays honest.", W / 2, 100, 1.2)
    for r, (l, n, y) in enumerate((("lifted", 5, 240), ("placed within 3 cm", 2, 380))):
        text(im, l, 120, y + 15, .95, FG, 2, False)
        for i in range(5):
            if t > .4 + r * 1.2 + i * .18: cv2.circle(im, (640 + i * 115, y), 38, OK if i < n else (70, 65, 62), -1, cv2.LINE_AA)
        if t > 1.5 + r * 1.2: text(im, f"{n}/5", 1215, y + 15, 1)
    text(im, "one session; across today, 5 of 10 logged pick calls lifted", W / 2, 665, .75, DIM)
    if t > d * .58: box(im, 350, 500, 580, 110, BAD, "GATE: not trusted yet", True, 1.05)
    return im
def s_end(t, d):
    im = blank()
    for i, s in enumerate(("Improvise.", "Measure.", "Keep what works.")):
        if t > i * .75: text(im, s, W / 2, 250 + i * 95, 1.7, (FG, FG, OK)[i])
    if t > 2.4: text(im, "A self-teaching harness for LLM-driven robots, on Hebbian RUA", W / 2, 610, .85, DIM)
    return im
LC = "20261129_154312_learn_cameras"; FULL = (0, 0, 1280, 720)
def s_ask(t, d):
    im = blank(); text(im, "Example: teach it something new", W / 2, 85, 1.2)
    q = "Learn: point at each camera and say hello."; n = int(len(q) * min(1, t / 2.6))
    cv2.rectangle(im, (190, 135), (1090, 215), (52, 46, 42), -1); text(im, q[:n] + ("_" if int(t * 3) % 2 else ""), 220, 186, .95, ACC, 2, False)
    text(im, "tools the LLM strings together", W / 2, 300, .8, DIM)
    T5 = ["point_at_camera", "say", "point_at_camera", "say", "home"]; X = [60, 345, 480, 765, 900]; WW = [265, 115, 265, 115, 160]
    off = 70
    for i, l in enumerate(T5):
        u = ease((t - 3 - i * .5) / .45)
        if u <= 0: continue
        box(im, X[i] + off, 350 + 130 * (1 - u), WW[i], 88, OK, l, True, .72)
    if t > 5.8: text(im, "=  find_cameras", W / 2, 560, 1.5, FG)
    if t > 6.2: text(im, "status: candidate", W / 2, 620, .9, DIM)
    return im
_tri = [Clip(LC, "cam3", FULL, t0, 9) for t0 in (109, 192, 252)]
def s_practice(t, d):
    im = blank(); text(im, "Practise 3x on the real arm. Code scores every step.", W / 2, 85, 1.1)
    for i, c in enumerate(_tri):
        f = c.at(min(t, 5.2)); f = cv2.resize(f, (400, 225)); x = 25 + i * 415; im[170:395, x:x + 400] = f
        text(im, f"run {i + 1}", x + 200, 440, .9, DIM)
        if t > 2.2 + i * 1.1: box(im, x + 90, 475, 220, 80, OK, "PASS", True, 1.2)
    return im
_vic = Clip(LC, "cam3", FULL, 307, 2)
def s_trusted(t, d):
    f = _vic.at(t); f = cap(f, '"I have learned find cameras!"', OK)
    u = ease((t - .5) / .5)
    if u > 0:
        o = f.copy(); w = int(520 * u); cv2.rectangle(o, (640 - w // 2, 60), (640 + w // 2, 160), OK, -1); f = cv2.addWeighted(o, .9, f, .1, 0)
        if u > .9: text(f, "TRUSTED  3/3", 640, 125, 1.5, (20, 20, 20), 3)
    return f
DG = "20261129_DG"
DG = sorted(d for d in os.listdir(REC) if d.endswith("dance_generalise"))[-1]
import json
BESTJ = json.load(open(os.path.join(HERE, "logs", "dance_best.json")))["all"]
def s_dsearch(t, d):
    im = blank(); text(im, "Next skill: dance, fast and smooth", W / 2, 80, 1.2); text(im, "motor sensors score speed, smoothness, tracking, stalls", W / 2, 130, .8, DIM)
    b = max(x["score"] for x in BESTJ)
    for i, x in enumerate(BESTJ):
        u = ease((t - 1 - i * .6) / .6); y = 180 + i * 62; best = i == [z["score"] for z in BESTJ].index(b); won = best and t > d * .72
        if u <= 0: continue
        text(im, f"way {i + 1}", 120, y + 34, .8, FG); cv2.rectangle(im, (210, y), (210 + int(820 * x["score"] / 100 * u), y + 46), OK if won else (BAD if x["score"] < 50 else ACC), -1)
        text(im, f"{x['score'] * u:.0f}", 265 + int(820 * x["score"] / 100 * u), y + 34, .9)
        if won: text(im, "KEEP", 1190, y + 34, 1, OK)
    return im
def s_skills(t, d):
    im = blank(); text(im, "One harness. What it can do so far:", W / 2, 110, 1.2)
    for i, (a, b) in enumerate((("find_cameras", "learned by an LLM, trusted"), ("dance to music", "tuned by sensors, 4 heard tempos"), ("pick + dance", "skills chained on the real arm"), ("find the table", "by touch"), ("listen and talk", "in a loud hall"))):
        u = ease((t - .3 - i * .55) / .4)
        if u > 0: y = 175 + i * 98; box(im, 170 - 60 * (1 - u), y, 400, 76, OK if i < 2 else ACC, a, True, .9); text(im, b, 610, y + 48, .85, FG, 2, False)
    return im
TD = "20261129_163451_take_dance"
SC = [("A language model drives a robot arm. It misses.", footage([Clip("20261129_150906_gemini_rua", "cam3", CR3, 48, 10)], "Gemini drives the arm through Hebbian RUA. It misses."), 4.2),
 ("Language models improvise. But every try is slow, and nothing is kept.", s_problem, 5.2),
 ("So the idea is a loop. The model plans. The arm tries. Ordinary code measures what really happened, and keeps what works.", s_loop, 8.6),
 ("For example. We ask it to learn a new skill: point at each camera, and say hello. It picks the tools, and builds the steps.", s_ask, 8),
 ("It tries them, then practises. Three runs. Code checks that every step completed.", s_practice, 6.4),
 ("Three passes, and it is promoted to a trusted skill. It even celebrates.", s_trusted, 6.4),
 ("Known skills start at the top. If one fails, it drops a level, looks again, and changes its grip.", s_ladder, 7.5),
 ("Until it holds.", footage([Clip(L1, "cam3", CR3, 352, 7), Clip(L1, "cam2", CR2, 372.5, 2)], "Missed five times. Changed grip. Got it.", OK), 5.4),
 ("It tunes its own dance too. Motor sensors score seven ways to move, and it keeps the best.", s_dsearch, 7),
 ("Then it reuses skills. Pick up the cube.", footage([Clip(TD, "cam2", (400, 60, 800, 450), 164, 5)], "Skill 1: pick (3rd grip try)", OK), 3.6),
 ("DANCE", footage([Clip(TD, "cam3", (330, 0, 950, 534), 213, 1)], "Skill 2: dance, still holding it. Heard 112.6 BPM.", OK), 8.5),
 ("Every skill, scored by measurement.", s_skills, 4.2),
 ("Improvise. Measure. Keep what works.", s_end, 4)]
def tts(i, line):
    p = os.path.join(OUT, f"vo{i}.wav")
    subprocess.run(["powershell.exe", "-NoProfile", "-Command", "Add-Type -AssemblyName System.Speech;$s=New-Object System.Speech.Synthesis.SpeechSynthesizer;$s.SelectVoice('Microsoft Zira Desktop');$s.Rate=2;"
      f"$f=New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(48000,[System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen,[System.Speech.AudioFormat.AudioChannel]::Mono);$s.SetOutputToWaveFile('{p}',$f);$s.Speak('{line}');$s.Dispose()"], check=True)
    with wave.open(p) as w: return np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32) / 32768
vw = cv2.VideoWriter(os.path.join(OUT, "silent.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H)); track = []; T = 0
for i, (line, fn, d) in enumerate(SC):
    if line == "DANCE":
        ev = [json.loads(l) for l in open(os.path.join(HERE, "captures", "audio_log", "events.jsonl"))]; mk = json.loads(open(os.path.join(REC, TD, "markers.jsonl")).readline())
        t_clip = mk["t"] - mk["since_rec_s"] + 213; m = [e for e in ev if e["kind"] == "music" and e["t"] < t_clip][-1]
        with wave.open(os.path.join(HERE, m["wav"])) as w: mus = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32).reshape(-1, w.getnchannels())[:, 0] / 32768; sr = w.getframerate()
        k0 = int((t_clip - m["t"]) * sr); mus = mus[k0:k0 + int(d * sr)]; assert sr == SR and len(mus) > d * SR * .9, (sr, len(mus), k0, m["bpm"]); print("music", m["bpm"], "offset", round(t_clip - m["t"], 2)); n = round(d * FPS); seg = np.zeros(int(n / FPS * SR), np.float32); seg[:len(mus)] = mus[:len(seg)] * .6; track.append(seg)
        for q in range(n): vw.write(fn(q / FPS, d))
        print(f"{T:5.1f}  dance with real track"); T += n / FPS; continue
    a = tts(i, line) if line else np.zeros(0, np.float32); d = max(d, len(a) / SR + .45); n = round(d * FPS); seg = np.zeros(int(n / FPS * SR), np.float32)
    k = int(.2 * SR); seg[k:k + len(a)] = a[:len(seg) - k]; track.append(seg)
    for j in range(n): vw.write(fn(j / FPS, d))
    print(f"{T:5.1f}-{T + n / FPS:5.1f}s  {line}", flush=True); T += n / FPS
vw.release(); x = np.concatenate(track); x = (x / np.abs(x).max() * .9 * 32767).astype(np.int16)
with wave.open(os.path.join(OUT, "voice.wav"), "wb") as w: w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR); w.writeframes(x.tobytes())
print("TOTAL", round(T, 1))
