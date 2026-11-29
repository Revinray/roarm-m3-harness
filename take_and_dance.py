"""Chain two skills: pick a cube (self-healing), then dance to heard music while holding it. Reports measured outcomes."""
import os, sys, json, time, subprocess
os.environ["DANCE_UP"] = "1"; os.environ["ROARM_NARRATE"] = "1"
import roarm as R, cubes, cubepick as CP, skills as S, audio, dance_lab as L
HERE = os.path.dirname(os.path.abspath(__file__)); bpm = float(sys.argv[1]) if len(sys.argv) > 1 else 112; letter = sys.argv[2] if len(sys.argv) > 2 else "B"
full = cubes.find_cubes_tagplane; cubes.find_cubes = lambda *a, **k: full(["front"])          # back camera moved since calibration
def held(): st = R.status(); return 1.6 < st["g"] < 2.85, round(st["g"], 2), st["tG"]
out = {"bpm_played": bpm}
st = R.status(); R.check_health(st); R.seed_last_cmd(st)
S.say("First skill. I pick up a cube."); r = CP.pick_cube(letter, ask_help=False)
out["lifted"] = r.get("lifted"); out["attempts"] = [(a["t"], a["k"], a["lifted"]) for a in r.get("attempts", [])]; out["held_after_pick"] = held(); print("PICK", json.dumps(out), flush=True)
if out["lifted"] and out["held_after_pick"][0]:
    g = R.status()["g"]; L.G_HOLD[0] = min(3.1, round(g + .30, 3))
    play = subprocess.Popen([sys.executable, os.path.join(HERE, "play_beat.py"), str(bpm), "60", "drums"]); time.sleep(2.5)
    h = audio.listen(7); out["heard"] = h["tempo_bpm"]; out["conf"] = h["tempo_confidence"]; S.say("Second skill. I dance with it.")
    b = json.load(open(L.BEST))["best"]; tempo = h["tempo_bpm"] if 60 <= (h["tempo_bpm"] or 0) <= 150 else bpm
    try:
        out["dance_wall_t"] = time.time(); log, clr = L.perform(tempo, 24, b["hz"], b["acc"], b["mode"], b["lag_ms"] / 1000); out.update(clearance_mm=clr, dance=L.score(log, tempo, 24))
    except Exception as e: out["dance_error"] = f"{type(e).__name__}: {e}"
    out["held_after_dance"] = held(); print("DANCE", json.dumps(out), flush=True); play.terminate()
    if out["held_after_dance"][0]:
        CP.HELD["cube"] = letter; p = CP.place_cube(200, 60); out["placed"] = {k: p.get(k) for k in ("placed_ok", "cubes_seen_there")}
print("RESULT", json.dumps(out)); open(os.path.join(HERE, "logs", "take_and_dance.jsonl"), "a").write(json.dumps(out) + "\n")
