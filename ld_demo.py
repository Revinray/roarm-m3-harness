import skills as S, motions, json
h = S.listen(6); bpm = h.get("tempo_bpm") or 100
print("heard", bpm, "conf", h.get("tempo_confidence"))
S.say(f"I hear {round(bpm)} beats per minute. Watch this!")
spec = {"bpm": bpm, "moves": [
  {"move": "custom", "beats": 8, "keys": [[2, {"xyz": [240, 120, 40], "tilt": 2.4}], [4, {"xyz": [300, 0, 90], "tilt": 2.0}],
                                          [6, {"xyz": [240, -120, 40], "tilt": 2.4}], [8, {"xyz": [280, 0, 30], "tilt": 2.5}]]},
  {"move": "sway", "beats": 4, "amp": 0.9}, {"move": "clap", "beats": 4, "amp": 0.9}, {"move": "bow", "beats": 4, "amp": 0.8}]}
r = motions.ACTIONS["dance"][0](spec=spec)
print(json.dumps({k: r.get(k) for k in ("ok", "duration_s", "effective_bpm", "amplitude_kept", "reach_ratio", "error")}))
