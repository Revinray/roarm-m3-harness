import os, json; os.environ["ROARM_NARRATE"] = "1"; os.environ["ROARM_ASK_HELP"] = "0"
import roarm as R, cubepick as CP, skills as S, cubes
st = R.status(); R.check_health(st); R.seed_last_cmd(st)
S.say("First, I pull the cube closer.")
try: print("PULL", json.dumps(CP.pull_in("B")), flush=True)
except R.SafetyError as e: print("PULL stopped", e, flush=True)
for i in range(2):
    try: r = CP.pick_cube("B", ask_help=False)
    except R.SafetyError as e: print("PICK stopped", e, flush=True); break
    st = R.status(); print("PICK", i + 1, json.dumps({"lifted": r.get("lifted"), "jaw_g": round(st["g"], 2), "tG": st["tG"], "attempts": [(a["t"], a["k"], a["lifted"]) for a in r.get("attempts", [])]}), flush=True)
    if r.get("lifted"):
        p = CP.place_cube(205, 0); print("PLACE", json.dumps({k: p.get(k) for k in ("placed_ok", "cubes_seen_there")}), flush=True)
S.rest()
