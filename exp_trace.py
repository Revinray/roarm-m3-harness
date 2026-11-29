"""Trace tip z vs time after T:104 commands (persistent serial). Safe: down/back from home only."""
import json, time, roarm as R
s = R.open_serial()
st = R._query(s); R.check_health(st)
r, g = round(st["r"], 4), round(st["g"], 4)
out = {}
def trace(label, x, z, dur=5.0):
    s.write((json.dumps({"T":104,"x":x,"y":0,"z":z,"t":0,"r":r,"g":g,"spd":0.25},separators=(",",":"))+"\n").encode())
    t0 = time.time(); rows = []
    while time.time() - t0 < dur:
        q = R._query(s)
        if q: rows.append((round(time.time()-t0,2), round(q["x"],1), round(q["z"],1), round(q["s"],3), round(q["e"],3), round(q["t"],3)))
    R.check_health(q); out[label] = rows
    print(f"\n== {label}: cmd ({x},0,{z})  {len(rows)} samples")
    for row in rows[::max(1,len(rows)//10)] + [rows[-1]]: print("  t=%5.2f x=%6.1f z=%6.1f  s=%6.3f e=%6.3f t=%6.3f" % row)
trace("home->150", 340, 150)
trace("re-aim 157", 340, 157)
trace("re-aim 164", 340, 164)
trace("back 150", 340, 150)
json.dump(out, open("logs/trace_T104.json","w"))
s.close()
