# Footage index (venue, 2026-11-29)

All clips are in `captures/rec/<folder>/` (not in git: too large; copy them off the laptop).
- `cam2` = **front**: low across the table, looking at the arm.
- `cam3` = **back**: higher and angled down; the best overview.
- `cam0` = the loose wrist camera (lying on the table) or the laptop camera. Mostly not useful.

All cameras record at 1280×720, 30 fps. `*_with_audio.mp4` = the same video with a clean soundtrack: the arm's own
speech and the music as they were generated, aligned by timestamp (`tools/mux_audio.py <folder> --h264`).
Webcam audio is not used (the hall is too loud).

| Folder | What happens | Sound | Use |
|---|---|---|---|
| `20261129_135521_dance2` | Drums play; the arm **listens, says "I hear 113 beats per minute. Watch this!"**, then dances in time (~11 s from 0:20) | no log yet (recorded before the audio log existed): add the 112 BPM drums in the edit, or re-record | ⭐ opener / creative |
| `20261129_143827_calib_touch2` | **New venue: the arm feels for the table** at 4 points (contact by load and position lag), narrated | ✅ cam3 | ⭐ self-setup |
| `20261129_142447_ladder1` (~7.5 min) | **The ladder**: L2 `move_cube` fails at the pick, *"Dropping down a level"*, L1 retries: *"Missed. Looking again, and trying a new grip"*, *"Got it, on try 2. I will remember that grip"*, place, verify: *"Recovered by going step by step"* | ✅ all cams | ⭐ the core loop: cut to the key moments |
| `20261129_144201_ladder2` (~2 min) | Same task, now **solved straight at level 3 on the first try** | ✅ cam3 | lift B-roll (its placement missed) |
| `20261129_144439_promotion` | Three more `move_cube` runs, all solved at the top level; lift 3/3, placed 2/3; the *trusted* status it triggered was revoked | ✅ cam3 | B-roll |
| `20261129_145200_victory` | *"I have learned move cube! It is now a trusted skill."* then sway, clap, bow | ✅ cam3 | bloopers only (staged) |
| `20261129_143634_nightlight` | LED on, points at cube B, "There it is" (hall lights were on, so the effect is subtle) | ✅ cam3 | optional |
| `20261129_135858_sonnet_cube` (~7 min) | A Claude agent drives: narrates, picks, retries, **honestly reports failure** after checking sensors | none | B-roll |
| `20261129_134459_dance` | Dance at the wrong tempo (before the bass-band hearing fix) | none | B-roll |
| `20261129_135654_greet` | Points toward the cameras and says hello (aim is rough without the wrist camera) | none | skip |

Markers (`markers.jsonl` in each folder) give `since_rec_s` for key moments (music_start, listen, pick_start,
pick_fail, run_task_start …) so you can jump to them in the editor.

Stills for the deck: `captures/cams/picked_B.jpg` (first autonomous pick), `captures/cams/hov_both.jpg` (jaws
aligned from two cameras), `captures/cams/stickers.jpg` (pink jaw markers), `captures/cubes/wand_*` (held-cube
calibration frames).

> **Corrections.** No LLM issued the ladder1/ladder2/promotion commands (they were sent directly over HTTP). Lift 5/5, placed within 30 mm 2/5; ladder1 and ladder2 placements missed. The promotion was revoked. The victory line and dance were triggered by hand afterwards. The drums in the old draft were synthesised and are not synced to the dance.

**Old draft (do not submit):** `captures/video/draft.mp4` (59.5 s, captions + clean audio) by `python3 tools/make_video.py`; edit SEGMENTS in that file to re-cut.


**Submission cut:** `captures/video/pitch.mp4`, built by `tools/make_pitch.sh` (animated, voice-over, numbers from logs). Opening = `20261129_150906_gemini_rua`: Gemini 4 Carbon through RUA, 4 grip tries missed, no lift; stopped by our 13 min limit. The back camera had been moved before that run, so its calibration was stale (cameras 32 mm apart).

`pitch.mp4` opening: photos `captures/skills/front_2217*-2220*` (Sonnet, pick_spot -> drop_spot) and `front_2226*-2229*` (Gemini 4 Neon via agy, back again), 2026-11-28; lift and place confirmed in logs/server_calls.jsonl. Poses were hand-taught; later scripted box picks failed 3/3 (NOTES.md).

**Current `pitch.mp4` (65.9 s)** is built around `20261129_154312_learn_cameras` (Gemini learns `find_cameras`; trials 0:14-0:59, practice 1:49 / 3:12 / 4:12, promotion and automatic victory dance from 5:07). The home photos are no longer used.

**Dance (16:14-16:17):** `dance_lab.py` searched 7 drive settings (score 17.5 -> 84.7; one earlier attempt stopped by the load limit, speeds then lowered). Heard 95.9 / 123.3 / 83.5 BPM for 96 / 124 / 84 played; tracking 0.984-0.986, 0% stalls. It matches tempo, not beat phase; choreography is coded, drive settings are searched. `pitch_v3.mp4` adds it; `pitch_approved.mp4` is the cut without it.

**Pick + dance chain:** `20261129_163451_take_dance` (take_and_dance.py, scripted chain, 3 runs: run 1 lifted but the dance tripped the roll load limit, run 2 missed 4 grips, run 3 lifted on grip 3, danced 24 s at heard 112.6 BPM, score 82.0, still held; put-down not confirmed). Used in `pitch_v4.mp4`.
