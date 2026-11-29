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
| `20261129_144201_ladder2` (~2 min) | Same task, now **solved straight at level 3 on the first try** | ✅ cam3 | ⭐ "next time it starts at the top" |
| `20261129_144439_promotion` | Three more `move_cube` runs, all solved at the top level; the third one **promotes `move_cube` to trusted (4/5)** | ✅ cam3 | ⭐ the payoff |
| `20261129_145200_victory` | *"I have learned move cube! It is now a trusted skill."* then sway, clap, bow | ✅ cam3 | ⭐ ending |
| `20261129_143634_nightlight` | LED on, points at cube B, "There it is" (hall lights were on, so the effect is subtle) | ✅ cam3 | optional |
| `20261129_135858_sonnet_cube` (~7 min) | A Claude agent drives: narrates, picks, retries, **honestly reports failure** after checking sensors | none | B-roll |
| `20261129_134459_dance` | Dance at the wrong tempo (before the bass-band hearing fix) | none | B-roll |
| `20261129_135654_greet` | Points toward the cameras and says hello (aim is rough without the wrist camera) | none | skip |

Markers (`markers.jsonl` in each folder) give `since_rec_s` for key moments (music_start, listen, pick_start,
pick_fail, run_task_start …) so you can jump to them in the editor.

Stills for the deck: `captures/cams/picked_B.jpg` (first autonomous pick), `captures/cams/hov_both.jpg` (jaws
aligned from two cameras), `captures/cams/stickers.jpg` (pink jaw markers), `captures/cubes/wand_*` (held-cube
calibration frames).

**Draft cut already built:** `captures/video/draft.mp4` (59.5 s, captions + clean audio) by `python3 tools/make_video.py`; edit SEGMENTS in that file to re-cut.

## Suggested 60 s cut
1. **0–8 s:** new venue, the arm feels the table (`calib_touch2`): "No tape measure: it calibrates itself by touch."
2. **8–16 s:** two cameras find the cubes (overlay the `find_cubes` result).
3. **16–36 s:** the ladder (`ladder1`): miss → "Dropping down a level" → retry → "Got it, I'll remember that grip".
4. **36–44 s:** `ladder2`: the same task straight at level 3, first try.
5. **44–54 s:** dance to music (`dance2`).
6. **54–60 s:** title card: "LLM improvisations → verified, repeatable robot skills."
