# Setup report 2026-11-28_224351

generated 2026-11-29 00:01:50

- **connect**: COM4 12.15 V, tip [356.8, -3.3, 187.1]
- **sensors**: thresholds lag 4.0 mm, load jump 60.0 (clear-air lag -2.0, jump 4)

### Contact detection comparison (3 touches per row, same spot)

| step mm | rule | lag> | load> | hits | detected | z mean | z std | vs plane | load at det | s/touch | score |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2 | load | None | 100 | 1 | 3/3 | -116.9 | 0.0 | -0.0 | 102 | 20.7 | 3.08 |
| 2 | or | 6.0 | 100 | 1 | 3/3 | -116.9 | 0.0 | -0.0 | 102 | 20.7 | 3.08 |
| 2 | lag | 6.0 | None | 1 | 3/3 | -118.5 | 0.14 | -1.6 | 179 | 20.7 | 5.56 |
| 2 | and | 6.0 | 100 | 1 | 3/3 | -118.5 | 0.14 | -1.6 | 179 | 20.7 | 5.56 |
| 4 | load | None | 100 | 1 | 3/3 | -117.6 | 0.0 | -0.7 | 134 | 12.2 | 3.64 |
| 4 | or | 6.0 | 100 | 1 | 3/3 | -117.6 | 0.0 | -0.7 | 134 | 12.2 | 3.64 |
| 4 | lag | 6.0 | None | 1 | 3/3 | -118.8 | 0.14 | -1.9 | 183 | 12.2 | 5.36 |
| 4 | and | 6.0 | 100 | 1 | 3/3 | -118.8 | 0.14 | -1.9 | 183 | 12.2 | 5.36 |
| 6 | load | None | 100 | 1 | 3/3 | -118.2 | 0.0 | -1.3 | 154 | 9.4 | 4.2 |
| 6 | or | 6.0 | 100 | 1 | 3/3 | -118.2 | 0.0 | -1.3 | 154 | 9.4 | 4.2 |
| 6 | lag | 6.0 | None | 1 | 3/3 | -120.4 | 0.0 | -3.5 | 222 | 9.4 | 6.66 |
| 6 | and | 6.0 | 100 | 1 | 3/3 | -120.4 | 0.0 | -3.5 | 222 | 9.4 | 6.66 |

winner: {'step': 2.0, 'rule': 'or', 'lag_th': 6.0, 'load_th': 100, 'hits': 1, 'detected': '3/3', 'z_mean': -116.9, 'z_std': 0.0, 'overtravel_mm': -4.0, 'press_load': 102, 'secs': 20.7, 'vs_plane_mm': -0.0, 'early': 0, 'score': 3.08}

- **cameras**: wrist=1, side=2, back=3, front=4 (roll-change {'1': 31.97, '2': 4.07, '3': 8.54, '4': 11.59})
- **table**: 12/12 contacts, plane z@origin -118.52 tilt 0.84 deg, plane rms 1.92 mm; model plane+radial {'coef': [0.00177, 0.00671, -127.54674, 0.05187], 'rms_mm': 0.73, 'k_mm_per_100mm': 5.19}; vs previous {'(150,0)': 0.8, '(250,0)': -1.0, '(200,-150)': -1.3, '(200,150)': -0.9}
  - (52,-157) contact z=-119.7 {'lag_mm': -3.7, 'load_jump': 122, 'baseline': {'S': -152, 'E': 23, 'T': 31}, 'rule': 'or', 'steps': 18, 'by': '+load'}
  - (112,-184) contact z=-116.8 {'lag_mm': -6.8, 'load_jump': 78, 'baseline': {'S': -148, 'E': 19, 'T': 31}, 'rule': 'or', 'steps': 17, 'by': '+load'}
  - (178,-182) contact z=-115.8 {'lag_mm': -5.8, 'load_jump': 106, 'baseline': {'S': -148, 'E': 19, 'T': 39}, 'rule': 'or', 'steps': 17, 'by': '+load'}
  - (139,-89) contact z=-119.8 {'lag_mm': -3.8, 'load_jump': 126, 'baseline': {'S': -148, 'E': 19, 'T': 31}, 'rule': 'or', 'steps': 18, 'by': '+load'}
  - (156,-55) contact z=-120.0 {'lag_mm': -4.0, 'load_jump': 122, 'baseline': {'S': -152, 'E': 23, 'T': 31}, 'rule': 'or', 'steps': 18, 'by': '+load'}
  - (164,-19) contact z=-119.5 {'lag_mm': -3.5, 'load_jump': 130, 'baseline': {'S': -152, 'E': 23, 'T': 31}, 'rule': 'or', 'steps': 18, 'by': '+load'}
  - (164,19) contact z=-119.5 {'lag_mm': -3.5, 'load_jump': 130, 'baseline': {'S': -152, 'E': 0, 'T': 31}, 'rule': 'or', 'steps': 18, 'by': '+load'}
  - (203,72) contact z=-115.3 {'lag_mm': -5.3, 'load_jump': 98, 'baseline': {'S': -148, 'E': 19, 'T': 27}, 'rule': 'or', 'steps': 17, 'by': '+load'}
  - (215,137) contact z=-112.8 {'lag_mm': -8.8, 'load_jump': 78, 'baseline': {'S': -140, 'E': 19, 'T': 35}, 'rule': 'or', 'steps': 16, 'by': '+load'}
  - (116,118) contact z=-116.8 {'lag_mm': -6.8, 'load_jump': 66, 'baseline': {'S': -136, 'E': 19, 'T': 31}, 'rule': 'or', 'steps': 17, 'by': '+load'}
  - (112,184) contact z=-114.6 {'lag_mm': -4.6, 'load_jump': 106, 'baseline': {'S': -148, 'E': 19, 'T': 27}, 'rule': 'or', 'steps': 17, 'by': '+load'}
  - (80,242) contact z=-114.1 {'lag_mm': -10.1, 'load_jump': 62, 'baseline': {'S': -140, 'E': 19, 'T': 31}, 'rule': 'or', 'steps': 16, 'by': '+load'}

### Camera calibration: tip-finding methods

| camera | method | tips | inliers | rms px | rms mm | accepted |
|---|---|---|---|---|---|---|
| side | raise | 12 | 6 | 3.8 | 16.0 | False |
| side | openclose | 12 | 10 | 3.9 | 8.8 | True |
| side | joint | 12 | 8 | 4.2 | 9.0 | True |
| side | detector | 12 | 6 | 4.0 | 8.1 | False |
| side | consensus | 6 | 6 | 1.2 | 3.7 | True |
| back | raise | 12 | 4 | 0.0 | 0.0 | False |
| back | openclose | 12 | 4 | 0.0 | 0.0 | False |
| back | joint | 12 | 5 | 1.3 | 19.8 | True |
| back | detector | 12 | 7 | 3.2 | 97.7 | False |
| back | consensus | 1 | None | None | None | False |
| front | raise | 12 | 5 | 1.7 | 1.1 | True |
| front | openclose | 12 | 6 | 4.3 | 8.0 | True |
| front | joint | 12 | 5 | 0.5 | 1.8 | True |
| front | detector | 12 | 6 | 1.9 | 145.3 | False |
| front | consensus | 4 | 4 | 0.0 | 0.0 | False |

Locating `teal mints box` (reference [240.0, -66.0]):

| method | depth | fused xy | fused err mm | per-camera err mm |
|---|---|---|---|---|
| raise | bottom | [204.8, -156.1] | 96.7 | {'front': 96.7} |
| raise | depth30 | [204.2, -171.1] | 111.0 | {'front': 111.0} |
| openclose | bottom | [226.2, -58.8] | 15.6 | {'front': 15.6} |
| openclose | depth30 | [226.0, -73.8] | 16.0 | {'front': 16.0} |
| joint | bottom | [191.7, -106.7] | 63.1 | {'back': 191.5, 'front': 60.2} |
| joint | depth30 | [192.1, -121.4] | 73.2 | {'back': 182.1, 'front': 70.8} |

per-camera method: {'side': 'consensus', 'back': 'joint rejected: reference off by 192 mm', 'front': 'openclose'}; live homography: {'side': 'new (1.2 px)', 'back': 'none (no accepted fit)', 'front': 'kept previous (10.0 px); new was 4.3 px'}
reference error old vs new H: {'front': {'old': 2.4, 'new': 15.6}}
global best tip method: **consensus**; locate: None
vs previous homography (same pixel → table): {'4': {'mean_mm': 32.1, 'max_mm': 88.8, 'note': 'same pixel -> table xy, previous vs new H, x130-250, y+-150'}}

- **survey**: 35 detections; warnings:
  - bottle (0.47) at ~(239,-71) mm via front: inside reach (r<380) - consider a keep-out (./arm teach <name>)
  - bottle (0.6) at ~(224,0) mm via wrist (bearing only, ±80 mm): inside reach (r<380) - consider a keep-out (./arm teach <name>)
  - bottle (0.69) at ~(156,-161) mm via wrist (bearing only, ±80 mm): inside reach (r<380) - consider a keep-out (./arm teach <name>)
  - box (0.45) at ~(239,-72) mm via front: inside reach (r<380) - consider a keep-out (./arm teach <name>)
  - laptop (0.52) at ~(336,94) mm via side: inside reach (r<380) - consider a keep-out (./arm teach <name>)
  - person visible in back - keep clear during motion
