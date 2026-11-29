# ArUco Cube — 1x1x1

![Cube preview](thumbnail.png)

## Parameters

| Parameter | Value |
|-----------|-------|
| Dictionary | `4x4_50` |
| Grid | 1x1x1 (X x Y x Z tags) |
| Box dimensions | 32 x 32 x 32 mm |
| Tag size | 24 mm (6x6 cells) |
| Cell size | 4 mm |
| Margin | 1 cell (4 mm) |
| Border | 1 cell (4 mm) |
| Total tags | 6 |
| Tag IDs | 12–17 |


## Face Layout

| Face | Tag IDs |
|------|---------|
| +X | 12 |
| -X | 13 |
| +Y | 14 |
| -Y | 15 |
| +Z | 16 |
| -Z | 17 |

## Files

| File | Description |
|------|-------------|
| `cube.3mf` | Multi-color 3MF for Bambu Studio |
| `config.json` | Detector config (used by `detect_cube.py`) |
| `thumbnail.png` | 6-view preview |
| `mujoco/cube.xml` | MuJoCo MJCF model |
| `mujoco/cube.obj` | Wavefront OBJ mesh (UV-mapped) |
| `mujoco/cube.mtl` | OBJ material file |
| `mujoco/cube_atlas.png` | Texture atlas |

## Config JSON

```json
{
  "schema_version": 1,
  "target": {
    "type": "cuboid",
    "grid": "1x1x1"
  },
  "dict": "4x4_50",
  "grid": "1x1x1",
  "tag_ids": [
    12,
    13,
    14,
    15,
    16,
    17
  ],
  "faces": {
    "+X": [
      12
    ],
    "-X": [
      13
    ],
    "+Y": [
      14
    ],
    "-Y": [
      15
    ],
    "+Z": [
      16
    ],
    "-Z": [
      17
    ]
  },
  "tag_size_mm": 24.0,
  "cell_size_mm": 4.0,
  "margin_cells": 1,
  "border_cells": 1,
  "marker_pixels": 6,
  "box_dims": [
    32.0,
    32.0,
    32.0
  ]
}
```

## Regenerate

```bash
aprilcube generate --grid 1x1x1 --dict 4x4_50 --tag-size 24 --margin-cell 1 --border-cell 1 -o cube_C
```
