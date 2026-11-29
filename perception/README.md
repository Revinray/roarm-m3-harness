# Perception

Open-vocabulary boxes and masks on the local RTX 3090. Does not open cameras
or talk to the arm (`../server.py` is port 8765).

## Install

```bash
cd /home/revin/roARM-M3/perception && uv sync
```

PyTorch CUDA 13.4 goes into `.venv`. The first request downloads Grounding DINO
base and SAM 2.1 large (~2 GB) into the Hugging Face cache.

## Run

```bash
.venv/bin/python server.py
```

Listens on `http://127.0.0.1:8770`. Weights stay on the GPU (~6 s from cache).

## API

`GET /health` → `{ok, cuda, device, detector, segmenter, models_loaded}`
`POST /detect` `{image_path, queries, score_thr?}` (default 0.15)
→ `{ok, detections: [{label, score, bbox_xyxy}], infer_ms}`
`POST /segment` `{image_path, bbox: [x1, y1, x2, y2]}`
→ `{ok, mask_png_path, area, min_area_rect: {center_px, size_px, angle_deg}, polygon, infer_ms}`

Paths: `/home/revin/...` or `\\wsl.localhost\Ubuntu\home\revin\...`.
`label` is one of the queries. Masks are written to `captures/perception/`.
`angle_deg` is the mask's long edge (+x right, +y down), in (-90, 90].
0 is horizontal, 90 is vertical, positive is clockwise.
## Latency (RTX 3090)

Detector `IDEA-Research/grounding-dino-base`. Segmenter `facebook/sam2.1-hiera-large`.
Warm calls: detect ~200–250 ms, segment ~160–190 ms. First call after load ~2.5 s.
Frames: `captures/cams/{lifted_cam1,boxnow_cam4,lifted_cam4,home_cam2}.jpg`.
Annotated outputs: `captures/perception/`.
