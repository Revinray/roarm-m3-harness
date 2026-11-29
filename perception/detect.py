"""Open-vocabulary detection and box-prompted segmentation on the local GPU.

Models load once into module-level state. Repeated calls only pay inference time.
This module never opens cameras or talks to the arm.
"""

from __future__ import annotations

import os as _os
# Venue may have no internet: use the local HF cache when the weights are already downloaded.
_cache = _os.path.expanduser("~/.cache/huggingface/hub")
if _os.path.isdir(_cache) and any("grounding-dino" in d for d in _os.listdir(_cache)):
    _os.environ.setdefault("HF_HUB_OFFLINE", "1")

import math
import os
import re
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from PIL import Image

DETECTOR_ID = "IDEA-Research/grounding-dino-base"
SEGMENTER_ID = "facebook/sam2.1-hiera-large"
OUT_DIR = Path(os.environ.get("PERCEPTION_OUT", "/home/revin/roARM-M3/captures/perception"))

_lock = threading.Lock()
_state: dict = {}


def normalize_image_path(path: str) -> str:
    """Accept a WSL path or a Windows UNC path under \\\\wsl.localhost\\Ubuntu\\..."""
    if not isinstance(path, str) or not path.strip():
        raise ValueError("image_path must be a non-empty string")
    raw = path.strip().strip('"').strip("'")
    if raw.lower().startswith("file:"):
        raw = raw[5:]
        if raw.startswith("///"):
            raw = raw[2:]
    slash = raw.replace("\\", "/")
    match = re.match(r"^//(?:wsl\.localhost|wsl\$)/[^/]+(/.*)$", slash, flags=re.I)
    if match:
        return match.group(1)
    return slash


def health() -> dict:
    cuda = torch.cuda.is_available()
    return {
        "ok": True,
        "cuda": cuda,
        "device": torch.cuda.get_device_name(0) if cuda else "cpu",
        "detector": DETECTOR_ID,
        "segmenter": SEGMENTER_ID,
        "models_loaded": "det_model" in _state and "sam_model" in _state,
    }


def detect(image_path: str, queries: list[str], score_thr: float = 0.15) -> list[dict]:
    """Return [{label, score, bbox_xyxy}] for queries, highest score first."""
    path = _existing_path(image_path)
    phrases = _phrases(queries)
    if not phrases:
        return []
    image = _open_rgb(path)
    with _lock:
        load_ms = _ensure_models()
        t0 = time.perf_counter()
        found = _detect_image(image, phrases, float(score_thr))
        _sync()
        infer_ms = (time.perf_counter() - t0) * 1000.0
    found.sort(key=lambda row: row["score"], reverse=True)
    print(
        f"[detect] {path.name} n={len(found)} load_ms={load_ms:.0f} infer_ms={infer_ms:.1f}",
        flush=True,
    )
    for row in found:
        box = [round(v, 1) for v in row["bbox_xyxy"]]
        print(f"  {row['label']} {row['score']:.3f} {box}", flush=True)
    return found


def segment(image_path: str, bbox: list[float] | tuple[float, float, float, float]) -> dict:
    """Segment one xyxy box. Returns mask path, area, min-area rect, and polygon."""
    path = _existing_path(image_path)
    image = _open_rgb(path)
    box = _clip_box(bbox, image.size)
    with _lock:
        load_ms = _ensure_models()
        t0 = time.perf_counter()
        result = _segment_image(image, box, path)
        _sync()
        infer_ms = (time.perf_counter() - t0) * 1000.0
    rect = result["min_area_rect"]
    print(
        f"[segment] {path.name} area={result['area']} "
        f"angle_deg={rect['angle_deg']:.2f} load_ms={load_ms:.0f} infer_ms={infer_ms:.1f} "
        f"mask={result['mask_png_path']}",
        flush=True,
    )
    return result


def _phrases(queries: list[str]) -> list[str]:
    if isinstance(queries, str) or not isinstance(queries, (list, tuple)):
        raise ValueError("queries must be a list of strings")
    phrases = []
    for query in queries:
        if not isinstance(query, str):
            raise ValueError("queries must be a list of strings")
        text = " ".join(query.strip().lower().rstrip(".").split())
        if text:
            phrases.append(text)
    return phrases


def _existing_path(image_path: str) -> Path:
    normalized = normalize_image_path(image_path)
    path = Path(normalized)
    if not path.is_file():
        raise FileNotFoundError(f"image not found: {image_path} -> {normalized}")
    return path


def _open_rgb(path: Path) -> Image.Image:
    with Image.open(path) as image:
        return image.convert("RGB")


def _ensure_models() -> float:
    """Load both models. Caller must hold _lock. Returns load time in ms (0 if warm)."""
    if "det_model" in _state and "sam_model" in _state:
        return 0.0
    t0 = time.perf_counter()
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is not available. Refusing to run perception on CPU.")
    torch.backends.cuda.matmul.allow_tf32 = True
    torch.backends.cudnn.allow_tf32 = True
    torch.backends.cudnn.benchmark = True
    device = torch.device("cuda")
    name = torch.cuda.get_device_name(0)
    print(f"[perception] loading {DETECTOR_ID} and {SEGMENTER_ID} on {name}", flush=True)
    from transformers.utils import logging as hf_logging

    hf_logging.disable_progress_bar()
    # sam2.1 checkpoints are tagged sam2_video; Sam2Model loads them on purpose.
    hf_logging.set_verbosity_error()
    from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor, Sam2Model, Sam2Processor

    det_processor = AutoProcessor.from_pretrained(DETECTOR_ID)
    det_model = AutoModelForZeroShotObjectDetection.from_pretrained(DETECTOR_ID)
    det_model.to(device).eval()
    sam_processor = Sam2Processor.from_pretrained(SEGMENTER_ID)
    sam_model = Sam2Model.from_pretrained(SEGMENTER_ID)
    sam_model.to(device).eval()
    _state.update(
        device=device,
        det_processor=det_processor,
        det_model=det_model,
        sam_processor=sam_processor,
        sam_model=sam_model,
    )
    load_ms = (time.perf_counter() - t0) * 1000.0
    print(f"[perception] models ready load_ms={load_ms:.0f}", flush=True)
    return load_ms


def _sync() -> None:
    if torch.cuda.is_available():
        torch.cuda.synchronize()


def _to_device(batch, device: torch.device):
    moved = {}
    for key, value in batch.items():
        if torch.is_tensor(value):
            moved[key] = value.to(device)
        else:
            moved[key] = value
    return moved


def _detect_image(image: Image.Image, phrases: list[str], score_thr: float) -> list[dict]:
    processor = _state["det_processor"]
    model = _state["det_model"]
    device = _state["device"]
    inputs = processor(images=image, text=[phrases], return_tensors="pt")
    inputs = _to_device(inputs, device)
    with torch.inference_mode():
        outputs = model(**inputs)
    result = _postprocess_detection(processor, outputs, inputs, image, score_thr)
    boxes = result["boxes"].detach().float().cpu()
    spans = _phrase_spans(processor.tokenizer, inputs["input_ids"][0].detach().cpu(), phrases)
    probs = outputs.logits.sigmoid()[0].detach().float().cpu()
    kept = probs[probs.max(dim=-1).values > score_thr]
    found = []
    if spans is not None and len(kept) == len(boxes):
        for box, row in zip(boxes, kept):
            scores = [float(row[start:end].max()) if end > start else 0.0 for start, end in spans]
            best = max(range(len(phrases)), key=lambda i: scores[i])
            if scores[best] < score_thr:
                continue
            found.append(_row(phrases[best], scores[best], box))
    else:
        print("[detect] phrase alignment failed; using decoded labels", flush=True)
        for box, score, label in zip(boxes, result["scores"].detach().float().cpu(), _label_list(result)):
            snapped = _snap_label(label, phrases)
            if snapped is None or float(score) < score_thr:
                continue
            found.append(_row(snapped, float(score), box))
    return _suppress(found)


def _row(label: str, score: float, box) -> dict:
    return {
        "label": label,
        "score": round(float(score), 4),
        "bbox_xyxy": [round(float(v), 2) for v in box.tolist()],
    }


def _phrase_spans(tokenizer, input_ids: torch.Tensor, phrases: list[str]) -> list[tuple[int, int]] | None:
    ids = input_ids.tolist()
    spans = []
    cursor = 0
    for phrase in phrases:
        piece = tokenizer.encode(phrase, add_special_tokens=False)
        found = None
        if piece:
            last = len(ids) - len(piece) + 1
            for index in range(cursor, max(cursor, last)):
                if ids[index : index + len(piece)] == piece:
                    found = (index, index + len(piece))
                    break
        if found is None:
            return None
        spans.append(found)
        cursor = found[1]
    return spans


def _snap_label(label: str, phrases: list[str]) -> str | None:
    text = " ".join(label.strip().lower().rstrip(".").split())
    if text in phrases:
        return text
    contained = [phrase for phrase in phrases if phrase in text]
    if len(contained) == 1:
        return contained[0]
    return None


def _suppress(found: list[dict], iou_thr: float = 0.5) -> list[dict]:
    """Drop same-label duplicates, and a loose box that barely outscores a tight box inside it."""
    ordered = sorted(found, key=lambda row: row["score"], reverse=True)
    kept: list[dict] = []
    for row in ordered:
        if any(other["label"] == row["label"] and _iou(row["bbox_xyxy"], other["bbox_xyxy"]) >= iou_thr for other in kept):
            continue
        kept.append(row)
    drop = set()
    for i, loose in enumerate(kept):
        for j, tight in enumerate(kept):
            if i == j or loose["label"] != tight["label"]:
                continue
            if _area(loose["bbox_xyxy"]) < _area(tight["bbox_xyxy"]) * 2.5:
                continue
            if _covered(tight["bbox_xyxy"], loose["bbox_xyxy"]) < 0.75:
                continue
            if loose["score"] - tight["score"] < 0.12:
                drop.add(i)
    return [row for index, row in enumerate(kept) if index not in drop]


def _area(box: list[float]) -> float:
    return max(0.0, box[2] - box[0]) * max(0.0, box[3] - box[1])


def _inter_area(a: list[float], b: list[float]) -> float:
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    return width * height


def _iou(a: list[float], b: list[float]) -> float:
    inter = _inter_area(a, b)
    if inter <= 0.0:
        return 0.0
    return inter / (_area(a) + _area(b) - inter + 1e-6)


def _covered(inner: list[float], outer: list[float]) -> float:
    area = _area(inner)
    if area <= 0.0:
        return 0.0
    return _inter_area(inner, outer) / area


def _postprocess_detection(processor, outputs, inputs, image: Image.Image, score_thr: float):
    # score_thr filters box confidence. text_threshold only decides which tokens
    # belong to a phrase; 0.25 keeps adjacent class names from merging.
    target = [image.size[::-1]]
    text_threshold = 0.25
    attempts = [
        {"input_ids": inputs.get("input_ids"), "threshold": score_thr, "text_threshold": text_threshold, "target_sizes": target},
        {"threshold": score_thr, "text_threshold": text_threshold, "target_sizes": target},
        {"box_threshold": score_thr, "text_threshold": text_threshold, "target_sizes": target},
    ]
    last_error: Exception | None = None
    for kwargs in attempts:
        kwargs = {key: value for key, value in kwargs.items() if value is not None or key == "threshold"}
        try:
            if "input_ids" in kwargs:
                return processor.post_process_grounded_object_detection(
                    outputs,
                    kwargs.pop("input_ids"),
                    **kwargs,
                )[0]
            return processor.post_process_grounded_object_detection(outputs, **kwargs)[0]
        except TypeError as exc:
            last_error = exc
    raise RuntimeError(f"Grounding DINO postprocess failed: {last_error}")


def _label_list(result) -> list[str]:
    raw = result["text_labels"] if "text_labels" in result and result["text_labels"] is not None else result["labels"]
    labels = []
    for label in raw:
        if torch.is_tensor(label):
            label = label.item() if label.ndim == 0 else str(label.tolist())
        text = str(label).strip().rstrip(".")
        labels.append(text)
    return labels


def _clip_box(bbox, size: tuple[int, int]) -> list[float]:
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
        raise ValueError("bbox must be [x1, y1, x2, y2]")
    try:
        x1, y1, x2, y2 = (float(v) for v in bbox)
    except (TypeError, ValueError) as exc:
        raise ValueError("bbox values must be numbers") from exc
    if x2 < x1:
        x1, x2 = x2, x1
    if y2 < y1:
        y1, y2 = y2, y1
    width, height = size
    x1 = min(max(x1, 0.0), width - 1.0)
    x2 = min(max(x2, 0.0), float(width))
    y1 = min(max(y1, 0.0), height - 1.0)
    y2 = min(max(y2, 0.0), float(height))
    if x2 - x1 < 1.0 or y2 - y1 < 1.0:
        raise ValueError(f"bbox is empty after clipping to {width}x{height}: {bbox}")
    return [x1, y1, x2, y2]


def _segment_image(image: Image.Image, box: list[float], path: Path) -> dict:
    processor = _state["sam_processor"]
    model = _state["sam_model"]
    device = _state["device"]
    inputs = processor(images=image, input_boxes=[[box]], return_tensors="pt")
    inputs = _to_device(inputs, device)
    with torch.inference_mode():
        # A box is a single prompt, so one mask is the stable choice.
        outputs = model(**inputs, multimask_output=False)
    original = inputs["original_sizes"]
    if torch.is_tensor(original):
        original = original.detach().cpu()
    masks = processor.post_process_masks(outputs.pred_masks.detach().float().cpu(), original)[0]
    mask = _best_mask(masks, outputs.iou_scores)
    binary = mask.numpy() > 0 if mask.dtype == torch.bool else mask.numpy() > 0.0
    binary = np.ascontiguousarray(binary.astype(np.uint8))
    area = int(binary.sum())
    geometry = _mask_geometry(binary, box)
    out_path = _mask_png_path(path, box)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(binary * 255).save(out_path)
    return {
        "mask_png_path": str(out_path),
        "area": area,
        "min_area_rect": geometry["min_area_rect"],
        "polygon": geometry["polygon"],
    }


def _best_mask(masks, iou_scores) -> torch.Tensor:
    tensor = masks[0] if isinstance(masks, (list, tuple)) else masks
    tensor = tensor.detach().float().cpu()
    while tensor.ndim > 3 and tensor.shape[0] == 1:
        tensor = tensor[0]
    if tensor.ndim == 2:
        return tensor
    if tensor.ndim != 3:
        raise RuntimeError(f"unexpected SAM2 mask shape {tuple(tensor.shape)}")
    scores = iou_scores.detach().float().cpu().reshape(-1)
    count = tensor.shape[0]
    if scores.numel() >= count:
        index = int(scores[-count:].argmax())
    else:
        index = 0
    return tensor[index]


def _mask_geometry(binary: np.ndarray, box: list[float]) -> dict:
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        x1, y1, x2, y2 = box
        return {
            "min_area_rect": {
                "center_px": [round((x1 + x2) / 2.0, 2), round((y1 + y2) / 2.0, 2)],
                "size_px": [round(x2 - x1, 2), round(y2 - y1, 2)],
                "angle_deg": 0.0,
            },
            "polygon": [],
        }
    contour = max(contours, key=cv2.contourArea)
    rect = _long_axis_rect(contour)
    return {"min_area_rect": rect, "polygon": _simplify(contour)}


def _long_axis_rect(contour: np.ndarray) -> dict:
    """Long edge first. angle_deg is that edge's image angle in (-90, 90].

    Image axes: +x right, +y down. 0 is +x. Positive angles run clockwise
    (toward +y) because atan2 uses the image y axis.
    """
    points = cv2.boxPoints(cv2.minAreaRect(contour))
    edges = []
    for index in range(4):
        start = points[index]
        end = points[(index + 1) % 4]
        dx = float(end[0] - start[0])
        dy = float(end[1] - start[1])
        length = math.hypot(dx, dy)
        edges.append((length, dx, dy))
    edges.sort(key=lambda item: item[0], reverse=True)
    # Opposite sides share a length, so the short side is the shortest edge.
    long_len, dx, dy = edges[0]
    short_len = min(item[0] for item in edges)
    angle = math.degrees(math.atan2(dy, dx))
    if angle <= -90.0:
        angle += 180.0
    elif angle > 90.0:
        angle -= 180.0
    center = points.mean(axis=0)
    return {
        "center_px": [round(float(center[0]), 2), round(float(center[1]), 2)],
        "size_px": [round(long_len, 2), round(short_len, 2)],
        "angle_deg": round(angle, 2),
    }


def _simplify(contour: np.ndarray) -> list[list[float]]:
    perimeter = cv2.arcLength(contour, True)
    epsilon = max(1.0, 0.01 * perimeter)
    approx = cv2.approxPolyDP(contour, epsilon, True)
    for _ in range(6):
        if len(approx) <= 80:
            break
        epsilon *= 1.6
        approx = cv2.approxPolyDP(contour, epsilon, True)
    return [[round(float(x), 1), round(float(y), 1)] for x, y in approx.reshape(-1, 2)]


def _mask_png_path(path: Path, box: list[float]) -> Path:
    coords = "_".join(str(int(round(v))) for v in box)
    return OUT_DIR / f"{path.stem}_{coords}_mask.png"
